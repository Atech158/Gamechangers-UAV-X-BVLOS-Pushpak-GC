"""
Companion-side failsafe decision policy for one ArduPilot vehicle (Phase 2D).

Pure decision logic: FailsafeSupervisor.evaluate() takes one telemetry snapshot and returns the
events that fired and the single action to take. It sends nothing itself. The full decision matrix,
including what the companion CANNOT do, is in phase_reports/phase_2D_FIX/PHASE_2D_FIX_IMPLEMENTATION_REPORT.md.

Rules it enforces:
  * link health uses WALL time, so a stopped simulation or dead link is still noticed;
  * mission-progress windows use SIMULATION time, so a slow simulation cannot trip them;
  * nothing is commanded while another authority owns the vehicle (operator or autopilot mode change);
  * native RTL is never an action. If the autopilot enters RTL by itself it is only reported;
  * every action is latched or rate-limited: no retry loops;
  * landing is only proposed on terrain the caller has confirmed as open ground, with one exception:
    a critical battery that cannot transit gets a forced descent, because holding only ends in a fall.
"""

from __future__ import annotations

import logging
import math
from dataclasses import dataclass, field
from enum import Enum
from typing import List, Optional, Set, Tuple

logger = logging.getLogger(__name__)


class FailsafeEvent(str, Enum):
    LINK_DEGRADED = "LINK_DEGRADED"
    LINK_LOST = "LINK_LOST"
    HEARTBEAT_LOST = "HEARTBEAT_LOST"
    POSITION_INVALID = "POSITION_INVALID"
    LINK_RECOVERED = "LINK_RECOVERED"
    TOTAL_ISOLATION = "TOTAL_ISOLATION"
    ISOLATION_RECOVERED = "ISOLATION_RECOVERED"
    BATTERY_TELEMETRY_STALE = "BATTERY_TELEMETRY_STALE"
    BATTERY_STALE_RETURN = "BATTERY_STALE_RETURN"
    CRITICAL_BATTERY_FORCED_LAND = "CRITICAL_BATTERY_FORCED_LAND"
    GPS_LOST = "GPS_LOST"
    GPS_RECOVERED = "GPS_RECOVERED"
    GPS_HOLD_EXPIRED = "GPS_HOLD_EXPIRED"
    GPS_LOST_LOW_BATTERY = "GPS_LOST_LOW_BATTERY"
    NAV_STALLED = "NAV_STALLED"
    OPERATOR_TAKEOVER = "OPERATOR_TAKEOVER"
    NATIVE_RTL_ACTIVE = "NATIVE_RTL_ACTIVE"


class FailsafeAction(str, Enum):
    CONTINUE = "CONTINUE"                      # no change
    SUSPEND_GUIDANCE = "SUSPEND_GUIDANCE"      # send no mission targets; autopilot keeps its last target
    HOLD_POSITION = "HOLD_POSITION"            # one hold setpoint at the current position
    RETURN_TO_SPAWN = "RETURN_TO_SPAWN"        # guarded return-to-spawn (never native RTL)
    LAND_IF_OPEN_GROUND = "LAND_IF_OPEN_GROUND"  # LAND only if the last confirmed position is open ground
    FORCED_LAND = "FORCED_LAND"                # critical battery, no transit possible: LAND wherever it is
    OPERATOR_TAKEOVER = "OPERATOR_TAKEOVER"    # end the mission, command nothing further


@dataclass
class FailsafePolicy:
    link_degraded_wall_s: float = 5.0          # log only (at RTF 0.05, 4 Hz sim = one message per 5 s)
    link_lost_wall_s: float = 15.0             # transient: suspend, resume on recovery
    link_isolated_wall_s: float = 60.0         # total isolation: return to spawn if it ever recovers
    heartbeat_lost_wall_s: float = 60.0        # 1 Hz sim at the RTF 0.05 floor is one every 20 s; 3 missed (max seen 8.6 s)
    battery_stale_wall_s: float = 30.0
    battery_stale_return_wall_s: float = 120.0  # further wall time on the model alone before ending the mission
    gps_stale_wall_s: float = 30.0
    gps_min_fix: int = 3
    gps_hold_sim_s: float = 30.0
    gps_recover_sim_s: float = 5.0
    nav_window_sim_s: float = 60.0
    nav_progress_m: float = 1.0
    nav_arrived_m: float = 3.0              # holding this close to the target is arrival, not a stall
    low_battery_pct: float = 20.0
    critical_battery_pct: float = 10.0
    forced_land_attempts: int = 3
    forced_land_retry_wall_s: float = 30.0


@dataclass
class FailsafeInputs:
    wall_s: float
    sim_s: float
    airborne: bool
    armed: bool
    mode: str
    link_age_wall_s: Optional[float]
    gps_fix: int
    gps_age_wall_s: Optional[float]
    battery_pct: float                         # effective (conservative) value
    battery_age_wall_s: Optional[float]
    rts_active: bool                           # our guarded return owns the vehicle
    distance_to_target_m: Optional[float]      # None when no mission target is active
    heartbeat_age_wall_s: Optional[float] = None   # mode and armed state come from HEARTBEAT
    position_valid: bool = True                # False: position fields are not finite numbers
    target_xy: Optional[Tuple[float, float]] = None   # the mission target the distance is to (new leg = new window)
    mission_pad_land: bool = False
    confirmed_own_pad_landing: bool = False


@dataclass
class FailsafeDecision:
    action: FailsafeAction
    events: List[FailsafeEvent] = field(default_factory=list)
    detail: str = ""


NATIVE_RTL_MODES = ("RTL", "SMART_RTL")


class FailsafeSupervisor:
    def __init__(self, policy: Optional[FailsafePolicy] = None, uav_id: str = "?"):
        self.p = policy or FailsafePolicy()
        self.uav_id = uav_id
        self.log: List[Tuple[float, float, str, str]] = []   # (wall, sim, event, detail)
        self._seen: Set[FailsafeEvent] = set()
        self._link_state = "OK"
        self._isolation_pending = False
        self._gps_lost_since: Optional[float] = None
        self._gps_good_since: Optional[float] = None
        self._gps_hold_expired = False
        self._gps_land_requested = False
        self._gps_hold_sent = False
        self._operator_latched = False
        self._pad_land_seen = False
        self._pad_land_interrupted = False
        self._rtl_alerted = False
        self._best_dist: Optional[float] = None
        self._best_sim: Optional[float] = None
        self._nav_fired = False
        self._nav_target: Optional[Tuple[float, float]] = None
        self._battery_stale = False
        self._return_requested = False
        self._battery_stale_since: Optional[float] = None
        self._forced_land_count = 0
        self._forced_land_last_wall: Optional[float] = None
        self._heartbeat_alerted = False
        self._position_alerted = False
        # Phase 2F-1c-D: supervisor time must never run backwards. A rewind (a caller switching clock instances, an
        # autopilot reboot) would otherwise extend or restart the GPS hold/recovery and navigation timers.
        self._last_sim: Optional[float] = None
        self.clock_discontinuities = 0

    def gps_unconfirmed(self, gps_fix: int, gps_age_wall_s: Optional[float]) -> bool:
        """No fix, or no recent GPS report. The battery path uses this too, so it cannot start a transit."""
        return gps_age_wall_s is None or gps_age_wall_s > self.p.gps_stale_wall_s or gps_fix < self.p.gps_min_fix

    @property
    def operator_latched(self) -> bool:
        return self._operator_latched

    @property
    def events_seen(self) -> List[str]:
        return sorted(e.value for e in self._seen)

    def _record(self, events: List[FailsafeEvent], i: FailsafeInputs, ev: FailsafeEvent, detail: str,
                level: int = logging.WARNING) -> None:
        events.append(ev)
        self._seen.add(ev)
        self.log.append((i.wall_s, i.sim_s, ev.value, detail))
        logger.log(level, "[%s] FAILSAFE %s: %s", self.uav_id, ev.value, detail)

    def _request_return(self) -> FailsafeAction:
        """Latched: the guarded return is requested at most once."""
        if self._return_requested:
            return FailsafeAction.SUSPEND_GUIDANCE
        self._return_requested = True
        return FailsafeAction.RETURN_TO_SPAWN

    def _guard_clock(self, i: FailsafeInputs) -> None:
        """
        On a backwards step of i.sim_s, shift every stored sim-time stamp by the same amount, so each timer keeps the
        elapsed time it had already accumulated: nothing is reset and nothing is extended. Forward steps are time
        passing and are not touched (coarse sampling is legitimate). Recorded in the log, never an action.
        """
        sim = i.sim_s
        if not isinstance(sim, (int, float)) or not math.isfinite(sim):
            return
        last, self._last_sim = self._last_sim, float(sim)
        if last is None or sim >= last:
            return
        shift = sim - last
        for name in ("_gps_lost_since", "_gps_good_since", "_best_sim"):
            stamp = getattr(self, name)
            if stamp is not None:
                setattr(self, name, stamp + shift)
        self.clock_discontinuities += 1
        self.log.append((i.wall_s, sim, "CLOCK_DISCONTINUITY", f"sim time went back from {last:.2f} to {sim:.2f} s"))
        logger.warning("[%s] supervisor sim time went back %.2f -> %.2f s; timers rebased (elapsed time kept)",
                       self.uav_id, last, sim)

    def evaluate(self, i: FailsafeInputs) -> FailsafeDecision:
        events: List[FailsafeEvent] = []
        self._guard_clock(i)
        if i.confirmed_own_pad_landing and not i.armed and not i.airborne:
            self._operator_latched = self._pad_land_interrupted = self._pad_land_seen = False
        if not (i.armed and i.airborne):
            return FailsafeDecision(FailsafeAction.CONTINUE)

        # 1. Link health is checked first: with no link nothing else in the snapshot is current.
        action = self._evaluate_link(i, events)
        if action is not None:
            return FailsafeDecision(action, events, "link")

        # 2. Authority. Native RTL is reported whatever owns the vehicle; nothing is commanded.
        if i.mode in NATIVE_RTL_MODES and not self._rtl_alerted:
            self._rtl_alerted = True
            self._record(events, i, FailsafeEvent.NATIVE_RTL_ACTIVE,
                         f"autopilot in {i.mode}: home is the forest centre. OPERATOR ACTION REQUIRED "
                         "(MAVProxy `mode land` or GUIDED); the companion commands nothing", logging.CRITICAL)
        if i.rts_active:
            return FailsafeDecision(FailsafeAction.CONTINUE, events, "guarded return owns the vehicle")
        if not i.mission_pad_land:
            self._pad_land_seen = self._pad_land_interrupted = False
        elif self._pad_land_seen and i.mode != "LAND":
            self._pad_land_interrupted = True
        if i.mission_pad_land and i.mode == "LAND" and not self._operator_latched and not self._pad_land_interrupted:
            self._pad_land_seen = True
            return FailsafeDecision(FailsafeAction.CONTINUE, events, "mission pad landing owns the vehicle")
        if i.mode != "GUIDED" or self._operator_latched or self._pad_land_interrupted:
            if not self._operator_latched:
                self._operator_latched = True
                self._record(events, i, FailsafeEvent.OPERATOR_TAKEOVER,
                             f"mode {i.mode} was not set by the mission; commanding nothing further")
            return FailsafeDecision(FailsafeAction.OPERATOR_TAKEOVER, events, i.mode)

        # 3. Critical battery with no usable position: no transit is possible and holding only ends in a fall.
        action = self._evaluate_critical_no_transit(i, events)
        if action is not None:
            return FailsafeDecision(action, events, "critical battery")

        # 4. GPS.
        action = self._evaluate_gps(i, events)
        if action is not None:
            return FailsafeDecision(action, events, "gps")

        # 5. Battery telemetry validity. The endurance model keeps running, so this is first an alert;
        #    the mission only ends once real energy has been unknown for a bounded time.
        action = self._evaluate_battery_telemetry(i, events)
        if action is not None:
            return FailsafeDecision(action, events, "battery telemetry")

        # 6. Navigation progress (simulation time, so a slow simulation is not a failure).
        action = self._evaluate_nav(i, events)
        if action is not None:
            return FailsafeDecision(action, events, "navigation")

        return FailsafeDecision(FailsafeAction.CONTINUE, events)

    def _evaluate_critical_no_transit(self, i: FailsafeInputs, events: List[FailsafeEvent]) -> Optional[FailsafeAction]:
        if i.battery_pct > self.p.critical_battery_pct or not self.gps_unconfirmed(i.gps_fix, i.gps_age_wall_s):
            return None
        if self._forced_land_count >= self.p.forced_land_attempts:
            return FailsafeAction.SUSPEND_GUIDANCE
        last = self._forced_land_last_wall
        if last is not None and i.wall_s - last < self.p.forced_land_retry_wall_s:
            return FailsafeAction.SUSPEND_GUIDANCE
        self._forced_land_count += 1
        self._forced_land_last_wall = i.wall_s
        self._record(events, i, FailsafeEvent.CRITICAL_BATTERY_FORCED_LAND,
                     f"battery {i.battery_pct:.0f}% with no confirmed position: forced descent "
                     f"(attempt {self._forced_land_count})", logging.CRITICAL)
        return FailsafeAction.FORCED_LAND

    def _evaluate_battery_telemetry(self, i: FailsafeInputs, events: List[FailsafeEvent]) -> Optional[FailsafeAction]:
        if i.battery_age_wall_s is not None and i.battery_age_wall_s <= self.p.battery_stale_wall_s:
            self._battery_stale = False
            self._battery_stale_since = None
            return None
        if not self._battery_stale:
            self._battery_stale = True
            self._battery_stale_since = i.wall_s
            self._record(events, i, FailsafeEvent.BATTERY_TELEMETRY_STALE,
                         f"no autopilot battery report (age {i.battery_age_wall_s}); using the endurance model")
        elif i.wall_s - self._battery_stale_since >= self.p.battery_stale_return_wall_s and not self._return_requested:
            self._record(events, i, FailsafeEvent.BATTERY_STALE_RETURN,
                         f"battery unknown for {i.wall_s - self._battery_stale_since:.0f}s wall; guarded return",
                         logging.ERROR)
            return self._request_return()
        return None

    def _evaluate_link(self, i: FailsafeInputs, events: List[FailsafeEvent]) -> Optional[FailsafeAction]:
        age = i.link_age_wall_s
        p = self.p
        if age is None:
            return None     # no position received yet; the takeoff path owns this case
        # Position still arriving does not make the vehicle's state current: mode and armed state come from
        # HEARTBEAT, so an operator takeover could go unseen. Unusable position is no better than none.
        heartbeat_stale = i.heartbeat_age_wall_s is not None and i.heartbeat_age_wall_s >= p.heartbeat_lost_wall_s
        if heartbeat_stale and not self._heartbeat_alerted:
            self._record(events, i, FailsafeEvent.HEARTBEAT_LOST,
                         f"no heartbeat for {i.heartbeat_age_wall_s:.1f}s wall; mode unknown, commanding nothing",
                         logging.ERROR)
        self._heartbeat_alerted = heartbeat_stale
        if not i.position_valid and not self._position_alerted:
            self._record(events, i, FailsafeEvent.POSITION_INVALID, "position is not a finite number", logging.ERROR)
        self._position_alerted = not i.position_valid
        if heartbeat_stale or not i.position_valid:
            age = max(age, p.link_lost_wall_s)
        previous = self._link_state
        if age >= p.link_isolated_wall_s:
            self._link_state = "ISOLATED"
        elif age >= p.link_lost_wall_s:
            self._link_state = "ISOLATED" if previous == "ISOLATED" else "LOST"
        elif age >= p.link_degraded_wall_s:
            self._link_state = previous if previous in ("LOST", "ISOLATED") else "DEGRADED"
        else:
            self._link_state = "OK"

        state = self._link_state
        if state != previous:
            if state == "DEGRADED":
                self._record(events, i, FailsafeEvent.LINK_DEGRADED, f"no position for {age:.1f}s wall; continuing")
            elif state == "LOST":
                self._record(events, i, FailsafeEvent.LINK_LOST,
                             f"no position for {age:.1f}s wall; mission targets suspended", logging.ERROR)
            elif state == "ISOLATED":
                self._isolation_pending = True
                self._record(events, i, FailsafeEvent.TOTAL_ISOLATION,
                             f"no position for {age:.1f}s wall. The companion cannot command the vehicle; it holds "
                             "its last target, and only an autopilot failsafe (if configured) can end that. "
                             "OPERATOR ACTION REQUIRED", logging.CRITICAL)
            elif state == "OK" and previous in ("LOST", "ISOLATED"):
                if self._isolation_pending:
                    self._isolation_pending = False
                    self._record(events, i, FailsafeEvent.ISOLATION_RECOVERED,
                                 "link back after total isolation: ending the mission with a guarded return",
                                 logging.ERROR)
                    return self._request_return()
                self._record(events, i, FailsafeEvent.LINK_RECOVERED, "transient loss over; resuming", logging.INFO)
        if state in ("LOST", "ISOLATED"):
            return FailsafeAction.SUSPEND_GUIDANCE
        return None

    def _evaluate_gps(self, i: FailsafeInputs, events: List[FailsafeEvent]) -> Optional[FailsafeAction]:
        p = self.p
        stale = i.gps_age_wall_s is None or i.gps_age_wall_s > p.gps_stale_wall_s
        bad = stale or i.gps_fix < p.gps_min_fix
        if not bad:
            if self._gps_lost_since is None:
                return None
            if self._gps_good_since is None:
                self._gps_good_since = i.sim_s
            if i.sim_s - self._gps_good_since < p.gps_recover_sim_s:
                return FailsafeAction.SUSPEND_GUIDANCE
            self._record(events, i, FailsafeEvent.GPS_RECOVERED, f"fix {i.gps_fix} stable; resuming", logging.INFO)
            self._gps_lost_since = self._gps_good_since = None
            self._gps_hold_sent = self._gps_hold_expired = False
            return None

        self._gps_good_since = None
        if self._gps_lost_since is None:
            self._gps_lost_since = i.sim_s
            self._record(events, i, FailsafeEvent.GPS_LOST,
                         f"fix {i.gps_fix}, age {i.gps_age_wall_s}; holding, no transit on an unconfirmed position",
                         logging.ERROR)
        if i.battery_pct <= p.low_battery_pct and not self._gps_land_requested:
            self._gps_land_requested = True
            self._record(events, i, FailsafeEvent.GPS_LOST_LOW_BATTERY,
                         f"battery {i.battery_pct:.0f}% without GPS: landing only if the last confirmed "
                         f"position is open ground; forced descent at {p.critical_battery_pct:.0f}%", logging.CRITICAL)
            return FailsafeAction.LAND_IF_OPEN_GROUND
        if i.sim_s - self._gps_lost_since >= p.gps_hold_sim_s and not self._gps_hold_expired:
            self._gps_hold_expired = True
            self._record(events, i, FailsafeEvent.GPS_HOLD_EXPIRED,
                         f"no GPS for {p.gps_hold_sim_s:.0f}s sim. OPERATOR ACTION REQUIRED; "
                         "the autopilot's FS_EKF_ACTION=LAND remains active", logging.CRITICAL)
        if not self._gps_hold_sent:
            self._gps_hold_sent = True
            return FailsafeAction.HOLD_POSITION
        return FailsafeAction.SUSPEND_GUIDANCE

    def _evaluate_nav(self, i: FailsafeInputs, events: List[FailsafeEvent]) -> Optional[FailsafeAction]:
        d = i.distance_to_target_m
        if d is None:
            self._best_dist = self._best_sim = None
            return None
        if i.target_xy is not None and (self._nav_target is None
                                        or math.dist(self._nav_target, i.target_xy) > self.p.nav_arrived_m):
            # Harness finding 3: a new leg starts a new progress window; the best distance to the PREVIOUS target says
            # nothing about progress towards this one. A vehicle that then makes no progress still trips the stall; a
            # re-sent target within nav_arrived_m of the current one is the same leg and does not restart the window.
            self._nav_target = tuple(i.target_xy)
            self._best_dist, self._best_sim = d, i.sim_s
            return None
        if d <= self.p.nav_arrived_m:
            # Found live in Phase 2E: a hover on station longer than the window read as "no progress" and ended the mission.
            self._best_dist, self._best_sim = d, i.sim_s
            return None
        if self._best_dist is None or d < self._best_dist - self.p.nav_progress_m:
            self._best_dist, self._best_sim = d, i.sim_s
            return None
        if i.sim_s - self._best_sim >= self.p.nav_window_sim_s and not self._nav_fired:
            self._nav_fired = True
            self._record(events, i, FailsafeEvent.NAV_STALLED,
                         f"no progress for {self.p.nav_window_sim_s:.0f}s sim ({d:.1f} m to target); guarded return",
                         logging.ERROR)
            return self._request_return()
        return None
