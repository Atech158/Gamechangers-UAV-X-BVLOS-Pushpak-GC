"""
Mission time base (Phase 2D): keeps SIMULATION time and real (WALL) time apart.

Simulation time: drives simulated mission progress and simulated physical processes: mission
    elapsed time, deadlines, waypoint dwell, the endurance model. For a lock-stepped ArduPilot
    vehicle the authoritative source is the vehicle's own MAVLink `time_boot_ms`. It stops when the
    simulation stops, which is why it can never detect a hang.

Wall time (monotonic): drives process health only: the hard watchdog, link-loss detection,
    stall detection, operator alerts. It keeps running while the simulation is paused or slow.

Real-time factor (RTF) is measured here for reporting. It is never used to convert one clock into
the other, because it can change at any moment.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Callable, Dict, Optional

SimSource = Callable[[], Optional[float]]

LEGACY_WALL_WATCHDOG_S = 1200.0        # modes where simulation time is wall time keep the original 20 minutes
DEFAULT_FLOOR_RTF = 0.05               # the slowest real-time factor a mission is budgeted to survive
WALL_BUDGET_MARGIN_S = 600.0           # startup, the failsafe audit, the final return and landing


@dataclass(frozen=True)
class WallBudget:
    """How long a mission may run in wall time. It is an infrastructure limit and never a mission deadline."""
    seconds: float                     # math.inf when disabled
    source: str                        # LEGACY_DEFAULT, FROM_SIM_DURATION, EXPLICIT or DISABLED
    floor_rtf: Optional[float] = None

    @property
    def enabled(self) -> bool:
        return math.isfinite(self.seconds)


def resolve_wall_budget(
    sim_duration_s: float,
    explicit_timeout_s: Optional[float],
    uses_sim_time: bool,
    floor_rtf: float = DEFAULT_FLOOR_RTF,
    hard_cap_wall_s: Optional[float] = None,
) -> WallBudget:
    """
    The wall-clock budget for a mission of `sim_duration_s` simulated seconds.

    An explicit timeout always wins; zero or less disables the wall watchdog, leaving the stall detector as the only
    hang protection. Otherwise a simulation-time mission is budgeted from its own length at the slowest supported
    real-time factor, so a slow simulation is not terminated. The fixed 20 minutes would stop a 30-minute scenario
    about 3 simulated minutes in at RTF 0.15.
    """
    if explicit_timeout_s is not None:
        if explicit_timeout_s <= 0.0:
            return WallBudget(math.inf, "DISABLED")
        return WallBudget(float(explicit_timeout_s), "EXPLICIT")
    if not uses_sim_time:
        return WallBudget(LEGACY_WALL_WATCHDOG_S, "LEGACY_DEFAULT")
    floor = max(float(floor_rtf), 1e-3)
    seconds = float(sim_duration_s) / floor + WALL_BUDGET_MARGIN_S
    if hard_cap_wall_s is not None and hard_cap_wall_s > 0.0:
        seconds = min(seconds, float(hard_cap_wall_s))
    return WallBudget(seconds, "FROM_SIM_DURATION", floor)


class SimProgressMonitor:
    """
    Tells a slow simulation from a hung one. Reports only; the caller decides. A slow simulation still advances, so it
    is only ever a warning; a stopped clock is measured separately by MissionClock.stalled_for_wall_s.

      RUNNING   simulation time is advancing at a usable rate
      CRAWLING  advancing, but below `floor_rtf` over a full window: the budget may not be enough. Warning only
      STALLED   no advance for `stall_after_wall_s`. Might still be a pause
      HUNG      no advance for `hang_after_wall_s`
    """

    def __init__(self, floor_rtf: float = DEFAULT_FLOOR_RTF, stall_after_wall_s: float = 10.0,
                 hang_after_wall_s: float = 120.0, crawl_window_wall_s: float = 300.0):
        self.floor_rtf = float(floor_rtf)
        self.stall_after_wall_s = float(stall_after_wall_s)
        self.hang_after_wall_s = float(hang_after_wall_s)
        self.crawl_window_wall_s = float(crawl_window_wall_s)
        self._anchor: Optional[tuple] = None    # (wall, sim) at the start of the crawl window
        self._state = "RUNNING"
        self.pause_episodes = 0
        self.crawl_windows = 0

    def update(self, wall_s: float, sim_elapsed_s: float, stalled_for_wall_s: float) -> str:
        if stalled_for_wall_s >= self.hang_after_wall_s:
            self._state = "HUNG"
        elif stalled_for_wall_s >= self.stall_after_wall_s:
            if self._state not in ("STALLED", "HUNG"):
                self.pause_episodes += 1
            self._state = "STALLED"
        else:
            if self._state in ("STALLED", "HUNG"):
                self._anchor = (wall_s, sim_elapsed_s)    # a pause is not evidence of slowness: restart the window
            if self._anchor is None:
                self._anchor = (wall_s, sim_elapsed_s)
            elapsed_wall = wall_s - self._anchor[0]
            self._state = "CRAWLING" if self._state == "CRAWLING" else "RUNNING"
            if elapsed_wall >= self.crawl_window_wall_s:
                rtf = (sim_elapsed_s - self._anchor[1]) / elapsed_wall
                if rtf < self.floor_rtf:
                    self.crawl_windows += 1
                    self._state = "CRAWLING"
                else:
                    self._state = "RUNNING"
                self._anchor = (wall_s, sim_elapsed_s)
        return self._state

    @property
    def state(self) -> str:
        return self._state


def projected_wall_remaining_s(sim_remaining_s: float, rtf: Optional[float]) -> Optional[float]:
    """Forecast for operators only: real-time factor changes, so this never converts one clock into the other."""
    if rtf is None or rtf <= 0.0:
        return None
    return max(0.0, sim_remaining_s) / rtf


class MissionClock:
    """
    One mission timeline. Call update() once per loop tick, then read the properties.

    With `sim_source=None` (legacy MAVSDK and kinematic modes) simulation time IS wall time, so
    the behaviour of those modes is unchanged. With a source, the mission time only advances when
    the source advances. A source that jumps backwards (autopilot reboot) never rewinds the mission.
    """

    def __init__(
        self,
        sim_source: Optional[SimSource] = None,
        wall_source: Callable[[], float] = time.monotonic,
        rtf_window_wall_s: float = 3.0,
        stall_after_wall_s: float = 10.0,
    ):
        self._sim_source = sim_source
        self._wall = wall_source
        self._rtf_window = float(rtf_window_wall_s)
        self.stall_after_wall_s = float(stall_after_wall_s)
        self._wall_start: Optional[float] = None
        self._last_sim: Optional[float] = None
        self._last_advance_wall: Optional[float] = None
        self._last_update_wall: Optional[float] = None
        self._sim_elapsed = 0.0
        self._anchor: Optional[tuple] = None   # (wall, cumulative sim) of the current RTF window
        self._in_stall = False
        self.rtf: Optional[float] = None
        self.rtf_min: Optional[float] = None
        self.rtf_max: Optional[float] = None
        self.stall_events = 0
        self.source_restarts = 0
        # Phase 1.2: optional sustained-low-RTF record (evidence only). Off while low_rtf_floor is None.
        self.low_rtf_floor: Optional[float] = None
        self.low_rtf_windows = 0
        self.low_rtf_longest_wall_s = 0.0
        self._low_since_wall: Optional[float] = None

    @property
    def uses_sim_time(self) -> bool:
        return self._sim_source is not None

    @property
    def source_name(self) -> str:
        return "autopilot_time_boot_ms" if self.uses_sim_time else "wall_clock"

    def start(self) -> None:
        now = self._wall()
        self._wall_start = now
        self._last_advance_wall = now
        self._anchor = (now, 0.0)
        self._sim_elapsed = 0.0
        self._last_sim = self._sim_source() if self._sim_source else None

    def update(self) -> None:
        if self._wall_start is None:
            self.start()
        now = self._wall()
        self._last_update_wall = now
        if self._sim_source is None:
            self._sim_elapsed = now - self._wall_start
            self._last_advance_wall = now
            return

        sample = self._sim_source()
        if sample is not None:
            sample = float(sample)
            if self._last_sim is None:
                self._last_sim = sample          # first sample anchors the timeline; no time credited
                self._last_advance_wall = now
            elif sample > self._last_sim:
                self._sim_elapsed += sample - self._last_sim
                self._last_sim = sample
                self._last_advance_wall = now
                self._in_stall = False
            elif sample < self._last_sim:
                self.source_restarts += 1        # autopilot rebooted: keep elapsed, re-anchor
                self._last_sim = sample
                self._last_advance_wall = now

        if self.stalled_for_wall_s >= self.stall_after_wall_s and not self._in_stall:
            self._in_stall = True
            self.stall_events += 1

        dt_wall = now - self._anchor[0]
        if dt_wall >= self._rtf_window:
            self.rtf = (self._sim_elapsed - self._anchor[1]) / dt_wall
            self.rtf_min = self.rtf if self.rtf_min is None else min(self.rtf_min, self.rtf)
            self.rtf_max = self.rtf if self.rtf_max is None else max(self.rtf_max, self.rtf)
            if self.low_rtf_floor is not None:
                if self.rtf < self.low_rtf_floor:       # a window with no simulated progress counts as low too
                    self.low_rtf_windows += 1
                    if self._low_since_wall is None:
                        self._low_since_wall = self._anchor[0]
                    self.low_rtf_longest_wall_s = max(self.low_rtf_longest_wall_s, now - self._low_since_wall)
                else:
                    self._low_since_wall = None
            self._anchor = (now, self._sim_elapsed)

    @property
    def sim_elapsed_s(self) -> float:
        return self._sim_elapsed

    @property
    def wall_elapsed_s(self) -> float:
        return 0.0 if self._wall_start is None else self._wall() - self._wall_start

    @property
    def stalled_for_wall_s(self) -> float:
        """Wall seconds since simulation time last advanced (always 0 for a wall-clock source)."""
        if self._sim_source is None or self._last_advance_wall is None:
            return 0.0
        return self._wall() - self._last_advance_wall

    @property
    def is_stalled(self) -> bool:
        return self.stalled_for_wall_s >= self.stall_after_wall_s

    @property
    def rtf_mean(self) -> Optional[float]:
        # Over the same span as sim_elapsed_s: wall time after the last update() would understate it.
        if self._wall_start is None or self._last_update_wall is None:
            return None
        wall = self._last_update_wall - self._wall_start
        return (self._sim_elapsed / wall) if wall > 0.0 else None

    def report(self) -> dict:
        return {
            "mission_clock_source": self.source_name,
            "sim_mission_duration_s": round(self.sim_elapsed_s, 3),
            "clock_wall_duration_s": round(self.wall_elapsed_s, 3),
            "rtf_mean": None if self.rtf_mean is None else round(self.rtf_mean, 4),
            "rtf_min": None if self.rtf_min is None else round(self.rtf_min, 4),
            "rtf_max": None if self.rtf_max is None else round(self.rtf_max, 4),
            "sim_stall_events": self.stall_events,
            "sim_source_restarts": self.source_restarts,
        }


class SimEnduranceModel:
    """
    Remaining-endurance estimate integrated over AIRBORNE SIMULATION seconds (Rule 2: 100% over the
    rated flight time). Needed because UAVSim's SITL battery was observed at a constant 100% in
    every Phase 2C flight, so autopilot battery telemetry alone cannot be trusted to fall.
    """

    def __init__(self, max_flight_time_s: float = 1200.0):
        self.rate_pct_per_s = 100.0 / max(1.0, float(max_flight_time_s))
        self.airborne_sim_s = 0.0
        self._last_sim: Optional[float] = None

    def update(self, sim_time_s: Optional[float], airborne: bool) -> None:
        if sim_time_s is None:
            return
        sim_time_s = float(sim_time_s)
        if self._last_sim is not None and airborne and sim_time_s > self._last_sim:
            self.airborne_sim_s += sim_time_s - self._last_sim
        self._last_sim = sim_time_s

    @property
    def remaining_pct(self) -> float:
        return max(0.0, 100.0 - self.rate_pct_per_s * self.airborne_sim_s)


def effective_battery_pct(autopilot_pct: Optional[float], model_pct: float) -> float:
    """The more conservative of a valid autopilot reading and the endurance model."""
    valid = autopilot_pct is not None and autopilot_pct == autopilot_pct and 0.0 <= autopilot_pct <= 100.0
    return min(autopilot_pct, model_pct) if valid else model_pct


class FleetSimSource:
    """
    Phase 2F: simulation-time source for SEVERAL lock-stepped vehicles, robust to losing any one of them.

    Each vehicle's `time_boot_ms` has its own boot offset, so switching the clock from one vehicle to another
    would jump. Instead this keeps a fleet counter that advances by the largest per-vehicle increase since that
    vehicle's previous sample. All vehicles share the world clock (lockstep), so a healthy fleet advances exactly
    once per step, and one silent, isolated or rebooted vehicle (its time going backwards re-anchors it) neither
    stops nor rewinds the mission clock. Returns None until any vehicle has reported.
    """

    def __init__(self, sources: Callable[[], Dict[str, Optional[float]]]):
        self._sources = sources
        self._last: Dict[str, float] = {}
        self._elapsed: Optional[float] = None

    def __call__(self) -> Optional[float]:
        step = 0.0
        for key, sample in self._sources().items():
            if sample is None:
                continue
            sample = float(sample)
            previous = self._last.get(key)
            self._last[key] = sample
            if previous is not None and sample > previous:
                step = max(step, sample - previous)
        if self._elapsed is None:
            if not self._last:
                return None
            self._elapsed = 0.0
        self._elapsed += step
        return self._elapsed
