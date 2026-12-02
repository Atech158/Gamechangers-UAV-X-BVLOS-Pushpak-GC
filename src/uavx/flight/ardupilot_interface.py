"""
ArduPilot MAVLink Flight Interface Module for UAV-X Swarm.
Provides an asynchronous and synchronous flight control interface to ArduPilot SITL / UAVSim instances.
Implements:
1. Manifest-driven endpoint binding & heartbeat verification.
2. Arming / disarming in GUIDED mode.
3. Guided takeoff to specified safe altitude.
4. Continuous telemetry streaming (ENU/NED coordinates, velocity, battery, flight mode).
5. Guided 3D waypoint navigation with coordinate transformation.
6. Hover / position hold.
7. Explicit Return-to-Spawn (RTS) pad landing (never native RTL to avoid forest center home).
8. Gimbal pitch control via ROS 2 or MAVLink mount commands.
"""

from __future__ import annotations

import asyncio
import logging
import math
import threading
import time
from collections import deque
from dataclasses import dataclass, field
from typing import Any, Callable, Dict, List, Optional, Tuple, Union

from pymavlink import mavutil

from uavx.flight.mavsdk_interface import UAVTelemetryState
from uavx.safety.failsafe_audit import COMPANION_LEASE_WALL_S

logger = logging.getLogger(__name__)


class FlightOperationAborted(RuntimeError):
    """Raised inside a blocking flight loop when request_abort() was called (Phase 2B)."""


# Phase 2D speed governor.
SPEED_REASSERT_WALL_S = 5.0        # re-send period; a GUIDED submode change silently resets the limit
PARAM_REPLY_WALL_S = 15.0          # one parameter read/write round trip (the autopilot answers in sim time)
PARAM_ATTEMPTS = 2
LOCATION_SCALING_M = 0.011131884502145034     # metres per 1e-7 degree (ArduPilot Location.cpp)
MAX_EKF_ORIGIN_M = 5000.0                     # an origin farther from the world origin is a different world
SECONDARY_FAILSAFE_TEXTS = ("Radio Failsafe", "Radio + Battery Failsafe", "Battery Failsafe", "EKF Failsafe",
                            "Dead Reckoning started", "Crash:")
COMPANION_HEARTBEAT_WALL_S = 1.0   # fallback when simulated time is unavailable or stopped
COMPANION_HEARTBEAT_SIM_S = 1.0    # FS_GCS_TIMEOUT is measured in simulated seconds
COMPANION_POLL_WALL_S = 0.05      # at 10x, at most 0.5 simulated seconds between polls
AUTOPILOT_COMPONENT_ID = 1           # MAV_COMP_ID_AUTOPILOT1: only this component of the bound sysid is a valid target
# Health, command, and attitude evidence must originate at the autopilot component.
AUTOPILOT_ONLY_TYPES = ("HEARTBEAT", "COMMAND_ACK", "LOCAL_POSITION_NED", "GPS_RAW_INT", "EKF_STATUS_REPORT", "ATTITUDE", "SYSTEM_TIME")
COMPANION_HEARTBEAT_WARNING_FRACTION = 0.6
SPEED_TYPE_GROUNDSPEED = 1         # MAV_CMD_DO_CHANGE_SPEED param1
TAKEOFF_LINK_STALL_WALL_S = 30.0   # abandon the climb wait after this long without a position message


@dataclass
class SpeedConfigResult:
    """Outcome of the pre-flight speed configuration. `ok=False` means do not fly."""
    ok: bool
    status: str           # ALREADY_WITHIN_LIMIT, SET_VERIFIED, ARMED_NOT_CHANGED, UNSUPPORTED, REJECTED
    detail: str = ""
    param_name: Optional[str] = None
    value_before_mps: Optional[float] = None
    value_after_mps: Optional[float] = None
    climb_limit_mps: Optional[float] = None
    descent_limit_mps: Optional[float] = None
    guid_options_status: Optional[str] = None
    guid_options_before: Optional[float] = None
    guid_options_after: Optional[float] = None


class ArduPilotFlightInterface:
    """
    Flight controller interface for ArduPilot SITL instances in UAVSim.
    Maps ENU coordinates (East, North, Up) used by UAV-X planner to ArduPilot's
    local NED (North, East, Down) frames.
    """

    def __init__(
        self,
        uav_id: str,
        sysid: int = 1,
        mavlink_endpoint: str = "udpin:127.0.0.1:14650",
        spawn_enu: Tuple[float, float, float] = (-356.0, 0.0, 0.2),  # unused after manifest bind; do not treat as world geometry
        camera_topic: Optional[str] = None,
        max_speed_mps: float = 5.0,
    ):
        self.uav_id = uav_id
        self.sysid = sysid
        self.mavlink_endpoint = mavlink_endpoint
        self.spawn_enu = spawn_enu
        self.camera_topic = camera_topic or f"/{uav_id}/gimbal_cam/image_raw"
        self.max_speed_mps = max_speed_mps

        # Format endpoint for pymavlink
        clean_ep = mavlink_endpoint
        if clean_ep.startswith("udp:"):
            # MAVProxy sends packets TO this port, so we bind to receive
            clean_ep = "udpin:" + clean_ep[4:]
        elif not (clean_ep.startswith("udpin:") or clean_ep.startswith("tcp:")):
            clean_ep = f"udpin:{clean_ep}"
        self._conn_str = clean_ep

        self._conn: Optional[Any] = None
        self._telemetry = UAVTelemetryState(uav_id=uav_id)
        self._connected = False
        self._target_system = sysid
        self._target_component = AUTOPILOT_COMPONENT_ID
        self._last_heartbeat_time = 0.0
        self.foreign_heartbeats: List[Tuple[int, int]] = []  # (sysid, compid) heartbeats ignored at connect
        self.foreign_messages = 0                             # messages from other sysids dropped by poll_telemetry
        self.connect_error: Optional[str] = None
        # Phase 2F-1b2 diagnostics (record only; never change routing or acceptance):
        #   foreign: (sysid, compid, msg type, reason) -> count of messages REJECTED for this vehicle
        #   own_by_component: compid -> count of ACCEPTED messages from this vehicle's own sysid
        self.foreign_detail: Dict[Tuple[int, int, str, str], int] = {}
        self.own_by_component: Dict[int, int] = {}
        # Cooperative abort for blocking loops (set from another thread by the async backend).
        # Never set by legacy scripts, so their behaviour is unchanged.
        self._abort_event = threading.Event()
        # Autopilot boot time (s) from time_boot_ms; follows the lock-stepped simulation clock.
        self.autopilot_time_s: Optional[float] = None
        self.position_time_s: Optional[float] = None
        # UAVTelemetryState stamps last_position_update_s at construction; this records a real position.
        self.position_received = False
        # Phase 2D: monotonic receive times for link health, independent of the simulation clock.
        self._rx_monotonic: Dict[str, float] = {}
        self._cadence_boot_s: Dict[str, float] = {}
        self._boot_advanced_monotonic: Optional[float] = None
        # PROVISIONAL — pending organizer written confirmation. Read-only,
        # bounded snapshots preserve individual position messages for timing.
        self.position_samples: deque = deque(maxlen=4096)
        self._position_sample_seq = 0
        # Phase 2D speed governor; inert until enable_speed_governor() is called (legacy callers never do).
        self.speed_tracker: Optional[Any] = None
        self._speed_command_mps: Optional[float] = None
        self._speed_last_send = -math.inf
        self.speed_commands_sent = 0
        self.speed_commands_accepted = 0
        self.speed_commands_rejected = 0
        self.speed_last_result: Optional[int] = None
        self.speed_config: Optional[SpeedConfigResult] = None
        self._last_guided_target: Optional[Tuple[float, float, float, Optional[float]]] = None
        self.param_values: Dict[str, float] = {}
        self.status_texts: deque = deque(maxlen=50)
        self.modelled_battery_pct: Optional[float] = None
        # Phase 2D-FIX: inert until enable_companion_heartbeat() is called (legacy callers never do).
        self._companion_sysid: Optional[int] = None
        self._companion_hb_last = -math.inf
        self._companion_hb_last_sim: Optional[float] = None
        self.companion_hb_max_wall_gap = 0.0
        self.companion_hb_max_sim_gap = 0.0
        self.companion_heartbeats_sent = 0
        # E-D1: None = not gated (legacy). Otherwise heartbeats are sent only until this monotonic time.
        self._companion_lease_until: Optional[float] = None
        self.companion_lease_lapses = 0            # heartbeats withheld because the lease had run out
        self._lease_lapsed = False
        self.withhold_companion_heartbeat = False  # the disarmed drill only
        # Autopilot's own words (STATUSTEXT, component 1): None = nothing heard yet, True = failsafe, False = cleared.
        self.gcs_failsafe_active: Optional[bool] = None
        self.gcs_failsafe_events = 0
        # Autopilot failsafe announcements with both clocks, for the safety timeline (record only).
        self.failsafe_log: deque = deque(maxlen=100)
        self.failsafe_announcements = 0
        # Phase 1.2: LOCAL_POSITION_NED is relative to the EKF origin. With AHRS_EKF_TYPE 10 that is SITL's --home (the
        # world origin); with EKF3 it is the first GPS fix, i.e. about the vehicle's own pad. Inert until
        # enable_world_frame(): then positions are published and setpoints sent only once the offset is known.
        self._world_geo: Optional[Tuple[float, float]] = None
        self._local_offset: Optional[Tuple[float, float]] = None     # world ENU (east, north) of the EKF origin
        self.world_frame_fault: Optional[str] = None
        self._origin_request_last = -math.inf
        self._gps_raw_enu: Optional[Tuple[float, float]] = None
        self.home_enu: Optional[tuple] = None
        self.gimbal_q: Optional[tuple] = None   # GIMBAL_DEVICE_ATTITUDE_STATUS.q (w, x, y, z), None until reported
        # Phase 2F-1c-A evidence only (no control logic reads these): raw values exactly as reported.
        self.battery_remaining_raw: Optional[int] = None   # SYS_STATUS.battery_remaining; -1 = autopilot unknown
        self.ekf_flags: Optional[int] = None
        self.ekf_pos_horiz_variance: Optional[float] = None
        self.landed_state_raw: Optional[int] = None        # EXTENDED_SYS_STATE.landed_state; None = never received

    @property
    def is_connected(self) -> bool:
        return self._connected and self._conn is not None

    @property
    def telemetry(self) -> UAVTelemetryState:
        return self._telemetry

    def request_abort(self) -> None:
        """Ask any in-progress blocking loop to stop at its next sleep (thread-safe)."""
        self._abort_event.set()

    def clear_abort(self) -> None:
        self._abort_event.clear()

    def _sleep(self, seconds: float) -> None:
        """Loop sleep that returns early and raises FlightOperationAborted once an abort is requested."""
        deadline = time.monotonic() + seconds
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return
            interval = min(remaining, COMPANION_POLL_WALL_S) if self._companion_sysid is not None else remaining
            if self._abort_event.wait(interval):
                raise FlightOperationAborted(f"[{self.uav_id}] blocking flight operation aborted")
            if self._companion_sysid is not None:
                self.poll_telemetry(timeout_s=COMPANION_POLL_WALL_S)

    def rx_age_s(self, kind: str) -> Optional[float]:
        """Return freshness age, using boot cadence for slow status streams.

        Position and motion streams retain their wall age. Missing or stalled
        boot time falls back to wall age. No incoming autopilot packet is ever allowed
        to be older than five wall seconds when using boot time.
        """
        stamp = self._rx_monotonic.get(kind)
        if stamp is None:
            return None
        now = time.monotonic()
        wall_age = now - stamp
        if kind not in ("heartbeat", "gps", "ekf", "extended_sys_state"):
            return wall_age
        live = self._rx_monotonic.get("autopilot_packet")
        advanced = self._boot_advanced_monotonic
        boot = self.autopilot_time_s
        baseline = self._cadence_boot_s.get(kind)
        if (live is None or advanced is None or boot is None or baseline is None
                or not 0 <= now - advanced <= 5.0 or boot < baseline):
            return wall_age
        return max(boot - baseline, now - live)

    # ------------------------------------------------------------------ Phase 1.2 world frame
    def enable_world_frame(self, latitude_deg: float, longitude_deg: float) -> None:
        """Report and accept positions in the manifest's world ENU whatever origin the autopilot's EKF chose."""
        if not (math.isfinite(latitude_deg) and math.isfinite(longitude_deg) and abs(latitude_deg) < 85.0
                and abs(longitude_deg) <= 180.0 and (latitude_deg, longitude_deg) != (0.0, 0.0)):
            raise ValueError(f"unusable world origin ({latitude_deg}, {longitude_deg})")
        self._world_geo = (float(latitude_deg), float(longitude_deg))

    def _geo_to_world(self, latitude_deg: float, longitude_deg: float) -> Tuple[float, float]:
        """East, north of the world origin: ArduPilot's own flat-earth scaling (Location::get_distance_NE)."""
        lat0, lon0 = self._world_geo
        north = (latitude_deg - lat0) * 1e7 * LOCATION_SCALING_M
        east = (longitude_deg - lon0) * 1e7 * LOCATION_SCALING_M * math.cos(math.radians((latitude_deg + lat0) / 2.0))
        return east, north

    @property
    def world_frame_ok(self) -> bool:
        return self._world_geo is None or (self._local_offset is not None and self.world_frame_fault is None)

    def _on_ekf_origin(self, latitude_deg: float, longitude_deg: float) -> None:
        new = self._geo_to_world(latitude_deg, longitude_deg)
        old = self._local_offset
        if not all(math.isfinite(c) for c in new) or math.hypot(*new) > MAX_EKF_ORIGIN_M:
            self.world_frame_fault = f"EKF origin {new} is not near the world origin"
        elif old is not None and math.hypot(new[0] - old[0], new[1] - old[1]) > 0.5 and (
                self._telemetry.armed or self._telemetry.in_air):
            self.world_frame_fault = f"EKF origin moved while armed: {old} -> {new}"
        else:
            if old != new:
                self._last_guided_target = None
            self._local_offset = new
            return
        logger.critical("[%s] WORLD FRAME FAULT: %s. No position is published and no setpoint is sent.", self.uav_id,
                        self.world_frame_fault)

    def _maybe_request_origin(self) -> None:
        now = time.monotonic()
        if self._world_geo is not None and self._local_offset is None and now - self._origin_request_last >= 1.0:
            self._origin_request_last = now
            self._conn.mav.command_long_send(self._target_system, self._target_component,
                                             mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 0,
                                             mavutil.mavlink.MAVLINK_MSG_ID_GPS_GLOBAL_ORIGIN, 0, 0, 0, 0, 0, 0)

    def _to_local(self, east_m: float, north_m: float) -> Optional[Tuple[float, float]]:
        """World ENU to the autopilot's local frame; None = the frame is not known, so nothing may be sent."""
        if not self.world_frame_ok:
            logger.error("[%s] Setpoint refused: world frame unknown (%s)", self.uav_id, self.world_frame_fault)
            return None
        off = self._local_offset if self._world_geo is not None else (0.0, 0.0)
        return east_m - off[0], north_m - off[1]

    def world_frame_problems(self) -> list:
        """Pre-arm: is the published position in the world frame? Compared with the raw GPS fix (not the EKF)."""
        if self._world_geo is None:
            return ["world frame not enabled"]
        if not self.world_frame_ok:
            return [f"world frame unknown: {self.world_frame_fault or 'EKF origin not reported'}"]
        out = []
        ages = {k: self.rx_age_s(k) for k in ("position", "gps", "global_position")}
        stale = [k for k, a in ages.items() if a is None or a > 5.0]
        if stale or self._gps_raw_enu is None:
            return [f"world frame cannot be checked: stale {', '.join(stale) or 'raw GPS'}"]
        t = self._telemetry
        here = (t.local_x_m, t.local_y_m)
        for name, ref, limit in (("GPS", self._gps_raw_enu, 5.0),
                                 ("fused position", self._geo_to_world(t.latitude_deg, t.longitude_deg), 2.0)):
            d = math.hypot(here[0] - ref[0], here[1] - ref[1])
            if not d <= limit:
                out.append(f"world frame disagrees with the {name} by {d:.1f} m")
        return out

    # ------------------------------------------------------------------ Phase 2D speed governor
    def enable_speed_governor(self, commanded_mps: float, tracker: Optional[Any] = None) -> None:
        self._speed_command_mps = float(commanded_mps)
        self.speed_tracker = tracker

    @property
    def speed_governor_status(self) -> str:
        if self._speed_command_mps is None:
            return "DISABLED"
        if self.speed_commands_sent == 0:
            return "NOT_SENT"
        if self.speed_last_result is None:
            return "UNCONFIRMED"
        return "ACTIVE" if self.speed_last_result == 0 else "REJECTED"

    def _maybe_send_speed_command(self) -> None:
        """
        ArduCopter resets the GUIDED speed limit to WP_SPD whenever it enters the position submode
        (ModeGuided::pva_control_start), so this must follow the position target, never precede it.
        """
        if self._speed_command_mps is None or self._telemetry.flight_mode != "GUIDED":
            return
        now = time.monotonic()
        if now - self._speed_last_send < SPEED_REASSERT_WALL_S:
            return
        self._speed_last_send = now
        self.speed_commands_sent += 1
        self._conn.mav.command_long_send(
            self._target_system, self._target_component,
            mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED, 0,
            SPEED_TYPE_GROUNDSPEED, self._speed_command_mps, -1, 0, 0, 0, 0,
        )

    # ------------------------------------------------------------------ Phase 2D-FIX autopilot failsafe support
    def enable_companion_heartbeat(self, sysid: int) -> None:
        """Identify as `sysid` and send a heartbeat, so FS_GCS can watch this process rather than MAVProxy."""
        self._companion_sysid = int(sysid)

    def renew_companion_lease(self, ttl_s: float = COMPANION_LEASE_WALL_S) -> None:
        """
        E-D1. Once called, heartbeats are sent only while someone keeps renewing. The mission renews only while its
        safety supervision is running, so a frozen mission stops the heartbeat even if this link's worker thread is
        still alive inside a long command. The autopilot (not this process) then takes the failsafe action.
        """
        self._companion_lease_until = time.monotonic() + float(ttl_s)
        self._lease_lapsed = False

    @property
    def companion_lease_ok(self) -> bool:
        return self._companion_lease_until is None or time.monotonic() <= self._companion_lease_until

    def _require_lease(self, what: str) -> None:
        if self._companion_sysid is not None and not self.companion_lease_ok:
            raise FlightOperationAborted(f"[{self.uav_id}] {what} refused: mission supervision is not running")

    def _maybe_send_companion_heartbeat(self) -> None:
        # Sent from the polling path, because pymavlink is not thread-safe: every long operation polls.
        if self._companion_sysid is None or self.withhold_companion_heartbeat:
            return
        if not self.companion_lease_ok:
            if not self._lease_lapsed:
                self._lease_lapsed = True
                self.companion_lease_lapses += 1
                logger.critical("[%s] Companion heartbeat WITHHELD: mission supervision is not running. The autopilot's "
                                "link failsafe will act.", self.uav_id)
            return
        now = time.monotonic()
        sim = self.autopilot_time_s
        wall_gap = now - self._companion_hb_last
        sim_gap = (sim - self._companion_hb_last_sim
                   if sim is not None and self._companion_hb_last_sim is not None else 0.0)
        estimated_gap = max(0.0, sim_gap)
        sim_due = sim is not None and (self._companion_hb_last_sim is None
                    or sim < self._companion_hb_last_sim
                    or sim_gap >= COMPANION_HEARTBEAT_SIM_S)
        if sim_due or wall_gap >= COMPANION_HEARTBEAT_WALL_S:
            self._conn.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
                                          mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            if math.isfinite(wall_gap):
                self.companion_hb_max_wall_gap = max(self.companion_hb_max_wall_gap, wall_gap)
                self.companion_hb_max_sim_gap = max(self.companion_hb_max_sim_gap, estimated_gap)
                timeout = self.param_values.get("FS_GCS_TIMEOUT", 5.0)
                if not math.isfinite(timeout) or timeout <= 0:
                    timeout = 5.0
                log = logger.warning if estimated_gap >= COMPANION_HEARTBEAT_WARNING_FRACTION * timeout else logger.debug
                log("[%s] Companion heartbeat gap: wall %.3f s, estimated sim %.3f s (timeout %.2f s)",
                    self.uav_id, wall_gap, estimated_gap, timeout)
            self._companion_hb_last = now
            self._companion_hb_last_sim = sim
            self.companion_heartbeats_sent += 1

    def point_camera_nadir(self) -> None:
        """Point the gimbal camera straight down (UAVSim manual section 5.2). It stays until commanded otherwise."""
        self._conn.mav.command_long_send(self._target_system, self._target_component,
                                         mavutil.mavlink.MAV_CMD_DO_MOUNT_CONTROL, 0,
                                         -90, 0, 0, 0, 0, 0, mavutil.mavlink.MAV_MOUNT_MODE_MAVLINK_TARGETING)

    def request_home_position(self) -> None:
        """Ask for HOME_POSITION. Read-only: the reply is stored as home_enu."""
        if self._conn:
            self._conn.mav.command_long_send(self._target_system, self._target_component,
                                             mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 0,
                                             mavutil.mavlink.MAVLINK_MSG_ID_HOME_POSITION, 0, 0, 0, 0, 0, 0)

    def link_failsafe_drill(self, seen_s: float = 3.0, sim_limit_s: float = 30.0, wall_limit_s: float = 120.0
                            ) -> Dict[str, Any]:
        """
        E-D1, DISARMED ONLY. Proves on this vehicle that the autopilot notices the loss of OUR heartbeat: send it, stop
        it, wait for the autopilot to announce the GCS failsafe, send it again, wait for 'cleared'. A failsafe that is
        never announced means it is disabled, watches another sysid, or another station's heartbeat hides ours.
        Sends nothing but heartbeats. A disarmed vehicle takes no action (ArduCopter: action NONE when not armed).
        """
        out: Dict[str, Any] = {"ok": False, "detail": "", "trip_sim_s": None, "trip_wall_s": None}

        def wait(cond, limit_sim: float) -> bool:
            sim0, wall0 = self.autopilot_time_s, time.monotonic()
            while time.monotonic() - wall0 < wall_limit_s:
                self.poll_telemetry(timeout_s=0.1)
                if self._telemetry.armed:
                    raise RuntimeError("vehicle became ARMED during the drill")
                age = self.rx_age_s("heartbeat")
                age = time.monotonic() - wall0 if age is None else age     # none heard yet: counted from here
                if age > 10.0:
                    raise RuntimeError(f"autopilot heartbeat lost during the drill (age {age})")
                if cond():
                    return True
                if sim0 is None:
                    sim0 = self.autopilot_time_s
                elif self.autopilot_time_s is not None and self.autopilot_time_s - sim0 > limit_sim:
                    return False
                self._sleep(0.05)
            return False

        try:
            if self._companion_sysid is None:
                raise RuntimeError("no companion heartbeat configured")
            if self._telemetry.armed or self._telemetry.relative_altitude_m > 0.5:
                raise RuntimeError("refused: vehicle is armed or airborne")
            start = time.monotonic()
            wait(lambda: time.monotonic() - start >= seen_s and self.gcs_failsafe_active is not True, sim_limit_s)
            if self.gcs_failsafe_active is True:
                raise RuntimeError("autopilot is already in GCS failsafe although our heartbeat is being sent")
            events, sim0, wall0 = self.gcs_failsafe_events, self.autopilot_time_s, time.monotonic()
            self.withhold_companion_heartbeat = True
            if not wait(lambda: self.gcs_failsafe_events > events, sim_limit_s):
                raise RuntimeError(f"autopilot did NOT announce a GCS failsafe within {sim_limit_s:.0f} simulated s")
            out["trip_wall_s"] = round(time.monotonic() - wall0, 2)
            if sim0 is not None and self.autopilot_time_s is not None:
                out["trip_sim_s"] = round(self.autopilot_time_s - sim0, 2)
            self.withhold_companion_heartbeat = False
            if not wait(lambda: self.gcs_failsafe_active is False, sim_limit_s):
                raise RuntimeError("the GCS failsafe did not clear after the heartbeat resumed")
            out.update(ok=True, detail="announced on heartbeat loss, cleared on return")
        except FlightOperationAborted:
            raise
        except Exception as exc:  # noqa: BLE001
            out["detail"] = str(exc)
        finally:
            self.withhold_companion_heartbeat = False
        return out

    def read_params(self, names: Any) -> Dict[str, Optional[float]]:
        """Read-only. A parameter that does not answer is None; the first miss per name costs PARAM_ATTEMPTS trips."""
        return {name: self._read_param(name) for name in names}

    def _read_param(self, name: str) -> Optional[float]:
        self.param_values.pop(name, None)
        for _ in range(PARAM_ATTEMPTS):
            self._conn.mav.param_request_read_send(self._target_system, self._target_component, name.encode(), -1)
            deadline = time.monotonic() + PARAM_REPLY_WALL_S
            while time.monotonic() < deadline:
                self.poll_telemetry(timeout_s=0.2)
                if name in self.param_values:
                    return self.param_values[name]
                self._sleep(0.1)
        return None

    def _write_param(self, name: str, value: float) -> Optional[float]:
        """PARAM_SET, returning the value the autopilot echoed. Never assumed to survive a restart."""
        for _ in range(PARAM_ATTEMPTS):
            if name == "GUID_OPTIONS" and self._telemetry.armed:
                return None
            self.param_values.pop(name, None)
            self._conn.mav.param_set_send(self._target_system, self._target_component, name.encode(), float(value),
                                          mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
            deadline = time.monotonic() + PARAM_REPLY_WALL_S
            while time.monotonic() < deadline:
                self.poll_telemetry(timeout_s=0.2)
                if name in self.param_values:
                    return self.param_values[name]
                self._sleep(0.1)
        return None

    def configure_speed_limits(self, commanded_mps: float) -> SpeedConfigResult:
        """
        Make the autopilot's own default navigation speed no faster than `commanded_mps`, and verify
        it from the autopilot's reply. Runs before every flight: UAVSim starts SITL with an EEPROM
        wipe, so nothing written here is assumed to persist. A disarmed vehicle whose limit cannot be
        verified must not fly; an armed one is never reconfigured.
        """
        if not self._conn:
            return SpeedConfigResult(False, "UNSUPPORTED", "no MAVLink connection")
        if self._telemetry.armed:
            return SpeedConfigResult(True, "ARMED_NOT_CHANGED", "already armed; relying on MAV_CMD_DO_CHANGE_SPEED")
        scale, name = 1.0, "WP_SPD"              # ArduCopter 4.7 name, m/s
        current = self._read_param(name)
        if current is None:
            scale, name = 100.0, "WPNAV_SPEED"   # older name in cm/s (as in UAVSim's CUSTOM_DRONES.md)
            current = self._read_param(name)
        if current is None:
            return SpeedConfigResult(False, "UNSUPPORTED", "autopilot reported neither WP_SPD nor WPNAV_SPEED")
        before = current / scale
        up_name, down_name = ("WP_SPD_UP", "WP_SPD_DN") if scale == 1.0 else ("WPNAV_SPEED_UP", "WPNAV_SPEED_DN")
        up, down = self._read_param(up_name), self._read_param(down_name)
        result = SpeedConfigResult(True, "ALREADY_WITHIN_LIMIT", f"{name}={current}", name, before, before,
                                   None if up is None else up / scale, None if down is None else down / scale)
        if before > commanded_mps + 1e-3:
            echoed = self._write_param(name, commanded_mps * scale)
            if echoed is None or abs(echoed / scale - commanded_mps) > 0.01:
                result.ok, result.status = False, "REJECTED"
                result.detail = f"{name} write not confirmed (requested {commanded_mps * scale}, echoed {echoed})"
            else:
                result.status, result.value_after_mps = "SET_VERIFIED", echoed / scale
                result.detail = f"{name} {current} -> {echoed} (runtime only)"
        if result.ok:
            options = self._read_param("GUID_OPTIONS")
            result.guid_options_before = options
            result.guid_options_after = options
            if options is None:
                result.guid_options_status = "UNSUPPORTED"
                logger.warning("[%s] GUID_OPTIONS: UNSUPPORTED (parameter unavailable); retaining existing GUIDED behavior", self.uav_id)
            elif not math.isfinite(options) or options < 0 or not float(options).is_integer():
                result.guid_options_status = "REJECTED"
                result.ok, result.status = False, "REJECTED"
                result.detail = f"GUID_OPTIONS invalid readback {options}"
            elif int(options) & 64:
                result.guid_options_status = "ALREADY_SET"
            else:
                requested = int(options) | 64
                echoed = self._write_param("GUID_OPTIONS", requested)
                result.guid_options_after = echoed
                if echoed != requested:
                    result.guid_options_status = "REJECTED"
                    result.ok, result.status = False, "REJECTED"
                    result.detail = f"GUID_OPTIONS write not confirmed (requested {requested}, echoed {echoed})"
                else:
                    result.guid_options_status = "SET_VERIFIED"
            logger.info("[%s] GUID_OPTIONS: %s (before=%s, after=%s)", self.uav_id,
                        result.guid_options_status, result.guid_options_before, result.guid_options_after)
        self.speed_config = result
        return result

    def send_position_target_enu(
        self,
        east_m: float,
        north_m: float,
        up_m: float,
        yaw_deg: Optional[float] = None,
    ) -> bool:
        """
        Send ONE GUIDED position setpoint (local ENU -> NED) and return immediately.
        ArduCopter keeps flying to the last position target in GUIDED mode, so this is the
        non-blocking counterpart of goto_location_enu() used by the async backend.
        """
        if not self._conn:
            return False
        local = self._to_local(east_m, north_m)
        if local is None:
            return False
        target = (east_m, north_m, up_m, yaw_deg)
        previous = self._last_guided_target
        # Copter 4.7.1 mode_guided.cpp: wp_control_run has no target timeout;
        # get_timeout_ms applies to velocity/acceleration/angle and angular rates.
        if (self._telemetry.flight_mode == "GUIDED" and previous is not None
                and math.dist(target[:3], previous[:3]) <= 0.05 and yaw_deg == previous[3]):
            self._maybe_send_speed_command()
            return True
        type_mask = (
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_VX_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_VY_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_VZ_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
        )
        if yaw_deg is None:
            type_mask |= mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE
        self._conn.mav.set_position_target_local_ned_send(
            0,
            self._target_system,
            self._target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            type_mask,
            local[1], local[0], -up_m,   # NED: x=North, y=East, z=Down
            0, 0, 0,
            0, 0, 0,
            math.radians(yaw_deg) if yaw_deg is not None else 0.0,
            0,
        )
        self._last_guided_target = target if self._telemetry.flight_mode == "GUIDED" else None
        self._maybe_send_speed_command()
        return True

    MAX_FOREIGN_KEYS = 200  # bounded: beyond this, new kinds are pooled under one key

    def _note_foreign(self, sysid: int, compid: int, mtype: str, reason: str) -> None:
        key = (int(sysid), int(compid), mtype, reason)
        if key not in self.foreign_detail and len(self.foreign_detail) >= self.MAX_FOREIGN_KEYS:
            key = (-1, -1, "*", "OVERFLOW")
        self.foreign_detail[key] = self.foreign_detail.get(key, 0) + 1

    def isolation_diagnostics(self) -> Dict[str, Any]:
        """Per-vehicle MAVLink isolation evidence for the mission summary (JSON-safe)."""
        return {
            "companion_heartbeat_max_wall_gap_s": self.companion_hb_max_wall_gap,
            "companion_heartbeat_max_sim_gap_s": self.companion_hb_max_sim_gap,
            "bound_sysid": self.sysid, "target_system": self._target_system, "target_component": self._target_component,
            "connect_error": self.connect_error,
            "foreign_heartbeats_at_connect": len(self.foreign_heartbeats),
            "foreign_messages_dropped": self.foreign_messages,
            "foreign_detail": [{"sysid": k[0], "compid": k[1], "type": k[2], "reason": k[3], "count": v}
                               for k, v in sorted(self.foreign_detail.items(), key=lambda kv: -kv[1])],
            "own_messages_by_component": {str(c): n for c, n in sorted(self.own_by_component.items())},
        }

    def connect(self, timeout_s: float = 30.0, *, request_streams: bool = True) -> bool:
        """
        Establish connection to the vehicle's MAVLink endpoint and await heartbeat.
        """
        logger.info("[%s] Connecting to %s (sysid %d)...", self.uav_id, self._conn_str, self.sysid)
        try:
            if self._companion_sysid is None:
                self._conn = mavutil.mavlink_connection(self._conn_str)
            else:
                self._conn = mavutil.mavlink_connection(self._conn_str, source_system=self._companion_sysid)
            # Multi-UAV (Phase 2F): bind only to THIS vehicle's autopilot. The first heartbeat used to be adopted
            # whatever its sysid, so a stray heartbeat (another vehicle, MAVProxy, a GCS) could become the target
            # of every later command. Other heartbeats are counted and ignored; none from the expected sysid
            # within the timeout fails closed.
            deadline = time.time() + timeout_s
            msg = None
            while time.time() < deadline:
                hb = self._conn.wait_heartbeat(timeout=max(0.05, deadline - time.time()))
                if not hb:
                    break
                if hb.get_srcSystem() == self.sysid and hb.get_srcComponent() == AUTOPILOT_COMPONENT_ID:
                    msg = hb
                    break
                self.foreign_heartbeats.append((hb.get_srcSystem(), hb.get_srcComponent()))
                self._note_foreign(hb.get_srcSystem(), hb.get_srcComponent(), "HEARTBEAT",
                                   "CONNECT_OTHER_SYSID" if hb.get_srcSystem() != self.sysid
                                   else "CONNECT_NON_AUTOPILOT_COMPONENT")
            if not msg:
                seen = sorted(set(self.foreign_heartbeats))
                self.connect_error = ("SYSID_MISMATCH" if seen else "TIMEOUT")
                logger.error("[%s] No autopilot heartbeat from sysid %d within %.1fs%s", self.uav_id, self.sysid,
                             timeout_s, f"; ignored heartbeats from (sysid, comp) {seen}" if seen else "")
                return False

            self._target_system = msg.get_srcSystem()
            self._target_component = msg.get_srcComponent()
            self._conn.target_system, self._conn.target_component = self._target_system, self._target_component
            self._connected = True
            self._last_heartbeat_time = time.time()
            self._telemetry.connected = True
            self._telemetry.flight_mode = self._conn.flightmode
            self._telemetry.armed = bool(self._conn.motors_armed())

            if request_streams:
                # The ALL stream is a fallback for stacks that ignore individual intervals.
                self._conn.mav.request_data_stream_send(
                    self._target_system, self._target_component,
                    mavutil.mavlink.MAV_DATA_STREAM_ALL, 4, 1)
                # Request actual gimbal telemetry; the mount command alone is not
                # evidence of its attitude and must never be used as a substitute.
                # Official UAVSim §5.2 uses the MAVLink mount (DO_MOUNT_CONTROL), which
                # reports MOUNT_ORIENTATION (158). Also request the gimbal-device status.
                for msg_id, interval_us in (
                        (33, 200000), (24, 500000), (30, 200000), (32, 200000),
                        (0, 1000000), (1, 1000000), (245, 1000000),
                        (getattr(mavutil.mavlink, 'MAVLINK_MSG_ID_MOUNT_ORIENTATION', 158), 200000),
                        (getattr(mavutil.mavlink, 'MAVLINK_MSG_ID_GIMBAL_DEVICE_ATTITUDE_STATUS', 285), 200000)):
                    self._conn.mav.command_long_send(
                        self._target_system, self._target_component,
                        mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                        msg_id, interval_us, 0, 0, 0, 0, 0)

            # Update initial telemetry from incoming stream
            self.poll_telemetry(timeout_s=1.0)

            logger.info(
                "[%s] Connected: sysid=%d, mode=%s, armed=%s",
                self.uav_id,
                self._target_system,
                self._telemetry.flight_mode,
                self._telemetry.armed,
            )
            return True
        except Exception as e:
            logger.error("[%s] Failed to connect: %s", self.uav_id, e)
            self._connected = False
            return False

    def poll_telemetry(self, timeout_s: float = 0.1) -> UAVTelemetryState:
        """
        Drain incoming MAVLink messages and update the telemetry snapshot.
        """
        if not self._conn:
            return self._telemetry

        self._maybe_send_companion_heartbeat()
        self._maybe_request_origin()
        deadline = time.time() + timeout_s
        while time.time() < deadline:
            msg = self._conn.recv_match(blocking=False)
            if not msg:
                break

            mtype = msg.get_type()
            src = msg.get_srcSystem() if hasattr(msg, "get_srcSystem") else None
            if isinstance(src, int) and src != self.sysid and mtype != "BAD_DATA":
                # Never let another vehicle's (or a GCS's) messages update this vehicle's state.
                self.foreign_messages += 1
                comp = msg.get_srcComponent() if hasattr(msg, "get_srcComponent") else -1
                self._note_foreign(src, comp if isinstance(comp, int) else -1, str(mtype), "TELEMETRY_OTHER_SYSID")
                continue
            if isinstance(src, int):
                comp = msg.get_srcComponent() if hasattr(msg, "get_srcComponent") else -1
                comp = comp if isinstance(comp, int) else -1
                self.own_by_component[comp] = self.own_by_component.get(comp, 0) + 1
                if mtype in AUTOPILOT_ONLY_TYPES and comp != AUTOPILOT_COMPONENT_ID:
                    # 2F-1c-D: a heartbeat or ACK from another component of this sysid (gimbal, camera, companion)
                    # must not refresh link health, flight mode, armed state or a command acknowledgement.
                    self._note_foreign(src, comp, str(mtype), "OWN_SYSID_OTHER_COMPONENT")
                    continue
            now = time.time()
            # Only accepted packets from this vehicle's autopilot prove liveness.
            if src == self.sysid and comp == AUTOPILOT_COMPONENT_ID and mtype != "BAD_DATA":
                self._rx_monotonic["autopilot_packet"] = time.monotonic()
            boot_ms = getattr(msg, "time_boot_ms", None)
            if boot_ms is not None and mtype in ("LOCAL_POSITION_NED", "GLOBAL_POSITION_INT", "ATTITUDE", "SYSTEM_TIME"):
                boot = boot_ms / 1000.0
                previous = self.autopilot_time_s
                if previous is None or boot < previous:
                    self._boot_advanced_monotonic = None
                    self._cadence_boot_s.clear()
                elif boot > previous:
                    self._boot_advanced_monotonic = time.monotonic()
                self.autopilot_time_s = boot
                # Bootstrap only while the original wall gate still accepts the
                # heartbeat; never resurrect an already stale report.
                hb = self._rx_monotonic.get("heartbeat")
                if ("heartbeat" not in self._cadence_boot_s and hb is not None
                        and 0 <= time.monotonic() - hb <= 5.0):
                    self._cadence_boot_s["heartbeat"] = boot
                self._maybe_send_companion_heartbeat()

            cadence_kind = {"HEARTBEAT": "heartbeat", "GPS_RAW_INT": "gps",
                            "EKF_STATUS_REPORT": "ekf", "EXTENDED_SYS_STATE": "extended_sys_state"}.get(mtype)
            if cadence_kind and self.autopilot_time_s is not None:
                self._cadence_boot_s[cadence_kind] = self.autopilot_time_s

            if mtype == "HEARTBEAT":
                self._last_heartbeat_time = now
                self._rx_monotonic["heartbeat"] = time.monotonic()
                if self._conn.flightmode != self._telemetry.flight_mode:
                    self._last_guided_target = None
                    if self._conn.flightmode == "GUIDED":
                        self._speed_last_send = -math.inf  # re-entering GUIDED resets the autopilot's limit
                self._telemetry.flight_mode = self._conn.flightmode
                if self._telemetry.armed and not self._conn.motors_armed():
                    self._last_guided_target = None
                self._telemetry.armed = bool(self._conn.motors_armed())
                self._telemetry.in_air = self._telemetry.relative_altitude_m > 0.5
                self._telemetry.last_update_s = now

            elif mtype == "GPS_GLOBAL_ORIGIN":
                if self._world_geo is not None:
                    self._on_ekf_origin(msg.latitude / 1e7, msg.longitude / 1e7)

            elif mtype == "LOCAL_POSITION_NED":
                if not self.world_frame_ok:
                    continue                              # never publish a position in an unknown frame
                off_e, off_n = self._local_offset or (0.0, 0.0)
                # ArduPilot NED: x=North, y=East, z=Down
                # UAV-X ENU: East = y, North = x, Up = -z
                self._telemetry.local_x_m = float(msg.y) + off_e   # East
                self.position_time_s = boot_ms / 1000.0 if boot_ms is not None else None
                self._telemetry.local_y_m = float(msg.x) + off_n   # North
                self._telemetry.local_z_m = float(-msg.z)  # Up
                self._telemetry.relative_altitude_m = float(-msg.z)
                # Velocities: ENU (vx=East=vy_ned, vy=North=vx_ned, vz=Up=-vz_ned)
                self._telemetry.velocity_ned = (float(msg.vx), float(msg.vy), float(msg.vz))
                self._telemetry.ground_speed_m_s = math.hypot(msg.vx, msg.vy)
                self._telemetry.last_position_update_s = now
                self.position_received = True
                self._telemetry.last_update_s = now
                rx = time.monotonic()
                self._rx_monotonic["position"] = rx
                self._rx_monotonic["velocity"] = rx
                self._telemetry.pos_rx_monotonic = rx
                self._telemetry.vel_rx_monotonic = rx
                self._telemetry.pos_boot_time_s = (float(boot_ms) / 1000.0
                                                   if boot_ms is not None else None)
                self._position_sample_seq += 1
                self.position_samples.append({
                    'sequence': self._position_sample_seq,
                    'rx_monotonic': rx, 'pos_rx_monotonic': rx, 'vel_rx_monotonic': rx,
                    'boot_s': self._telemetry.pos_boot_time_s,
                    'x': float(msg.y) + off_e, 'y': float(msg.x) + off_n,
                    'up_m': float(-msg.z), 'vx': float(msg.vy), 'vy': float(msg.vx),
                    'up_velocity_mps': float(-msg.vz),
                    'variance': self._telemetry.ekf_pos_horiz_variance,
                    'ekf_pos_horiz_variance': self._telemetry.ekf_pos_horiz_variance,
                    'ekf_flags': self._telemetry.ekf_flags,
                    'ekf_rx_monotonic': self._telemetry.ekf_rx_monotonic,
                    'gps_fix_type': self._telemetry.gps_fix_type,
                    'gps_satellites': self._telemetry.gps_satellites,
                    'gps_rx_monotonic': self._telemetry.gps_rx_monotonic,
                })
                if self.speed_tracker is not None and self._telemetry.armed and float(-msg.z) > 0.5:
                    self.speed_tracker.add(self.autopilot_time_s, float(msg.vx), float(msg.vy), float(msg.vz))

            elif mtype == "GLOBAL_POSITION_INT":
                self._telemetry.latitude_deg = msg.lat / 1e7
                self._telemetry.longitude_deg = msg.lon / 1e7
                self._telemetry.absolute_altitude_m = msg.alt / 1e3
                self._telemetry.relative_altitude_m = msg.relative_alt / 1e3
                self._telemetry.yaw_deg = (msg.hdg / 100.0) if msg.hdg != 65535 else self._telemetry.yaw_deg
                self._telemetry.last_position_update_s = now
                self._telemetry.last_update_s = now
                self._rx_monotonic["global_position"] = time.monotonic()   # 2F-1c-A: freshness of lat/lon

            elif mtype == "ATTITUDE":
                self._telemetry.roll_deg = math.degrees(msg.roll)
                self._telemetry.pitch_deg = math.degrees(msg.pitch)
                self._telemetry.yaw_deg = math.degrees(msg.yaw) % 360.0
                self.attitude_yaw_deg = self._telemetry.yaw_deg
                self._telemetry.last_update_s = now
                self._rx_monotonic["attitude"] = time.monotonic()

            elif mtype == "SYS_STATUS":
                self.battery_remaining_raw = int(msg.battery_remaining)    # 2F-1c-A: -1 kept visible as UNKNOWN
                if msg.battery_remaining != -1:
                    self._telemetry.battery_percentage = float(msg.battery_remaining)
                if msg.voltage_battery != 65535:
                    self._telemetry.battery_voltage_v = msg.voltage_battery / 1000.0
                if msg.current_battery != -1:
                    self._telemetry.battery_current_a = msg.current_battery / 100.0
                self._telemetry.last_battery_update_s = now
                self._telemetry.last_update_s = now
                self._rx_monotonic["battery"] = time.monotonic()

            elif mtype == "GPS_RAW_INT":
                self._telemetry.gps_num_satellites = msg.satellites_visible
                self._telemetry.gps_satellites = int(msg.satellites_visible)
                self._telemetry.gps_fix_type = f"FIX_{msg.fix_type}"
                self._telemetry.gps_rx_monotonic = self._rx_monotonic["gps"] = time.monotonic()
                if self._world_geo is not None:
                    lat, lon = getattr(msg, "lat", 0), getattr(msg, "lon", 0)
                    self._gps_raw_enu = self._geo_to_world(lat / 1e7, lon / 1e7) if (lat, lon) != (0, 0) else None

            elif mtype == "EKF_STATUS_REPORT":
                self._telemetry.ekf_flags = int(msg.flags)
                self._telemetry.ekf_pos_horiz_variance = float(msg.pos_horiz_variance)
                self._telemetry.ekf_rx_monotonic = self._rx_monotonic["ekf"] = time.monotonic()
                self.ekf_flags = int(msg.flags)
                self.ekf_pos_horiz_variance = float(msg.pos_horiz_variance)

            elif mtype == "EXTENDED_SYS_STATE":
                self.landed_state_raw = int(msg.landed_state)              # 2F-1c-A: 1 = ON_GROUND, 0 = UNDEFINED
                self._rx_monotonic["extended_sys_state"] = time.monotonic()

            elif mtype == "MOUNT_ORIENTATION":
                # Official mount telemetry (manual §5.2). Pitch -90° is nadir.
                from uavx.perception.camera_pipeline import mount_rpy_deg_to_gimbal_q
                self.gimbal_q = mount_rpy_deg_to_gimbal_q(msg.roll, msg.pitch, msg.yaw)
                self._rx_monotonic["gimbal"] = time.monotonic()

            elif mtype == "GIMBAL_DEVICE_ATTITUDE_STATUS":
                self.gimbal_q = tuple(float(c) for c in msg.q)
                self._rx_monotonic["gimbal"] = time.monotonic()

            elif mtype == "HOME_POSITION":
                if self.world_frame_ok:
                    off_e, off_n = self._local_offset or (0.0, 0.0)
                    self.home_enu = (float(msg.y) + off_e, float(msg.x) + off_n, float(-msg.z))   # NED local -> ENU

            elif mtype == "PARAM_VALUE":
                param_id = msg.param_id if isinstance(msg.param_id, str) else msg.param_id.decode("utf-8", errors="ignore")
                self.param_values[param_id.rstrip("\x00")] = float(msg.param_value)

            elif mtype == "COMMAND_ACK":
                if msg.command == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
                    if msg.result == 0:
                        self._telemetry.armed = True
                        logger.info("[%s] Received COMMAND_ACK: ARM accepted", self.uav_id)
                    else:
                        logger.warning("[%s] Received COMMAND_ACK: ARM rejected (result=%d)", self.uav_id, msg.result)
                elif msg.command == mavutil.mavlink.MAV_CMD_NAV_TAKEOFF:
                    if msg.result == 0:
                        logger.info("[%s] Received COMMAND_ACK: NAV_TAKEOFF accepted", self.uav_id)
                    else:
                        logger.warning("[%s] Received COMMAND_ACK: NAV_TAKEOFF rejected (result=%d)", self.uav_id, msg.result)
                elif msg.command == mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED:
                    self.speed_last_result = int(msg.result)
                    if msg.result == 0:
                        self.speed_commands_accepted += 1
                    else:
                        self.speed_commands_rejected += 1
                        logger.error("[%s] Speed limit REJECTED by the autopilot (MAV_RESULT=%d)", self.uav_id, msg.result)

            elif mtype == "STATUSTEXT":
                text = msg.text if isinstance(msg.text, str) else msg.text.decode("utf-8", errors="ignore")
                logger.info("[%s STATUSTEXT] %s", self.uav_id, text.strip())
                self.status_texts.append(text.strip())
                if not isinstance(src, int) or comp == AUTOPILOT_COMPONENT_ID:
                    self._log_failsafe_text(text.strip())
                    if text.strip().startswith("GCS Failsafe Cleared"):
                        self.gcs_failsafe_active = False
                    elif text.strip().startswith("GCS Failsafe") or text.strip().startswith("GCS + Battery Failsafe"):
                        self.gcs_failsafe_active = True
                        self.gcs_failsafe_events += 1

        return self._telemetry

    def _log_failsafe_text(self, text: str) -> None:
        if "ailsafe" in text or text.startswith(("Dead Reckoning", "EKF variance", "Crash:")):
            self.failsafe_log.append({"uav": self.uav_id, "text": text, "epoch_s": round(time.time(), 3),
                                      "autopilot_s": self.autopilot_time_s, "armed": bool(self._telemetry.armed)})
            if text.startswith(SECONDARY_FAILSAFE_TEXTS) and "Cleared" not in text:
                self.failsafe_announcements += 1

    def set_mode(self, mode: str, timeout_s: float = 15.0, *, mission_land: bool = False) -> bool:
        """
        Switch ArduPilot flight mode (e.g. 'GUIDED', 'STABILIZE', 'LAND', 'LOITER').
        """
        if not self._conn:
            return False

        mode = mode.upper()
        mode_mapping = self._conn.mode_mapping()
        if mode not in mode_mapping:
            logger.error("[%s] Unknown flight mode: %s", self.uav_id, mode)
            return False

        mode_id = mode_mapping[mode]
        logger.info("[%s] Setting flight mode to %s (id %d)...", self.uav_id, mode, mode_id)
        self._last_guided_target = None
        self._conn.set_mode(mode_id)
        self._mission_land_mode_requested = mission_land and mode == "LAND"

        deadline = time.time() + timeout_s
        while time.time() < deadline:
            self.poll_telemetry(timeout_s=0.2)
            if self._telemetry.flight_mode == mode:
                logger.info("[%s] Mode confirmed: %s", self.uav_id, mode)
                return True
            self._sleep(0.1)

        logger.warning("[%s] Timed out waiting for mode %s; current is %s", self.uav_id, mode, self._telemetry.flight_mode)
        if mission_land:
            self._mission_land_mode_requested = False
        return False

    def arm(self, wait_timeout_s: float = 45.0, force: bool = False) -> bool:
        """
        Arm the vehicle motors in GUIDED mode.
        If force=True, passes param2=21196 to force arming bypassing pre-arm checks.
        Periodically retries sending arm command during the wait window.
        """
        if not self._conn:
            return False

        # Must be in GUIDED mode before arming
        if self._telemetry.flight_mode != "GUIDED":
            if not self.set_mode("GUIDED", timeout_s=10.0):
                logger.error("[%s] Cannot arm: failed to set GUIDED mode", self.uav_id)
                return False

        logger.info("[%s] Arming motors (force=%s)...", self.uav_id, force)
        deadline = time.time() + wait_timeout_s
        last_send = 0.0

        while time.time() < deadline:
            now = time.time()
            if now - last_send >= 2.0:
                self._require_lease("arm")
                self._conn.mav.command_long_send(
                    self._target_system,
                    self._target_component,
                    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                    0,  # confirmation
                    1,  # 1 = arm
                    21196 if force else 0,
                    0, 0, 0, 0, 0,
                )
                last_send = now

            self.poll_telemetry(timeout_s=0.2)
            if self._telemetry.armed:
                logger.info("[%s] Motors successfully ARMED", self.uav_id)
                return True
            self._sleep(0.2)

        logger.error("[%s] Arming timed out after %.1fs", self.uav_id, wait_timeout_s)
        return False

    def disarm(self, force: bool = False) -> bool:
        """
        Disarm the vehicle motors.
        """
        if not self._conn:
            return False

        logger.info("[%s] Disarming motors...", self.uav_id)
        self._conn.mav.command_long_send(
            self._target_system,
            self._target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            0,  # 0 = disarm
            21196 if force else 0,  # force disarm magic
            0, 0, 0, 0, 0,
        )
        self._sleep(0.5)
        self.poll_telemetry()
        return not self._telemetry.armed

    def takeoff(
        self,
        target_altitude_m: float = 15.0,
        timeout_s: float = 30.0,
        force_arm: bool = False,
        arm_timeout_s: float = 45.0,
        sim_budget_s: Optional[float] = None,
    ) -> bool:
        """
        Command takeoff to target relative altitude in GUIDED mode.
        param7 is the target relative altitude in meters above home.

        With `sim_budget_s` the climb wait is bounded in autopilot time, and `timeout_s` is only the
        wall-clock cap; the wait also ends if position messages stop (a stalled simulation or link).
        """
        if not self._conn:
            return False

        if not self._telemetry.armed:
            if not self.arm(wait_timeout_s=arm_timeout_s, force=force_arm):
                return False

        self._require_lease("takeoff")
        self._last_guided_target = None
        initial_alt = self._telemetry.relative_altitude_m
        logger.info(
            "[%s] Initiating takeoff to target relative altitude %.1f m (current alt: %.2f m)...",
            self.uav_id,
            target_altitude_m,
            initial_alt,
        )
        self._conn.mav.command_long_send(
            self._target_system,
            self._target_component,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            0,
            0, 0, 0, float("nan"), 0, 0,
            target_altitude_m,
        )

        deadline = time.time() + timeout_s
        last_takeoff_send = time.time()
        sim_start = self.autopilot_time_s
        self._speed_last_send = -math.inf  # the takeoff submode ends at the first position target

        while time.time() < deadline:
            self.poll_telemetry(timeout_s=0.3)
            if sim_budget_s is not None:
                ap = self.autopilot_time_s
                if ap is not None and sim_start is not None and ap - sim_start > sim_budget_s:
                    break
                age = self.rx_age_s("position")
                if age is not None and age > TAKEOFF_LINK_STALL_WALL_S:
                    logger.error("[%s] No position for %.0fs during takeoff; ending the wait", self.uav_id, age)
                    break
            current_alt = self._telemetry.relative_altitude_m
            alt_gain = current_alt - initial_alt

            # Check if target altitude reached
            if current_alt >= target_altitude_m * 0.90:
                logger.info("[%s] Takeoff complete. Alt: %.2f m (Gain: %.2f m)", self.uav_id, current_alt, alt_gain)
                return True

            # If not climbing after 10s, retry takeoff command
            if time.time() - last_takeoff_send > 10.0 and alt_gain < 0.5:
                self._require_lease("takeoff retry")
                logger.info("[%s] Retrying MAV_CMD_NAV_TAKEOFF (%.1f m)...", self.uav_id, target_altitude_m)
                self._conn.mav.command_long_send(
                    self._target_system,
                    self._target_component,
                    mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
                    0,
                    0, 0, 0, float("nan"), 0, 0,
                    target_altitude_m,
                )
                last_takeoff_send = time.time()

            self._sleep(0.2)

        current_alt = self._telemetry.relative_altitude_m
        logger.warning(
            "[%s] Takeoff wait ended. Current alt: %.2f m / target %.1f m (Gain: %.2f m)",
            self.uav_id,
            current_alt,
            target_altitude_m,
            current_alt - initial_alt,
        )
        return (current_alt - initial_alt) >= 1.5

    def goto_location_enu(
        self,
        east_m: float,
        north_m: float,
        up_m: float,
        yaw_deg: Optional[float] = None,
        tolerance_m: float = 1.5,
        timeout_s: float = 60.0,
    ) -> bool:
        """
        Navigate to local ENU coordinate (East, North, Up) in GUIDED mode.
        Converts ENU (x, y, z) to NED (North=y, East=x, Down=-z).
        Blocks until within tolerance_m or timeout_s.
        """
        if not self._conn:
            return False

        local = self._to_local(east_m, north_m)
        if local is None:
            return False
        ned_y, ned_x = local
        ned_z = -up_m
        yaw_rad = math.radians(yaw_deg) if yaw_deg is not None else 0.0

        # Position-only target mask (ignore velocity and accel, use position):
        # bits 0..2 = 0 (use pos x, y, z)
        # bits 3..5 = 1 (ignore vx, vy, vz)
        # bits 6..8 = 1 (ignore ax, ay, az)
        # bit 10 = 0 (use yaw) if yaw_deg else 1 (ignore yaw)
        # bit 11 = 1 (ignore yaw rate)
        type_mask = (
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_VX_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_VY_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_VZ_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
        )
        if yaw_deg is None:
            type_mask |= mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE

        logger.info(
            "[%s] Navigating to ENU (%.1f, %.1f, %.1f) -> NED (%.1f, %.1f, %.1f)...",
            self.uav_id, east_m, north_m, up_m, ned_x, ned_y, ned_z
        )

        deadline = time.time() + timeout_s
        while time.time() < deadline:
            # Continuously send setpoint
            self._last_guided_target = None
            self._conn.mav.set_position_target_local_ned_send(
                0,  # time_boot_ms
                self._target_system,
                self._target_component,
                mavutil.mavlink.MAV_FRAME_LOCAL_NED,
                type_mask,
                ned_x, ned_y, ned_z,
                0, 0, 0,  # vx, vy, vz
                0, 0, 0,  # afx, afy, afz
                yaw_rad,
                0,  # yaw_rate
            )

            self.poll_telemetry(timeout_s=0.2)
            cur_e = self._telemetry.local_x_m
            cur_n = self._telemetry.local_y_m
            cur_u = self._telemetry.local_z_m

            dist_3d = math.sqrt((cur_e - east_m) ** 2 + (cur_n - north_m) ** 2 + (cur_u - up_m) ** 2)
            if dist_3d <= tolerance_m:
                logger.info("[%s] Arrived at waypoint ENU (%.1f, %.1f, %.1f) within %.2f m", self.uav_id, east_m, north_m, up_m, dist_3d)
                return True

            self._sleep(0.3)

        logger.warning("[%s] Navigation timed out; final distance: %.2f m", self.uav_id, dist_3d)
        return False

    def hover(self, duration_s: float = 2.0) -> None:
        """
        Hold position at the current telemetry coordinates.
        """
        self.poll_telemetry()
        cur_e = self._telemetry.local_x_m
        cur_n = self._telemetry.local_y_m
        cur_u = max(self._telemetry.local_z_m, 2.0)
        local = self._to_local(cur_e, cur_n)
        if local is None:
            return

        type_mask = (
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_VX_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_VY_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_VZ_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
        )

        t_end = time.time() + duration_s
        while time.time() < t_end:
            self._last_guided_target = None
            self._conn.mav.set_position_target_local_ned_send(
                0, self._target_system, self._target_component,
                mavutil.mavlink.MAV_FRAME_LOCAL_NED,
                type_mask,
                local[1], local[0], -cur_u,
                0, 0, 0, 0, 0, 0, 0, 0
            )
            self.poll_telemetry(timeout_s=0.2)
            self._sleep(0.2)

    def land(self, timeout_s: float = 60.0, disarm_on_timeout: bool = True) -> bool:
        """
        Switch to LAND mode and monitor descent until disarmed or touch-down.
        `disarm_on_timeout=False` (async backend) never sends a disarm while possibly still airborne.
        """
        logger.info("[%s] Initiating landing...", self.uav_id)
        self._mission_land_mode_requested = False
        if not self.set_mode("LAND", timeout_s=8.0, mission_land=True):
            # Fallback to MAV_CMD_NAV_LAND
            self._conn.mav.command_long_send(
                self._target_system, self._target_component,
                mavutil.mavlink.MAV_CMD_NAV_LAND,
                0, 0, 0, 0, 0, 0, 0, 0
            )

        deadline = time.time() + timeout_s
        touchdown_time = None
        while time.time() < deadline:
            self.poll_telemetry(timeout_s=0.3)
            if not self._telemetry.armed:
                logger.info("[%s] Landed and disarmed successfully.", self.uav_id)
                return True
            if self._telemetry.relative_altitude_m < 0.28:
                if touchdown_time is None:
                    touchdown_time = time.time()
                    logger.info("[%s] Touchdown detected (alt: %.2fm). Awaiting motor shutdown...", self.uav_id, self._telemetry.relative_altitude_m)
                elif time.time() - touchdown_time > 4.0:
                    logger.info("[%s] Sending final disarm confirmation...", self.uav_id)
                    self.disarm()
            self._sleep(0.3)

        logger.warning("[%s] Landing timeout reached. Alt: %.2f m", self.uav_id, self._telemetry.relative_altitude_m)
        if disarm_on_timeout:
            self.disarm()
        return not self._telemetry.armed

    def return_to_spawn(
        self,
        spawn_enu: Optional[Tuple[float, float, float]] = None,
        return_alt_m: float = 15.0,
        timeout_s: float = 90.0,
    ) -> bool:
        """
        Explicit return-to-spawn navigation.
        CRITICAL SAFETY RULE: Never use ArduPilot native RTL because UAVSim sets
        ArduPilot home at (0, 0, 0) in the forest center. We navigate explicitly
        to the manifest spawn coordinates on the vehicle's own pad,
        then command LAND.
        """
        target_spawn = spawn_enu or self.spawn_enu
        target_e, target_n, target_ground_z = target_spawn

        logger.info(
            "[%s] Executing Explicit Return-to-Spawn to ENU (%.1f, %.1f) at transit alt %.1f m...",
            self.uav_id, target_e, target_n, return_alt_m
        )

        # 1. Ensure GUIDED mode
        if self._telemetry.flight_mode != "GUIDED":
            self.set_mode("GUIDED", timeout_s=5.0)

        # 2. Transit to spawn pad coordinates
        arrived = self.goto_location_enu(
            east_m=target_e,
            north_m=target_n,
            up_m=return_alt_m,
            tolerance_m=2.0,
            timeout_s=timeout_s * 0.7,
        )

        # 3. Hover momentarily above the pad
        self.hover(duration_s=2.0)

        # 4. Land on pad
        land_ok = self.land(timeout_s=timeout_s * 0.3)
        return arrived and land_ok

    def rtl_to_home(self, spawn_enu: Tuple[float, float, float], pad_tolerance_m: float, sim_budget_s: float,
                    wall_cap_s: float) -> Tuple[str, str]:
        """
        Phase 1.2: ArduCopter's own RTL, verified. Returns (outcome, detail); only "LANDED_AT_SPAWN" is a success.
        "REFUSED": preconditions failed and NOTHING was sent, so the caller may use the guarded return instead.
        Preconditions: armed and airborne in GUIDED; a HOME_POSITION requested now lies within pad_tolerance_m of the
        manifest pad (RTL flies to home, and arming moves home). RTL is commanded once; the procedure then only watches.
        A mode the autopilot did not get from us (a failsafe LAND, an operator) ends it as OPERATOR_OVERRIDE.
        """
        t = self._telemetry
        if not (t.armed and t.relative_altitude_m > 0.5):
            return "REFUSED", "not armed and airborne"
        if t.flight_mode != "GUIDED":
            return "REFUSED", f"in {t.flight_mode}, not GUIDED"
        self.home_enu = None
        self.request_home_position()
        end = time.monotonic() + 5.0
        while self.home_enu is None and time.monotonic() < end:
            self.poll_telemetry(timeout_s=0.2)
            self._sleep(0.05)
        home = self.home_enu
        if home is None or not all(math.isfinite(c) for c in home):
            return "REFUSED", "home position not reported in the world frame"
        off = math.hypot(home[0] - spawn_enu[0], home[1] - spawn_enu[1])
        if not off <= pad_tolerance_m:
            return "REFUSED", f"home is {off:.1f} m from the pad"
        if not self.set_mode("RTL", timeout_s=10.0):
            self.poll_telemetry(timeout_s=1.0)
            mode = self._telemetry.flight_mode
            if mode == "GUIDED" and self._telemetry.armed:
                return "REFUSED", "RTL not confirmed; still GUIDED"
            return "OPERATOR_OVERRIDE", f"RTL not confirmed; vehicle in {mode}"
        sim0, wall0, far = self.autopilot_time_s, time.monotonic(), 0.0
        while True:
            self.poll_telemetry(timeout_s=0.2)
            t = self._telemetry
            d = math.hypot(t.local_x_m - spawn_enu[0], t.local_y_m - spawn_enu[1])
            if not t.armed:
                break
            if t.flight_mode != "RTL":
                return "OPERATOR_OVERRIDE", f"left RTL for {t.flight_mode} while armed, {d:.1f} m from the pad"
            if not self.world_frame_ok:
                return "LANDING_UNCONFIRMED", f"world frame lost: {self.world_frame_fault}"
            far = max(far, d)
            sim = None if sim0 is None or self.autopilot_time_s is None else self.autopilot_time_s - sim0
            if (sim is not None and sim > sim_budget_s) or time.monotonic() - wall0 > wall_cap_s:
                return "LANDING_UNCONFIRMED", f"still armed after {sim} simulated s, {d:.1f} m from the pad"
            self._sleep(0.2)
        t = self._telemetry
        d = math.hypot(t.local_x_m - spawn_enu[0], t.local_y_m - spawn_enu[1])
        if t.relative_altitude_m > 0.5:
            return "LANDING_UNCONFIRMED", f"disarmed at {t.relative_altitude_m:.2f} m above home"
        if d > pad_tolerance_m:
            return "LANDED_OFF_PAD", f"landed {d:.2f} m from the pad"
        return "LANDED_AT_SPAWN", f"RTL landed {d:.2f} m from the pad and disarmed"

    def return_to_spawn_guarded(self, spawn_enu=None, return_alt_m: float = 20.0, safe_zone=None, policy=None):
        """Phase 2C guarded return-to-spawn (see uavx.flight.guarded_rts). Returns an RtsResult."""
        from uavx.flight.guarded_rts import GuardedReturnToSpawn

        return GuardedReturnToSpawn(self, spawn_enu or self.spawn_enu, return_alt_m,
                                    safe_zone=safe_zone, policy=policy).run()

    def close(self) -> None:
        """Cleanly close MAVLink socket connection."""
        if self._conn:
            try:
                self._conn.close()
            except Exception:
                pass
            self._conn = None
        self._connected = False
        self._telemetry.connected = False
        logger.info("[%s] MAVLink connection closed.", self.uav_id)
