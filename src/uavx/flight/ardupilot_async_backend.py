"""
Async ArduPilot flight backend for SwarmOrchestrator (Phase 2B, single UAVSim vehicle).

Wraps the existing, field-tested blocking ArduPilotFlightInterface without rewriting it:

* Event loop safety: every pymavlink call runs on ONE dedicated worker thread per vehicle
  (pymavlink connections are not thread-safe), guarded by an asyncio.Lock, so the 10 Hz
  orchestrator loop is never blocked.
* Cancellation: if the awaiting coroutine is cancelled, the adapter's cooperative abort
  is raised so the worker thread leaves its loop at the next sleep (<= 0.3 s), the lock is
  released, and CancelledError propagates.
* Timeouts: each operation has an outer deadline; on expiry the same abort path is used
  and the call returns False with `last_error` set. Exceptions are logged, recorded in
  `last_error`, and reported as False (matching MAVSDKInterface's log-and-continue style).
* Frames: orchestrator lat/lon is a virtual frame (uavx.coordinates) whose local ENU is
  UAVSim world ENU. Telemetry is projected into that frame; the autopilot's real
  GLOBAL_POSITION_INT geo is kept in `true_geo`.
* Safety: return_to_launch() NEVER commands native RTL (UAVSim home = forest centre).
  It starts an explicit return-to-spawn to the manifest spawn pad and latches it, so later
  mission setpoints cannot pull the vehicle away. Arming never uses force.
"""

from __future__ import annotations

import asyncio
import dataclasses
import functools
import logging
import time
from concurrent.futures import ThreadPoolExecutor
from typing import Any, Callable, Dict, Optional, Tuple

from uavx.coordinates import GCS_ORIGIN_ALT, gps_to_local_xy, local_xy_to_gps
from uavx.flight.guarded_rts import RtsOutcome, RtsPolicy, RtsResult, SafeLandingZone
from uavx.flight.mavsdk_interface import UAVTelemetryState
from uavx.flight.uavsim_adapter import UAVSimVehicle
from uavx.safety.failsafe_audit import AUDIT_PARAMS, FailsafeAudit, audit_failsafes
from uavx.safety.speed_compliance import SpeedComplianceTracker, SpeedReport
from uavx.timebase import SimEnduranceModel, effective_battery_pct

logger = logging.getLogger(__name__)

# Fields owned by the orchestrator/backend, never overwritten by the telemetry sync.
_NOT_SYNCED = {"uav_id", "connected", "latitude_deg", "longitude_deg", "absolute_altitude_m",
               "home_latitude_deg", "home_longitude_deg", "home_altitude_m", "home_is_valid"}
_SYNC_FIELDS = tuple(f.name for f in dataclasses.fields(UAVTelemetryState) if f.name not in _NOT_SYNCED)

MIN_COMMAND_ALT_M = 5.0
ABORT_GRACE_S = 3.0
TAKEOFF_CLIMB_BUDGET_S = 30.0     # autopilot seconds (the adapter's original wall-clock value)
ARM_BUDGET_S = 30.0               # autopilot seconds; covers the 10 s accel-consistency window after boot
LAND_BUDGET_S = 60.0              # autopilot seconds
SPEED_CONFIG_WALL_S = 220.0       # up to 7 parameter operations, each with one retry
UNKNOWN_RTF = 0.1                 # assumed real-time factor before one has been measured
RTF_WINDOW_S = 3.0
RTS_HARD_CAP_S = 3600.0           # minimum outer wall-clock bound; the guarded procedure bounds each leg itself
RTS_SIM_BUDGET_S = 600.0          # simulated seconds a complete return may need, from the far corner of the forest
RTS_MAX_ATTEMPTS = 3              # a return that ended TELEMETRY_LOST commanded nothing, so it may restart
LINK_FRESH_WALL_S = 5.0           # same freshness rule as RtsPolicy.telemetry_stale_s
RTL_SIM_BUDGET_S = 300.0         # climb, return, loiter, descent at the slowest landing speed: autopilot seconds
AUDIT_WALL_S = 60.0               # the audit is informational: it must not delay a flight for long


class AsyncArduPilotBackend:
    """FlightBackend implementation for one UAVSim ArduPilot vehicle."""

    uses_native_rtl = False

    def __init__(
        self,
        vehicle: UAVSimVehicle,
        uav_id: Optional[str] = None,
        return_alt_m: float = 20.0,
        max_altitude_m: float = 100.0,
        max_speed_mps: float = 5.0,
        telemetry_period_s: float = 0.2,
        interface: Any = None,
        safe_landing_zone: Optional[SafeLandingZone] = None,
        rts_policy: Optional[RtsPolicy] = None,
        speed_tolerance_mps: float = 0.0,
        speed_margin_mps: float = 0.0,
        max_flight_time_s: float = 1200.0,
        companion_heartbeat_sysid: Optional[int] = None,
        world_origin_geo: Optional[Tuple[float, float]] = None,
        native_rtl_tolerance_m: Optional[float] = None,
        predictive_warn: bool = False,
    ):
        self.vehicle = vehicle
        self.uav_id = uav_id or vehicle.name
        self.spawn_enu: Tuple[float, float, float] = tuple(float(c) for c in vehicle.spawn_enu[:3])  # type: ignore[assignment]
        self.predictive_warn = predictive_warn
        self.return_alt_m = float(return_alt_m)
        self.max_altitude_m = float(max_altitude_m)
        self.max_speed_mps = float(max_speed_mps)
        self.telemetry_period_s = float(telemetry_period_s)

        if interface is None:
            # Imported lazily so the module (and its tests) do not require pymavlink unless used.
            from uavx.flight.ardupilot_interface import ArduPilotFlightInterface

            interface = ArduPilotFlightInterface(
                uav_id=self.uav_id,
                sysid=int(vehicle.sysid),
                mavlink_endpoint=vehicle.mavlink_endpoint,
                spawn_enu=self.spawn_enu,
                camera_topic=vehicle.camera_ros_topic,
                max_speed_mps=max_speed_mps,
            )
        self.iface = interface

        # Speed: the limit is the rule, the command sits below it by a margin (see speed_compliance.py).
        self.speed_limit_mps = float(max_speed_mps)
        self.speed_command_mps = max(0.1, self.speed_limit_mps - float(speed_margin_mps))
        self.speed_tracker = SpeedComplianceTracker(self.speed_limit_mps, speed_tolerance_mps, self.speed_command_mps)
        if hasattr(self.iface, "enable_speed_governor"):
            self.iface.enable_speed_governor(self.speed_command_mps, self.speed_tracker)
        self.endurance = SimEnduranceModel(max_flight_time_s)
        self.mission_target_enu: Optional[Tuple[float, float, float]] = None

        self.state = UAVTelemetryState(uav_id=self.uav_id)
        self.true_geo: Tuple[float, float, float] = (0.0, 0.0, 0.0)
        self.last_error: Optional[str] = None
        self.rts_requested = False
        self.rts_result: Optional[bool] = None
        self.rts_outcome: Optional[RtsResult] = None
        self.safe_landing_zone = safe_landing_zone
        # Energy-aware by default; a policy passed in explicitly is used exactly as given.
        self.rts_policy = rts_policy or RtsPolicy(endurance_s=float(max_flight_time_s),
                                                  cruise_speed_mps=self.speed_command_mps,
                                                  predictive_warn=predictive_warn)
        self._rts_attempts = 0
        self.forced_land_requested = False
        self.companion_heartbeat_sysid = companion_heartbeat_sysid
        if companion_heartbeat_sysid is not None:
            self.iface.enable_companion_heartbeat(companion_heartbeat_sysid)
        if world_origin_geo is not None:
            self.iface.enable_world_frame(*world_origin_geo)
        # Phase 1.2: end with ArduCopter's own RTL when its preconditions are verified (None = never, as before)
        self.native_rtl_tolerance_m = native_rtl_tolerance_m
        self.return_record: Optional[Dict[str, Any]] = None
        self.failsafe_audit: Optional[FailsafeAudit] = None
        self._audit_params: dict = {}
        self.rtf_estimate: Optional[float] = None
        self._rtf_anchor: Optional[Tuple[float, float]] = None   # (monotonic wall, autopilot time)

        self._executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix=f"mavlink-{self.uav_id}")
        self._io_lock: Optional[asyncio.Lock] = None
        self._telemetry_task: Optional[asyncio.Task] = None
        self._rts_task: Optional[asyncio.Task] = None
        self._closed = False
        self._set_home_from_spawn()

    # ------------------------------------------------------------------ helpers
    @property
    def io_lock(self) -> asyncio.Lock:
        if self._io_lock is None:
            self._io_lock = asyncio.Lock()
        return self._io_lock

    def _set_home_from_spawn(self) -> None:
        lat, lon = local_xy_to_gps(self.spawn_enu[0], self.spawn_enu[1])
        self.state.home_latitude_deg = lat
        self.state.home_longitude_deg = lon
        self.state.home_altitude_m = GCS_ORIGIN_ALT + self.spawn_enu[2]
        self.state.home_is_valid = True

    def _sync_state(self) -> None:
        """Copy the adapter snapshot into self.state and project into the orchestrator frame."""
        src = self.iface.telemetry
        for name in _SYNC_FIELDS:
            setattr(self.state, name, getattr(src, name))
        self.true_geo = (src.latitude_deg, src.longitude_deg, src.absolute_altitude_m)
        lat, lon = local_xy_to_gps(src.local_x_m, src.local_y_m)
        self.state.latitude_deg = lat
        self.state.longitude_deg = lon
        self.state.absolute_altitude_m = GCS_ORIGIN_ALT + src.relative_altitude_m
        self._update_rtf()
        # Effective battery: autopilot report capped by a simulation-time endurance model.
        self.endurance.update(getattr(self.iface, "autopilot_time_s", None), bool(src.armed and src.relative_altitude_m > 0.5))
        self.iface.modelled_battery_pct = self.endurance.remaining_pct
        self.state.battery_percentage = effective_battery_pct(src.battery_percentage, self.endurance.remaining_pct)

    # ------------------------------------------------------------------ clocks and evidence
    @property
    def sim_time_s(self) -> Optional[float]:
        """The vehicle's own autopilot clock, which follows the lock-stepped simulation."""
        return getattr(self.iface, "autopilot_time_s", None)

    def rx_age_s(self, kind: str) -> Optional[float]:
        fn = getattr(self.iface, "rx_age_s", None)
        return fn(kind) if fn else None

    @property
    def link_fresh(self) -> bool:
        age = self.rx_age_s("position")
        return age is not None and age <= LINK_FRESH_WALL_S

    @property
    def rts_retry_available(self) -> bool:
        return self._rts_attempts < RTS_MAX_ATTEMPTS

    def update_failsafe_audit(self) -> Optional[FailsafeAudit]:
        """Re-evaluate from the parameters already read and the latest home report. Logs each finding once."""
        if not self._audit_params:
            return self.failsafe_audit
        previous = set(self.failsafe_audit.critical_findings) if self.failsafe_audit else set()
        self.failsafe_audit = audit_failsafes(self._audit_params, getattr(self.iface, "home_enu", None),
                                              self.spawn_enu, self.companion_heartbeat_sysid)
        for finding in self.failsafe_audit.critical_findings:
            if finding not in previous:
                logger.critical("[%s] FAILSAFE AUDIT: %s", self.uav_id, finding)
        return self.failsafe_audit

    async def _run_failsafe_audit(self) -> None:
        self._audit_params, self.failsafe_audit = {}, None      # an earlier reading is never reused as today's
        if not hasattr(self.iface, "read_params"):
            return
        params = await self._command("failsafe_audit", self.iface.read_params, AUDIT_PARAMS, deadline_s=AUDIT_WALL_S)
        if isinstance(params, dict):
            self._audit_params = params
            audit = self.update_failsafe_audit()
            logger.info("[%s] Failsafe audit: dead reckoning %s, link loss %s, battery %s; %s", self.uav_id,
                        audit.dead_reckoning, audit.link_loss, audit.battery, params)
        else:   # never block a flight on an informational read
            logger.warning("[%s] Failsafe audit incomplete: %s", self.uav_id, self.last_error)

    async def link_failsafe_drill(self) -> Dict[str, Any]:
        """E-D1 disarmed drill (ArduPilotFlightInterface.link_failsafe_drill). Anything but a clean result fails."""
        if not hasattr(self.iface, "link_failsafe_drill"):
            return {"ok": False, "detail": "this interface has no drill"}
        result = await self._command("link_failsafe_drill", self.iface.link_failsafe_drill, deadline_s=400.0)
        return result if isinstance(result, dict) else {"ok": False, "detail": f"drill did not complete: {self.last_error}"}

    def speed_report(self) -> SpeedReport:
        return self.speed_tracker.report()

    @property
    def speed_governor_status(self) -> str:
        return getattr(self.iface, "speed_governor_status", "UNKNOWN")

    def _update_rtf(self) -> None:
        """Real-time factor = autopilot (simulation) seconds per wall second, over a sliding window."""
        ap = getattr(self.iface, "autopilot_time_s", None)
        if ap is None:
            return
        now = time.monotonic()
        if self._rtf_anchor is None or ap < self._rtf_anchor[1]:
            self._rtf_anchor = (now, ap)
            return
        dt_wall = now - self._rtf_anchor[0]
        if dt_wall >= RTF_WINDOW_S:
            self.rtf_estimate = (ap - self._rtf_anchor[1]) / dt_wall
            self._rtf_anchor = (now, ap)

    def wall_seconds_for(self, autopilot_s: float) -> float:
        """Wall-clock time an autopilot-time budget needs at the measured (or assumed) real-time factor."""
        rtf = self.rtf_estimate if self.rtf_estimate else UNKNOWN_RTF
        return autopilot_s / min(max(rtf, self.rts_policy.rtf_floor), 1.0)

    def _clamp_alt(self, altitude_m: float) -> float:
        rel = altitude_m - GCS_ORIGIN_ALT if altitude_m > 200.0 else altitude_m  # same rule as MAVSDKInterface
        return min(max(MIN_COMMAND_ALT_M, rel), self.max_altitude_m)

    async def _run_blocking(self, op: str, fn: Callable[..., Any], *args: Any, deadline_s: float, **kwargs: Any) -> Any:
        """
        Run a blocking adapter call on the vehicle's worker thread.
        Raises asyncio.TimeoutError on deadline, CancelledError on cancellation (both abort the
        thread first). Other exceptions from `fn` propagate to the caller.
        """
        if self._closed:
            raise RuntimeError(f"[{self.uav_id}] backend is disconnected")
        loop = asyncio.get_running_loop()
        async with self.io_lock:
            self.iface.clear_abort()
            fut = loop.run_in_executor(self._executor, functools.partial(fn, *args, **kwargs))
            # Always mark the outcome retrieved, so an aborted call never logs "exception never retrieved".
            fut.add_done_callback(lambda f: f.cancelled() or f.exception())
            try:
                try:
                    # asyncio.wait never cancels `fut` (an executor thread cannot be cancelled anyway).
                    deadline = loop.time() + deadline_s
                    done = set()
                    while not done and loop.time() < deadline:
                        done, _ = await asyncio.wait({fut}, timeout=min(0.01, max(0.0, deadline - loop.time())))
                except asyncio.CancelledError:
                    await self._abort_and_drain(fut, op, "cancelled", deadline_s)
                    raise
                if not done:
                    await self._abort_and_drain(fut, op, "timed out", deadline_s)
                    raise asyncio.TimeoutError(f"{op} exceeded {deadline_s:.1f}s")
                return fut.result()
            finally:
                self._sync_state()

    async def _abort_and_drain(self, fut: "asyncio.Future[Any]", op: str, kind: str, deadline_s: float) -> None:
        """Signal the worker loop to stop and give it a short grace period to return."""
        logger.warning("[%s] %s %s (deadline %.1fs); aborting worker loop", self.uav_id, op, kind, deadline_s)
        self.iface.request_abort()
        loop = asyncio.get_running_loop()
        deadline = loop.time() + ABORT_GRACE_S
        while not fut.done() and loop.time() < deadline:
            await asyncio.wait({fut}, timeout=min(0.01, max(0.0, deadline - loop.time())))
        if not fut.done():
            # e.g. pymavlink wait_heartbeat() inside connect() is not abortable. The single-worker
            # executor still serialises the link: later calls queue behind this one.
            logger.error("[%s] %s did not stop within %.1fs of abort; later commands will queue behind it",
                         self.uav_id, op, ABORT_GRACE_S)

    async def _command(self, op: str, fn: Callable[..., Any], *args: Any, deadline_s: float, **kwargs: Any) -> Any:
        """_run_blocking with log-and-report error handling (cancellation always propagates)."""
        try:
            result = await self._run_blocking(op, fn, *args, deadline_s=deadline_s, **kwargs)
            self.last_error = None
            return result
        except asyncio.CancelledError:
            self.last_error = f"{op}: cancelled"
            raise
        except asyncio.TimeoutError:
            self.last_error = f"{op}: timed out after {deadline_s:.1f}s"
        except Exception as e:  # noqa: BLE001
            self.last_error = f"{op}: {type(e).__name__}: {e}"
        logger.error("[%s] %s", self.uav_id, self.last_error)
        return False

    # ---------------------------------------------------------------- lifecycle
    async def connect(self, timeout_s: float = 30.0) -> bool:
        """Bind the manifest endpoint, wait for heartbeat, and verify the manifest sysid."""
        ok = await self._command("connect", self.iface.connect, timeout_s, deadline_s=timeout_s + 5.0)
        if not ok:
            self.state.connected = False
            return False
        observed = getattr(self.iface, "_target_system", None)
        if observed != int(self.vehicle.sysid):
            mismatch = f"connect: SYSID_MISMATCH expected {self.vehicle.sysid}, observed {observed}"
            logger.error("[%s] %s; refusing to command this link", self.uav_id, mismatch)
            await self._command("close", self.iface.close, deadline_s=5.0)
            self.last_error = mismatch  # set after close(), which would otherwise clear it
            self.state.connected = False
            return False
        self.state.connected = True
        self._telemetry_task = asyncio.create_task(self._telemetry_loop(), name=f"telemetry-{self.uav_id}")
        logger.info("[%s] ArduPilot backend connected (sysid %d, endpoint %s)",
                    self.uav_id, self.vehicle.sysid, self.vehicle.mavlink_endpoint)
        return True

    async def _telemetry_loop(self) -> None:
        """Poll MAVLink when the link is idle; always refresh the snapshot (long commands poll too)."""
        while not self._closed:
            try:
                if not self.io_lock.locked():
                    await self._run_blocking("poll_telemetry", self.iface.poll_telemetry, 0.05, deadline_s=2.0)
                else:
                    self._sync_state()
            except asyncio.CancelledError:
                raise
            except Exception as e:  # noqa: BLE001
                logger.debug("[%s] telemetry poll error: %s", self.uav_id, e)
            await asyncio.sleep(min(self.telemetry_period_s, 0.05))

    async def disconnect(self) -> None:
        if self._rts_task and not self._rts_task.done():
            logger.warning("[%s] Disconnect requested during return-to-spawn; aborting it", self.uav_id)
            self._rts_task.cancel()
            await asyncio.gather(self._rts_task, return_exceptions=True)
        if self._telemetry_task:
            self._telemetry_task.cancel()
            await asyncio.gather(self._telemetry_task, return_exceptions=True)
            self._telemetry_task = None
        if not self._closed:
            await self._command("close", self.iface.close, deadline_s=5.0)
            self._closed = True
            self._executor.shutdown(wait=False)
        self.state.connected = False
        logger.info("[%s] ArduPilot backend disconnected.", self.uav_id)

    # ----------------------------------------------------------------- commands
    async def takeoff(self, altitude_m: float = 15.0) -> bool:
        """GUIDED -> arm (pre-arm checks active, never forced) -> NAV_TAKEOFF -> wait for altitude."""
        target = self._clamp_alt(altitude_m)
        if hasattr(self.iface, "configure_speed_limits"):
            config = await self._command("configure_speed_limits", self.iface.configure_speed_limits,
                                         self.speed_command_mps, deadline_s=SPEED_CONFIG_WALL_S)
            if not config or not config.ok:
                detail = f"{config.status}: {config.detail}" if config else self.last_error
                self.last_error = f"takeoff refused, speed limit not verified: {detail}"
                if not self.predictive_warn:
                    logger.error("[%s] %s", self.uav_id, self.last_error)
                    return False
                logger.warning("[%s] Predictive pre-arm warning (mission continues): %s", self.uav_id, self.last_error)
            else:
                logger.info("[%s] Speed limit configured: %s (%s); commanded %.2f m/s, limit %.2f m/s",
                            self.uav_id, config.status, config.detail, self.speed_command_mps, self.speed_limit_mps)
        await self._run_failsafe_audit()
        # The climb is bounded in autopilot time. The wall-clock figures below are only hard caps,
        # computed at the slowest supported real-time factor, because RTF can change during the climb.
        climb_cap_s = TAKEOFF_CLIMB_BUDGET_S / self.rts_policy.rtf_floor
        arm_cap_s = max(45.0, self.wall_seconds_for(ARM_BUDGET_S))
        ok = bool(await self._command("takeoff", self.iface.takeoff, target,
                                      deadline_s=climb_cap_s + arm_cap_s + 25.0,
                                      timeout_s=climb_cap_s, force_arm=False, arm_timeout_s=arm_cap_s,
                                      sim_budget_s=TAKEOFF_CLIMB_BUDGET_S))
        if ok and hasattr(self.iface, "request_home_position"):
            # Arming can move home, so only a reading from now on says where RTL would actually go.
            await self._command("request_home", self.iface.request_home_position, deadline_s=5.0)
        return ok

    async def point_camera_nadir(self) -> bool:
        """Point the camera straight down. Not a guidance command, so it is allowed in every mode."""
        if not hasattr(self.iface, "point_camera_nadir"):
            return False
        await self._command("point_camera", self.iface.point_camera_nadir, deadline_s=10.0)
        return True

    def _guidance_allowed(self, op: str) -> bool:
        if self.rts_requested:
            logger.debug("[%s] %s ignored: return-to-spawn is latched", self.uav_id, op)
            return False
        mode = self.iface.telemetry.flight_mode  # adapter snapshot is the authority (state may lag a sync)
        if mode != "GUIDED":
            # Never silently switch modes (e.g. out of LAND) to follow a mission setpoint.
            logger.warning("[%s] %s ignored: vehicle in %s, not GUIDED", self.uav_id, op, mode)
            return False
        return True

    async def goto_location(self, latitude_deg: float, longitude_deg: float,
                            altitude_m: float, yaw_deg: float = 0.0) -> bool:
        """Non-blocking GUIDED setpoint (same fire-and-forget semantics as MAVSDKInterface)."""
        if not self._guidance_allowed("goto_location"):
            return False
        east, north = gps_to_local_xy(latitude_deg, longitude_deg)
        up = self._clamp_alt(altitude_m)
        self.mission_target_enu = (east, north, up)
        # yaw is not forced: the orchestrator always passes the default 0.0, which would spin the airframe.
        return bool(await self._command("goto_location", self.iface.send_position_target_enu,
                                        east, north, up, None, deadline_s=2.0))

    async def hold(self) -> bool:
        """Hold position: GUIDED setpoint at the current position (as ArduPilotFlightInterface.hover)."""
        if not self._guidance_allowed("hold"):
            return False
        s = self.iface.telemetry
        self.mission_target_enu = None
        return bool(await self._command("hold", self.iface.send_position_target_enu,
                                        s.local_x_m, s.local_y_m, max(s.local_z_m, 2.0), None, deadline_s=2.0))

    async def land(self) -> bool:
        """Land at the CURRENT position (explicit request only; shutdown uses return_to_spawn)."""
        wall_s = max(LAND_BUDGET_S, self.wall_seconds_for(LAND_BUDGET_S))
        return bool(await self._command("land", self.iface.land, deadline_s=wall_s + 15.0, timeout_s=wall_s,
                                        disarm_on_timeout=False))

    async def disarm(self) -> bool:
        """Request a normal, non-forced disarm."""
        return bool(await self._command("disarm", self.iface.disarm, deadline_s=2.0))

    async def land_if_open_ground(self) -> bool:
        """
        Failsafe landing: LAND in place only when the last CONFIRMED position is in the manifest-derived
        open-ground zone. Over the forest or with no zone it commands nothing and returns False.
        """
        if self.predictive_warn:
            logger.warning("[%s] In-place landing suppressed; continuing to own pad", self.uav_id)
            return await self.return_to_launch()
        s = self.iface.telemetry
        zone = self.safe_landing_zone
        if zone is None or not getattr(self.iface, "position_received", False) or not zone.contains(s.local_x_m, s.local_y_m):
            logger.critical("[%s] No landing commanded: position (%.1f, %.1f) is not confirmed open ground. "
                            "OPERATOR ACTION REQUIRED", self.uav_id, s.local_x_m, s.local_y_m)
            return False
        self.rts_requested = True   # latches mission guidance off
        logger.warning("[%s] Failsafe LAND at (%.1f, %.1f): confirmed open ground", self.uav_id, s.local_x_m, s.local_y_m)
        return bool(await self._command("failsafe_land", self.iface.set_mode, "LAND", deadline_s=20.0, timeout_s=15.0))

    async def forced_land(self) -> bool:
        """
        Critical battery and no transit possible: controlled descent wherever the vehicle is. This is the
        one landing allowed on unconfirmed terrain, because the alternative is a fall when the battery
        empties. An operator's mode is still never overridden, and native RTL is never used.
        """
        if self.predictive_warn:
            logger.warning("[%s] Forced in-place landing suppressed; continuing to own pad", self.uav_id)
            return await self.return_to_launch()
        mode = self.iface.telemetry.flight_mode
        if mode != "GUIDED":
            logger.critical("[%s] Forced descent not commanded: vehicle in %s, not ours to change", self.uav_id, mode)
            return False
        self.rts_requested = True
        self.forced_land_requested = True
        s = self.iface.telemetry
        logger.critical("[%s] FORCED DESCENT at (%.1f, %.1f); terrain not confirmed. OPERATOR ATTENTION",
                        self.uav_id, s.local_x_m, s.local_y_m)
        return bool(await self._command("forced_land", self.iface.set_mode, "LAND", deadline_s=20.0, timeout_s=15.0))

    async def return_to_launch(self) -> bool:
        """
        UAVSim-safe "go home": start explicit return-to-spawn (manifest spawn pad) in the background
        and return immediately, like MAVSDK's RTL command. Native ArduPilot RTL only with native_rtl_tolerance_m.
        """
        # TELEMETRY_LOST means the procedure stopped commanding, not that the vehicle is safe: try again
        # once the link is back. Every other outcome is final.
        if (self._rts_task is not None and self._rts_task.done() and self.rts_outcome is not None
                and self.rts_outcome.outcome == RtsOutcome.TELEMETRY_LOST
                and self.rts_retry_available and self.link_fresh):
            logger.warning("[%s] Link is back after %s; restarting return-to-spawn (attempt %d of %d)",
                           self.uav_id, self.rts_outcome.detail, self._rts_attempts + 1, RTS_MAX_ATTEMPTS)
            self._rts_task = None
        if self._rts_task is None:
            self._rts_attempts += 1
            self.rts_requested = True
            logger.info("[%s] return_to_launch -> explicit return-to-spawn to %s (native RTL disabled)",
                        self.uav_id, self.spawn_enu)
            self._rts_task = asyncio.create_task(self._return_to_spawn_once(), name=f"rts-{self.uav_id}")
        return True

    async def return_to_spawn(self) -> bool:
        """Start (if needed) and wait for the explicit return-to-spawn + landing."""
        await self.return_to_launch()
        assert self._rts_task is not None
        return bool(await asyncio.shield(self._rts_task))

    async def _return_to_spawn_once(self) -> bool:
        if self.native_rtl_tolerance_m is not None and hasattr(self.iface, "rtl_to_home"):
            wall = max(RTS_HARD_CAP_S, RTL_SIM_BUDGET_S / self.rts_policy.rtf_floor)
            started = time.time()
            got = await self._command("rtl", self.iface.rtl_to_home, self.spawn_enu, self.native_rtl_tolerance_m,
                                      RTL_SIM_BUDGET_S, wall, deadline_s=wall + 30.0)
            outcome, detail = got if isinstance(got, tuple) else ("LANDING_UNCONFIRMED", f"procedure ended: {self.last_error}")
            self.return_record = {"method": "RTL", "outcome": outcome, "detail": detail, "started_epoch_s": round(started, 3),
                                  "ended_epoch_s": round(time.time(), 3)}
            if outcome != "REFUSED":
                self.rts_outcome = RtsResult(RtsOutcome(outcome), detail)
                self.rts_result = self.rts_outcome.ok
                (logger.info if self.rts_result else logger.error)("[%s] RTL finished: %s (%s)", self.uav_id, outcome, detail)
                return self.rts_result
            logger.error("[%s] RTL refused before sending (%s): guarded return to the pad instead", self.uav_id, detail)
            self.return_record["method"] = "GUIDED_FALLBACK"
        result = await self._command(
            "return_to_spawn", self.iface.return_to_spawn_guarded,
            # Sized for the slowest supported real-time factor. 3600 s remains the minimum.
            deadline_s=max(RTS_HARD_CAP_S, RTS_SIM_BUDGET_S / self.rts_policy.rtf_floor),
            spawn_enu=self.spawn_enu, return_alt_m=self.return_alt_m,
            safe_zone=self.safe_landing_zone, policy=self.rts_policy,
        )
        if isinstance(result, RtsResult):
            self.rts_outcome = result
        else:  # timed out, cancelled-by-deadline or raised: _command already set last_error
            self.rts_outcome = RtsResult(RtsOutcome.LANDING_UNCONFIRMED if self.iface.telemetry.armed
                                         else RtsOutcome.NOT_AIRBORNE, f"procedure did not complete: {self.last_error}")
        self.rts_result = self.rts_outcome.ok
        log = logger.info if self.rts_result else logger.error
        log("[%s] return-to-spawn finished: %s (%s)", self.uav_id, self.rts_outcome.outcome.value, self.rts_outcome.detail)
        return self.rts_result
