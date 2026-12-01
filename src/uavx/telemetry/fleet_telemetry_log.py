"""
Phase 2F-1c-A: mission-side periodic telemetry log, one CSV per vehicle (multi-UAV ArduPilot only).

Evidence only. Nothing here commands a vehicle or feeds a control decision. Every row of a vehicle's file is built from
THAT vehicle's backend object alone and carries the identity it was bound with; another vehicle's telemetry is never
substituted. Rows are flushed as they are written, so a crash or a lost worker keeps everything up to the last sample.

Columns (see ROW_FIELDS):
  timing        utc, wall_epoch_s, mono_s
  identity      vehicle, expected_sysid, bound_sysid, identity_ok
  phase         fleet_phase (orchestrator), vehicle_phase (CLIMB, HOLD, LEG, DWELL, RETURN, LANDING, ...)
  position      lat_deg, lon_deg (the vehicle's own GLOBAL_POSITION_INT), rel_alt_m, enu_x_m, enu_y_m
                (LOCAL_POSITION_NED in the mission frame), ground_speed_mps
  state         armed, flight_mode, landed_state_raw (EXTENDED_SYS_STATE; empty = never received)
  battery       battery_autopilot_raw (SYS_STATUS.battery_remaining; -1 = autopilot unknown; empty = never),
                battery_effective_pct (what the mission's safety logic uses)
  gps           gps_fix
  freshness     *_age_s for position, global_position, heartbeat, gps, battery, extended_sys_state (empty = never)
  validity      VALID, or every reason it is not, joined by '|'
"""
from __future__ import annotations

import asyncio
import csv
import logging
import math
import os
import time
from datetime import datetime, timezone
from typing import Any, Callable, Dict, List, Optional

logger = logging.getLogger(__name__)

# Same values the flight code uses (asserted equal in the tests, so they cannot drift apart silently):
FRESH_WALL_S = 5.0          # ardupilot_async_backend.LINK_FRESH_WALL_S == guarded_rts.RtsPolicy.telemetry_stale_s
BATTERY_FRESH_WALL_S = 30.0  # failsafe_policy.FailsafePolicy.battery_stale_wall_s
GPS_MIN_FIX = 3             # failsafe_policy.FailsafePolicy.gps_min_fix

AGE_KINDS = ("position", "global_position", "heartbeat", "gps", "battery", "extended_sys_state", "attitude")
ROW_FIELDS = (
    ["utc", "wall_epoch_s", "mono_s", "vehicle", "expected_sysid", "bound_sysid", "identity_ok",
     "fleet_phase", "vehicle_phase", "lat_deg", "lon_deg", "rel_alt_m", "enu_x_m", "enu_y_m", "ground_speed_mps", "roll_deg", "pitch_deg",
     "armed", "flight_mode", "landed_state_raw", "battery_autopilot_raw", "battery_effective_pct", "gps_fix"]
    + [f"{k}_age_s" for k in AGE_KINDS]
    + ["validity"]
)
EVENT_FIELDS = ["utc", "wall_epoch_s", "mono_s", "vehicle", "from_phase", "to_phase", "fleet_phase"]


def _utc(ts: float) -> str:
    return datetime.fromtimestamp(ts, timezone.utc).isoformat(timespec="milliseconds")


def _fmt(value: Any, digits: int = 3) -> Any:
    if value is None:
        return ""
    if isinstance(value, bool):
        return int(value)
    if isinstance(value, float):
        return "" if not math.isfinite(value) else round(value, digits)
    return value


def gps_fix_number(fix_text: Any) -> Optional[int]:
    """'FIX_3' -> 3; anything unreadable -> None (UNKNOWN, never 0 by assumption)."""
    text = str(fix_text or "").replace("FIX_", "")
    return int(text) if text.isdigit() else None


def sample_vehicle(name: str, expected_sysid: int, backend: Any, fleet_phase: str, vehicle_phase: str,
                   wall: Optional[float] = None, mono: Optional[float] = None) -> Dict[str, Any]:
    """One row for ONE vehicle, from that vehicle's own backend only."""
    wall = time.time() if wall is None else wall
    mono = time.monotonic() if mono is None else mono
    st = backend.state
    iface = getattr(backend, "iface", None)
    bound = getattr(iface, "_target_system", None)
    declared = getattr(getattr(backend, "vehicle", None), "sysid", None)
    identity_ok = (bound == expected_sysid and (declared is None or int(declared) == expected_sysid)
                   and getattr(backend, "uav_id", name) == name)
    ages = {k: (backend.rx_age_s(k) if hasattr(backend, "rx_age_s") else None) for k in AGE_KINDS}
    geo = getattr(backend, "true_geo", None)
    lat, lon = (geo[0], geo[1]) if geo else (None, None)
    fix = gps_fix_number(getattr(st, "gps_fix_type", None))
    vn = getattr(st, "velocity_ned", None)
    speed = getattr(st, "ground_speed_m_s", None)
    if (speed is None or speed == 0.0) and vn:
        speed = math.hypot(vn[0], vn[1])

    reasons: List[str] = []
    if not identity_ok:
        reasons.append("IDENTITY_MISMATCH")
    for kind, limit in (("position", FRESH_WALL_S), ("heartbeat", FRESH_WALL_S), ("gps", FRESH_WALL_S)):
        age = ages[kind]
        if age is None:
            reasons.append(f"NO_{kind.upper()}")
        elif age > limit:
            reasons.append(f"STALE_{kind.upper()}")
    if fix is None or fix < GPS_MIN_FIX:
        reasons.append("NO_GPS_FIX")
    if not all(isinstance(c, (int, float)) and math.isfinite(c)
               for c in (st.local_x_m, st.local_y_m, st.relative_altitude_m)):
        reasons.append("POSITION_NOT_FINITE")
    return {
        "utc": _utc(wall), "wall_epoch_s": round(wall, 3), "mono_s": round(mono, 3), "vehicle": name,
        "expected_sysid": expected_sysid, "bound_sysid": _fmt(bound), "identity_ok": int(identity_ok),
        "fleet_phase": fleet_phase, "vehicle_phase": vehicle_phase,
        "lat_deg": _fmt(lat, 7), "lon_deg": _fmt(lon, 7), "rel_alt_m": _fmt(float(st.relative_altitude_m)),
        "enu_x_m": _fmt(float(st.local_x_m)), "enu_y_m": _fmt(float(st.local_y_m)), "ground_speed_mps": _fmt(speed),
        "roll_deg": _fmt(getattr(st, "roll_deg", None)), "pitch_deg": _fmt(getattr(st, "pitch_deg", None)),
        "armed": int(bool(st.armed)), "flight_mode": st.flight_mode,
        "landed_state_raw": _fmt(getattr(iface, "landed_state_raw", None)),
        "battery_autopilot_raw": _fmt(getattr(iface, "battery_remaining_raw", None)),
        "battery_effective_pct": _fmt(float(st.battery_percentage), 1), "gps_fix": _fmt(fix),
        **{f"{k}_age_s": _fmt(v) for k, v in ages.items()},
        "validity": "VALID" if not reasons else "|".join(reasons),
    }


class FleetTelemetryLog:
    """Periodic per-vehicle CSV writer plus a per-vehicle phase-transition log. Start once, stop once."""

    def __init__(self, out_dir: str, vehicles: Dict[str, int], backends: Callable[[], Dict[str, Any]],
                 fleet_phase: Callable[[], str], vehicle_phase: Callable[[str], str], period_s: float = 0.5):
        self.out_dir = out_dir
        self.vehicles = dict(vehicles)            # name -> expected sysid (verified identity)
        self._backends, self._fleet_phase, self._vehicle_phase = backends, fleet_phase, vehicle_phase
        self.period_s = float(period_s)
        self.paths = {name: os.path.join(out_dir, f"telemetry_{name}.csv") for name in self.vehicles}
        self.events_path = os.path.join(out_dir, "vehicle_phase_events.csv")
        self.rows: Dict[str, int] = {name: 0 for name in self.vehicles}
        self.invalid_rows: Dict[str, int] = {name: 0 for name in self.vehicles}
        self.missing_backend: Dict[str, int] = {name: 0 for name in self.vehicles}
        self.errors = 0
        self._last_phase: Dict[str, Optional[str]] = {name: None for name in self.vehicles}
        self._files: Dict[str, Any] = {}
        self._writers: Dict[str, Any] = {}
        self._task: Optional[asyncio.Task] = None
        self._stop: Optional[asyncio.Event] = None
        self.started_utc: Optional[str] = None
        self.stopped_utc: Optional[str] = None

    def _open(self) -> None:
        os.makedirs(self.out_dir, exist_ok=True)
        for name, path in list(self.paths.items()) + [("__events__", self.events_path)]:
            fh = open(path, "w", newline="", buffering=1)        # line-buffered: each row reaches the disk at once
            writer = csv.DictWriter(fh, fieldnames=EVENT_FIELDS if name == "__events__" else ROW_FIELDS)
            writer.writeheader()
            self._files[name], self._writers[name] = fh, writer

    def sample_once(self) -> None:
        backends = self._backends()
        fleet_phase = self._fleet_phase()
        wall, mono = time.time(), time.monotonic()
        for name, sysid in self.vehicles.items():
            backend = backends.get(name)
            if backend is None:
                self.missing_backend[name] += 1      # never substitute: no backend, no row
                continue
            try:
                phase = self._vehicle_phase(name)
                row = sample_vehicle(name, sysid, backend, fleet_phase, phase, wall, mono)
            except Exception as exc:  # noqa: BLE001  (evidence must never stop the mission)
                self.errors += 1
                logger.error("[%s] telemetry log sample failed: %r", name, exc)
                continue
            self._writers[name].writerow(row)
            self.rows[name] += 1
            if row["validity"] != "VALID":
                self.invalid_rows[name] += 1
            if phase != self._last_phase[name]:
                self._writers["__events__"].writerow({
                    "utc": row["utc"], "wall_epoch_s": row["wall_epoch_s"], "mono_s": row["mono_s"], "vehicle": name,
                    "from_phase": self._last_phase[name] or "", "to_phase": phase, "fleet_phase": fleet_phase})
                self._last_phase[name] = phase

    async def _loop(self) -> None:
        while not self._stop.is_set():
            self.sample_once()
            try:
                await asyncio.wait_for(self._stop.wait(), timeout=self.period_s)
            except asyncio.TimeoutError:
                pass

    def start(self) -> None:
        if self._task is not None:
            return
        self._open()
        self.started_utc = _utc(time.time())
        self._stop = asyncio.Event()
        self._task = asyncio.create_task(self._loop(), name="fleet-telemetry-log")
        logger.info("Fleet telemetry log started (every %.2fs): %s", self.period_s, sorted(self.paths.values()))

    async def stop(self) -> None:
        if self._task is None:
            return
        self._stop.set()
        await asyncio.gather(self._task, return_exceptions=True)
        self._task = None
        self.sample_once()                                        # final state, after recovery confirmation
        for fh in self._files.values():
            fh.close()
        self._files.clear()
        self.stopped_utc = _utc(time.time())
        logger.info("Fleet telemetry log stopped: rows %s, invalid %s", self.rows, self.invalid_rows)

    def summary(self) -> Dict[str, Any]:
        return {"files": dict(self.paths), "phase_events": self.events_path, "period_s": self.period_s,
                "rows": dict(self.rows), "invalid_rows": dict(self.invalid_rows),
                "missing_backend_samples": dict(self.missing_backend), "errors": self.errors,
                "started_utc": self.started_utc, "stopped_utc": self.stopped_utc}
