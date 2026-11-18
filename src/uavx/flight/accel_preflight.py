"""
Read-only accelerometer calibration diagnosis (Phase 2D).

Mirrors ArduPilot V4.7.1 AP_InertialSensor::accel_calibrated_ok_all() and AP_Arming::ins_accels_consistent()
so a refused arm can be explained from parameters instead of by trial and error. It never changes a
parameter and never relaxes a check.

Facts from the source:
  * every accel in use needs a non-zero offset and non-zero scaling;
  * every slot ABOVE the accel count must have zero offsets and unit (or zero) scaling;
  * with more than one accel, "Accels inconsistent" is reported until the accels have agreed for
    10 s of AUTOPILOT time, even when they do agree (about 65 s of wall time at RTF 0.155).
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Iterable, List, Mapping

INS_MAX_INSTANCES = 3
CONSISTENCY_WINDOW_AUTOPILOT_S = 10.0
_SLOT_PREFIX = {0: "INS_ACC", 1: "INS_ACC2", 2: "INS_ACC3"}


def parse_parm_lines(lines: Iterable[str]) -> Dict[str, float]:
    """ArduPilot `NAME value` format; later lines win, `#` starts a comment."""
    params: Dict[str, float] = {}
    for line in lines:
        fields = line.split("#", 1)[0].replace(",", " ").split()
        if len(fields) >= 2:
            try:
                params[fields[0]] = float(fields[1])
            except ValueError:
                continue
    return params


def load_parm_stack(paths: Iterable[Path | str]) -> Dict[str, float]:
    """Apply parameter files in order, as `sim_vehicle.py --add-param-file` does."""
    merged: Dict[str, float] = {}
    for path in paths:
        merged.update(parse_parm_lines(Path(path).read_text(encoding="utf-8").splitlines()))
    return merged


def expected_accel_count(params: Mapping[str, float]) -> int:
    """Simulated IMUs, minus any masked off by INS_ENABLE_MASK (default: all enabled)."""
    sim_count = int(params.get("SIM_IMU_COUNT", 2))     # ArduPilot SITL default is 2
    mask = int(params.get("INS_ENABLE_MASK", 127))
    return sum(1 for i in range(min(sim_count, INS_MAX_INSTANCES)) if mask & (1 << i))


@dataclass
class AccelDiagnosis:
    accel_count: int
    ok: bool
    problems: List[str]
    consistency_wait_autopilot_s: float


def diagnose_accel_calibration(params: Mapping[str, float]) -> AccelDiagnosis:
    count = expected_accel_count(params)
    problems: List[str] = []
    for slot in range(INS_MAX_INSTANCES):
        prefix = _SLOT_PREFIX[slot]
        offsets = [float(params.get(f"{prefix}OFFS_{axis}", 0.0)) for axis in "XYZ"]
        scales = [float(params.get(f"{prefix}SCAL_{axis}", 0.0)) for axis in "XYZ"]
        if slot < count:
            if all(v == 0.0 for v in offsets):
                problems.append(f"slot {slot + 1} in use but {prefix}OFFS_* are all zero")
            if all(v == 0.0 for v in scales):
                problems.append(f"slot {slot + 1} in use but {prefix}SCAL_* are all zero")
        else:
            if any(v != 0.0 for v in offsets):
                problems.append(f"slot {slot + 1} unused (accel count {count}) but {prefix}OFFS_*={offsets}")
            if any(v not in (0.0, 1.0) for v in scales):
                problems.append(f"slot {slot + 1} unused (accel count {count}) but {prefix}SCAL_*={scales}")
    wait = CONSISTENCY_WINDOW_AUTOPILOT_S if count > 1 else 0.0
    return AccelDiagnosis(count, not problems, problems, wait)
