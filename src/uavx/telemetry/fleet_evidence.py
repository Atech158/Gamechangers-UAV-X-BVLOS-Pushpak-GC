"""
Phase 2F-1c-A: offline evidence from the mission's per-vehicle telemetry logs, the independent probe and MAVProxy
tlogs. Read-only analysis; nothing here commands a vehicle.

  phase_altitude_stats()      per-vehicle, per-phase altitude statistics (CLIMB, HOLD, LEG, DWELL, RETURN, LANDING)
  two_source_position_check() the manual-LAND position conditions (L1 + L2) from the mission log AND the probe
  find_tlogs(), tlog_command_summary()   locate tlogs and check every command's target system

Verdicts are "TRUE", "FALSE" or "UNKNOWN". UNKNOWN is never a pass.
"""
from __future__ import annotations

import csv
import glob
import math
import os
from typing import Any, Dict, Iterable, List, Mapping, Optional, Sequence

from uavx.telemetry.fleet_telemetry_log import FRESH_WALL_S, GPS_MIN_FIX

STAT_PHASES = ("CLIMB", "HOLD", "LEG", "DWELL", "RETURN", "LANDING")
ACCEPTANCE_PHASES = ("HOLD", "LEG", "DWELL")       # commanded altitude == the vehicle's layer throughout
ALT_P95_LIMIT_M = 1.0                               # fleet_safety.FleetSafetyConfig.altitude_hold_error_m (ASSUMED)
POSITION_AGREEMENT_M = 2.0                          # guarded_rts.RtsPolicy.pad_tolerance_m
H_SEPARATION_M = 4.2                                # FleetSafetyConfig.required_horizontal_separation_m (default)


# ============================================================================ per-phase altitude statistics

def read_rows(path: str) -> List[Dict[str, str]]:
    with open(path, newline="") as fh:
        return list(csv.DictReader(fh))


def _num(text: Any) -> Optional[float]:
    try:
        v = float(text)
    except (TypeError, ValueError):
        return None
    return v if math.isfinite(v) else None


def p95_nearest_rank(values: Sequence[float]) -> Optional[float]:
    if not values:
        return None
    ordered = sorted(values)
    return ordered[math.ceil(0.95 * len(ordered)) - 1]


def phase_altitude_stats(rows: Iterable[Mapping[str, Any]], layer_m: float, expected_sysid: int,
                         fresh_s: float = FRESH_WALL_S) -> Dict[str, Any]:
    """
    Statistics per vehicle_phase for ONE vehicle's rows. A sample is valid only if its row is VALID, its identity
    is the expected sysid and its altitude is a number. Error = |rel_alt - layer|.

    Coverage: a phase is "insufficient" (verdict UNKNOWN) with fewer than 2 valid samples, or when two consecutive
    valid samples are more than fresh_s apart (the phase was not continuously observed).
    Acceptance (HOLD, LEG, DWELL only): p95 error <= ALT_P95_LIMIT_M. CLIMB and LANDING change altitude by design and
    RETURN may include the return-altitude adjustment, so their error figures are reported as information only.
    """
    per: Dict[str, Dict[str, Any]] = {}
    for phase in STAT_PHASES:
        per[phase] = {"valid": [], "times": [], "invalid": 0}
    foreign = 0
    for r in rows:
        phase = r.get("vehicle_phase")
        if phase not in per:
            continue
        if str(r.get("expected_sysid")) != str(expected_sysid) or str(r.get("bound_sysid")) != str(expected_sysid):
            foreign += 1
            per[phase]["invalid"] += 1
            continue
        alt = _num(r.get("rel_alt_m"))
        t = _num(r.get("mono_s"))
        if r.get("validity") != "VALID" or alt is None or t is None:
            per[phase]["invalid"] += 1
            continue
        per[phase]["valid"].append(alt)
        per[phase]["times"].append(t)

    out: Dict[str, Any] = {"layer_m": layer_m, "expected_sysid": expected_sysid, "identity_rejected_rows": foreign,
                           "phases": {}}
    for phase, d in per.items():
        alts, times = d["valid"], d["times"]
        errs = [abs(a - layer_m) for a in alts]
        gaps = [b - a for a, b in zip(times, times[1:])]
        stats: Dict[str, Any] = {"valid_samples": len(alts), "missing_or_stale_samples": d["invalid"],
                                 "largest_valid_gap_s": round(max(gaps), 3) if gaps else None,
                                 "acceptance_phase": phase in ACCEPTANCE_PHASES}
        if alts:
            stats.update(mean_alt_m=round(sum(alts) / len(alts), 3), min_alt_m=round(min(alts), 3),
                         max_alt_m=round(max(alts), 3), mean_abs_error_m=round(sum(errs) / len(errs), 3),
                         p95_abs_error_m=round(p95_nearest_rank(errs), 3), max_deviation_m=round(max(errs), 3))
        insufficient = len(alts) < 2 or (gaps and max(gaps) > fresh_s)
        if phase not in ACCEPTANCE_PHASES:
            stats["verdict"] = "INFORMATION_ONLY"
        elif insufficient:
            stats["verdict"] = "UNKNOWN"
            stats["reason"] = ("fewer than 2 valid samples" if len(alts) < 2
                               else f"gap of {max(gaps):.1f}s between valid samples > {fresh_s}s")
        else:
            stats["verdict"] = "TRUE" if stats["p95_abs_error_m"] <= ALT_P95_LIMIT_M else "FALSE"
        out["phases"][phase] = stats
    verdicts = [out["phases"][p]["verdict"] for p in ACCEPTANCE_PHASES]
    out["altitude_hold_verdict"] = ("FALSE" if "FALSE" in verdicts else "UNKNOWN" if "UNKNOWN" in verdicts else "TRUE")
    return out


# ============================================================================ two-source position check (manual LAND)

def _tri(value: Optional[bool]) -> str:
    return "UNKNOWN" if value is None else ("TRUE" if value else "FALSE")


def mission_observation(row: Optional[Mapping[str, Any]], expected_sysid: int, now_wall: float) -> Dict[str, Any]:
    """Latest mission-log row for a vehicle -> position with its total age (row age + position age at the row)."""
    if row is None:
        return {"available": False, "reason": "no mission row"}
    wall, pos_age = _num(row.get("wall_epoch_s")), _num(row.get("position_age_s"))
    x, y, fix = _num(row.get("enu_x_m")), _num(row.get("enu_y_m")), _num(row.get("gps_fix"))
    gps_age = _num(row.get("gps_age_s"))
    ok_identity = str(row.get("bound_sysid")) == str(expected_sysid) and str(row.get("identity_ok")) == "1"
    if None in (wall, pos_age, x, y):
        return {"available": False, "reason": "mission row lacks position or timing", "identity_ok": ok_identity}
    age = (now_wall - wall) + pos_age
    return {"available": True, "x": x, "y": y, "age_s": round(age, 3), "identity_ok": ok_identity,
            "gps_fix": fix, "gps_age_s": None if gps_age is None else round((now_wall - wall) + gps_age, 3),
            "speed_mps": _num(row.get("ground_speed_mps")) or 0.0, "validity": row.get("validity")}


def two_source_position_check(target: str, other: str, sysids: Mapping[str, int],
                              mission_latest: Mapping[str, Optional[Mapping[str, Any]]],
                              probe: Mapping[str, Optional[Mapping[str, Any]]], now_wall: float,
                              open_ground_zone: Optional[Sequence[float]], fresh_s: float = FRESH_WALL_S,
                              freshness_threshold_approved: bool = False) -> Dict[str, Any]:
    """
    Manual-LAND position evidence for `target` (L1) and separation from `other` (L2). Both sources are required for
    BOTH vehicles; neither may stand in for the other. Probe entries: {"x", "y", "age_s", "gps_fix", "sysid",
    "speed_mps"} (ages measured at now_wall). open_ground_zone = (min_x, max_x, min_y, max_y) or None.

    Returns per-check TRUE/FALSE/UNKNOWN and decision PERMITTED only when every check is TRUE AND the provisional
    freshness threshold has been approved; otherwise BLOCKED with the reasons.
    """
    checks: Dict[str, str] = {}
    obs: Dict[str, Dict[str, Any]] = {}
    for name in (target, other):
        m = mission_observation(mission_latest.get(name), sysids[name], now_wall)
        p = probe.get(name)
        obs[name] = {"mission": m, "probe": p}
        checks[f"{name}.mission_identity"] = _tri(m.get("identity_ok")) if m.get("available") or "identity_ok" in m else "UNKNOWN"
        checks[f"{name}.mission_fresh"] = _tri(m["age_s"] <= fresh_s) if m.get("available") else "UNKNOWN"
        checks[f"{name}.mission_gps_fix"] = (_tri(m["gps_fix"] >= GPS_MIN_FIX and m["gps_age_s"] is not None
                                                  and m["gps_age_s"] <= fresh_s)
                                             if m.get("available") and m.get("gps_fix") is not None else "UNKNOWN")
        if p is None:
            checks[f"{name}.probe_identity"] = checks[f"{name}.probe_fresh"] = checks[f"{name}.probe_gps_fix"] = "UNKNOWN"
        else:
            checks[f"{name}.probe_identity"] = _tri(p.get("sysid") == sysids[name])
            checks[f"{name}.probe_fresh"] = _tri(p.get("age_s") is not None and p["age_s"] <= fresh_s)
            checks[f"{name}.probe_gps_fix"] = _tri(p.get("gps_fix") is not None and p["gps_fix"] >= GPS_MIN_FIX)
        if m.get("available") and p is not None and p.get("x") is not None:
            d = math.hypot(m["x"] - p["x"], m["y"] - p["y"])
            allowance = POSITION_AGREEMENT_M + max(m["speed_mps"], p.get("speed_mps") or 0.0) * abs(m["age_s"] - p["age_s"])
            obs[name]["disagreement_m"] = round(d, 3)
            obs[name]["allowed_m"] = round(allowance, 3)
            checks[f"{name}.sources_agree"] = _tri(d <= allowance)
        else:
            checks[f"{name}.sources_agree"] = "UNKNOWN"

    t_m = obs[target]["mission"]
    if t_m.get("available") and open_ground_zone is not None:
        zx0, zx1, zy0, zy1 = open_ground_zone
        checks["target.in_open_ground_zone"] = _tri(zx0 <= t_m["x"] <= zx1 and zy0 <= t_m["y"] <= zy1)
    else:
        checks["target.in_open_ground_zone"] = "UNKNOWN"

    # L2: conservative separation from BOTH sources: the smallest distance any source pairing allows, minus drift.
    sep = None
    pairs = []
    for src_t in ("mission", "probe"):
        for src_o in ("mission", "probe"):
            a, b = obs[target][src_t], obs[other][src_o]
            if not a or not b or (src_t == "mission" and not a.get("available")) or (src_o == "mission" and not b.get("available")):
                continue
            if a.get("x") is None or b.get("x") is None:
                continue
            d = math.hypot(a["x"] - b["x"], a["y"] - b["y"])
            drift = (a.get("speed_mps") or 0.0) * a["age_s"] + (b.get("speed_mps") or 0.0) * b["age_s"]
            pairs.append({"target_source": src_t, "other_source": src_o, "distance_m": round(d, 3),
                          "drift_m": round(drift, 3), "effective_m": round(d - drift, 3),
                          "skew_s": round(abs(a["age_s"] - b["age_s"]), 3)})
    if len(pairs) == 4:
        worst = min(pairs, key=lambda p: p["effective_m"])
        sep = {"worst_pairing": worst, "pairs": pairs, "required_m": H_SEPARATION_M}
        checks["separation_effective_ge_required"] = _tri(worst["effective_m"] >= H_SEPARATION_M)
        checks["observations_close_in_time"] = _tri(max(p["skew_s"] for p in pairs) <= fresh_s)
    else:
        checks["separation_effective_ge_required"] = "UNKNOWN"
        checks["observations_close_in_time"] = "UNKNOWN"

    failing = sorted(k for k, v in checks.items() if v != "TRUE")
    all_true = not failing
    if all_true and freshness_threshold_approved:
        decision = "PERMITTED"
    else:
        decision = "BLOCKED"
    reasons = list(failing)
    if not freshness_threshold_approved:
        reasons.append(f"freshness threshold {fresh_s}s is PROVISIONAL (not yet approved)")
    return {"target": target, "other": other, "checks": checks, "observations": obs, "separation": sep,
            "all_checks_true": all_true, "decision": decision, "blocking_reasons": reasons, "fresh_s": fresh_s}


# ============================================================================ tlogs

def expected_tlog_paths(run_dir: str, vehicle_names: Iterable[str]) -> Dict[str, str]:
    """
    Where MAVProxy writes each vehicle's tlog under the official UAVSim adapter: sim_vehicle.py runs with
    `--use-dir <run_dir>/<name>` and cwd=<run_dir>/<name> (registry/backends/ardupilot/adapter.py), and MAVProxy
    logs to mav.tlog in its working directory. The location is derived from code; confirm it live (Appendix A).
    """
    return {name: os.path.join(run_dir, name, "mav.tlog") for name in vehicle_names}


def find_tlogs(roots: Iterable[str], newer_than_epoch: Optional[float] = None) -> List[str]:
    found = []
    for root in roots:
        for path in glob.glob(os.path.join(root, "**", "*.tlog"), recursive=True):
            if newer_than_epoch is None or os.path.getmtime(path) > newer_than_epoch:
                found.append(path)
    return sorted(found)


COMMAND_TYPES = ("COMMAND_LONG", "COMMAND_INT", "SET_POSITION_TARGET_LOCAL_NED", "SET_POSITION_TARGET_GLOBAL_INT",
                 "SET_MODE", "MISSION_ITEM", "MISSION_ITEM_INT", "PARAM_SET")


def tlog_command_summary(path: str, own_sysid: int, other_sysids: Sequence[int]) -> Dict[str, Any]:
    """
    Every command-type message in ONE vehicle's tlog, grouped by (source sysid/component, type, target_system).
    Verdict: FALSE if any command targets another fleet vehicle; UNKNOWN if the file is unreadable or holds no
    mission command (source component 0 is the mission's pymavlink link: both the mission and MAVProxy default to
    source sysid 255, MAVProxy uses component 230); TRUE otherwise. Broadcast (target 0) commands are counted and
    listed for review; they do not by themselves make the verdict TRUE.
    """
    from pymavlink import mavutil
    try:
        mlog = mavutil.mavlink_connection(path, notimestamps=False, robust_parsing=True)
    except Exception as exc:  # noqa: BLE001
        return {"path": path, "verdict": "UNKNOWN", "reason": f"unreadable: {exc!r}"}
    groups: Dict[str, int] = {}
    foreign_target, broadcast, mission_cmds, total = 0, 0, 0, 0
    while True:
        try:
            msg = mlog.recv_match(type=list(COMMAND_TYPES), blocking=False)
        except Exception:  # noqa: BLE001
            msg = None
        if msg is None:
            break
        total += 1
        target = getattr(msg, "target_system", None)
        src, comp = msg.get_srcSystem(), msg.get_srcComponent()
        key = f"src {src}/{comp} {msg.get_type()} -> target {target}"
        groups[key] = groups.get(key, 0) + 1
        if target in other_sysids:
            foreign_target += 1
        elif target == 0:
            broadcast += 1
        if comp == 0 and target == own_sysid:
            mission_cmds += 1
    verdict = "FALSE" if foreign_target else ("UNKNOWN" if mission_cmds == 0 else "TRUE")
    return {"path": path, "own_sysid": own_sysid, "commands": total, "mission_commands_to_own_sysid": mission_cmds,
            "commands_targeting_other_vehicles": foreign_target, "broadcast_commands": broadcast,
            "groups": dict(sorted(groups.items())), "verdict": verdict}
