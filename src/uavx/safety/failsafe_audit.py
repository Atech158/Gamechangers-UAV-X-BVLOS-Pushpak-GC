"""
Read-only audit of what the autopilot's own failsafes will do on this vehicle (Phase 2D-FIX).

The companion cannot act once its link is gone, so what happens next depends on these parameters.
Facts from the installed ArduCopter 4.7.1 source, full references in
phase_reports/phase_2D_FIX/PHASE_2D_FIX_IMPLEMENTATION_REPORT.md:

* FS_DR_ENABLE only acts when the AHRS reports DEAD_RECKONING. AP_AHRS_SIM (AHRS_EKF_TYPE=10)
  never sets that flag, and takes position from the simulator, not from GPS.
* FS_GCS_ENABLE watches HEARTBEATs from MAV_GCS_SYSID only. If MAV_GCS_SYSID_HI is greater, it watches that
  whole range of sysids, which could include MAVProxy (255).
* RTL flies to the autopilot's home, which is why the audit compares home with the spawn pad.

Nothing here writes a parameter or changes behaviour: findings are logged and reported.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Mapping, Optional, Sequence, Tuple

AUDIT_PARAMS = ("AHRS_EKF_TYPE", "FS_DR_ENABLE", "FS_EKF_ACTION", "FS_GCS_ENABLE", "MAV_GCS_SYSID", "MAV_GCS_SYSID_HI", "FS_OPTIONS",
                "FS_GCS_TIMEOUT",
                "EK3_ENABLE", "FS_THR_VALUE", "RC_OPTIONS", "RC_PROTOCOLS", "RC_FS_TIMEOUT", "RCMAP_THROTTLE", "SIM_RC_FAIL",
                "RTL_ALT_M", "RTL_ALT_FINAL_M", "RTL_CLIMB_MIN_M", "RTL_LOIT_TIME", "RTL_ALT_TYPE", "RALLY_TOTAL",
                "FS_THR_ENABLE", "BATT_FS_LOW_ACT", "BATT_FS_CRT_ACT", "FENCE_ENABLE", "ARMING_SKIPCHK")

SIM_AHRS = 10
DR_RTL_ACTIONS = {2, 3, 6}          # FailsafeAction: RTL, SMARTRTL (falls back to RTL), AUTO_DO_LAND_START or RTL
GCS_RTL_ACTIONS = {1, 2, 3, 6}      # FS_GCS_ENABLE has its own numbering (Parameters.cpp)
GCS_LAND_ACTIONS = {4, 5, 7}        # SmartRTL or Land, Land, Brake or Land
BATT_RTL_ACTIONS = {2, 3, 6}
HOME_AT_SPAWN_TOLERANCE_M = 5.0


@dataclass
class FailsafeAudit:
    params: Dict[str, Optional[float]] = field(default_factory=dict)
    home_enu: Optional[Tuple[float, float, float]] = None
    home_from_spawn_m: Optional[float] = None
    dead_reckoning: str = "UNKNOWN"
    link_loss: str = "UNKNOWN"
    battery: str = "UNKNOWN"
    home: str = "UNKNOWN"
    critical_findings: List[str] = field(default_factory=list)

    def as_dict(self) -> Dict[str, object]:
        return {"params": self.params, "home_enu": self.home_enu, "home_from_spawn_m": self.home_from_spawn_m,
                "dead_reckoning": self.dead_reckoning, "link_loss": self.link_loss, "battery": self.battery,
                "home": self.home, "critical_findings": self.critical_findings}


def _dead_reckoning(params: Mapping[str, Optional[float]], home: str) -> str:
    action, ahrs = params.get("FS_DR_ENABLE"), params.get("AHRS_EKF_TYPE")
    if action is None or ahrs is None:
        return "UNKNOWN"
    if int(action) not in DR_RTL_ACTIONS:
        return "NO_RTL_ACTION"
    if int(ahrs) == SIM_AHRS:
        return "UNREACHABLE_SIM_AHRS"
    return {"AT_SPAWN": "RTL_TO_SPAWN", "AWAY_FROM_SPAWN": "RTL_UNSAFE"}.get(home, "RTL_HOME_UNKNOWN")


def _link_loss(params: Mapping[str, Optional[float]], companion_sysid: Optional[int]) -> str:
    action, watched = params.get("FS_GCS_ENABLE"), params.get("MAV_GCS_SYSID")
    if action is None:
        return "UNKNOWN"
    action = int(action)
    if action == 0:
        return "NO_AUTOPILOT_FALLBACK"
    if action in GCS_RTL_ACTIONS:
        return "RTL_ON_GCS_LOSS"
    high = params.get("MAV_GCS_SYSID_HI")
    if (companion_sysid is None or watched is None or int(watched) != int(companion_sysid)
            or (high is not None and int(high) > int(watched))):
        return "LAND_BUT_COMPANION_NOT_WATCHED"
    return "LAND_ON_COMPANION_LOSS"


def _battery(params: Mapping[str, Optional[float]]) -> str:
    low, critical = params.get("BATT_FS_LOW_ACT"), params.get("BATT_FS_CRT_ACT")
    if low is None or critical is None:
        return "UNKNOWN"
    if int(low) in BATT_RTL_ACTIONS or int(critical) in BATT_RTL_ACTIONS:
        return "RTL_ON_BATTERY_FAILSAFE"
    return "NO_AUTOPILOT_FALLBACK" if int(low) == 0 and int(critical) == 0 else "LAND_ON_BATTERY_FAILSAFE"


GCS_ACTION = {0: "NONE", 1: "RTL", 2: "RTL", 3: "SMARTRTL", 4: "SMARTRTL_LAND", 5: "LAND", 6: "AUTO_DO_LAND_START",
              7: "BRAKE_LAND"}
MAX_GCS_TIMEOUT_S = 10.0
COMPANION_LEASE_WALL_S = 4.0     # heartbeats stop this long after the mission's supervision last renewed


def gcs_failsafe_action(enable: float, options: float, mode: str, armed: bool, on_ground: bool = False,
                        seen: bool = True) -> str:
    """
    What ArduCopter 4.7.1 does when the watched heartbeat stops (events.cpp failsafe_gcs_check and
    failsafe_gcs_on_event; the battery-failsafe-while-landing case, which also LANDs, is not modelled).
    `seen`: a heartbeat from the watched sysid has been received since boot. If not, nothing ever happens.
    `on_ground` stands for should_disarm_on_failsafe().
    """
    if int(enable) == 0 or not seen:
        return "NONE"
    if not armed:
        return "NONE"
    if on_ground:
        return "DISARM"
    if mode == "LAND" and int(options) & 8:
        return "LAND"
    if mode == "AUTO" and int(options) & 2:
        return "NONE"
    if mode in ("STABILIZE", "ACRO", "ALT_HOLD", "LOITER", "POSHOLD", "SPORT", "DRIFT", "FLOWHOLD") and int(options) & 16:
        return "NONE"
    return GCS_ACTION.get(int(enable), "RTL")


FS_OPT_CONTINUE_LANDING, FS_OPT_GCS_PILOT = 8, 16     # Copter::FailsafeOption; every other bit suppresses or alters one
RC_OPT_IGNORE_RECEIVER, RC_OPT_IGNORE_FAILSAFE_BIT = 1, 4
RC_PROTO_ALL, RC_PROTO_SITL_UDP = 1, 1 << 18
SITL_IDLE_THROTTLE_PWM = 1000                         # AP_RCProtocol_UDP default; at or below FS_THR_VALUE = lost radio


def radio_failsafe_action(enable: float, options: float, mode: str) -> str:
    """ArduCopter 4.7.1 failsafe_radio_on_event, airborne (the battery-failsafe-while-landing case is not modelled)."""
    if int(enable) == 0:
        return "NONE"
    if mode == "LAND" and int(options) & FS_OPT_CONTINUE_LANDING:
        return "LAND"
    if mode == "AUTO" and int(options) & 1:
        return "NONE"
    if mode == "GUIDED" and int(options) & 4:
        return "NONE"
    return {1: "RTL", 2: "RTL", 3: "LAND", 4: "SMARTRTL", 5: "SMARTRTL_LAND", 6: "AUTO_DO_LAND_START",
            7: "BRAKE_LAND"}.get(int(enable), "LAND")


def secondary_failsafe_problems(params: Mapping[str, Optional[float]]) -> List[str]:
    """
    Every reason why another autopilot failsafe could replace the E-D1 LAND, or is not configured as decided
    (2026-11-25: EKF3, dead reckoning LAND, radio RTL). Unknown is a reason. Failsafes act on the edge and the last mode
    change wins, so a radio failsafe arriving during LAND must not select RTL. SIM_RC_FAIL 0 alone proves nothing:
    one UDP packet or an override can also start a radio failsafe.
    """
    out = []
    need = ("AHRS_EKF_TYPE", "EK3_ENABLE", "FS_DR_ENABLE", "FS_THR_ENABLE", "FS_THR_VALUE", "FS_OPTIONS", "RC_OPTIONS",
            "RC_PROTOCOLS", "RC_FS_TIMEOUT", "RCMAP_THROTTLE", "SIM_RC_FAIL")
    v = {k: params.get(k) for k in need}
    bad = [k for k, x in v.items() if x is None or not math.isfinite(x)]
    if bad:
        return [f"not reported by the autopilot: {', '.join(bad)}"]
    for name, want, why in (("AHRS_EKF_TYPE", 3, "EKF3 reference"), ("EK3_ENABLE", 1, "EKF3 reference"),
                            ("FS_DR_ENABLE", 1, "dead reckoning must LAND, never RTL"),
                            ("FS_THR_ENABLE", 1, "radio failsafe RTL as decided; 0 would disable it"),
                            ("RCMAP_THROTTLE", 3, "throttle channel"), ("SIM_RC_FAIL", 0, "simulated radio failure active")):
        if v[name] != want:
            out.append(f"{name} is {v[name]:g}, {want} required ({why})")
    if not 910 <= v["FS_THR_VALUE"] < SITL_IDLE_THROTTLE_PWM:
        out.append(f"FS_THR_VALUE is {v['FS_THR_VALUE']:g}, 910 to {SITL_IDLE_THROTTLE_PWM - 1} required")
    if not 0.5 <= v["RC_FS_TIMEOUT"] <= 10.0:
        out.append(f"RC_FS_TIMEOUT is {v['RC_FS_TIMEOUT']:g} s, 0.5 to 10 required")
    rc, opts = int(v["RC_OPTIONS"]), int(v["FS_OPTIONS"])
    if rc < 0 or rc & (RC_OPT_IGNORE_RECEIVER | RC_OPT_IGNORE_FAILSAFE_BIT):
        out.append(f"RC_OPTIONS {rc} ignores the receiver or its failsafe bit")
    if int(v["RC_PROTOCOLS"]) < 0 or not int(v["RC_PROTOCOLS"]) & (RC_PROTO_ALL | RC_PROTO_SITL_UDP):
        out.append(f"RC_PROTOCOLS {v['RC_PROTOCOLS']:g} excludes the simulated receiver")
    if v["FS_OPTIONS"] != (FS_OPT_CONTINUE_LANDING | FS_OPT_GCS_PILOT):
        out.append(f"FS_OPTIONS is {v['FS_OPTIONS']:g}, 24 required (decided 2026-11-25; other bits suppress or alter a failsafe)")
    after = radio_failsafe_action(v["FS_THR_ENABLE"], v["FS_OPTIONS"], "LAND")
    if after != "LAND":
        out.append(f"a radio failsafe during LAND would select {after} (FS_THR_ENABLE {v['FS_THR_ENABLE']:g}, FS_OPTIONS "
                   f"{opts}): FS_OPTIONS bit 8 is not set")
    return out


MAX_RTL_LOITER_MS = 10000.0


def rtl_problems(params: Mapping[str, Optional[float]], ceiling_m: float) -> List[str]:
    """
    Where ArduCopter 4.7.1 RTL (mode_rtl.cpp) goes, for the mission's own RTL and the radio failsafe's. Unknown refuses.
    Home is where the vehicle armed; it climbs to at least RTL_ALT_M (+ RTL_CLIMB_MIN_M), never descends on the way,
    loiters RTL_LOIT_TIME ms, then LANDS only if RTL_ALT_FINAL_M is 0 (otherwise it hovers). A rally point would
    replace home; terrain altitude would change the climb.
    """
    need = ("RTL_ALT_M", "RTL_ALT_FINAL_M", "RTL_CLIMB_MIN_M", "RTL_LOIT_TIME", "RTL_ALT_TYPE", "RALLY_TOTAL")
    v = {k: params.get(k) for k in need}
    bad = [k for k, x in v.items() if x is None or not math.isfinite(x)]
    if bad:
        return [f"not reported by the autopilot: {', '.join(bad)}"]
    out = []
    if v["RTL_ALT_FINAL_M"] != 0:
        out.append(f"RTL_ALT_FINAL_M is {v['RTL_ALT_FINAL_M']:g}: RTL would hover instead of landing")
    if v["RTL_ALT_TYPE"] != 0:
        out.append(f"RTL_ALT_TYPE is {v['RTL_ALT_TYPE']:g}, 0 (above home) required")
    if v["RALLY_TOTAL"] != 0:
        out.append(f"RALLY_TOTAL is {v['RALLY_TOTAL']:g}: RTL could go to a rally point, not the pad")
    if not 0.3 <= v["RTL_ALT_M"] <= ceiling_m or not 0 <= v["RTL_CLIMB_MIN_M"] <= ceiling_m - v["RTL_ALT_M"]:
        out.append(f"RTL climb RTL_ALT_M {v['RTL_ALT_M']:g} + RTL_CLIMB_MIN_M {v['RTL_CLIMB_MIN_M']:g} exceeds the "
                   f"{ceiling_m:g} m ceiling")
    if not 0 <= v["RTL_LOIT_TIME"] <= MAX_RTL_LOITER_MS:
        out.append(f"RTL_LOIT_TIME is {v['RTL_LOIT_TIME']:g} ms, 0 to {MAX_RTL_LOITER_MS:g} required")
    return out


def link_failsafe_problems(params: Mapping[str, Optional[float]], companion_sysid: Optional[int]) -> List[str]:
    """E-D1: every reason why loss of the companion heartbeat is not PROVEN to end in LAND. Unknown is a reason."""
    out = []
    need = ("FS_GCS_ENABLE", "MAV_GCS_SYSID", "MAV_GCS_SYSID_HI", "FS_OPTIONS", "FS_GCS_TIMEOUT")
    vals = {k: params.get(k) for k in need}
    bad = [k for k, v in vals.items() if v is None or not math.isfinite(v)]
    if bad:
        return [f"not reported by the autopilot: {', '.join(bad)}"]
    if vals["FS_GCS_ENABLE"] != 5:
        out.append(f"FS_GCS_ENABLE is {vals['FS_GCS_ENABLE']:g}, 5 (Land) required")
    if companion_sysid is None or vals["MAV_GCS_SYSID"] != companion_sysid:
        out.append(f"MAV_GCS_SYSID is {vals['MAV_GCS_SYSID']:g}, the companion is {companion_sysid}")
    if vals["MAV_GCS_SYSID_HI"] > vals["MAV_GCS_SYSID"]:
        out.append(f"MAV_GCS_SYSID_HI {vals['MAV_GCS_SYSID_HI']:g} lets other stations keep the failsafe quiet")
    if not 2.0 <= vals["FS_GCS_TIMEOUT"] <= MAX_GCS_TIMEOUT_S:
        out.append(f"FS_GCS_TIMEOUT is {vals['FS_GCS_TIMEOUT']:g} s, 2 to {MAX_GCS_TIMEOUT_S:g} s required")
    action = gcs_failsafe_action(vals["FS_GCS_ENABLE"], vals["FS_OPTIONS"], "GUIDED", armed=True)
    if action != "LAND":
        out.append(f"selected action in GUIDED would be {action}")
    return out


def prearm_failsafe_problems(params: Mapping[str, Optional[float]], companion_sysid: Optional[int],
                             ceiling_m: float = 40.0) -> List[str]:
    """The pre-arm gate and the disarmed verifier: the primary failsafe and everything that could replace it.
    ceiling_m: the mission's altitude ceiling (40 m in both first-flight files)."""
    return link_failsafe_problems(params, companion_sysid) + secondary_failsafe_problems(params) + \
        rtl_problems(params, ceiling_m)


def audit_failsafes(params: Mapping[str, Optional[float]], home_enu: Optional[Sequence[float]] = None,
                    spawn_enu: Optional[Sequence[float]] = None, companion_sysid: Optional[int] = None) -> FailsafeAudit:
    audit = FailsafeAudit(params=dict(params))
    if home_enu is not None and spawn_enu is not None:
        audit.home_enu = (float(home_enu[0]), float(home_enu[1]), float(home_enu[2]))
        audit.home_from_spawn_m = round(math.hypot(home_enu[0] - spawn_enu[0], home_enu[1] - spawn_enu[1]), 2)
        audit.home = "AT_SPAWN" if audit.home_from_spawn_m <= HOME_AT_SPAWN_TOLERANCE_M else "AWAY_FROM_SPAWN"
    audit.dead_reckoning = _dead_reckoning(params, audit.home)
    audit.link_loss = _link_loss(params, companion_sysid)
    audit.battery = _battery(params)

    if audit.dead_reckoning == "RTL_UNSAFE":
        audit.critical_findings.append(
            f"a dead-reckoning failsafe would fly RTL to home {audit.home_from_spawn_m} m from the spawn pad")
    if audit.dead_reckoning == "RTL_HOME_UNKNOWN":
        audit.critical_findings.append("a dead-reckoning failsafe would fly RTL, and home is not known")
    if audit.link_loss == "RTL_ON_GCS_LOSS" and audit.home != "AT_SPAWN":
        audit.critical_findings.append("GCS loss commands RTL, and home is not confirmed at the spawn pad")
    if audit.link_loss == "LAND_BUT_COMPANION_NOT_WATCHED":
        audit.critical_findings.append("FS_GCS_ENABLE is set but MAV_GCS_SYSID is not the companion: "
                                       "another station's heartbeat would hide a dead companion")
    if audit.battery == "RTL_ON_BATTERY_FAILSAFE" and audit.home != "AT_SPAWN":
        audit.critical_findings.append("battery failsafe commands RTL, and home is not confirmed at the spawn pad")
    return audit
