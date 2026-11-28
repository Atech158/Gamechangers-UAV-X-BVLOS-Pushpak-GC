"""
Stage 2 competition constraints in one validated place (Phase 2D-FIX).

Three kinds of value, kept apart on purpose:
  OFFICIAL_LIMITS     hard limits from the 29 October 2026 clarifications. Constants: no configuration can relax them.
  OFFICIAL_GUIDANCE   recommendations, not limits. In particular 10 m/s is a recommended speed, not a permission.
  CompetitionProfile  what the team selected, from config/competition_constraints.yaml, validated against the limits.

  EvaluationParams    what the organisers set for a run, from test/params.yaml in the official challenge repository.

Requirements status (updated 2026-11-22): the radio range is settled at 100 m by organizer clarification (user-reported
2026-11-22; blocker K5 resolved). History: the official repository's test/params.yaml (5 Nov 2026, commit d42d39e) ships
R_COMM = 50 m and says evaluators will change these values, and until 2026-11-22 the team's brief (100 m) and that file
disagreed. The team configuration uses 100 m. An evaluation file passed to a run still configures that run, as the
organisers will set its values at evaluation; clarification_findings() reports any value that differs from the
clarifications so a stale copy of the shipped file (50 m) cannot shrink the range silently.

The 5 m/s speed limit in config/competition_constraints.yaml is the team's validated development setting. It is not an
official limit: the official figure is a recommended 10 m/s, which has not been validated in flight here.

Nothing here commands a vehicle. check_mission_config() reports disagreements with a mission configuration.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Mapping, Optional, Tuple

import yaml


@dataclass(frozen=True)
class OfficialLimits:
    # No fixed survey_area_m: the organizers have run both a 500x500 and a 1000x1000 world, so the
    # official area for a given run comes from that run's own manifest (see check_manifest_area below),
    # never a frozen constant here.
    max_endurance_s: float = 1200.0
    max_radio_range_m: float = 100.0
    reporting_deadline_s: float = 10.0
    required_sensors: Tuple[str, ...] = ("gps", "camera")


@dataclass(frozen=True)
class OfficialGuidance:
    recommended_speed_mps: float = 10.0


OFFICIAL_LIMITS = OfficialLimits()
OFFICIAL_GUIDANCE = OfficialGuidance()
DEFAULT_PROFILE_PATH = Path(__file__).resolve().parents[2] / "config" / "competition_constraints.yaml"
_PROFILE_KEYS = {"fleet_size", "endurance_s", "radio_range_m", "reporting_deadline_s", "active_speed_profile",
                 "speed_profiles", "sensors"}


class CompetitionConfigError(ValueError):
    """Every problem found, not just the first."""

    def __init__(self, problems: List[str]):
        self.problems = list(problems)
        super().__init__("; ".join(problems))


@dataclass(frozen=True)
class SpeedProfile:
    name: str
    limit_mps: float
    validated: bool


@dataclass(frozen=True)
class CompetitionProfile:
    fleet_size: int
    endurance_s: float
    radio_range_m: float
    reporting_deadline_s: float
    speed: SpeedProfile
    sensors: Tuple[str, ...]
    speed_profiles: Dict[str, SpeedProfile] = field(default_factory=dict)


@dataclass(frozen=True)
class EvaluationParams:
    """Values the organisers change between runs. Minimum separation, radio range, endurance."""
    r_safe_m: float
    r_comm_m: float
    t_max_battery_s: float


def load_evaluation_params(path: str | Path) -> EvaluationParams:
    """Read the official test/params.yaml. Raises CompetitionConfigError listing every problem."""
    with open(path, encoding="utf-8") as f:
        raw = yaml.safe_load(f)
    if not isinstance(raw, Mapping):
        raise CompetitionConfigError(["evaluation parameters must be a mapping"])
    problems: List[str] = []
    r_safe = _positive(raw, "R_SAFE", math.inf, problems)
    r_comm = _positive(raw, "R_COMM", math.inf, problems)
    battery_min = _positive(raw, "T_MAX_BATTERY", math.inf, problems)
    if problems:
        raise CompetitionConfigError(problems)
    return EvaluationParams(r_safe, r_comm, battery_min * 60.0)


def apply_evaluation_params(params: EvaluationParams, mission: Any) -> List[str]:
    """
    Set a mission's separation, radio range and endurance from an evaluation file, and return anything worth reporting.
    Called only if a run names such a file. Flight speed is not among the official parameters and stays as configured.

    R_COMM is inter-UAV radio range only. The direct GCS<->UAV radius (`mission.gcs.comm_range_m`) is a separate,
    REPORTED rule (see CLARIFIED_DIRECT_GCS_RANGE_M) that no known evaluation file field sets; it is left at whatever
    the mission configured, so it must never be silently conflated with R_COMM here.
    """
    findings: List[str] = []
    limits = OFFICIAL_LIMITS
    if params.r_comm_m > limits.max_radio_range_m:
        findings.append(f"R_COMM {params.r_comm_m} m exceeds the {limits.max_radio_range_m} m given in the team's brief; using R_COMM")
    if params.t_max_battery_s > limits.max_endurance_s:
        findings.append(f"T_MAX_BATTERY {params.t_max_battery_s} s exceeds the {limits.max_endurance_s} s given in the team's brief; "
                        "using T_MAX_BATTERY")
    mission.safety.min_separation_m = params.r_safe_m
    mission.comms.max_range_m = params.r_comm_m
    mission.comms.default_nominal_range_m = params.r_comm_m
    mission.safety.battery.uav_max_flight_time_s = params.t_max_battery_s
    return findings


# Organizer clarifications relayed by the project owner on 2026-11-22 (provenance: user-reported). Not official limits in
# the OfficialLimits sense: an evaluation file still configures its run; these only produce findings when it differs.
CLARIFIED_RADIO_RANGE_M = 100.0
CLARIFIED_LAST_POI_SPAWN_S = 1800.0     # dynamic POI spawning ends at 30 min; the mission does NOT end then
CLARIFIED_RECHARGE_PERMITTED = True     # never instant (see mission_campaign / rotation_plan recharge settings)

# Direct GCS<->UAV Euclidean radius, REPORTED from the same 2026-11-22 organizer meeting. This is distinct from
# CLARIFIED_RADIO_RANGE_M (inter-UAV R_COMM): no known evaluation-file field configures it, so it is not enforced by
# apply_evaluation_params; it only governs the mission's own `gcs.comm_range_m` (see uavx.config.DIRECT_GCS_RANGE_M).
# Written organizer confirmation is still pending.
CLARIFIED_DIRECT_GCS_RANGE_M = 20.0


def clarification_findings(params: EvaluationParams) -> List[str]:
    """Differences between an evaluation file and the 2026-11-22 organizer clarifications (reported, not overridden)."""
    out: List[str] = []
    if params.r_comm_m != CLARIFIED_RADIO_RANGE_M:
        out.append(f"R_COMM {params.r_comm_m} m differs from the clarified {CLARIFIED_RADIO_RANGE_M} m radio range "
                   "(user-reported organizer clarification 2026-11-22); this run uses the evaluation file's value. "
                   "If this is the shipped test/params.yaml (50 m), it is stale")
    return out


def gcs_direct_range_findings(gcs_comm_range_m: float) -> List[str]:
    """
    Differences between a mission's configured direct-GCS radius and the 2026-11-22 organizer clarification.
    Informational only: no evaluation-file field defines this value, so nothing here is enforced or overridden.
    """
    out: List[str] = []
    if gcs_comm_range_m != CLARIFIED_DIRECT_GCS_RANGE_M:
        out.append(f"gcs.comm_range_m {gcs_comm_range_m} m differs from the clarified {CLARIFIED_DIRECT_GCS_RANGE_M} m "
                   "direct-GCS radius (user-reported organizer clarification 2026-11-22; written confirmation pending)")
    return out


def _positive(raw: Mapping[str, Any], key: str, ceiling: float, problems: List[str]) -> float:
    value = raw.get(key)
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0.0:
        problems.append(f"{key} must be a positive finite number, got {value!r}")
        return float("nan")
    if value > ceiling:
        problems.append(f"{key} {value} exceeds the official limit {ceiling}")
    return float(value)


def _speed_profiles(raw: Any, problems: List[str]) -> Dict[str, SpeedProfile]:
    if not isinstance(raw, Mapping) or not raw:
        problems.append("speed_profiles must be a non-empty mapping")
        return {}
    profiles: Dict[str, SpeedProfile] = {}
    for name, entry in raw.items():
        entry = entry if isinstance(entry, Mapping) else {}
        limit = _positive(entry, "limit_mps", math.inf, problems)
        if not isinstance(entry.get("validated"), bool):
            problems.append(f"speed profile {name}: validated must be true or false")
        profiles[str(name)] = SpeedProfile(str(name), limit, entry.get("validated") is True)
    return profiles


def build_profile(raw: Mapping[str, Any]) -> CompetitionProfile:
    """Validate team parameters. Raises CompetitionConfigError listing every problem."""
    if not isinstance(raw, Mapping):
        raise CompetitionConfigError(["configuration must be a mapping"])
    problems: List[str] = [f"unknown key {k}" for k in sorted(set(raw) - _PROFILE_KEYS)]
    limits = OFFICIAL_LIMITS

    fleet = raw.get("fleet_size")
    if isinstance(fleet, bool) or not isinstance(fleet, int) or fleet < 1:
        problems.append(f"fleet_size must be an integer of at least 1, got {fleet!r}")

    endurance = _positive(raw, "endurance_s", limits.max_endurance_s, problems)
    radio = _positive(raw, "radio_range_m", limits.max_radio_range_m, problems)
    deadline = _positive(raw, "reporting_deadline_s", limits.reporting_deadline_s, problems)

    profiles = _speed_profiles(raw.get("speed_profiles"), problems)
    active = profiles.get(str(raw.get("active_speed_profile")))
    if active is None:
        problems.append(f"active_speed_profile {raw.get('active_speed_profile')!r} is not in speed_profiles")
    elif not active.validated:
        problems.append(f"active_speed_profile {active.name} has not been validated in flight")

    sensors = raw.get("sensors")
    if not isinstance(sensors, (list, tuple)):
        problems.append(f"sensors must be a list, got {sensors!r}")
        sensors = ()
    missing = [s for s in limits.required_sensors if s not in sensors]
    if missing:
        problems.append(f"required sensors missing: {missing}")

    if problems:
        raise CompetitionConfigError(problems)
    return CompetitionProfile(fleet, endurance, radio, deadline, active, tuple(sensors), profiles)


def load_profile(path: Optional[str | Path] = None) -> CompetitionProfile:
    with open(path or DEFAULT_PROFILE_PATH, encoding="utf-8") as f:
        return build_profile(yaml.safe_load(f))


def check_mission_config(profile: CompetitionProfile, mission: Any) -> List[str]:
    """Disagreements between a mission configuration and the profile. Empty means consistent. Commands nothing."""
    safety, comms = mission.safety, mission.comms
    problems: List[str] = []
    speed = safety.max_flight_speed_mps
    if speed > profile.speed.limit_mps:
        problems.append(f"mission speed limit {speed} m/s exceeds validated profile "
                        f"{profile.speed.name} ({profile.speed.limit_mps} m/s)")
    endurance = safety.battery.uav_max_flight_time_s
    if endurance > profile.endurance_s:
        problems.append(f"mission endurance {endurance} s exceeds profile {profile.endurance_s} s")
    for label, value in (("comms.max_range_m", comms.max_range_m), ("comms.default_nominal_range_m", comms.default_nominal_range_m)):
        if value > profile.radio_range_m:
            problems.append(f"{label} {value} m exceeds profile {profile.radio_range_m} m")
    if safety.max_poi_reporting_latency_s > profile.reporting_deadline_s:
        problems.append(f"reporting latency limit {safety.max_poi_reporting_latency_s} s exceeds "
                        f"profile {profile.reporting_deadline_s} s")
    return problems


def check_manifest_area(manifest: Any) -> Optional[str]:
    """Validate the run's own published survey area. Uses the public manifest only.

    The official survey area is whatever THIS run's manifest publishes (the organizers have run both a
    500x500 and a 1000x1000 world; neither is a fixed constant), so this no longer compares against a
    frozen default. It fails closed: missing, malformed or non-positive/non-finite size_m is a problem,
    never silently accepted. The resolved size is recorded by the caller (e.g.
    SwarmMetricsSummary.operational_area_m2), not returned here.
    """
    size = (getattr(manifest, "roi", None) or {}).get("size_m")
    if not (isinstance(size, (list, tuple)) and len(size) == 2):
        return "manifest publishes no survey area"
    try:
        w, h = float(size[0]), float(size[1])
    except (TypeError, ValueError):
        return f"manifest survey area {list(size)} is not numeric"
    if not (math.isfinite(w) and math.isfinite(h) and w > 0 and h > 0):
        return f"manifest survey area {list(size)} is not a positive, finite size"
    return None
