"""
Configuration Loader and Dataclasses for UAV-X Swarm.
Parses parameter-driven mission YAML files into typed configuration models.
"""

from __future__ import annotations
import os
import random
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import List, Optional, Dict, Any, Tuple
import yaml

from uavx.competition import OFFICIAL_LIMITS


MISSION_MAX_DURATION_S: float = 2700.0  # 45 minutes operational ceiling (Rule 1)
MISSION_RTH_DEADLINE_S: float = 2520.0  # 42 minutes coordinated RTH trigger

UAV_MAX_FLIGHT_TIME_S: float = OFFICIAL_LIMITS.max_endurance_s  # official 20 min ceiling; shorter is allowed
BATTERY_RTH_THRESHOLD_PCT: float = 20.0  # Reserve threshold to trigger return-to-base

MAX_COMM_RANGE_M: float = OFFICIAL_LIMITS.max_radio_range_m  # official maximum radio range (inter-UAV R_COMM)

# Direct GCS<->UAV radius is a SEPARATE rule from inter-UAV R_COMM (see uavx.competition.CLARIFIED_DIRECT_GCS_RANGE_M
# and reference_original_kit/context/COMPETITION_RULES.md). Only REPORTED by the organizers (meeting, 2026-11-22);
# written confirmation is still pending. apply_evaluation_params() must not overwrite this from R_COMM.
DIRECT_GCS_RANGE_M: float = 20.0

MIN_SEPARATION_M: float = 20.0          # 20.0m mandatory inter-vehicle safety barrier (Rule 5)
MAX_OPERATIONAL_HEIGHT_M: float = 100.0 # 100.0m maximum operational altitude ceiling (Rule 5)

# Team-selected default, verified in flight. NOT a competition limit: the 29 Oct clarifications recommend 10 m/s
# (see uavx.competition). Stays the default until a faster profile is validated.
MAX_FLIGHT_SPEED_MPS: float = 5.0
MAX_POI_REPORTING_LATENCY_S: float = OFFICIAL_LIMITS.reporting_deadline_s  # official detection-to-GCS deadline

# Legacy Stage 1 PX4 arena, kept so that path is unchanged. The Stage 2 survey area is 500 m x 500 m:
# see uavx.competition and the UAVSim manifest, which the ArduPilot path uses.
ARENA_WIDTH_M: float = 1000.0              # 1000.0m operational arena width (Rule 7)
ARENA_LENGTH_M: float = 1000.0             # 1000.0m operational arena length (Rule 7)
ARENA_ORIGIN: Tuple[float, float] = (0.0, 0.0)
OPERATIONAL_AREA_M2: float = 1000000.0     # 1000m x 1000m = 1,000,000 m² (Rule 7)
GCS_STANDOFF_DISTANCE_M: float = 75.0      # 75m western standoff distance (Rule 7)
GCS_COORDINATES: Tuple[float, float, float] = (-75.0, 500.0, 1.5)  # Operational center (Rule 7)


@dataclass
class MissionInfo:
    name: str
    allotted_time_s: float = MISSION_MAX_DURATION_S
    rth_deadline_s: float = MISSION_RTH_DEADLINE_S
    time_step_s: float = 0.1


@dataclass
class GCSConfig:
    id: str
    latitude_deg: float
    longitude_deg: float
    altitude_m: float
    local_x_m: float
    local_y_m: float
    local_z_m: float
    comm_range_m: float = DIRECT_GCS_RANGE_M   # direct GCS<->UAV radius; distinct from comms.max_range_m (R_COMM)


@dataclass
class GeofenceConfig:
    min_lat: float = 47.390000
    max_lat: float = 47.410000
    min_lon: float = 8.535000
    max_lon: float = 8.570000
    min_alt_m: float = 0.0
    max_alt_m: float = MAX_OPERATIONAL_HEIGHT_M
    min_x_m: float = -100.0
    max_x_m: float = 1020.0
    min_y_m: float = -20.0
    max_y_m: float = 1020.0


@dataclass
class BatteryConfig:
    warning_percent: float = 25.0
    critical_rth_percent: float = BATTERY_RTH_THRESHOLD_PCT
    discharge_rate_per_min: float = 5.0  # 100% / 20 min = 5.0%/min
    uav_max_flight_time_s: float = UAV_MAX_FLIGHT_TIME_S


@dataclass
class SafetyConfig:
    min_separation_m: float = MIN_SEPARATION_M
    max_flight_speed_mps: float = MAX_FLIGHT_SPEED_MPS
    max_poi_reporting_latency_s: float = MAX_POI_REPORTING_LATENCY_S
    speed_noise_tolerance_mps: float = 0.0  # telemetry noise allowance above the limit; 0 = legacy behaviour
    geofence: GeofenceConfig = field(default_factory=GeofenceConfig)
    battery: BatteryConfig = field(default_factory=BatteryConfig)
    separation_guard: str = "none"
    predictive_checks_mode: str = "enforce"

    def __post_init__(self) -> None:
        if self.predictive_checks_mode not in ("warn", "enforce"):
            raise ValueError(f"unknown predictive_checks_mode: {self.predictive_checks_mode!r}")
        if self.separation_guard not in ("none", "brake_backoff"):
            raise ValueError(f"unknown separation_guard: {self.separation_guard!r}")
        if self.separation_guard == "brake_backoff" and self.max_flight_speed_mps > 5.0:
            raise ValueError("brake_backoff requires max_flight_speed_mps <= 5.0")


@dataclass
class CommsConfig:
    default_nominal_range_m: float = MAX_COMM_RANGE_M
    packet_size_bytes: int = 1024
    failure_consecutive_ticks: int = 5
    recovery_timeout_s: float = 15.0
    max_range_m: float = MAX_COMM_RANGE_M


@dataclass
class PointOfInterest:
    id: str
    name: str
    latitude_deg: float
    longitude_deg: float
    altitude_m: float
    priority: int
    dwell_time_s: float
    payload_packets: int
    assigned_uav: Optional[str] = None
    local_x_m: float = 0.0
    local_y_m: float = 0.0
    relative_altitude_m: float = 0.0
    spawn_time_s: float = 0.0
    manifest_west_edge_midpoint: bool = False
    manifest_position_bound: bool = False


class RandomPOIGenerator:
    """
    Generates dynamic Points of Interest with randomized Cartesian positions,
    altitudes, priority tiers, and runtime spawn timestamps adhering to benchmark rules:
      - 10 Dynamic POIs
      - Position: x in [100.0, 900.0] m, y in [100.0, 900.0] m
      - Relative altitude: z in [15.0, 30.0] m
      - Random spawn timestamps: distributed across [0.0, max_spawn_time_s]
      - Random priority tiers: integers 1 to 10
      - Dwell time: 3.0 s
      - Payload packets: 20 to 50 packets
    """

    def __init__(
        self,
        num_pois: int = 10,
        x_bounds: Tuple[float, float] = (100.0, 900.0),
        y_bounds: Tuple[float, float] = (100.0, 900.0),
        alt_bounds: Tuple[float, float] = (15.0, 30.0),
        max_spawn_time_s: float = 120.0,
        dwell_time_s: float = 3.0,
        payload_packet_bounds: Tuple[int, int] = (20, 50),
        seed: Optional[int] = None,
        gcs_lat: float = 47.402241,
        gcs_lon: float = 8.544600,
        gcs_alt: float = 489.5,
    ):
        self.num_pois = num_pois
        self.x_bounds = x_bounds
        self.y_bounds = y_bounds
        self.alt_bounds = alt_bounds
        self.max_spawn_time_s = max_spawn_time_s
        self.dwell_time_s = dwell_time_s
        self.payload_packet_bounds = payload_packet_bounds
        self.seed = seed
        self.gcs_lat = gcs_lat
        self.gcs_lon = gcs_lon
        self.gcs_alt = gcs_alt

    def generate(self) -> List[PointOfInterest]:
        """Generate a list of randomized PointOfInterest objects."""
        rng = random.Random(self.seed)
        pois: List[PointOfInterest] = []

        from uavx.coordinates import local_xy_to_gps

        for i in range(1, self.num_pois + 1):
            lx = round(rng.uniform(self.x_bounds[0], self.x_bounds[1]), 1)
            ly = round(rng.uniform(self.y_bounds[0], self.y_bounds[1]), 1)
            rel_alt = round(rng.uniform(self.alt_bounds[0], self.alt_bounds[1]), 1)
            lat, lon = local_xy_to_gps(lx, ly, self.gcs_lat, self.gcs_lon)
            alt_m = round(self.gcs_alt + rel_alt, 1)
            priority = rng.randint(1, 10)

            # Distribute spawn timestamps across operational timeline
            # E.g. some available at T=0 and others emergent during flight
            spawn_t = round(rng.uniform(0.0, self.max_spawn_time_s), 1)
            if spawn_t < 5.0 or i <= 4:
                spawn_t = 0.0

            packets = rng.randint(self.payload_packet_bounds[0], self.payload_packet_bounds[1])

            pois.append(
                PointOfInterest(
                    id=f"POI_{i}",
                    name=f"Dynamic_POI_{i}",
                    latitude_deg=lat,
                    longitude_deg=lon,
                    altitude_m=alt_m,
                    priority=priority,
                    dwell_time_s=self.dwell_time_s,
                    payload_packets=packets,
                    local_x_m=lx,
                    local_y_m=ly,
                    relative_altitude_m=rel_alt,
                    spawn_time_s=spawn_t,
                )
            )

        return pois


@dataclass
class HomePosition:
    x: float
    y: float
    z: float


@dataclass
class UAVConfig:
    id: str
    mavlink_sysid: int
    mavlink_udp_port: int
    mavlink_address: str
    grpc_port: int
    initial_role: str
    home_position: HomePosition


@dataclass
class LoggingConfig:
    output_dir: str
    summary_file: str
    telemetry_rate_hz: int


@dataclass
class SearchConfig:
    forest_x_min: float = -250.0
    forest_x_max: float = 250.0
    forest_y_min: float = -250.0
    forest_y_max: float = 250.0
    chunk_size_m: float = 50.0
    subcell_size_m: float = 2.0
    survey_altitude_m: float = 22.0
    verification_altitude_m: float = 16.0
    min_coverage_ratio: float = 0.90
    lease_duration_s: float = 120.0
    # Phase 1.4: 7-10 UAV search on validated fleet frame routes (flight/fleet_search_plan.py). Default off: the
    # 1-6 UAV search is unchanged and a 7-10 UAV search stays refused unless this is true.
    fleet_frame_routes: bool = False
    fleet_reservation_retries: int = 10          # denied segment reservation: hold, retry this often, then recover
    fleet_reservation_retry_wall_s: float = 0.5
    fleet_revisit_max_cells: int = 8             # frame-coverage gap revisits per vehicle (route-validated)


@dataclass
class PerceptionConfig:
    aruco_dict_name: str = "DICT_4X4_50"
    min_marker_id: int = 0
    max_marker_id: int = 9
    # UAVSim gimbal camera: 2.0 rad horizontal, square pixels at 640 x 480 (was 60 x 45, which scaled positions by 0.37)
    hfov_deg: float = 114.59155902616465
    vfov_deg: float = 98.86478280568208
    enable_ai_guidance: bool = False
    # Phase 2E: camera-to-GCS reporting. Off unless a mission enables it, so existing missions fly unchanged.
    camera_pipeline_enabled: bool = False
    camera_frame_port: int = 15800
    confirm_frames: int = 2
    report_bandwidth_bytes_per_s: float = 250_000.0   # an assumption: no official radio bandwidth is published
    # Phase 1.2: five-class object detection (perception/objects.py). Off by default; a failure never affects flight.
    object_detection_enabled: bool = False
    object_python: str = ""                   # interpreter that has ultralytics (its own venv)
    object_model_path: str = ""               # a COPY of the weights, outside Git and outside the training workspace
    object_model_sha256: Tuple[str, ...] = ()
    object_conf: float = 0.25
    object_survivor_conf: Optional[float] = None
    object_imgsz: int = 640
    object_iou: float = 0.7
    object_threads: int = 2
    object_device: str = "cpu"
    object_timeout_s: float = 1.0
    object_frame_stride: int = 1
    # None = a marker is confirmed and reported from any altitude (unchanged). A number: only from at or below it; higher
    # sightings are candidates, and the 10 s reporting clock starts at the low-altitude confirmation.
    verify_max_alt_m: Optional[float] = None
    # Phase 1.7 fix (MULTIHOP-04): the divert-and-confirm altitude. None keeps the legacy
    # min(verify_max_alt_m, search_alt) target, which sits EXACTLY on the confirmation ceiling - altitude-hold
    # noise then puts sightings a few cm over the ceiling and they never formalize (measured: a searcher held
    # 57 wall-s at 16.51-16.56 m against a 16.5 m ceiling and never confirmed). Set this comfortably below
    # verify_max_alt_m (15.0 m, the official 15-25 m lower bound) for real margin; it is still clamped to
    # verify_max_alt_m and search_alt so misconfiguration can never divert above the confirmation ceiling.
    verify_divert_alt_m: Optional[float] = None
    low_alt_verification: bool = False
    # P1.5-1UAV-DETECTOR-05 fix: an object candidate verifies and reports on class-confidence + multi-frame
    # consistency alone, independent of any ArUco marker. Off by default: existing missions are unaffected.
    object_report_enabled: bool = False
    object_report_min_observations: int = 3           # distinct frames of the majority class required
    object_report_min_class_share: float = 0.6        # majority class's share of confidence-weighted votes
    object_report_min_mean_confidence: float = 0.3    # majority class's own mean confidence
    # Per-divert-attempt budget in MISSION/SIM seconds (SwarmOrchestrator._verification_at_waypoint_reserved reads
    # self.reporting.clock.now(), the same sim clock VerifierQueue.expire() already uses - never time.monotonic()).
    # Phase 1.7 fix (MULTIHOP-04): the old code bounded this in WALL seconds, so at the measured RTF 5.538 a 60 s
    # wall timeout let one stuck divert burn ~60 * 5.538 = ~332 sim-s of battery; two stuck attempts plus the
    # confirmed ID-6 hover put the searcher at 19.8% and triggered battery RTH with 5 candidates still pending.
    # Bounding this value in sim seconds instead removes the RTF multiplier, so 60 sim-s (tens of seconds, not
    # hundreds) is enough for a divert of a few tens of metres plus settle, regardless of how slow the sim runs.
    verification_timeout_s: float = 60.0
    verification_association_m: float = 8.0
    verification_candidate_max_age_s: float = 120.0
    # Marker detection/confirmation pose-freshness gate (perception/camera_pipeline.py: CameraPipeline.pose_max_age_s,
    # default camera_pipeline.POSE_MAX_AGE_S = 1.0). Separate from coverage_max_pose_age_s below (FrameCoverage's own
    # looser, per-cell-once gate): this one applies to every individual marker sighting.
    detect_max_pose_age_s: float = 1.0
    coverage_max_pose_age_s: float = 1.0
    coverage_max_tilt_deg: float = 30.0
    coverage_min_altitude_m: float = 15.0   # official UAVSim manual: search at 15–25 m
    coverage_max_altitude_m: float = 25.0
    coverage_extent: Optional[Tuple[float, float, float, float]] = None   # default: the manifest's search area
    # P1.5 DETECTOR-04 diagnosis: per-frame raw-frame + raw-proposal + gate-state logging, OFF by default (never
    # changes a detection decision; see perception/diag.py). Written under <mission log dir>/perception_diag/.
    diag_frame_log_enabled: bool = False
    diag_frame_log_every_n: int = 1
    diag_frame_log_max_frames: int = 8000
    diag_frame_log_max_bytes: int = 1_500_000_000
    diag_frame_log_low_conf: float = 0.001


def _diag_frame_log_kwargs(raw: Dict[str, Any]) -> Dict[str, Any]:
    """perception.diag_frame_log.* -> PerceptionConfig.diag_frame_log_* kwargs. Absent -> every default off."""
    d = PerceptionConfig
    return {
        "diag_frame_log_enabled": raw.get("enabled", d.diag_frame_log_enabled) is True,
        "diag_frame_log_every_n": int(raw.get("every_n", d.diag_frame_log_every_n)),
        "diag_frame_log_max_frames": int(raw.get("max_frames", d.diag_frame_log_max_frames)),
        "diag_frame_log_max_bytes": int(raw.get("max_bytes", d.diag_frame_log_max_bytes)),
        "diag_frame_log_low_conf": float(raw.get("low_conf", d.diag_frame_log_low_conf)),
    }


def _object_report_kwargs(raw: Dict[str, Any]) -> Dict[str, Any]:
    """perception.object_report.* -> PerceptionConfig.object_report_* kwargs. Absent -> off, defaults unchanged."""
    d = PerceptionConfig
    return {
        "object_report_enabled": raw.get("enabled", d.object_report_enabled) is True,
        "object_report_min_observations": int(raw.get("min_observations", d.object_report_min_observations)),
        "object_report_min_class_share": float(raw.get("min_class_share", d.object_report_min_class_share)),
        "object_report_min_mean_confidence": float(raw.get("min_mean_confidence", d.object_report_min_mean_confidence)),
    }


@dataclass
class MeshConfig:
    max_link_range_m: float = 100.0
    warning_margin_m: float = 85.0
    isolation_threshold_s: float = 10.0
    relay_1_anchor_pos: Tuple[float, float, float] = (-300.0, 0.0, 25.0)
    gcs_pos: Tuple[float, float, float] = (-365.0, 0.0, 1.5)


@dataclass
class FlightBackendConfig:
    """
    Flight backend selection (Phase 2B). Default "mavsdk" keeps the legacy Stage 1 PX4 path.
    "ardupilot" binds a single UAVSim vehicle from the official manifest (no hardcoded
    ports, sysids or spawn positions) and uses explicit return-to-spawn, never native RTL.
    """
    backend: str = "mavsdk"
    uavsim_manifest_path: str = "/tmp/uavsim/rescue/manifest.json"  # documented `uavsim up` output path
    uavsim_vehicle: Optional[str] = None   # manifest vehicle name or sysid; None -> lowest manifest index
    # Phase 2F multi-UAV: count ('4') or comma list of names/sysids; None -> single-UAV mode (uavsim_vehicle)
    uavsim_vehicles: Optional[str] = None
    # Fewest vehicles that must pass the connection check before ANY takeoff; None -> all selected vehicles
    min_connected_vehicles: Optional[int] = None
    # Phase 2F-1b multi-UAV safety settings (altitude layers, separation budget, timeouts); see flight/fleet_safety.py
    fleet_safety: Optional[Dict[str, Any]] = None
    expected_params: Optional[Dict[str, float]] = None
    # Phase 2F-1b2: optional minimal multi-UAV test profile instead of the search mission (see fleet_safety.ShortHop)
    short_hop: Optional[Dict[str, Any]] = None
    # Phase 2G-1: autonomous ROI search sweep on the hardened fleet path (see flight/search_sweep.SearchSweep)
    search_sweep: Optional[Dict[str, Any]] = None
    # Phase 2H-2 / K15: battery-rotation PLANNING for the search sweep (flight/rotation_plan.py). Report only: the
    # schedule and its feasibility are computed at CHECK and recorded; no mid-mission launch is actuated yet.
    rotation: Optional[Dict[str, Any]] = None
    # Phase 2H-6: report-network connectivity monitor settings (connectivity_monitor.ConnectivityConfig). The monitor is
    # always on (passive); relay_replacement defaults to "none" (no reassignment unless configured explicitly).
    connectivity: Optional[Dict[str, Any]] = None
    connect_timeout_s: float = 30.0
    return_alt_m: float = 20.0             # transit altitude for explicit return-to-spawn (trees reach 6.5 m)
    max_altitude_m: float = 100.0          # hard ceiling applied to commanded setpoints
    speed_command_margin_mps: float = 0.2  # commanded speed = safety limit - margin (Phase 2D)
    sim_stall_abort_wall_s: float = 120.0  # end the mission after this long with no simulation time
    wall_watchdog_floor_rtf: float = 0.05  # slowest real-time factor the wall watchdog budgets for
    wall_watchdog_hard_cap_s: Optional[float] = None  # optional upper bound on that budget, e.g. for a paid VM
    # Opt-in (Phase 2D-FIX): MAVLink sysid the companion uses, sending its own heartbeat. Only needed with
    # config/uavsim_link_failsafe_overlay.parm, whose MAV_GCS_SYSID must match. None = legacy behaviour.
    companion_heartbeat_sysid: Optional[int] = None
    # Phase 1.2: "legacy" = the autopilot's local frame IS the world frame (true only with AHRS_EKF_TYPE 10).
    # "manifest_origin" = convert with the reported EKF origin and the manifest's world origin (required with EKF3).
    local_frame: str = "legacy"


@dataclass
class PlannerConfig:
    enforce_plan_budget: bool = True


@dataclass
class StrategyConfig:
    name: str = "lawnmower"


@dataclass
class LChainConfig:
    asee_mode: bool = False
    asee_fleet_size: int = 8
    asee_slot_of_vehicle: dict = field(default_factory=dict)
    asee_launch_order: list = field(default_factory=list)
    link_target_m: float = 95.0
    altitude_m: float = 25.0
    sweep_speed_mps: float = 3.1
    max_speed_mps: float = 5.0
    slot_tolerance_m: float = 6.0
    sweep_advance_tolerance_m: float = 15.0
    opening_sweep_defer_rotation: bool = True
    concurrent_returns: bool = False
    launch_spacing_s: float = 15.0
    recovery_inflation: float = 1.35
    rotation_cycle_estimate_s: float = 130.0
    rotation_lead_s: float = 30.0
    return_feasibility_model: str = "resource_parallel"
    max_parallel_returns: int = 2
    max_concurrent_launches: int = 2


@dataclass
class MissionConfig:
    mission: MissionInfo
    gcs: GCSConfig
    safety: SafetyConfig
    comms: CommsConfig
    points_of_interest: List[PointOfInterest]
    fleet: List[UAVConfig]
    logging: LoggingConfig
    planner: PlannerConfig = field(default_factory=PlannerConfig)
    search: SearchConfig = field(default_factory=SearchConfig)
    perception: PerceptionConfig = field(default_factory=PerceptionConfig)
    strategy: StrategyConfig = field(default_factory=StrategyConfig)
    l_chain: LChainConfig = field(default_factory=LChainConfig)
    mesh: MeshConfig = field(default_factory=MeshConfig)
    flight_backend: FlightBackendConfig = field(default_factory=FlightBackendConfig)
    evaluation_params_path: Optional[str] = None


def load_mission_config(
    config_path: str | Path = "config/default_mission.yaml",
    randomize_pois: Optional[bool] = None,
    poi_seed: Optional[int] = None,
) -> MissionConfig:
    """Load and parse mission configuration from a YAML file."""
    path = Path(config_path)
    if not path.is_file():
        raise FileNotFoundError(f"Mission config file not found: {path.resolve()}")

    with open(path, "r", encoding="utf-8") as f:
        raw: Dict[str, Any] = yaml.safe_load(f)

    evaluation_path = raw.get("evaluation_params_path")
    if evaluation_path is not None and (not isinstance(evaluation_path, str) or not evaluation_path.strip()):
        raise ValueError("evaluation_params_path must be a non-empty path")

    # Mission Info
    m = raw["mission"]
    mission = MissionInfo(
        name=m["name"],
        allotted_time_s=float(m.get("allotted_time_s", MISSION_MAX_DURATION_S)),
        rth_deadline_s=float(m.get("rth_deadline_s", MISSION_RTH_DEADLINE_S)),
        time_step_s=float(m.get("time_step_s", 0.1)),
    )

    # GCS
    g = raw["gcs"]
    gcs = GCSConfig(
        id=g["id"],
        latitude_deg=float(g["latitude_deg"]),
        longitude_deg=float(g["longitude_deg"]),
        altitude_m=float(g["altitude_m"]),
        local_x_m=float(g["local_x_m"]),
        local_y_m=float(g["local_y_m"]),
        local_z_m=float(g["local_z_m"]),
        comm_range_m=float(g.get("comm_range_m", DIRECT_GCS_RANGE_M)),
    )

    # Safety
    s = raw["safety"]
    gf = s["geofence"]
    bat = s["battery"]
    safety = SafetyConfig(
        min_separation_m=float(s.get("min_separation_m", MIN_SEPARATION_M)),
        max_flight_speed_mps=float(s.get("max_flight_speed_mps", MAX_FLIGHT_SPEED_MPS)),
        separation_guard=str(s.get("separation_guard", "none")),
        predictive_checks_mode=str(s.get("predictive_checks_mode", "enforce")),
        max_poi_reporting_latency_s=float(s.get("max_poi_reporting_latency_s", MAX_POI_REPORTING_LATENCY_S)),
        speed_noise_tolerance_mps=float(s.get("speed_noise_tolerance_mps", 0.0)),
        geofence=GeofenceConfig(
            min_lat=float(gf.get("min_lat", 47.390000)),
            max_lat=float(gf.get("max_lat", 47.410000)),
            min_lon=float(gf.get("min_lon", 8.535000)),
            max_lon=float(gf.get("max_lon", 8.570000)),
            min_alt_m=float(gf.get("min_alt_m", 0.0)),
            max_alt_m=float(gf.get("max_alt_m", MAX_OPERATIONAL_HEIGHT_M)),
            min_x_m=float(gf.get("min_x", gf.get("min_x_m", -100.0))),
            max_x_m=float(gf.get("max_x", gf.get("max_x_m", 1020.0))),
            min_y_m=float(gf.get("min_y", gf.get("min_y_m", -20.0))),
            max_y_m=float(gf.get("max_y", gf.get("max_y_m", 1020.0))),
        ),
        battery=BatteryConfig(
            warning_percent=float(bat.get("warning_percent", 25.0)),
            critical_rth_percent=float(bat.get("critical_rth_percent", BATTERY_RTH_THRESHOLD_PCT)),
            discharge_rate_per_min=float(bat.get("discharge_rate_per_min", 5.0)),
            uav_max_flight_time_s=float(bat.get("uav_max_flight_time_s", UAV_MAX_FLIGHT_TIME_S)),
        ),
    )

    # Comms
    c = raw["comms"]
    comms = CommsConfig(
        default_nominal_range_m=float(c.get("default_nominal_range_m", MAX_COMM_RANGE_M)),
        packet_size_bytes=int(c.get("packet_size_bytes", 1024)),
        failure_consecutive_ticks=int(c.get("failure_consecutive_ticks", 5)),
        recovery_timeout_s=float(c.get("recovery_timeout_s", 15.0)),
        max_range_m=float(c.get("max_range_m", MAX_COMM_RANGE_M)),
    )

    # PoIs
    gcs_lat = float(raw["gcs"]["latitude_deg"])
    gcs_lon = float(raw["gcs"]["longitude_deg"])
    gcs_alt = float(raw["gcs"]["altitude_m"])
    from uavx.coordinates import gps_to_local_xy, local_xy_to_gps

    should_randomize = randomize_pois
    if should_randomize is None:
        should_randomize = raw.get("randomize_pois", False) or raw.get("poi_generation", {}).get("randomize", False)

    if poi_seed is None:
        poi_seed = raw.get("poi_seed", raw.get("poi_generation", {}).get("seed", None))

    if should_randomize:
        poi_gen_cfg = raw.get("poi_generation", {})
        num_pois = int(poi_gen_cfg.get("num_pois", 10))
        max_spawn_t = float(poi_gen_cfg.get("max_spawn_time_s", 120.0))
        gen = RandomPOIGenerator(
            num_pois=num_pois,
            max_spawn_time_s=max_spawn_t,
            seed=poi_seed,
            gcs_lat=gcs_lat,
            gcs_lon=gcs_lon,
            gcs_alt=gcs_alt,
        )
        pois = gen.generate()
    else:
        pois = []
        for p in raw.get("points_of_interest", []):
            lx = float(p.get("local_x_m", 0.0))
            ly = float(p.get("local_y_m", 0.0))
            rel_alt = float(p.get("relative_altitude_m", 0.0))

            if "latitude_deg" in p and "longitude_deg" in p:
                p_lat = float(p["latitude_deg"])
                p_lon = float(p["longitude_deg"])
                if "local_x_m" not in p or "local_y_m" not in p:
                    lx, ly = gps_to_local_xy(p_lat, p_lon, gcs_lat, gcs_lon)
            else:
                p_lat, p_lon = local_xy_to_gps(lx, ly, gcs_lat, gcs_lon)

            alt_m = float(p.get("altitude_m", gcs_alt + (rel_alt if rel_alt > 0 else 20.0)))
            if rel_alt == 0.0 and alt_m > gcs_alt:
                rel_alt = alt_m - gcs_alt

            pois.append(
                PointOfInterest(
                    id=p["id"],
                    name=p["name"],
                    latitude_deg=p_lat,
                    longitude_deg=p_lon,
                    altitude_m=alt_m,
                    priority=int(p["priority"]),
                    dwell_time_s=float(p.get("dwell_time_s", 3.0)),
                    payload_packets=int(p["payload_packets"]),
                    assigned_uav=p.get("assigned_uav"),
                    local_x_m=lx,
                    local_y_m=ly,
                    relative_altitude_m=rel_alt,
                    spawn_time_s=float(p.get("spawn_time_s", 0.0)),
                    manifest_west_edge_midpoint=bool(p.get("manifest_west_edge_midpoint", False)),
                )
            )

    # Fleet
    fleet = [
        UAVConfig(
            id=u["id"],
            mavlink_sysid=int(u["mavlink_sysid"]),
            mavlink_udp_port=int(u.get("mavlink_udp_port", 14540 + idx)),
            mavlink_address=u.get("mavlink_address", f"udp://:{u.get('mavlink_udp_port', 14540 + idx)}"),
            grpc_port=int(u["grpc_port"]),
            initial_role=u["initial_role"],
            home_position=HomePosition(
                x=float(u["home_position"]["x"]),
                y=float(u["home_position"]["y"]),
                z=float(u["home_position"]["z"]),
            ),
        )
        for idx, u in enumerate(raw.get("fleet", []))
    ]

    # Logging
    log = raw["logging"]
    logging_cfg = LoggingConfig(
        output_dir=log["output_dir"],
        summary_file=log["summary_file"],
        telemetry_rate_hz=int(log["telemetry_rate_hz"]),
    )

    # Search (Optional Phase 1)
    search_cfg = SearchConfig()
    if "search" in raw:
        srch = raw["search"]
        search_cfg = SearchConfig(
            forest_x_min=float(srch.get("forest_x_min", -250.0)),
            forest_x_max=float(srch.get("forest_x_max", 250.0)),
            forest_y_min=float(srch.get("forest_y_min", -250.0)),
            forest_y_max=float(srch.get("forest_y_max", 250.0)),
            chunk_size_m=float(srch.get("chunk_size_m", 50.0)),
            subcell_size_m=float(srch.get("subcell_size_m", 2.0)),
            survey_altitude_m=float(srch.get("survey_altitude_m", 22.0)),
            verification_altitude_m=float(srch.get("verification_altitude_m", 16.0)),
            min_coverage_ratio=float(srch.get("min_coverage_ratio", 0.90)),
            lease_duration_s=float(srch.get("lease_duration_s", 120.0)),
            fleet_frame_routes=srch.get("fleet_frame_routes", False) is True,
            fleet_reservation_retries=int(srch.get("fleet_reservation_retries", 10)),
            fleet_reservation_retry_wall_s=float(srch.get("fleet_reservation_retry_wall_s", 0.5)),
            fleet_revisit_max_cells=int(srch.get("fleet_revisit_max_cells", 8)),
        )

    # Perception (Optional Phase 1)
    perception_cfg = PerceptionConfig()
    if "perception" in raw:
        perc = raw["perception"]
        perception_cfg = PerceptionConfig(
            aruco_dict_name=str(perc.get("aruco_dict_name", "DICT_4X4_50")),
            min_marker_id=int(perc.get("min_marker_id", 0)),
            max_marker_id=int(perc.get("max_marker_id", 9)),
            detect_max_pose_age_s=float(perc.get("detect_max_pose_age_s", PerceptionConfig.detect_max_pose_age_s)),
            coverage_max_pose_age_s=float(perc.get("coverage_max_pose_age_s", PerceptionConfig.coverage_max_pose_age_s)),
            coverage_max_tilt_deg=float(perc.get("coverage_max_tilt_deg", PerceptionConfig.coverage_max_tilt_deg)),
            coverage_min_altitude_m=float(perc.get("coverage_min_altitude_m", PerceptionConfig.coverage_min_altitude_m)),
            coverage_max_altitude_m=float(perc.get("coverage_max_altitude_m", PerceptionConfig.coverage_max_altitude_m)),
            hfov_deg=float(perc.get("hfov_deg", PerceptionConfig.hfov_deg)),
            vfov_deg=float(perc.get("vfov_deg", PerceptionConfig.vfov_deg)),
            enable_ai_guidance=bool(perc.get("enable_ai_guidance", False)),
            camera_pipeline_enabled=bool(perc.get("camera_pipeline_enabled", False)),
            camera_frame_port=int(perc.get("camera_frame_port", 15800)),
            confirm_frames=int(perc.get("confirm_frames", 2)),
            report_bandwidth_bytes_per_s=float(perc.get("report_bandwidth_bytes_per_s", 250_000.0)),
            object_detection_enabled=perc.get("object_detection_enabled", False) is True,
            object_python=str(perc.get("object_python", "")),
            object_model_path=str(perc.get("object_model_path", "")),
            object_model_sha256=tuple(str(h) for h in perc.get("object_model_sha256", ())),
            object_conf=float(perc.get("object_conf", 0.25)),
            object_survivor_conf=float(perc["object_survivor_conf"]) if perc.get("object_survivor_conf") is not None else None,
            object_imgsz=int(perc.get("object_imgsz", 640)),
            object_iou=float(perc.get("object_iou", 0.7)),
            object_threads=int(perc.get("object_threads", 2)),
            object_device=str(perc.get("object_device", "cpu")).lower(),
            object_timeout_s=float(perc.get("object_timeout_s", 1.0)),
            object_frame_stride=int(perc.get("object_frame_stride", 1)),
            verify_max_alt_m=float(perc["verify_max_alt_m"]) if perc.get("verify_max_alt_m") is not None else None,
            verify_divert_alt_m=float(perc["verify_divert_alt_m"]) if perc.get("verify_divert_alt_m") is not None else None,
            low_alt_verification=perc.get("low_alt_verification", False) is True,
            verification_timeout_s=float(perc.get("verification_timeout_s", 60.0)),
            verification_association_m=float(perc.get("verification_association_m", 8.0)),
            verification_candidate_max_age_s=float(perc.get("verification_candidate_max_age_s", 120.0)),
            coverage_extent=tuple(float(v) for v in perc["coverage_extent"]) if perc.get("coverage_extent") else None,
            **_diag_frame_log_kwargs(perc.get("diag_frame_log") or {}),
            **_object_report_kwargs(perc.get("object_report") or {}),
        )

    # Logical Mesh (Optional Phase 1)
    mesh_cfg = MeshConfig()
    if "mesh" in raw:
        mc = raw["mesh"]
        mesh_cfg = MeshConfig(
            max_link_range_m=float(mc.get("max_link_range_m", 100.0)),
            warning_margin_m=float(mc.get("warning_margin_m", 85.0)),
            isolation_threshold_s=float(mc.get("isolation_threshold_s", 10.0)),
            relay_1_anchor_pos=tuple(mc.get("relay_1_anchor_pos", (-300.0, 0.0, 25.0))),
            gcs_pos=tuple(mc.get("gcs_pos", (-365.0, 0.0, 1.5))),
        )

    # Flight backend (Optional Phase 2B; absent -> legacy MAVSDK)
    fb_cfg = FlightBackendConfig()
    if "flight_backend" in raw:
        fb = raw["flight_backend"] or {}
        vehicle_sel = fb.get("uavsim_vehicle")
        fb_cfg = FlightBackendConfig(
            backend=str(fb.get("backend", fb_cfg.backend)).lower(),
            uavsim_manifest_path=str(fb.get("uavsim_manifest_path", fb_cfg.uavsim_manifest_path)),
            uavsim_vehicle=str(vehicle_sel) if vehicle_sel is not None else None,
            uavsim_vehicles=(str(fb["uavsim_vehicles"]) if fb.get("uavsim_vehicles") is not None else None),
            min_connected_vehicles=(int(fb["min_connected_vehicles"])
                                    if fb.get("min_connected_vehicles") is not None else None),
            fleet_safety=(dict(fb["fleet_safety"]) if fb.get("fleet_safety") else None),
            expected_params=(dict(fb["expected_params"]) if fb.get("expected_params") is not None else None),
            short_hop=(dict(fb["short_hop"]) if fb.get("short_hop") else None),
            search_sweep=(dict(fb["search_sweep"]) if fb.get("search_sweep") else None),
            rotation=(dict(fb["rotation"]) if fb.get("rotation") is not None else None),
            connectivity=(dict(fb["connectivity"]) if fb.get("connectivity") is not None else None),
            connect_timeout_s=float(fb.get("connect_timeout_s", fb_cfg.connect_timeout_s)),
            return_alt_m=float(fb.get("return_alt_m", fb_cfg.return_alt_m)),
            max_altitude_m=float(fb.get("max_altitude_m", fb_cfg.max_altitude_m)),
            speed_command_margin_mps=float(fb.get("speed_command_margin_mps", fb_cfg.speed_command_margin_mps)),
            sim_stall_abort_wall_s=float(fb.get("sim_stall_abort_wall_s", fb_cfg.sim_stall_abort_wall_s)),
            wall_watchdog_floor_rtf=float(fb.get("wall_watchdog_floor_rtf", fb_cfg.wall_watchdog_floor_rtf)),
            wall_watchdog_hard_cap_s=(float(fb["wall_watchdog_hard_cap_s"])
                                      if fb.get("wall_watchdog_hard_cap_s") is not None else None),
            companion_heartbeat_sysid=(int(fb["companion_heartbeat_sysid"])
                                       if fb.get("companion_heartbeat_sysid") is not None else None),
            local_frame=str(fb.get("local_frame", "legacy")),
        )

    chain = LChainConfig()
    if (raw.get("strategy") or {}).get("name", "lawnmower") == "l_chain":
        chain_raw = raw.get("l_chain") or {}
        defer = chain_raw.get("opening_sweep_defer_rotation", True)
        if (not isinstance(defer, bool) or not isinstance(chain_raw.get("concurrent_returns", False), bool)
                or not isinstance(chain_raw.get("asee_mode", False), bool)):
            raise ValueError("invalid or unsafe l_chain configuration")
        integer_keys = {"max_parallel_returns", "max_concurrent_launches", "asee_fleet_size"}
        if any(isinstance(chain_raw.get(k), bool) or not isinstance(chain_raw.get(k), int)
               for k in integer_keys if k in chain_raw):
            raise ValueError("invalid or unsafe l_chain configuration")
        mapping = chain_raw.get("asee_slot_of_vehicle", {})
        launch_order = chain_raw.get("asee_launch_order", [])
        if (not isinstance(mapping, dict) or not isinstance(launch_order, list)
                or any(isinstance(v, bool) or not isinstance(v, int) for v in list(mapping.values()) + launch_order)
                or (mapping and sorted(mapping.values()) != list(range(len(mapping))))
                or (launch_order and sorted(launch_order) != list(range(len(launch_order))))
                or (mapping and launch_order and len(mapping) != len(launch_order))):
            raise ValueError("invalid ASEE slot mapping or launch order")
        chain = LChainConfig(**{key: (value if key in integer_keys | {"opening_sweep_defer_rotation", "concurrent_returns", "asee_mode", "return_feasibility_model", "asee_slot_of_vehicle", "asee_launch_order"} else float(value))
                                for key, value in chain_raw.items()})
        selection = (raw.get("flight_backend") or {}).get("uavsim_vehicles")
        selectors = str(selection).split(",") if selection is not None else []
        vals = (*(v for v in vars(chain).values() if isinstance(v, (int, float))), safety.min_separation_m, safety.max_flight_speed_mps,
                safety.battery.warning_percent, safety.battery.critical_rth_percent,
                gcs.comm_range_m, comms.max_range_m)
        reserve = float(((raw.get("flight_backend") or {}).get("search_sweep") or {}).get("endurance_reserve_fraction", .25))
        if (not all(math.isfinite(v) for v in vals)
                or not 0 < chain.link_target_m <= min(95.0, comms.max_range_m, gcs.comm_range_m)
                or not 0 < chain.altitude_m < 40.0
                or not 0 < chain.sweep_speed_mps <= 3.1
                or not 0 < chain.max_speed_mps <= min(5.0, safety.max_flight_speed_mps)
                or not 0 < chain.slot_tolerance_m <= 6.0
                or chain.sweep_advance_tolerance_m < chain.slot_tolerance_m
                or chain.launch_spacing_s < 15.0 or chain.recovery_inflation < 1.35
                or chain.rotation_cycle_estimate_s <= 0 or chain.rotation_lead_s < 0
                or chain.return_feasibility_model not in ("resource_parallel", "wave_parallel", "serial_legacy")
                or chain.asee_fleet_size < 1
                or not 1 <= chain.max_parallel_returns <= 4
                or not 1 <= chain.max_concurrent_launches <= 3
                or safety.min_separation_m < 20.0
                or safety.battery.warning_percent < 25.0
                or safety.battery.critical_rth_percent < 20.0
                or not math.isfinite(reserve) or not .25 <= reserve < 1
                or len(fleet) > 14 or len(selectors) > 14):
            raise ValueError("invalid or unsafe l_chain configuration")

    return MissionConfig(
        mission=mission,
        gcs=gcs,
        safety=safety,
        comms=comms,
        points_of_interest=pois,
        fleet=fleet,
        logging=logging_cfg,
        planner=PlannerConfig(enforce_plan_budget=raw.get("planner", {}).get("enforce_plan_budget", True)),
        search=search_cfg,
        perception=perception_cfg,
        strategy=StrategyConfig(name=str((raw.get("strategy") or {}).get("name", "lawnmower"))),
        l_chain=chain,
        mesh=mesh_cfg,
        flight_backend=fb_cfg,
        evaluation_params_path=evaluation_path,
    )

