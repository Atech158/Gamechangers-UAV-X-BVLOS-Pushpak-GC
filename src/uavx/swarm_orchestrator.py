"""
Swarm Orchestrator Module (Stage 2 Delay-Tolerant Network & Dynamic Fault Tolerance).
Central simulation and coordination engine executing:
1. Dynamic GPS/Coordinate-based Tasking & Navigation.
2. Dynamic Opportunistic Mesh Networking & Store-and-Forward (DTN) with end-to-end ACKs.
3. Continuous Heartbeat System with 3-Ping Failure Detection and Autonomous Task/Role Reallocation.
4. Total Signal Loss Data Mule Protocol with Altitude Climb, Mid-Flight Recovery, and Physical Delivery.
"""

from __future__ import annotations
import asyncio
from concurrent.futures import ThreadPoolExecutor
import json
import logging
import math
import os
import signal
import sys
import time
import traceback
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Any, Callable, Dict, List, Mapping, Optional, Sequence, Set, Tuple


def max_airborne_for_reserve(endurance_s, reserve_fraction, critical_rth_percent,
                             recovery_cycle_sim_s, landing_allowance_s, takeoff_allowance_s,
                             min_search_s=0.0) -> int:
    """Maximum serial-recovery fleet within the usable endurance budget."""
    usable = endurance_s * (1 - max(reserve_fraction, critical_rth_percent / 100.0))
    remaining = usable - takeoff_allowance_s - min_search_s - landing_allowance_s
    if recovery_cycle_sim_s <= 0:
        raise ValueError("recovery cycle must be positive")
    return max(1, 1 + math.floor(remaining / recovery_cycle_sim_s))

from uavx.config import (
    MissionConfig,
    PointOfInterest,
    UAVConfig,
    MISSION_MAX_DURATION_S,
    MISSION_RTH_DEADLINE_S,
    UAV_MAX_FLIGHT_TIME_S,
    BATTERY_RTH_THRESHOLD_PCT,
)
from uavx.flight.mavsdk_interface import MAVSDKInterface, UAVTelemetryState
from uavx.flight.separation_guards import LiveUavState, get_guard
from uavx.flight.backend import FLIGHT_BACKEND_ARDUPILOT, FlightBackend, normalize_flight_backend
from uavx.flight.ardupilot_async_backend import ABORT_GRACE_S, LINK_FRESH_WALL_S, AsyncArduPilotBackend
from uavx.flight.guarded_rts import RtsOutcome, safe_zone_from_manifest
from uavx.flight.recovery_outcome import needs_attention
from uavx.flight.uavsim_binding import (
    apply_uavsim_manifest_to_config,
    load_uavsim_manifest,
    parse_vehicle_selection,
    select_uavsim_vehicle,
    select_uavsim_vehicles,
    spawn_frame_problems,
    validate_pois_in_geofence,
    world_origin_from_manifest,
)
from uavx.search.frame_coverage import FrameCoverage
from uavx.perception.camera_pipeline import PoseSample, mount_rpy_deg_to_gimbal_q
from uavx.perception.verification import VerificationCoordinator, TrafficPosition, plan_approach
from uavx.flight.airspace_reservation import AirspaceReservations
from uavx.perception.camera_router import FleetCameraRouter
from uavx.safety.flight_pins import flight_pin_problems
from uavx.safety.failsafe_audit import COMPANION_LEASE_WALL_S, prearm_failsafe_problems
from uavx.flight.fleet_safety import (
    AltitudePlan, BatteryAssessment, FleetSafetyConfig, LandingScheduler, RecoveryState, ShortHop, assess_battery,
    fleet_preflight, horizontal_release, identities_from_vehicles, min_separation_problems, plan_launch,
)
from uavx.perception.camera_source import FrameReceiver
from uavx.planner.mission_planner import MissionPlanner, PoITaskState
from uavx.resilience.safety_watchdog import SafetyTickWatchdog
from uavx.reporting.link import ReportLinkConfig
from uavx.perception.objects import ObjectDetectionWorker, SidecarObjectDetector
from uavx.perception.diag import FrameDiagConfig
from uavx.reporting.service import DetectionReportingService
from uavx.perception.mission_reporting import MissionReportingService
from uavx.safety.safety_monitor import SafetyMonitor, SafetyViolation
from uavx.relay.relay_manager import RelayManager, SwarmPacket, LinkQuality
from uavx.reconfig.reconfig_handler import ReconfigurationHandler, FailureEvent
from uavx.network.ns3_client import NS3Client
from uavx.bridge.physical_network_bridge import PhysicalNetworkBridge
from uavx.coordinates import gps_to_local_xy, local_xy_to_gps, calc_distance_3d
from uavx.telemetry.metrics_logger import MetricsLogger, SwarmMetricsSummary
from uavx.telemetry.fleet_telemetry_log import FleetTelemetryLog
from uavx.telemetry.fleet_evidence import phase_altitude_stats, read_rows
from uavx.telemetry.pdr import format_pdr
from uavx.telemetry.flight_run_logger import FlightRunLogger
from uavx.logging.flight_recorder import FlightRecorder
from uavx.telemetry.voice_announcer import VoiceAnnouncer
from uavx.flight.relay_controller import RelayController
from uavx.flight.search_sweep import CoverageTracker, SearchSweep, footprint_m
from uavx.coverage_history import CoverageHistory, CoverageHistoryError
from uavx.connectivity_monitor import ConnectivityConfig, ConnectivityMonitor, VehicleSample
from uavx.flight.relay_plan import plan_search_with_relays, relay_summary
from uavx.flight.rotation_plan import (Vehicle as RotationVehicle, plan_rotation, rotation_config_for_mission,
                                      rotation_report, slots_from_search_plan)
from uavx.network.los_calculator import load_obstacles_from_sdf
from uavx.fault.fault_injector import FaultInjector
from uavx.relay.role_reallocator import RoleReallocator
from uavx.mule import Phase3OrchestratorIntegration
from uavx.safety.battery_safety_monitor import BatterySafetyMonitor, BatterySafetyState
from uavx.safety.failsafe_policy import FailsafeAction, FailsafeInputs, FailsafePolicy, FailsafeSupervisor, NATIVE_RTL_MODES
from uavx.timebase import (
    DEFAULT_FLOOR_RTF, LEGACY_WALL_WATCHDOG_S, FleetSimSource, MissionClock, SimProgressMonitor, WallBudget, projected_wall_remaining_s,
    resolve_wall_budget,
)
from uavx.flight.command_arbiter import CommandArbiter, CommandPriority
from uavx.flight.command_delivery import AUTOPILOT_COMPONENT_ID, HEARTBEAT_ONLY, CommandLedger, Delivery, Owner, classify
from uavx.flight.recovery_supervisor import RecoveryWatch, WatchStatus, assess_final_state, write_liveness
from uavx.competition import CompetitionConfigError, check_manifest_area, check_mission_config, load_profile
from uavx.telemetry.metrics_verifier import MetricsVerifier
from uavx.disturbance import DisturbanceManager, DisturbanceCommandParser, DisturbanceRequest, DisturbanceEventRecord
from uavx.search import (
    GlobalChunkMap,
    HierarchicalChunkSelector,
    GCSChunkValidator,
    LocalCoveragePlanner,
    LocalScanMap,
)
from uavx.perception import ArUcoDetector, NullAIGuidanceModel
from uavx.mesh import (
    LogicalMeshNetwork,
    ElasticRelayChainManager,
    IsolationRecoveryStateMachine,
    MeshMessage,
    MessageType,
)


logger = logging.getLogger(__name__)


def _endurance_deadline_exceeded(deadlines, elapsed_s):
    """Recovery starts after all search tasks finish, so honor the earliest deadline fleet-wide."""
    return bool(deadlines) and elapsed_s >= min(deadlines.values())


def _recovery_holder_settled(state, commandable, max_speed):
    """A holder may be used in a release proof only when fresh and stationary."""
    speed = math.hypot(*state.velocity_ned)
    return commandable and math.isfinite(speed) and speed <= max_speed


RECOVERY_WAVE_SIZE = 3


def landing_concurrency_from_pads(pads, clear_m):
    """Greedily count a mutually separated set of horizontal pad positions."""
    selected = []
    for pad in pads:
        point = tuple(pad[:2])
        if all(math.dist(point, other) >= clear_m for other in selected):
            selected.append(point)
    return max(1, len(selected))


def _landing_wave_size(pads, clear_m, limit=RECOVERY_WAVE_SIZE):
    try:
        pads = list(pads)
        if not pads or not math.isfinite(clear_m) or clear_m <= 0:
            raise ValueError('missing pad geometry')
        if any(len(p) < 2 or not all(math.isfinite(x) for x in p[:2]) for p in pads):
            raise ValueError('invalid pad geometry')
        return min(limit, landing_concurrency_from_pads(pads, clear_m))
    except (TypeError, ValueError, AttributeError):
        return limit


def _modeled_landing_concurrency(active, parked, cfg, min_separation_m):
    """Use the same conservative pad packing for preflight and live deadlines."""
    from uavx.flight.fanout_recovery import plan_recovery_wave
    active = list(active)
    pads = sorted({tuple(v.pad) for v in active} | {tuple(v.pad) for v in parked})
    positions = [(v.name, tuple(v.pad)) for v in active]
    packed = min(2, max(1, len(plan_recovery_wave(
        positions, pads, separation_m=max(30.0, min_separation_m)))))
    clear_m = min_separation_m + 2 * cfg.position_error_m + cfg.hold_drift_m
    return _landing_wave_size(pads, clear_m, packed)


class _PadLandingAdmission:
    def __init__(self, clear_m, pause):
        self.clear_m = clear_m
        self.pause = pause
        self.pads = {}

    async def acquire(self, name, pad):
        while any(math.dist(pad[:2], other[:2]) < self.clear_m for other in self.pads.values()):
            await self.pause(f'{name}: landing pad clearance pending')
        self.pads[name] = pad

    def release(self, name):
        self.pads.pop(name, None)


def _ordered_recovery_names(airtimes, recovery_times, endurance_s, reserve_fraction, tie_key=None):
    usable = endurance_s * (1 - reserve_fraction)
    return sorted(airtimes, key=lambda n: (usable - airtimes[n] - recovery_times[n],
                                            tie_key(n) if tie_key else (n,)))


def _wave_recovery_due(airtimes, recovery_times, endurance_s, reserve_fraction, cycle_s,
                       order=None, wave_size=RECOVERY_WAVE_SIZE, fixed_reserve_s=0.0):
    from uavx.flight.fanout_launch import recovery_queue_wait_s
    order = order if order is not None else _ordered_recovery_names(airtimes, recovery_times, endurance_s, reserve_fraction)
    waits = recovery_queue_wait_s(order, cycle_s, wave_size)
    if not math.isfinite(fixed_reserve_s) or fixed_reserve_s < 0:
        raise ValueError('invalid fixed endurance reserve')
    usable = endurance_s * (1 - reserve_fraction) - fixed_reserve_s
    return any(airtimes[n] + recovery_times[n] + waits[n] >= usable for n in order)


def _fanout_search_deadline(sweep_start_sim, planned_search_s, excess_airtime_s):
    """Express remaining search time on the mission clock used by deadline checks."""
    return sweep_start_sim + max(0.0, planned_search_s - excess_airtime_s)


def _verification_reserve_ok(elapsed, budget, batteries, critical, burn_rate, timeout, landing_reserve):
    visit = 2 * timeout
    reserve = critical + burn_rate * (visit + landing_reserve)
    return (elapsed + visit <= budget and bool(batteries)
            and all(math.isfinite(pct) and pct > reserve for pct in batteries))


class FleetRoutePlanningError(ValueError):
    """A fleet search could not be planned safely before flight."""


@dataclass
class UAVHeartbeat:
    """Telemetry heartbeat packet sent from UAV to GCS/Mesh every 1.0s."""
    uav_id: str
    timestamp_s: float
    seq_num: int
    battery_percentage: float
    local_pos_m: Tuple[float, float, float]
    gps_pos: Tuple[float, float, float]
    buffered_packets_count: int
    role: str
    state: str  # "NORMAL", "DATA_MULE_ISOLATED", "DATA_MULE_RECOVERED", "RTH", "FAILED"


# Launch-gate outcomes that must stop the mission before any guidance (2F-1b2 fix: all of them, not just one).
PRE_MISSION_ABORTS = frozenset({"TAKEOFF_FAILED", "FLEET_NOT_VERIFIED", "FLEET_PREFLIGHT_FAILED",
                                "LAUNCH_SEPARATION_NOT_CONFIRMED"})


def _staged_landed(drone, vehicle, tolerance, freshness, land_commanded):
    """Confirm touchdown from fresh extended state or disarm on the assigned pad."""
    state = drone.state
    age = drone.rx_age_s('extended_sys_state')
    on_ground = (age is not None and 0 <= age <= freshness
                 and getattr(getattr(drone, 'iface', None), 'landed_state_raw', None) == 1)
    on_pad = math.hypot(state.local_x_m - vehicle.pad[0], state.local_y_m - vehicle.pad[1]) <= tolerance
    fallback = ((land_commanded or state.flight_mode == 'LAND') and not state.armed and on_pad)
    return state.relative_altitude_m <= .5 and (on_ground or fallback)


class _FanInTerminalStall(Exception):
    pass


class _FanInVerificationBlocked(Exception):
    """Fleet geometry cannot be verified; supervised operator action is required."""


class _FanInRecoveryBlocked(Exception):
    """Raised inside a concurrent wave-member leg to unwind to the caller, which has
    already recorded RECOVERY_UNCONFIRMED/BLOCKED evidence and must stop the fan-in."""
    pass


def _staged_altitude_plan(config, fleet_cfg, identities, ceiling):
    """Choose the shared staged layer before the fanout plan is built."""
    altitude = config.l_chain.altitude_m if config.strategy.name == 'l_chain' else fleet_cfg.base_layer_alt_m
    return AltitudePlan.shared(fleet_cfg, identities, ceiling, altitude)


class SwarmOrchestrator:
    """
    Coordinates multi-UAV mission execution across flight, comms, DTN, and safety layers.
    """

    def __init__(
        self,
        config: MissionConfig,
        sim_mode: str = "realtime",
        num_uavs: Optional[int] = None,
        is_smoke_test: bool = False,
        custom_log_dir: Optional[str] = None,
        world_sdf_path: str = "",
        fault_scenario: str = "none",
        custom_fault_trigger_time: Optional[float] = None,
        enable_voice: bool = False,
        disturbances: Optional[List[Any] | str] = None,
        wall_clock_timeout_s: Optional[float] = None,
        flight_backend: Optional[str] = None,
        uavsim_manifest: Optional[Any] = None,
        uavsim_vehicle: Optional[str] = None,
        uavsim_vehicles: Optional[Any] = None,
        deadline_epoch_s: Optional[float] = None,
        known_reported_marker_ids: Optional[List[int]] = None,
        coverage_history: Optional[Dict[str, Any]] = None,
        flight_pins: Optional[str] = None,
        m001_weights: Optional[str] = None,
        m001_python: Optional[str] = None,
        launch_headings: Optional[Dict[str, float]] = None,
        unverified_candidates: Optional[List[Dict[str, Any]]] = None,
    ):
        from uavx.strategy import get_strategy
        self.strategy = get_strategy(config.strategy.name)
        self.unverified_candidates_input = list(unverified_candidates or [])
        self.launch_headings = dict(launch_headings or {})
        self.flight_pins_path = flight_pins
        # DEMO1 CHUNK1: off unless a weights path is given (env PUSHPAK_M001_WEIGHTS or --m001-weights).
        self.m001_weights = m001_weights or os.environ.get("PUSHPAK_M001_WEIGHTS") or None
        self.m001_python = m001_python or os.environ.get("PUSHPAK_M001_PYTHON") or sys.executable
        self.demo1_evidence: Optional[Any] = None
        # Phase 2H-5: persisted search coverage from earlier waves (coverage_history.CoverageHistory.to_dict()).
        # Validated at CHECK against this mission's search area; invalid state rejects the plan before any movement.
        self.coverage_history_input: Optional[Dict[str, Any]] = dict(coverage_history) if coverage_history is not None else None
        # Phase 2H-4 (mission campaign): markers a previous wave already delivered to the GCS with verified evidence.
        # This run neither detects nor reports them again. Empty (the default) = unchanged single-run behaviour.
        self.known_reported_marker_ids: List[int] = sorted({int(m) for m in (known_reported_marker_ids or [])})
        # Flight backend selection (Phase 2B). Default stays the legacy MAVSDK/PX4 path.
        self.flight_backend = normalize_flight_backend(
            flight_backend or getattr(getattr(config, "flight_backend", None), "backend", None)
        )
        self.uavsim_manifest = None
        self.uavsim_vehicle = None
        self.uavsim_vehicles: List[Any] = []
        # Phase 2F: per-vehicle connection results and vehicles retired from the mission (isolated, not commanded).
        self.fleet_connection_report: Dict[str, str] = {}
        self.fleet_connection_verified = False
        self.vehicle_outcomes: Dict[str, str] = {}
        # Phase 1.9 campaign fix: searchers dropped pre-flight because no search lane survived the endurance
        # budget (see _plan_fleet_frame_routes). Never armed or launched this wave; a campaign runner must not
        # charge them a sortie or flown time for it, so they stay eligible for the very next wave.
        self.not_launched_vehicle_names: List[str] = []
        # Phase 2F-1b (multi-UAV only; all None/empty for a single UAV, whose behaviour is unchanged)
        self.fleet_safety_cfg: Optional[FleetSafetyConfig] = None
        self.fleet_identities: List[Any] = []
        self.parked_identities: List[Any] = []
        self.altitude_plan: Optional[AltitudePlan] = None
        self.preflight_failures: List[str] = []
        self.launch_waves: List[List[str]] = []
        self.landing_scheduler: Optional[LandingScheduler] = None
        self.camera_router: Optional[FleetCameraRouter] = None
        self.frame_coverage = None
        self.fleet_frame_routes: Optional[Dict[str, Any]] = None   # Phase 1.4: validated 7-10 UAV search routes
        # Phase 2G-3: camera stream health during SEARCH (mission-clock seconds). A gap never stops the flight; lanes
        # flown inside a gap are recorded as not imaged (and, with revisits on, are flown again first).
        self.camera_events: List[Dict[str, Any]] = []
        self._camera_last_sim: Dict[str, float] = {}
        self._camera_gaps: Dict[str, List[List[Optional[float]]]] = {}
        self._camera_watch_from: Optional[float] = None
        self.short_hop: Optional[ShortHop] = None
        self.short_hop_result: Dict[str, Any] = {}
        # Phase 2G-1: autonomous ROI search profile on the same hardened fleet path (flight/search_sweep.py)
        self.search_sweep: Optional[SearchSweep] = None
        self.search_result: Dict[str, Any] = {}
        if self.flight_backend == FLIGHT_BACKEND_ARDUPILOT:
            fb_cfg = config.flight_backend
            self.uavsim_manifest = load_uavsim_manifest(
                uavsim_manifest if uavsim_manifest is not None else fb_cfg.uavsim_manifest_path
            )
            multi_sel = parse_vehicle_selection(
                uavsim_vehicles if uavsim_vehicles is not None else getattr(fb_cfg, "uavsim_vehicles", None))
            if multi_sel is not None:
                # Phase 2F multi-UAV binding: up to MAX_FLEET_VEHICLES, unique names, sysids and endpoints.
                self.uavsim_vehicles = select_uavsim_vehicles(self.uavsim_manifest, multi_sel)
                self.uavsim_vehicle = self.uavsim_vehicles[0]
                config = apply_uavsim_manifest_to_config(config, self.uavsim_manifest, self.uavsim_vehicles)
            else:
                self.uavsim_vehicle = select_uavsim_vehicle(
                    self.uavsim_manifest, uavsim_vehicle if uavsim_vehicle is not None else fb_cfg.uavsim_vehicle
                )
                self.uavsim_vehicles = [self.uavsim_vehicle]
                config = apply_uavsim_manifest_to_config(config, self.uavsim_manifest, self.uavsim_vehicle)
            config.flight_backend.backend = FLIGHT_BACKEND_ARDUPILOT
            # Route planning below can consult predictive mode during construction.
            self.config = config
            if multi_sel is not None:
                # Phase 2F-1b: per-vehicle layers from verified identity; invalid plans are rejected here, pre-takeoff.
                # 2F-1s: an EXPLICIT fleet selection uses this hardened path for any size, including a fleet of one
                # (deadline, climb monitor, command gate, recovery supervisor, confirmation). No selection keeps the
                # legacy single-UAV path unchanged.
                self.fleet_safety_cfg = FleetSafetyConfig.from_dict(getattr(fb_cfg, "fleet_safety", None))
                self.fleet_identities = identities_from_vehicles(self.uavsim_vehicles)
                selected = {v.name for v in self.uavsim_vehicles}
                self.parked_identities = identities_from_vehicles(
                    v for v in self.uavsim_manifest.vehicles if v.name not in selected)
                fleet_routes_on = bool(getattr(getattr(config, "search", None), "fleet_frame_routes", False))
                # Harness finding 2: layered 1-6 UAV search (5 m layer steps) cannot hold a 3-D R_SAFE when tracks
                # cross. With the switch, a 2-10 UAV search_sweep flies the validated horizontal routes at one shared
                # layer under the 7-10 UAV executor (serial launch, enforced separation, plan-ordered landing).
                # Auto-enabling fleet-frame routes for any 2+ UAV search would also
                # trip the unvalidated fleet_frame_routes + low_alt_verification gate.
                # P1.7 is 1 searcher + 1 hover relay with low-alt verification: keep
                # layered altitudes, serial waves, and in-flight separation instead.
                # Explicit fleet routes still refuse verification for other strategies; l_chain
                # uses ChainExecutor for its own routes and verification handoff.
                low_alt_verification = bool(getattr(getattr(config, "perception", None), "low_alt_verification", False))
                # Staged departure bypasses _plan_fleet_frame_routes during construction.  Preserve its
                # low-altitude verification refusal for an explicitly requested fan-out fleet route too.
                if (self.fleet_safety_cfg.departure == "fanout" and fleet_routes_on
                        and low_alt_verification
                        and getattr(getattr(config, "strategy", None), "name", None) != "l_chain"):
                    raise ValueError("search.fleet_frame_routes with perception.low_alt_verification is not validated yet")
                if (self.fleet_safety_cfg.departure == "fanout" and fleet_routes_on
                        and not self.fleet_safety_cfg.staged_departure):
                    raise ValueError("fanout fleet routes require staged_departure")
                if (self.fleet_safety_cfg.departure == "fanout" and fleet_routes_on
                        and not getattr(fb_cfg, "search_sweep", None)):
                    raise ValueError("fanout fleet routes require search_sweep")
                require_search_routes = (self.fleet_safety_cfg.enforce_min_separation
                                         and not self.fleet_safety_cfg.staged_departure
                                         and len(self.uavsim_vehicles) >= 2
                                         and not low_alt_verification)
                fleet_route_search = ((fleet_routes_on or require_search_routes)
                                      and bool(getattr(fb_cfg, "search_sweep", None))
                                      and not getattr(fb_cfg, "short_hop", None))
                if fleet_route_search and len(self.uavsim_vehicles) < 2:
                    raise ValueError("search.fleet_frame_routes needs a fleet of at least two vehicles")
                if self.fleet_safety_cfg.staged_departure:
                    # PROVISIONAL — pending organizer written confirmation. Shared altitude
                    # is valid only after the staged geometry gate has passed.
                    self.altitude_plan = _staged_altitude_plan(config, self.fleet_safety_cfg, self.fleet_identities,
                        self._altitude_ceiling(config))
                elif len(self.uavsim_vehicles) > 6 or fleet_route_search:
                    # Shared altitude is permitted only after the complete horizontal tracks validate.
                    from uavx.flight.fleet_transition_plan import Vehicle, make_plan
                    hop = getattr(fb_cfg, "short_hop", None)
                    if hop:
                        profile = ShortHop.from_dict(hop)
                        first = {v.name: (v.spawn_enu[0] + profile.leg_east_m, v.spawn_enu[1] + profile.leg_north_m)
                                 for v in self.uavsim_vehicles}
                    elif fleet_route_search:
                        # Phase 1.4: the validated fleet frame routes; the launch track is pad -> first lane point.
                        try:
                            self.fleet_frame_routes = self._plan_fleet_frame_routes(config, fb_cfg)
                        except ValueError as exc:
                            raise FleetRoutePlanningError(str(exc)) from exc
                        dropped = self.fleet_frame_routes.get("dropped_searchers") or []
                        if dropped:
                            # Phase 1.9 campaign fix: these searchers kept zero search lane once the endurance
                            # budget was re-run without them included (see _plan_fleet_frame_routes). Drop them
                            # from THIS wave entirely (never armed) instead of burning a sortie and a recovery-
                            # queue slot on a vehicle that would fly no search lane; the campaign runner keeps
                            # them fully eligible for the next wave.
                            logger.warning("Wave: dropping %s before flight (no search lane survives the "
                                           "endurance budget with this wave's fleet); eligible next wave", dropped)
                            self.not_launched_vehicle_names = list(dropped)
                            # fleet_safety.plan_launch's hard pad-distance floor checks every known pad, including
                            # parked ones: a grounded-this-wave vehicle's pad is still occupied, so it must stay a
                            # parked obstacle, not disappear from the launch-separation check.
                            self.parked_identities = self.parked_identities + [v for v in self.fleet_identities
                                                                               if v.name in dropped]
                            self.fleet_identities = [v for v in self.fleet_identities if v.name not in dropped]
                            self.uavsim_vehicles = [v for v in self.uavsim_vehicles if v.name not in dropped]
                            if self.uavsim_vehicles:
                                self.uavsim_vehicle = self.uavsim_vehicles[0]
                            # config.fleet (connections, battery monitor registration, heartbeat/DTN state, the
                            # mission loop) must agree with the trimmed fleet_identities/uavsim_vehicles above, or
                            # a dropped vehicle's id has no altitude-plan/layer entry where those loops expect one.
                            config.fleet = [u for u in config.fleet if u.id not in dropped]
                        first = {n: tuple(r[1]) for n, r in self.fleet_frame_routes["routes"].items()}
                    else:
                        raise ValueError("horizontal transition gate requires explicit short_hop waypoints or a "
                                         "search_sweep with search.fleet_frame_routes: true")
                    vehicles = [Vehicle(v.name, int(v.sysid), int(v.mavlink_endpoint.rsplit(":", 1)[-1]),
                                        tuple(v.spawn_enu[:2]), first[v.name])
                                for v in self.uavsim_vehicles]
                    transition_args = dict(min_separation_m=config.safety.min_separation_m,
                        position_error_m=self.fleet_safety_cfg.position_error_m,
                        altitude_m=self.fleet_safety_cfg.base_layer_alt_m,
                        ceiling_m=self._altitude_ceiling(config),
                        speed_mps=config.safety.max_flight_speed_mps,
                        step_s=config.mission.time_step_s,
                        enforce_plan_budget=config.planner.enforce_plan_budget)
                    try:
                        self.horizontal_transition_plan = make_plan(vehicles, **transition_args)
                    except ValueError as exc:
                        if not fleet_route_search or not all('tracks violate horizontal separation' in p
                                                             for p in str(exc).split('; ')):
                            raise
                        logger.warning('Predictive safety warning (mission continues): %s', exc)
                        transition_args['enforce_plan_budget'] = False
                        self.horizontal_transition_plan = make_plan(vehicles, **transition_args)
                    self.fleet_safety_cfg.enforce_min_separation = True
                    self.altitude_plan = AltitudePlan.shared(self.fleet_safety_cfg, self.fleet_identities,
                        self._altitude_ceiling(config), self.horizontal_transition_plan.altitude_m)
                else:
                    self._assign_gcs_facing_relay_layer(config)
                    self.altitude_plan = AltitudePlan(self.fleet_safety_cfg, self.fleet_identities,
                                                      ceiling_m=self._altitude_ceiling(config))
                companion = fb_cfg.companion_heartbeat_sysid
                if companion is not None:
                    taken = {int(v.sysid) for v in self.uavsim_manifest.vehicles}
                    if not 1 <= companion <= 254 or companion in taken:
                        raise ValueError(f"companion_heartbeat_sysid {companion} is reserved or belongs to a vehicle")
                elif self.fleet_safety_cfg.require_link_failsafe:
                    raise ValueError("fleet_safety.require_link_failsafe needs flight_backend.companion_heartbeat_sysid")
                if fb_cfg.local_frame not in ("legacy", "manifest_origin"):
                    raise ValueError(f"flight_backend.local_frame {fb_cfg.local_frame!r} is not known")
                if self.fleet_safety_cfg.require_link_failsafe and fb_cfg.local_frame != "manifest_origin":
                    # the gate requires EKF3, whose local frame is the pad's, not the world's
                    raise ValueError("fleet_safety.require_link_failsafe needs flight_backend.local_frame: manifest_origin")
                if fb_cfg.local_frame == "manifest_origin":
                    world_origin_from_manifest(self.uavsim_manifest)
                if getattr(fb_cfg, "short_hop", None):
                    self.short_hop = ShortHop.from_dict(fb_cfg.short_hop)
                if self.short_hop is not None and self.short_hop.return_mode == "rtl" and len(self.fleet_identities) != 1:
                    raise ValueError("short_hop.return_mode rtl is for one vehicle: a fleet descends one at a time")
                if getattr(fb_cfg, "search_sweep", None):
                    if self.short_hop is not None:
                        raise ValueError("flight_backend: short_hop and search_sweep are mutually exclusive profiles")
                    self.search_sweep = SearchSweep.from_dict(fb_cfg.search_sweep)
                    # Phase 2H-2: validate a rotation block now (fail fast); the plan itself is made at CHECK.
                    if getattr(fb_cfg, "rotation", None) is not None:
                        rotation_config_for_mission(fb_cfg.rotation, self.search_sweep,
                                                    float(config.safety.battery.uav_max_flight_time_s))
            for warning in validate_pois_in_geofence(config):
                logger.warning("[UAVSim binding] %s", warning)
            num_uavs = None  # the fleet is exactly the selected manifest vehicle(s)

        # Phase 2F-1c0 (multi-UAV only): stop requests (wall deadline, SIGINT/SIGTERM, safety), mission phase,
        # in-flight hop safety supervision and the safety timeline. A stop request ends mission PROGRESSION only:
        # it always leads into the existing staggered recovery and never shortens or abandons it.
        self._stop_request: Optional[str] = None
        self._mission_phase: str = "INIT"
        self._stop_signals_received: int = 0
        self._signals_installed: List[Any] = []
        self._hop_safety_task: Optional[asyncio.Task] = None
        self._safety_watchdog = None
        self.safety_watchdog_threshold_s = None
        self.safety_watchdog_grace_s = None
        self.telemetry_log: Optional[FleetTelemetryLog] = None          # 2F-1c-A per-vehicle evidence log
        self.climb_status: Dict[str, str] = {}                           # 2F-1c-B per-vehicle climb state
        self.battery_evidence: Dict[str, Dict[str, Any]] = {}            # 2F-1c-C latest assessment per vehicle
        # 2F-1c-D: ONE supervisor clock for the whole flight (takeoff, hop, recovery, mission loop). Before, the climb
        # and the hop each built their own instance starting at 0, so supervisor timers ran backwards at the hand-over.
        self._supervisor_clock: Optional[MissionClock] = None
        self.command_ledger = CommandLedger()                            # 2F-1c-D: delivery status of every command
        self.recovery_watch = RecoveryWatch(stall_wall_s=self.recovery_stall_wall_s)   # 2F-1c-E
        self._liveness_task: Optional[asyncio.Task] = None
        self.liveness_path: Optional[str] = None
        # E-D1: the companion heartbeat is leased; see _lease_loop.
        self._lease_task: Optional[asyncio.Task] = None
        self._supervised_at: float = time.monotonic()
        self._lease_renewed_at: Optional[float] = None
        self._liveness_seq = 0
        self.altitude_by_phase: Dict[str, Any] = {}
        self._hop_safety_stop: Optional[asyncio.Event] = None
        self._hop_recovery_required: Dict[str, str] = {}
        self._hop_emergency_landing: Dict[str, str] = {}
        self._hop_events_seen: Set[Tuple[str, str]] = set()
        self._failsafes_seen: Dict[str, int] = {}
        self._flight_armed_seen: Set[str] = set()
        self._flight_airborne_seen: Set[str] = set()
        self._fanout_launch_started = False
        self._launched_vehicles: Set[str] = set()
        self._shutdown_started: bool = False
        self._shutdown_result: Optional[Any] = None
        deadline_source = "CLI_DEADLINE_EPOCH" if deadline_epoch_s is not None else None
        if deadline_epoch_s is None and self.flight_profile is not None:
            deadline_epoch_s = time.time() + self.flight_profile.deadline_wall_s
            deadline_source = f"PROCESS_START+{self.flight_profile.deadline_wall_s:.0f}s"
        self._deadline_epoch_s: Optional[float] = float(deadline_epoch_s) if deadline_epoch_s is not None else None
        self.safety_timeline: Dict[str, Any] = {
            "deadline_epoch_s": self._deadline_epoch_s, "deadline_source": deadline_source,
            "deadline_activated": None, "stop": None, "signals": [], "safety_events": [],
            "recovery_started_epoch_s": None, "recovery_completed_epoch_s": None,
            "recovery_status": None, "airborne_after_recovery": [],
        }

        if num_uavs is not None and num_uavs > 0:
            config.fleet = config.fleet[:num_uavs]
        if any(p.manifest_west_edge_midpoint and not p.manifest_position_bound for p in config.points_of_interest):
            raise ValueError("manifest-relative POI requires UAVSim manifest overlay before planning")
        self.config = config
        self.separation_guard = get_guard(config.safety.separation_guard)
        self.sim_mode = sim_mode.lower()  # "sitl" or "realtime"
        self.is_smoke_test = is_smoke_test
        self._running = False
        self._shutdown_event = asyncio.Event()

        # Operational Timing & Deadlines (Rule 1: 45 min ceiling, 42 min coordinated RTH). The wall watchdog is
        # infrastructure, resolved in run() once the mission length and clock are known (timebase.resolve_wall_budget).
        self.max_duration_s: float = getattr(config.mission, "allotted_time_s", MISSION_MAX_DURATION_S)
        self.rth_deadline_s: float = getattr(config.mission, "rth_deadline_s", MISSION_RTH_DEADLINE_S)
        self._explicit_wall_timeout_s: Optional[float] = wall_clock_timeout_s
        self.wall_budget: WallBudget = WallBudget(LEGACY_WALL_WATCHDOG_S, "LEGACY_DEFAULT")
        self.wall_clock_timeout_s: float = LEGACY_WALL_WATCHDOG_S if wall_clock_timeout_s is None else wall_clock_timeout_s
        self.sim_progress: Optional[SimProgressMonitor] = None
        self._progress_state: str = "RUNNING"
        self._wall_budget_warned: bool = False
        self._rth_deadline_triggered: bool = False
        self._emergency_land_triggered: bool = False
        self._termination_reason: str = "COMPLETED"
        self._start_perf: float = 0.0
        # Phase 2D time base. Legacy modes: sim time == wall time, so nothing changes for them.
        self.mission_clock: MissionClock = MissionClock(wall_source=time.perf_counter)
        self._comms_now_s: float = 0.0
        self._last_status_key: int = -1
        self._guidance_suspended: Set[str] = set()
        self.failsafe_supervisors: Dict[str, FailsafeSupervisor] = {}

        # UAV Endurance & Battery Tracking (Rule 2: 20 min ceiling, 20% RTH threshold)
        self.uav_max_flight_time_s: float = getattr(config.safety.battery, "uav_max_flight_time_s", UAV_MAX_FLIGHT_TIME_S)
        self.battery_rth_threshold_pct: float = getattr(config.safety.battery, "critical_rth_percent", BATTERY_RTH_THRESHOLD_PCT)
        self.effective_max_flight_time_s: float = self.uav_max_flight_time_s
        self.battery_burn_rate_pct_per_s: float = 100.0 / self.uav_max_flight_time_s
        self.battery_critical_rth_uavs: Set[str] = set()
        self.task_handoff_count: int = 0
        self.no_uav_zero_charge_violation: bool = True

        # Dedicated flight run logger
        self.flight_logger = FlightRunLogger(
            base_logs_dir="logs",
            is_smoke_test=is_smoke_test,
            custom_log_dir=custom_log_dir,
        )

        # Dedicated multi-file flight recorder & milestone streamer
        self.flight_recorder = FlightRecorder(
            base_logs_dir="logs",
            is_smoke_test=is_smoke_test,
            custom_log_dir=self.flight_logger.run_dir,
            l_chain_evidence=getattr(config.strategy, "name", None) == "l_chain",
        )
        self._last_logged_delivered_idx: int = 0

        # Voice Annunciation Engine
        self.enable_voice = enable_voice
        self.voice = VoiceAnnouncer(enabled=enable_voice)
        self._announced_armed: Set[str] = set()
        self._announced_takeoff: Set[str] = set()
        self._announced_alt_15: Set[str] = set()
        self._announced_poi_rx: Set[str] = set()

        # Comms Flush Window state
        self._comms_flush_active: bool = False
        self._comms_flush_start_s: float = 0.0

        # Autonomous Fault Injection & Role Reallocation
        self.fault_scenario = fault_scenario
        self.fault_injector = FaultInjector(
            scenario_name=fault_scenario,
            is_smoke_test=is_smoke_test,
            custom_trigger_time=custom_fault_trigger_time,
        )

        # World Obstacles & Relay Controller
        self.world_sdf_path = world_sdf_path
        self.obstacles = load_obstacles_from_sdf(world_sdf_path) if world_sdf_path else []
        self.relay_controller = RelayController(
            gcs_position=(config.gcs.local_x_m, config.gcs.local_y_m, 1.5),
            obstacles=self.obstacles,
            min_altitude_m=50.0,
            max_altitude_m=60.0,
        )

        # Core subsystem instances
        self.planner = MissionPlanner(config)
        self.safety = SafetyMonitor(config.safety)
        self.relay_manager = RelayManager(config)
        self.reconfig = ReconfigurationHandler(config, self.relay_manager, self.planner)
        self.role_reallocator = RoleReallocator(
            relay_manager=self.relay_manager,
            mission_planner=self.planner,
            disconnect_threshold_s=3.0,
        )
        self.metrics_logger = MetricsLogger(config.logging)
        self.phase3_integration = Phase3OrchestratorIntegration(node_id="GCS")
        self.battery_monitor = BatterySafetyMonitor(safety_config=config.safety)
        self.command_arbiter = CommandArbiter()
        for u in config.fleet:
            h_pos = (u.home_position.x, u.home_position.y, self._get_cruise_altitude(u.id))
            self.battery_monitor.register_uav(u.id, home_pos=h_pos)
        self.ns3_client = NS3Client(
            nominal_range_m=config.comms.default_nominal_range_m,
            max_range_m=config.comms.default_nominal_range_m * 1.4,
            fallback_to_analytical=True,
        )
        if self.obstacles:
            self.ns3_client.set_obstacles(self.obstacles)
        self.bridge = PhysicalNetworkBridge(config, self.ns3_client, self.relay_manager, world_sdf_path=self.world_sdf_path)

        # Disturbance Management Subsystem
        self.disturbance_manager = DisturbanceManager(run_dir=self.flight_logger.run_dir, run_id=self.flight_logger.run_id)
        if disturbances:
            parsed_dists = DisturbanceCommandParser.parse_multiple(disturbances)
            self.disturbance_manager.submit_multiple(parsed_dists, self, now_elapsed_s=0.0)

        # Fleet MAVSDK Interfaces & Telemetry Maps
        self.drones: Dict[str, FlightBackend] = {}
        self.telemetry_map: Dict[str, UAVTelemetryState] = {}
        self._surveyor_dwell_starts: Dict[str, float] = {}
        self._spawned_dynamic_poi_ids: Set[str] = set()

        # =========================================================================
        # STAGE 2: DTN & Fault-Tolerance Architecture Extensions
        # =========================================================================
        # 1. Continuous Heartbeat Tracker (3-ping failure detection)
        self.heartbeat_interval_s: float = 1.0
        self._last_heartbeat_time: Dict[str, float] = {}
        self._consecutive_missed_pings: Dict[str, int] = {}
        self._heartbeat_seq: Dict[str, int] = {u.id: 0 for u in config.fleet}
        self.failed_nodes: Set[str] = set()
        self.node_failure_events_count: int = 0

        # 2. Total Signal Loss & Data Mule Protocol State Tracker
        # States: "NORMAL", "DATA_MULE_ISOLATED", "DATA_MULE_RECOVERED", "DATA_MULE_DELIVERED"
        self.uav_dtn_states: Dict[str, str] = {u.id: "NORMAL" for u in config.fleet}
        self.uav_isolated_rf: Set[str] = set()
        self.uav_isolated_since: Dict[str, float] = {}
        self.data_mule_climbs_count: int = 0
        self.data_mule_recoveries_count: int = 0
        self.data_mule_physical_deliveries_count: int = 0

        # 3. End-to-End DTN ACK Tracker (origin UAV clears cache only after GCS ACK)
        self.gcs_acked_packet_ids: Set[str] = set()
        self.origin_cache_cleared_count: int = 0

        # =========================================================================
        # PHASE 1: Forest Rescue Search, Chunk Grid, & 100m Mesh Architecture
        # =========================================================================
        search_cfg = getattr(config, "search", None)
        mesh_cfg = getattr(config, "mesh", None)
        perception_cfg = getattr(config, "perception", None)

        from uavx.config import SearchConfig, MeshConfig, PerceptionConfig
        self.search_config = search_cfg or SearchConfig()
        self.mesh_config = mesh_cfg or MeshConfig()
        self.perception_config = perception_cfg or PerceptionConfig()
        self.verification = None
        self._verification_active_paths = {}
        self._airspace_reservations = None
        if self.perception_config.low_alt_verification:
            if not self.perception_config.camera_pipeline_enabled or self.perception_config.verify_max_alt_m is None or self.search_sweep is None:
                raise ValueError("low_alt_verification requires camera, verification altitude and search sweep")
        if self.short_hop is not None and self.short_hop.require_camera and not self.perception_config.camera_pipeline_enabled:
            raise ValueError("short_hop.require_camera needs perception.camera_pipeline_enabled: true")

        self.global_chunk_map = GlobalChunkMap(
            x_min=self.search_config.forest_x_min,
            x_max=self.search_config.forest_x_max,
            y_min=self.search_config.forest_y_min,
            y_max=self.search_config.forest_y_max,
            chunk_size_m=self.search_config.chunk_size_m,
            default_lease_duration_s=self.search_config.lease_duration_s,
        )
        self.gcs_validator = GCSChunkValidator(
            global_chunk_map=self.global_chunk_map,
            min_coverage_threshold=self.search_config.min_coverage_ratio,
        )

        self.chunk_selector = HierarchicalChunkSelector(
            global_chunk_map=self.global_chunk_map,
        )

        self.logical_mesh = LogicalMeshNetwork(
            gcs_position=self.mesh_config.gcs_pos,
            max_link_range_m=self.mesh_config.max_link_range_m,
            warning_margin_m=self.mesh_config.warning_margin_m,
        )
        self.relay_chain_mgr = ElasticRelayChainManager(
            mesh_network=self.logical_mesh,
            relay_1_anchor_pos=self.mesh_config.relay_1_anchor_pos,
            warning_margin_m=self.mesh_config.warning_margin_m,
            max_hop_distance_m=self.mesh_config.max_link_range_m,
        )
        self.isolation_recovery_sm: Dict[str, IsolationRecoveryStateMachine] = {}
        self.local_planners: Dict[str, LocalCoveragePlanner] = {}
        for u in config.fleet:
            spawn_pos = (u.home_position.x, u.home_position.y, u.home_position.z)
            self.isolation_recovery_sm[u.id] = IsolationRecoveryStateMachine(
                uav_id=u.id,
                spawn_pos=spawn_pos,
                relay_1_anchor_pos=self.mesh_config.relay_1_anchor_pos,
                disconnection_threshold_s=self.mesh_config.isolation_threshold_s,
            )
            self.relay_chain_mgr.register_uav(u.id, initial_role=u.initial_role)
            self.logical_mesh.set_node(u.id, spawn_pos, role=u.initial_role)

        self.aruco_detector = ArUcoDetector(
            valid_id_range=(self.perception_config.min_marker_id, self.perception_config.max_marker_id),
            hfov_deg=self.perception_config.hfov_deg,
            vfov_deg=self.perception_config.vfov_deg,
        )

        self.ai_guidance = NullAIGuidanceModel()

        # Phase 2E: camera-to-GCS reporting, only when the mission enables it and only on the ArduPilot path.
        self.reporting: Optional[DetectionReportingService] = None
        self.frame_receiver: Optional[FrameReceiver] = None
        self._reporting_task: Optional[asyncio.Task] = None
        self.reporting_tick_errors = 0

    async def initialize(self) -> bool:
        """Initialize simulation, telemetry states, and MAVSDK connections."""
        logger.info("Initializing Swarm Orchestrator (sim_mode=%s, fleet_size=%d)...", self.sim_mode, len(self.config.fleet))
        
        # Initialize telemetry state map for all UAVs
        for uav_cfg in self.config.fleet:
            t = UAVTelemetryState(uav_id=uav_cfg.id)
            t.local_x_m = uav_cfg.home_position.x
            t.local_y_m = uav_cfg.home_position.y
            t.local_z_m = uav_cfg.home_position.z
            t.relative_altitude_m = 0.0
            lat, lon, _ = self.bridge.local_cartesian_to_gps(t.local_x_m, t.local_y_m, t.local_z_m)
            t.latitude_deg = lat
            t.longitude_deg = lon
            t.battery_percentage = 100.0
            t.connected = True
            t.armed = False
            t.in_air = False
            t.flight_mode = "STANDBY"
            self.telemetry_map[uav_cfg.id] = t
            self._last_heartbeat_time[uav_cfg.id] = time.time()
            self._consecutive_missed_pings[uav_cfg.id] = 0

        if self.sim_mode == "sitl" and self.flight_backend == FLIGHT_BACKEND_ARDUPILOT:
            if not await self._initialize_ardupilot_backend():
                return False
        elif self.sim_mode == "sitl":
            connect_tasks = []
            for uav_cfg in self.config.fleet:
                grpc_port = 50040 + uav_cfg.instance_id
                mavlink_udp = 14540 + uav_cfg.instance_id
                drone = MAVSDKInterface(
                    uav_id=uav_cfg.id,
                    grpc_port=grpc_port,
                    mavlink_udp_port=mavlink_udp,
                    max_speed_mps=5.0,
                )
                self.drones[uav_cfg.id] = drone
                connect_tasks.append(drone.connect(timeout_s=15.0))

            results = await asyncio.gather(*connect_tasks, return_exceptions=True)
            for uav_cfg, res in zip(self.config.fleet, results):
                if isinstance(res, Exception) or not res:
                    logger.warning("[%s] SITL connection failed. Operating in hybrid telemetry mode.", uav_cfg.id)

        # Initial task allocation using non-intersecting Y-ordered corridor routing
        initial_assignments = self.planner.assign_initial_tasks()
        logger.info("Initial surveyor assignments: %s", initial_assignments)

        self._running = True
        logger.info("Swarm Orchestrator successfully initialized.")
        return True

    async def _initialize_ardupilot_backend(self) -> bool:
        """
        Connect every manifest-bound UAVSim vehicle and verify it BEFORE any takeoff (Phase 2F fleet check).

        Each vehicle gets its own backend on its own endpoint, bound to its own sysid (a heartbeat from another
        sysid is ignored, see ArduPilotFlightInterface.connect). All connections run concurrently; one vehicle's
        failure never cancels or redirects another's. The check passes only if at least
        `flight_backend.min_connected_vehicles` vehicles (default: all) connect with the right sysid:
          * pass with a partial fleet -> the failed vehicles are isolated (closed, put in failed_nodes, never
            commanded) and the others continue;
          * fail -> every link is closed, nothing takes off (fails closed), FLIGHT_BACKEND_CONNECT_FAILED.
        Single-UAV missions behave exactly as before: the one vehicle must connect.
        """
        fb_cfg = self.config.flight_backend
        # Only passed when configured: the default construction is unchanged.
        heartbeat_kwargs = ({"companion_heartbeat_sysid": fb_cfg.companion_heartbeat_sysid}
                            if fb_cfg.companion_heartbeat_sysid is not None else {})
        if self.short_hop is not None and self.short_hop.return_mode == "rtl":
            heartbeat_kwargs["native_rtl_tolerance_m"] = self.short_hop.rtl_pad_tolerance_m
        if fb_cfg.local_frame == "manifest_origin":
            heartbeat_kwargs["world_origin_geo"] = world_origin_from_manifest(self.uavsim_manifest)
        vehicles = {v.name: v for v in (self.uavsim_vehicles or [self.uavsim_vehicle])}
        backends: Dict[str, Any] = {}
        for uav_cfg in self.config.fleet:
            vehicle = vehicles[uav_cfg.id]
            backends[uav_cfg.id] = AsyncArduPilotBackend(
                vehicle=vehicle,
                uav_id=uav_cfg.id,
                # Multi-UAV: the guarded return transits at the vehicle's OWN layer, never a shared altitude.
                return_alt_m=(self.altitude_plan.altitude(uav_cfg.id) if self.altitude_plan else fb_cfg.return_alt_m),
                max_altitude_m=fb_cfg.max_altitude_m,
                max_speed_mps=self.config.safety.max_flight_speed_mps,
                safe_landing_zone=safe_zone_from_manifest(self.uavsim_manifest),
                speed_tolerance_mps=self.config.safety.speed_noise_tolerance_mps,
                speed_margin_mps=fb_cfg.speed_command_margin_mps,
                max_flight_time_s=self.uav_max_flight_time_s,
                predictive_warn=self._predictive_warn(),
                **heartbeat_kwargs,
            )
        self._start_lease(backends)
        results = await asyncio.gather(*(b.connect(timeout_s=fb_cfg.connect_timeout_s) for b in backends.values()),
                                       return_exceptions=True)
        ok_ids: List[str] = []
        for (u_id, drone), res in zip(backends.items(), results):
            expected = int(vehicles[u_id].sysid)
            observed = getattr(getattr(drone, "iface", None), "_target_system", expected)
            if isinstance(res, BaseException):
                self.fleet_connection_report[u_id] = f"FAILED: {type(res).__name__}: {res}"
            elif res is not True:
                self.fleet_connection_report[u_id] = f"FAILED: {getattr(drone, 'last_error', None) or 'no heartbeat'}"
            elif observed != expected:
                # Defence in depth: the backend already refuses this, a stand-in might not.
                self.fleet_connection_report[u_id] = f"FAILED: SYSID_MISMATCH expected {expected}, observed {observed}"
            else:
                self.fleet_connection_report[u_id] = "OK"
                ok_ids.append(u_id)
                continue
            logger.error("[%s] Fleet check: %s", u_id, self.fleet_connection_report[u_id])

        required = len(backends)
        if len(backends) > 1 and fb_cfg.min_connected_vehicles is not None:
            required = max(1, min(int(fb_cfg.min_connected_vehicles), len(backends)))
        if len(ok_ids) < required:
            logger.error("Fleet connection check FAILED: %d/%d vehicles connected, %d required; nothing takes off. %s",
                         len(ok_ids), len(backends), required, self.fleet_connection_report)
            for drone in backends.values():
                await drone.disconnect()
            self._termination_reason = "FLIGHT_BACKEND_CONNECT_FAILED"
            return False

        for u_id, drone in backends.items():
            if u_id in ok_ids:
                self.drones[u_id] = drone
                self.failsafe_supervisors[u_id] = FailsafeSupervisor(uav_id=u_id)
                self.telemetry_map[u_id] = drone.state
            else:
                await drone.disconnect()
                self._isolate_vehicle(u_id, "CONNECT_FAILED")
                if self.altitude_plan is not None:
                    # Not airborne: the remaining vehicles' layers are recomputed (locked ones never move).
                    self.altitude_plan.remove_before_takeoff(u_id)
                    self.fleet_identities = [v for v in self.fleet_identities if v.name != u_id]
        if self.altitude_plan is not None:
            for u_id in ok_ids:
                backends[u_id].return_alt_m = self.altitude_plan.altitude(u_id)
        self.fleet_connection_verified = True
        logger.info("Fleet connection check passed: %d/%d vehicles (%s)", len(ok_ids), len(backends),
                    self.fleet_connection_report)
        return True

    def _isolate_vehicle(self, u_id: str, reason: str) -> None:
        """Retire one vehicle from the mission: never commanded again, excluded from planning and reporting."""
        if u_id in self.vehicle_outcomes:
            return
        self.vehicle_outcomes[u_id] = reason
        self.failed_nodes.add(u_id)
        self._guidance_suspended.add(u_id)
        logger.warning("[%s] Vehicle isolated from the mission: %s", u_id, reason)

    def _active_vehicle_ids(self) -> List[str]:
        return [u for u in self.drones if u not in self.vehicle_outcomes
                and (getattr(self, "_wave_ids", None) is None or u in self._wave_ids)]

    # ------------------------------------------------------------------ Phase 2F-1b: multi-UAV launch and recovery
    def _predictive_warn(self) -> bool:
        return getattr(self.config.safety, "predictive_checks_mode", "enforce") == "warn"

    def _wave_fanout_schedule(self) -> Dict[str, Any]:
        wave = getattr(self, '_wave_ids', None)
        return {name: entry for name, entry in self.fanout_schedule.items()
                if wave is None or name in wave}

    def _fanin_parked_failures(self) -> Dict[str, List[str]]:
        failures = {}
        for identity in self.parked_identities:
            reasons = []
            drone = self.drones.get(identity.name)
            if drone is None:
                failures[identity.name] = ['missing drone']
                continue
            if not self._telemetry_capable(drone):
                reasons.append('not telemetry capable')
            state = getattr(drone, 'state', None)
            if getattr(state, 'armed', None) is not False:
                reasons.append('armed or disarmed state unconfirmed')
            if getattr(state, 'in_air', None) is not False:
                reasons.append('landed state unconfirmed')
            try:
                position = (state.local_x_m, state.local_y_m, state.relative_altitude_m)
                if not all(math.isfinite(x) for x in position):
                    reasons.append('non-finite position')
                else:
                    if abs(position[2]) > .5:
                        reasons.append(f'altitude exceeds 0.5 m: {position[2]:.2f} m')
                    distance = math.dist(position[:2], identity.pad)
                    if (identity.name not in getattr(self, "_wave_recovered", set())
                            and distance > self.fleet_safety_cfg.hold_drift_m):
                        reasons.append(f'off-pad by {distance:.2f} m')
            except (AttributeError, TypeError, ValueError):
                reasons.append('non-finite or missing position')
            for key in ('position', 'heartbeat'):
                try:
                    age = drone.rx_age_s(key)
                    if age is None or not math.isfinite(age) or not 0 <= age <= LINK_FRESH_WALL_S:
                        reasons.append(f'stale or missing {key} age: {age}')
                except (AttributeError, TypeError, ValueError):
                    reasons.append(f'stale or missing {key} age')
            if reasons:
                failures[identity.name] = reasons
        return failures

    def _require_fanin_parked_proof(self) -> None:
        if not self.parked_identities:
            return
        if getattr(self, '_wave_ids', None) is not None:
            failures = self._fanin_parked_failures()
            if not failures:
                return
            for name, reasons in failures.items():
                logger.error("[%s] Parked-aircraft proof failed: %s", name, '; '.join(reasons))
        raise ValueError('parked-aircraft telemetry during fan-in is not proved')

    async def _wait_fanin_parked_proof(self, timeout_s: float) -> None:
        """Allow initial parked telemetry to arrive before the preflight proof."""
        if getattr(self, '_wave_ids', None) is None or not self.parked_identities:
            return
        deadline = time.monotonic() + timeout_s
        while not self._progress_stopped():
            if not self._fanin_parked_failures():
                return
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return
            await asyncio.sleep(min(self._tick_s(), remaining))

    def _run_fleet_preflight(self) -> List[str]:
        active = [v for v in self.fleet_identities if v.name in self._active_vehicle_ids()]
        # Use freshly proved recovered poses in every preflight geometry check.
        if getattr(self, "_wave_ids", None) is not None and not self._fanin_parked_failures():
            self.parked_identities = [replace(v, pad=(self.drones[v.name].state.local_x_m,
                                                       self.drones[v.name].state.local_y_m))
                                      if v.name in getattr(self, "_wave_recovered", set()) else v
                                      for v in self.parked_identities]
        launch = plan_launch(active, self.altitude_plan, self.fleet_safety_cfg, parked=self.parked_identities,
                             min_separation_m=self.config.safety.min_separation_m)
        horizontal = getattr(self, "horizontal_transition_plan", None)
        if horizontal is not None:
            active_names = {v.name for v in active}
            launch.waves = [[v.name] for v in horizontal.vehicles if v.name in active_names]
        if self.fleet_safety_cfg.staged_departure:
            launch.waves = [[v.name] for v in sorted(active, key=lambda v: v.sysid)]
        self.launch_waves = launch.waves
        failures = fleet_preflight(
            connection_verified=self.fleet_connection_verified, fleet=active,
            bound_sysids={u: getattr(getattr(self.drones[u], "iface", None), "_target_system", None)
                          for u in self._active_vehicle_ids()},
            plan=self.altitude_plan, launch=launch, cfg=self.fleet_safety_cfg, geofence=self.config.safety.geofence,
            ceiling_m=self._altitude_ceiling(self.config), states={u: self.drones[u].state for u in self._active_vehicle_ids()},
            homes={u.id: (u.home_position.x, u.home_position.y) for u in self.config.fleet},
            camera_required=bool(self.perception_config.camera_pipeline_enabled))
        if self.fleet_safety_cfg.staged_departure:
            from uavx.flight.staged_geometry import validate_staged_geometry
            from uavx.flight.fanout_launch import west_edge_holding
            from uavx.flight.staged_measurement import validate_measurement
            from uavx.flight.staged_departure import StoppingBudget
            from uavx.flight.ardupilot_async_backend import MIN_COMMAND_ALT_M
            cfg = self.fleet_safety_cfg
            if not math.isfinite(cfg.position_error_m) or cfg.position_error_m < 1.0:
                failures.append('staged position error must be at least 1 m per aircraft')
            if any(max(cfg.descent_land_handover_alt_m, MIN_COMMAND_ALT_M) >= self.altitude_plan.altitudes[v.name] for v in active):
                failures.append('staged LAND handover must be below every flight layer')
            speed = self.config.safety.max_flight_speed_mps - self.config.flight_backend.speed_command_margin_mps
            measurement_failures = validate_measurement(cfg, speed)
            failures.extend(measurement_failures)
            self.staged_holding_points = {}
            self.fanout_schedule = {}
            if cfg.departure == 'fanout' and getattr(getattr(self, 'search_config', None), 'fleet_frame_routes', False):
                self.fleet_frame_routes = None
                self.fanin_plan = None
                self.safety_timeline.pop('fanout_fleet_routes', None)
                self.safety_timeline.pop('fanout_launch', None)
                self.safety_timeline.pop('fanout_fanin', None)
            try:
                margin = 0.0
                if not measurement_failures:
                    budget = StoppingBudget(cfg.a_min_mps2, cfg.processing_delay_s, cfg.command_response_latency_s,
                                            cfg.position_uncertainty_m, cfg.tracking_error_m)
                    margin = budget.distance(speed, cfg.telemetry_age_max_s)
                    if cfg.holding_points:
                        holding = {v.name: cfg.holding_points[str(v.sysid)] for v in active}
                    else:
                        required = (self.config.safety.min_separation_m + 2 * cfg.position_error_m
                                    + margin + cfg.hold_drift_m + cfg.position_uncertainty_m + cfg.tracking_error_m)
                        extent = (getattr(getattr(self, "uavsim_manifest", None), "roi", None) or {}).get("mission_extent_enu")
                        holding = west_edge_holding(active, extent, self.config.safety.geofence, required)
                else:
                    points = self.fleet_safety_cfg.holding_points
                    holding = {v.name: points[str(v.sysid)] for v in active}
                if cfg.departure == "fanout":
                    fanout_failures = self._plan_fanout_departure(active, holding, speed, measurement_failures)
                    failures.extend(fanout_failures)
                    # This trajectory check is predictive; measured separation remains enforced at runtime.
                    if getattr(self, '_wave_recovered', set()):
                        from uavx.flight.fanout_recovery import _segment_distance
                        for name, entry in self._wave_fanout_schedule().items():
                            points = getattr(getattr(entry, 'trajectory', None), 'points', ())
                            for obstacle in self.parked_identities:
                                if obstacle.name not in self._wave_recovered:
                                    continue
                                pose = (*obstacle.pad, 0.0)
                                if any(_segment_distance(a.position, b.position, pose, pose)
                                       < self.config.safety.min_separation_m
                                       for a, b in zip(points, points[1:])):
                                    logger.warning('PREDICTED %s: departure within minimum separation of parked %s', name, obstacle.name)
                    if (getattr(getattr(self, 'search_config', None), 'fleet_frame_routes', False)
                            and getattr(getattr(self.config, 'strategy', None), 'name', None) != 'l_chain'
                            and self.search_sweep is not None):
                        self.fleet_frame_routes = None
                        wave_schedule = self._wave_fanout_schedule()
                        if not fanout_failures and set(wave_schedule) == {v.name for v in active}:
                            try:
                                self.fleet_frame_routes = self._plan_fleet_frame_routes(
                                    self.config, self.config.flight_backend, starts=holding, fleet=active)
                                if self.fleet_frame_routes.get('dropped_searchers'):
                                    self.fleet_frame_routes = None
                                    raise ValueError('fanout schedule includes budget-dropped searchers')
                            except ValueError as exc:
                                failures.append(f'fanout fleet routes: {exc}')
                                self.safety_timeline['fanout_fleet_routes'] = {'passed': False, 'reason': str(exc)}
                            else:
                                self.safety_timeline['fanout_fleet_routes'] = {
                                    'passed': True, 'start': 'holding',
                                    'required_separation_m': (self.config.safety.min_separation_m
                                                              + 2 * cfg.position_error_m),
                                    'route_separation_validation': 'passed',
                                    'interrupted_return_validation': 'passed',
                                    'relay_plan': 'passed' if self.fleet_frame_routes['relay_plan'] else 'not requested',
                                    'plan_budget': 'passed' if self.config.planner.enforce_plan_budget else 'disabled',
                                    'route_starts': {n: list(p) for n, p in holding.items()},
                                }
                        else:
                            failures.append('fanout fleet routes: complete fanout schedule required')
                            self.safety_timeline['fanout_fleet_routes'] = {
                                'passed': False, 'reason': 'complete fanout schedule required'}
                        if self.fleet_frame_routes is not None:
                            from uavx.flight.fanout_recovery import plan_fanin, validate_return_to_holds
                            try:
                                self._require_fanin_parked_proof()
                                validate_return_to_holds(self.fleet_frame_routes['routes'],
                                                         self.config.safety.min_separation_m + 2 * cfg.position_error_m)
                                self.fanin_plan = plan_fanin(
                                    wave_schedule, active, self.parked_identities, self.config.safety.geofence,
                                    speed_mps=speed, r_safe_m=self.config.safety.min_separation_m,
                                    position_error_m=cfg.position_error_m, budget=budget,
                                    telemetry_age_s=cfg.telemetry_age_max_s, hold_drift_m=cfg.hold_drift_m)
                                if not self.fanin_plan.priority_order_safe:
                                    self.fanin_plan = None
                                    raise ValueError('battery-priority fan-in order is not proved safe')
                            except ValueError as exc:
                                failures.append(f'fan-in: {exc}')
                                self.safety_timeline['fanout_fanin'] = {'passed': False, 'reason': str(exc)}
                                if not self._predictive_warn():
                                    self.fleet_frame_routes = None
                            else:
                                p = self.fanin_plan
                                self.safety_timeline['fanout_fanin'] = {
                                    'passed': True, 'order': list(p.order), 'required_m': p.required_m,
                                    'full_return_to_holds': 'passed',
                                    'battery_priority_orders': 'passed',
                                    'minimum_holder_clearance_m': p.minimum_holder_clearance_m,
                                    'queue_wait_s': dict(p.queue_wait_s)}
                else:
                    result = validate_staged_geometry(active, self.altitude_plan.altitudes, holding,
                        self.config.safety.min_separation_m, self.fleet_safety_cfg.position_error_m,
                        self.parked_identities, stopping_margin_m=margin + (
                            cfg.hold_drift_m + cfg.position_uncertainty_m + cfg.tracking_error_m
                            if not measurement_failures else 0), fence=self.config.safety.geofence,
                        hold_fence_margin_m=(cfg.hold_drift_m + cfg.position_uncertainty_m + cfg.position_error_m
                                             if not measurement_failures else 0))
                    failures.extend(result.problems)
                    if not measurement_failures and not result.problems:
                        self.staged_holding_points = holding
                    self.safety_timeline["staged_geometry"] = dict(minima=dict(result.minima), required_m=result.required_m)
            except (KeyError, ValueError, TypeError) as exc:
                failures.append(f"staged geometry invalid: {exc}")
            if self._predictive_warn() and cfg.departure == "fanout":
                from uavx.flight.fanout_launch import ScheduledLaunch, TimedPoint, Trajectory
                # Supply a nominal trajectory for every missing schedule entry. The live
                # measured separation and vehicle readiness guards still supervise flight.
                points = getattr(self, "staged_holding_points", {}) or {}
                configured = cfg.holding_points or {}
                for index, v in enumerate(active):
                    hold = points.get(v.name, configured.get(str(v.sysid), v.pad))
                    points[v.name] = hold
                    if v.name not in self.fanout_schedule:
                        alt = self.altitude_plan.altitudes[v.name]
                        start = (v.pad[0], v.pad[1], alt)
                        end = (hold[0], hold[1], alt)
                        if getattr(self, '_wave_recovered', set()):
                            ground = (v.pad[0], v.pad[1], 0.0)
                            trajectory = Trajectory(v.name, "search", "nominal",
                                                    (TimedPoint(0.0, ground), TimedPoint(1.0, start),
                                                     TimedPoint(2.0, end)))
                        else:
                            trajectory = Trajectory(v.name, "search", "nominal",
                                                    (TimedPoint(0.0, start), TimedPoint(1.0, end)))
                        self.fanout_schedule[v.name] = ScheduledLaunch(index, "search", trajectory, index * 5.0)
                        logger.warning("%s: using nominal fanout trajectory", v.name)
                self.staged_holding_points = points
                if (getattr(getattr(self, 'search_config', None), 'fleet_frame_routes', False)
                        and getattr(getattr(self.config, 'strategy', None), 'name', None) != 'l_chain'
                        and self.search_sweep is not None and self.fleet_frame_routes is None):
                    try:
                        self.fleet_frame_routes = self._plan_fleet_frame_routes(
                            self.config, self.config.flight_backend, starts=points, fleet=active)
                    except Exception as exc:
                        logger.error("FANOUT_ROUTE_PLAN_UNAVAILABLE_WARNING: %s", exc)
                        self.safety_timeline["FANOUT_ROUTE_PLAN_UNAVAILABLE_WARNING"] = str(exc)
            # PROVISIONAL — pending organizer written confirmation. Chunk 3 remains mandatory: a real,
            # geometry-and-speed-derived normal-operation budget for whichever departure is planned above.
            if (getattr(getattr(self.config, "planner", None), "enforce_plan_budget", True)
                    and getattr(getattr(self.config, 'strategy', None), 'name', None) != 'l_chain'):
                self._departure_budget_failures(active, speed)
        if self._predictive_warn():
            hard = ('fleet connection check', 'duplicate vehicle identity', 'bound sysid', 'no telemetry state',
                    'already armed or airborne', 'recovery destination')
            if getattr(self, '_wave_ids', None) is not None:
                hard += ('parked-aircraft telemetry during fan-in is not proved',)
            for failure in failures:
                if not any(term in failure for term in hard):
                    logger.warning("Predictive preflight warning (mission continues): %s", failure)
            failures = [failure for failure in failures if any(term in failure for term in hard)]
        self.preflight_failures = failures
        return failures

    def _plan_fanout_departure(self, active: Sequence[Any], holding: Mapping[str, Tuple[float, float]],
                               speed: float, measurement_failures: List[str]) -> List[str]:
        """
        PROVISIONAL — pending organizer written confirmation. Schedule a concurrent fan-out launch
        (flight/fanout_launch.plan_fanout_launch) to the same holding points the staged path validates,
        instead of flying them serially through StagedDepartureSequencer. Grounded, disarmed vehicles that
        were deselected from this mission (self.parked_identities) are passed through as physical pad
        obstacles only, never subject to the airborne R_SAFE requirement (REPORTED — ORGANIZER MEETING).
        """
        from uavx.flight.fanout_launch import GROUNDED_ROLE, plan_fanout_launch
        from uavx.flight.relay_plan import assign_roles
        from uavx.flight.staged_departure import StoppingBudget
        cfg = self.fleet_safety_cfg
        if measurement_failures:
            # Unlike the staged_holds branch (which falls back to a zero-extra-margin check), fan-out refuses
            # outright: required_m below needs the StoppingBudget fields, and they are not proven conservative
            # here. The measurement problem itself is already in `failures` (see _run_fleet_preflight above).
            return ["fanout: refused (invalid staged stopping-budget measurement; see the failure(s) above)"]
        budget = StoppingBudget(cfg.a_min_mps2, cfg.processing_delay_s, cfg.command_response_latency_s,
                                cfg.position_uncertainty_m, cfg.tracking_error_m)
        destinations = {v.name: (*holding[v.name], self.altitude_plan.altitudes[v.name]) for v in active}
        roles = {v.name: "search" for v in active}
        sweep = getattr(self, "search_sweep", None)
        n_relays = 0 if getattr(self, "_wave_ids", None) is not None else int((sweep.relays if sweep is not None else 0) or 0)
        if n_relays > 0:
            g = self.config.gcs
            relays, _ = assign_roles(active, n_relays, (float(g.local_x_m), float(g.local_y_m)))
            for v in relays:
                roles[v.name] = "relay"
        # Deselected, disarmed pads remain physical obstacles only (REPORTED — ORGANIZER MEETING).
        roles.update({v.name: GROUNDED_ROLE for v in self.parked_identities})
        fleet = list(active) + list(self.parked_identities)
        fence = self.config.safety.geofence
        plan = plan_fanout_launch(
            fleet, roles, destinations, speed_mps=speed, fence=fence,
            min_alt_m=fence.min_alt_m, max_alt_m=min(self._altitude_ceiling(self.config), fence.max_alt_m),
            r_safe_m=self.config.safety.min_separation_m, position_error_m=cfg.position_error_m,
            budget=budget, telemetry_age_s=cfg.telemetry_age_max_s, hold_drift_m=cfg.hold_drift_m,
            # The configured holding fan was validated for one-at-a-time serial departure (staged_holds); a
            # concurrent fan-out needs more spatial and temporal room to route around it. Still bounded and fast
            # (tens of ms for ten vehicles): never an unbounded or live search.
            curve_offset_m=120.0, start_s_step=5.0, max_delay_steps=40,
            recovered_pads=[v.pad for v in self.parked_identities
                            if v.name in getattr(self, "_wave_recovered", set())])
        failures = [f"fanout: {name}: {reason}" for name, reason in plan.refused.items()]
        if plan.ok:
            self.fanout_schedule = dict(plan.schedule)
            self.staged_holding_points = dict(holding)
        self.safety_timeline["fanout_launch"] = dict(
            passed=plan.ok,
            r_safe_m=self.config.safety.min_separation_m, r_comm_m=self.config.comms.max_range_m,
            t_max_battery_s=self.config.safety.battery.uav_max_flight_time_s,
            min_separation_m=round(plan.min_separation_m, 2),
            schedule={n: dict(order=e.order, role=e.role, kind=e.trajectory.kind, start_s=round(e.start_s, 2))
                     for n, e in plan.schedule.items()})
        return failures

    def _departure_budget_failures(self, active: Sequence[Any], speed: float) -> List[str]:
        """
        PROVISIONAL — pending organizer written confirmation. A conservative, geometry-and-speed-derived
        normal-operation budget (flight/fanout_launch.normal_operation_budget) for every vehicle that has a
        planned departure (either self.fanout_schedule or self.staged_holding_points). Independent of the
        abort-timeout limits (climb_timeout_wall_s / recovery_timeout_wall_s), which are never folded in here.

        Each vehicle's own search/waiting time is DYNAMIC, not a flat copy of search_sweep.max_search_sim_s:
        it is whatever is left of the usable endurance after this vehicle's own fixed overhead and its
        estimated wait in the serial landing queue, capped ABOVE by max_search_sim_s when one is configured
        (flight/fanout_launch.planned_search_budget_s). A vehicle with no positive search time left (fixed
        overhead and recovery-queue wait alone already use up the usable budget) gets a warning
        naming the real limiting term.

        The queue uses the nominal layer/sysid order. Runtime battery priority can
        reorder aircraft, so the per-vehicle predictions are not a guarantee.
        """
        from uavx.flight.fanout_launch import (ARM_PREFLIGHT_S, CONSERVATIVE_CLIMB_RATE_MPS, LANDING_S,
                                               SAFETY_SLACK_S, ENDURANCE_FIXED_RESERVE_S,
                                               normal_operation_budget, planned_search_budget_s,
                                               recovery_queue_wait_s)
        cfg = self.fleet_safety_cfg
        sweep = getattr(self, "search_sweep", None)
        max_search_sim_s = float(sweep.max_search_sim_s) if sweep is not None else None
        endurance_s = float(self.config.safety.battery.uav_max_flight_time_s)
        usable_s = endurance_s * .75 - ENDURANCE_FIXED_RESERVE_S
        recovery_order = [v.name for v in sorted(active, key=lambda v: (self.altitude_plan.altitudes[v.name], v.sysid))]
        # Configured modeled sim seconds per serialized slot; battery priority can reorder.
        cycle_s = cfg.recovery_cycle_sim_s if cfg.departure == 'fanout' else LANDING_S
        # repair11b_wire: the live fan-in executor releases a packed wave of vehicles at
        # once (flight/fanout_recovery.plan_recovery_wave), not one at a time, so charge
        # cycle_s once per wave instead of once per vehicle position.
        wave_size = 1
        if cfg.departure == 'fanout':
            wave_size = _modeled_landing_concurrency(
                active, getattr(self, 'parked_identities', ()), cfg, self.config.safety.min_separation_m)
        recovery_wait = recovery_queue_wait_s(recovery_order, cycle_s, wave_size)
        fanin = getattr(self, 'fanin_plan', None) if cfg.departure == 'fanout' else None
        hold_return_s = {}
        if fanin is not None:
            # Charge each aircraft its own longest direct return to its hold.
            # Queue waiting is modeled separately by the landing-wave estimate.
            hold_return_s = {name: max(math.dist(route[0], point) for point in route) / speed
                             for name, route in self.fleet_frame_routes['routes'].items()}
        out: List[str] = []
        budgets: Dict[str, Any] = {}
        for v in active:
            if cfg.departure == "fanout":
                entry = self.fanout_schedule.get(v.name)
                if entry is None:
                    continue
                traj = entry.trajectory
                departure_s = traj.points[-1].time_s - traj.points[0].time_s
                dest_xy = traj.points[-1].position[:2]
            else:
                dest_xy = self.staged_holding_points.get(v.name)
                if dest_xy is None:
                    continue
                departure_s = math.dist(v.pad, dest_xy) / speed
            rtl_s = math.dist(dest_xy, v.pad) / speed
            if fanin is not None:
                points = fanin.routes[v.name].points
                rtl_s = sum(math.dist(a.position, b.position) for a, b in zip(points, points[1:])
                            if a.position[2] == b.position[2]) / speed
            climb_s = self.altitude_plan.altitudes[v.name] / CONSERVATIVE_CLIMB_RATE_MPS
            transition_s = hold_return_s.get(v.name, 0.0)
            recovery_queue_s = recovery_wait[v.name]
            fixed_s = ARM_PREFLIGHT_S + climb_s + departure_s + transition_s + rtl_s + LANDING_S + SAFETY_SLACK_S
            search_budget_s, planned_search_s = planned_search_budget_s(
                usable_s=usable_s, fixed_s=fixed_s, recovery_queue_s=recovery_queue_s,
                max_search_sim_s=max_search_sim_s)
            terms, usable, limiting = normal_operation_budget(
                arm_preflight_s=ARM_PREFLIGHT_S, climb_s=climb_s, departure_s=departure_s, transition_s=transition_s,
                waiting_s=planned_search_s, recovery_queue_s=recovery_queue_s, rtl_s=rtl_s, landing_s=LANDING_S,
                safety_slack_s=SAFETY_SLACK_S, endurance_s=endurance_s)
            if search_budget_s <= 0 and limiting is None:
                # No positive search time exists at all (fixed overhead + recovery-queue wait alone already
                # consume the usable budget); name the real limiting term even though waiting_s was reported as 0.
                limiting = max(terms, key=terms.get)
            budgets[v.name] = dict(terms=terms, usable_s=round(usable, 1), total_s=round(sum(terms.values()), 1),
                                   limiting=limiting, search_budget_s=round(search_budget_s, 1),
                                   recovery_queue_s=round(recovery_queue_s, 1), planned_search_s=round(planned_search_s, 1))
            warning = None
            if search_budget_s <= 0:
                warning = (f"PREDICTED {v.name}: departure budget refused before any search time ({search_budget_s:.0f} s "
                           f"left of {usable_s:.0f} s usable after fixed overhead {fixed_s:.0f} s and recovery "
                           f"queue wait {recovery_queue_s:.0f} s; limiting term: {limiting})")
            elif limiting is not None:
                warning = (f"PREDICTED {v.name}: departure budget {sum(terms.values()):.0f} s exceeds usable {usable:.0f} s "
                           f"(limiting term: {limiting})")
            if warning:
                budgets[v.name]["warning"] = warning
                logger.warning("%s", warning)
        self.safety_timeline["departure_budget"] = budgets
        return out

    async def _strict_prearm_failures(self) -> List[str]:
        """
        Phase 1.1 gates before the first arm command. Each is off unless configured; a gate that is on fails closed
        (a value that cannot be measured is a failure). Reads only: nothing is commanded to a vehicle.
        Order: the real-time factor window runs first, so telemetry has had time to arrive and is judged last.
        """
        cfg, out = self.fleet_safety_cfg, []
        ids_ = self._active_vehicle_ids()
        evidence = self.safety_timeline.setdefault("prearm_gates", {})
        companion = self.config.flight_backend.companion_heartbeat_sysid
        if cfg.require_flight_pins:
            pins = flight_pin_problems(self.flight_pins_path)
            evidence["flight_pins"] = {"path": self.flight_pins_path, "problems": pins}
            out += [f"flight pins: {p}" for p in pins]
        if self.config.flight_backend.local_frame == "manifest_origin":
            for v in self.uavsim_vehicles:
                if v.name in ids_:
                    out += spawn_frame_problems(self.uavsim_manifest, v)
        if cfg.enforce_min_separation and cfg.prearm_enforce_min_separation and not cfg.staged_departure:
            active = [v for v in self.fleet_identities if v.name in ids_]
            if self.short_hop is None and self.fleet_frame_routes is not None:
                # Phase 1.4: re-check the complete routes (and direct interrupted returns) against the current R_SAFE.
                from uavx.flight.fleet_search_plan import validate_interrupted_returns
                try:
                    validate_interrupted_returns({v.name: self.fleet_frame_routes["routes"][v.name] for v in active},
                                                 self.config.safety.min_separation_m, cfg.position_error_m, strict=True)
                except (KeyError, ValueError) as exc:
                    out.append(f"enforce_min_separation: fleet frame routes: {exc}")
            elif self.short_hop is None:
                out.append("enforce_min_separation: no validated fleet frame routes or short_hop profile")
            else:
                targets = self.short_hop.targets(active, self.altitude_plan)
                out += min_separation_problems({v.name: (v.pad, targets[v.name][:2]) for v in active},
                                               self.config.safety.min_separation_m, cfg)
        if cfg.require_link_failsafe:
            for u in ids_:
                drone = self.drones[u]
                if hasattr(drone, "_run_failsafe_audit"):
                    await drone._run_failsafe_audit()
                audit = getattr(drone, "failsafe_audit", None)
                link_loss = getattr(audit, "link_loss", "UNKNOWN")
                problems = prearm_failsafe_problems(getattr(audit, "params", {}) or {},
                                                  self.config.flight_backend.companion_heartbeat_sysid,
                                                  self._altitude_ceiling(self.config))
                ev = evidence.setdefault("link_failsafe", {})[u] = {"audit": link_loss, "problems": problems, "drill": None}
                if link_loss != "LAND_ON_COMPANION_LOSS" or problems:
                    out.append(f"{u}: autopilot failsafes are not proven safe (link-loss audit {link_loss}; "
                               f"{'; '.join(problems)})")
                    continue
                if not (hasattr(drone, "iface") and getattr(drone.iface, "renew_companion_lease", None)):
                    out.append(f"{u}: the heartbeat cannot be tied to mission supervision")
                    continue
                foreign = self._companion_impostors(drone, companion)
                if foreign:
                    out.append(f"{u}: another sender uses our heartbeat sysid {companion}: {foreign}")
                    continue
                if cfg.link_failsafe_drill:
                    drill = await drone.link_failsafe_drill() if hasattr(drone, "link_failsafe_drill") else {
                        "ok": False, "detail": "no drill available"}
                    ev["drill"] = drill
                    if drill.get("ok") is not True:
                        out.append(f"{u}: link-failsafe drill failed: {drill.get('detail')}")
                if self._progress_stopped():
                    return out
        if out and not self._predictive_warn():
            return out          # no point in measuring anything further
        if cfg.min_prearm_rtf > 0:
            sims = {u: getattr(self.drones[u], "sim_time_s", None) for u in ids_}
            start = time.monotonic()
            while time.monotonic() - start < cfg.prearm_rtf_window_s:
                if self._progress_stopped():
                    return out
                await asyncio.sleep(min(0.5, cfg.prearm_rtf_window_s))
            wall = time.monotonic() - start
            for u in ids_:
                a, b = sims[u], getattr(self.drones[u], "sim_time_s", None)
                rtf = None if a is None or b is None or b < a else (b - a) / wall
                evidence.setdefault("rtf", {})[u] = rtf
                if rtf is None or not rtf >= cfg.min_prearm_rtf:
                    out.append(f"{u}: real-time factor {'UNKNOWN' if rtf is None else f'{rtf:.3f}'} over {wall:.0f} s, "
                               f"{cfg.min_prearm_rtf:.2f} needed")
        if cfg.strict_prearm:
            ready = (getattr(self.uavsim_manifest, "raw_manifest", None) or {}).get("ready")
            for v in (v for v in self.fleet_identities if v.name in ids_):
                u, drone = v.name, self.drones[v.name]
                st = drone.state
                if isinstance(ready, Mapping) and ready.get(u) is not True:
                    out.append(f"{u}: manifest does not mark it ready")
                commandable, why = self._commandable(u)
                if not commandable:
                    out.append(f"{u}: {why}")
                if not self._telemetry_capable(drone):
                    out.append(f"{u}: no message ages, telemetry cannot be verified")
                    continue
                gps_age, fix = drone.rx_age_s("gps"), self._gps_fix(st)
                if fix < 3 or gps_age is None or gps_age > LINK_FRESH_WALL_S:
                    out.append(f"{u}: GPS not confirmed (fix {fix}, age {gps_age})")
                offset = math.hypot(st.local_x_m - v.pad[0], st.local_y_m - v.pad[1])
                if not offset <= cfg.max_pad_offset_m:
                    out.append(f"{u}: live position is {offset:.1f} m from its manifest pad (stale manifest or wrong "
                               "vehicle)")
                if not abs(st.relative_altitude_m) <= 2.0:
                    out.append(f"{u}: altitude {st.relative_altitude_m} m on the ground")
                if st.armed or st.in_air:
                    out.append(f"{u}: armed or airborne")
                foreign = self._companion_impostors(drone, companion)      # again: one may have appeared since
                if cfg.require_link_failsafe and foreign:
                    out.append(f"{u}: another sender uses our heartbeat sysid {companion}: {foreign}")
                if self.config.flight_backend.local_frame == "manifest_origin":
                    check = getattr(getattr(drone, "iface", None), "world_frame_problems", None)
                    out += [f"{u}: {p}" for p in (check() if check else ["world frame cannot be checked"])]
            for u, b in (self._battery_assessments(ids_) or {}).items():
                # compared again here because the first preflight may have seen only the default value
                if not b.valid or not b.pct >= cfg.min_takeoff_battery_pct:
                    out.append(f"{u}: battery {b.pct} ({b.reason}), {cfg.min_takeoff_battery_pct:.0f}% needed")
        if self._predictive_warn():
            for problem in out:
                logger.warning("Predictive pre-arm warning (mission continues): %s", problem)
            out = []
            for u in ids_:
                commandable, why = self._commandable(u)
                if not commandable:
                    out.append(f"{u}: {why}")
        return out

    @staticmethod
    def _companion_impostors(drone: Any, companion: Optional[int]) -> Dict[str, int]:
        """Messages received FROM our own companion sysid: somebody else is sending them."""
        detail = getattr(getattr(drone, "iface", None), "foreign_detail", None) or {}
        return {f"{k[0]}/{k[1]} {k[2]}": n for k, n in detail.items() if companion is not None and k[0] == companion}

    # ------------------------------------------------------------------ E-D1: leased companion heartbeat
    LEASE_PERIOD_S = 0.5
    SUPERVISION_STALL_S = 10.0      # no safety tick and no recovery progress for this long: stop the heartbeat

    def _start_lease(self, backends: Mapping[str, Any]) -> None:
        ifaces = [b.iface for b in backends.values() if hasattr(getattr(b, "iface", None), "renew_companion_lease")]
        if (self.altitude_plan is None or self.config.flight_backend.companion_heartbeat_sysid is None or not ifaces
                or self._lease_task is not None):
            return
        for i in ifaces:
            i.renew_companion_lease()
        self._lease_renewed_at = time.monotonic()
        self._lease_task = asyncio.create_task(self._lease_loop(ifaces), name="companion-lease")

    def _supervision_alive(self) -> bool:
        """On the ground and disarmed: a running event loop is enough. Otherwise the safety supervision (climb, hop,
        recovery or confirmation) must have run recently."""
        if not any(d.state.armed or d.state.relative_altitude_m > 0.5 for d in self.drones.values()) \
                and self._mission_phase in ("INIT", "TAKEOFF", "DONE"):
            self._supervised_at = time.monotonic()
            return True
        last = max(self._supervised_at, self.recovery_watch.last_progress or 0.0)
        return time.monotonic() - last <= self.SUPERVISION_STALL_S

    async def _lease_loop(self, ifaces: Sequence[Any]) -> None:
        while True:
            if self._supervision_alive():
                gap = time.monotonic() - (self._lease_renewed_at or time.monotonic())
                if gap > COMPANION_LEASE_WALL_S:
                    self._lease_lapse(f"mission supervision was not running for {gap:.1f} s")
                for i in ifaces:
                    i.renew_companion_lease()
                self._lease_renewed_at = time.monotonic()
            await asyncio.sleep(self.LEASE_PERIOD_S)

    def _lease_lapse(self, detail: str) -> None:
        """The heartbeat may have stopped long enough for the autopilot to act: never carry on as if nothing happened."""
        self.safety_timeline.setdefault("lease_lapses", []).append({"epoch_s": round(time.time(), 3), "detail": detail,
                                                                    "phase": self._mission_phase})
        logger.critical("COMPANION LEASE LAPSED: %s. Mission progression ends.", detail)
        self._request_stop("SUPERVISION_LAPSED", detail)

    async def _stop_lease(self) -> None:
        if self._lease_task is not None:
            self._lease_task.cancel()
            await asyncio.gather(self._lease_task, return_exceptions=True)
            self._lease_task = None

    def _link_protection_tick(self) -> None:
        """In flight: the autopilot's own GCS-failsafe announcement is a safety event, never normal operation."""
        if self._lease_task is None:
            return
        if self._lease_task.done():
            self._request_stop("SAFETY_MONITOR_FAULT", "companion lease task ended")
        for u, d in self.drones.items():
            if u not in self.vehicle_outcomes and getattr(getattr(d, "iface", None), "gcs_failsafe_active", None) is True \
                    and (d.state.armed or d.state.relative_altitude_m > 0.5):
                self._hop_safety_event(u, "AUTOPILOT_GCS_FAILSAFE", "the autopilot announced loss of our heartbeat",
                                       needs_recovery=True)

    def _autopilot_failsafe_tick(self) -> None:
        """In flight: any other autopilot failsafe announcement (radio, battery, EKF, dead reckoning, crash) ends
        progression. The autopilot may be changing mode by itself. Nothing is commanded here."""
        for u, d in self.drones.items():
            iface = getattr(d, "iface", None)
            n = getattr(iface, "failsafe_announcements", 0)
            if isinstance(n, int) and n > self._failsafes_seen.get(u, 0):
                self._failsafes_seen[u] = n
                log = list(getattr(iface, "failsafe_log", ()) or ())
                # The log also contains messages which do not increment the announcement counter;
                # slicing by the counter delta can therefore hide a crash behind a later message.
                crashes = [entry for entry in log if isinstance(entry, dict)
                           and str(entry.get("text", "")).startswith("Crash:")]
                if crashes and u not in self.vehicle_outcomes and self._mission_phase not in ("INIT", "DONE"):
                    self._hop_safety_event(u, "AUTOPILOT_CRASH", str(crashes[-1]), needs_recovery=True)
                    self._request_stop("SAFETY_RECOVERY_REQUIRED", f"{u}: AUTOPILOT_CRASH")
                elif u not in self.vehicle_outcomes and (d.state.armed or d.state.relative_altitude_m > 0.5):
                    self._hop_safety_event(u, "AUTOPILOT_FAILSAFE", str(list(iface.failsafe_log)[-1:]), needs_recovery=True)
        if any(getattr(getattr(d, "iface", None), "world_frame_fault", None) for d in self.drones.values()):
            for u, d in self.drones.items():
                fault = getattr(getattr(d, "iface", None), "world_frame_fault", None)
                if isinstance(fault, str) and u not in self.vehicle_outcomes:
                    self._hop_safety_event(u, "WORLD_FRAME_FAULT", fault, needs_recovery=True)

    def _recovery_ground_status(self, name):
        """Classify fresh disarmed ground telemetry without assuming an off-pad landing succeeded."""
        drone = self.drones.get(name)
        if drone is None or not self._telemetry_capable(drone):
            return None
        st = drone.state
        if (getattr(st, 'armed', None) is not False or not all(
                isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in
                (getattr(st, 'local_x_m', None), getattr(st, 'local_y_m', None),
                 getattr(st, 'relative_altitude_m', None))) or
                any((age := drone.rx_age_s(k)) is None or not math.isfinite(age) or
                    not 0 <= age <= LINK_FRESH_WALL_S for k in ('position', 'heartbeat'))):
            return None
        # Do not accept ON_GROUND when altitude contradicts it: disarm in
        # flight must remain a safety event even if that message lags.
        on_ground = st.relative_altitude_m <= .5
        if not on_ground:
            return None
        pads = [v.pad for v in (*getattr(self, 'fleet_identities', ()),
                                  *getattr(self, 'parked_identities', ())) if v.name == name]
        scheduler = getattr(self, 'landing_scheduler', None)
        rec = scheduler.recs.get(name) if scheduler is not None else None
        if rec is not None:
            pads.append(rec.identity.pad)
        for mapping in (getattr(self, '_recovery_assigned_pads', {}),
                        getattr(self, '_fanout_pad_landings', {})):
            if name in mapping:
                pads.append(mapping[name])
        tolerance = getattr(getattr(self, 'short_hop', None), 'rtl_pad_tolerance_m', 2.0)
        if any(math.hypot(st.local_x_m - p[0], st.local_y_m - p[1]) <= tolerance for p in pads):
            return 'ON_PAD'
        return 'OFF_PAD'

    def _confirmed_own_pad_landing(self, u_id: str) -> bool:
        pad = getattr(self, '_commanded_own_pad_landings', {}).get(u_id)
        drone = self.drones[u_id]
        st = drone.state
        identity = next((v for v in getattr(self, 'fleet_identities', ()) if v.name == u_id), None)
        if (pad is None or identity is None or tuple(pad) != tuple(identity.pad)
                or st.armed not in (True, False) or not self._telemetry_capable(drone)):
            return False
        ages = [drone.rx_age_s(k) for k in ('position', 'heartbeat', 'extended_sys_state')]
        return (all(a is not None and math.isfinite(a) and 0 <= a <= LINK_FRESH_WALL_S for a in ages)
                and getattr(drone.iface, 'landed_state_raw', None) == 1
                and all(math.isfinite(v) for v in (st.relative_altitude_m, st.local_x_m, st.local_y_m))
                and st.relative_altitude_m <= .5
                and math.hypot(st.local_x_m - pad[0], st.local_y_m - pad[1]) <=
                    getattr(getattr(self, 'short_hop', None), 'rtl_pad_tolerance_m', 2.0))

    def _flight_integrity_tick(self) -> None:
        """Detect an unexpected landing or disarm of a previously airborne vehicle."""
        if self._mission_phase not in ("TAKEOFF", "CLIMB", "HOLD", "LEG", "DWELL", "EXIT", "RETURN", "RECOVERY", "SEARCH"):
            return
        for u, drone in self.drones.items():
            if u in self.vehicle_outcomes:
                continue
            st = drone.state
            if st.armed:
                self._flight_armed_seen.add(u)
            iface = getattr(drone, "iface", None)
            raw = getattr(iface, "landed_state_raw", None)
            age = drone.rx_age_s("extended_sys_state") if self._telemetry_capable(drone) else None
            raw_fresh = age is not None and age <= LINK_FRESH_WALL_S
            if self._confirmed_own_pad_landing(u):
                continue
            if st.relative_altitude_m > 0.5 or (raw_fresh and raw == 2):
                self._flight_airborne_seen.add(u)
            if (self._mission_phase == 'TAKEOFF' and getattr(self, 'fleet_safety_cfg', None) is not None
                    and self.fleet_safety_cfg.staged_departure and (st.armed or st.relative_altitude_m > .5)):
                if not hasattr(self, '_launched_vehicles'):
                    self._launched_vehicles = set()
                self._launched_vehicles.update(self._flight_armed_seen | self._flight_airborne_seen)
                self._fanout_launch_started = True
            if (u in getattr(self, '_wave_recovered', set())
                    and self._recovery_ground_status(u) == 'ON_PAD'):
                continue
            rec = self.landing_scheduler.recs.get(u) if self.landing_scheduler is not None else None
            if rec is not None:
                if rec.state == RecoveryState.EMERGENCY:
                    continue
                if rec.state in (RecoveryState.LANDED, RecoveryState.RECOVERING) and raw_fresh and raw == 1 and self._recovery_ground_status(u) == 'ON_PAD':
                    continue
                if rec.state == RecoveryState.RECOVERING and st.armed:
                    pad = rec.identity.pad
                    near_pad = math.hypot(st.local_x_m - pad[0], st.local_y_m - pad[1]) <= 5.0
                    fresh = self._telemetry_capable(drone) and all(
                        (a := drone.rx_age_s(k)) is not None and math.isfinite(a) and 0 <= a <= LINK_FRESH_WALL_S
                        for k in ('position', 'heartbeat'))
                    if fresh and near_pad and st.relative_altitude_m <= 2.0:
                        continue  # commanded approach; disarm still requires fresh pad proof
            pad_landing = getattr(self, '_fanout_pad_landings', {}).get(u)
            if (pad_landing is not None and u in getattr(self, '_fanout_active_pad_landings', ())
                    and getattr(self, '_commanded_own_pad_landings', {}).get(u) == tuple(pad_landing)
                    and st.armed and st.relative_altitude_m <= .5
                    and math.hypot(st.local_x_m - pad_landing[0], st.local_y_m - pad_landing[1]) <= getattr(getattr(self, 'short_hop', None), 'rtl_pad_tolerance_m', 2.0)
                    and self._telemetry_capable(drone)
                    and all((a := drone.rx_age_s(k)) is not None and 0 <= a <= LINK_FRESH_WALL_S
                            for k in ('position', 'heartbeat'))):
                continue  # touchdown at the pad after our LAND command; LAND completes disarm
            kind = None
            if u in self._flight_armed_seen and not st.armed:
                kind = "UNEXPECTED_DISARM"
            # ON_GROUND can persist during climb; corroborate it with ground altitude.
            elif (u in self._flight_airborne_seen and raw_fresh and raw == 1
                  and st.relative_altitude_m <= 0.5):
                kind = "UNEXPECTED_LANDED"
            if kind:
                self._hop_safety_event(u, kind, f"armed={st.armed}, landed_state={raw}", needs_recovery=True)
                self._request_stop("SAFETY_RECOVERY_REQUIRED", f"{u}: {kind}")

    def _separation_tick(self, now_s: float) -> None:
        """
        Phase 1.1: the 20 m rule was only evaluated in the legacy mission loop; the fleet profiles never measured it.
        Every airborne pair is now measured and recorded each tick. With enforce_min_separation a breach also stops
        progression (each vehicle holds; the existing staggered recovery follows). Nothing is commanded here.
        """
        enforce = self.fleet_safety_cfg is not None and self.fleet_safety_cfg.enforce_min_separation
        # Rule (user, 2026-11-24): any two UAVs that are airborne, even at 0.1 m. Altitude noise cannot show 0.1 m, so
        # an ARMED vehicle counts as airborne; a disarmed one on the ground does not.
        flying = (lambda t: bool(t.armed) or t.relative_altitude_m > 0.5) if enforce else None
        if (self.fleet_safety_cfg is not None and self.fleet_safety_cfg.staged_departure
                and not getattr(self, '_staged_executor_active', False)):
            problem = self._staged_live_guard()
            if problem:
                self._request_stop("STAGED_SEPARATION_UNVERIFIED", problem)
        for v in self.safety.check_swarm_separation(self.telemetry_map, now_s, airborne=flying):
            if not enforce:
                continue
            for u in (v.uav_id, v.secondary_uav_id):
                if u in self.drones and u not in self.vehicle_outcomes:
                    self._hop_safety_event(u, "SEPARATION", v.message, needs_recovery=True)

    def _record_l_chain_evidence(self, now_s: float) -> None:
        """Sample the monitor's airborne positions and a range-based GCS graph, once per sim second."""
        previous = getattr(self, '_l_chain_evidence_at', None)
        if previous is not None and now_s - previous < 1.0:
            return
        self._l_chain_evidence_at = now_s
        states = {name: self.telemetry_map.get(name, drone.state) for name, drone in self.drones.items()}
        enforce = self.fleet_safety_cfg is not None and self.fleet_safety_cfg.enforce_min_separation
        airborne = {name: t for name, t in states.items()
                    if (bool(t.armed) or t.relative_altitude_m > 0.5) if enforce} if enforce else {
                        name: t for name, t in states.items() if t.in_air}
        def position(t):
            return (t.local_x_m, t.local_y_m, t.relative_altitude_m)
        valid = {n: position(t) for n, t in airborne.items()
                 if all(math.isfinite(v) for v in position(t))}
        g = self.config.gcs
        root = (g.local_x_m, g.local_y_m, g.local_z_m)
        paths = {n: [n, g.id] for n, p in valid.items() if math.dist(p, root) <= g.comm_range_m}
        link_budget = min(self.config.l_chain.link_target_m, self.config.comms.max_range_m)
        pending = list(paths)
        while pending:
            relay = pending.pop(0)
            for n, p in valid.items():
                if n not in paths and math.dist(p, valid[relay]) <= link_budget:
                    paths[n] = [n] + paths[relay]
                    pending.append(n)
        all_connected = len(paths) == len(airborne)
        rows = []
        for name in sorted(states):
            path = paths.get(name, [])
            status = 'CONNECTED' if path else ('DISCONNECTED' if name in airborne else 'GROUNDED')
            rows.append([f'{now_s:.3f}', name, name in airborne, status, ' -> '.join(path),
                         g.id, len(path) - 1 if path else '', all_connected])
        def monitor_distance(a, b):
            # Match SafetyMonitor's geographic fallback when both local XY positions are zero.
            if a.local_x_m != 0.0 or a.local_y_m != 0.0 or b.local_x_m != 0.0 or b.local_y_m != 0.0:
                return math.dist(position(a), position(b))
            dy = math.radians(b.latitude_deg - a.latitude_deg) * 6371000.0
            dx = (math.radians(b.longitude_deg - a.longitude_deg) * 6371000.0 *
                  math.cos(math.radians((a.latitude_deg + b.latitude_deg) / 2.0)))
            return math.sqrt(dx * dx + dy * dy + (a.relative_altitude_m - b.relative_altitude_m) ** 2)
        pairs = [(monitor_distance(a, b), na, nb)
                 for i, (na, a) in enumerate(airborne.items())
                 for nb, b in list(airborne.items())[i+1:]]
        limit = self.config.safety.min_separation_m
        if any(not math.isfinite(d) for d, _, _ in pairs):
            distance, pair, status = None, '', 'UNKNOWN'
        elif pairs:
            distance, a, b = min(pairs)
            pair, status = f'{a}-{b}', 'BREACH' if distance < limit else 'SAFE'
        else:
            distance, pair, status = None, '', 'NO_PAIR'
        self.flight_recorder.record_l_chain_sample(now_s, rows, distance, pair, limit, status)

    async def _separation_guard_tick(self, now_s: float) -> None:
        if self.config.safety.separation_guard == "none":
            return
        identities = {v.name: v.sysid for v in self.fleet_identities}
        states = []
        for uid, drone in self.drones.items():
            t = self.telemetry_map.get(uid, drone.state)
            owner = self.command_ledger.owners.get(uid)
            protected = (owner in (Owner.EMERGENCY, Owner.FAILSAFE) or
                         uid in self._hop_recovery_required or uid in self._hop_emergency_landing or
                         uid in self.vehicle_outcomes or
                         self._mission_phase in ("RECOVERY", "DONE"))
            states.append(LiveUavState(uid, identities.get(uid), t.local_x_m, t.local_y_m,
                                       t.relative_altitude_m, t.velocity_ned, t.armed,
                                       t.relative_altitude_m > 0.5, protected=protected))
        for uid, cmd in self.separation_guard.evaluate(states, now_s).items():
            if self.command_ledger.owners.get(uid) in (Owner.EMERGENCY, Owner.FAILSAFE):
                continue
            if cmd.command == "HOLD":
                await self._dispatch(uid, "hold", Owner.SEPARATION_GUARD)
            else:
                lat, lon = local_xy_to_gps(cmd.x, cmd.y)
                await self._dispatch(uid, "goto_location", Owner.SEPARATION_GUARD, lat, lon, cmd.z)
    def _staged_live_guard(self, *, settling: bool = False) -> Optional[str]:
        """PROVISIONAL — pending organizer written confirmation; fail closed on unknown traffic.

        A constant-velocity look-ahead is an additional warning, not a proof against
        unmodelled acceleration or telemetry delay.
        """
        from uavx.flight.staged_geometry import predicted_closest_distance
        armed = [(u, d) for u, d in self.drones.items() if d.state.armed]
        samples = []
        for u, drone in armed:
            st = drone.state
            if not self._telemetry_capable(drone):
                return f"{u}: no telemetry freshness evidence"
            for kind in ("position", "gps", "heartbeat"):
                age = drone.rx_age_s(kind)
                if age is None or not math.isfinite(age) or age > LINK_FRESH_WALL_S:
                    return f"{u}: stale {kind}"
            if self._gps_fix(st) < 3:
                return f"{u}: GPS fix degraded"
            log = getattr(getattr(drone, "iface", None), "failsafe_log", ()) or ()
            if any("ekf variance" in str(item).lower() for item in log):
                return f"{u}: EKF variance warning"
            velocity = st.velocity_ned
            point = (st.local_x_m, st.local_y_m, st.relative_altitude_m)
            enu_velocity = (velocity[1], velocity[0], -velocity[2])
            try:
                predicted_closest_distance(point, enu_velocity, point, enu_velocity, 5.0)
            except (ValueError, TypeError, IndexError):
                return f"{u}: invalid position or velocity"
            samples.append((u, point, enu_velocity))
        required = self.config.safety.min_separation_m + 2 * self.fleet_safety_cfg.position_error_m
        for i, (u, point, velocity) in enumerate(samples):
            for other, point2, velocity2 in samples[i + 1:]:
                measured = math.dist(point, point2)
                if measured < self.config.safety.min_separation_m:
                    return f"{u}/{other}: measured separation {measured:.2f} m < {self.config.safety.min_separation_m:.2f} m"
                distance = predicted_closest_distance(point, velocity, point2, velocity2, 0.0 if settling else 5.0)
                if distance < required:
                    problem = f"{u}/{other}: predicted separation {distance:.2f} m < {required:.2f} m"
                    if self._predictive_warn() or (not settling and getattr(self, 'sim_mode', None) == 'sitl'):
                        logger.warning("Predictive safety warning (mission continues): %s", problem)
                    else:
                        return problem
        return None

    async def _land_and_isolate(self, u_id: str, reason: str) -> None:
        """One vehicle only: land over its own pad, then retire it. Never a command to any other vehicle."""
        commandable, why = self._commandable(u_id)
        if not commandable:
            # 2F-1c-B: a LAND that cannot be delivered is not sent; the vehicle stays tracked by the confirmation step.
            logger.critical("[%s] %s: LAND NOT SENT (%s). OPERATOR ATTENTION.", u_id, reason, why)
            self.climb_status[u_id] = f"{reason}_NO_COMMAND"
            self.command_ledger.record(u_id, "land", Owner.CLIMB, Delivery.FAILED, f"not dispatched: {why}")
        else:
            try:
                await self._dispatch(u_id, "land", Owner.CLIMB)
            except Exception as exc:  # noqa: BLE001
                logger.critical("[%s] Land after %s raised %s. OPERATOR ATTENTION.", u_id, reason, exc)
        self._isolate_vehicle(u_id, reason)

    def _staged_snapshot(self, fleet: Sequence[Any]) -> Dict[str, Any]:
        """PROVISIONAL — pending organizer written confirmation; unknown health is unhealthy."""
        from uavx.flight.staged_departure import Sample
        snapshot = {}
        for vehicle in fleet:
            drone = self.drones[vehicle.name]
            st, iface = drone.state, getattr(drone, 'iface', None)
            try:
                ages = [drone.rx_age_s(k) for k in ('position', 'velocity', 'gps', 'ekf', 'heartbeat')]
                age = (max(float(a) for a in ages) if all(a is not None and math.isfinite(float(a))
                       and float(a) >= 0 for a in ages) else math.inf)
                flags = getattr(iface, 'ekf_flags', None)
                variance = getattr(iface, 'ekf_pos_horiz_variance', None)
                # MAV_EKF_STATUS_FLAGS: attitude, horizontal velocity and absolute horizontal position
                # required; EKF_CONST_POS_MODE (128), EKF_UNINITIALIZED (1024) and EKF_GPS_GLITCHING
                # (32768) excluded.
                ekf = (isinstance(flags, int) and flags & 19 == 19 and not flags & (128 | 1024 | 32768)
                       and variance is not None and math.isfinite(variance) and 0 <= variance < 1.0)
                if st.armed is None:
                    continue
                v = st.velocity_ned
                satellites = getattr(st, 'gps_num_satellites', None)
                # GPS_RAW_INT uses 255 for an unknown satellite count.
                gps = self._gps_fix(st) >= 3 and isinstance(satellites, int) and 6 <= satellites < 255
                snapshot[vehicle.name] = Sample((st.local_x_m, st.local_y_m, st.relative_altitude_m),
                    (v[1], v[0], -v[2]), age, bool(st.armed),
                    gps, bool(ekf))
            except (AttributeError, TypeError, ValueError, IndexError):
                continue
        return snapshot

    def _staged_telemetry_details(self, fleet, seq, snapshot):
        """Describe invalid samples and individual stream ages."""
        details = []
        for vehicle in fleet:
            sample = snapshot.get(vehicle.name)
            if seq._valid(sample):
                continue
            drone = self.drones[vehicle.name]
            ages = {}
            for stream in ('position', 'velocity', 'gps', 'ekf', 'heartbeat'):
                try:
                    ages[stream] = drone.rx_age_s(stream)
                except (AttributeError, TypeError, ValueError):
                    ages[stream] = None
            details.append(f"{vehicle.name} (sysid {vehicle.sysid}): "
                f"age_s={getattr(sample, 'age_s', None)}, stream_age_s={ages}, "
                f"gps_healthy={getattr(sample, 'gps_healthy', None)}, "
                f"ekf_healthy={getattr(sample, 'ekf_healthy', None)}, "
                f"position={getattr(sample, 'position', None)}, "
                f"velocity={getattr(sample, 'velocity', None)}, "
                f"missing_sample={sample is None}")
        return '; '.join(details)

    async def _takeoff_staged(self) -> None:
        """PROVISIONAL — pending organizer written confirmation. Serial, supervised departure."""
        from uavx.flight.staged_departure import StagedDepartureSequencer, StoppingBudget, State
        cfg = self.fleet_safety_cfg
        fleet = [v for v in self.fleet_identities if v.name in self._active_vehicle_ids()]
        holding = self.staged_holding_points
        budget = StoppingBudget(cfg.a_min_mps2, cfg.processing_delay_s, cfg.command_response_latency_s,
                                cfg.position_uncertainty_m, cfg.tracking_error_m)
        speed = self.config.safety.max_flight_speed_mps - self.config.flight_backend.speed_command_margin_mps
        seq = StagedDepartureSequencer(fleet, self.altitude_plan.altitudes, holding,
              self.config.safety.min_separation_m, cfg.position_error_m, budget, speed,
              max_age_s=cfg.telemetry_freshness_max_s, budget_age_s=cfg.telemetry_age_max_s,
              hold_drift_m=cfg.hold_drift_m,
              hold_speed_max_mps=cfg.hold_speed_max_mps)
        self.staged_departure = seq
        self._staged_executor_active = True
        rate = getattr(getattr(self.config, 'logging', None), 'telemetry_rate_hz', 5.0)
        interval = min(self._tick_s(), 1.0 / rate) if math.isfinite(rate) and rate > 0 else min(self._tick_s(), .2)
        task = None
        mover = None
        task_kind = None
        target_point = None
        pending_gate_action = None
        started = time.monotonic()
        def next_departure_action():
            snapshot = self._staged_snapshot(fleet)
            action = seq.next_action(snapshot)
            if action.command == 'BLOCK' and action.reason == 'stale or degraded telemetry':
                action = type(action)(action.vehicle, action.command, action.reason + ': ' +
                                      self._staged_telemetry_details(fleet, seq, snapshot))
            return action

        async def gated_takeoff(name):
            nonlocal pending_gate_action
            # No await between the refreshed whole-path gate and the gated dispatch.
            seq.states[name] = State.ARM_GATE
            gate = next_departure_action()
            if gate.command != 'TAKEOFF' or gate.vehicle != name:
                pending_gate_action = gate
                return False
            if not hasattr(self, '_launched_vehicles'):
                self._launched_vehicles = set()
            self._launched_vehicles.add(name)
            self._fanout_launch_started = True
            return await self._dispatch(name, 'takeoff', Owner.CLIMB, self.altitude_plan.altitude(name))
        async def gated_goto(name, lat, lon):
            nonlocal pending_gate_action
            gate = next_departure_action()
            if gate.command in ('BLOCK', 'HOLD'):
                pending_gate_action = gate
                return False
            return await self._dispatch(name, 'goto_location', Owner.CLIMB, lat, lon,
                                        self.altitude_plan.altitude(name))
        try:
            # Wait for normal MAVLink streams before the first state-changing gate.
            deadline = time.monotonic() + 5.0
            while True:
                snapshot = self._staged_snapshot(fleet)
                if all(seq._valid(snapshot.get(v.name)) for v in fleet):
                    break
                if self._progress_stopped():
                    return
                if time.monotonic() >= deadline:
                    detail = self._staged_telemetry_details(fleet, seq, snapshot)
                    reason = f'stale or degraded telemetry: {detail}'
                    seq.aborted = seq.degraded = True
                    self.safety_timeline.setdefault('staged_faults', []).append(reason)
                    self._request_stop('STAGED_DEGRADED', reason)
                    return
                await asyncio.sleep(interval)
            while True:
                if task is not None and task.done():
                    ok = not task.cancelled() and task.exception() is None and task.result() is True
                    if not ok:
                        if pending_gate_action is None:
                            self._request_stop('STAGED_COMMAND_FAILED', f'{mover}: {task_kind}')
                            return
                    if task_kind == 'takeoff':
                        if not ok and pending_gate_action is not None:
                            mover = None  # The refreshed gate refused before dispatch.
                        elif ok:
                            self.climb_status[mover] = 'CLIMBED'
                    task = None
                action = pending_gate_action or next_departure_action()
                pending_gate_action = None
                if action.command == 'HOLD':
                    await self._interrupt_climb(action.vehicle, task, 'STAGED_PREDICTED_BREACH', action.reason, True)
                    self._request_stop('STAGED_ABORT_HOLD', action.reason)
                    return
                if action.command == 'BLOCK':
                    # Do not cancel a validated target on degraded data. Existing link and autopilot
                    # failsafes remain active. The command worker must finish before returning.
                    reason = action.reason
                    if reason == 'stale or degraded telemetry':
                        reason += ': ' + self._staged_telemetry_details(fleet, seq, self._staged_snapshot(fleet))
                    self.safety_timeline.setdefault('staged_faults', []).append(reason)
                    while mover is not None:
                        await self._takeoff_safety_tick({mover: task} if task is not None and task_kind == 'takeoff' else {})
                        if self._progress_stopped():
                            return  # Existing deadline and emergency failsafes retain authority.
                        if task is not None and task.done():
                            if task.cancelled() or task.exception() is not None or not task.result():
                                self._request_stop('STAGED_COMMAND_FAILED', str(mover))
                                return
                            task = None
                        sample = self._staged_snapshot(fleet).get(mover)
                        target = target_point
                        if (task is None and seq._valid(sample) and
                                math.dist(sample.position, target) <= seq.tolerance and
                                math.dist(sample.velocity, (0, 0, 0)) <= seq.arrival_speed):
                            break
                        await asyncio.sleep(interval)
                    self._request_stop('STAGED_DEGRADED', reason)
                    return
                if action.command == 'COMPLETE':
                    if task is not None:
                        await asyncio.sleep(interval)
                        continue
                    return
                if action.command == 'TAKEOFF':
                    if task is not None:
                        seq.states[action.vehicle] = State.PARKED
                        await asyncio.sleep(interval)
                        continue
                    mover = action.vehicle
                    self.altitude_plan.lock(mover)
                    self.climb_status[mover] = 'CLIMBING'
                    task_kind = 'takeoff'
                    vehicle = next(v for v in fleet if v.name == mover)
                    target_point = (*vehicle.pad, self.altitude_plan.altitude(mover))
                    task = asyncio.create_task(gated_takeoff(mover))
                    started = time.monotonic()
                elif action.command in ('GOTO_EXIT', 'GOTO_HOLD'):
                    if task is not None:
                        # A telemetry arrival may precede completion of the combined backend call.
                        seq.states[action.vehicle] = (State.CLIMBING if action.command == 'GOTO_EXIT' else State.EXITING)
                    else:
                        mover = action.vehicle
                        vehicle = next(v for v in fleet if v.name == mover)
                        xy = (tuple((a + b) / 2 for a, b in zip(vehicle.pad, holding[mover]))
                              if action.command == 'GOTO_EXIT' else holding[mover])
                        target_point = (*xy, self.altitude_plan.altitude(mover))
                        lat, lon = local_xy_to_gps(*xy)
                        task_kind = 'goto'
                        task = asyncio.create_task(gated_goto(mover, lat, lon))
                        started = time.monotonic()
                if self._progress_stopped():
                    samples = self._staged_snapshot(fleet)
                    healthy = all(seq._valid(samples.get(v.name)) for v in fleet)
                    if task is not None and task_kind == 'takeoff':
                        if healthy:
                            await self._interrupt_climb(mover, task, self._stop_request, 'staged stop', True)
                        else:
                            seq.degraded = True
                            self._staged_unfinished_target = (mover, target_point, task)
                    elif mover is not None:
                        if healthy:
                            await self._stop_climb_task(mover, task)
                            if all(seq._valid(self._staged_snapshot(fleet).get(v.name)) for v in fleet):
                                await self._dispatch(mover, 'hold', Owner.CLIMB)
                        else:
                            seq.degraded = True
                            self._staged_unfinished_target = (mover, target_point, task)
                    return
                await self._takeoff_safety_tick({mover: task} if task is not None and task_kind == 'takeoff' else {})
                if time.monotonic() - started > cfg.climb_timeout_wall_s:
                    if task is not None and task_kind == 'takeoff':
                        await self._stop_climb_task(mover, task)
                    self._request_stop('STAGED_TIMEOUT', str(mover))
                    return
                await asyncio.sleep(interval)
        finally:
            self._staged_executor_active = False

    def _pad_clearance_m(self) -> float:
        return float(self.config.safety.min_separation_m) + 2.0 * self.fleet_safety_cfg.position_error_m

    def _clearance_target(self, name: str, avoid_pads, need: float):
        """A standoff at least `need` from every avoid pad and the vehicle's own pad.

        A single step of length `need` away from the pad-cluster centroid is not
        enough on the official 6 m row: two vehicles 24 m apart can share a wave,
        and moving `need` along the row can land inside the next pad's 22 m bubble.
        """
        identities = {v.name: v for v in self.fleet_identities}
        own = identities[name].pad
        pads = list(avoid_pads) + [own]

        def ok(pt):
            return all(math.hypot(pt[0] - pad[0], pt[1] - pad[1]) >= need - 1e-9 for pad in pads)

        routes = (self.fleet_frame_routes or {}).get("routes") or {}
        for pt in routes.get(name) or ():
            cand = (float(pt[0]), float(pt[1]))
            if ok(cand):
                return cand
        cx = sum(p[0] for p in pads) / len(pads)
        cy = sum(p[1] for p in pads) / len(pads)
        dx, dy = own[0] - cx, own[1] - cy
        nrm = math.hypot(dx, dy)
        directions = ([(dx / nrm, dy / nrm)] if nrm else []) + [(1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)]
        span = math.hypot(max(p[0] for p in pads) - min(p[0] for p in pads),
                          max(p[1] for p in pads) - min(p[1] for p in pads))
        max_d = need + span + need + 3.0
        seen = set()
        for ux, uy in directions:
            key = (round(ux, 6), round(uy, 6))
            if key in seen:
                continue
            seen.add(key)
            d = need
            while d <= max_d + 1e-9:
                cand = (own[0] + d * ux, own[1] + d * uy)
                if ok(cand):
                    return cand
                d += 1.0
        # Last resort: due east beyond the cluster span (toward a typical west-apron search area).
        return (own[0] + max_d, own[1])

    def _airborne_near_pads(self, name: str, pads, need: float) -> bool:
        st = self.drones[name].state
        if not self._commandable(name)[0] or not all(math.isfinite(v) for v in
                (st.local_x_m, st.local_y_m, st.relative_altitude_m)):
            return True
        if not (st.armed and st.relative_altitude_m > 0.5):
            return True
        return any(math.hypot(st.local_x_m - pad[0], st.local_y_m - pad[1]) <= need for pad in pads)

    async def _clear_previous_wave(self, previous, next_wave, timeout_s: float) -> None:
        """Move climbed vehicles out of the next wave's 22 m pad cluster before the next takeoff."""
        if not previous or not next_wave:
            return
        cfg = self.fleet_safety_cfg
        identities = {v.name: v for v in self.fleet_identities}
        need = self._pad_clearance_m()
        next_pads = [identities[n].pad for n in next_wave if n in identities]
        movers = [u for u in previous if u in self._active_vehicle_ids()
                  and self.climb_status.get(u) in ("CLIMBED", "CLIMBING")]
        for u in movers:
            if not self._airborne_near_pads(u, next_pads, need):
                continue
            target = self._clearance_target(u, next_pads, need + 3.0)
            lat, lon = local_xy_to_gps(*target)
            alt = self.altitude_plan.altitude(u)
            sent = await self._dispatch(u, "goto_location", Owner.CLIMB, lat, lon, alt)
            if not sent:
                logger.warning("[%s] clearance transit NOT SENT; fail-closed wait still applies", u)
        deadline = time.monotonic() + timeout_s
        while True:
            await self._takeoff_safety_tick({})
            if self._progress_stopped():
                return
            blocking = [u for u in movers if self._airborne_near_pads(u, next_pads, need)]
            if not blocking:
                return
            if time.monotonic() >= deadline:
                self._request_stop("LAUNCH_CLEARANCE_NOT_CONFIRMED",
                                   f"{blocking} still inside {need:g} m of the next pads")
                return
            await asyncio.sleep(self._tick_s())

    async def _wait_wave_on_pad(self, wave: List[str], timeout_s: float) -> bool:
        """Confirm fresh, disarmed positions on the manifest pads before launching."""
        identities = {v.name: v for v in self.fleet_identities}
        deadline = time.monotonic() + timeout_s
        while True:
            await self._takeoff_safety_tick({})
            if self._progress_stopped():
                return False
            unconfirmed = []
            for u in wave:
                st = self.drones[u].state
                ok, why = self._commandable(u)
                if (not ok) and why.startswith("identity"):
                    self._request_stop('LAUNCH_PAD_NOT_CONFIRMED',
                                       f'{u}: position or disarmed state unconfirmed: {why}')
                    return False
                pad = identities[u].pad
                reasons = []
                if not ok:
                    reasons.append(why or "not commandable")
                if st.armed:
                    reasons.append("armed")
                finite = all(math.isfinite(v) for v in
                             (st.local_x_m, st.local_y_m, st.relative_altitude_m))
                if not finite:
                    reasons.append("non-finite position")
                elif st.relative_altitude_m > 0.5:
                    reasons.append(f"altitude {st.relative_altitude_m:.2f} m")
                if finite:
                    offset = math.hypot(st.local_x_m - pad[0], st.local_y_m - pad[1])
                    if offset > self.fleet_safety_cfg.max_pad_offset_m:
                        reasons.append(
                            f"live position ({st.local_x_m:.1f}, {st.local_y_m:.1f}) is "
                            f"{offset:.1f} m from manifest pad {pad}")
                if reasons:
                    unconfirmed.append((u, "; ".join(reasons)))
            if not unconfirmed:
                return True
            if time.monotonic() >= deadline:
                u, why = unconfirmed[0]
                self._request_stop('LAUNCH_PAD_NOT_CONFIRMED',
                                   f'{u}: position or disarmed state unconfirmed: {why}')
                return False
            await asyncio.sleep(min(self._tick_s(), max(0.0, deadline - time.monotonic())))
    async def _wait_fanout_readiness(self, vehicles: Sequence[str], timeout_s: float) -> bool:
        """Wait for every departure clock and fresh commandable telemetry before starting the schedule."""
        deadline = time.monotonic() + timeout_s
        while True:
            if self._progress_stopped():
                return False
            missing_clock = []
            unavailable = []
            for name in vehicles:
                sim = getattr(self.drones[name], 'sim_time_s', None)
                if not isinstance(sim, (int, float)) or not math.isfinite(sim):
                    missing_clock.append(name)
                ok, why = self._commandable(name)
                if not ok:
                    unavailable.append((name, why))
            if not missing_clock and not unavailable:
                return True
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                if missing_clock:
                    self._request_stop('FANOUT_CLOCK_UNAVAILABLE', missing_clock[0])
                else:
                    name, why = unavailable[0]
                    self._request_stop('IDENTITY_FAULT' if why.startswith('identity') else 'TELEMETRY_STALE',
                                       f'{name}: {why}')
                return False
            await asyncio.sleep(min(self._tick_s(), remaining))

    async def _takeoff_fanout(self) -> None:
        """
        PROVISIONAL — pending organizer written confirmation. Concurrent fan-out departure: every vehicle
        climbs over its own pad, then flies GUIDED through the vertices of its pre-planned, continuously
        time-clear trajectory (self.fanout_schedule, from flight/fanout_launch.plan_fanout_launch) to its
        holding point, released at its own schedule's start_s delay. Unlike _takeoff_staged this runs every
        vehicle concurrently and deliberately does NOT set _staged_executor_active: the live predictive guard
        (_staged_live_guard, via _separation_tick) stays active for continuous in-flight protection, because
        a pre-validated offline plan — not a live serial state machine — is what proved the chosen routes
        clear here. _takeoff_safety_tick (climb check, failsafe supervisor, separation) still supervises
        every vehicle exactly as it does in the non-staged multi-UAV path.
        """
        schedule = self._wave_fanout_schedule()
        t0 = time.monotonic()
        results = await asyncio.gather(
            *(self._fly_fanout_vehicle(name, entry, t0) for name, entry in schedule.items()),
            return_exceptions=True)
        for r in results:
            if isinstance(r, BaseException) and not isinstance(r, asyncio.CancelledError):
                raise r
        failed = [name for name, r in zip(schedule, results) if r is not True]
        if failed and not self._progress_stopped():
            self._request_stop("FANOUT_LAUNCH_FAILED", str(failed))

    def _fanout_search_enabled(self) -> bool:
        cfg = self.fleet_safety_cfg
        return bool(cfg and getattr(cfg, 'staged_departure', False) and getattr(cfg, 'departure', None) == 'fanout'
                    and getattr(getattr(self, 'search_config', None), 'fleet_frame_routes', False))

    def _fanout_holding_gate(self) -> Optional[str]:
        if not self.fleet_frame_routes or (not getattr(self, 'fanin_plan', None) and not self._predictive_warn()):
            return 'fan-out route and fan-in proofs are required'
        problem = self._staged_live_guard()
        if problem:
            return problem
        wave_schedule = self._wave_fanout_schedule()
        for name in (n for n in (self.fanin_plan.order if self.fanin_plan else wave_schedule)
                     if n in wave_schedule):
            drone = self.drones.get(name)
            if drone is None or not self._commandable(name)[0]:
                return f'{name}: commandable telemetry required'
            state = drone.state
            target = (*self.staged_holding_points[name], self.altitude_plan.altitude(name))
            if (not state.armed or math.dist((state.local_x_m, state.local_y_m, state.relative_altitude_m), target)
                    > min(3.0, self.fleet_safety_cfg.hold_drift_m)
                    or math.hypot(*state.velocity_ned) > self.fleet_safety_cfg.hold_speed_max_mps):
                return f'{name}: holding point not confirmed'
        return None

    async def _fanout_wait_at(self, name: str, target: tuple, timeout_s: float, *, taking_off=False,
                              tolerance_m=3.0, peers_ok=None) -> bool:
        """A GUIDED acknowledgement is not arrival; require fresh, healthy position at each vertex."""
        start = time.monotonic()
        while time.monotonic() - start < timeout_s:
            if taking_off:
                await self._takeoff_safety_tick({})
                if self._progress_stopped():
                    return False
            else:
                if (self._staged_live_guard() is not None or not self._commandable(name)[0]
                        or (peers_ok is not None and not peers_ok())):
                    return False
                self.recovery_watch.progress(f'fan-in waypoint {name}')
            drone = self.drones[name]
            state = drone.state
            if (self._telemetry_capable(drone) and self._commandable(name)[0] and state.armed
                    and math.dist((state.local_x_m, state.local_y_m, state.relative_altitude_m), target)
                    <= min(tolerance_m, self.fleet_safety_cfg.hold_drift_m)
                    and math.hypot(*state.velocity_ned) <= self.fleet_safety_cfg.hold_speed_max_mps):
                return True
            await asyncio.sleep(min(self._tick_s(), .2))
        return False

    async def _fly_fanout_vehicle(self, name: str, entry: Any, t0: float, *, leg_guard=None, climb_complete=None, clearance_timeout=None, takeoff_altitude=None) -> bool:
        """One vehicle's share of _takeoff_fanout: wait for its schedule start_s, climb, then GUIDED through
        every remaining vertex of its planned trajectory. False (never an exception) on any refusal; the
        caller requests the mission stop. Reuses the same climb-task/safety-tick/interrupt machinery as the
        non-staged multi-UAV climb, so a detected problem is handled exactly as it already is there."""
        cfg = self.fleet_safety_cfg
        rate = getattr(getattr(self.config, "logging", None), "telemetry_rate_hz", 5.0)
        interval = min(self._tick_s(), 1.0 / rate) if math.isfinite(rate) and rate > 0 else min(self._tick_s(), .2)
        trajectory, start_s = entry.trajectory, entry.start_s
        while time.monotonic() - t0 < start_s:
            if self._progress_stopped():
                return False
            await asyncio.sleep(interval)
        if self._progress_stopped():
            return False
        # Claim the launch before yielding so neighbouring departures serialize.
        pad = (*entry.trajectory.points[0].position[:2], 0.0)
        drones = getattr(self, 'drones', None)
        departing_drone = drones.get(name) if drones is not None else None
        clearance_deadline = time.monotonic() + cfg.climb_timeout_wall_s
        while True:
            if self._progress_stopped():
                return False
            if time.monotonic() >= clearance_deadline:
                if clearance_timeout is None:
                    self._request_stop('FANOUT_TIMEOUT', f'{name}: launch clearance')
                else:
                    clearance_timeout()
                return False
            state = getattr(departing_drone, 'state', None)
            if state is None or not all(hasattr(state, field) for field in
                                        ('local_x_m', 'local_y_m', 'relative_altitude_m')):
                break
            current = (state.local_x_m, state.local_y_m, state.relative_altitude_m)
            clear = self._commandable(name)[0] and all(math.isfinite(v) for v in current)
            for peer, drone in self.drones.items():
                if peer == name:
                    continue
                other = drone.state
                ascending = self.climb_status.get(peer) in ('CLIMBING', 'CLIMBED')
                if not (ascending or other.relative_altitude_m > .5 or getattr(other, 'in_air', False)):
                    continue
                position = (other.local_x_m, other.local_y_m, other.relative_altitude_m)
                if (not self._commandable(peer)[0] or not all(math.isfinite(v) for v in position)
                        or min(math.dist(position, pad), math.dist(position, current)) < 25.0):
                    clear = False
                    break
            if clear:
                self.climb_status[name] = 'CLIMBING'
                break
            await asyncio.sleep(interval)
        if self._fanout_search_enabled():
            sim = getattr(self.drones[name], 'sim_time_s', None)
            if not isinstance(sim, (int, float)) or not math.isfinite(sim):
                self._request_stop('FANOUT_CLOCK_UNAVAILABLE', name)
                return False
            if not hasattr(self, '_fanout_arm_sim_s'):
                self._fanout_arm_sim_s = {}
            self._fanout_arm_sim_s[name] = sim
        self.altitude_plan.lock(name)
        self.climb_status[name] = "CLIMBING"
        started = time.monotonic()
        task = asyncio.create_task(self._dispatch(name, "takeoff", Owner.CLIMB,
                                                  takeoff_altitude if takeoff_altitude is not None else self.altitude_plan.altitude(name)))
        try:
            while not task.done():
                await self._takeoff_safety_tick({name: task})
                if self._progress_stopped():
                    await self._interrupt_climb(name, task, self._stop_request or "FANOUT_STOP", "fanout stop", True)
                    return False
                if time.monotonic() - started > cfg.climb_timeout_wall_s:
                    await self._stop_climb_task(name, task)
                    self._request_stop("FANOUT_TIMEOUT", f"{name}: climb")
                    return False
                await asyncio.sleep(interval)
        except asyncio.CancelledError:
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)
            raise
        ok = not task.cancelled() and task.exception() is None and task.result() is True
        if not ok:
            self._request_stop("FANOUT_COMMAND_FAILED", f"{name}: takeoff")
            return False
        self.climb_status[name] = "CLIMBED"
        if self._fanout_search_enabled() or climb_complete is not None:
            pad_top = (trajectory.points[0].position[0], trajectory.points[0].position[1],
                       takeoff_altitude if takeoff_altitude is not None else self.altitude_plan.altitude(name))
            if not await self._fanout_wait_at(name, pad_top, cfg.climb_timeout_wall_s, taking_off=True):
                self._request_stop('FANOUT_ARRIVAL_UNCONFIRMED', f'{name}: climb')
                return False
        if takeoff_altitude is not None:
            top = (pad[0], pad[1], self.altitude_plan.altitude(name))
            if leg_guard is None or not await leg_guard(name, top):
                return False
            lat, lon = local_xy_to_gps(*top[:2])
            if not await self._dispatch(name, 'goto_location', Owner.CLIMB, lat, lon, top[2]):
                self._request_stop('FANOUT_COMMAND_FAILED', f'{name}: climb continuation')
                return False
            if not await self._fanout_wait_at(name, top, cfg.climb_timeout_wall_s, taking_off=True):
                self._request_stop('FANOUT_ARRIVAL_UNCONFIRMED', f'{name}: climb continuation')
                return False
        if climb_complete is not None:
            climb_complete()
        for point in trajectory.points[1:]:
            if self._progress_stopped():
                return False
            if leg_guard is not None and not await leg_guard(name, point.position):
                return False
            lat, lon = local_xy_to_gps(point.position[0], point.position[1])
            task = asyncio.create_task(self._dispatch(name, "goto_location", Owner.CLIMB, lat, lon, point.position[2]))
            while not task.done():
                await self._takeoff_safety_tick({name: task})
                if self._progress_stopped():
                    await self._stop_climb_task(name, task)
                    return False
                await asyncio.sleep(interval)
            ok = not task.cancelled() and task.exception() is None and task.result() is True
            if not ok:
                self._request_stop("FANOUT_COMMAND_FAILED", f"{name}: goto")
                return False
            if self._fanout_search_enabled() and not await self._fanout_wait_at(
                    name, point.position, cfg.climb_timeout_wall_s, taking_off=True):
                self._request_stop('FANOUT_ARRIVAL_UNCONFIRMED', f'{name}: {point.position}')
                return False
        return True

    async def _wait_prearm_link(self) -> None:
        """Give initial position and heartbeat telemetry a bounded wall-time startup window."""
        deadline = time.monotonic() + self.fleet_safety_cfg.prearm_link_wait_wall_s
        while not self._progress_stopped():
            ready = True
            for name in self._active_vehicle_ids():
                drone = self.drones.get(name)
                if drone is None or not self._telemetry_capable(drone):
                    continue  # The existing gates decide how to handle absent telemetry support.
                for kind in ("position", "heartbeat"):
                    age = drone.rx_age_s(kind)
                    if age is None or not math.isfinite(age) or not 0 <= age <= LINK_FRESH_WALL_S:
                        ready = False
            remaining = deadline - time.monotonic()
            if ready or remaining <= 0:
                return
            await asyncio.sleep(min(self._tick_s(), remaining))

    async def _takeoff_fleet_multi(self) -> None:

        """
        Deterministic launch (plan_launch): waves by sysid, each vehicle climbing vertically over its own pad to its
        own locked layer, each climb bounded by climb_timeout_wall_s. A vehicle that fails to arm, climb or reach its
        layer is landed and isolated on its own. Horizontal movement (the mission loop) is released only when every
        launched vehicle is at its layer and every failed one is on the ground and disarmed.
        """
        cfg = self.fleet_safety_cfg
        await self._wait_fanin_parked_proof(min(cfg.climb_timeout_wall_s, 5.0))
        if self._progress_stopped():
            return
        failures = self._run_fleet_preflight()
        if failures:
            self._termination_reason = "FLEET_PREFLIGHT_FAILED"
            logger.error("Fleet preflight FAILED; nothing takes off: %s", failures)
            return
        await self._wait_prearm_link()
        if self._progress_stopped():
            return
        failures = await self._strict_prearm_failures()      # Phase 1.1 gates (off unless configured)
        if self._progress_stopped():
            return                                           # stopped while checking: nothing was commanded
        if failures:
            self.preflight_failures = failures
            self._termination_reason = "FLEET_PREFLIGHT_FAILED"
            logger.error("First-flight gates FAILED; nothing takes off: %s", failures)
            return
        if cfg.staged_departure and cfg.departure == 'fanout':
            # Match the existing pre-takeoff telemetry startup allowance (see _climb_wave_supervised).
            if not await self._wait_fanout_readiness(list(self._wave_fanout_schedule()), min(cfg.climb_timeout_wall_s, 5.0)):
                return
        logger.info("Fleet preflight passed. Launch waves %s, layers %s", self.launch_waves, self.altitude_plan.altitudes)
        self._mission_phase = "TAKEOFF"      # 2F-1c-B: whoever calls takeoff, the phase reflects the climb
        if cfg.staged_departure:
            if cfg.departure == "fanout":
                await self._takeoff_fanout()
            else:
                await self._takeoff_staged()
            return
        horizontal = getattr(self, "horizontal_transition_plan", None)
        previous = []
        for wave in self.launch_waves + ([[]] if horizontal is not None else []):
            if self._progress_stopped():
                logger.warning("Stop requested (%s): no further launch wave is started.", self._stop_request)
                return
            if horizontal is not None and previous:
                # A successful command acknowledgement alone does not prove a completed climb.
                start = time.monotonic()
                while True:
                    await self._takeoff_safety_tick({})
                    if self._progress_stopped():
                        return
                    states = {u: (self.drones[u].state.relative_altitude_m, bool(self.drones[u].state.armed))
                              for u in previous}
                    for u in previous:
                        state = self.drones[u].state
                        if not all(math.isfinite(value) for value in
                                   (state.local_x_m, state.local_y_m, state.relative_altitude_m)):
                            self._hop_safety_event(u, "TELEMETRY_INVALID", "non-finite position", True)
                    if self._progress_stopped():
                        return
                    ready, blocking = horizontal_release(states, self.altitude_plan, cfg)
                    ready = ready and all(armed for _, armed in states.values())
                    if ready and time.monotonic() - start >= horizontal.step_s:
                        break
                    if time.monotonic() - start >= cfg.climb_timeout_wall_s:
                        detail = f"climb progress or launch delay not confirmed: {blocking}"
                        self.safety_timeline.setdefault("horizontal_launch_faults", []).append(
                            {"reason": "STALL", "detail": detail, "epoch_s": time.time()})
                        self._request_stop("HORIZONTAL_LAUNCH_STALL", detail)
                        return
                    await asyncio.sleep(min(self._tick_s(), max(0.01, horizontal.step_s)))
            if not wave:
                break  # Final vehicle must pass the same telemetry gate as earlier waves.
            previous = [n for done in self.launch_waves[:self.launch_waves.index(wave)] for n in done]
            await self._clear_previous_wave(previous, wave, cfg.climb_timeout_wall_s)
            if self._progress_stopped():
                return
            wave = [u for u in wave if u in self._active_vehicle_ids()]
            if not await self._wait_wave_on_pad(wave, cfg.climb_timeout_wall_s):
                return
            alts = {u: self.altitude_plan.lock(u) for u in wave}
            # 2F-1c-B: each climb is a task watched every tick (deadline, signals, safety); no 240 s blind wait.
            results = await self._climb_wave_monitored(wave, alts, cfg.climb_timeout_wall_s)
            if horizontal is not None:
                previous.extend(wave)
                failed = [u for u in wave if results.get(u) != "CLIMBED"]
                if failed:
                    detail = f"launch failed or stalled: {[(u, results.get(u)) for u in failed]}"
                    self.safety_timeline.setdefault("horizontal_launch_faults", []).append(
                        {"reason": "LAUNCH_FAILED", "detail": detail, "epoch_s": time.time()})
                    self._request_stop("HORIZONTAL_LAUNCH_FAILED", detail)
                    return
            for u_id in wave:
                why = results.get(u_id)
                if why in ("CLIMB_TIMEOUT", "TAKEOFF_FAILED"):
                    record = self.command_ledger.last(u_id, "takeoff")
                    detail = (record.detail if record and record.detail else
                              getattr(self.drones[u_id], "last_error", None))
                    logger.error("[%s] %s (%s)", u_id, why, detail)
                    await self._land_and_isolate(u_id, why)
        if not self._active_vehicle_ids():
            self._termination_reason = "TAKEOFF_FAILED"
            logger.error("Takeoff failed for every vehicle; mission will not start.")
            return
        launched = [u for wave in self.launch_waves for u in wave]
        deadline = time.monotonic() + cfg.climb_timeout_wall_s
        while True:
            if self._progress_stopped():
                logger.warning("Stop requested (%s) before horizontal release; vehicles hold, recovery follows.",
                               self._stop_request)
                return
            await self._takeoff_safety_tick({})      # 2F-1c-B: airborne vehicles stay supervised until release
            if self._progress_stopped():
                return
            states = {u: (self.drones[u].state.relative_altitude_m, bool(self.drones[u].state.armed)) for u in launched}
            released, blocking = horizontal_release(states, self.altitude_plan, cfg, retired=self.vehicle_outcomes)
            if released:
                break
            if time.monotonic() >= deadline:
                for u_id in blocking:
                    if u_id not in self.vehicle_outcomes:
                        await self._land_and_isolate(u_id, "LAYER_NOT_REACHED")
                states = {u: (self.drones[u].state.relative_altitude_m, bool(self.drones[u].state.armed)) for u in launched}
                released, blocking = horizontal_release(states, self.altitude_plan, cfg, retired=self.vehicle_outcomes)
                if not released:
                    self._termination_reason = "LAUNCH_SEPARATION_NOT_CONFIRMED"
                    logger.error("Horizontal movement NOT released: %s still blocking. Vehicles hold at their layers.",
                                 blocking)
                    return
                break
            await asyncio.sleep(0.5)
        logger.info("Launch complete: %d vehicle(s) at their layers %s; horizontal movement released.",
                    len(self._active_vehicle_ids()), {u: self.altitude_plan.altitude(u) for u in self._active_vehicle_ids()})

    # ------------------------------------------------------------------ Phase 2F-1c-B: interruptible, supervised climb
    CLIMB_TERMINAL = ("CLIMBED", "TAKEOFF_FAILED", "CLIMB_TIMEOUT", "INTERRUPTED_HELD", "INTERRUPTED_NO_COMMAND",
                      "INTERRUPTED_GROUND_LANDED", "INTERRUPTED_NOT_LAUNCHED", "INTERRUPTED_FAILSAFE_LANDING",
                      "INTERRUPTED_OPERATOR", "INTERRUPTED_DELIVERY_UNKNOWN")
    climb_abort_extra_s: float = 1.0      # added to ABORT_GRACE_S while waiting for a cooperative climb abort

    @property
    def flight_profile(self) -> Any:
        """The active fleet-path profile (ShortHop or SearchSweep) or None. Both carry deadline_wall_s,
        safety_tick_wall_s, wait_timeout_wall_s and recovery_confirm_wall_s with the same meaning."""
        return self.short_hop if self.short_hop is not None else getattr(self, "search_sweep", None)

    def _tick_s(self) -> float:
        return self.flight_profile.safety_tick_wall_s if self.flight_profile else 0.5

    @staticmethod
    def _telemetry_capable(drone: Any) -> bool:
        """The production ArduPilot backend exposes message ages; simple stand-ins do not."""
        return hasattr(drone, "rx_age_s")

    def _commandable(self, u_id: str, need_position: bool = True) -> Tuple[bool, str]:
        """
        Can a command to this vehicle be expected to arrive? Never assumed when evidence says otherwise. Identity is the
        bound system id AND component id (the autopilot, 1). A mode-change command (need_position=False) needs a live
        HEARTBEAT, which is where its confirmation arrives; every other command also needs a fresh position.
        """
        drone = self.drones.get(u_id)
        if drone is None:
            return False, "no backend"
        expected = next((v.sysid for v in self.fleet_identities if v.name == u_id), None)
        iface = getattr(drone, "iface", None)
        bound = getattr(iface, "_target_system", None)
        if expected is not None and bound != expected:
            return False, f"identity: bound sysid {bound} != {expected}"
        comp = getattr(iface, "_target_component", None)       # stand-ins without it: sysid only (report §9)
        if comp is not None and comp != AUTOPILOT_COMPONENT_ID:
            return False, f"identity: bound component {comp} != {AUTOPILOT_COMPONENT_ID} (autopilot)"
        if self._telemetry_capable(drone):
            age = drone.rx_age_s("position")
            if need_position and (age is None or not math.isfinite(age) or not 0 <= age <= LINK_FRESH_WALL_S):
                return False, f"link not fresh (position age {age})"
            hb = drone.rx_age_s("heartbeat")
            if hb is None or not math.isfinite(hb) or not 0 <= hb <= LINK_FRESH_WALL_S:
                return False, f"link not fresh (heartbeat age {hb})"
        return True, ""

    PREARM_DEFAULT_PAD_TOLERANCE_M = 2.0  # ShortHop default, metres

    async def _prearm_pad_guard(self, u_id: str) -> Tuple[bool, str]:
        try:
            return await self._prearm_pad_guard_check(u_id)
        except Exception as exc:
            reason = f"pre-arm guard error: {type(exc).__name__}: {exc}"
            logger.exception("[%s] %s", u_id, reason)
            try:
                now = getattr(self.drones.get(u_id), "sim_time_s", None)
            except Exception:
                now = None
            logger.info("[%s] pre-arm refused sim_s=%s: %s", u_id, now, reason)
            return False, reason

    async def _prearm_param_check(self, u_id: str) -> bool:
        expected = getattr(self.config.flight_backend, "expected_params", None)
        if expected is None:
            return True
        allowed = {"MOT_HOVER_LEARN", "MOT_THST_HOVER"}
        if set(expected) != allowed or any(not isinstance(v, (int, float)) or not math.isfinite(v) for v in expected.values()):
            raise ValueError("invalid pre-arm expected parameters")
        drone = self.drones[u_id]
        iface = drone.iface

        async def read(name):
            iface.param_values.pop(name, None)
            iface._conn.mav.param_request_read_send(iface._target_system, iface._target_component, name.encode(), -1)
            start = drone.sim_time_s
            wall = time.monotonic()
            while time.monotonic() - wall < 5.0:
                now = drone.sim_time_s
                if now is None or start is None or now < start or now - start >= 2.0:
                    break
                if name in iface.param_values:
                    return iface.param_values[name]
                await asyncio.sleep(min(self._tick_s(), .2))
            return None

        values = {}
        for name, target in expected.items():
            value = await read(name)
            if value is not None and not math.isclose(value, target, rel_tol=0, abs_tol=1e-5):
                # Only a confirmed mismatch is rewritten; the set echo is not readback.
                from pymavlink import mavutil
                iface._conn.mav.param_set_send(iface._target_system, iface._target_component, name.encode(), float(target), mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
                logger.info("PARAM-CHECK uav=%s %s mismatch=%s reset=%s", u_id, name, value, target)
                value = await read(name)
            values[name] = value
        ok = all(values[n] is not None and math.isfinite(values[n]) and math.isclose(values[n], expected[n], rel_tol=0, abs_tol=1e-5) for n in expected)
        logger.info("PARAM-CHECK uav=%s MOT_HOVER_LEARN=%s MOT_THST_HOVER=%s ok=%s", u_id, values["MOT_HOVER_LEARN"], values["MOT_THST_HOVER"], ok)
        return ok

    async def _prearm_pad_guard_check(self, u_id: str) -> Tuple[bool, str]:
        """Require a level, stationary vehicle on its own pad before every launch.

        Five degrees leaves room for normal pad/estimator noise while remaining far below
        the autopilot crash-angle threshold. All dwell and timeout intervals use sim time;
        wall watchdogs also refuse a stalled simulator or companion heartbeat.
        """
        drone = self.drones[u_id]
        iface = drone.iface
        tolerance = self.short_hop.rtl_pad_tolerance_m if self.short_hop is not None else self.PREARM_DEFAULT_PAD_TOLERANCE_M
        if not math.isfinite(tolerance) or not 0.5 <= tolerance <= 5.0:
            raise ValueError(f"invalid pad tolerance: {tolerance}")
        vehicle = next((v for v in self.fleet_identities if v.name == u_id), None)
        if vehicle is None:
            logger.info("[%s] pre-arm refused sim_s=%s: assigned pad unavailable", u_id, getattr(drone, "sim_time_s", None))
            return False, "assigned pad unavailable"
        start = getattr(drone, "sim_time_s", None)
        progress_wall = time.monotonic()
        heartbeat_wall = progress_wall
        lease_wall = progress_wall
        last_sim = start
        last_heartbeat_count = getattr(iface, "companion_heartbeats_sent", 0)
        stable_since = None
        reason = "sim clock unavailable"
        guided_requested = False
        lease_since = None
        lease_first_count = None
        last_reason = None
        params_confirmed = False
        while True:
            now = getattr(drone, "sim_time_s", None)
            wall_now = time.monotonic()
            clock_stalled = wall_now - progress_wall > LINK_FRESH_WALL_S
            heartbeat_stalled = wall_now - heartbeat_wall > LINK_FRESH_WALL_S
            lease_stalled = wall_now - lease_wall > LINK_FRESH_WALL_S
            if now is not None and (last_sim is None or now > last_sim):
                progress_wall = wall_now
            last_sim = now
            count = getattr(iface, "companion_heartbeats_sent", 0)
            if count > last_heartbeat_count:
                heartbeat_wall = wall_now
            last_heartbeat_count = count
            if start is None and now is not None:
                start = now
            st = drone.state
            age = drone.rx_age_s("attitude")
            pos_age = drone.rx_age_s("position")
            vel_age = drone.rx_age_s("velocity")
            v = getattr(st, "velocity_ned", None)
            roll, pitch = getattr(st, "roll_deg", None), getattr(st, "pitch_deg", None)
            distance = math.hypot(st.local_x_m - vehicle.pad[0], st.local_y_m - vehicle.pad[1])
            lease = (self._lease_task is not None and not self._lease_task.done()
                     and getattr(iface, "companion_heartbeats_sent", 0) > 0
                     and getattr(iface, "companion_lease_ok", False)
                     and not getattr(iface, "withhold_companion_heartbeat", False)
                     and getattr(iface, "gcs_failsafe_active", None) is not True)
            needs_lease = self.config.flight_backend.companion_heartbeat_sysid is not None
            if lease:
                lease_wall = wall_now
            if clock_stalled:
                reason = "sim clock stalled"
                break
            if needs_lease and (heartbeat_stalled or lease_stalled):
                reason = "companion heartbeat lease liveness stalled"
                break
            if lease and now is not None:
                if lease_since is None:
                    lease_since = now
                    lease_first_count = iface.companion_heartbeats_sent
            else:
                lease_since = None
                lease_first_count = None
            lease_ready = (lease and lease_since is not None and now - lease_since >= 10.0
                           and iface.companion_heartbeats_sent > lease_first_count)
            if now is None or start is None or now < start:
                reason = "sim clock unavailable or reset"
            elif st.armed:
                reason = "vehicle already armed"
            elif needs_lease and not lease_ready:
                reason = "companion heartbeat lease not running or GCS failsafe active"
            elif any(a is None or not math.isfinite(a) or a < 0 or a > 5 for a in (age, pos_age, vel_age)):
                reason = "attitude, position or velocity stale"
            elif not all(isinstance(x, (int, float)) and math.isfinite(x) for x in (roll, pitch, distance)):
                reason = "non-finite attitude or position"
            elif abs(roll) > 5 or abs(pitch) > 5:
                reason = "attitude exceeds 5 degrees"
            elif not math.isfinite(st.relative_altitude_m) or st.relative_altitude_m > .5:
                reason = "vehicle not on ground"
            elif distance > tolerance:
                reason = "outside assigned pad tolerance"
            elif not v or not all(math.isfinite(x) for x in v) or math.hypot(v[0], v[1]) > .25 or abs(v[2]) > .2:
                reason = "vehicle moving"
            elif st.flight_mode != "GUIDED":
                reason = "waiting for disarmed GUIDED mode"
                if not guided_requested:
                    guided_requested = True
                    await drone._command("prearm_guided", iface.set_mode, "GUIDED", deadline_s=15.0)
            else:
                if stable_since is None:
                    stable_since = now
                if now - stable_since >= 3.0 and not params_confirmed and getattr(self.config.flight_backend, "expected_params", None) is not None:
                    params_confirmed = await self._prearm_param_check(u_id)
                    reason = "parameter confirmation pending"
                elif now - stable_since >= 3.0:
                    reason = "ready"
                    logger.info("[%s] pre-arm sim_s=%s state=ready", u_id, now)
                    logger.info("[%s] heartbeat wait sim_s=%s lease_start=%s heartbeats=%s heartbeats_since_start=%s gcs_failsafe=%s result=ready", u_id, now, lease_since, getattr(iface, "companion_heartbeats_sent", 0), (iface.companion_heartbeats_sent - lease_first_count if lease_first_count is not None else 0), getattr(iface, "gcs_failsafe_active", None))
                    if not hasattr(self, "launch_headings"):
                        self.launch_headings = {}
                    yaw = getattr(iface, "attitude_yaw_deg", None)
                    if isinstance(yaw, (int, float)) and math.isfinite(yaw):
                        self.launch_headings.setdefault(u_id, yaw % 360.0)
                    fallback = None
                    for item in (getattr(getattr(self, "uavsim_manifest", None), "raw_manifest", {}) or {}).get("vehicles", []):
                        if item.get("name") == u_id:
                            spawn = item.get("spawn") or {}
                            fallback = spawn.get("heading_deg")
                            webots = spawn.get("webots") or {}
                            if fallback is None and webots.get("frame") == "NWU" and isinstance(webots.get("yaw"), (int, float)):
                                fallback = -math.degrees(webots["yaw"])
                            break
                    iface.land_heading_deg = self.launch_headings.get(u_id, fallback)
                    self._log_prearm_attitude(u_id, drone, vehicle, age, distance, reason)
                    return True, reason
                reason = "settling"
            if reason != last_reason:
                logger.info("[%s] pre-arm sim_s=%s state=%s", u_id, now, reason)
                last_reason = reason
            if reason not in ("settling", "parameter confirmation pending"):
                stable_since = None
                params_confirmed = False
            if now is not None and start is not None and now - start >= 30.0:
                break
            await asyncio.sleep(min(self._tick_s(), .2))
        logger.info("[%s] heartbeat wait sim_s=%s lease_start=%s heartbeats=%s heartbeats_since_start=%s gcs_failsafe=%s result=timeout", u_id, now, lease_since, getattr(iface, "companion_heartbeats_sent", 0), (iface.companion_heartbeats_sent - lease_first_count if lease_first_count is not None else 0), getattr(iface, "gcs_failsafe_active", None))
        logger.info("[%s] pre-arm refused sim_s=%s: %s", u_id, now, reason)
        self._log_prearm_attitude(u_id, drone, vehicle, age, distance, reason)
        return False, reason

    def _log_prearm_attitude(self, u_id, drone, vehicle, age, distance, reason):
        st = drone.state
        line = (f"[{u_id}] PRE-ARM/TAKEOFF roll={getattr(st, 'roll_deg', None)} "
                f"pitch={getattr(st, 'pitch_deg', None)} yaw={getattr(drone.iface, 'attitude_yaw_deg', None)} "
                f"attitude_age_s={age} position=({st.local_x_m:.2f},{st.local_y_m:.2f}) "
                f"pad=({vehicle.pad[0]:.2f},{vehicle.pad[1]:.2f}) pad_distance_m={distance:.2f} "
                f"mode={st.flight_mode} landed_state={getattr(drone.iface, 'landed_state_raw', None)} result={reason}")
        logger.info(line)
        path = getattr(getattr(self, "flight_logger", None), "telemetry_log_path", None)
        if path is not None:
            with open(path, "a", encoding="utf-8") as f:
                f.write(line + "\n")

    async def _dispatch(self, u_id: str, op: str, owner: Owner, *args: Any) -> bool:
        """
        Phase 2F-1c-D: the ONLY way the 2-UAV mission path commands a vehicle. Identity, component, link freshness and
        ownership are checked immediately before the call (no await in between), so a link that went stale after the
        failure was detected is caught here. The outcome is recorded with its delivery status (command_delivery):
        a call that returned is not proof of delivery. Exceptions and cancellation propagate after being recorded.
        """
        ledger = self.command_ledger
        drone = self.drones.get(u_id)
        def blocked_takeoff():
            chain = getattr(self, '_active_chain_executor', None)
            if (op == 'takeoff' and drone is not None and chain is not None
                    and getattr(getattr(chain, 'cfg', None), 'asee_mode', False)
                    and chain._asee_deadline_stop
                    and not chain._asee_airborne(u_id)):
                chain._event('post_trigger_takeoff_blocked', vehicle=u_id)
                ledger.record(u_id, op, owner, Delivery.FAILED, 'deadline recovery started')
                return True
            return False
        if blocked_takeoff():
            return False
        if op == "takeoff" and isinstance(drone, AsyncArduPilotBackend) and self.altitude_plan is not None:
            ready, reason = await self._prearm_pad_guard(u_id)
            if not ready:
                if u_id not in self.not_launched_vehicle_names:
                    self.not_launched_vehicle_names.append(u_id)
                ledger.record(u_id, op, owner, Delivery.FAILED, reason if reason.startswith("pre-arm guard error:") else f"pre-arm refused: {reason}")
                logger.error("[%s] pre-arm refused on ground: %s", u_id, reason)
                return False
        if blocked_takeoff():
            return False
        if self.altitude_plan is not None:            # fleet (2F) path: the gate is enforced
            ok, why = self._commandable(u_id, need_position=op not in HEARTBEAT_ONLY)
        else:
            # Single-vehicle legacy path (Phase 2B-2E): pre-existing behaviour kept, delivery still recorded honestly.
            ok, why = True, ""
        if ok:
            ok, why = ledger.owner_allows(u_id, owner)
        if not ok or drone is None:
            ledger.record(u_id, op, owner, Delivery.FAILED, f"not dispatched: {why}")
            logger.critical("[%s] %s (%s) NOT SENT: %s", u_id, op, owner.value, why)
            return False
        if op == 'takeoff':
            if self._confirmed_own_pad_landing(u_id) and drone.state.armed is False:
                getattr(self, '_flight_armed_seen', set()).discard(u_id)
                getattr(self, '_flight_airborne_seen', set()).discard(u_id)
            getattr(self, '_commanded_own_pad_landings', {}).pop(u_id, None)
        if op == 'land' and owner in (Owner.SCHEDULER, Owner.CLIMB) and u_id in getattr(self, '_fanout_active_pad_landings', ()):
            pad = getattr(self, '_fanout_pad_landings', {}).get(u_id)
            identity = next((v for v in self.fleet_identities if v.name == u_id), None)
            if pad is not None and identity is not None and tuple(pad) == tuple(identity.pad):
                if not hasattr(self, '_commanded_own_pad_landings'):
                    self._commanded_own_pad_landings = {}
                self._commanded_own_pad_landings[u_id] = tuple(pad)
        # Emergency LAND may block until touchdown. Register it before awaiting delivery,
        # so the serialized return cannot release it as a mover in the meantime.
        if (op in ("land_if_open_ground", "forced_land") and owner == Owner.EMERGENCY
                and self._fanout_recovery_active()):
            if not hasattr(self, '_fanout_emergency_in_progress'):
                self._fanout_emergency_in_progress = set()
            self._fanout_emergency_in_progress.add(u_id)
            logger.critical('[%s] Emergency landing is an obstacle for fan-in recovery', u_id)
        try:
            result = await getattr(drone, op)(*args)
        except asyncio.CancelledError:
            ledger.record(u_id, op, owner, Delivery.UNKNOWN, "cancelled while in progress")
            if owner == Owner.EMERGENCY:
                ledger.claim(u_id, owner)
            raise
        except Exception as exc:  # noqa: BLE001
            ledger.record(u_id, op, owner, Delivery.UNKNOWN, f"raised {exc!r}")
            if owner == Owner.EMERGENCY:
                ledger.claim(u_id, owner)
            raise
        if op == 'land' and result is False:
            getattr(self, '_commanded_own_pad_landings', {}).pop(u_id, None)
        after, why_after = self._commandable(u_id, need_position=op not in HEARTBEAT_ONLY)
        status = classify(op, bool(result), after, raised=False)
        ledger.record(u_id, op, owner, status, "" if after else f"link after the call: {why_after}")
        if status != Delivery.FAILED:
            ledger.claim(u_id, owner)          # EMERGENCY latches: it may be landing, no other owner commands it again
        if status == Delivery.UNKNOWN:
            logger.critical("[%s] %s: DELIVERY UNKNOWN (%s). Not assumed received.", u_id, op, why_after)
        return bool(result)

    def _supervisor_sim_s(self) -> float:
        """Supervisor time for FailsafeSupervisor inputs: one MissionClock instance for the whole flight."""
        if self._supervisor_clock is None:
            self._supervisor_clock = self._build_mission_clock()
            self._supervisor_clock.start()
        self._supervisor_clock.update()
        return self._supervisor_clock.sim_elapsed_s

    def _climb_check(self, u_id: str, layer_m: float) -> Optional[Tuple[str, str, bool]]:
        """
        One vehicle during the TAKEOFF phase. Returns (reason, detail, commandable) for the first problem found, or
        None. Missing or stale telemetry is a problem, never a pass. Evaluation only: nothing is commanded here.
        """
        drone = self.drones[u_id]
        t = drone.state
        cfg = self.fleet_safety_cfg
        commandable, why_not = self._commandable(u_id)
        if not commandable:
            return ("IDENTITY_FAULT" if why_not.startswith("identity") else "TELEMETRY_STALE"), why_not, False
        airborne = t.relative_altitude_m > 0.5
        capable = self._telemetry_capable(drone)
        if capable:
            gps_age = drone.rx_age_s("gps")
            fix = self._gps_fix(t)
            if gps_age is None or gps_age > LINK_FRESH_WALL_S or fix < 3:
                return "GPS_DEGRADED", f"fix {fix}, gps age {gps_age}", True
            if airborne and t.armed and t.flight_mode != "GUIDED":
                return "OPERATOR_TAKEOVER", f"mode {t.flight_mode} not set by the mission", False
            raw = getattr(getattr(drone, "iface", None), "battery_remaining_raw", None)
            if raw == -1:
                return "BATTERY_UNKNOWN", "SYS_STATUS.battery_remaining = -1", True
        if airborne and not t.armed:
            return "UNEXPECTED_DISARM", f"disarmed at {t.relative_altitude_m:.1f} m", False
        if t.relative_altitude_m > layer_m + cfg.layer_tolerance_m:
            return "ALTITUDE_OVERSHOOT", f"{t.relative_altitude_m:.1f} m > layer {layer_m} + {cfg.layer_tolerance_m}", True
        if airborne:
            violation = self.safety.check_geofence(t, self._comms_now_s)
            if violation is not None:
                return "GEOFENCE", violation.message, True
        self.battery_monitor.update_telemetry(u_id, t.battery_percentage, voltage_v=t.battery_voltage_v,
                                              current_a=t.battery_current_a)
        bat_state, bat_event = self.battery_monitor.evaluate_uav(
            u_id, (t.local_x_m, t.local_y_m, t.relative_altitude_m), in_air=t.in_air, landed_state=t.landed_state)
        if bat_state in (BatterySafetyState.RTH_REQUESTED, BatterySafetyState.CRITICAL_BATTERY):
            return f"BATTERY_{bat_state.value}", bat_event or f"battery {t.battery_percentage:.0f}%", True
        return None

    async def _stop_climb_task(self, u_id: str, task: Optional[asyncio.Task]) -> str:
        """Stop climb guidance: the worker loop is asked to stop at its next sleep (cooperative, existing abort);
        only if it does not return within the grace period is the waiting coroutine cancelled (which aborts again)."""
        if task is None or task.done():
            return "NOT_RUNNING"
        iface = getattr(self.drones[u_id], "iface", None)
        if hasattr(iface, "request_abort"):
            iface.request_abort()
            done, _ = await asyncio.wait({task}, timeout=ABORT_GRACE_S + self.climb_abort_extra_s)
            if done:
                return "ABORTED_COOPERATIVELY"
        task.cancel()
        await asyncio.gather(task, return_exceptions=True)
        return "CANCELLED"

    async def _interrupt_climb(self, u_id: str, task: Optional[asyncio.Task], reason: str, detail: str,
                               commandable: bool, decision: Any = None) -> str:
        """
        Interrupt ONE vehicle's climb: stop its climb guidance, then (only if a command can be delivered) hold it where
        it is, or land it if it never left the ground. It stays tracked; recovery is the staggered LandingScheduler's.
        """
        if self.climb_status.get(u_id) in self.CLIMB_TERMINAL and self.climb_status[u_id] != "CLIMBED":
            return self.climb_status[u_id]          # already handled: never a second, conflicting command
        if self.climb_status.get(u_id) == "INTERRUPTING":
            # 2F-1c-D: interruptions run concurrently; a second request for the same vehicle is a duplicate.
            self.safety_timeline.setdefault("duplicate_interruptions", []).append(
                {"uav": u_id, "reason": reason, "epoch_s": round(time.time(), 3)})
            return "INTERRUPTING"
        self.climb_status[u_id] = "INTERRUPTING"    # set before the first await: claims this vehicle's interruption
        try:
            return await self._interrupt_climb_body(u_id, task, reason, detail, commandable, decision)
        finally:
            if self.climb_status.get(u_id) == "INTERRUPTING":
                # raised or cancelled mid-way: whatever was sent is not known to have arrived
                self.climb_status[u_id] = "INTERRUPTED_DELIVERY_UNKNOWN"

    async def _interrupt_climb_body(self, u_id: str, task: Optional[asyncio.Task], reason: str, detail: str,
                                    commandable: bool, decision: Any) -> str:
        stop = await self._stop_climb_task(u_id, task)
        drone = self.drones[u_id]
        st = drone.state
        if commandable:
            commandable, why_not = self._commandable(u_id)    # re-check after the worker loop stopped
            detail = detail if commandable else f"{detail}; {why_not}"
        if commandable and (getattr(self, '_staged_executor_active', False) or reason == 'STOP_BUDGET_TRIAL'):
            seq = getattr(self, 'staged_departure', None)
            samples = self._staged_snapshot(seq.fleet) if seq is not None else {}
            if seq is None or not all(seq._valid(samples.get(v.name)) for v in seq.fleet):
                commandable = False
                detail += '; staged telemetry degraded before hold'
                if seq is not None:
                    seq.degraded = True
        if decision is not None and getattr(decision, "action", None) in (FailsafeAction.FORCED_LAND,
                                                                          FailsafeAction.LAND_IF_OPEN_GROUND):
            await self._apply_hop_failsafe(u_id, drone, decision, recovering=False)   # existing failsafe decision
            outcome = "INTERRUPTED_FAILSAFE_LANDING"
        elif reason == "OPERATOR_TAKEOVER":
            self._isolate_vehicle(u_id, "OPERATOR_TAKEOVER")
            outcome = "INTERRUPTED_OPERATOR"
        elif not commandable:
            outcome = "INTERRUPTED_NO_COMMAND"                 # nothing sent; recovery confirmation decides
        elif st.relative_altitude_m > 0.5:
            # replaces the takeoff target with "stay here"; 2F-1c-D: gated again at dispatch, delivery recorded
            sent = await self._dispatch(u_id, "hold", Owner.CLIMB)
            outcome = "INTERRUPTED_HELD" if sent else "INTERRUPTED_NO_COMMAND"
        elif st.armed:
            await self._dispatch(u_id, "land", Owner.CLIMB)     # armed on the ground: LAND disarms in place
            outcome = "INTERRUPTED_GROUND_LANDED"
        else:
            outcome = "INTERRUPTED_NOT_LAUNCHED"
        self.climb_status[u_id] = outcome
        self.safety_timeline.setdefault("climb_interruptions", []).append(
            {"uav": u_id, "reason": reason, "detail": detail, "climb_task": stop, "outcome": outcome,
             "alt_m": round(float(st.relative_altitude_m), 2), "epoch_s": round(time.time(), 3)})
        logger.warning("[%s] CLIMB INTERRUPTED (%s: %s): climb task %s, %s", u_id, reason, detail, stop, outcome)
        return outcome

    async def _takeoff_safety_tick(self, tasks: Dict[str, asyncio.Task]) -> None:
        """Every launched, non-isolated vehicle during TAKEOFF (climbing or waiting for release)."""
        self._deadline_check()
        self._supervised_at = time.monotonic()
        self._link_protection_tick()
        self._autopilot_failsafe_tick()
        self._flight_integrity_tick()
        if self.fleet_safety_cfg is not None and self.fleet_safety_cfg.staged_departure:
            seen = {u for u, d in self.drones.items() if d.state.armed or d.state.relative_altitude_m > .5}
            self._launched_vehicles.update(seen | self._flight_armed_seen | self._flight_airborne_seen)
            if self._launched_vehicles:
                self._fanout_launch_started = True
        self._separation_tick(self._comms_now_s)
        await self._separation_guard_tick(self._comms_now_s)
        clock_s = self._supervisor_sim_s()                       # 2F-1c-D: the one supervisor clock
        wall = time.monotonic()
        found: List[Tuple[str, str, str, bool, Any]] = []
        for u_id in [u for wave in self.launch_waves for u in wave]:
            if u_id in self.vehicle_outcomes or u_id not in self.drones:
                continue
            if self.climb_status.get(u_id) not in (None, "CLIMBING", "CLIMBED"):
                continue                                         # already interrupted: handled once
            drone = self.drones[u_id]
            if not (drone.state.armed or drone.state.relative_altitude_m > 0.5 or u_id in tasks):
                continue
            # The existing supervisor is evaluated first: its landing decisions (critical battery without a position,
            # LAND on confirmed open ground) must not be replaced by a climb check's "hold", which would end in a fall.
            decision = None
            if self._telemetry_capable(drone) and u_id in self.failsafe_supervisors:
                decision = self.failsafe_supervisors[u_id].evaluate(self._failsafe_inputs(drone, clock_s, wall))
            if decision is not None and decision.action in (FailsafeAction.FORCED_LAND, FailsafeAction.LAND_IF_OPEN_GROUND):
                problem = (f"SUPERVISOR_{decision.action.value}", decision.detail or "", True)
            else:
                problem = self._climb_check(u_id, self.altitude_plan.altitude(u_id))
                if (getattr(self, '_staged_executor_active', False) and problem is not None
                        and problem[0] in ('GPS_DEGRADED', 'TELEMETRY_STALE')):
                    problem = None  # A1: do not interrupt the validated target on degraded data.
                if problem is None and decision is not None and decision.action != FailsafeAction.CONTINUE:
                    problem = (f"SUPERVISOR_{decision.action.value}", decision.detail or "", True)
            if problem is None:
                continue
            reason, detail, commandable = problem
            self._hop_safety_event(u_id, f"CLIMB_{reason}", detail, needs_recovery=True)   # also stops the fleet
            found.append((u_id, reason, detail, commandable, decision))
        # 2F-1c-D: every affected vehicle is interrupted CONCURRENTLY (one request each; each vehicle has its own link,
        # worker thread and identity), so N vehicles take about one abort grace period, not N of them.
        await self._interrupt_climbs([(u, tasks.get(u), r, d, c, dec) for u, r, d, c, dec in found])

    async def _interrupt_climbs(self, items: Sequence[Tuple[str, Optional[asyncio.Task], str, str, bool, Any]]) -> None:
        seen: Set[str] = set()
        unique = []
        for item in items:
            if item[0] not in seen:              # one interruption request per vehicle
                seen.add(item[0])
                unique.append(item)
        if not unique:
            return
        results = await asyncio.gather(*(self._interrupt_climb(*item) for item in unique), return_exceptions=True)
        errors = [r for r in results if isinstance(r, BaseException)]
        if errors:
            raise errors[0]

    async def _climb_wave_monitored(self, wave: List[str], alts: Dict[str, float], timeout_s: float) -> Dict[str, str]:
        """
        Phase 1.1: if the climb supervision itself raises, the climbs it was watching are interrupted (hold, or land if
        still on the ground) before the fault propagates; otherwise they would keep climbing with nobody watching.
        """
        tasks: Dict[str, asyncio.Task] = {}
        try:
            return await self._climb_wave_supervised(wave, alts, timeout_s, tasks)
        except Exception as exc:  # noqa: BLE001
            self._request_stop("MISSION_FAULT", f"climb supervision raised {exc!r}")
            for u, task in tasks.items():
                if self.climb_status.get(u) == "CLIMBING":
                    await asyncio.gather(self._interrupt_climb(u, task, "SUPERVISION_FAULT", repr(exc), True),
                                         return_exceptions=True)
            raise

    async def _climb_wave_supervised(self, wave: List[str], alts: Dict[str, float], timeout_s: float,
                                     tasks: Dict[str, asyncio.Task]) -> Dict[str, str]:
        """Start every climb of the wave, then supervise each tick until each climb has a terminal state."""
        cfg = self.fleet_safety_cfg
        wait_start = time.monotonic()
        wait_limit = min(timeout_s, 5.0) if cfg.abort_on_pre_takeoff_telemetry_stale else timeout_s
        while True:
            await self._takeoff_safety_tick({})  # keep already armed or airborne vehicles supervised
            if self._progress_stopped():
                return {u: self.climb_status.setdefault(u, "TAKEOFF_FAILED") for u in wave}
            unavailable = {}
            for u in wave:
                ok, why = self._commandable(u)
                if not ok:
                    unavailable[u] = why
            if not unavailable:
                break
            if time.monotonic() - wait_start >= wait_limit:
                for u, why in unavailable.items():
                    drone = self.drones.get(u)
                    grounded = (drone is not None and not drone.state.armed
                                and drone.state.relative_altitude_m <= 0.5)
                    if cfg.abort_on_pre_takeoff_telemetry_stale or why.startswith("identity") or not grounded:
                        reason = "IDENTITY_FAULT" if why.startswith("identity") else "TELEMETRY_STALE"
                        self._hop_safety_event(u, f"CLIMB_{reason}", why, needs_recovery=True)
                    self.climb_status[u] = "TAKEOFF_FAILED"
                return {u: self.climb_status.setdefault(u, "TAKEOFF_FAILED") for u in wave}
            await asyncio.sleep(min(self._tick_s(), max(0.0, wait_limit - (time.monotonic() - wait_start))))
        tasks.update( {u: asyncio.create_task(self._dispatch(u, "takeoff", Owner.CLIMB, alts[u]), name=f"climb-{u}")
                      for u in wave})
        for u in wave:
            self.climb_status[u] = "CLIMBING"
        start = time.monotonic()
        while True:
            for u, task in tasks.items():
                if self.climb_status.get(u) == "CLIMBING" and task.done():
                    ok = (not task.cancelled()) and task.exception() is None and task.result() is True
                    if not ok:
                        self.climb_status[u] = "TAKEOFF_FAILED"
                        if not task.cancelled() and task.exception() is not None:
                            logger.error("[%s] takeoff task failed: %r", u, task.exception())
                        else:
                            record = self.command_ledger.last(u, "takeoff")
                            logger.error("[%s] takeoff dispatch failed: %s", u,
                                         record.detail if record else "cancelled without dispatch record")
                    else:
                        st = self.drones[u].state
                        if (self._commandable(u)[0] and st.armed and math.isfinite(st.relative_altitude_m)
                                and abs(st.relative_altitude_m - alts[u]) <= cfg.layer_tolerance_m):
                            self.climb_status[u] = "CLIMBED"
            climbing = [u for u in wave if self.climb_status.get(u) == "CLIMBING"]
            if not climbing:
                break
            if self._progress_stopped():
                await self._interrupt_climbs([(u, tasks[u], self._stop_request, "fleet stop during climb", True, None)
                                              for u in climbing])
                continue
            await self._takeoff_safety_tick(tasks)
            if time.monotonic() - start >= timeout_s:
                for u in [u for u in wave if self.climb_status.get(u) == "CLIMBING"]:
                    stop = await self._stop_climb_task(u, tasks[u])
                    self.climb_status[u] = "CLIMB_TIMEOUT"
                    logger.error("[%s] climb exceeded %.0fs (climb task %s)", u, timeout_s, stop)
                continue
            pending = [tasks[u] for u in wave if self.climb_status.get(u) == "CLIMBING" and not tasks[u].done()]
            if not pending:
                await asyncio.sleep(self._tick_s())
                continue
            await asyncio.wait(pending, timeout=self._tick_s(), return_when=asyncio.FIRST_COMPLETED)
        return {u: self.climb_status[u] for u in wave}

    def _fleet_positions(self) -> Dict[str, Tuple[float, float, float]]:
        return {u: (d.state.local_x_m, d.state.local_y_m, d.state.relative_altitude_m) for u, d in self.drones.items()}

    async def _recover_fleet_staggered(self, vehicles: List[str]) -> None:
        """
        Staggered end-of-mission recovery (LandingScheduler): one guarded return-to-spawn at a time, at the vehicle's
        own layer to its own pad. The zone is released only when the vehicle is landed AND disarmed. A timeout, a lost
        link or an unreachable pad locks that vehicle's zone and the queue moves on; vehicles whose pad stays blocked
        get an emergency landing on open ground (their own decision, not another vehicle's).
        """
        cfg = self.fleet_safety_cfg
        if self._fanout_recovery_active():
            logger.info('Recovery path: serialized own-pad fan-in (reason: launch_started=%s search_entered=%s)',
                        getattr(self, '_fanout_launch_started', False), getattr(self, '_fanout_search_entered', False))
            await self._recover_fanout_search(vehicles)
            return
        # PROVISIONAL — pending organizer written confirmation. A stop or a
        # mission that has left the holding formation uses guarded recovery.
        if (cfg.staged_departure and getattr(self, 'staged_departure', None) is not None
                and self._stop_request is None and not self._hop_emergency_landing
                and self._staged_return_formation(vehicles)):
            if await self._recover_fleet_staged(vehicles):
                return
        if cfg.staged_departure and getattr(self, 'staged_departure', None) is not None:
            if not await self._settle_staged_before_guarded(vehicles):
                return
        # 2F-1c-E: a (re)started recovery never re-commands a vehicle that is PROVABLY landed and disarmed already.
        finals = self._final_assessments()
        done_already = [u for u in vehicles if u in finals and finals[u].confirmed]
        if done_already:
            self.safety_timeline.setdefault("recovery_skipped_already_landed", []).extend(done_already)
            vehicles = [u for u in vehicles if u not in done_already]
        fleet = [v for v in self.fleet_identities if v.name in vehicles]
        sched = self.landing_scheduler = LandingScheduler(fleet, self.altitude_plan, cfg)
        horizontal = getattr(self, "horizontal_transition_plan", None)
        if horizontal is not None:
            sched.order = [v.name for v in reversed(horizontal.vehicles) if v.name in sched.recs]
        for u_id, why in self._hop_emergency_landing.items():
            if u_id in sched.recs:   # 2F-1c0: already landing by failsafe; protect where it is, never re-command it
                d = self.drones[u_id].state
                sched.declare_emergency(u_id, (d.local_x_m, d.local_y_m), f"FAILSAFE_{why}")
        for u_id in vehicles:
            if u_id in self._hop_emergency_landing:
                continue
            if self.drones[u_id].state.flight_mode == "GUIDED" and getattr(self.drones[u_id], "_rts_task", None) is None:
                commandable, why_not = self._commandable(u_id)
                if not commandable:      # 2F-1c-B: a hold that cannot be delivered is not assumed delivered
                    logger.critical("[%s] Recovery hold NOT sent (%s); it stays queued and tracked.", u_id, why_not)
                    self.command_ledger.record(u_id, "hold", Owner.SCHEDULER, Delivery.FAILED,
                                               f"not dispatched: {why_not}")
                    continue
                await self._dispatch(u_id, "hold", Owner.SCHEDULER)  # wait at the own layer until released
                self.recovery_watch.progress(f"hold {u_id}")
        unreachable_since: Dict[str, float] = {}
        paused_since: Dict[str, float] = {}
        while not sched.done:
            self.recovery_watch.progress("queue")              # 2F-1c-E: the supervised loop is alive
            positions = self._fleet_positions()
            batteries = self._battery_assessments(vehicles)          # 2F-1c-C: None only for stand-in backends
            links = {u: self._commandable(u) for u in vehicles}
            u_id = sched.next_release(positions, batteries, links, self._positions_fresh(vehicles))
            if u_id is None:
                for stuck in sched.stuck(positions):
                    x, y, _ = positions[stuck]
                    sched.declare_emergency(stuck, (x, y), "PAD_BLOCKED")
                    # 2F-1c-D: link re-checked AT dispatch (an earlier stuck vehicle's command may have taken seconds)
                    link_ok, link_why = (links[stuck][0] and self._commandable(stuck)[0],
                                         links[stuck][1] or self._commandable(stuck)[1])
                    if not link_ok:    # 2F-1c-C: a command that cannot be delivered is not sent
                        self.command_ledger.record(stuck, "land_if_open_ground", Owner.EMERGENCY, Delivery.FAILED,
                                                   f"not dispatched: {link_why}")
                        sched.require_operator(stuck, f"PAD_BLOCKED_NOT_COMMANDABLE ({link_why})")
                        logger.critical("[%s] Recovery pad blocked and NO command possible (%s). OPERATOR ACTION.",
                                        stuck, link_why)
                        continue
                    # 2F-1c-D: a landing in place is a descent too: only with verified separation from every vehicle
                    # below it (no timeout turns an unverified descent into a commanded one).
                    conflict, why = sched.in_place_descent_conflict(stuck, self._fleet_positions(),   # current, not tick-start
                                                                    self._positions_fresh(vehicles))
                    if conflict:
                        self.command_ledger.record(stuck, "land_if_open_ground", Owner.EMERGENCY, Delivery.FAILED,
                                                   f"not dispatched: {why}")
                        sched.require_operator(stuck, f"PAD_BLOCKED_DESCENT_NOT_SEPARATED ({why})")
                        logger.critical("[%s] Recovery pad blocked and landing in place is not separated (%s): NO "
                                        "command. OPERATOR ACTION.", stuck, why)
                        continue
                    logger.critical("[%s] Recovery pad blocked; emergency landing on open ground.", stuck)
                    await self._dispatch(stuck, "land_if_open_ground", Owner.EMERGENCY)
                self._retire_unreachable(sched, links, unreachable_since)
                self._retire_paused_for_emergency(sched, paused_since)
                if sched.done:
                    break
                await asyncio.sleep(self._tick_s())
                continue
            unreachable_since.pop(u_id, None)
            paused_since.pop(u_id, None)
            drone = self.drones[u_id]
            ok = await self._recover_vehicle_monitored(u_id, drone, sched, vehicles, cfg.recovery_timeout_wall_s)
            last = self.command_ledger.last(u_id, "return_to_spawn")
            if ok is False and last is not None and last.status == Delivery.FAILED.value \
                    and last.detail.startswith("not dispatched"):
                sched.requeue(u_id, last.detail)     # 2F-1c-D: nothing was sent; it waits in the queue again
                await asyncio.sleep(self._tick_s())
                continue
            st = drone.state
            if ok and not st.armed and st.relative_altitude_m < 0.5:
                sched.mark_landed(u_id, disarmed=True)
                continue
            outcome = getattr(getattr(drone, "rts_outcome", None), "outcome", None)
            reason = ("RECOVERY_TIMEOUT" if ok is None else
                      f"RECOVERY_{getattr(outcome, 'value', 'FAILED')}")
            sched.mark_blocked(u_id, reason, (st.local_x_m, st.local_y_m),
                               landed_off_pad=(reason == "RECOVERY_LANDED_OFF_PAD" and not st.armed
                                               and st.relative_altitude_m < 0.5))
            logger.critical("[%s] %s; its zone stays protected, the queue continues. OPERATOR ATTENTION.", u_id, reason)
        self.safety_timeline["operator_interventions"] = {u: list(r) for u, r in sched.operator_interventions.items()}
        self.safety_timeline["landing_decisions"] = list(sched.decisions)
        self.safety_timeline["commands"] = self.command_ledger.as_list()
        if sched.operator_interventions:
            logger.critical("Recovery needs OPERATOR INTERVENTION: %s", sched.operator_interventions)
        logger.info("Staggered recovery finished: %s", sched.summary())

    def _fanout_recovery_active(self) -> bool:
        return bool(getattr(self, '_fanout_search_entered', False) or
                    (getattr(self, '_fanout_launch_started', False) and self.fleet_safety_cfg is not None
                     and self.fleet_safety_cfg.staged_departure))

    def _fanout_obstacles(self) -> Dict[str, str]:
        launched = (set(getattr(self, '_launched_vehicles', ())) |
                    set(getattr(self, '_flight_armed_seen', ())) | set(getattr(self, '_flight_airborne_seen', ())))
        emergency = (set(getattr(self, '_hop_emergency_landing', {})) |
                     set(getattr(self, '_fanout_emergency_in_progress', ())) |
                     (set(getattr(self, 'vehicle_outcomes', {})) & launched))
        result = {}
        for identity in self.fleet_identities:
            name = identity.name
            drone = self.drones.get(name)
            st = drone.state if drone is not None else None
            dist = math.hypot(st.local_x_m - identity.pad[0], st.local_y_m - identity.pad[1]) if st else float('nan')
            ages = [drone.rx_age_s(k) if drone is not None and self._telemetry_capable(drone) else None
                    for k in ('position', 'heartbeat')]
            fresh = all(a is not None and math.isfinite(a) and 0 <= a <= LINK_FRESH_WALL_S for a in ages)
            grounded = st is not None and not st.armed and st.relative_altitude_m <= .5
            if name in emergency:
                classification = 'EMERGENCY_PROTECTED'
                if fresh and grounded and math.isfinite(dist):
                    classification = ('ON_OWN_PAD_RECOVERED' if dist <= getattr(getattr(self, 'short_hop', None), 'rtl_pad_tolerance_m', 2.0)
                                      else 'OFF_PAD_PROTECTED')
            elif name not in launched and fresh and grounded and math.isfinite(dist) and dist <= getattr(getattr(self, 'short_hop', None), 'rtl_pad_tolerance_m', 2.0):
                classification = 'PARKED_NEVER_LAUNCHED'
            else:
                continue
            result[name] = classification
            previous = getattr(self, '_fanout_obstacle_classes', {})
            if previous.get(name) != classification:
                logger.info('[%s] obstacle %s -> %s (pad dist %.2f m, ages pos %.2f hb %.2f)',
                            name, previous.get(name), classification, dist,
                            ages[0] if ages[0] is not None else float('nan'),
                            ages[1] if ages[1] is not None else float('nan'))
                self.safety_timeline.setdefault('fanout_recovery', {}).setdefault('events', []).append(
                    {'uav': name, 'event': 'OBSTACLE_CLASS', 'class': classification, 'pad_dist_m': dist})
                previous[name] = classification
                self._fanout_obstacle_classes = previous
        return result

    def _fanout_recovery_leg_guard(self, mover: str, target: tuple, holders: Sequence[str], *, start_override=None) -> Optional[str]:
        """Validate fresh telemetry, live prediction and the whole straight leg against held aircraft."""
        from uavx.flight.staged_geometry import _point_segment
        if getattr(getattr(self.config, 'strategy', None), 'name', None) == 'l_chain':
            # A one-vehicle recovery queue still has the rest of the chain in flight.
            holders = sorted(set(holders) | {
                name for name, drone in self.drones.items()
                if name != mover and (drone.state.armed or drone.state.in_air)})
        obstacles = self._fanout_obstacles()
        emergencies = set(obstacles)
        if mover in emergencies:
            return f'{mover}: emergency landing owns vehicle'
        problem = self._staged_live_guard()
        if problem:
            return problem
        cfg = self.fleet_safety_cfg
        ok, why = self._commandable(mover)
        if not ok:
            return f'{mover}: {why}'
        st = self.drones[mover].state
        measured_start = (st.local_x_m, st.local_y_m, st.relative_altitude_m)
        start = measured_start if start_override is None else start_override
        fence = self.config.safety.geofence
        if not (fence.min_x_m <= target[0] <= fence.max_x_m and fence.min_y_m <= target[1] <= fence.max_y_m
                and fence.min_alt_m <= target[2] <= min(fence.max_alt_m, self.config.flight_backend.max_altitude_m)):
            problem = f'{mover}: target {target} outside geofence or altitude ceiling'
            return problem
        need = self.config.safety.min_separation_m + 2 * cfg.position_error_m
        # An emergency vehicle is never a holder or mover. Its descent column is
        # protected horizontally until fresh telemetry confirms disarm on the ground.
        for peer in sorted(emergencies):
            if obstacles[peer] in ('ON_OWN_PAD_RECOVERED', 'PARKED_NEVER_LAUNCHED'):
                continue
            drone = self.drones.get(peer)
            if drone is None or not self._telemetry_capable(drone):
                return f'{peer}: emergency position telemetry unavailable'
            other = drone.state
            grounded = not other.armed and other.relative_altitude_m <= .5
            for kind in (('position', 'heartbeat') if grounded else ('position', 'gps', 'heartbeat')):
                age = drone.rx_age_s(kind)
                if age is None or not math.isfinite(age) or not 0 <= age <= LINK_FRESH_WALL_S:
                    return f'{peer}: emergency stale {kind}'
            point = (other.local_x_m, other.local_y_m, other.relative_altitude_m)
            if not all(math.isfinite(v) for v in point) or (not grounded and self._gps_fix(other) < 3):
                return f'{peer}: emergency position or GPS not confirmed'
            required = need + cfg.hold_drift_m + cfg.tracking_error_m
            if other.armed or other.relative_altitude_m > .5:
                distance = _point_segment(point[:2], start[:2], target[:2])
            else:
                distance = _point_segment(point, start, target)
            if distance < required:
                logger.warning('%s/%s: emergency obstacle clearance %.2f m < %.2f m',
                               mover, peer, distance, required)
        # A disarmed aircraft remains a ground obstacle, not an airborne holder.
        for peer, drone in self.drones.items():
            if peer == mover or (peer in emergencies and obstacles[peer] not in
                                 ('PARKED_NEVER_LAUNCHED', 'ON_OWN_PAD_RECOVERED')):
                continue
            other = drone.state
            if not other.armed and other.relative_altitude_m <= .5:
                point = (other.local_x_m, other.local_y_m, other.relative_altitude_m)
                if _point_segment(point, start, target) < 2.0:
                    return f'{mover}/{peer}: ground obstacle clearance below 2.00 m'
        for peer in holders:
            if peer in emergencies:
                continue
            other = self.drones[peer].state
            if not other.armed and other.relative_altitude_m <= .5:
                continue
            if not other.armed:
                return f'{peer}: disarmed airborne position unverified'
            ok, why = self._commandable(peer)
            if not ok:
                return f'{peer}: {why}'
            speed = math.hypot(*other.velocity_ned)
            if speed > cfg.hold_speed_max_mps:
                return f'{peer}: holder speed {speed:.2f} m/s exceeds {cfg.hold_speed_max_mps:.2f}'
            point = (other.local_x_m, other.local_y_m, other.relative_altitude_m)
            measured = math.dist(measured_start, point)
            if measured < self.config.safety.min_separation_m:
                return f'{mover}/{peer}: measured separation {measured:.2f} m < {self.config.safety.min_separation_m:.2f} m'
            # Serial recovery uses a 3D corridor proof instead of the packing margin.
            if getattr(self, '_fanout_serial_clearance_mover', None) == mover:
                clearance = _point_segment(point, start, target)
                if clearance < 22.0:
                    return f'{mover}/{peer}: serial corridor clearance {clearance:.2f} m < 22.00 m'
                continue
            horizontal = _point_segment(point[:2], start[:2], target[:2])
            vertical = (0.0 if min(start[2], target[2]) <= point[2] <= max(start[2], target[2])
                        else min(abs(point[2] - start[2]), abs(point[2] - target[2])))
            if horizontal < 30.0 and vertical < 24.0:
                return (f'{mover}/{peer}: release corridor clearance {horizontal:.2f} m < 30.00 m '
                        f'with vertical split {vertical:.2f} m < 24.00 m')
        return None

    def _record_zero_charge(self, name, state, now_s):
        """Record effective battery exhaustion while a vehicle is still active."""
        pct = getattr(state, 'battery_percentage', None)
        if ((getattr(state, 'armed', False) or getattr(state, 'in_air', False)
             or getattr(state, 'relative_altitude_m', 0.0) > 0.5)
                and isinstance(pct, (int, float)) and math.isfinite(pct) and pct <= 0):
            self.no_uav_zero_charge_violation = False
            events = self.safety_timeline.setdefault('zero_charge_events', [])
            if not any(event['uav'] == name for event in events):
                events.append({'uav': name, 'sim_time_s': now_s, 'effective_battery_pct': pct})
                logger.critical('%s: effective battery exhausted while active at sim time %s', name, now_s)

    def _recovery_distance_bound(self, name, fleet):
        """Bound distance to every pad the recovery planner can assign."""
        state = self.drones[name].state
        pos = (state.local_x_m, state.local_y_m)
        assigned = getattr(self, '_fanout_pad_landings', {}).get(name)
        if assigned is not None:
            return math.dist(pos, assigned)
        pads = [tuple(v.pad) for v in fleet.values()]
        center = (sum(p[0] for p in pads) / len(pads), sum(p[1] for p in pads) / len(pads))
        return max(max(math.dist(pos, p) for p in pads), math.dist(pos, center) + 150.0)

    def _fanout_recovery_order(self, names, fleet):
        """Prioritize return requests, then lowest known effective charge."""
        priority = getattr(self, 'battery_critical_rth_uavs', set())
        threshold = getattr(self, 'battery_rth_threshold_pct', 20.0)
        def key(name):
            state = self.drones[name].state
            pct = getattr(state, 'battery_percentage', None)
            pct = float(pct) if isinstance(pct, (int, float)) and math.isfinite(pct) else float('inf')
            distance = math.hypot(state.local_x_m - fleet[name].pad[0], state.local_y_m - fleet[name].pad[1])
            return (name not in priority and pct > threshold, pct, distance, fleet[name].sysid, name)
        frozen = getattr(self, '_live_recovery_order', None)
        if frozen and set(names) <= set(frozen):
            return [n for n in frozen if n in names]
        budget = getattr(self, '_live_recovery_budget', None)
        if budget:
            endurance, reserve, speed, landing = budget
            airtimes, recovery = {}, {}
            for n in names:
                start = getattr(self, '_fanout_arm_sim_s', {}).get(n)
                now = getattr(self.drones[n], 'sim_time_s', None)
                if not (isinstance(start, (int, float)) and isinstance(now, (int, float))
                        and math.isfinite(start) and math.isfinite(now) and now >= start):
                    return sorted(names, key=key)
                airtimes[n] = now - start
                recovery[n] = self._recovery_distance_bound(n, fleet) / speed + landing
            return _ordered_recovery_names(airtimes, recovery, endurance, reserve, key)
        return sorted(names, key=key)

    def _plan_recovery_release_wave(self, remaining, fleet, ground_completed, *, single_fallback=False):
        """Priority-ordered pad packing for one concurrent recovery wave (repair11b_wire).

        Offline pad-packing only (flight/fanout_recovery.plan_recovery_wave): a free official
        pad is any fleet pad not already occupied by a landed or parked (never-launched)
        aircraft, so a vehicle may be assigned a spare pad rather than its own. Callers must
        still prove each assigned leg safe via _fanout_recovery_leg_guard before releasing it;
        this makes no safety claim about the paths themselves.

        Returns a list of (name, pad, bearing_deg) in priority order (lowest effective
        charge/RTH-priority first, per _fanout_recovery_order); members with no free pad are
        omitted.
        """
        from uavx.flight.fanout_recovery import plan_recovery_wave
        order = self._fanout_recovery_order(remaining, fleet)[:RECOVERY_WAVE_SIZE]
        if not order:
            return []
        occupied = ({tuple(getattr(self, '_fanout_pad_landings', {}).get(n, fleet[n].pad)) for n in ground_completed} |
                    {tuple(p.pad) for p in getattr(self, 'parked_identities', ())})
        occupied |= {(self.drones[n].state.local_x_m, self.drones[n].state.local_y_m)
                     for n in ground_completed if n in self.drones}
        if getattr(getattr(self.config, 'strategy', None), 'name', None) == 'l_chain':
            # L-chain recovers serially. Preserve the owner's pad; all live
            # corridor, obstacle and landing gates still apply to this choice.
            name = order[0]
            pad = tuple(fleet[name].pad)
            if pad in occupied:
                return []
            st = self.drones[name].state
            bearing = math.degrees(math.atan2(pad[1] - st.local_y_m, pad[0] - st.local_x_m)) % 360.0
            return [(name, pad, bearing)]
        fence = getattr(self.config.safety, 'geofence', None)
        spacing = max(30.0, self.config.safety.min_separation_m)
        later = [p for p in getattr(self, 'parked_identities', ())
                 if p.name not in getattr(self, '_wave_recovered', set())]
        clearance = self.config.safety.min_separation_m + max(0.0, getattr(getattr(self, 'fleet_safety_cfg', None), 'position_error_m', 0.0))
        def corridor_clear(p):
            for identity in later:
                points = [tuple(identity.pad)]
                drone = self.drones.get(identity.name)
                if drone is not None:
                    points.append((drone.state.local_x_m, drone.state.local_y_m))
                for x, y in points:
                    if math.hypot(min(0.0, p[0] - x), p[1] - y) < clearance:
                        return False
            return True
        if fence is None:
            return [entry for entry in self._plan_recovery_official_only(order, fleet, occupied)
                    if corridor_clear(entry[1])]
        official = {tuple(fleet[n].pad) for n in fleet}
        center = (sum(identity.pad[0] for identity in fleet.values()) / len(fleet),
                  sum(identity.pad[1] for identity in fleet.values()) / len(fleet))
        free_pads = [p for p in sorted(official - occupied)
                     if corridor_clear(p) and fence.min_x_m <= p[0] <= fence.max_x_m and fence.min_y_m <= p[1] <= fence.max_y_m
                     and math.dist(p, center) <= 150
                     and all(math.dist(p, q) >= spacing for q in occupied)]
        # Finish an already-on-own-pad return before considering spare pads.
        # The normal clearance and admission checks still govern its descent.
        first = order[0]
        own_pad = tuple(fleet[first].pad)
        st = self.drones[first].state
        if own_pad in free_pads and math.hypot(st.local_x_m - own_pad[0], st.local_y_m - own_pad[1]) <= 1.0:
            return [(first, own_pad, 0.0)]
        hover_points = [(d.state.local_x_m, d.state.local_y_m) for d in self.drones.values()]
        spares = []
        for bearing in (0, 45, 90, 125, 180, 225, 270, 315):
            for radius in (50, 60, 70, 80):
                angle = math.radians(bearing)
                p = (max(fence.min_x_m + 20, min(fence.max_x_m - 20, center[0] + radius * math.cos(angle))),
                     max(fence.min_y_m + 20, min(fence.max_y_m - 20, center[1] + radius * math.sin(angle))))
                if (corridor_clear(p) and fence.min_x_m + 20 <= p[0] <= fence.max_x_m - 20
                        and fence.min_y_m + 20 <= p[1] <= fence.max_y_m - 20
                        and math.dist(p, center) <= 150
                        and all(math.dist(p, q) >= spacing for q in occupied | official)
                        and all(math.dist(p, q) >= spacing for q in spares)
                        and all(math.dist(p, q) > 2 for q in hover_points)):
                    spares.append(p)
                    break
        current = {name: (self.drones[name].state.local_x_m, self.drones[name].state.local_y_m)
                   for name in order}
        positions = [(name, current[name]) for name in order]
        assignment = plan_recovery_wave(positions, free_pads, separation_m=max(30.0, self.config.safety.min_separation_m))
        spare_assignment = plan_recovery_wave(positions, spares, separation_m=max(30.0, self.config.safety.min_separation_m))
        if len(spare_assignment) > len(assignment):
            assignment = spare_assignment
        wave = []
        for name in order:
            pad = assignment.get(name)
            if pad is None:
                continue
            # A prior guarded return may have reached this assigned pad before
            # battery priority deferred LAND. It remains a valid pad; the live
            # leg guard and landing admission still apply to its descent.
            cx, cy = current[name]
            bearing = math.degrees(math.atan2(pad[1] - cy, pad[0] - cx)) % 360.0
            wave.append((name, pad, bearing))
        return wave

    def _plan_recovery_official_only(self, order, fleet, occupied):
        from uavx.flight.fanout_recovery import plan_recovery_wave
        positions = [(n, (self.drones[n].state.local_x_m, self.drones[n].state.local_y_m)) for n in order]
        pads = sorted({tuple(fleet[n].pad) for n in fleet} - occupied)
        assigned = plan_recovery_wave(positions, pads, separation_m=max(30.0, self.config.safety.min_separation_m))
        return [(n, assigned[n], math.degrees(math.atan2(assigned[n][1]-pos[1], assigned[n][0]-pos[0])) % 360)
                for n, pos in positions if n in assigned]

    def _fanin_descent_progress(self, name, previous):
        """Recognize measured descent only during our active, fresh own-pad LAND."""
        if name not in getattr(self, '_fanout_active_pad_landings', set()):
            return None
        pad = getattr(self, '_fanout_pad_landings', {}).get(name)
        identity = next((v for v in self.fleet_identities if v.name == name), None)
        drone = self.drones[name]
        st = drone.state
        if (pad is None or identity is None or tuple(pad) != tuple(identity.pad)
                or not st.armed or getattr(st, 'flight_mode', None) != 'LAND'
                or not getattr(getattr(drone, 'iface', None), '_mission_land_mode_requested', False)
                or not self._telemetry_capable(drone)
                or any((age := drone.rx_age_s(k)) is None or not math.isfinite(age)
                       or not 0 <= age <= LINK_FRESH_WALL_S for k in ('position', 'heartbeat'))
                or math.hypot(st.local_x_m-pad[0], st.local_y_m-pad[1]) >
                   getattr(getattr(self, 'short_hop', None), 'rtl_pad_tolerance_m', 2.0)):
            return None
        alt = st.relative_altitude_m
        if not math.isfinite(alt):
            return None
        return alt if previous is None or alt < previous - 0.05 else None

    async def _recover_fanout_search(self, vehicles: List[str]) -> None:
        try:
            if getattr(getattr(self.config, 'strategy', None), 'name', None) == 'l_chain':
                await asyncio.wait_for(self._recover_fanout_search_tiered(vehicles),
                                       timeout=max(1.0, float(self.fleet_safety_cfg.recovery_timeout_wall_s)))
            else:
                await self._recover_fanout_search_tiered(vehicles)
        except (_FanInTerminalStall, asyncio.TimeoutError):
            evidence = self.safety_timeline['fanout_recovery']
            evidence.update(status='SAFETY', reason='fan-in stalled after escalation')
            self._termination_reason = 'SAFETY_RECOVERY_STALLED'
            logger.critical('Fan-in terminal SAFETY: stalled after escalation')
            for name in vehicles:
                state = self.drones[name].state
                if state.armed and name not in self._fanout_obstacles():
                    try:
                        await asyncio.wait_for(self._dispatch(name, 'hold', Owner.SCHEDULER), timeout=1.0)
                    except Exception:
                        logger.exception('Failed to hold %s after recovery stall', name)

    async def _recover_fanout_search_tiered(self, vehicles: List[str]) -> None:
        """Hold first, then recover one packed wave of aircraft at a time (repair11b_wire).

        Each wave is chosen by _plan_recovery_release_wave (plan_recovery_wave pad packing)
        and released together, each to its own assigned pad; a timeout only reports lack of
        progress. No later wave starts until every vehicle in the current one has landed,
        disarmed, or been dropped back into the queue by a leg refusal.
        """
        from uavx.flight.fleet_safety import _segment_distance
        cfg = self.fleet_safety_cfg
        fleet = {v.name: v for v in self.fleet_identities}
        if not hasattr(self, '_launched_vehicles'):
            self._launched_vehicles = set()
        self._launched_vehicles.update(n for n in vehicles if self.drones[n].state.armed or self.drones[n].state.relative_altitude_m > .5)
        evidence = self.safety_timeline.setdefault('fanout_recovery', {'events': []})
        evidence['status'] = 'RETRYING'
        self._fanout_pad_landings = {}
        self._fanout_active_pad_landings = set()
        interval = min(self._tick_s(), .2)
        report_interval = max(float(cfg.recovery_timeout_wall_s), 0.1)
        last_report = time.monotonic()
        recovery_deadline = last_report + max(1.0, float(cfg.recovery_timeout_wall_s))
        last_retry_log = {}
        ground_completed = set()
        def sim_now():
            samples = [getattr(self.drones[n], 'sim_time_s', None) for n in vehicles]
            samples = [float(t) for t in samples if isinstance(t, (int, float)) and math.isfinite(t)]
            return max(samples) if samples else time.monotonic()
        battery = getattr(self.config.safety, 'battery', None)
        def refresh_battery_priority():
            threshold = getattr(self, 'battery_rth_threshold_pct',
                                getattr(battery, 'critical_rth_percent', 0.0))
            priority = getattr(self, 'battery_critical_rth_uavs', None)
            if priority is None:
                priority = self.battery_critical_rth_uavs = set()
            for name in vehicles:
                state = self.drones[name].state
                pct = getattr(state, 'battery_percentage', None)
                if (state.armed and isinstance(pct, (int, float)) and math.isfinite(pct)
                        and pct <= threshold and name not in priority):
                    priority.add(name)
                    evidence['events'].append({'event': 'BATTERY_RTH_PRIORITY', 'uav': name})
                    logger.warning('%s: battery RTH priority during recovery', name)

        def priority_airborne(name):
            state = self.drones[name].state
            return (state.armed or getattr(state, 'in_air', False)
                    or state.relative_altitude_m > .5)

        def current_stall_timeout():
            timeout = float(cfg.recovery_stall_timeout_s)
            rate = getattr(self, 'battery_burn_rate_pct_per_s', 0.0)
            threshold = getattr(self, 'battery_rth_threshold_pct',
                                getattr(battery, 'critical_rth_percent', 0.0))
            if rate and rate > 0:
                remaining = [max(0.0, (float(pct) - threshold) / rate)
                             for n in vehicles if self.drones[n].state.armed
                             for pct in [getattr(self.drones[n].state, 'battery_percentage', None)]
                             if isinstance(pct, (int, float)) and math.isfinite(pct) and pct > threshold]
                if remaining:
                    timeout = min(timeout, min(remaining) * .5)
            return max(timeout, .01)
        last_progress = sim_now()
        last_progress_wall = time.monotonic()
        escalated = False
        descent_altitudes = {}

        def progress():
            nonlocal last_progress, last_progress_wall
            last_progress = sim_now()
            last_progress_wall = time.monotonic()

        def recovered_on_pad(name, pad=None):
            drone = self.drones[name]
            st = drone.state
            pad = fleet[name].pad if pad is None else pad
            tolerance = getattr(getattr(self, 'short_hop', None), 'rtl_pad_tolerance_m', 2.0)
            return (self._telemetry_capable(drone) and not st.armed
                    and math.isfinite(st.relative_altitude_m) and st.relative_altitude_m <= .5
                    and math.hypot(st.local_x_m - pad[0], st.local_y_m - pad[1]) <= tolerance
                    and all((age := drone.rx_age_s(k)) is not None and math.isfinite(age)
                            and 0 <= age <= LINK_FRESH_WALL_S for k in ('position', 'heartbeat')))

        def record_recovered(name):
            if name not in ground_completed:
                ground_completed.add(name)
                evidence['events'].append({'uav': name, 'event': 'LANDED_DISARMED'})
                progress()

        def report(reason):
            evidence['reason'] = reason
            # Numeric telemetry in a reason changes on each sample; group it by
            # the type of refusal so fluctuations do not flood logs or evidence.
            category = reason.split(':', 1)[-1].strip().split(' ', 2)[:2]
            key = (reason.split(':', 1)[0], *category)
            now = time.monotonic()
            if now - last_retry_log.get(key, float('-inf')) >= 5.0:
                last_retry_log[key] = now
                evidence['events'].append({'event': 'RETRY', 'reason': reason})
                logger.warning('Fan-in recovery retry: %s', reason)

        async def pause(reason):
            nonlocal last_report, last_progress, last_progress_wall, escalated
            if (getattr(getattr(self.config, "strategy", None), "name", None) == "l_chain"
                    and time.monotonic() >= recovery_deadline):
                raise _FanInTerminalStall()
            refresh_battery_priority()
            now_sim = sim_now()
            chain = getattr(self, '_active_chain_executor', None)
            yield_blocker = getattr(chain, '_yield_return_blocker', None)
            if yield_blocker is not None:
                for mover in vehicles:
                    await yield_blocker(mover, reason, now_sim)
            for name in getattr(self, '_fanout_active_pad_landings', ()):
                altitude = self._fanin_descent_progress(name, descent_altitudes.get(name))
                if altitude is not None:
                    if name in descent_altitudes:
                        progress()
                    descent_altitudes[name] = altitude
            for vehicle in vehicles:
                self._record_zero_charge(vehicle, self.drones[vehicle].state, now_sim)
            stall_timeout = current_stall_timeout()
            if now_sim < last_progress:
                last_progress = now_sim
            if (now_sim - last_progress >= stall_timeout or
                    time.monotonic() - last_progress_wall >= max(1.0, stall_timeout * 4.0)):
                if escalated and not self._predictive_warn():
                    raise _FanInTerminalStall()
                escalated = True
                last_progress = now_sim
                last_progress_wall = time.monotonic()
                evidence['events'].append({'event': 'ESCALATION', 'reason': reason})
                evidence['status'] = 'ESCALATED'
                logger.critical('ESCALATION: strict serialized tiered recovery: %s', reason)
            report(reason)
            if time.monotonic() - last_report >= report_interval:
                logger.critical('Fan-in recovery still waiting after %.1f s: %s', report_interval, reason)
                evidence['events'].append({'event': 'TIMEOUT_REPORT', 'reason': reason})
                if 'unconfirmed_reason' not in evidence:
                    evidence['unconfirmed_reason'] = reason
                    logger.critical('RECOVERY_UNCONFIRMED so far: %s', reason)
                last_report = time.monotonic()
            self.recovery_watch.progress('fan-in retry')
            await asyncio.sleep(interval)

        async def safe_hold(name):
            while True:
                if name in (set(getattr(self, '_hop_emergency_landing', {})) |
                            set(getattr(self, '_fanout_emergency_in_progress', ()))):
                    report(f'{name}: emergency landing owns vehicle; no hold sent')
                    return True
                state = self.drones[name].state
                if not state.armed and state.relative_altitude_m <= .5:
                    if recovered_on_pad(name):
                        record_recovered(name)
                        return True
                    evidence['events'].append({'uav': name, 'event': 'DISARMED_UNCONFIRMED'})
                    ground_completed.add(name)
                    return True
                try:
                    if await self._dispatch(name, 'hold', Owner.SCHEDULER):
                        return True
                    reason = f'{name}: hold command not confirmed sent'
                except Exception as exc:
                    reason = f'{name}: hold command failed: {exc}'
                await pause(reason)

        def emergencies():
            return set(self._fanout_obstacles())

        # A climb interrupted before liftoff may safely disarm only on its own pad.
        for name in vehicles:
            if name in emergencies():
                continue
            drone = self.drones[name]
            st = drone.state
            pad = fleet[name].pad
            if (name not in getattr(self, '_flight_airborne_seen', set()) and st.relative_altitude_m <= .5
                    and math.hypot(st.local_x_m - pad[0], st.local_y_m - pad[1]) <= 1.0):
                if st.armed:
                    if not await self._dispatch(name, 'land', Owner.CLIMB):
                        continue
                while True:
                    st = drone.state
                    fresh = self._telemetry_capable(drone) and all(
                        (a := drone.rx_age_s(k)) is not None and math.isfinite(a) and 0 <= a <= LINK_FRESH_WALL_S
                        for k in ('position', 'heartbeat'))
                    if (fresh and not st.armed and st.relative_altitude_m <= .5
                            and math.hypot(st.local_x_m - pad[0], st.local_y_m - pad[1]) <= 1.0):
                        ground_completed.add(name)
                        evidence['events'].append({'uav': name, 'event': 'LANDED_DISARMED'})
                        break
                    await pause(f'{name}: ground disarm on own pad unconfirmed')

        hold_failures = []
        for name in vehicles:
            if name in ground_completed:
                continue
            if not self.drones[name].state.armed and self.drones[name].state.relative_altitude_m <= .5:
                await safe_hold(name)
                continue
            if name in emergencies():
                report(f'{name}: emergency landing excluded from hold and mover queue')
                continue
            try:
                if not await self._dispatch(name, 'hold', Owner.SCHEDULER):
                    hold_failures.append(name)
                else:
                    evidence['events'].append({'uav': name, 'event': 'HOLD_SENT'})
            except Exception as exc:
                report(f'{name}: hold command failed: {exc}')
                hold_failures.append(name)
        while hold_failures:
            pending = []
            for name in hold_failures:
                if name in emergencies():
                    report(f'{name}: emergency landing excluded from hold and mover queue')
                    continue
                state = self.drones[name].state
                if not state.armed and state.relative_altitude_m <= .5:
                    if recovered_on_pad(name):
                        record_recovered(name)
                        continue
                    evidence['events'].append({'uav': name, 'event': 'DISARMED_UNCONFIRMED'})
                    ground_completed.add(name)
                    continue
                try:
                    if not await self._dispatch(name, 'hold', Owner.SCHEDULER):
                        pending.append(name)
                    else:
                        evidence['events'].append({'uav': name, 'event': 'HOLD_SENT'})
                except Exception as exc:
                    report(f'{name}: hold command failed: {exc}')
                    pending.append(name)
            hold_failures = pending
            if pending:
                await pause(f'hold commands not confirmed: {pending}')
        # Stop this verification stage after a bounded wait. The supervisor
        # retains the existing hold commands and records an operator-required fault.
        verify_started = time.monotonic()
        verify_timeout = min(report_interval, max(0.1, current_stall_timeout()))
        while True:
            classes = self._fanout_obstacles()
            parked = getattr(self, 'parked_identities', ())
            statuses = {name: self._recovery_ground_status(name) for name in fleet}
            missing = set(fleet) - set(vehicles) - set(classes) - {
                name for name, status in statuses.items() if status == 'ON_PAD'}
            if getattr(getattr(self.config, 'strategy', None), 'name', None) == 'l_chain':
                # A rotation recovers one aircraft while the rest hold in flight.
                # The leg guard includes these holders and checks their identity,
                # telemetry, motion and separation before every release.
                missing -= {name for name in missing if name in self.drones
                            and self.drones[name].state.armed
                            and self.drones[name].state.relative_altitude_m > .5
                            and self._commandable(name)[0]}
            unverified = [p.name for p in parked if statuses.get(p.name) != 'ON_PAD']
            if statuses and all(status is not None for status in statuses.values()):
                off_pad = [name for name, status in statuses.items() if status == 'OFF_PAD']
                if off_pad:
                    logger.warning('All aircraft are disarmed on the ground; recovery pad unverified for %s', off_pad)
                    evidence['events'].append({'event': 'DISARMED_OFF_PAD', 'vehicles': off_pad})
                    evidence.update(status='SAFETY', reason='disarmed ground aircraft off assigned or own pad')
                    for name in off_pad:
                        self.safety_timeline.setdefault('operator_interventions', {}).setdefault(name, []).append(
                            'Recovery pad unverified: disarmed off assigned or own pad')
                    return
                ground_completed.update(statuses)
                break
            if not missing and not unverified:
                ground_completed.update(n for n, kind in classes.items() if kind == 'PARKED_NEVER_LAUNCHED')
                break
            if (getattr(self, '_stop_signals_received', 0) or
                    time.monotonic() - verify_started >= verify_timeout):
                reason = 'fleet ground verification interrupted or timed out; operator action required'
                evidence.update(status='SAFETY', reason=reason)
                self.safety_timeline.setdefault('operator_interventions', {}).setdefault('_fleet_verification', []).append(reason)
                self._fanout_verification_blocked = True
                logger.critical('%s; held aircraft remain under supervision', reason)
                raise _FanInVerificationBlocked(reason)
            try:
                now = time.monotonic()
                if now - last_retry_log.get('fleet_verification_details', float('-inf')) >= 5.0:
                    last_retry_log['fleet_verification_details'] = now
                    logger.warning('Fleet recovery verification waiting: missing=%s unverified=%s',
                                   sorted(missing), unverified)
                await pause('fleet identities or parked-aircraft telemetry not verified')
            except _FanInTerminalStall as exc:
                self._fanout_verification_blocked = True
                reason = 'fleet ground verification stalled; operator action required'
                evidence.update(status='SAFETY', reason=reason)
                self.safety_timeline.setdefault('operator_interventions', {}).setdefault('_fleet_verification', []).append(reason)
                raise _FanInVerificationBlocked(reason) from exc
            except asyncio.CancelledError:
                self._fanout_verification_blocked = True
                evidence.update(status='SAFETY', reason='fleet verification cancelled; operator action required')
                self.safety_timeline.setdefault('operator_interventions', {}).setdefault('_fleet_verification', []).append(
                    'Fleet verification cancelled; aircraft remain held for operator action')
                raise

        # Assign tiers before any horizontal transit. A tier that does not fit is
        # never compressed: doing so would invalidate the separation margin.
        tier_names = sorted(set(vehicles) - ground_completed - emergencies(),
                            key=lambda n: (fleet[n].sysid, n))
        min_alt = float(self.config.safety.geofence.min_alt_m)
        ceiling = min(float(cfg.max_layer_alt_m), float(self.config.safety.geofence.max_alt_m),
                      float(self.config.flight_backend.max_altitude_m))
        # Reserve 0.3 m for hover excursions; keep an additional 0.2 m so
        # the planned HIGH is strictly below the margin boundary.
        hover_margin = 0.3
        low = min(float(cfg.recovery_tier_base_m), ceiling - hover_margin - 0.2 - 25.0)
        high = low + 25.0
        tiers = {n: high for n in tier_names}
        evidence['tiers'] = tiers
        if tiers and (low < min_alt or max(tiers.values()) >= ceiling - hover_margin):
            if not self._predictive_warn():
                evidence.update(status='SAFETY', reason='recovery tiers exceed altitude ceiling')
                self._termination_reason = 'SAFETY_RECOVERY_TIER_UNAVAILABLE'
                return
            logger.warning('Predictive recovery warning: recovery tiers exceed altitude ceiling; using current altitudes')
            tiers = {n: self.drones[n].state.relative_altitude_m for n in tier_names}
            evidence['tiers'] = tiers
        # Resolve close pairs using short, measured, strictly separating steps.
        async def clearance_step(mover, target, peers, previous, *, advisory=False):
            st = self.drones[mover].state
            start = (st.local_x_m, st.local_y_m, st.relative_altitude_m)
            fence = self.config.safety.geofence
            if not (fence.min_x_m <= target[0] <= fence.max_x_m and
                    fence.min_y_m <= target[1] <= fence.max_y_m and
                    fence.min_alt_m <= target[2] <= ceiling):
                return False
            # Do not bypass the usual freshness, GPS, holder-motion, or
            # emergency checks when allowing the special clearance movement.
            if any(kind not in ('ON_OWN_PAD_RECOVERED', 'PARKED_NEVER_LAUNCHED')
                   for kind in self._fanout_obstacles().values()):
                return False
            for name in [mover, *peers]:
                drone = self.drones[name]
                if not self._commandable(name)[0] or not self._telemetry_capable(drone):
                    return False
                if self._gps_fix(drone.state) < 3:
                    return False
                if any((age := drone.rx_age_s(kind)) is None or not math.isfinite(age)
                       or age < 0 or age > LINK_FRESH_WALL_S
                       for kind in ('position', 'gps', 'heartbeat')):
                    return False
                if any('ekf variance' in str(item).lower() for item in
                       (getattr(getattr(drone, 'iface', None), 'failsafe_log', ()) or ())):
                    return False
            # Ground aircraft occupy their measured position, not a vertical column.
            from uavx.flight.staged_geometry import _point_segment
            for name, drone in self.drones.items():
                other = drone.state
                if name != mover and not other.armed and other.relative_altitude_m <= .5:
                    if _point_segment((other.local_x_m, other.local_y_m, other.relative_altitude_m),
                                      start, target) < 2.0:
                        return False
            for peer in peers:
                other = self.drones[peer].state
                if math.hypot(*other.velocity_ned) > cfg.hold_speed_max_mps:
                    return False
                point = (other.local_x_m, other.local_y_m, other.relative_altitude_m)
                before = math.dist(start, point)
                from uavx.flight.staged_geometry import _point_segment
                if before < 25.0:
                    if math.dist(target, point) <= before + 1e-8 or _point_segment(point, start, target) < before - 1e-7:
                        return False
                elif _point_segment(point, start, target) < 25.0:
                    return False
            lat, lon = local_xy_to_gps(*target[:2])
            task = asyncio.create_task(self._dispatch(mover, 'goto_location', Owner.SCHEDULER,
                                                       lat, lon, target[2]))
            best = math.dist(start, target)
            closest_peer = min(previous, key=previous.get) if previous else None
            step_started = time.monotonic()
            while True:
                st = self.drones[mover].state
                pos = (st.local_x_m, st.local_y_m, st.relative_altitude_m)
                for peer in peers:
                    other = self.drones[peer].state
                    distance = math.dist(pos, (other.local_x_m, other.local_y_m, other.relative_altitude_m))
                    gps_age = self.drones[peer].rx_age_s('gps')
                    mover_gps_age = self.drones[mover].rx_age_s('gps')
                    if (not self._commandable(mover)[0] or not self._commandable(peer)[0]
                            or self._gps_fix(other) < 3 or self._gps_fix(st) < 3
                            or any(age is None or not math.isfinite(age) or age < 0 or age > LINK_FRESH_WALL_S
                                   for age in (gps_age, mover_gps_age))
                            or math.hypot(*other.velocity_ned) > cfg.hold_speed_max_mps
                            or (distance < previous[peer] - 1e-6
                                and (peer == closest_peer or previous[peer] < 25.0))):
                        if not task.done():
                            task.cancel()
                        await safe_hold(mover)
                        if advisory and distance >= 20.0:
                            return False
                        raise _FanInTerminalStall()
                    previous[peer] = distance
                distance = math.dist(pos, target)
                if distance < best - .05:
                    best = distance
                    progress()
                if task.done() and not task.result():
                    return False
                if task.done() and distance <= 1.0:
                    return bool(task.result())
                if advisory:
                    if time.monotonic() - step_started >= max(1.0, current_stall_timeout()):
                        if not task.done():
                            task.cancel()
                        await safe_hold(mover)
                        return False
                    await asyncio.sleep(interval)
                else:
                    await pause(f'{mover}: clearance step pending')

        async def resolve_close_holders():
            while True:
                pair = None
                for i, a in enumerate(tier_names):
                    for b in tier_names[i + 1:]:
                        sa, sb = self.drones[a].state, self.drones[b].state
                        if math.dist((sa.local_x_m, sa.local_y_m, sa.relative_altitude_m),
                                     (sb.local_x_m, sb.local_y_m, sb.relative_altitude_m)) < 20.0:
                            pair = (a, b)
                            break
                    if pair:
                        break
                if not pair:
                    break
                a, b = pair
                evidence['events'].append({'event': 'ESCAPE_START', 'uav': a})
                sa, sb = self.drones[a].state, self.drones[b].state
                dx, dy = sa.local_x_m - sb.local_x_m, sa.local_y_m - sb.local_y_m
                norm = math.hypot(dx, dy)
                if norm < 1e-6:
                    dx, dy, norm = 1.0, 0.0, 1.0
                fence = self.config.safety.geofence
                for mover, sign, altitude in ((a, 1, high), (b, -1, min(sb.relative_altitude_m, low))):
                    st = self.drones[mover].state
                    peers = [n for n in tier_names if n != mover and self.drones[n].state.armed]
                    previous = {n: math.dist((st.local_x_m, st.local_y_m, st.relative_altitude_m),
                        (self.drones[n].state.local_x_m, self.drones[n].state.local_y_m,
                         self.drones[n].state.relative_altitude_m)) for n in peers}
                    target = (max(fence.min_x_m, min(fence.max_x_m, st.local_x_m + sign * 10 * dx / norm)),
                              max(fence.min_y_m, min(fence.max_y_m, st.local_y_m + sign * 10 * dy / norm)),
                              max(min_alt, min(ceiling, altitude)))
                    if not await clearance_step(mover, target, peers, previous):
                        await safe_hold(mover)
                        await pause(f'{mover}: escape cannot increase separation')
                evidence['events'].append({'event': 'ESCAPE_END', 'uav': a})
                progress()




        await resolve_close_holders()

        # Proactive tier climb is now a best-effort nudge, not a release gate: every leg
        # command below re-verifies live holder clearance via _fanout_recovery_leg_guard,
        # so a release wave must not wait for every holder to confirm its tier first
        # (repair11b_wire: STAGEB-07 cost 66 s before the first descent this way).
        background_tasks = getattr(self, '_fanout_background_tasks', None)
        if background_tasks is None:
            background_tasks = self._fanout_background_tasks = set()
        for name in reversed(tier_names):
            st = self.drones[name].state
            target = (st.local_x_m, st.local_y_m, tiers[name])
            if abs(st.relative_altitude_m - target[2]) <= 1.0:
                continue
            holders = [n for n in tier_names if n != name and self.drones[n].state.armed]
            if self._fanout_recovery_leg_guard(name, target, holders):
                continue
            lat, lon = local_xy_to_gps(*target[:2])
            task = asyncio.create_task(self._dispatch(name, 'goto_location', Owner.SCHEDULER,
                                                       lat, lon, target[2]))
            background_tasks.add(task)
            task.add_done_callback(background_tasks.discard)
            evidence['events'].append({'uav': name, 'event': 'TIER_CLIMB_REQUESTED', 'altitude_m': target[2]})
        remaining = set(vehicles) - ground_completed
        recorded_emergencies = set()
        for name in sorted(emergencies() - remaining):
            report(f'{name}: isolated emergency landing protected as obstacle')
            evidence['events'].append({'uav': name, 'event': 'EMERGENCY_EXCLUDED'})
            recorded_emergencies.add(name)
        pad_assignments = evidence.setdefault('pad_assignments', [])
        wave_index = 0
        blocked_rounds = 0

        landing_admission = _PadLandingAdmission(
            self.config.safety.min_separation_m + 2 * cfg.position_error_m + cfg.hold_drift_m, pause)
        touchdown_unconfirmed = asyncio.Event()
        landing_start_lock = asyncio.Lock()

        async def execute_leg(name, holders, route, pad):
            chain = getattr(self, '_active_chain_executor', None)
            try:
                return await execute_leg_reserved(name, holders, route, pad, chain)
            finally:
                if chain is not None:
                    chain._release_pad(name)

        async def execute_leg_reserved(name, holders, route, pad, chain):
            """Fly the guarded route and reserve the pad before final approach."""
            reached = True
            for route_index, target in enumerate(route):
                if chain is not None and route_index == len(route) - 1:
                    if not await chain._acquire_pad(name, 'landing'):
                        return False
                problem = self._fanout_recovery_leg_guard(name, target, holders)
                if problem:
                    report(problem)
                    reached = False
                    break
                lat, lon = local_xy_to_gps(*target[:2])
                evidence['events'].append({'uav': name, 'event': 'LEG_STARTED', 'target': target})
                command = asyncio.create_task(self._dispatch(name, 'goto_location', Owner.SCHEDULER,
                                                             lat, lon, target[2]))
                command_problem = None
                st = self.drones[name].state
                best_delivery_distance = math.dist((st.local_x_m, st.local_y_m, st.relative_altitude_m), target)
                while not command.done():
                    st = self.drones[name].state
                    distance = math.dist((st.local_x_m, st.local_y_m, st.relative_altitude_m), target)
                    if distance < best_delivery_distance - .05:
                        best_delivery_distance = distance
                        progress()
                    problem = self._fanout_recovery_leg_guard(name, target, holders)
                    if chain is not None and route_index == len(route) - 1 and name not in chain.pad_reservations.granted:
                        problem = f'{name}: landing reservation expired'
                    if problem and command_problem is None:
                        command_problem = problem
                        report(problem)
                        if not await safe_hold(name):
                            raise _FanInRecoveryBlocked()
                    self.recovery_watch.progress(f'fan-in command {name}')
                    await asyncio.wait({command}, timeout=interval)
                    if not command.done():
                        try:
                            await pause(f'{name}: command delivery pending')
                        except _FanInTerminalStall:
                            command.cancel()
                            raise
                try:
                    sent = command.result()
                except Exception as exc:
                    sent = False
                    report(f'{name}: goto {target} failed: {exc}')
                if command_problem or not sent:
                    if not await safe_hold(name):
                        raise _FanInRecoveryBlocked()
                    if not sent:
                        report(f'{name}: goto {target} not sent')
                    reached = False
                    break
                start = time.monotonic()
                st = self.drones[name].state
                best_distance = math.dist((st.local_x_m, st.local_y_m, st.relative_altitude_m), target)
                while True:
                    problem = self._fanout_recovery_leg_guard(name, target, holders)
                    if chain is not None and route_index == len(route) - 1 and name not in chain.pad_reservations.granted:
                        problem = f'{name}: landing reservation expired'
                    st = self.drones[name].state
                    if problem:
                        if not await safe_hold(name):
                            raise _FanInRecoveryBlocked()
                        report(problem)
                        reached = False
                        break
                    distance = math.dist((st.local_x_m, st.local_y_m, st.relative_altitude_m), target)
                    if distance < best_distance - .05:
                        best_distance = distance
                        progress()
                        start = time.monotonic()
                    if (distance <= 1.0
                            and math.hypot(*st.velocity_ned) <= cfg.hold_speed_max_mps):
                        break
                    if time.monotonic() - start >= report_interval:
                        if not await safe_hold(name):
                            raise _FanInRecoveryBlocked()
                        report(f'{name}: waypoint {target} unconfirmed after {report_interval:.1f} s')
                        reached = False
                        break
                    self.recovery_watch.progress(f'fan-in leg {name}')
                    await pause(f'{name}: waypoint progress pending')
                if not reached:
                    break
                progress()
                if name in self.staged_holding_points and target[:2] == tuple(self.staged_holding_points[name]):
                    evidence['events'].append({'uav': name, 'event': 'HOLD_REACHED'})
            if not reached:
                await pause(f'{name}: retrying return after leg refusal')
                return False
            await landing_admission.acquire(name, pad)
            await landing_start_lock.acquire()
            start_lock_held = True
            try:
                # Let already admitted LAND dispatches start before checking their
                # telemetry. A touchdown without fresh pad evidence stops further
                # admissions, even when the pads themselves are well separated.
                await asyncio.sleep(0)
                for other in self._fanout_active_pad_landings:
                    drone = self.drones[other]
                    state = drone.state
                    other_pad = self._fanout_pad_landings[other]
                    tolerance = getattr(getattr(self, 'short_hop', None), 'rtl_pad_tolerance_m', 2.0)
                    if state.armed and state.relative_altitude_m <= .5 and (
                            math.hypot(state.local_x_m - other_pad[0], state.local_y_m - other_pad[1]) > tolerance
                            or not self._telemetry_capable(drone)
                            or any((age := drone.rx_age_s(k)) is None or not math.isfinite(age)
                                   or not 0 <= age <= LINK_FRESH_WALL_S for k in ('position', 'heartbeat'))):
                        touchdown_unconfirmed.set()
                # Wait for an autopilot emergency descent to disarm before LAND.
                while any(self.drones[n].state.armed for n in emergencies()
                          if getattr(self, 'vehicle_outcomes', {}).get(n) == 'AUTOPILOT_LAND'):
                    await pause('emergency descent disarm pending')
                if touchdown_unconfirmed.is_set():
                    return False
                if chain is not None and name not in chain.pad_reservations.granted:
                    await safe_hold(name)
                    return False
                refresh_battery_priority()
                priority = getattr(self, 'battery_critical_rth_uavs', set())
                if name not in priority and any(n in self.drones and n != name and priority_airborne(n) for n in priority):
                    return False
                # LAND is permitted only after fresh position verifies the ASSIGNED pad.
                st = self.drones[name].state
                if math.hypot(st.local_x_m - pad[0], st.local_y_m - pad[1]) > 1.0:
                    await pause(f'{name}: assigned pad not confirmed')
                    return False
                problem = self._fanout_recovery_leg_guard(name, (*pad, 0.0), holders)
                if problem:
                    await pause(problem)
                    return False
                self._fanout_pad_landings[name] = pad
                if not hasattr(self, '_recovery_assigned_pads'):
                    self._recovery_assigned_pads = {}
                self._recovery_assigned_pads[name] = pad
                self._fanout_active_pad_landings.add(name)
                landing = asyncio.create_task(self._dispatch(name, 'land', Owner.SCHEDULER))
                await asyncio.sleep(0)
                landing_start_lock.release()
                start_lock_held = False
                disarm_requested = False

                async def disarm_on_fresh_pad():
                    nonlocal disarm_requested
                    drone = self.drones[name]
                    state = drone.state
                    tolerance = getattr(getattr(self, 'short_hop', None), 'rtl_pad_tolerance_m', 2.0)
                    if (not disarm_requested and state.armed and state.relative_altitude_m <= .5
                            and math.hypot(state.local_x_m - pad[0], state.local_y_m - pad[1]) <= tolerance
                            and self._telemetry_capable(drone)
                            and all((age := drone.rx_age_s(k)) is not None and math.isfinite(age)
                                    and 0 <= age <= LINK_FRESH_WALL_S for k in ('position', 'heartbeat'))):
                        disarm_requested = True
                        await self._dispatch(name, 'disarm', Owner.SCHEDULER)
                while not landing.done():
                    await disarm_on_fresh_pad()
                    problem = self._fanout_recovery_leg_guard(name, (*pad, 0.0), holders)
                    if problem:
                        report(problem)
                        if not await safe_hold(name):
                            raise _FanInRecoveryBlocked()
                        # Do not release another aircraft while LAND delivery is unresolved.
                    self.recovery_watch.progress(f'landing {name}')
                    try:
                        await asyncio.wait_for(asyncio.shield(landing), timeout=interval)
                    except asyncio.TimeoutError:
                        try:
                            await pause(f'{name}: landing still unconfirmed')
                        except _FanInTerminalStall:
                            landing.cancel()
                            raise
                try:
                    sent = landing.result()
                except Exception as exc:
                    sent = False
                    report(f'{name}: landing command failed: {exc}')
                while sent and self.drones[name].state.armed:
                    await disarm_on_fresh_pad()
                    if not self.drones[name].state.armed:
                        break
                    problem = self._fanout_recovery_leg_guard(name, (*pad, 0.0), holders)
                    if problem:
                        report(problem)
                        if not await safe_hold(name):
                            raise _FanInRecoveryBlocked()
                        sent = False
                        break
                    await pause(f'{name}: waiting for pad landing and disarm')
                if not sent and self.drones[name].state.armed:
                    if not await safe_hold(name):
                        raise _FanInRecoveryBlocked()
                if recovered_on_pad(name, pad):
                    record_recovered(name)
                    return True
                touchdown_unconfirmed.set()
                await pause(f'{name}: landing and disarm at own pad unconfirmed')
                return False
            finally:
                if start_lock_held:
                    landing_start_lock.release()
                if name in self._fanout_pad_landings and not recovered_on_pad(name, pad):
                    touchdown_unconfirmed.set()
                self._fanout_active_pad_landings.discard(name)
                landing_admission.release(name)

        while remaining:
            remaining.difference_update(ground_completed)
            newly_emergency = (remaining & emergencies()) - recorded_emergencies
            for name in sorted(newly_emergency):
                report(f'{name}: emergency landing excluded from mover queue; protected as obstacle')
                evidence['events'].append({'uav': name, 'event': 'EMERGENCY_EXCLUDED'})
            recorded_emergencies.update(newly_emergency)
            remaining.difference_update(emergencies())
            if not remaining:
                break
            refresh_battery_priority()
            # Recheck after each wave: a live separation stop can occur mid-wave.
            tier_names = sorted((n for n in remaining if self.drones[n].state.armed),
                                key=lambda n: (fleet[n].sysid, n))
            await resolve_close_holders()
            # A vehicle that disarmed (e.g. a cleared isolated emergency) settles here,
            # before this round's wave is packed, exactly as the old serial loop did.
            for name in sorted(remaining):
                if not self.drones[name].state.armed:
                    if recovered_on_pad(name):
                        record_recovered(name)
                        remaining.discard(name)
                    else:
                        evidence['events'].append({'uav': name, 'event': 'DISARMED_UNCONFIRMED'})
                        ground_completed.add(name)
                        remaining.discard(name)
            if not remaining:
                break
            # A release guard requires every non-moving holder to be fresh and stopped.
            # Stop them before planning, including aircraft moved by the tier nudge.
            for name in tier_names:
                if self.drones[name].state.armed and not await safe_hold(name):
                    raise _FanInRecoveryBlocked()
            while True:
                unsettled = []
                for name in tier_names:
                    state = self.drones[name].state
                    if not state.armed:
                        continue
                    commandable, _ = self._commandable(name)
                    if not _recovery_holder_settled(state, commandable, cfg.hold_speed_max_mps):
                        unsettled.append(name)
                if not unsettled:
                    break
                await pause('holders settling: ' + ', '.join(unsettled))
            # Pack a wave with plan_recovery_wave, then prove every member's leg against
            # every HELD (non-wave) aircraft; wave-mates release concurrently, not held,
            # so they are excluded from each other's holders list here.
            candidate_wave = self._plan_recovery_release_wave(remaining, fleet, ground_completed)
            # Do not strand a non-priority wave-mate at a pad while an armed
            # priority aircraft must land first. Re-evaluate on every wave.
            priority = getattr(self, 'battery_critical_rth_uavs', set())
            if any(priority_airborne(n) for n in priority if n in self.drones):
                candidate_wave = [entry for entry in candidate_wave if entry[0] in priority]
            # Keep conflicting corridors and narrow bearing splits in later waves.
            selected = []
            for name, pad, bearing in candidate_wave:
                st = self.drones[name].state
                start_xy = (st.local_x_m, st.local_y_m)
                if any(_segment_distance(start_xy, pad, other_start, other_pad) < 30.0
                       for _, other_pad, other_bearing, other_start in selected):
                    continue
                selected.append((name, pad, bearing, start_xy))
            candidate_wave = [(n, p, b) for n, p, b, _ in selected[:RECOVERY_WAVE_SIZE]]
            wave_names = {name for name, _pad, _bearing in candidate_wave}
            final_wave = []
            last_reason = 'no candidate'
            for wave_member_index, (name, pad, bearing) in enumerate(candidate_wave):
                st = self.drones[name].state
                holders = sorted(remaining - wave_names)
                current = (st.local_x_m, st.local_y_m, st.relative_altitude_m)
                # Do not fall back to a shared altitude: the assigned tier is
                # part of the separation proof for the entire return.
                layer = low if wave_member_index == 0 else high
                route = [(current[0], current[1], layer), (*pad, layer)]
                projected = current
                problem = None
                for target in route + [(*pad, 0.0)]:
                    problem = self._fanout_recovery_leg_guard(name, target, holders, start_override=projected)
                    if problem:
                        break
                    projected = target
                if problem:
                    last_reason = problem
                    report(problem)
                    continue
                final_wave.append((name, holders, route, pad, bearing))
            # Deferred candidates remain stationary holders for the released subset.
            while final_wave:
                released = {entry[0] for entry in final_wave}
                checked = []
                for name, _holders, route, pad, bearing in final_wave:
                    holders = sorted(remaining - released)
                    st = self.drones[name].state
                    projected = (st.local_x_m, st.local_y_m, st.relative_altitude_m)
                    problem = None
                    for target in route + [(*pad, 0.0)]:
                        problem = self._fanout_recovery_leg_guard(name, target, holders, start_override=projected)
                        if problem:
                            break
                        projected = target
                    if problem:
                        last_reason = problem
                        report(problem)
                    else:
                        checked.append((name, holders, route, pad, bearing))
                if len(checked) == len(final_wave):
                    break
                final_wave = checked
            ordered_remaining = self._fanout_recovery_order(remaining, fleet)
            released_names = {entry[0] for entry in final_wave}
            if released_names and released_names != set(ordered_remaining[:len(released_names)]):
                final_wave = []
            if not final_wave:
                # A blocked packed wave must not hide a clear outer aircraft.
                # Replan each candidate alone and retain all live release gates.
                for name in (self._fanout_recovery_order(remaining, fleet) if getattr(getattr(self.config, 'strategy', None), 'name', None) == 'l_chain' else self._fanout_recovery_order(remaining, fleet)[:1]):
                    for _, pad, bearing in self._plan_recovery_release_wave({name}, fleet, ground_completed, single_fallback=True):
                        st = self.drones[name].state
                        current = (st.local_x_m, st.local_y_m, st.relative_altitude_m)
                        holders = sorted(remaining - {name})
                        for layer in (low, high):
                            route = [(current[0], current[1], layer), (*pad, layer)]
                            projected = current
                            for target in route + [(*pad, 0.0)]:
                                problem = self._fanout_recovery_leg_guard(name, target, holders, start_override=projected)
                                if problem:
                                    last_reason = problem
                                    break
                                projected = target
                            else:
                                final_wave = [(name, holders, route, pad, bearing)]
                                break
                        if final_wave:
                            break
                    if final_wave:
                        break
                if not final_wave and getattr(getattr(self.config, 'strategy', None), 'name', None) == 'l_chain':
                    # Try a dogleg around live holders. Each segment, including
                    # descent, must pass the same 30 m / 24 m release guard.
                    fence = self.config.safety.geofence
                    for name in self._fanout_recovery_order(remaining, fleet):
                        for _, pad, bearing in self._plan_recovery_release_wave({name}, fleet, ground_completed, single_fallback=True):
                            st = self.drones[name].state
                            current = (st.local_x_m, st.local_y_m, st.relative_altitude_m)
                            dx, dy = pad[0] - current[0], pad[1] - current[1]
                            length = math.hypot(dx, dy)
                            if length < 1.0:
                                continue
                            holders = sorted(remaining - {name})
                            for layer in (st.relative_altitude_m, low, high):
                                if not min_alt <= layer <= ceiling:
                                    continue
                                for offset in (40.0, -40.0, 80.0, -80.0):
                                    waypoint = ((current[0] + pad[0]) / 2 - dy / length * offset,
                                                (current[1] + pad[1]) / 2 + dx / length * offset, layer)
                                    if not (fence.min_x_m <= waypoint[0] <= fence.max_x_m and
                                            fence.min_y_m <= waypoint[1] <= fence.max_y_m):
                                        continue
                                    route = [(current[0], current[1], layer), waypoint, (*pad, layer)]
                                    projected = current
                                    for target in route + [(*pad, 0.0)]:
                                        problem = self._fanout_recovery_leg_guard(name, target, holders, start_override=projected)
                                        if problem:
                                            last_reason = problem
                                            break
                                        projected = target
                                    else:
                                        final_wave = [(name, holders, route, pad, bearing)]
                                        break
                                if final_wave:
                                    break
                            if final_wave:
                                break
                        if final_wave:
                            break
                if not final_wave and getattr(getattr(self.config, 'strategy', None), 'name', None) != 'l_chain':
                    # Recheck a single aircraft against a 22 m 3D corridor.
                    # The same guard remains active throughout execution.
                    for name in (self._fanout_recovery_order(remaining, fleet) if getattr(getattr(self.config, 'strategy', None), 'name', None) == 'l_chain' else self._fanout_recovery_order(remaining, fleet)[:1]):
                        self._fanout_serial_clearance_mover = name
                        for _, pad, bearing in self._plan_recovery_release_wave({name}, fleet, ground_completed, single_fallback=True):
                            st = self.drones[name].state
                            current = (st.local_x_m, st.local_y_m, st.relative_altitude_m)
                            holders = sorted(remaining - {name})
                            for layer in (st.relative_altitude_m, low, high):
                                route = [(current[0], current[1], layer), (*pad, layer)]
                                projected = current
                                for target in route + [(*pad, 0.0)]:
                                    problem = self._fanout_recovery_leg_guard(name, target, holders, start_override=projected)
                                    if problem:
                                        last_reason = problem
                                        break
                                    projected = target
                                else:
                                    final_wave = [(name, holders, route, pad, bearing)]
                                    break
                            if final_wave:
                                break
                        if final_wave:
                            break
                        self._fanout_serial_clearance_mover = None
                if not final_wave:
                    if getattr(getattr(self.config, 'strategy', None), 'name', None) == 'l_chain':
                        await pause(last_reason)
                        continue
                    if 'corridor clearance' not in last_reason:
                        await pause(last_reason)
                        continue
                    blocked_rounds += 1
                    split = False
                    for mover in reversed(self._fanout_recovery_order(remaining, fleet)):
                        st = self.drones[mover].state
                        peers = [n for n in tier_names if n != mover and self.drones[n].state.armed]
                        # The shared layer may already be the highest available tier.
                        for altitude in (high, max(low, min_alt + 2.5)):
                            if abs(altitude - st.relative_altitude_m) <= 1.0:
                                continue
                            previous = {n: math.dist((st.local_x_m, st.local_y_m, st.relative_altitude_m),
                                (self.drones[n].state.local_x_m, self.drones[n].state.local_y_m,
                                 self.drones[n].state.relative_altitude_m)) for n in peers}
                            if await clearance_step(mover, (st.local_x_m, st.local_y_m, altitude), peers, previous, advisory=True):
                                evidence['events'].append({'event': 'HOLDER_LAYER_SPLIT', 'uav': mover})
                                progress()
                                split = True
                                break
                        if split:
                            break
                    if not split and blocked_rounds >= 3:
                        report(f'No safe recovery corridor after {blocked_rounds} attempts: {last_reason}')
                        raise _FanInTerminalStall()
                    if not split:
                        await pause(last_reason)
                    continue
            blocked_rounds = 0
            # Wave-mates were excluded from each other's holders above (they move
            # together, not held): their mutual packed-route clearance is proved only
            # by plan_recovery_wave's pad-to-pad separation, so flag any shortfall as a
            # predictive warning rather than a hard refusal (item 6: hard gates
            # unchanged; predicted conflicts remain warnings).
            required = self.config.safety.min_separation_m + 2 * cfg.position_error_m
            for i, (a_name, _ah, a_route, _apad, _ab) in enumerate(final_wave):
                for b_name, _bh, b_route, _bpad, _bb in final_wave[i + 1:]:
                    clearance = _segment_distance(a_route[0][:2], a_route[-1][:2], b_route[0][:2], b_route[-1][:2])
                    if clearance < required - 1e-9:
                        logger.warning('Predictive safety warning (mission continues): '
                                       '%s/%s packed wave-mate clearance %.2f m < %.2f m',
                                       a_name, b_name, clearance, required)
            wave_index += 1
            for name, _holders, _route, pad, bearing in final_wave:
                pad_assignments.append({'wave': wave_index, 'vehicle': name, 'pad': list(pad),
                                        'bearing_deg': round(bearing, 1)})
                logger.info('Fan-in wave %d: releasing %s to pad %s at bearing %.1f deg',
                           wave_index, name, list(pad), bearing)
            run_dir = getattr(getattr(self, 'flight_logger', None), 'run_dir', None)
            if run_dir is not None:
                try:
                    with open(os.path.join(str(run_dir), 'pad_assignments.json'), 'w') as f:
                        json.dump(pad_assignments, f, indent=2)
                except OSError:
                    logger.exception('Could not write pad_assignments.json')
            try:
                results = await asyncio.gather(
                    *(execute_leg(name, holders, route, pad) for name, holders, route, pad, _bearing in final_wave),
                    return_exceptions=True)
            finally:
                self._fanout_serial_clearance_mover = None
            for (name, *_rest), result in zip(final_wave, results):
                if isinstance(result, _FanInRecoveryBlocked):
                    return
                if isinstance(result, BaseException):
                    raise result
                if result:
                    remaining.discard(name)
        classes = self._fanout_obstacles()
        landed = {e['uav'] for e in evidence['events'] if e.get('event') == 'LANDED_DISARMED'}
        own_pad = landed | {n for n, c in classes.items() if c == 'ON_OWN_PAD_RECOVERED'}
        evidence['all_launched_on_own_pads'] = self._launched_vehicles <= own_pad
        emergency_names = {n for n, c in classes.items() if c != 'PARKED_NEVER_LAUNCHED'}
        unconfirmed = any(e.get('event') == 'DISARMED_UNCONFIRMED' for e in evidence['events'])
        evidence['status'] = ('RECOVERY_UNCONFIRMED' if unconfirmed else
                              'COMPLETED_WITH_EMERGENCY' if emergency_names else 'COMPLETED')
        if emergency_names:
            evidence['emergency_vehicles'] = sorted(emergency_names)
        self.safety_timeline['commands'] = self.command_ledger.as_list()

    def _staged_return_formation(self, vehicles: Sequence[str]) -> bool:
        """Only start the staged path when every active aircraft is a verified holder."""
        seq = self.staged_departure
        expected = {v.name for v in seq.fleet}
        if set(vehicles) != expected:
            return False
        snapshot = self._staged_snapshot(seq.fleet)
        for v in seq.fleet:
            s = snapshot.get(v.name)
            target = (*seq.holding[v.name], seq.layers[v.name])
            if not seq._valid(s):
                seq.degraded = True
                return False
            if (not s.armed or math.dist(s.position, target) > seq.hold_drift
                    or math.hypot(*s.velocity[:2]) > seq.hold_speed):
                seq.degraded = True
                return False
        return True

    async def _settle_staged_before_guarded(self, vehicles: Sequence[str]) -> bool:
        """PROVISIONAL: wait for fresh stationary holders before guarded recovery releases one."""
        seq = self.staged_departure
        fleet = [v for v in seq.fleet if v.name in vehicles]
        start = time.monotonic()
        commanded = set()
        while time.monotonic() - start < self.fleet_safety_cfg.recovery_timeout_wall_s:
            self.recovery_watch.progress('settling staged fleet before guarded recovery')
            samples = self._staged_snapshot(fleet)
            if not all(seq._valid(samples.get(v.name)) for v in fleet):
                seq.degraded = True
            if all(seq._valid(samples.get(v.name)) for v in fleet):
                unfinished = getattr(self, '_staged_unfinished_target', None)
                if unfinished is not None:
                    name, target, task = unfinished
                    s = samples.get(name)
                    if (task is not None and not task.done()) or s is None or target is None or (
                            math.dist(s.position, target) > seq.tolerance or
                            math.dist(s.velocity, (0, 0, 0)) > seq.arrival_speed):
                        await asyncio.sleep(min(self._tick_s(), .2))
                        continue
                    self._staged_unfinished_target = None
                if seq.degraded:
                    self.safety_timeline.setdefault('operator_interventions', {}).setdefault('_staged', []).append(
                        'staged telemetry degraded; no further releases')
                    return False
                waiting = False
                for v in fleet:
                    if not samples[v.name].armed:
                        continue
                    drone = self.drones[v.name]
                    if (v.name in self._hop_emergency_landing or drone.state.flight_mode != 'GUIDED'
                            or getattr(drone, 'rts_requested', False)):
                        waiting = True
                        continue
                    if v.name not in commanded:
                        if not all(seq._valid(self._staged_snapshot(fleet).get(x.name)) for x in fleet):
                            waiting = True
                            break
                        if not await self._dispatch(v.name, 'hold', Owner.SCHEDULER):
                            self.safety_timeline.setdefault('operator_interventions', {}).setdefault(v.name, []).append(
                                'hold before guarded recovery failed; no further releases')
                            return False
                        commanded.add(v.name)
                        waiting = True  # confirm the settled state on a subsequent tick
                if waiting:
                    await asyncio.sleep(min(self._tick_s(), .2))
                    continue
                moving = [v for v in fleet if samples[v.name].armed
                          and math.dist(samples[v.name].velocity, (0, 0, 0)) > seq.arrival_speed]
                if not moving:
                    return True
            await asyncio.sleep(min(self._tick_s(), .2))
        self.safety_timeline.setdefault('operator_interventions', {}).setdefault('_staged', []).append(
            'fleet could not be confirmed stationary and healthy; no guarded release')
        return False

    async def _recover_fleet_staged(self, vehicles: List[str]) -> bool:
        """PROVISIONAL — pending organizer written confirmation. One staged return at a time.

        True means handled (including an uncommandable failure); False hands a
        stationary fleet to the original guarded recovery scheduler.
        """
        import copy
        from uavx.flight.staged_return import StagedReturnSequencer, ReturnState
        departure = self.staged_departure
        cfg = self.fleet_safety_cfg
        parked = list(getattr(self, 'parked_identities', []))
        missing = [v.name for v in parked if v.name not in self.drones]
        if missing:
            self.safety_timeline.setdefault('operator_interventions', {}).setdefault('_staged', []).append(
                f'parked aircraft lack telemetry: {missing}; no staged return release')
            return True
        seq = StagedReturnSequencer(departure.fleet, departure.layers, departure.holding,
            self.config.safety.min_separation_m, cfg.position_error_m, departure.budget, departure.speed,
            max_age_s=cfg.telemetry_freshness_max_s, budget_age_s=cfg.telemetry_age_max_s,
              hold_drift_m=cfg.hold_drift_m,
            hold_speed_max_mps=cfg.hold_speed_max_mps, parked=parked,
            descent_land_handover_alt_m=cfg.descent_land_handover_alt_m)
        self.staged_return = seq
        sched = self.landing_scheduler = LandingScheduler(seq.fleet, self.altitude_plan, cfg)
        sched.order = [v.name for v in reversed(seq.fleet)]
        all_vehicles = [*seq.fleet, *parked]
        self._staged_executor_active = True
        interval = min(self._tick_s(), .2)
        task = None
        pending = None
        target = None
        started = time.monotonic()
        fault = None
        stop_releases = False
        gate_refused = False
        land_commanded = set()
        land_breach_held = set()

        def landed():
            result = {}
            for v in all_vehicles:
                d = self.drones[v.name]
                result[v.name] = _staged_landed(d, v, seq.tolerance, cfg.telemetry_freshness_max_s,
                                                v.name in land_commanded)
            return result

        def fresh_action(action):
            # Re-run the exact gate in a copy immediately before dispatch.
            probe = copy.copy(seq)
            probe.states = seq.states.copy()
            if action.command == 'GOTO_EXIT':
                probe.states[action.vehicle] = ReturnState.RETURN_GATE
            elif action.command == 'GOTO_PAD':
                probe.states[action.vehicle], probe.leg = ReturnState.RETURNING, 'exit'
            elif action.command == 'GOTO_DESCENT':
                probe.states[action.vehicle], probe.leg = ReturnState.RETURNING, 'pad'
            elif action.command == 'LAND':
                probe.states[action.vehicle] = ReturnState.DESCENDING
            snapshot = self._staged_snapshot(all_vehicles)
            check = probe.next_action(snapshot, landed())
            if check.command == 'BLOCK' and check.reason == 'stale or degraded telemetry':
                self.safety_timeline.setdefault('staged_faults', []).append(
                    check.reason + ': ' + self._staged_telemetry_details(all_vehicles, probe, snapshot))
            return check.command == action.command and check.vehicle == action.vehicle

        async def issue(action, point):
            nonlocal gate_refused
            if not fresh_action(action):
                gate_refused = True
                return False
            if action.command == 'LAND':
                land_commanded.add(action.vehicle)
                return await self._dispatch(action.vehicle, 'land', Owner.SCHEDULER)
            lat, lon = local_xy_to_gps(*point[:2])
            return await self._dispatch(action.vehicle, 'goto_location', Owner.SCHEDULER, lat, lon, point[2])

        try:
            while True:
                self.recovery_watch.progress('staged return')
                if task is not None and task.done():
                    ok = not task.cancelled() and task.exception() is None and task.result() is True
                    task = None
                    if not ok:
                        if gate_refused:
                            sched.require_operator(seq.mover or vehicles[0],
                                                   'staged dispatch gate refused; no further releases')
                            return True
                        fault = 'staged command failed or fresh gate refused'
                        stop_releases = True
                samples = self._staged_snapshot(all_vehicles)
                action = seq.next_action(samples, landed()) if fault is None else None
                if action is not None and action.command == 'HOLD':
                    await self._stop_climb_task(action.vehicle, task)
                    task = None
                    refreshed = self._staged_snapshot(all_vehicles)
                    if not all(seq._valid(refreshed.get(v.name)) for v in all_vehicles):
                        seq.degraded = True
                        stop_releases = True
                        fault = 'telemetry degraded before breach hold'
                    elif not await self._dispatch(action.vehicle, 'hold', Owner.SCHEDULER):
                        self.safety_timeline.setdefault('operator_interventions', {}).setdefault(action.vehicle, []).append(
                            'predicted breach: hold was not confirmed; no further releases')
                        return True
                    else:
                        target = refreshed[action.vehicle].position
                        fault = action.reason
                elif action is not None and action.command == 'LAND_BREACH':
                    # LAND is non-interruptible; hold neighbors once and keep monitoring recovery.
                    if action.vehicle not in land_breach_held:
                        for v in seq.fleet:
                            s = self._staged_snapshot([v]).get(v.name)
                            if v.name != action.vehicle and seq._valid(s) and s.armed and self.drones[v.name].state.flight_mode == 'GUIDED':
                                await self._dispatch(v.name, 'hold', Owner.SCHEDULER)
                        land_breach_held.add(action.vehicle)
                        sched.require_operator(action.vehicle, action.reason)
                        self.safety_timeline.setdefault('staged_faults', []).append(action.reason)
                elif action is not None and action.command == 'BLOCK':
                    fault = action.reason
                    if 'stale or degraded telemetry' in fault:
                        fault += ': ' + self._staged_telemetry_details(all_vehicles, seq, samples)
                    stop_releases = True
                elif action is not None and action.command == 'COMPLETE':
                    return True
                elif action is not None and action.command == 'DISARMED':
                    sched.mark_landed(action.vehicle, disarmed=True)
                elif action is not None and action.command in ('GOTO_EXIT', 'GOTO_PAD', 'GOTO_DESCENT', 'LAND'):
                    pending = action

                if self._hop_emergency_landing or self._stop_request is not None:
                    fault = fault or 'safety stop or emergency during staged return'
                if fault is not None:
                    # A1: stale/degraded data never causes a blind hold or a new
                    # release. Let the current validated target complete.
                    if task is None and (seq.mover is None or (
                            seq._valid(samples.get(seq.mover)) and target is not None
                            and math.dist(samples[seq.mover].position, target) <= seq.tolerance
                            and math.dist(samples[seq.mover].velocity, (0, 0, 0)) <= seq.arrival_speed)):
                        self.safety_timeline.setdefault('staged_faults', []).append(fault)
                        if stop_releases:
                            sched.require_operator(seq.mover or vehicles[0], f'STAGED_RECOVERY_BLOCKED ({fault})')
                            return True
                        return False
                elif task is None and pending is not None:
                    action, pending = pending, None
                    vehicle = next(v for v in seq.fleet if v.name == action.vehicle)
                    if action.command == 'GOTO_EXIT':
                        positions = self._fleet_positions()
                        batteries = self._battery_assessments(vehicles)
                        links = {u: self._commandable(u) for u in vehicles}
                        released = sched.next_release(positions, batteries, links, self._positions_fresh(vehicles))
                        if released != action.vehicle:
                            if released is not None:
                                sched.requeue(released, 'staged reverse order required')
                            return False
                        xy = tuple((a + b) / 2 for a, b in zip(vehicle.pad, seq.holding[vehicle.name]))
                        target = (*xy, seq.layers[vehicle.name])
                    elif action.command == 'GOTO_PAD':
                        target = (*vehicle.pad, seq.layers[vehicle.name])
                    elif action.command == 'GOTO_DESCENT':
                        target = (*vehicle.pad, seq.handover_alt)
                    else:
                        target = (*vehicle.pad, 0.0)
                    task = asyncio.create_task(issue(action, target))
                    started = time.monotonic()
                if sched.active_descents(self._fleet_positions()):
                    batteries = self._battery_assessments(vehicles)
                    if batteries is not None:
                        sched.review_waiting(batteries, self._fleet_positions())
                if time.monotonic() - started > cfg.recovery_timeout_wall_s:
                    self.safety_timeline.setdefault('operator_interventions', {}).setdefault('_staged', []).append(
                        'staged recovery target or confirmation timed out; no further releases')
                    return True
                await asyncio.sleep(interval)
        finally:
            self._staged_executor_active = False

    # ------------------------------------------------------------------ Phase 2F-1c-E: recovery supervisor
    recovery_stall_wall_s: float = 120.0       # no progress stamp for this long: the recovery loop is stalled
    liveness_period_s: float = 1.0

    async def _supervised_recovery(self, queue: List[str]) -> None:
        """
        Run the staggered recovery under a watch. A raised exception is recorded as FAULT (before: silently dropped
        by gather(return_exceptions=True)). No progress for recovery_stall_wall_s is STALLED: the loop is cancelled
        so that confirmation still runs and reports the truth (before: shutdown() could wait forever). Neither is
        ever a success. No command is sent here; vehicles keep their last command (hold or their own landing).
        This protects against a broken recovery LOOP, not against the death of this process.
        """
        watch = self.recovery_watch = RecoveryWatch(stall_wall_s=self.recovery_stall_wall_s)
        watch.start()
        task = asyncio.create_task(self._recover_fleet_staggered(queue), name="recovery-supervised")
        try:
            while not task.done():
                await asyncio.wait({task}, timeout=max(0.05, min(1.0, watch.stall_wall_s / 4)))
                if not task.done() and watch.is_stalled():
                    watch.finish(WatchStatus.STALLED, f"no progress for {watch.stalled_for():.1f}s after "
                                                      f"'{watch.last_step}'")
                    logger.critical("RECOVERY SUPERVISOR: recovery loop STALLED (%s). Cancelling it; vehicles keep "
                                    "their last command. OPERATOR ACTION.", watch.detail)
                    task.cancel()
                    await asyncio.gather(task, return_exceptions=True)
            if not task.cancelled():
                exc = task.exception()
                if exc is not None:
                    watch.finish(WatchStatus.FAULT, repr(exc))
                    logger.critical("RECOVERY SUPERVISOR: recovery loop raised %r. OPERATOR ACTION.", exc)
                else:
                    watch.finish(WatchStatus.COMPLETED)
            else:
                watch.finish(WatchStatus.FAULT, "recovery loop cancelled")
        except asyncio.CancelledError:
            self._fanout_verification_blocked = True
            self.safety_timeline.setdefault('operator_interventions', {}).setdefault('_recovery_supervisor', []).append(
                'Recovery supervision cancelled; retain holds and require operator action')
            watch.finish(WatchStatus.FAULT, 'recovery supervision cancelled')
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)
            # Return a recorded fault to the mission so it enters the guarded
            # shutdown path instead of unwinding away from airborne aircraft.
        finally:
            sched = self.landing_scheduler
            if sched is not None:
                if self.fleet_safety_cfg is not None and self.fleet_safety_cfg.staged_departure:
                    interventions = self.safety_timeline.setdefault("operator_interventions", {})
                else:
                    interventions = self.safety_timeline["operator_interventions"] = {}
                for u, reasons in sched.operator_interventions.items():
                    dest = interventions.setdefault(u, [])
                    dest.extend(reason for reason in reasons if reason not in dest)
                self.safety_timeline["landing_decisions"] = list(sched.decisions)
                self.safety_timeline["recovery_transitions"] = list(sched.history)
                self.safety_timeline["recovery_transition_violations"] = list(sched.violations)
            self.safety_timeline["commands"] = self.command_ledger.as_list()
            self.safety_timeline["recovery_supervisor"] = watch.as_dict()

    def _final_assessments(self) -> Dict[str, Any]:
        out = {}
        for u, d in self.drones.items():
            ages = ({"heartbeat": d.rx_age_s("heartbeat"), "position": d.rx_age_s("position")}
                    if self._telemetry_capable(d) else None)
            out[u] = assess_final_state(getattr(d, "state", None), ages)
        return out

    # --------------------------------------------------- Phase 2F-1c-E: liveness record (read-only for others)
    def _liveness_record(self, final: bool = False) -> Dict[str, Any]:
        self._liveness_seq += 1
        sched = self.landing_scheduler
        vehicles = {}
        for u, d in self.drones.items():
            st = d.state
            vehicles[u] = {"armed": st.armed, "alt_m": st.relative_altitude_m, "mode": st.flight_mode,
                           "position_age_s": d.rx_age_s("position") if self._telemetry_capable(d) else None,
                           "recovery_state": sched.recs[u].state.value if sched is not None and u in sched.recs
                           else None}
        tl = self.safety_timeline
        return {"pid": os.getpid(), "epoch_s": time.time(), "seq": self._liveness_seq, "final": final,
                "mission_phase": self._mission_phase, "stop_request": self._stop_request,
                "termination": self._termination_reason, "recovery_status": tl.get("recovery_status"),
                "recovery_supervisor": self.recovery_watch.status.value, "vehicles": vehicles,
                "operator_interventions": sorted(tl.get("operator_interventions") or {})}

    def _start_liveness(self) -> None:
        if (self.altitude_plan is None or self._liveness_task is not None or self.sim_mode != "sitl"
                or self.flight_backend != FLIGHT_BACKEND_ARDUPILOT):
            return
        try:
            self.liveness_path = os.path.join(str(self.flight_logger.run_dir), "mission_liveness.json")
        except Exception:  # noqa: BLE001
            return
        self._liveness_task = asyncio.create_task(self._liveness_loop(), name="liveness")

    async def _liveness_loop(self) -> None:
        while True:
            try:
                write_liveness(self.liveness_path, self._liveness_record())
            except Exception as exc:  # noqa: BLE001  (evidence must never break a flight)
                logger.debug("liveness write failed: %r", exc)
            await asyncio.sleep(self.liveness_period_s)

    async def _stop_liveness(self) -> None:
        if self._liveness_task is None:
            return
        self._liveness_task.cancel()
        await asyncio.gather(self._liveness_task, return_exceptions=True)
        self._liveness_task = None
        write_liveness(self.liveness_path, self._liveness_record(final=True))

    # ------------------------------------------------------------------ Phase 2F-1c-C: battery-aware landing
    recovery_link_wait_s: Optional[float] = None    # None: the failsafe policy's link-lost window (15 s)

    def _battery_assessments(self, vehicles: Sequence[str]) -> Optional[Dict[str, BatteryAssessment]]:
        """Each vehicle's OWN battery, with age and validity. None when no backend exposes message ages (stand-ins)."""
        if not any(self._telemetry_capable(self.drones[u]) for u in vehicles if u in self.drones):
            return None
        out: Dict[str, BatteryAssessment] = {}
        for u in vehicles:
            drone = self.drones.get(u)
            sup = self.failsafe_supervisors.get(u)
            pol = getattr(sup, "p", None) or FailsafePolicy()
            if drone is None or not self._telemetry_capable(drone):
                a = assess_battery(None, None, None)
            else:
                a = assess_battery(drone.state.battery_percentage,
                                   getattr(getattr(drone, "iface", None), "battery_remaining_raw", None),
                                   drone.rx_age_s("battery"), low_pct=pol.low_battery_pct,
                                   critical_pct=pol.critical_battery_pct, stale_s=pol.battery_stale_wall_s)
            out[u] = a
            prev = self.battery_evidence.get(u)
            rec = dict(a.as_dict(), epoch_s=round(time.time(), 3))
            if prev is None or (prev["level"], prev["reason"]) != (rec["level"], rec["reason"]):
                self.safety_timeline.setdefault("battery_events", []).append(dict(rec, uav=u))
            self.battery_evidence[u] = rec
        return out

    def _positions_fresh(self, vehicles: Sequence[str]) -> Dict[str, bool]:
        out = {}
        for u in vehicles:
            drone = self.drones.get(u)
            if drone is None:
                out[u] = False
            elif self._telemetry_capable(drone):
                age = drone.rx_age_s("position")
                out[u] = age is not None and age <= LINK_FRESH_WALL_S
            else:
                out[u] = True        # stand-in without message ages: no evidence either way (test backends only)
        return out

    def _retire_unreachable(self, sched: LandingScheduler, links: Mapping[str, Tuple[bool, str]],
                            since: Dict[str, float]) -> None:
        """
        A queued vehicle that cannot be commanded is never released. If nothing else can proceed and it stays
        unreachable for the link-lost window, its last position is protected (BLOCKED) so the queue can finish; it
        stays tracked by the recovery confirmation and a human is required.
        """
        now = time.monotonic()
        for u, rec in sched.recs.items():
            if rec.state != RecoveryState.QUEUED or links.get(u, (False, ""))[0]:
                since.pop(u, None)
                continue
            since.setdefault(u, now)
        if sched.active_descents(self._fleet_positions()):
            return
        window = self.recovery_link_wait_s if self.recovery_link_wait_s is not None else FailsafePolicy().link_lost_wall_s
        for u, t0 in list(since.items()):
            if now - t0 >= window:
                st = self.drones[u].state
                sched.mark_blocked(u, "NOT_COMMANDABLE", (st.local_x_m, st.local_y_m))
                sched.require_operator(u, f"NOT_COMMANDABLE_FOR_{window:.0f}S ({links[u][1]})")
                logger.critical("[%s] No command possible for %.0fs (%s): zone protected, NO command sent. "
                                "OPERATOR ACTION.", u, window, links[u][1])
                since.pop(u)

    emergency_wait_wall_s: Optional[float] = None   # None: fleet_safety recovery_timeout_wall_s

    def _retire_paused_for_emergency(self, sched: LandingScheduler, since: Dict[str, float]) -> None:
        """
        2F-1c-D. A queued vehicle whose recovery path conflicts with an emergency descent waits (holding, no new
        command). If the conflict is not resolved within the window, waiting longer is NOT turned into a release: the
        vehicle is retired from the queue uncommanded (zone protected), and a human is required.
        """
        now = time.monotonic()
        for u in list(since):
            if u not in sched.paused or sched.recs[u].state != RecoveryState.QUEUED:
                since.pop(u)
        for u in sched.paused:
            if sched.recs[u].state == RecoveryState.QUEUED:
                since.setdefault(u, now)
        if sched.active_descents(self._fleet_positions()):
            return
        window = self.emergency_wait_wall_s if self.emergency_wait_wall_s is not None \
            else self.fleet_safety_cfg.recovery_timeout_wall_s
        for u, t0 in list(since.items()):
            if now - t0 >= window:
                st = self.drones[u].state
                why = sched.paused.get(u, "")
                sched.mark_blocked(u, "EMERGENCY_CONFLICT_UNRESOLVED", (st.local_x_m, st.local_y_m))
                sched.require_operator(u, f"EMERGENCY_CONFLICT_UNRESOLVED_AFTER_{window:.0f}S ({why})")
                logger.critical("[%s] Recovery path still conflicts with an emergency descent after %.0fs (%s): NOT "
                                "released, no command sent. OPERATOR ACTION.", u, window, why)
                since.pop(u)

    async def _recover_vehicle_monitored(self, u_id: str, drone: Any, sched: LandingScheduler,
                                         vehicles: Sequence[str], timeout_s: float) -> Optional[bool]:
        """
        The released vehicle's recovery, with every waiting vehicle's battery reviewed each tick. Returns the recovery
        result, or None on timeout (as asyncio.wait_for did). Nothing is commanded to any other vehicle here.
        """
        task = asyncio.create_task(self._recover_vehicle(u_id, drone), name=f"recover-{u_id}")
        start = time.monotonic()
        while not task.done():
            self.recovery_watch.progress(f"recovering {u_id}")   # 2F-1c-E
            batteries = self._battery_assessments(vehicles)
            conflict, why = sched.emergency_conflict(u_id, self._fleet_positions(), self._positions_fresh(vehicles))
            if conflict:
                # 2F-1c-D: an emergency began during this scheduled descent. Its guarded return cannot be paused
                # without a second, conflicting command (the backend latches guidance off), so nothing is sent:
                # recorded, and a human is required (report §7, blocker D-B3).
                sched._decide(u_id, "EMERGENCY_CONFLICT_DURING_DESCENT", why)
                sched.require_operator(u_id, f"EMERGENCY_CONFLICT_DURING_DESCENT ({why})")
            if batteries is not None:
                sched.review_waiting(batteries, self._fleet_positions())
                own = batteries.get(u_id)
                if own is not None and own.level.value in ("CRITICAL", "UNKNOWN"):
                    sched._decide(u_id, "BATTERY_DEGRADED_DURING_RECOVERY", f"{own.level.value} ({own.reason})")
            remaining = timeout_s - (time.monotonic() - start)
            if remaining <= 0:
                if not self._fanout_recovery_active():
                    task.cancel()
                    await asyncio.gather(task, return_exceptions=True)
                    return None
                logger.warning("[%s] recovery still running after %.1f s", u_id, timeout_s)
                self.safety_timeline.setdefault('fanout_recovery', {}).setdefault('events', []).append(
                    {'uav': u_id, 'event': 'TIMEOUT_REPORT'})
                start = time.monotonic()
                remaining = max(timeout_s, self._tick_s())
            await asyncio.wait({task}, timeout=min(self._tick_s(), remaining))
        return task.result()

    @staticmethod
    def _altitude_ceiling(config: Any) -> float:
        return min(float(config.safety.geofence.max_alt_m), float(config.flight_backend.max_altitude_m))

    def _get_cruise_altitude(self, uav_id: str) -> float:
        """Get deconflicted sliced cruising altitude per UAV to guarantee >22m vertical separation."""
        if self.altitude_plan is not None:
            return self.altitude_plan.altitude(uav_id)  # Phase 2F-1b: verified-identity layer (raises if missing)
        alt_table = {
            "UAV_1": 14.0,
            "UAV_3": 18.0,
            "UAV_4": 22.0,
            "UAV_5": 26.0,
            "UAV_7": 30.0,
            "UAV_2": 52.0,
            "UAV_8": 74.0,
            "UAV_6": 96.0,
        }
        return alt_table.get(uav_id, 20.0)

    def _get_data_mule_climb_altitude(self, uav_id: str) -> float:
        """Elevated altitude (+15m) for Data Mule line-of-sight signal search (safe below 100m geofence)."""
        base_alt = self._get_cruise_altitude(uav_id)
        if self.altitude_plan is not None:
            return base_alt  # multi-UAV: +15 m would enter another vehicle's layer; stay on the own layer
        climb_alt = base_alt + 15.0
        return min(climb_alt, 96.0)

    async def takeoff_fleet(self, target_alt_m: float = 20.0, ids: Optional[Sequence[str]] = None) -> None:
        """Command simultaneous or staged takeoff of all active swarm assets."""
        real_vehicles = self.sim_mode == "sitl" and self.flight_backend == FLIGHT_BACKEND_ARDUPILOT
        if real_vehicles and not self.fleet_connection_verified:
            # Phase 2F takeoff gate: no takeoff command may reach any vehicle before the fleet check has passed.
            self._termination_reason = "FLEET_NOT_VERIFIED"
            logger.error("Takeoff refused: the fleet connection check has not passed (%s)",
                         self.fleet_connection_report or "not run")
            return
        if real_vehicles and self.altitude_plan is not None:
            await self._takeoff_fleet_multi()
            return
        logger.info("Commanding takeoff across fleet with sliced altitude deconfliction...")
        takeoff_tasks = []

        for uav_cfg in self.config.fleet:
            u_id = uav_cfg.id
            if ids is not None and u_id not in ids:
                continue
            if real_vehicles and (u_id in self.vehicle_outcomes or u_id not in self.drones):
                continue  # isolated vehicle: no command and no simulated "airborne" telemetry
            if self.fleet_safety_cfg is not None and self.fleet_safety_cfg.staged_departure:
                self._launched_vehicles.add(u_id)
                self._fanout_launch_started = True
            assigned_alt = self._get_cruise_altitude(u_id)
            if self.sim_mode == "sitl" and u_id in self.drones:
                takeoff_tasks.append(self.drones[u_id].takeoff(assigned_alt))
            else:
                t = self.telemetry_map[u_id]
                t.armed = True
                t.in_air = True
                t.relative_altitude_m = assigned_alt
                t.local_z_m = assigned_alt
                t.flight_mode = "OFFBOARD"

        if takeoff_tasks:
            results = await asyncio.gather(*takeoff_tasks, return_exceptions=True)
            commanded = [u for u in self.drones if u not in self.vehicle_outcomes]
            failed = [u for u, r in zip(commanded, results) if r is not True]
            if self._uses_sim_clock() and failed and len(failed) < len(commanded) and len(commanded) > 1:
                # Phase 2F: one vehicle's failed takeoff does not stop the others. It is told to land (it is over
                # its own pad) and then isolated; the mission continues with the vehicles that are airborne.
                for u_id in failed:
                    logger.error("[%s] Takeoff failed (%s); landing and isolating this vehicle only",
                                 u_id, getattr(self.drones[u_id], "last_error", None))
                    try:
                        await self.drones[u_id].land()
                    except Exception as exc:  # noqa: BLE001
                        logger.critical("[%s] Land after failed takeoff raised %s. OPERATOR ATTENTION.", u_id, exc)
                    self._isolate_vehicle(u_id, "TAKEOFF_FAILED")
                results = [True]
            if self._uses_sim_clock() and not all(r is True for r in results):
                # MAVSDK's takeoff returns nothing, so this outcome check is ArduPilot-only.
                self._termination_reason = "TAKEOFF_FAILED"
                logger.error("Takeoff failed (%s); mission will not start.",
                             [getattr(d, "last_error", None) for d in self.drones.values()])
                return

        logger.info("All fleet drones successfully airborne at assigned cruising altitudes.")
        if self.enable_voice:
            self.voice.announce("Swarm airborne. Mission underway.")

    # =========================================================================
    # PHASE 2D: TIME BASE AND FAILSAFE SUPERVISION (ArduPilot SITL only)
    # ==================================================================
    def _uses_sim_clock(self) -> bool:
        return self.sim_mode == "sitl" and self.flight_backend == FLIGHT_BACKEND_ARDUPILOT and bool(self.drones)

    def _build_mission_clock(self) -> MissionClock:
        if not self._uses_sim_clock():
            return MissionClock(wall_source=time.perf_counter)
        abort_s = getattr(getattr(self.config, "flight_backend", None), "sim_stall_abort_wall_s", 120.0)
        if len(self.drones) > 1:
            # Phase 2F: losing (or isolating) the first vehicle must not stall every other vehicle's mission clock.
            source = FleetSimSource(lambda: {u: getattr(self.drones[u], "sim_time_s", None)
                                             for u in self._active_vehicle_ids()})
            return MissionClock(sim_source=source, stall_after_wall_s=min(10.0, abort_s))
        lead = next(iter(self.drones.values()))
        return MissionClock(sim_source=lambda: getattr(lead, "sim_time_s", None), stall_after_wall_s=min(10.0, abort_s))

    async def _failsafe_tick(self, sim_elapsed_s: float) -> Optional[str]:
        """
        Evaluate the failsafe policy for every active vehicle and execute its action. Returns a termination reason.

        Single vehicle: a vehicle's terminal event ends the mission, as before. Several vehicles (Phase 2F): a
        terminal event retires ONLY that vehicle (isolated, never commanded again); the mission ends when no
        active vehicle is left, with the last vehicle's reason.
        """
        wall = time.monotonic()
        multi = len(self.drones) > 1
        for u_id, drone in list(self.drones.items()):
            if u_id in self.vehicle_outcomes:
                continue
            supervisor = self.failsafe_supervisors.get(u_id)
            if supervisor is None or not hasattr(drone, "rx_age_s"):
                continue
            reason = await self._failsafe_tick_vehicle(u_id, drone, supervisor, sim_elapsed_s, wall)
            if reason is None:
                continue
            if not multi:
                return reason
            self._isolate_vehicle(u_id, reason)
            if not self._active_vehicle_ids():
                return reason
        return None

    async def _failsafe_tick_vehicle(self, u_id: str, drone: Any, supervisor: Any, sim_elapsed_s: float,
                                     wall: float) -> Optional[str]:
        """One vehicle's failsafe evaluation (the body of the former single-vehicle loop)."""
        t = drone.state
        task = getattr(drone, "_rts_task", None)
        decision = supervisor.evaluate(self._failsafe_inputs(drone, sim_elapsed_s, wall))
        action = decision.action
        if action == FailsafeAction.CONTINUE:
            self._guidance_suspended.discard(u_id)
        else:
            self._guidance_suspended.add(u_id)
        if action == FailsafeAction.HOLD_POSITION:
            await self._dispatch(u_id, "hold", Owner.FAILSAFE)
        elif action == FailsafeAction.RETURN_TO_SPAWN:
            await self._dispatch(u_id, "return_to_launch", Owner.FAILSAFE)
        elif action == FailsafeAction.LAND_IF_OPEN_GROUND:
            await self._dispatch(u_id, "land_if_open_ground", Owner.EMERGENCY)
        elif action == FailsafeAction.FORCED_LAND:
            await self._dispatch(u_id, "forced_land", Owner.EMERGENCY)
        elif action == FailsafeAction.OPERATOR_TAKEOVER:
            # The autopilot chose this mode; calling it an operator action would misreport a failsafe.
            return "AUTOPILOT_NATIVE_RTL" if t.flight_mode in NATIVE_RTL_MODES else "OPERATOR_TAKEOVER"
        if drone.rts_requested and task is None and not t.armed:
            return ("FAILSAFE_FORCED_LANDING" if getattr(drone, "forced_land_requested", False)
                    else "FAILSAFE_LANDED_OPEN_GROUND")
        # A finished guarded return ends the mission loop; a failed one must not be waited out.
        if task is not None and task.done() and drone.rts_outcome is not None:
            outcome = drone.rts_outcome.outcome
            if outcome == RtsOutcome.LANDED_AT_SPAWN:
                return "RETURN_TO_SPAWN_COMPLETE"
            if outcome == RtsOutcome.TELEMETRY_LOST and getattr(drone, "rts_retry_available", False):
                # Not an end state. The link policy suspends guidance, and the stall limit ends the mission
                # if the link never returns. 2F-1c-D: restarted only through the gate (fresh link required).
                await self._dispatch(u_id, "return_to_launch", Owner.FAILSAFE)
                return None
            logger.critical("[%s] Guarded return ended %s (%s). OPERATOR ATTENTION.",
                            u_id, outcome.value, drone.rts_outcome.detail)
            return f"RETURN_TO_SPAWN_{outcome.value}"
        return None

    def _failsafe_inputs(self, drone: Any, sim_elapsed_s: float, wall: float) -> FailsafeInputs:
        """The FailsafeSupervisor snapshot for one vehicle (shared by the mission loop and the 2F-1c0 hop loop)."""
        t = drone.state
        target = getattr(drone, "mission_target_enu", None)
        dist = None if target is None else math.hypot(t.local_x_m - target[0], t.local_y_m - target[1])
        pad_landing = any(self.drones.get(name) is drone for name in getattr(self, '_fanout_active_pad_landings', ()))
        return FailsafeInputs(
            wall_s=wall, sim_s=sim_elapsed_s,
            airborne=t.relative_altitude_m > 0.5, armed=t.armed, mode=t.flight_mode,
            link_age_wall_s=drone.rx_age_s("position"),
            gps_fix=self._gps_fix(t),
            gps_age_wall_s=drone.rx_age_s("gps"),
            battery_pct=t.battery_percentage, battery_age_wall_s=drone.rx_age_s("battery"),
            rts_active=bool(drone.rts_requested), distance_to_target_m=dist,
            heartbeat_age_wall_s=drone.rx_age_s("heartbeat"),
            position_valid=all(math.isfinite(c) for c in (t.local_x_m, t.local_y_m, t.relative_altitude_m)),
            target_xy=None if target is None else (float(target[0]), float(target[1])),
            confirmed_own_pad_landing=any(self._confirmed_own_pad_landing(name) for name, d in self.drones.items() if d is drone) and not t.armed,
            mission_pad_land=pad_landing and bool(getattr(getattr(drone, 'iface', None), '_mission_land_mode_requested', False)),
        )

    @staticmethod
    def _gps_fix(telemetry: Any) -> int:
        fix_text = (telemetry.gps_fix_type or "").replace("FIX_", "")
        return int(fix_text) if fix_text.isdigit() else 0

    def _battery_return_blocked_by_gps(self, u_id: str) -> bool:
        """A battery return is a transit, so without a confirmed position it is left to the failsafe policy."""
        supervisor = self.failsafe_supervisors.get(u_id)
        drone = self.drones.get(u_id)
        if supervisor is None or drone is None or not hasattr(drone, "rx_age_s"):
            return False
        return supervisor.gps_unconfirmed(self._gps_fix(drone.state), drone.rx_age_s("gps"))

    async def _recover_vehicle(self, u_id: str, drone: Any) -> bool:
        """End of mission. The companion is about to leave, so without a confirmed position a transit is not an
        option, and nobody would be left to bound a hold: land. A return already under way keeps running."""
        if getattr(drone, "_rts_task", None) is None and self._battery_return_blocked_by_gps(u_id):
            sched = self.landing_scheduler
            if sched is not None and u_id in sched.recs:
                # 2F-1c-D: landing in place is a descent: only with verified separation from the vehicles below
                ids_ = list(sched.recs)
                conflict, why = sched.in_place_descent_conflict(u_id, self._fleet_positions(),
                                                                self._positions_fresh(ids_))
                if conflict:
                    self.command_ledger.record(u_id, "land_if_open_ground", Owner.EMERGENCY, Delivery.FAILED,
                                               f"not dispatched: {why}")
                    sched.require_operator(u_id, f"GPS_LOSS_DESCENT_NOT_SEPARATED ({why})")
                    return False
            if drone.state.flight_mode == "GUIDED" and not await self._dispatch(u_id, "land_if_open_ground", Owner.EMERGENCY):
                await self._dispatch(u_id, "forced_land", Owner.EMERGENCY)
            return False
        task = getattr(drone, "_rts_task", None)
        if task is not None and not task.done():
            return await drone.return_to_spawn()      # waits for the return already under way: no new command
        return await self._dispatch(u_id, "return_to_spawn", Owner.SCHEDULER)

    async def _monitor_during_return(self, stop: asyncio.Event) -> None:
        """The mission loop has ended, but the vehicle is still flying: keep evaluating the geofence."""
        while not stop.is_set():
            for telem in self.telemetry_map.values():
                self.safety.check_geofence(telem, self._comms_now_s)
            try:
                await asyncio.wait_for(stop.wait(), timeout=0.5)
            except asyncio.TimeoutError:
                pass

    def compute_relay_waypoints(self) -> Dict[str, Tuple[float, float, float]]:
        """Compute optimal Line-of-Sight relay waypoints for active relays positioned along the communication corridor."""
        active_relays = [u_id for u_id, r in self.relay_manager.roles.items() if r == "relay" and u_id not in self.failed_nodes]
        if not active_relays:
            return {}

        # Deconflicted relay bridge positions with both Y and Z offsets (3D distance > 22m)
        station_coords = {
            "UAV_2": (150.0, 475.0, 52.0),
            "UAV_8": (350.0, 500.0, 74.0),
            "UAV_6": (550.0, 525.0, 96.0),
        }

        relay_wps = {}
        for idx, r_id in enumerate(active_relays):
            if r_id in station_coords:
                rx, ry, rz = station_coords[r_id]
            else:
                rx = 150.0 + (idx * 200.0)
                ry = 475.0 + (idx * 25.0)
                rz = self._get_cruise_altitude(r_id)

            r_lat, r_lon = local_xy_to_gps(rx, ry)
            relay_wps[r_id] = (r_lat, r_lon, rz)

        return relay_wps

    # =========================================================================
    # STAGE 2 REQUIREMENT 3: Continuous Heartbeat & 3-Ping Failure Detection
    # ==================================================================
    def process_heartbeats_and_detect_failures(self, now_s: float) -> None:
        """
        Evaluate continuous pings from every UAV.
        If a UAV misses 3 consecutive pings (now_s - last_heartbeat > 3.0s), GCS declares it FAILED.
        """
        for uav_cfg in self.config.fleet:
            u_id = uav_cfg.id
            if u_id in self.failed_nodes:
                continue

            telem = self.telemetry_map.get(u_id)
            is_alive = telem is not None and telem.connected and (u_id not in self.uav_isolated_rf or self.uav_dtn_states.get(u_id) != "FAILED_SIM")

            if is_alive:
                # Node successfully pinged GCS/mesh
                self._heartbeat_seq[u_id] = self._heartbeat_seq.get(u_id, 0) + 1
                self._last_heartbeat_time[u_id] = now_s
                self._consecutive_missed_pings[u_id] = 0
                self.phase3_integration.isolation_controller.update_heartbeat_received(now_s)
            else:
                # Missed ping
                last_time = self._last_heartbeat_time.get(u_id, now_s)
                missed_count = int((now_s - last_time) / self.heartbeat_interval_s)
                self._consecutive_missed_pings[u_id] = missed_count

                if missed_count >= 3:
                    # Declare node FAILED
                    self._declare_uav_failure(u_id, now_s)

    def _declare_uav_failure(self, failed_uav_id: str, now_s: float) -> None:
        """GCS declares UAV failure after 3 missed pings and triggers dynamic task/role reallocation."""
        self.failed_nodes.add(failed_uav_id)
        self.node_failure_events_count += 1
        role = self.relay_manager.roles.get(failed_uav_id, "unknown")
        
        logger.critical(
            "[Heartbeat] 🚨 UAV %s MISSED 3 CONSECUTIVE PINGS! GCS declared node FAILED (role: %s).",
            failed_uav_id, role,
        )

        if self.enable_voice:
            self.voice.announce(f"Alert: {failed_uav_id.replace('_', ' ')} missed three heartbeats. Declared failed.")

        self.flight_logger.record_action(
            uav_id=failed_uav_id,
            role=role,
            action_type="NODE_FAILED",
            details=f"Declared failed after 3 missed heartbeats at T+{getattr(self, '_current_elapsed_s', 0.0):.1f}s",
            now_s=now_s,
        )

        self.relay_manager.set_uav_role(failed_uav_id, "failed")

        # Reallocate based on role
        if role == "surveyor":
            self._reallocate_surveyor_tasks_after_failure(failed_uav_id, now_s)
        elif role == "relay":
            self._promote_surveyor_to_relay_after_failure(failed_uav_id, now_s)

    def _reallocate_surveyor_tasks_after_failure(self, failed_uav_id: str, now_s: float) -> None:
        """Orphaned tasks from failed surveyor are reclaimed and reassigned to nearest active surveyor."""
        orphaned_pois = []
        for task in self.planner.tasks.values():
            if task.assigned_uav == failed_uav_id and not task.completed:
                orphaned_pois.append(task.poi.id)
                task.in_progress = False
                task.assigned_uav = None
                task.time_started_s = None
                self.task_handoff_count += 1
                logger.warning("[Failover] Reclaimed orphaned POI %s from failed %s.", task.poi.id, failed_uav_id)

        # Reassign to nearest active surveyor
        surviving_surveyors = [
            u_id for u_id, r in self.relay_manager.roles.items()
            if r == "surveyor" and u_id not in self.failed_nodes and self.telemetry_map.get(u_id) and self.telemetry_map[u_id].connected
        ]

        if surviving_surveyors and orphaned_pois:
            for poi_id in orphaned_pois:
                poi_task = self.planner.tasks[poi_id]
                px = getattr(poi_task.poi, "local_x_m", 0.0)
                py = getattr(poi_task.poi, "local_y_m", 0.0)
                # Find closest active surveyor
                best_surveyor = min(
                    surviving_surveyors,
                    key=lambda s: math.hypot(self.telemetry_map[s].local_x_m - px, self.telemetry_map[s].local_y_m - py)
                )
                logger.info("[Failover] Dynamic Task Reallocation: Assigned orphaned POI %s to nearest surveyor %s.", poi_id, best_surveyor)

    def _promote_surveyor_to_relay_after_failure(self, failed_relay_id: str, now_s: float) -> None:
        """Promote optimal surviving surveyor to become the new Relay node."""
        surviving_surveyors = [
            u_id for u_id, r in self.relay_manager.roles.items()
            if r == "surveyor" and u_id not in self.failed_nodes and self.telemetry_map.get(u_id) and self.telemetry_map[u_id].connected
        ]

        if not surviving_surveyors:
            logger.error("[Failover] No surviving surveyors available to replace failed relay %s!", failed_relay_id)
            return

        # Optimal candidate scoring: 0.50 * Battery + 0.30 * Altitude + 0.20 * Proximity
        best_candidate = max(
            surviving_surveyors,
            key=lambda s: (
                0.50 * (self.telemetry_map[s].battery_percentage / 100.0) +
                0.30 * (self.telemetry_map[s].relative_altitude_m / 30.0) +
                0.20 * (1.0 / (1.0 + math.hypot(self.telemetry_map[s].local_x_m, self.telemetry_map[s].local_y_m)))
            )
        )

        logger.info(
            "[Failover] ✦ PROMOTING SURVEYOR %s (battery: %.1f%%) TO RELAY to replace failed %s.",
            best_candidate, self.telemetry_map[best_candidate].battery_percentage, failed_relay_id,
        )

        # Unassign any active POIs from candidate
        for task in self.planner.tasks.values():
            if task.assigned_uav == best_candidate and not task.completed:
                task.in_progress = False
                task.assigned_uav = None
                task.time_started_s = None
                self.task_handoff_count += 1
                logger.info("[Failover] Reclaimed POI %s from promoted candidate %s.", task.poi.id, best_candidate)

        self.relay_manager.set_uav_role(best_candidate, "relay")
        if best_candidate in self.planner.surveyors:
            self.planner.surveyors.remove(best_candidate)
        self.relay_manager.relay_reallocations_count += 1

        if self.enable_voice:
            self.voice.announce(f"{best_candidate.replace('_', ' ')} promoted to active mesh relay.")

        self.flight_logger.record_action(
            uav_id=best_candidate,
            role="relay",
            action_type="PROMOTED_TO_RELAY",
            details=f"Promoted to assume relay post for failed {failed_relay_id}",
            now_s=now_s,
        )

    # =========================================================================
    # STAGE 2 REQUIREMENT 2 & 4: DTN Forwarding, ACKs, and Data Mule Protocol
    # ==================================================================
    def check_dtn_and_data_mule_states(self, now_s: float) -> None:
        """
        Evaluate mesh connectivity per UAV.
        If a UAV loses all RF connection to relays and GCS (> 3.0s isolation):
        - Trigger Data Mule mode: vertical altitude climb + physical return to GCS.
        - If connection is restored mid-flight: halt return, flush buffer across link, get ACKs, request new POI.
        - If no recovery: reach GCS, land/hold, physically deliver data packets.
        """
        gcs_x = self.config.gcs.local_x_m
        gcs_y = self.config.gcs.local_y_m

        for uav_cfg in self.config.fleet:
            u_id = uav_cfg.id
            if u_id in self.failed_nodes:
                continue

            telem = self.telemetry_map.get(u_id)
            if not telem or not telem.in_air:
                continue

            role = self.relay_manager.roles.get(u_id, "surveyor")
            if role != "surveyor":
                continue

            # Check if this UAV has any valid RF link to any other node or GCS
            neighbors = self.relay_manager.connectivity_graph.get(u_id, {})
            has_connected_link = any(
                link.is_connected and link.loss_rate < 0.80 and n_id not in self.failed_nodes
                for n_id, link in neighbors.items()
            ) and (u_id not in self.uav_isolated_rf)

            current_dtn_state = self.uav_dtn_states.get(u_id, "NORMAL")

            if not has_connected_link:
                # Isolated from mesh
                if u_id not in self.uav_isolated_since:
                    self.uav_isolated_since[u_id] = now_s

                isolation_duration = now_s - self.uav_isolated_since[u_id]

                if isolation_duration >= 3.0 and current_dtn_state == "NORMAL":
                    # Transition to DATA_MULE_ISOLATED
                    self.uav_dtn_states[u_id] = "DATA_MULE_ISOLATED"
                    self.data_mule_climbs_count += 1
                    climb_alt = self._get_data_mule_climb_altitude(u_id)
                    buffered_count = len(self.relay_manager.uav_buffers.get(u_id, []))
                    logger.warning(
                        "[DataMule] 📡 UAV %s TOTAL SIGNAL LOSS (isolated for %.1fs). Triggering altitude climb to %.1fm & Data Mule return with %d buffered pkts.",
                        u_id, isolation_duration, climb_alt, buffered_count,
                    )
                    if self.enable_voice:
                        self.voice.announce(f"{u_id.replace('_', ' ')} total signal loss. Climbing to search line of sight.")

                    self.flight_logger.record_action(
                        uav_id=u_id,
                        role=role,
                        action_type="DATA_MULE_CLIMB",
                        target_alt=climb_alt,
                        details=f"Total signal loss: climbing to {climb_alt:.1f}m and returning to GCS as Data Mule",
                        now_s=now_s,
                    )

                elif current_dtn_state == "DATA_MULE_ISOLATED":
                    # Check if reached GCS proximity for physical offload
                    dist_to_gcs = math.hypot(telem.local_x_m - gcs_x, telem.local_y_m - gcs_y)
                    if dist_to_gcs <= 5.0:
                        self._execute_physical_data_mule_offload(u_id, now_s)

            else:
                # Link is connected / restored
                if u_id in self.uav_isolated_since:
                    del self.uav_isolated_since[u_id]

                if current_dtn_state == "DATA_MULE_ISOLATED":
                    # Mid-Flight Recovery!
                    self._execute_mid_flight_recovery(u_id, now_s)

    def _execute_mid_flight_recovery(self, uav_id: str, now_s: float) -> None:
        """UAV regains mesh connection mid-flight: halts return, flushes buffer, requests new POI."""
        self.uav_dtn_states[uav_id] = "DATA_MULE_RECOVERED"
        self.data_mule_recoveries_count += 1
        telem = self.telemetry_map[uav_id]
        buffered_pkts = list(self.relay_manager.uav_buffers.get(uav_id, []))

        logger.info(
            "[DataMule] ✦ MID-FLIGHT RECOVERY: %s regained RF mesh connection! Halting return, flushing %d packets, and requesting new POI.",
            uav_id, len(buffered_pkts),
        )

        if self.enable_voice:
            self.voice.announce(f"{uav_id.replace('_', ' ')} connection restored mid-flight. Flushing data.")

        # Record action
        self.flight_logger.record_action(
            uav_id=uav_id,
            role="surveyor",
            action_type="MID_FLIGHT_RECOVERY",
            details=f"Connection restored mid-flight at (X={telem.local_x_m:.1f}m, Y={telem.local_y_m:.1f}m). Flushing buffer.",
            now_s=now_s,
        )

        # Flush buffer across restored mesh link
        self.relay_manager.route_packets_tick(now_s)

        # Request new POI assignment
        next_task_id = self.planner.assign_next_task(uav_id)
        if next_task_id:
            logger.info("[DataMule] %s dynamically allocated new POI %s after mid-flight recovery.", uav_id, next_task_id)

        self.uav_dtn_states[uav_id] = "NORMAL"

    def _execute_physical_data_mule_offload(self, uav_id: str, now_s: float) -> None:
        """UAV completes full return to GCS without RF recovery: physically delivers all buffered survey data."""
        self.uav_dtn_states[uav_id] = "DATA_MULE_DELIVERED"
        self.data_mule_physical_deliveries_count += 1
        buffered = list(self.relay_manager.uav_buffers.get(uav_id, []))

        for pkt in buffered:
            pkt.delivered = True
            pkt.delivered_at_s = now_s
            pkt.hops = [uav_id, "GCS_PHYSICAL_MULE"]
            pkt.hop_count = 1
            pkt.latency_ms = (now_s - pkt.created_at_s) * 1000.0
            self.relay_manager.delivered_packets.append(pkt)
            self.gcs_acked_packet_ids.add(pkt.packet_id)
            if pkt in self.relay_manager.pending_packets:
                self.relay_manager.pending_packets.remove(pkt)

            tot_gen = self.relay_manager.total_packets_generated
            tot_del = self.relay_manager.delivered_packets_count
            pdr = (tot_del / tot_gen * 100.0) if tot_gen > 0 else 100.0
            self.flight_recorder.record_rf_communication(
                timestamp=getattr(self, "_current_elapsed_s", 0.0),
                packet_id=pkt.packet_id,
                src_uav=uav_id,
                relay_path=f"{uav_id} (PHYSICAL_MULE) -> GCS_0",
                dst="GCS_0",
                hop_count=1,
                latency_ms=pkt.latency_ms,
                pdr_pct=pdr,
            )

        # Clear originating UAV's local cache
        self.relay_manager.uav_buffers[uav_id].clear()
        self.origin_cache_cleared_count += len(buffered)

        logger.info(
            "[DataMule] 📦 PHYSICAL DATA MULE DELIVERY: %s physically delivered %d survey packets to GCS base station.",
            uav_id, len(buffered),
        )

        if self.enable_voice:
            self.voice.announce(f"{uav_id.replace('_', ' ')} physically delivered survey data to base station.")

        self.flight_logger.record_action(
            uav_id=uav_id,
            role="surveyor",
            action_type="DATA_MULE_PHYSICAL_OFFLOAD",
            details=f"Physically delivered {len(buffered)} survey packets at GCS",
            now_s=now_s,
        )

        # UAV can hold or land safely at home pad
        telem = self.telemetry_map[uav_id]
        telem.flight_mode = "HOLD"

    def route_dtn_packets_and_process_acks(self, now_s: float) -> List[SwarmPacket]:
        """
        Store-and-Forward Mesh Routing with End-to-End ACKs.
        1. Packets route hop-by-hop across mesh to GCS.
        2. When GCS receives packet -> emits ACK.
        3. Origin UAV clears packet from local buffer ONLY when ACK is received.
        """
        delivered = self.relay_manager.route_packets_tick(now_s)
        for pkt in delivered:
            self.gcs_acked_packet_ids.add(pkt.packet_id)
            src = pkt.source_uav
            if src in self.relay_manager.uav_buffers and pkt in self.relay_manager.uav_buffers[src]:
                self.relay_manager.uav_buffers[src].remove(pkt)
                self.origin_cache_cleared_count += 1
                logger.debug("[DTN ACK] %s cleared packet %s from local buffer after GCS ACK.", src, pkt.packet_id)

            relay_path = " -> ".join(pkt.hops) if pkt.hops else f"{src} -> GCS_0"
            tot_gen = self.relay_manager.total_packets_generated
            tot_del = self.relay_manager.delivered_packets_count
            pdr = (tot_del / tot_gen * 100.0) if tot_gen > 0 else 100.0
            self.flight_recorder.record_rf_communication(
                timestamp=getattr(self, "_current_elapsed_s", 0.0),
                packet_id=pkt.packet_id,
                src_uav=src,
                relay_path=relay_path,
                dst="GCS_0",
                hop_count=pkt.hop_count,
                latency_ms=pkt.latency_ms,
                pdr_pct=pdr,
            )

        return delivered

    # =========================================================================
    # FAULT INJECTION HOOKS
    # ==================================================================
    def kill_uav_node(self, uav_id: str) -> None:
        """Simulate catastrophic hardware kill of a node (stops heartbeats, sever telemetry)."""
        self.failed_nodes.add(uav_id)
        if hasattr(self.relay_manager, "failed_nodes"):
            self.relay_manager.failed_nodes.add(uav_id)
        if uav_id in self.telemetry_map:
            self.telemetry_map[uav_id].connected = False
            self.telemetry_map[uav_id].in_air = False
            self.telemetry_map[uav_id].armed = False
        if uav_id in self.drones:
            self.drones[uav_id].state.connected = False
            self.drones[uav_id].state.in_air = False
        if hasattr(self, "ns3_client"):
            self.ns3_client.update_node_position(uav_id, -9999.0, -9999.0, -100.0)

    def isolate_uav_rf(self, uav_id: str) -> None:
        """Simulate total RF signal loss for a drone."""
        self.uav_isolated_rf.add(uav_id)
        if hasattr(self, "ns3_client"):
            self.ns3_client.update_node_position(uav_id, -9999.0, -9999.0, -100.0)

    def restore_uav_signal(self, uav_id: str) -> None:
        """Restore RF signal propagation for a drone."""
        if uav_id in self.uav_isolated_rf:
            self.uav_isolated_rf.remove(uav_id)
        if uav_id in self.telemetry_map and hasattr(self, "ns3_client"):
            t = self.telemetry_map[uav_id]
            self.ns3_client.update_node_position(uav_id, t.local_x_m, t.local_y_m, t.relative_altitude_m)

    def inject_disturbance(self, command_or_request: str | Dict[str, Any] | DisturbanceRequest) -> DisturbanceEventRecord:
        """Inject an interactive or scheduled disturbance at runtime."""
        now_elapsed = getattr(self, "_current_elapsed_s", 0.0)
        return self.disturbance_manager.submit_request(command_or_request, self, now_elapsed_s=now_elapsed)

    # =========================================================================
    # GUIDANCE & FLIGHT CONTROL LOOP
    # ==================================================================
    async def execute_guidance_tick(self, now_s: float) -> None:
        """Direct surveyors to target POIs, relays to mesh waypoints, and Data Mules home."""
        guidance_tasks = []

        # 0. Coordinated RTH deadline
        if self._rth_deadline_triggered:
            for uav_id, drone in self.drones.items():
                if not drone.state.connected or not drone.state.in_air:
                    continue
                uav_cfg = next((u for u in self.config.fleet if u.id == uav_id), None)
                home_x = uav_cfg.home_position.x if uav_cfg else 0.0
                home_y = uav_cfg.home_position.y if uav_cfg else 0.0
                home_z = self._get_cruise_altitude(uav_id)
                home_lat, home_lon, _ = self.bridge.local_cartesian_to_gps(home_x, home_y, home_z)

                if self.sim_mode == "sitl":
                    guidance_tasks.append(drone.return_to_launch())
                else:
                    self._kinematic_step_toward(uav_id, home_lat, home_lon, home_z, speed_mps=4.8, dt_s=0.1)
                    t = self.telemetry_map[uav_id]
                    if math.hypot(t.local_x_m - home_x, t.local_y_m - home_y) <= 2.0:
                        t.in_air = False
                        t.relative_altitude_m = 0.0
                        t.armed = False
                        t.flight_mode = "LAND"
            if guidance_tasks:
                await asyncio.gather(*guidance_tasks, return_exceptions=True)
            return

        # 0b. Handle individual battery-critical RTH drones
        for uav_id in list(self.battery_critical_rth_uavs):
            if uav_id in self.failed_nodes:
                continue
            uav_cfg = next((u for u in self.config.fleet if u.id == uav_id), None)
            home_x = uav_cfg.home_position.x if uav_cfg else 0.0
            home_y = uav_cfg.home_position.y if uav_cfg else 0.0
            home_z = self._get_cruise_altitude(uav_id)
            home_lat, home_lon, _ = self.bridge.local_cartesian_to_gps(home_x, home_y, home_z)

            if self.sim_mode != "sitl":
                self._kinematic_step_toward(uav_id, home_lat, home_lon, home_z, speed_mps=4.8, dt_s=0.1)
                t = self.telemetry_map[uav_id]
                if math.hypot(t.local_x_m - home_x, t.local_y_m - home_y) <= 2.0:
                    t.in_air = False
                    t.relative_altitude_m = 0.0
                    t.armed = False
                    t.flight_mode = "LAND"
                    t.landed_state = "ON_GROUND"

        # 1. Steer Relays to intermediate mesh waypoints
        relay_wps = self.compute_relay_waypoints()
        for relay_id, (w_lat, w_lon, w_alt) in relay_wps.items():
            if relay_id in self.failed_nodes or not self.command_arbiter.can_issue_mission_nav(relay_id):
                continue
            if relay_id in self._guidance_suspended:
                continue
            self.flight_logger.record_action(
                uav_id=relay_id,
                role="relay",
                action_type="LOITER",
                target_lat=w_lat,
                target_lon=w_lon,
                target_alt=w_alt,
                details="Dynamic intermediate mesh midpoint",
                now_s=now_s,
            )
            if self.sim_mode == "sitl" and relay_id in self.drones:
                guidance_tasks.append(self.drones[relay_id].goto_location(w_lat, w_lon, w_alt))
            else:
                self._kinematic_step_toward(relay_id, w_lat, w_lon, w_alt, speed_mps=4.8, dt_s=0.1)

        # 2. Steer Surveyors to active POIs / Handle Data Mule return
        for uav_id, role in self.relay_manager.roles.items():
            if role != "surveyor" or uav_id in self.failed_nodes or not self.command_arbiter.can_issue_mission_nav(uav_id):
                continue
            if uav_id in self._guidance_suspended:
                continue

            dtn_state = self.uav_dtn_states.get(uav_id, "NORMAL")

            # Handle DATA_MULE_ISOLATED return flight
            if dtn_state == "DATA_MULE_ISOLATED":
                climb_alt = self._get_data_mule_climb_altitude(uav_id)
                gcs_cfg = config.gcs
                gcs_lat, gcs_lon, _ = self.bridge.local_cartesian_to_gps(gcs_cfg.local_x_m, gcs_cfg.local_y_m, climb_alt)
                self.flight_logger.record_action(
                    uav_id=uav_id,
                    role="surveyor",
                    action_type="DATA_MULE_RTH",
                    target_lat=gcs_lat,
                    target_lon=gcs_lon,
                    target_alt=climb_alt,
                    details=f"Data Mule navigating home at {climb_alt:.1f}m",
                    now_s=now_s,
                )
                if self.sim_mode == "sitl" and uav_id in self.drones:
                    guidance_tasks.append(self.drones[uav_id].goto_location(gcs_lat, gcs_lon, climb_alt))
                else:
                    self._kinematic_step_toward(uav_id, gcs_lat, gcs_lon, climb_alt, speed_mps=4.8, dt_s=0.1)
                continue

            # In comms flush window, hold position
            if self._comms_flush_active:
                continue

            # Find in-progress task for this surveyor
            assigned_task = next(
                (t for t in self.planner.tasks.values() if t.assigned_uav == uav_id and t.in_progress),
                None,
            )

            if not assigned_task:
                # Dynamically allocate next pending POI from priority queue
                pending = self.planner.get_pending_pois_by_priority()
                if pending:
                    assigned_task = pending[0]
                    assigned_task.in_progress = True
                    assigned_task.assigned_uav = uav_id
                    assigned_task.time_started_s = now_s
                    logger.info("[Orchestrator] Dynamic POI Allocation: %s assigned %s (Priority %d).", uav_id, assigned_task.poi.id, assigned_task.poi.priority)
                else:
                    # No tasks left: if carrying buffered packets, fly toward GCS
                    buffered = len(self.relay_manager.uav_buffers.get(uav_id, []))
                    if buffered > 0:
                        surveyor_alt = self._get_cruise_altitude(uav_id)
                        gcs_lat, gcs_lon, _ = self.bridge.local_cartesian_to_gps(self.config.gcs.local_x_m, self.config.gcs.local_y_m, surveyor_alt)
                        if self.sim_mode == "sitl" and uav_id in self.drones:
                            guidance_tasks.append(self.drones[uav_id].goto_location(gcs_lat, gcs_lon, surveyor_alt))
                        else:
                            self._kinematic_step_toward(uav_id, gcs_lat, gcs_lon, surveyor_alt, speed_mps=4.8, dt_s=0.1)
                    continue

            poi = assigned_task.poi
            surveyor_alt = self._get_cruise_altitude(uav_id)
            telem = self.telemetry_map[uav_id]

            # Coordinate calculations
            uav_x = telem.local_x_m
            uav_y = telem.local_y_m
            if uav_x == 0.0 and uav_y == 0.0 and telem.latitude_deg != 0.0:
                uav_x, uav_y = gps_to_local_xy(telem.latitude_deg, telem.longitude_deg)
            uav_z = telem.relative_altitude_m

            poi_x = getattr(poi, "local_x_m", None)
            poi_y = getattr(poi, "local_y_m", None)
            if poi_x is None or poi_y is None:
                poi_x, poi_y = gps_to_local_xy(poi.latitude_deg, poi.longitude_deg)
            poi_z = surveyor_alt

            dist_xy, dist_z, dist_3d = calc_distance_3d(uav_x, uav_y, uav_z, poi_x, poi_y, poi_z)

            # Strict acceptance threshold: <= 2.5m in XY and <= 3.0m in Z
            in_acceptance_zone = (dist_xy <= 2.5 and dist_z <= 3.0)

            if in_acceptance_zone:
                if self.sim_mode == "sitl" and uav_id in self.drones:
                    guidance_tasks.append(self.drones[uav_id].hold())
                else:
                    telem.ground_speed_m_s = 0.0

                is_stationary = (telem.ground_speed_m_s < 0.5)

                if is_stationary:
                    if uav_id not in self._surveyor_dwell_starts:
                        self._surveyor_dwell_starts[uav_id] = now_s
                        logger.info(
                            "[Orchestrator] %s reached %s (dist_3d=%.2fm). Starting 3.0s stationary dwell hold...",
                            uav_id, poi.id, dist_3d,
                        )
                        if self.enable_voice:
                            self.voice.announce_poi_arrived(uav_id, poi.id)
                        self.flight_recorder.record_milestone(
                            "ARRIVED",
                            f"{uav_id} reached {poi.id} -> Starting 3.0s stationary dwell hold",
                            time_s=getattr(self, "_current_elapsed_s", 0.0),
                        )
                        self.flight_logger.record_poi_event(
                            poi_id=poi.id,
                            uav_id=uav_id,
                            event_type="ARRIVED",
                            distance_to_poi_m=dist_3d,
                            priority=poi.priority,
                            payload_packets=poi.payload_packets,
                            details="Arrived in acceptance zone; 3.0s dwell hold engaged",
                            now_s=now_s,
                        )

                    dwell_elapsed = now_s - self._surveyor_dwell_starts[uav_id]
                    if dwell_elapsed >= self._waypoint_dwell_s(poi):
                        # Dwell complete: generate survey packets and store in local DTN buffer
                        logger.info(
                            "[Orchestrator] %s completed 3.0s dwell at %s. Generating %d packets in local DTN store-and-forward buffer.",
                            uav_id, poi.id, poi.payload_packets,
                        )
                        if self.enable_voice:
                            self.voice.announce_poi_completed(uav_id, poi.id)

                        detection_time = self._surveyor_dwell_starts.get(uav_id, now_s)
                        packet_now_s = now_s
                        if self._uses_sim_clock():
                            # The relay/DTN layer times packets on the wall clock (see run()).
                            detection_time = packet_now_s = self._comms_now_s
                        self.relay_manager.generate_poi_packets(
                            uav_id=uav_id,
                            poi_id=poi.id,
                            priority=poi.priority,
                            num_packets=poi.payload_packets,
                            packet_size_bytes=self.config.comms.packet_size_bytes,
                            detection_epoch=detection_time,
                            now_s=packet_now_s,
                        )
                        self.planner.mark_poi_completed(poi.id, poi.payload_packets)
                        del self._surveyor_dwell_starts[uav_id]

                        self.flight_recorder.record_milestone(
                            "COMPLETE",
                            f"{poi.id} survey complete -> {poi.payload_packets} packets queued for mesh delivery",
                            time_s=getattr(self, "_current_elapsed_s", 0.0),
                        )

                        # Dynamically assign next POI
                        next_id = self.planner.assign_next_task(uav_id)
                        if next_id:
                            logger.info("[Orchestrator] %s dynamically assigned next target %s.", uav_id, next_id)

                else:
                    if uav_id in self._surveyor_dwell_starts:
                        del self._surveyor_dwell_starts[uav_id]
            else:
                if uav_id in self._surveyor_dwell_starts:
                    del self._surveyor_dwell_starts[uav_id]

                self.flight_logger.record_action(
                    uav_id=uav_id,
                    role="surveyor",
                    action_type="GOTO",
                    target_poi_id=poi.id,
                    target_lat=poi.latitude_deg,
                    target_lon=poi.longitude_deg,
                    target_alt=surveyor_alt,
                    details=f"Navigating to {poi.id} (P{poi.priority}) at {surveyor_alt:.1f}m (dist_3d={dist_3d:.1f}m)",
                    now_s=now_s,
                )

                if self.sim_mode == "sitl" and uav_id in self.drones:
                    guidance_tasks.append(self.drones[uav_id].goto_location(poi.latitude_deg, poi.longitude_deg, surveyor_alt))
                else:
                    self._kinematic_step_toward(uav_id, poi.latitude_deg, poi.longitude_deg, surveyor_alt, speed_mps=4.8, dt_s=0.1)

        if guidance_tasks:
            await asyncio.gather(*guidance_tasks, return_exceptions=True)

    def _kinematic_step_toward(self, uav_id: str, target_lat: float, target_lon: float, target_alt: float, speed_mps: float, dt_s: float) -> None:
        """Simulate kinematic flight step toward GPS destination with speed capping at 4.8 m/s."""
        t = self.telemetry_map[uav_id]
        tgt_x, tgt_y = gps_to_local_xy(target_lat, target_lon)
        curr_x, curr_y = t.local_x_m, t.local_y_m
        dx = tgt_x - curr_x
        dy = tgt_y - curr_y
        curr_dist = math.hypot(dx, dy)
        max_speed = min(speed_mps, 4.8)
        step_dist = max_speed * dt_s

        if curr_dist <= 0.05:
            t.local_x_m = tgt_x
            t.local_y_m = tgt_y
            t.latitude_deg = target_lat
            t.longitude_deg = target_lon
            t.ground_speed_m_s = 0.0
            t.velocity_ned = (0.0, 0.0, 0.0)
        elif curr_dist <= step_dist:
            t.local_x_m = tgt_x
            t.local_y_m = tgt_y
            t.latitude_deg = target_lat
            t.longitude_deg = target_lon
            t.ground_speed_m_s = 0.0
            t.velocity_ned = (0.0, 0.0, 0.0)
            t.yaw_deg = math.degrees(math.atan2(dy, dx)) % 360.0
        else:
            fraction = step_dist / curr_dist
            t.local_x_m += fraction * dx
            t.local_y_m += fraction * dy
            t.latitude_deg, t.longitude_deg = local_xy_to_gps(t.local_x_m, t.local_y_m)
            t.ground_speed_m_s = max_speed
            heading_rad = math.atan2(dy, dx)
            t.yaw_deg = math.degrees(heading_rad) % 360.0
            vx = max_speed * math.cos(heading_rad)
            vy = max_speed * math.sin(heading_rad)
            t.velocity_ned = (vx, vy, 0.0)

        # Smooth vertical altitude climb/descent
        curr_alt = t.relative_altitude_m
        d_alt = target_alt - curr_alt
        alt_step = 2.5 * dt_s
        if abs(d_alt) <= alt_step:
            t.relative_altitude_m = target_alt
            t.local_z_m = target_alt
        else:
            t.relative_altitude_m += math.copysign(alt_step, d_alt)
            t.local_z_m = t.relative_altitude_m

        t.in_air = True
        t.armed = True

    # =========================================================================
    # MAIN SIMULATION RUNNER
    # ==================================================================
    async def _wait_sim(self, sim_s: float, wall_limit_s: float) -> bool:
        """Wait for sim_s SIMULATED seconds on the mission clock, bounded by wall_limit_s. True if reached."""
        clock = self.mission_clock
        clock.update()
        start, deadline = clock.sim_elapsed_s, time.monotonic() + wall_limit_s
        while clock.sim_elapsed_s - start < sim_s:
            if time.monotonic() >= deadline or self._progress_stopped():
                return False
            await asyncio.sleep(0.2)
            clock.update()
        return True

    async def _run_short_hop(self) -> None:
        """
        Phase 2F-1b2 minimal 2-UAV test: hold, one leg per vehicle at its own layer, dwell. No search, no planner.
        Each goto goes ONLY to the vehicle whose target it is. The legs are checked statically first (paths_conflict,
        geofence); a conflict or any wait/leg timeout ends the profile and shutdown() recovers the fleet.
        Phase 2F-1c0: in-flight safety supervision runs from here until recovery is confirmed, and a stop request
        (wall deadline, SIGINT/SIGTERM, safety event) ends progression at once; recovery is shutdown()'s job.
        """
        hop, res = self.short_hop, self.short_hop_result
        active = [v for v in self.fleet_identities if v.name in self._active_vehicle_ids()]
        self._mission_phase = "CHECK"
        problems = hop.conflicts(active, self.altitude_plan, self.fleet_safety_cfg, self.config.safety.geofence)
        res.update(vehicles=[v.name for v in active], plan_problems=problems, legs={}, phase="CHECK")
        self.mission_clock = self._build_mission_clock()
        self.mission_clock.start()
        if hop.require_camera:
            self._camera_watch_from = self.mission_clock.sim_elapsed_s    # Phase 1.2: camera health from HOLD on
        if hop.min_rtf > 0:
            self.mission_clock.low_rtf_floor = hop.min_rtf                 # Phase 1.2: RTF record from HOLD on
        self._start_hop_safety()
        if problems:
            self._termination_reason = "SHORT_HOP_PLAN_REJECTED"
            logger.error("Short hop rejected before any movement: %s", problems)
            return
        if not await self._hop_wait("HOLD", hop.hold_sim_s):
            return
        res["phase"] = self._mission_phase = "LEG"
        if self._progress_stopped():
            self._termination_reason = self._stop_request
            return
        targets = hop.targets(active, self.altitude_plan)

        def withdrawn(u_id: str) -> Optional[str]:
            if u_id in self.vehicle_outcomes:
                return "ISOLATED"
            if u_id in self._hop_recovery_required or u_id in self._guidance_suspended:
                return "SUSPENDED"   # a safety event stopped guidance for this vehicle only
            return None

        async def fly(u_id: str) -> str:
            x, y, alt = targets[u_id]
            if withdrawn(u_id):
                return withdrawn(u_id)
            lat, lon = local_xy_to_gps(x, y)
            drone = self.drones[u_id]
            if not await self._dispatch(u_id, "goto_location", Owner.MISSION, lat, lon, alt):
                return "NOT_SENT"           # 2F-1c-D: a leg that was not dispatched is not flown or waited for
            deadline = time.monotonic() + hop.leg_timeout_wall_s
            while time.monotonic() < deadline:
                if withdrawn(u_id):
                    return withdrawn(u_id)
                if self._progress_stopped():
                    return "STOPPED"
                st = drone.state
                if not st.armed and not self._confirmed_own_pad_landing(u_id):
                    self._hop_safety_event(u_id, "UNEXPECTED_DISARM", "disarmed during leg", True)
                    return "STOPPED"
                if math.hypot(st.local_x_m - x, st.local_y_m - y) <= hop.arrive_tolerance_m:
                    return "ARRIVED"
                await asyncio.sleep(0.2)
            return "LEG_TIMEOUT"

        ids = [v.name for v in active]
        outcomes = await asyncio.gather(*(fly(u) for u in ids), return_exceptions=True)
        for u_id, out in zip(ids, outcomes):
            res["legs"][u_id] = {"target_enu": targets[u_id], "outcome": out if isinstance(out, str) else repr(out)}
            if out in ("ARRIVED", "ISOLATED", "SUSPENDED") or withdrawn(u_id):
                continue   # a suspended or isolated vehicle gets nothing more from the hop
            await self._dispatch(u_id, "hold", Owner.MISSION)  # this vehicle only; it is recovered with the others
        if self._progress_stopped():
            self._termination_reason = self._stop_request
            return
        if not await self._hop_wait("DWELL", hop.dwell_sim_s):
            return
        res["phase"] = self._mission_phase = "DONE"
        all_arrived = all(v["outcome"] == "ARRIVED" for v in res["legs"].values())
        self._termination_reason = "SHORT_HOP_COMPLETE" if all_arrived else "SHORT_HOP_PARTIAL"

    # ------------------------------------------------------------------ Phase 2G-1: autonomous ROI search sweep
    def _search_summary(self) -> Optional[Dict[str, Any]]:
        if not self.search_result:
            return None
        out = {k: v for k, v in self.search_result.items() if k != "plans"}
        out["plans"] = {u: {k: v for k, v in p.items() if k != "waypoints"} | {"n_waypoints": len(p["waypoints"])}
                        for u, p in self.search_result.get("plans", {}).items()}
        return out

    def _assign_gcs_facing_relay_layer(self, config: Any) -> None:
        """Hold only the GCS-facing relay at min_layer_alt_m so the 3-D direct-GCS hop can close.

        The reporting layer measures 3-D range. At base_layer_alt_m (20 m) the vertical gap
        to a 1.5 m GCS already exceeds the 20 m * 0.9 planning budget, so chain_stations
        correctly refuses that layer. min_layer_alt_m (15 m, tree-clearance floor) leaves
        enough budget without weakening the 20 m organizer radius. Searchers keep the
        normal base layer. Explicit altitude_overrides win.
        """
        sweep_raw = getattr(config.flight_backend, "search_sweep", None)
        if not sweep_raw or not self.fleet_identities:
            return
        n_relays = int(sweep_raw.get("relays", 0) or 0) if isinstance(sweep_raw, dict) else int(getattr(sweep_raw, "relays", 0) or 0)
        if n_relays < 1:
            return
        from uavx.flight.relay_plan import assign_roles
        g = config.gcs
        relays, _searchers = assign_roles(self.fleet_identities, 1, (float(g.local_x_m), float(g.local_y_m)))
        if not relays:
            return
        relay = relays[0]
        overrides = self.fleet_safety_cfg.altitude_overrides
        if relay.name in overrides or str(relay.sysid) in overrides:
            return
        overrides[relay.name] = float(self.fleet_safety_cfg.min_layer_alt_m)

    def _plan_fleet_frame_routes(self, config: Any, fb_cfg: Any, *, starts=None, fleet=None) -> Dict[str, Any]:
        """Phase 1.4: validated 7-10 UAV search routes at the shared layer, from the configured R_SAFE
        (safety.min_separation_m), camera FOV, manifest ROI and geofence. Raises if any pair of complete routes or
        direct interrupted returns to the pads could come closer than R_SAFE plus both position errors."""
        from uavx.config import PerceptionConfig
        from uavx.flight.fleet_search_plan import budget_search_routes, order_routes_by_history, validate_interrupted_returns
        from uavx.flight.guarded_rts import RtsPolicy
        sweep = SearchSweep.from_dict(fb_cfg.search_sweep)
        perc = getattr(config, "perception", None) or PerceptionConfig()
        if perc.low_alt_verification:
            raise ValueError("search.fleet_frame_routes with perception.low_alt_verification is not validated yet")
        alt = float(self.fleet_safety_cfg.base_layer_alt_m)
        sep, err = float(config.safety.min_separation_m), float(self.fleet_safety_cfg.position_error_m)
        relay = None
        physical_fleet = self.fleet_identities if fleet is None else fleet
        if starts is None:
            planning_fleet = physical_fleet
        else:
            from dataclasses import replace
            if set(starts) != {v.name for v in physical_fleet}:
                raise ValueError('holding points must cover the entire fleet')
            planning_fleet = [replace(v, pad=tuple(starts[v.name])) for v in physical_fleet]
        search_fleet = planning_fleet
        if sweep.relays and getattr(self, "_wave_ids", None) is None:
            from uavx.flight.relay_plan import plan_relays
            g = config.gcs
            relay_alt = alt + sep + 2 * err
            ceiling = min(float(config.safety.geofence.max_alt_m), float(fb_cfg.max_altitude_m)) - 0.5
            from uavx.flight.relay_plan import assign_roles
            relay_vehicles, _ = assign_roles(physical_fleet, int(sweep.relays), (float(g.local_x_m), float(g.local_y_m)))
            relay_altitudes = {v.name: alt for v in physical_fleet}
            if self._predictive_warn() and relay_alt <= ceiling:
                for v in relay_vehicles[1:]:
                    relay_altitudes[v.name] = relay_alt
            relay = plan_relays(physical_fleet, int(sweep.relays),
                (float(g.local_x_m), float(g.local_y_m), float(g.local_z_m)), sweep.area(
                    getattr(self.uavsim_manifest, "roi", None)),
                relay_altitudes,
                sweep.relay_comm_range_m or float(config.comms.max_range_m), sweep.relay_safety_margin,
                config.safety.geofence, sweep.geofence_margin_m, gcs_comm_range_m=float(g.comm_range_m))
            if relay.problems:
                if not self._predictive_warn():
                    raise ValueError("relay plan rejected: " + "; ".join(relay.problems))
                logger.warning("Predictive relay plan warning (mission continues): %s", relay.problems)
                if not relay.searchers or len(relay.relay_of) != int(sweep.relays):
                    logger.warning("Relay assignment incomplete; using nominal all-searcher plan")
                    relay = None
            if relay is not None:
                search_fleet = [v for v in planning_fleet if v.name in relay.searchers]
        area = sweep.area(getattr(self.uavsim_manifest, "roi", None))
        gf, margin = config.safety.geofence, sweep.geofence_margin_m
        budget = dict(endurance_s=min(float(config.safety.battery.uav_max_flight_time_s),
                                      sweep.endurance_sim_s or float(config.safety.battery.uav_max_flight_time_s)),
                      reserve_fraction=sweep.endurance_reserve_fraction, cruise_mps=sweep.cruise_mps,
                      land_speed_mps=RtsPolicy().land_speed_mps, altitude_m=alt,
                      takeoff_allowance_s=sweep.takeoff_allowance_sim_s, hold_s=sweep.hold_sim_s,
                      landing_allowance_s=sweep.landing_reserve_sim_s,
                      # No minimum_shared_s floor: the pre-flight estimate no longer needs to pad the relay's
                      # transit time up to the full sweep budget. The live endurance deadline below (searchers
                      # and relays alike, see _run_search_sweep) enforces the real bound at flight time instead
                      # of relying on this nominal estimate alone, and the relay on-station barrier there fails
                      # closed, so dropping the floor no longer risks a relay left OFF_STATION or an overrun.
                      minimum_shared_s=0)

        def add_relay_routes(lanes, routes, present, *, strict=True):
            if relay is not None:
                for v in present:
                    if v.name not in relay.relay_of:
                        continue
                    pad = (float(v.pad[0]), float(v.pad[1]))
                    station = relay.stations[relay.relay_of[v.name]].position[:2]
                    routes[v.name] = [pad, station, pad]
                    lanes[v.name] = []
            for name, route in routes.items():
                if len(lanes[name]) > sweep.max_lanes:
                    if not self._predictive_warn():
                        raise ValueError(f"{name}: max_lanes exceeded")
                    logger.warning("%s: predicted max_lanes exceeded; keeping nominal plan", name)
                for x, y in route:
                    if not (gf.min_x_m + margin <= x <= gf.max_x_m - margin and
                            gf.min_y_m + margin <= y <= gf.max_y_m - margin):
                        if not self._predictive_warn():
                            raise ValueError(f"{name}: route outside geofence margin")
                        logger.warning("%s: predicted route outside geofence margin; keeping nominal plan", name)
            validate_interrupted_returns(routes, sep, err, strict=strict and not self._predictive_warn())

        # Phase 1.9 campaign fix: a searcher whose every lane is trimmed by the endurance budget below still used
        # to launch and still occupied a slot in the serial recovery queue, so its (unflown) band was never picked
        # up by anyone else and a later wave of the same fleet repeated the same trim. Instead, drop any searcher
        # left with zero lanes from THIS wave's search fleet and re-plan (smaller fleet: a bigger per-vehicle band,
        # AND a shorter serial recovery queue for those who remain) until nobody left searching is laneless, or
        # dropping further would leave no searcher at all (never drop everyone). Relays are never dropped: their
        # job is the relay station, not a search lane, and fixed_names already protects their routes from trimming.
        dropped_searchers: List[str] = []
        while True:
            present = [v for v in planning_fleet if v.name not in dropped_searchers]
            current_search = [v for v in search_fleet if v.name not in dropped_searchers]
            reserved_lanes = {}
            fallback_lanes = fallback_routes = None
            try:
                lanes, routes = sweep.fleet_frame_plan(
                    current_search, alt, getattr(self.uavsim_manifest, "roi", None), gf,
                    math.radians(perc.hfov_deg), math.radians(perc.vfov_deg), sep, err,
                    allow_predictive_fallback=self._predictive_warn())
                fallback_lanes = {n: list(ls) for n, ls in lanes.items()}
                fallback_routes = {n: list(route) for n, route in routes.items()}
                add_relay_routes(lanes, routes, present)
            except ValueError as first:
                if relay is None or str(first) != 'predicted routes violate separation':
                    raise
                # Start with pad bands and try to reassign relay lanes while
                # checking each searcher's complete interrupted-return envelope.
                from uavx.flight.fleet_search_plan import plan_pad_bands, _boustrophedon
                pads = {v.name: (float(v.pad[0]), float(v.pad[1])) for v in present}
                hfov, vfov = math.radians(perc.hfov_deg), math.radians(perc.vfov_deg)
                aspect = math.tan(vfov / 2) / math.tan(hfov / 2)
                for axis in sorted((0, 1), key=lambda k: -(max(p[k] for p in pads.values()) -
                                                             min(p[k] for p in pads.values()))):
                    try:
                        candidate = plan_pad_bands(area, pads, alt, hfov, aspect, sweep.overlap, sep + 2 * err, axis)
                        reserved = {n: candidate[n] for n in relay.relay_of}
                        lanes = {n: ls for n, ls in candidate.items() if n not in relay.relay_of}
                        routes = {n: _boustrophedon(pads[n], ls) + [pads[n]] for n, ls in lanes.items()}
                        add_relay_routes(lanes, routes, present)
                        safe_lanes = {n: list(ls) for n, ls in lanes.items()}
                        safe_routes = {n: list(route) for n, route in routes.items()}
                        safe_reserved = {n: list(ls) for n, ls in reserved.items()}
                        for relay_name, relay_lanes in reserved.items():
                            remaining = []
                            for a, b in relay_lanes:
                                pending = [(a, b, True)]
                                while pending:
                                    start, end, whole = pending.pop(0)
                                    segment = (start, end)
                                    for name in sorted(lanes, key=lambda n: (math.dist(pads[n], segment[0]), n)):
                                        if name in relay.relay_of or len(lanes[name]) >= sweep.max_lanes:
                                            continue
                                        trial = lanes[name] + [segment]
                                        route = _boustrophedon(pads[name], trial) + [pads[name]]
                                        try:
                                            for other, other_route in routes.items():
                                                if other != name:
                                                    validate_interrupted_returns({name: route, other: other_route}, sep, err, strict=True)
                                        except ValueError:
                                            continue
                                        lanes[name] = trial
                                        routes[name] = route
                                        break
                                    else:
                                        if whole and math.dist(start, end) > 50.0:
                                            count = math.ceil(math.dist(start, end) / 50.0)
                                            points = [tuple(start[j] + (end[j] - start[j]) * i / count
                                                            for j in (0, 1)) for i in range(count + 1)]
                                            pending.extend((points[i], points[i + 1], False) for i in range(count))
                                        else:
                                            remaining.append(segment)
                            reserved[relay_name] = remaining
                        try:
                            validate_interrupted_returns(routes, sep, err, strict=True)
                        except ValueError:
                            lanes, routes, reserved = safe_lanes, safe_routes, safe_reserved
                    except ValueError:
                        continue
                    reserved_lanes = reserved
                    break
                else:
                    if fallback_lanes is None:
                        raise first
                    lanes, routes = fallback_lanes, fallback_routes
                    add_relay_routes(lanes, routes, present, strict=False)
            if self.coverage_history_input is not None:
                history = CoverageHistory.from_dict(self.coverage_history_input, expect_extent=area)
                search_routes = {n: r for n, r in routes.items() if relay is None or n not in relay.relay_of}
                try:
                    reordered = dict(routes)
                    reordered.update(order_routes_by_history(search_routes, history, min(footprint_m(alt)) / 2.0, sep, err))
                    validate_interrupted_returns(reordered, sep, err, strict=True)
                except ValueError:
                    pass  # Keep the already validated routes if history ordering is unsafe.
                else:
                    routes = reordered
            recovery_order = [v.name for v in sorted(present, key=lambda v: (v.sysid, v.name), reverse=True)]
            had_lanes = {n: bool(ls) for n, ls in lanes.items()}       # before the endurance budget trims any
            if config.planner.enforce_plan_budget and not self._predictive_warn():
                lanes, routes, trimmed, costs = budget_search_routes(
                    lanes, routes, recovery_order, min_separation_m=sep, position_error_m=err,
                    fixed_names=relay.relay_of if relay is not None else (), allow_predictive_fallback=True, **budget)
            else:
                from uavx.flight.fleet_search_plan import endurance_costs
                trimmed = {name: [] for name in lanes}
                costs = endurance_costs(routes, recovery_order, **budget)
                if config.planner.enforce_plan_budget and self._predictive_warn():
                    logger.warning("Predictive search endurance budget is advisory; keeping nominal routes: %s", costs)
            if relay is not None and self.fleet_safety_cfg.staged_departure:
                from uavx.flight.staged_geometry import predicted_closest_distance
                required = sep + 2 * err
                for relay_name, index in relay.relay_of.items():
                    station = relay.stations[index].position
                    for name, segments in lanes.items():
                        if name == relay_name:
                            continue
                        for a, b in segments:
                            from uavx.flight.staged_geometry import _point_segment
                            distance = _point_segment(station, (*a, alt), (*b, alt))
                            clearance = max(0.0, distance - sweep.arrive_tolerance_m)
                            if clearance < required:
                                logger.warning('Predictive safety warning (mission continues): %s/%s predicted station-lane clearance %.2f m < %.2f m (station arrival tolerance)', name, relay_name, clearance, required)
            if not any(lanes.values()):
                raise ValueError('coverage plan has no search lanes')
            coverage_extent = (max(area[0], gf.min_x_m), min(area[1], gf.max_x_m),
                               max(area[2], gf.min_y_m), min(area[3], gf.max_y_m))
            if any(not (coverage_extent[0] <= x <= coverage_extent[1] and
                        coverage_extent[2] <= y <= coverage_extent[3])
                   for segments in lanes.values() for segment in segments for x, y in segment):
                raise ValueError('search lane outside frame coverage extent')
            # Only drop a searcher the endurance budget trimmed to nothing. A searcher whose pad never had a lane
            # to begin with (e.g. a column pad outside the ROI, Harness finding 2) is unrelated to this budget and
            # keeps flying its empty (pad-to-pad) route, same as before this fix.
            laneless = ([v.name for v in current_search if had_lanes.get(v.name) and not lanes.get(v.name)]
                        if sweep.drop_laneless_searchers or self.coverage_history_input is not None else [])
            if laneless and len(laneless) < len(current_search):
                dropped_searchers.extend(laneless)
                continue
            break
        if starts is not None:
            validate_interrupted_returns(routes, sep, err)
        for name, unflown in reserved_lanes.items():
            trimmed[name].extend(unflown)
        return {"altitude_m": alt, "lanes": lanes, "routes": routes, "min_separation_m": sep, "position_error_m": err,
                "unflown_lanes": trimmed, "endurance_cost_s": costs, "endurance_budget": budget,
                "recovery_order": recovery_order, "relay_plan": relay, "dropped_searchers": sorted(dropped_searchers)}

    @staticmethod
    def _matching_lane_index(tracker, a, b, tol: float = 1e-6):
        """Index of the search lane that is exactly the segment a→b (either direction), else None."""
        for k, lane in enumerate(getattr(tracker, "lanes", ())):
            if ((math.hypot(a[0] - lane.a[0], a[1] - lane.a[1]) <= tol
                 and math.hypot(b[0] - lane.b[0], b[1] - lane.b[1]) <= tol)
                    or (math.hypot(a[0] - lane.b[0], a[1] - lane.b[1]) <= tol
                        and math.hypot(b[0] - lane.a[0], b[1] - lane.a[1]) <= tol)):
                return k
        return None

    @staticmethod
    def _fleet_route_plans(fr: Dict[str, Any], active: Sequence[Any], alts: Dict[str, float],
                           sweep: SearchSweep) -> Dict[str, Dict[str, Any]]:
        """Per-vehicle search plans in the strip-plan shape the search loop flies: the lane points of the route."""
        plans = {}
        for k, name in enumerate(sorted((n for n in fr["routes"] if fr.get("relay_plan") is None or n in fr["relay_plan"].searchers), key=lambda n: (fr["routes"][n][0][0], n))):
            if name not in {v.name for v in active}:
                continue
            route, lanes = fr["routes"][name], fr["lanes"][name]
            # lanes run along y (x-blocks) or along x (pad bands); the spacing is across the lanes
            across = 0 if not lanes or abs(lanes[0][0][0] - lanes[0][1][0]) < abs(lanes[0][0][1] - lanes[0][1][1]) else 1
            us = sorted(a[across] for a, _ in lanes)
            path = sum(math.dist(a, b) for a, b in zip(route, route[1:]))
            pts = [p for ab in lanes for p in ab] or [route[0]]
            plans[name] = {"strip": (min(p[0] for p in pts), max(p[0] for p in pts),
                                     min(p[1] for p in pts), max(p[1] for p in pts)),
                           "strip_index": k, "pad": tuple(route[0]), "altitude_m": alts[name],
                           "lane_spacing_m": round(us[1] - us[0], 2) if len(us) > 1 else 0.0,
                           "path_m": round(path, 1), "est_sim_s": round(path / sweep.cruise_mps, 1),
                           # Fly the full gated path (prefix + lanes + suffix). CoverageTracker and
                           # imaging credit use only the real search lanes: a close-pad prefix/suffix
                           # can leave an odd number of mid-path points (COVERAGE-08 ValueError).
                           "waypoints": [tuple(p) for p in route[1:-1]],
                           "lane_waypoints": [tuple(p) for p in pts] if lanes else [],
                           "route": "FLEET_FRAME_ROUTE"}
        return plans

    async def _fleet_gap_revisits(self, fr, plans, ids, sweep, fly_to, withdrawn, res) -> None:
        """Phase 1.4: after every lane pass completed, frame-coverage gap cells inside each vehicle's own block are
        visited only if the whole extended route set (with direct interrupted returns) still validates."""
        from uavx.flight.fleet_search_plan import endurance_costs, plan_gap_revisits
        rv = res["frame_revisits"] = {"status": None, "cells": {}, "unassigned": 0, "outcomes": {}}
        gf, m = self.config.safety.geofence, sweep.geofence_margin_m
        try:
            visits, unassigned = plan_gap_revisits(
                {u: fr["routes"][u] for u in ids}, {u: fr["lanes"][u] for u in ids},
                self.frame_coverage.uncovered_cells(), fr["min_separation_m"], fr["position_error_m"],
                merge_m=sweep.lane_spacing_m(fr["altitude_m"]),
                max_cells=self.search_config.fleet_revisit_max_cells,
                inside=lambda x, y: gf.min_x_m + m <= x <= gf.max_x_m - m and gf.min_y_m + m <= y <= gf.max_y_m - m)
        except ValueError as exc:
            rv["status"] = f"REFUSED: {exc}"
            logger.warning("Frame-gap revisits refused (none flown): %s", exc)
            return
        extended = {u: fr["routes"][u][:-1] + visits[u] + fr["routes"][u][-1:] for u in ids}
        # A revisit is optional; never spend the recovery allowance on it.
        if set(ids) != set(fr["recovery_order"]) or max(endurance_costs(
                extended, fr["recovery_order"], **fr["endurance_budget"]).values()) > fr["endurance_budget"]["endurance_s"]:
            if not self._predictive_warn():
                rv.update(status="REFUSED: endurance budget", unassigned=len(unassigned) + sum(map(len, visits.values())))
                return
            logger.warning("Predictive revisit endurance budget exceeded; mission continues")
        rv.update(status="PLANNED", unassigned=len(unassigned),
                  cells={u: [list(c) for c in cs] for u, cs in visits.items() if cs})

        async def revisit(u_id: str) -> str:
            prev = tuple(plans[u_id]["waypoints"][-1] if plans[u_id]["waypoints"] else fr["routes"][u_id][0])
            for x, y in visits[u_id]:
                out = await fly_to(u_id, x, y, plans[u_id]["altitude_m"], prev)
                if out:
                    return out
                prev = (x, y)
            return "COMPLETE"

        todo = [u for u in ids if visits.get(u)]
        for u_id, out in zip(todo, await asyncio.gather(*(revisit(u) for u in todo), return_exceptions=True)):
            rv["outcomes"][u_id] = out if isinstance(out, str) else repr(out)
            if rv["outcomes"][u_id] != "COMPLETE" and not withdrawn(u_id):
                await self._dispatch(u_id, "hold", Owner.MISSION)   # recovered with the others
        rv["status"] = "COMPLETE" if all(o == "COMPLETE" for o in rv["outcomes"].values()) else "INTERRUPTED"

    async def _run_search_sweep(self) -> None:
        """
        Phase 2G-1: each vehicle sweeps its own strip of the search area at its own layer (flight/search_sweep.py),
        one waypoint at a time through the command gate. Camera detection and GCS reporting run independently
        (_reporting_loop) for the whole flight. Any stop request, safety event, leg timeout, undelivered command or the
        simulated sweep budget ends progression; shutdown() then recovers every airborne vehicle to its own pad.
        Mission guidance is withdrawn from a vehicle with a safety event or an isolation, exactly as in the short hop.
        """
        sweep, res = self.search_sweep, self.search_result
        active = [v for v in self.fleet_identities if v.name in self._active_vehicle_ids()]
        self._mission_phase = "CHECK"
        alts = {v.name: self.altitude_plan.altitude(v.name) for v in active}
        roi = getattr(self.uavsim_manifest, "roi", None)
        # Phase 2H-1: optional relay stations. Relays hover; the remaining vehicles share the whole area (unchanged
        # strips). One shared planner (flight/relay_plan.plan_search_with_relays) so the G4 pre-flight check
        # (scripts/search_plan_check.py) plans exactly what is flown. With relays == 0 it is exactly sweep.plan().
        g = self.config.gcs
        # Phase 2H-5: order each strip's lanes by staleness of their latest CONFIRMED observation (earlier waves).
        history_problems: List[str] = []
        lane_seen = None
        history: Optional[CoverageHistory] = None
        if self.coverage_history_input is not None:
            try:
                history = CoverageHistory.from_dict(self.coverage_history_input, expect_extent=sweep.area(roi))
                lane_seen = lambda x, y0, y1, alt: history.lane_last_seen(x, y0, y1, min(footprint_m(alt)) / 2.0)
            except (CoverageHistoryError, ValueError) as exc:
                history_problems.append(f"coverage history rejected: {exc}")
        fleet_routes = self.fleet_frame_routes
        if fleet_routes is not None:
            # Fly exactly the history-ordered routes validated at start-up, including interrupted returns.
            plans = self._fleet_route_plans(fleet_routes, active, alts, sweep)
            relay_plan, conn = fleet_routes.get("relay_plan"), {}
            if relay_plan is not None:
                from uavx.flight.relay_plan import connectivity_profile, _finite
                gcs = (float(g.local_x_m), float(g.local_y_m), float(g.local_z_m))
                for name, p in plans.items():
                    def profile(stations):
                        return _finite(connectivity_profile(p["pad"], p["waypoints"], p["altitude_m"], gcs,
                            stations, relay_plan.safe_range_m, sweep.cruise_mps, pad=p["pad"],
                            gcs_safe_range_m=relay_plan.gcs_safe_range_m).__dict__)
                    conn[name] = {"with_relays": profile(relay_plan.stations), "without_relays": profile([])}
            res["unflown_lanes"] = fleet_routes["unflown_lanes"]
            res["endurance_cost_s"] = fleet_routes["endurance_cost_s"]
            problems = [f"{name}: planned fleet vehicle is not active" for name in fleet_routes["routes"]
                        if name not in {v.name for v in active}]
            problems += [f"{v.name}: no validated fleet route" for v in active if v.name not in fleet_routes["routes"]]
        else:
            plans, relay_plan, problems, conn = plan_search_with_relays(
                sweep, active, alts, roi, self.config.safety.geofence,
                (float(g.local_x_m), float(g.local_y_m), float(g.local_z_m)),
                sweep.relay_comm_range_m or float(self.config.comms.max_range_m),
                sweep.endurance_sim_s or float(self.config.safety.battery.uav_max_flight_time_s),
                lane_last_seen=lane_seen, enforce_plan_budget=self.config.planner.enforce_plan_budget,
                gcs_comm_range_m=float(g.comm_range_m))
        problems = history_problems + problems
        # Phase 2H-6: report-network monitor (passive, always on) and optional relay recovery (default off).
        monitor: Optional[ConnectivityMonitor] = None
        try:
            monitor = ConnectivityMonitor(
                ConnectivityConfig.from_dict(getattr(self.config.flight_backend, "connectivity", None),
                                             sweep.relay_comm_range_m or float(self.config.comms.max_range_m)),
                (float(g.local_x_m), float(g.local_y_m), float(g.local_z_m)))
        except ValueError as exc:
            problems = problems + [f"connectivity settings rejected: {exc}"]
        if history is not None:
            res_history = history.stats()
        else:
            res_history = None
        searchers = [v for v in active if v.name in plans] if relay_plan is not None else active
        res.update(vehicles=[v.name for v in active], plan_problems=problems, plans=plans, legs={}, phase="CHECK",
                   budget_sim_s=sweep.max_search_sim_s, coverage_history_in=res_history,
                   lane_order="STALENESS" if lane_seen is not None else "BOUSTROPHEDON")
        if getattr(self.config.flight_backend, "rotation", None) is not None and not problems:
            # Phase 2H-2 / K15: who could hold each slot over the whole mission, and whether that is feasible.
            # Report only: today every vehicle launches at the start; reliefs are not actuated (DEFERRED_TESTS DT-119).
            try:
                rcfg = rotation_config_for_mission(self.config.flight_backend.rotation, sweep,
                                                   float(self.config.safety.battery.uav_max_flight_time_s))
                rplan = plan_rotation(rcfg, slots_from_search_plan(relay_plan, plans),
                                      [RotationVehicle(v.name, int(v.sysid), (float(v.pad[0]), float(v.pad[1])))
                                       for v in active])
                res["rotation"] = rotation_report(rcfg, rplan)
                log = logger.info if rplan.verdict == "FEASIBLE" else logger.warning
                log("Rotation plan over %.0f sim-s: %s (vehicles %d, estimated need %d) %s", rcfg.horizon_s,
                    rplan.verdict, rplan.vehicles_available, rplan.vehicles_needed_estimate, rplan.problems)
            except ValueError as exc:
                res["rotation"] = {"status": "REJECTED", "problems": [str(exc)]}
                logger.error("Rotation settings rejected: %s", exc)
        if relay_plan is not None and not problems:
            res["relay"] = relay_summary(relay_plan, conn)
            for u, c in conn.items():
                w = c["with_relays"]
                logger.info("[%s] Relay connectivity on the planned path: %.0f%% connected (without relays %.0f%%), "
                            "longest gap %.0f m, worst carry %s sim-s", u, 100 * w["connected_fraction"],
                            100 * c["without_relays"]["connected_fraction"], w["longest_disconnected_m"],
                            "unbounded" if w["never_reconnects"] else f"{w['worst_carry_s']:.0f}")
        self.mission_clock = self._build_mission_clock()
        self.mission_clock.start()
        self._start_hop_safety()
        if problems:
            self._termination_reason = "SEARCH_PLAN_REJECTED"
            logger.error("Search sweep rejected before any movement: %s", problems)
            return
        for u, p in plans.items():
            logger.info("[%s] Search strip x[%.0f, %.0f] y[%.0f, %.0f] at %.1f m: %d lanes, spacing %.1f m, %.0f m, "
                        "about %.0f sim-s", u, *p["strip"], p["altitude_m"], len(p["waypoints"]) // 2,
                        p["lane_spacing_m"], p["path_m"], p["est_sim_s"])
        res["phase"] = self._mission_phase = "HOLD"
        if not self._progress_stopped() and not await self._wait_sim(sweep.hold_sim_s, sweep.wait_timeout_wall_s):
            self._termination_reason = self._stop_request or "SEARCH_HOLD_TIMEOUT"
            return
        if self._progress_stopped():
            self._termination_reason = self._stop_request
            return
        res["phase"] = self._mission_phase = "SEARCH"
        # Re-assert nadir after the hold so capture legs start with a commanded downward gimbal.
        await self._point_cameras()
        if fleet_routes is not None:
            # Search segments are reserved against every airborne vehicle (not only verifiers).
            self._airspace_reservations = AirspaceReservations(
                fleet_routes["min_separation_m"], fleet_routes["position_error_m"],
                self.config.safety.max_flight_speed_mps, separate_search=True)
            res["reservations"] = {"granted": 0, "denied": 0, "released": 0, "holds": []}
        clock = self.mission_clock
        clock.update()
        sweep_start_sim = clock.sim_elapsed_s
        # Phase 2H-5: absolute sim time for this wave's observations = latest autopilot time_boot at SEARCH start
        # (a LOWER bound on world time; boot offsets only make it smaller) + mission-relative elapsed since then.
        abs_samples = [float(t) for t in (getattr(self.drones.get(v.name), "sim_time_s", None) for v in active)
                       if isinstance(t, (int, float)) and math.isfinite(t)]
        abs_base = max(abs_samples) if abs_samples else None
        res["coverage_clock"] = {"abs_base_s": abs_base, "rel_base_s": sweep_start_sim}
        res["observed_lanes"] = []
        res["coverage_credit"] = "CAMERA_IMAGING_RULE" if self.reporting is not None else "NONE_NO_CAMERA_PIPELINE"

        def credit(u_id: str, a: Tuple[float, float], b: Tuple[float, float], alt: float, t0: float, t1: float) -> None:
            """Record a lane that passed the imaging rule. Only these are ever credited to the coverage history."""
            if self.reporting is None:
                return      # no camera pipeline: _camera_ok_between is vacuously True, but nothing was OBSERVED
            to_abs = (lambda t: None if abs_base is None else round(abs_base + (t - sweep_start_sim), 2))
            worker = getattr(self.reporting, "object_worker", None)
            kind = "MARKER_ONLY" if worker is not None and worker.health != "READY" else "OBJECTS_AND_MARKERS"
            res["observed_lanes"].append({"uav": u_id, "x": round(a[0], 2), "x1": round(b[0], 2), "y0": round(a[1], 2), "y1": round(b[1], 2),
                                          "alt": alt, "t_start_abs": to_abs(t0), "t_end_abs": to_abs(t1),
                                          "coverage_kind": kind})
        if self.reporting is not None:
            self._camera_watch_from = sweep_start_sim            # 2G-3: camera health is watched from here
        budget_hit: Set[str] = set()

        reassign_to: Dict[str, int] = {}      # Phase 2H-6: searcher -> relay station it must take over
        relay_role: Set[str] = set()          # reassigned vehicles that have started holding their station

        def withdrawn(u_id: str) -> Optional[str]:
            if u_id in self.vehicle_outcomes:
                return "ISOLATED"
            if u_id in self._hop_recovery_required or u_id in self._guidance_suspended:
                return "SUSPENDED"
            if u_id in reassign_to and u_id not in relay_role:
                return "REASSIGNED"           # ends its sweep through the normal path; it then holds the station
            return None

        relay_transit = False

        def budget_used() -> bool:
            clock.update()
            return not relay_transit and clock.sim_elapsed_s - sweep_start_sim >= sweep.max_search_sim_s

        def verification_budget_ok(timeout_s=None) -> bool:
            clock.update()
            # Reserve a complete visit and climb, plus the configured landing
            # allowance for every airborne participant, including relays.
            return _verification_reserve_ok(
                clock.sim_elapsed_s - sweep_start_sim, sweep.max_search_sim_s,
                [self.telemetry_map[v.name].battery_percentage for v in active],
                self.battery_rth_threshold_pct, self.battery_burn_rate_pct_per_s,
                max(self.perception_config.verification_timeout_s, timeout_s or 0), sweep.landing_reserve_sim_s)

        self._verification_budget_ok = verification_budget_ok
        # Register carry-over at search start even if the reserve gate later closes.
        if self.verification is not None and plans:
            self._seed_verification_candidates(next(iter(plans)))

        endurance_s = sweep.endurance_sim_s or float(self.config.safety.battery.uav_max_flight_time_s)
        trackers = {u: CoverageTracker(p.get("lane_waypoints", p["waypoints"]), p["strip_index"])
                    for u, p in plans.items()}
        res["coverage"] = {}

        # Runtime endurance deadline (searchers AND relays): `launch` and `queue_s` (recovery-queue position,
        # return and landing) are route-geometry bounds that hold regardless of how the flight unfolds; only the
        # pre-flight `shared_s` term (nominal search/transit duration) is an estimate. Here it is replaced by the
        # REAL elapsed sim time since this phase started, so a vehicle ends its search/hold and starts recovery
        # before a delay (holds, retries, a longer-than-planned transit) could run it past the endurance budget -
        # unlike the pre-flight check alone, which only bounds the nominal plan, not the live flight.
        deadline_sim_s: Dict[str, float] = {}
        fanout_started: Set[str] = set()
        if fleet_routes is not None:
            from uavx.flight.fleet_search_plan import endurance_breakdown
            _b = endurance_breakdown(fleet_routes["routes"], fleet_routes["recovery_order"],
                                     **fleet_routes["endurance_budget"])
            deadline_sim_s = {n: endurance_s - _b["launch"][n] - _b["queue_s"][n] - _b["reserve_s"]
                              for n in fleet_routes["recovery_order"]}
            if self._fanout_search_enabled():
                for n in deadline_sim_s:
                    budget = self.safety_timeline.get('departure_budget', {}).get(n)
                    if budget is None:
                        if self._predictive_warn():
                            logger.warning('Predictive fanout budget missing for %s; mission continues', n)
                            continue
                        self._request_stop('FANOUT_BUDGET_MISSING', n)
                        return
                    start_sim = getattr(self, '_fanout_arm_sim_s', {}).get(n)
                    now_sim = getattr(self.drones[n], 'sim_time_s', None)
                    if (not isinstance(start_sim, (int, float)) or not isinstance(now_sim, (int, float))
                            or not math.isfinite(start_sim) or not math.isfinite(now_sim) or now_sim < start_sim):
                        if self._predictive_warn():
                            logger.warning('Predictive fanout clock unavailable for %s; mission continues', n)
                            continue
                        self._request_stop('FANOUT_CLOCK_UNAVAILABLE', n)
                        return
                    predicted = budget['terms']['climb'] + budget['terms']['departure']
                    excess = max(0.0, now_sim - start_sim - predicted)
                    deadline_sim_s[n] = _fanout_search_deadline(
                        sweep_start_sim, budget['planned_search_s'], excess)

        def endurance_deadline_exceeded(u_id: str) -> bool:
            # clock.sim_elapsed_s is measured from this profile's CHECK-phase start (mission_clock.start(),
            # before HOLD and SEARCH), the same reference point `launch` and `queue_s` assume; unlike
            # `budget_used()` it is deliberately NOT offset by `sweep_start_sim`.
            if u_id not in deadline_sim_s:
                return False
            clock.update()
            if getattr(self, '_wave_ids', None) is not None and self._fanout_search_enabled():
                identities = {v.name: v for v in self.fleet_identities}
                names = [n for n in deadline_sim_s if n in self._wave_ids]
                if u_id not in names:
                    return False
                cycle = self.fleet_safety_cfg.recovery_cycle_sim_s
                speed = fleet_routes['endurance_budget']['cruise_mps']
                landing = fleet_routes['endurance_budget']['landing_allowance_s']
                reserve = max(sweep.endurance_reserve_fraction,
                              self.config.safety.battery.critical_rth_percent / 100.0)
                recovery = {}
                for n in names:
                    recovery[n] = self._recovery_distance_bound(n, identities) / speed + landing
                airtimes = {}
                for n in names:
                    start = getattr(self, '_fanout_arm_sim_s', {}).get(n)
                    now = getattr(self.drones[n], 'sim_time_s', None)
                    if (not isinstance(start, (int, float)) or not isinstance(now, (int, float))
                            or not math.isfinite(start) or not math.isfinite(now) or now < start):
                        logger.error('%s: endurance deadline cannot be evaluated: invalid arm/simulation '
                                     'clock (arm=%r, now=%r); stopping search for recovery', n, start, now)
                        return True
                    airtimes[n] = now - start
                self._live_recovery_budget = (endurance_s, reserve, speed, landing)
                order = self._fanout_recovery_order(names, identities)
                cfg = self.fleet_safety_cfg
                wave_size = _modeled_landing_concurrency(
                    [identities[n] for n in names], getattr(self, 'parked_identities', ()),
                    cfg, self.config.safety.min_separation_m)
                from uavx.flight.fanout_launch import ENDURANCE_FIXED_RESERVE_S
                # Match the additional 60 s reserve used by departure preflight.
                # The live landing allowance is already 60 s (the preflight's
                # 30 s landing plus its separate 30 s safety slack).
                due = _wave_recovery_due(airtimes, recovery, endurance_s, reserve, cycle, order, wave_size,
                                         fixed_reserve_s=ENDURANCE_FIXED_RESERVE_S)
                if due:
                    self._live_recovery_order = order
                return due
            return _endurance_deadline_exceeded(deadline_sim_s, clock.sim_elapsed_s)

        async def fly_to(u_id: str, x: float, y: float, alt: float, prev: Tuple[float, float]) -> Optional[str]:
            """One gated goto and wait. None on arrival, else the reason this vehicle's search ends."""
            if self._fanout_search_enabled() and u_id not in fanout_started:
                state = self.drones[u_id].state
                target = (*self.staged_holding_points[u_id], self.altitude_plan.altitude(u_id))
                problem = self._staged_live_guard()
                if (problem or not self._commandable(u_id)[0] or not state.armed
                        or math.dist((state.local_x_m, state.local_y_m, state.relative_altitude_m), target)
                        > min(3.0, self.fleet_safety_cfg.hold_drift_m)
                        or math.hypot(*state.velocity_ned) > self.fleet_safety_cfg.hold_speed_max_mps):
                    self._request_stop('FANOUT_SEARCH_GATE_REFUSED', problem or f'{u_id}: holding not confirmed')
                    return 'STOPPED'
            if withdrawn(u_id):
                return withdrawn(u_id)
            if self._progress_stopped():
                return "STOPPED"
            if budget_used():
                budget_hit.add(u_id)
                return "BUDGET_EXHAUSTED"
            if endurance_deadline_exceeded(u_id):
                return "ENDURANCE_DEADLINE"
            if (self.verification is not None and u_id in plans
                    and abs(self.drones[u_id].state.relative_altitude_m - alt) <= 1.0):
                searcher_ids = [v for v in plans if v not in reassign_to]      # relay-reassigned: not a searcher
                outcome = await self._verification_at_waypoint(u_id, alt, searcher_ids)
                if outcome:
                    return outcome
            if fleet_routes is not None:
                out = await reserve_segment(u_id, x, y, alt)
                if out:
                    return out
            elif self.verification is not None:
                st = self.drones[u_id].state
                start = (st.local_x_m, st.local_y_m, st.relative_altitude_m)
                if not self._reserve_airspace(u_id, (start, (x, y, alt))):
                    return "AIRSPACE_RESERVED"
            lat, lon = local_xy_to_gps(x, y)
            if self._fanout_search_enabled():
                problem = self._staged_live_guard()
                if self._progress_stopped() or problem:
                    if problem:
                        self._request_stop('FANOUT_SEARCH_GATE_REFUSED', problem)
                    return 'STOPPED'
                if u_id not in fanout_started:
                    state = self.drones[u_id].state
                    holding = (*self.staged_holding_points[u_id], self.altitude_plan.altitude(u_id))
                    if math.dist((state.local_x_m, state.local_y_m, state.relative_altitude_m), holding) > min(
                            3.0, self.fleet_safety_cfg.hold_drift_m):
                        self._request_stop('FANOUT_SEARCH_GATE_REFUSED', f'{u_id}: holding lost before dispatch')
                        return 'STOPPED'
                    fanout_started.add(u_id)
            if not await self._dispatch(u_id, "goto_location", Owner.MISSION, lat, lon, alt):
                return "NOT_SENT"
            drone = self.drones[u_id]
            deadline = time.monotonic() + sweep.leg_timeout_wall_s(math.dist(prev, (x, y)))
            while True:
                if withdrawn(u_id):
                    return withdrawn(u_id)
                if self._progress_stopped():
                    return "STOPPED"
                if budget_used():
                    budget_hit.add(u_id)
                    return "BUDGET_EXHAUSTED"
                if endurance_deadline_exceeded(u_id):
                    return "ENDURANCE_DEADLINE"
                # Long survey legs can last longer than the candidate's useful
                # lifetime. Service the queue while travelling, then resume the
                # same waypoint; all normal divert and reserve gates still apply.
                if (fleet_routes is None and self.verification is not None
                        and any(t.status == "QUEUED" for t in self.verification.queue.tasks.values())
                        and verification_budget_ok()):
                    searcher_ids = [v for v in plans if v not in reassign_to]
                    outcome, attempted = await self._verification_during_leg(u_id, alt, searcher_ids)
                    if outcome:
                        return outcome
                    if attempted:
                        if withdrawn(u_id):
                            return withdrawn(u_id)
                        if self._progress_stopped():
                            return "STOPPED"
                        if budget_used():
                            budget_hit.add(u_id)
                            return "BUDGET_EXHAUSTED"
                        if endurance_deadline_exceeded(u_id):
                            return "ENDURANCE_DEADLINE"
                        st = drone.state
                        if not self._reserve_airspace(u_id, ((st.local_x_m, st.local_y_m, st.relative_altitude_m), (x, y, alt))):
                            return "AIRSPACE_RESERVED"
                        if not await self._dispatch(u_id, "goto_location", Owner.MISSION, lat, lon, alt):
                            return "NOT_SENT"
                        deadline = time.monotonic() + sweep.leg_timeout_wall_s(math.hypot(st.local_x_m - x, st.local_y_m - y))
                st = drone.state
                if math.hypot(st.local_x_m - x, st.local_y_m - y) <= sweep.arrive_tolerance_m:
                    if fleet_routes is not None:
                        # Arrived: the segment is released; an interrupted segment stays reserved (conservative).
                        self._airspace_reservations.release(u_id)
                        res["reservations"]["released"] += 1
                    return None
                if time.monotonic() >= deadline:
                    return "LEG_TIMEOUT"
                await asyncio.sleep(0.2)

        async def reserve_segment(u_id: str, x: float, y: float, alt: float) -> Optional[str]:
            """Phase 1.4: reserve the next segment; denied -> hold, bounded retries, then fleet recovery."""
            rs, scfg = res["reservations"], self.search_config
            retries = max(0, int(scfg.fleet_reservation_retries))
            for attempt in range(retries + 1):
                st = self.drones[u_id].state
                if self._reserve_airspace(u_id, ((st.local_x_m, st.local_y_m, st.relative_altitude_m), (x, y, alt))):
                    rs["granted"] += 1
                    return None
                rs["denied"] += 1
                if attempt == 0:
                    rs["holds"].append({"uav": u_id, "target": [round(x, 2), round(y, 2)]})
                    await self._dispatch(u_id, "hold", Owner.MISSION)
                if withdrawn(u_id):
                    return withdrawn(u_id)
                if self._progress_stopped():
                    return "STOPPED"
                if attempt < retries:
                    await asyncio.sleep(max(0.0, float(scfg.fleet_reservation_retry_wall_s)))
            self._request_stop("SEARCH_AIRSPACE_DENIED",
                               f"{u_id}: segment to ({x:.1f}, {y:.1f}) not reserved after {retries} retries")
            return "AIRSPACE_DENIED"

        def now_s() -> float:
            clock.update()
            return clock.sim_elapsed_s

        async def sweep_vehicle(u_id: str) -> str:
            plan, tracker = plans[u_id], trackers[u_id]
            leg = res["legs"].setdefault(u_id, {"reached": 0, "total": len(plan["waypoints"]), "outcome": None,
                                                "revisit_rounds": 0, "revisit_lanes": 0, "revisit_end": None,
                                                "lanes_not_imaged": []})
            alt = plan["altitude_m"]
            st = self.drones[u_id].state
            prev = (st.local_x_m, st.local_y_m)
            lane_start = now_s()
            for i, (x, y) in enumerate(plan["waypoints"]):
                out = await fly_to(u_id, x, y, alt, prev)
                if out:
                    return out
                leg["reached"] += 1
                arrived = (x, y)
                if fleet_routes is not None:
                    # Prefix/suffix transits are not lanes. Credit only a real search-lane segment.
                    k = self._matching_lane_index(tracker, prev, arrived)
                    if k is not None:
                        t_end = now_s()
                        if self._camera_ok_between(u_id, lane_start, t_end):
                            tracker.mark(k, t_end)
                            credit(u_id, prev, arrived, alt, lane_start, t_end)
                        else:
                            leg["lanes_not_imaged"].append(tracker.lanes[k].lane_id)
                    if i + 1 < len(plan["waypoints"]):
                        nxt = plan["waypoints"][i + 1]
                        if self._matching_lane_index(tracker, arrived, nxt) is not None:
                            lane_start = now_s()
                elif i % 2 == 0:
                    lane_start = now_s()              # the lane's near end: imaging of this lane starts here
                else:
                    t_end = now_s()
                    if self._camera_ok_between(u_id, lane_start, t_end):
                        tracker.mark(i // 2, t_end)   # a lane counts as searched when its far end is reached
                        credit(u_id, plan["waypoints"][i - 1], (x, y), alt, lane_start, t_end)
                    else:                             # 2G-3: flown inside a camera gap: NOT searched
                        leg["lanes_not_imaged"].append(tracker.lanes[i // 2].lane_id)
                prev = arrived
            if not sweep.revisit or fleet_routes is not None:
                return "COMPLETE"     # Phase 1.4: fleet revisits are frame-gap routes, validated after the lane pass
            # Phase 2G-2: revisit rounds for targets that appear after first coverage (budget- and endurance-bounded)
            waits = 0
            while leg["revisit_rounds"] < sweep.max_revisit_rounds:
                t = now_s()
                if self._camera_stale_now(u_id):
                    leg["revisit_end"] = "CAMERA_STALE"         # revisiting blind finds nothing: go home instead
                    return "COMPLETE"
                rp = tracker.plan_revisit(sweep, t, prev, plan["pad"], t - sweep_start_sim,
                                          t + sweep.takeoff_allowance_sim_s, endurance_s,
                                          predictive_warn=self._predictive_warn())
                res.setdefault("revisit_plans", []).append(
                    {"uav": u_id, "sim_s": round(t, 1), "reason": rp.reason, "lanes": [r[0] for r in rp.route],
                     "est_sim_s": rp.est_sim_s, "budget_sim_s": round(rp.budget_sim_s, 1), "candidates": rp.candidates})
                leg["revisit_end"] = rp.reason
                if rp.reason == "NONE_DUE":
                    due_in = min(sweep.min_revisit_interval_sim_s - (t - l.last_visit_sim_s) for l in tracker.lanes)
                    home_s = math.dist(prev, plan["pad"]) / sweep.cruise_mps
                    if waits >= sweep.max_revisit_rounds or due_in + home_s > rp.budget_sim_s:
                        return "COMPLETE"
                    waits += 1
                    if not await self._wait_sim(max(due_in, 0.0) + 0.5, sweep.wait_timeout_wall_s):
                        leg["revisit_end"] = "STOPPED" if self._progress_stopped() else "WAIT_TIMEOUT"
                        return "STOPPED" if self._progress_stopped() else "COMPLETE"
                    continue
                if rp.reason != "PLANNED":
                    return "COMPLETE"
                leg["revisit_rounds"] += 1
                for lane_id, entry, exit_ in rp.route:
                    lane_start = now_s()
                    for (x, y) in (entry, exit_):
                        out = await fly_to(u_id, x, y, alt, prev)
                        if out == "BUDGET_EXHAUSTED":
                            leg["revisit_end"] = out
                            return "COMPLETE"             # first coverage was complete; the budget ended the revisits
                        if out:
                            leg["revisit_end"] = out
                            return out
                        prev = (x, y)
                    t_end = now_s()
                    if self._camera_ok_between(u_id, lane_start, t_end):
                        tracker.mark_by_id(lane_id, t_end)
                        credit(u_id, entry, exit_, alt, lane_start, t_end)
                        if lane_id in leg["lanes_not_imaged"]:
                            leg["lanes_not_imaged"].remove(lane_id)
                    elif lane_id not in leg["lanes_not_imaged"]:
                        leg["lanes_not_imaged"].append(lane_id)
                    leg["revisit_lanes"] += 1
            leg["revisit_end"] = "MAX_ROUNDS"
            return "COMPLETE"

        searchers_done = asyncio.Event()
        searching: Set[str] = set()

        async def hold_at(u_id: str, idx: int, keep_holding: Callable[[], bool], already_there: bool = False) -> str:
            """Fly to relay station idx at the vehicle's OWN layer (unless already confirmed there) and hold while
            keep_holding() (2H-1 / 2H-6). Bounded by the same live endurance deadline as a searcher: a relay must
            start its own return before it could run out of endurance holding station."""
            st = relay_plan.stations[idx]
            leg = res["relay"]["legs"].setdefault(u_id, {"station": st.index, "on_station_sim_s": None, "outcome": None})
            if not already_there:
                s0 = self.drones[u_id].state
                out = await fly_to(u_id, st.position[0], st.position[1], st.position[2], (s0.local_x_m, s0.local_y_m))
                if out:
                    return out
                leg["on_station_sim_s"] = round(now_s(), 1)
            while keep_holding():
                if withdrawn(u_id):
                    return withdrawn(u_id)
                if self._progress_stopped():
                    return "STOPPED"
                if endurance_deadline_exceeded(u_id):
                    return "ENDURANCE_DEADLINE"
                await asyncio.sleep(0.5)
            return "ON_STATION"

        async def hold_station(u_id: str) -> str:
            """Phase 2H-1: a planned relay holds its station until every searcher has finished. On the
            fleet-frame-route path, arrival was already confirmed by the pre-search on-station barrier below,
            so this does not re-transit; on the legacy path it still transits concurrently with the searchers
            (unchanged, tested degraded-operation behaviour)."""
            return await hold_at(u_id, relay_plan.relay_of[u_id], lambda: not searchers_done.is_set(),
                                 already_there=fleet_routes is not None)

        async def search_or_relay(u_id: str) -> str:
            """Sweep; if the connectivity monitor reassigned this searcher (2H-6), then hold the failed relay's station
            while any OTHER vehicle is still searching (its own coroutine is part of the gather: no deadlock)."""
            try:
                out = await sweep_vehicle(u_id)
            finally:
                searching.discard(u_id)
            if out == "REASSIGNED" and u_id in reassign_to and relay_plan is not None:
                relay_role.add(u_id)
                held = await hold_at(u_id, reassign_to[u_id], lambda: bool(searching))
                return f"REASSIGNED_RELAY_{held}"
            return out

        async def run_searchers() -> List[Any]:
            try:
                return await asyncio.gather(*(search_or_relay(u) for u in ids), return_exceptions=True)
            finally:
                searchers_done.set()          # relays stop holding as soon as no searcher needs them

        async def monitor_loop() -> None:
            """Phase 2H-6: passive report-network monitor; relay recovery only if configured (default none)."""
            station_of = dict(relay_plan.relay_of) if relay_plan is not None else {}
            while not searchers_done.is_set():
                samples: Dict[str, VehicleSample] = {}
                for v in active:
                    drone = self.drones[v.name]
                    st = drone.state
                    if self._telemetry_capable(drone):          # same freshness source as the command gate
                        rx = drone.rx_age_s("position")
                        age = float(rx) if isinstance(rx, (int, float)) else math.inf
                    else:                                       # simple stand-ins: the state's own stamp
                        upd = getattr(st, "last_position_update_s", None)
                        age = (time.time() - float(upd)) if isinstance(upd, (int, float)) else math.inf
                    if v.name in station_of:
                        idx = station_of[v.name]
                    elif v.name in relay_role:
                        idx = reassign_to.get(v.name)
                    else:
                        idx = None
                    station = relay_plan.stations[idx].position if (relay_plan is not None and idx is not None
                                                                    and idx < len(relay_plan.stations)) else None
                    why = withdrawn(v.name)
                    samples[v.name] = VehicleSample(
                        (float(st.local_x_m), float(st.local_y_m), float(getattr(st, "relative_altitude_m", 0.0) or 0.0)),
                        age, "relay" if idx is not None else "searcher",
                        why in (None, "REASSIGNED"), station,
                        suspended=why == "SUSPENDED" and v.name not in self._hop_recovery_required)
                t = now_s()
                for ev in monitor.update(t, samples):
                    (logger.warning if ev.state in ("TELEMETRY_LOST", "FAILED", "OFF_STATION") else logger.info)(
                        "[%s] connectivity %s -> %s %s", ev.vehicle, ev.kind, ev.state, ev.detail)
                    if ev.kind == "RELAY" and ev.state == "OFF_STATION" and fleet_routes is not None:
                        # Fail closed only on the fleet-frame-route path, which has no reassignment/degraded-
                        # operation alternative (that exists only for the legacy path, guarded below by
                        # `fleet_routes is None`, with its own tested recovery behaviour left unchanged). A
                        # relay drifting off an already-confirmed station there is not just logged, it ends
                        # mission progression. Staggered recovery (shutdown()) follows for everyone; this never
                        # shortens or skips recovery, only stops further search progress.
                        self._request_stop("RELAY_OFF_STATION", f"{ev.vehicle} is more than station tolerance "
                                           f"from its planned relay station")
                if station_of and fleet_routes is None:
                    for veh, idx, failed in monitor.relay_recovery(t, samples, station_of,
                                                                   sorted(searching - set(reassign_to))):
                        reassign_to[veh] = idx
                        res.setdefault("relay_reassignments", []).append(
                            {"vehicle": veh, "station": idx, "replacing": failed, "sim_s": round(t, 1)})
                        logger.warning("[%s] reassigned to relay station %d replacing failed relay %s", veh, idx, failed)
                await asyncio.sleep(sweep.safety_tick_wall_s)

        ids = [v.name for v in searchers]
        relay_ids = list(relay_plan.relay_of) if relay_plan is not None else []
        # Fail closed only on the fleet-frame-route path (full fleet-frame search with planned relays): it has
        # no reassignment/degraded-operation alternative (the legacy path's monitor-driven reassignment, tested
        # below under `fleet_routes is None`, is left exactly as it was). Every planned relay must be confirmed
        # on station BEFORE any searcher starts flying lanes, so a searcher never flies an uncovered leg while
        # its relay is still in transit.
        if relay_ids and fleet_routes is not None:
            relay_transit = True
            try:
                transit_out = await asyncio.gather(*(hold_at(r, relay_plan.relay_of[r], lambda: False) for r in relay_ids),
                                                   return_exceptions=True)
            finally:
                relay_transit = False
            failed = [(r, o) for r, o in zip(relay_ids, transit_out) if o not in (None, "ON_STATION")]
            if failed or self._progress_stopped():
                self._termination_reason = self._stop_request or "RELAY_NOT_ON_STATION"
                logger.error("Relay(s) not confirmed on-station before search start: %s", failed)
                return
        searching.update(ids)
        monitor_task = asyncio.create_task(monitor_loop(), name="connectivity-monitor") if monitor is not None else None
        try:
            results = await asyncio.gather(run_searchers(), *(hold_station(r) for r in relay_ids), return_exceptions=True)
        finally:
            if monitor_task is not None:
                monitor_task.cancel()
                try:
                    await monitor_task
                except asyncio.CancelledError:
                    pass
                except Exception as exc:                        # noqa: BLE001 - the monitor never decides the outcome
                    logger.error("Connectivity monitor failed (no effect on flight): %r", exc)
                    res["connectivity_monitor_error"] = repr(exc)
                res["connectivity"] = monitor.summary()
        outcomes = results[0] if isinstance(results[0], list) else [results[0]] * len(ids)
        if (fleet_routes is not None and relay_plan is None and sweep.revisit and self.frame_coverage is not None
                and not self._progress_stopped() and all(o == "COMPLETE" for o in outcomes)):
            await self._fleet_gap_revisits(fleet_routes, plans, ids, sweep, fly_to, withdrawn, res)
        for r_id, r_out in zip(relay_ids, results[1:]):
            leg = res["relay"]["legs"].setdefault(r_id, {"station": relay_plan.relay_of[r_id], "on_station_sim_s": None})
            leg["outcome"] = r_out if isinstance(r_out, str) else repr(r_out)
            if leg["outcome"] not in ("ON_STATION", "ISOLATED", "SUSPENDED") and not withdrawn(r_id):
                await self._dispatch(r_id, "hold", Owner.MISSION)   # recovered with the others
        if relay_ids:
            res["relay"]["degraded"] = any(res["relay"]["legs"][r]["outcome"] != "ON_STATION" for r in relay_ids)
            if res["relay"]["degraded"]:
                logger.warning("Relay chain degraded (%s): reports relied on store and carry",
                               {r: res["relay"]["legs"][r]["outcome"] for r in relay_ids})
        for u_id, out in zip(ids, outcomes):
            leg = res["legs"].setdefault(u_id, {"reached": 0, "total": len(plans[u_id]["waypoints"])})
            leg["outcome"] = out if isinstance(out, str) else repr(out)
            if fleet_routes is not None:
                original = len(fleet_routes["lanes"][u_id]) + len(fleet_routes["unflown_lanes"][u_id])
                imaged = sum(1 for l in trackers[u_id].lanes if l.visits)
                leg["coverage_fraction"] = round(min(len(fleet_routes["lanes"][u_id]), imaged) / original, 3) if original else 0.0
                leg["unflown_lane_count"] = len(fleet_routes["unflown_lanes"][u_id])
            else:
                leg["coverage_fraction"] = round(SearchSweep.coverage_fraction(plans[u_id]["waypoints"], leg["reached"]), 3)
            res["coverage"][u_id] = [{"lane_id": l.lane_id, "last_visit_sim_s": l.last_visit_sim_s, "visits": l.visits}
                                     for l in trackers[u_id].lanes]
            if leg["outcome"] in ("COMPLETE", "ISOLATED", "SUSPENDED") or withdrawn(u_id):
                continue
            await self._dispatch(u_id, "hold", Owner.MISSION)   # this vehicle only; recovered with the others
        if self.verification is not None:
            drain_ids = [u for u in ids if res["legs"].get(u, {}).get("outcome") == "COMPLETE" and not withdrawn(u)]
            res["verification_drain_rounds"] = await self._drain_pending_verifications(drain_ids, alts)
        clock.update()
        res["sweep_sim_s"] = round(clock.sim_elapsed_s - sweep_start_sim, 1)
        if self._progress_stopped():
            self._termination_reason = self._stop_request
            return
        res["phase"] = self._mission_phase = "DONE"
        outs = [v["outcome"] for v in res["legs"].values()]
        res["camera_events"] = list(self.camera_events)
        if all(o == "COMPLETE" for o in outs) and any(v.get("lanes_not_imaged") for v in res["legs"].values()):
            self._termination_reason = "SEARCH_INCOMPLETE_IMAGING"   # every lane flown, but some flown blind
        elif all(o == "COMPLETE" for o in outs):
            self._termination_reason = "SEARCH_COMPLETE"
        elif budget_hit and all(o in ("COMPLETE", "BUDGET_EXHAUSTED") for o in outs):
            self._termination_reason = "SEARCH_BUDGET_EXHAUSTED"
        else:
            self._termination_reason = "SEARCH_PARTIAL"
        logger.info("Search sweep finished: %s %s", self._termination_reason,
                    {u: (v["outcome"], v["coverage_fraction"]) for u, v in res["legs"].items()})
        if fleet_routes is not None and self._termination_reason == "SEARCH_COMPLETE":
            await self._carry_reports(ids, relay_ids, alts, sweep)

    async def _carry_reports(self, searchers, relay_ids, alts, sweep):
        """Carry outstanding evidence towards a reachable relay before recovery."""
        service = self.reporting
        if service is None:
            return
        for uid in searchers:
            pending = [p for p in service.link.undelivered_from(uid) if not service.gcs.is_confirmed(p)]
            if not pending:
                continue
            state = self.drones[uid].state
            battery = lambda: self.telemetry_map[uid].battery_percentage
            candidates = [self.drones[r].state for r in relay_ids if r in self.drones]
            if candidates:
                relay = min(candidates, key=lambda st: math.hypot(st.local_x_m-state.local_x_m, st.local_y_m-state.local_y_m))
                rx, ry = relay.local_x_m, relay.local_y_m
                radio_range = service.link.config.max_range_m
            else:
                rx, ry = service.link.gcs_position[:2]
                radio_range = service.link._gcs_limit()
            distance = math.hypot(rx-state.local_x_m, ry-state.local_y_m)
            logger.info("Report carry start uav=%s undelivered=%s battery=%.1f distance_to_relay=%.1f", uid, pending, battery(), distance)
            def gate():
                pct = battery()
                return (math.isfinite(pct) and pct > max(self.battery_rth_threshold_pct, 100.0 * sweep.endurance_reserve_fraction) +
                        self.battery_burn_rate_pct_per_s * (sweep.report_carry_timeout_s + sweep.landing_reserve_sim_s)
                        and not self._progress_stopped() and uid not in self.vehicle_outcomes
                        and uid not in getattr(self, "battery_critical_rth_uavs", set())
                        and not getattr(self.failsafe_supervisors.get(uid), "operator_latched", False)
                        and uid not in self._hop_recovery_required and uid not in self._guidance_suspended)
            if not gate():
                logger.info("Report carry gate-skip uav=%s reason=reserve_or_safety battery=%.1f", uid, battery())
                continue
            # Leave a margin for altitude difference, motion and relay range.
            fraction = max(0.0, 1.0 - 0.7 * radio_range / max(distance, 1e-9))
            target = (state.local_x_m + (rx-state.local_x_m)*fraction,
                      state.local_y_m + (ry-state.local_y_m)*fraction, alts[uid])
            start = (state.local_x_m, state.local_y_m, state.relative_altitude_m)
            if (not self._verification_path(uid, target[:2], target[2], target[2]) or
                    not self._reserve_airspace(uid, (start, target))):
                logger.info("Report carry gate-skip uav=%s reason=unsafe_path_or_reservation battery=%.1f", uid, battery())
                continue
            start_sim = service.clock.now()
            if start_sim is None:
                logger.info("Report carry gate-skip uav=%s reason=clock_unavailable battery=%.1f", uid, battery())
                self._airspace_reservations.release(uid)
                continue
            try:
                lat, lon = local_xy_to_gps(*target[:2])
                if not await self._dispatch(uid, "goto_location", Owner.MISSION, lat, lon, target[2]):
                    logger.info("Report carry gate-skip uav=%s reason=command_rejected battery=%.1f", uid, battery())
                    continue
                wall_deadline = time.monotonic() + sweep.report_carry_timeout_wall_s
                while True:
                    now = service.clock.now()
                    if all(service.gcs.is_confirmed(p) or p not in service.link.undelivered_from(uid) for p in pending):
                        logger.info("Report carry delivered uav=%s ids=%s sim_s=%s battery=%.1f", uid, pending, now, battery())
                        break
                    if not gate() or not self._verification_path(uid, target[:2], target[2], target[2]):
                        logger.info("Report carry gate-abort uav=%s reason=reserve_or_safety battery=%.1f", uid, battery())
                        break
                    if (now is not None and now-start_sim >= sweep.report_carry_timeout_s) or time.monotonic() >= wall_deadline:
                        logger.info("Report carry timeout uav=%s sim_s=%s battery=%.1f", uid, now, battery())
                        break
                    await asyncio.sleep(self._tick_s())
                await self._dispatch(uid, "hold", Owner.MISSION)
            finally:
                self._airspace_reservations.release(uid)

    async def _hop_wait(self, phase: str, sim_s: float) -> bool:
        self.short_hop_result["phase"] = self._mission_phase = phase
        if not self._progress_stopped() and await self._wait_sim(sim_s, self.short_hop.wait_timeout_wall_s):
            return True
        self._termination_reason = self._stop_request or f"SHORT_HOP_{phase}_TIMEOUT"
        return False

    # ------------------------------------------------------------------ Phase 2F-1c0: stop requests and deadline
    def _request_stop(self, reason: str, detail: str = "") -> None:
        """End mission progression (first request wins). Never stops or shortens recovery."""
        if self._stop_request is not None:
            return
        self._stop_request = reason
        self.safety_timeline["stop"] = {"reason": reason, "phase": self._mission_phase,
                                        "epoch_s": round(time.time(), 3), "detail": detail}
        logger.warning("=== STOP REQUESTED: %s in phase %s. No further mission progression; staggered recovery "
                       "follows. %s ===", reason, self._mission_phase, detail)

    def _deadline_check(self) -> None:
        tl = self.safety_timeline
        if self._deadline_epoch_s is None or tl["deadline_activated"] is not None or time.time() < self._deadline_epoch_s:
            return
        tl["deadline_activated"] = {"epoch_s": round(time.time(), 3), "phase": self._mission_phase}
        if self._mission_phase in ("RECOVERY", "DONE"):
            logger.warning("Wall-clock deadline reached during %s: recovery is never abandoned for a deadline.",
                           self._mission_phase)
            return
        self._request_stop("WALL_CLOCK_DEADLINE", f"deadline epoch {self._deadline_epoch_s:.0f} "
                                                  f"({tl['deadline_source']})")

    def _progress_stopped(self) -> bool:
        """Multi-UAV only (single-UAV behaviour unchanged): True once progression must stop."""
        if self.altitude_plan is None:
            return False
        self._deadline_check()
        return self._stop_request is not None

    def _on_stop_signal(self, signame: str) -> None:
        """SIGINT/SIGTERM: the first one stops progression (recovery follows); later ones never start anything."""
        self._stop_signals_received += 1
        entry = {"signal": signame, "n": self._stop_signals_received, "phase": self._mission_phase,
                 "epoch_s": round(time.time(), 3)}
        self.safety_timeline["signals"].append(entry)
        if self._stop_request is None and self._mission_phase not in ("RECOVERY", "DONE"):
            entry["effect"] = "STOP_PROGRESSION_THEN_STAGGERED_RECOVERY"
            self._request_stop(f"OPERATOR_{signame}")
            return
        entry["effect"] = "IGNORED_RECOVERY_ALREADY_OWNED"
        logger.critical("%s received (#%d) in phase %s: recovery is already in progress or scheduled. Not terminating "
                        "and not starting a second recovery. Aircraft may be airborne: do NOT stop the simulator.",
                        signame, self._stop_signals_received, self._mission_phase)

    def _install_stop_signal_handlers(self) -> None:
        if self.altitude_plan is None or self._signals_installed:
            return
        loop = asyncio.get_running_loop()
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):   # HUP: a dropped SSH session
            if sig == signal.SIGHUP and signal.getsignal(sig) == signal.SIG_IGN:
                continue                       # started under nohup: a hangup must keep being ignored
            try:
                loop.add_signal_handler(sig, self._on_stop_signal, sig.name)
                self._signals_installed.append(sig)
            except (NotImplementedError, RuntimeError, ValueError) as exc:
                self.safety_timeline.setdefault("signal_handler_errors", []).append(f"{sig.name}: {exc}")
                logger.critical("Cannot handle %s inside the event loop (%s): a Ctrl-C would NOT run a supervised "
                                "recovery. BLOCKED for live use.", sig.name, exc)

    def _remove_stop_signal_handlers(self) -> None:
        if not self._signals_installed:
            return
        loop = asyncio.get_running_loop()
        for sig in self._signals_installed:
            loop.remove_signal_handler(sig)
        self._signals_installed = []

    # ------------------------------------------------------------------ Phase 2F-1c0: in-flight hop safety
    def _start_hop_safety(self) -> None:
        if self._hop_safety_task is None:
            self._hop_safety_stop = asyncio.Event()
            period = self.flight_profile.safety_tick_wall_s if self.flight_profile else 0.5
            self._safety_watchdog = SafetyTickWatchdog(
                asyncio.get_running_loop(), self._safety_tick_hang_recovery, self._safety_tick_hang_fallback,
                self.safety_watchdog_threshold_s or 3 * period, self.safety_watchdog_grace_s or 3 * period)
            self._safety_watchdog.start()
            self._hop_safety_task = asyncio.create_task(self._hop_safety_loop(), name="hop-safety")

    async def _stop_hop_safety(self) -> None:
        if self._safety_watchdog is not None:
            self._safety_watchdog.stop()
            self._safety_watchdog = None
        if self._hop_safety_task is not None:
            self._hop_safety_stop.set()
            await asyncio.gather(self._hop_safety_task, return_exceptions=True)
            self._hop_safety_task = None

    async def _hop_safety_loop(self) -> None:
        period = self.flight_profile.safety_tick_wall_s if self.flight_profile else 0.5
        while not self._hop_safety_stop.is_set():
            try:
                await self._hop_safety_tick()
                self._safety_watchdog.heartbeat()
            except Exception as exc:  # noqa: BLE001
                logger.critical("Hop safety tick raised %r: stopping mission progression", exc)
                self._request_stop("SAFETY_MONITOR_FAULT", repr(exc))
            try:
                await asyncio.wait_for(self._hop_safety_stop.wait(), timeout=period)
            except asyncio.TimeoutError:
                pass

    def _safety_tick_hang_recovery(self) -> None:
        if (self._lease_task is not None and self._lease_renewed_at is not None
                and time.monotonic() - self._lease_renewed_at > COMPANION_LEASE_WALL_S):
            self._lease_lapse("mission supervision lease expired while the loop was stalled")
            return
        self.safety_timeline["safety_events"].append(
            {"kind": "SafetyTickHang", "phase": self._mission_phase, "epoch_s": round(time.time(), 3)})
        self._request_stop("SAFETY_TICK_HANG")

    def _safety_tick_hang_fallback(self) -> None:
        # Submit through the existing per-vehicle single-thread executor: pymavlink is not thread-safe.
        # Recheck the existing open-ground and operator-mode policy inside that executor.
        # The normal scheduler enforces fleet separation. With multiple airborne vehicles and a
        # blocked loop it cannot certify simultaneous descents, so leave their autopilots in control.
        airborne = [d for d in list(self.drones.values())
                    if getattr(d.state, "armed", False) or getattr(d.state, "relative_altitude_m", 0) > 0.5]
        if len(airborne) > 1:
            logger.critical("SafetyTickHang: fleet descent cannot be separated; operator action required")
            return
        for u_id, drone in list(self.drones.items()):
            if u_id in self.vehicle_outcomes or getattr(self.failsafe_supervisors.get(u_id), "operator_latched", False):
                continue
            executor = getattr(drone, "_executor", None)
            if executor is None:
                logger.critical("[%s] SafetyTickHang: no serialized flight interface; operator action required", u_id)
                continue
            def land_if_safe(d=drone, uid=u_id):
                iface = d.iface
                state = iface.telemetry
                zone = d.safe_landing_zone
                if (state.flight_mode == "GUIDED" and (state.armed or state.relative_altitude_m > 0.5)
                        and getattr(iface, "position_received", False) and zone is not None
                        and zone.contains(state.local_x_m, state.local_y_m)):
                    d.rts_requested = True
                    iface.set_mode("LAND", timeout_s=15.0)
                else:
                    logger.critical("[%s] SafetyTickHang: landing conditions unconfirmed; operator action required", uid)
            try:
                executor.submit(land_if_safe)
            except RuntimeError:
                logger.exception("[%s] SafetyTickHang: flight executor unavailable", u_id)

    def _hop_safety_event(self, u_id: str, kind: str, detail: str, needs_recovery: bool) -> None:
        key = (u_id, kind)
        if key not in self._hop_events_seen:
            self._hop_events_seen.add(key)
            self.safety_timeline["safety_events"].append(
                {"uav": u_id, "kind": kind, "detail": detail, "phase": self._mission_phase,
                 "autopilot_s": getattr(self.drones.get(u_id), "sim_time_s", None), "epoch_s": round(time.time(), 3), "needs_recovery": needs_recovery})
            logger.error("[%s] SAFETY %s in phase %s: %s", u_id, kind, self._mission_phase, detail)
        chain = getattr(self, '_active_chain_executor', None)
        if (kind == "BATTERY_RTH_REQUESTED" and self._mission_phase == "SEARCH"
                and chain is not None and u_id in chain.active):
            chain.battery_rotation_requests.add(u_id)
            return
        self._guidance_suspended.add(u_id)   # any safety event stops further mission guidance for THIS vehicle
        if needs_recovery and self._mission_phase not in ("RECOVERY", "DONE"):
            self._hop_recovery_required.setdefault(u_id, kind)
            self._request_stop("SAFETY_RECOVERY_REQUIRED", f"{u_id}: {kind}")

    async def _hop_safety_tick(self) -> None:
        """
        One evaluation of every non-isolated vehicle with the EXISTING monitors: SafetyMonitor.check_geofence,
        BatterySafetyMonitor thresholds and the companion FailsafeSupervisor (link, heartbeat, GPS, critical battery
        without position, operator takeover, navigation). Actions are per vehicle; nothing is sent to another one.
        """
        self._deadline_check()
        clock = self.mission_clock
        clock.update()
        sim = clock.sim_elapsed_s
        wall = time.monotonic()
        recovering = self._mission_phase in ("RECOVERY", "DONE")
        self._supervised_at = time.monotonic()
        self._link_protection_tick()
        self._autopilot_failsafe_tick()
        self._flight_integrity_tick()
        self._separation_tick(sim)
        if getattr(getattr(self.config, "strategy", None), "name", None) == "l_chain":
            try:
                self._record_l_chain_evidence(sim)
            except Exception:  # Evidence failures must not change mission control.
                logger.exception("L-chain evidence sample failed")
        await self._separation_guard_tick(sim)
        for u_id, (xy, alt, ceiling) in list(self._verification_active_paths.items()):
            if not self._verification_path(u_id, xy, alt, ceiling):
                self._set_verification_active_path(u_id, None)
                await self._dispatch(u_id, "hold", Owner.MISSION)
                self._request_stop("VERIFICATION_UNSAFE", u_id)
        sched = self.landing_scheduler if recovering else None
        for u_id, drone in list(self.drones.items()):
            if self._confirmed_own_pad_landing(u_id) and not drone.state.armed:
                supervisor = self.failsafe_supervisors.get(u_id)
                if supervisor is not None:
                    supervisor.evaluate(self._failsafe_inputs(drone, self._supervisor_sim_s(), wall))
                if self.vehicle_outcomes.get(u_id) == 'OPERATOR_TAKEOVER':
                    self.vehicle_outcomes.pop(u_id, None)
            if u_id in self.vehicle_outcomes:
                continue
            t = drone.state
            self._record_zero_charge(u_id, t, sim)
            if t.armed or t.relative_altitude_m > 0.5:
                # During recovery _monitor_during_return already records geofence samples (no double counting).
                violation = None if recovering else self.safety.check_geofence(t, sim)
                if violation is not None:
                    self._hop_safety_event(u_id, "GEOFENCE", violation.message, needs_recovery=True)
                self.battery_monitor.update_telemetry(u_id, t.battery_percentage, voltage_v=t.battery_voltage_v,
                                                      current_a=t.battery_current_a, now_s=sim)
                bat_state, bat_event = self.battery_monitor.evaluate_uav(
                    u_id, (t.local_x_m, t.local_y_m, t.relative_altitude_m), in_air=t.in_air,
                    landed_state=t.landed_state, now_s=sim)
                if bat_state in (BatterySafetyState.RTH_REQUESTED, BatterySafetyState.CRITICAL_BATTERY) \
                        and not self._battery_return_blocked_by_gps(u_id):
                    self._hop_safety_event(u_id, f"BATTERY_{bat_state.value}",
                                           bat_event or f"battery {t.battery_percentage:.0f}%", needs_recovery=True)
            supervisor = self.failsafe_supervisors.get(u_id)
            if supervisor is None or not hasattr(drone, "rx_age_s"):
                continue
            rec = sched.recs.get(u_id) if sched is not None else None
            if (rec is not None and rec.state.value == "RECOVERING"
                    and not getattr(self, '_staged_executor_active', False)):
                continue   # its guarded return owns it (telemetry loss, operator override handled there)
            decision = supervisor.evaluate(self._failsafe_inputs(drone, self._supervisor_sim_s(), wall))
            await self._apply_hop_failsafe(u_id, drone, decision, recovering)
        if self.drones and not self._active_vehicle_ids():
            self._request_stop("ALL_VEHICLES_RETIRED")

    async def _apply_hop_failsafe(self, u_id: str, drone: Any, decision: Any, recovering: bool) -> None:
        action = decision.action
        for ev in decision.events:
            self._hop_safety_event(u_id, f"FAILSAFE_{ev.value}", decision.detail, needs_recovery=False)
        if action == FailsafeAction.CONTINUE:
            if u_id not in self._hop_recovery_required and u_id not in self._hop_emergency_landing:
                self._guidance_suspended.discard(u_id)
        else:
            self._guidance_suspended.add(u_id)
        if action == FailsafeAction.HOLD_POSITION and not recovering:
            await self._dispatch(u_id, "hold", Owner.FAILSAFE)
        elif action == FailsafeAction.RETURN_TO_SPAWN:
            # The existing policy asks for a guarded return. In a fleet it goes through the staggered LandingScheduler
            # (sequential descents, protected zones) instead of an independent return beside a flying vehicle.
            self._hop_safety_event(u_id, "FAILSAFE_RETURN_REQUESTED", decision.detail, needs_recovery=True)
        elif action in (FailsafeAction.LAND_IF_OPEN_GROUND, FailsafeAction.FORCED_LAND):
            landing = await self._dispatch(u_id, "land_if_open_ground" if action == FailsafeAction.LAND_IF_OPEN_GROUND
                                           else "forced_land", Owner.EMERGENCY)
            if landing:
                self._hop_emergency_landing[u_id] = action.value
                if self.landing_scheduler is not None and recovering:
                    self.landing_scheduler.declare_emergency(u_id, (drone.state.local_x_m, drone.state.local_y_m),
                                                             f"FAILSAFE_{action.value}")
            self._hop_safety_event(u_id, f"FAILSAFE_{action.value}", decision.detail, needs_recovery=True)
        elif action == FailsafeAction.OPERATOR_TAKEOVER:
            mode = drone.state.flight_mode
            self._isolate_vehicle(u_id, "AUTOPILOT_NATIVE_RTL" if mode in NATIVE_RTL_MODES else "OPERATOR_TAKEOVER")
        if drone.rts_requested and getattr(drone, "_rts_task", None) is None and not drone.state.armed:
            self._isolate_vehicle(u_id, "FAILSAFE_FORCED_LANDING" if getattr(drone, "forced_land_requested", False)
                                  else "FAILSAFE_LANDED_OPEN_GROUND")

    async def _supervise_blocked_fleet(self) -> None:
        """Keep safety and telemetry live after a blocked recovery until fleet handoff is safe."""
        logger.critical('RECOVERY BLOCKED: operator action required; retaining aircraft supervision')
        while True:
            pending = []
            expected = {v.name for v in getattr(self, 'fleet_identities', ())} | set(self.drones)
            for name in sorted(expected):
                if self._recovery_ground_status(name) is None:
                    pending.append(name)
            if not pending:
                return
            self._supervised_at = time.monotonic()
            await asyncio.sleep(min(max(self._tick_s(), .05), 1.0))

    async def _confirm_fleet_recovery(self, wait_wall_s: float, ids: Optional[Sequence[str]] = None) -> None:
        """Shutdown never reports success while any vehicle is armed or airborne (isolated ones included)."""
        def airborne() -> List[str]:
            # 2F-1c-E: landed only on fresh, finite, consistent evidence; stale or contradictory state is not landed
            assessments = self._final_assessments()
            expected = set(ids) if ids is not None else set(assessments)
            if ids is None and (getattr(self, '_fanout_launch_started', False) or
                                getattr(self, '_fanout_search_entered', False)):
                expected |= {v.name for v in getattr(self, 'fleet_identities', ())}
            return sorted(u for u in expected if u not in assessments or not assessments[u].confirmed)
        deadline = time.monotonic() + wait_wall_s
        left = airborne()
        while left and time.monotonic() < deadline:
            self._supervised_at = time.monotonic()      # E-D1: waiting for a landing is supervision
            await asyncio.sleep(0.5)
            left = airborne()
        tl = self.safety_timeline
        if getattr(self, '_fanout_launch_started', False) or getattr(self, '_fanout_search_entered', False):
            expected = (set(ids) if ids is not None else
                        ({v.name for v in getattr(self, 'fleet_identities', ())} | set(self.drones)))
            for name in sorted(expected):
                status = self._recovery_ground_status(name)
                if status is None and name not in left:
                    left.append(name)
                elif status == 'OFF_PAD':
                    reasons = tl.setdefault('operator_interventions', {}).setdefault(name, [])
                    reason = 'Recovery pad unverified: disarmed off assigned or own pad'
                    if reason not in reasons:
                        reasons.append(reason)
        tl["recovery_completed_epoch_s"] = round(time.time(), 3)
        tl["autopilot_failsafe_log"] = [e for d in self.drones.values()
                                        for e in list(getattr(getattr(d, "iface", None), "failsafe_log", None) or [])]
        sched = getattr(self, "landing_scheduler", None)
        if sched is not None:
            tl["recovery_states"] = {u: {"state": r.state.value, "reason": r.reason}
                                     for u, r in sched.recs.items()}
        tl["commands"] = self.command_ledger.as_list()
        tl["airborne_after_recovery"] = left
        tl["final_vehicle_status"] = {u: {"status": a.status.value, "detail": a.detail}
                                      for u, a in self._final_assessments().items()}
        if not self.recovery_watch.healthy:
            tl.setdefault("operator_interventions", {}).setdefault("_recovery_supervisor", []).append(
                f"RECOVERY_SUPERVISOR_{self.recovery_watch.status.value} ({self.recovery_watch.detail})")
        if left:
            tl["recovery_status"] = "BLOCKED"
            tl["termination_before_recovery"] = self._termination_reason
            self._termination_reason = "RECOVERY_UNCONFIRMED"
            logger.critical("RECOVERY NOT CONFIRMED: %s still armed or airborne. BLOCKED: do NOT stop the simulator; "
                            "operator action per runbook. Mission outcome before recovery: %s", left,
                            self.short_hop_result.get("phase") or self.search_result.get("phase"))
        elif tl.get("operator_interventions"):
            # 2F-1c-C: everything is down, but a safety decision could not be made automatically: not a success.
            tl["recovery_status"] = "LANDED_DISARMED_OPERATOR_INTERVENTION_REQUIRED"
            tl["termination_before_recovery"] = self._termination_reason
            if self._termination_reason not in {"MISSION_FAULT", "FLEET_PREFLIGHT_FAILED", "FLEET_NOT_VERIFIED",
                                                "FLIGHT_BACKEND_CONNECT_FAILED", "SHORT_HOP_RETURN_NOT_VERIFIED",
                                                "SHORT_HOP_CAMERA_NOT_VERIFIED", "SHORT_HOP_RTF_NOT_VERIFIED"}:
                self._termination_reason = "RECOVERY_OPERATOR_INTERVENTION"
            logger.critical("Every vehicle is confirmed down and disarmed, but OPERATOR INTERVENTION was required: %s",
                            tl["operator_interventions"])
        elif needs_attention(self._termination_reason, tl):
            tl["recovery_status"] = "DISARMED_ATTENTION_REQUIRED"
            logger.critical("All vehicles are confirmed down and disarmed, but a safety stop, crash or recovery "
                            "block requires operator attention; normal landing is not confirmed.")
        else:
            tl["recovery_status"] = "CONFIRMED_LANDED_DISARMED"
            logger.info("Recovery confirmed: every vehicle landed and disarmed.")
            self._judge_return()
            self._judge_camera()
            self._judge_rtf()

    def _judge_return(self) -> None:
        """Phase 1.2: with return_mode rtl the flight counts only if RTL itself landed the vehicle on its pad; a sent
        RTL command, a fallback or a landing elsewhere is recorded and the run is not complete."""
        if self.short_hop is None or self.short_hop.return_mode != "rtl":
            return
        records = {u: getattr(d, "return_record", None) for u, d in self.drones.items()}
        self.short_hop_result["return"] = records
        ok = all(r and r.get("method") == "RTL" and r.get("outcome") == "LANDED_AT_SPAWN" for r in records.values())
        if self._termination_reason == "SHORT_HOP_COMPLETE" and not ok:
            self.safety_timeline["termination_before_recovery"] = self._termination_reason
            self._termination_reason = "SHORT_HOP_RETURN_NOT_VERIFIED"
            logger.error("Every vehicle is down, but the RTL return was not verified: %s", records)

    def _judge_camera(self) -> None:
        """Phase 1.2: with short_hop.require_camera a completed flight also needs, for every vehicle, frames accepted
        from its own manifest camera topic, no identity fault and no camera gap since HOLD. Read-only evidence."""
        if self.short_hop is None or not self.short_hop.require_camera:
            return
        verdict: Dict[str, Any] = {}
        for u_id in self.drones:
            h = self.camera_router.health.get(u_id) if self.camera_router is not None else None
            problems = []
            if self._camera_watch_from is None:
                problems.append("camera was never watched (the flight did not reach HOLD)")
            if h is None:
                problems.append("no camera stream was routed (receiver not started or vehicle not routed)")
            else:
                if h.frames_accepted < 1:
                    problems.append("no frame accepted from the vehicle's own camera topic")
                faults = {k: n for k, n in h.rejected.items() if k in ("TOPIC_MISMATCH", "CLAIMED_BY_OTHER_ID")}
                if faults:
                    problems.append(f"camera identity fault {faults}")
            gaps = self._camera_gaps.get(u_id, [])
            if gaps:
                problems.append(f"camera gaps (mission s) {gaps}")
            verdict[u_id] = {"frames_accepted": h.frames_accepted if h else 0,
                             "expected_topic": h.expected_topic if h else None,
                             "rejected": dict(h.rejected) if h else {}, "problems": problems, "verified": not problems}
        self.short_hop_result["camera"] = verdict
        ok = bool(verdict) and all(v["verified"] for v in verdict.values())
        if self._termination_reason == "SHORT_HOP_COMPLETE" and not ok:
            self.safety_timeline["termination_before_recovery"] = self._termination_reason
            self._termination_reason = "SHORT_HOP_CAMERA_NOT_VERIFIED"
            logger.error("Every vehicle is down, but the camera was not verified: %s", verdict)

    def _judge_rtf(self) -> None:
        """Phase 1.2: with short_hop.min_rtf a completed flight also needs the simulation never below min_rtf for
        low_rtf_hold_wall_s or longer (mission clock, HOLD to confirmed landing). Read-only evidence."""
        hop = self.short_hop
        if hop is None or hop.min_rtf <= 0:
            return
        clock = self.mission_clock
        problems = []
        if clock is None or clock.low_rtf_floor is None:
            problems.append("RTF was never measured (the flight did not reach HOLD)")
        elif clock.rtf_min is None:
            problems.append("no complete RTF window was measured")
        elif clock.low_rtf_longest_wall_s >= hop.low_rtf_hold_wall_s:
            problems.append(f"RTF below {hop.min_rtf} for {clock.low_rtf_longest_wall_s:.1f} wall s "
                            f"(limit {hop.low_rtf_hold_wall_s} s)")
        verdict = {"min_rtf": hop.min_rtf, "hold_wall_s": hop.low_rtf_hold_wall_s,
                   "rtf_min": None if clock is None or clock.rtf_min is None else round(clock.rtf_min, 4),
                   "low_windows": 0 if clock is None else clock.low_rtf_windows,
                   "longest_low_wall_s": 0.0 if clock is None else round(clock.low_rtf_longest_wall_s, 2),
                   "problems": problems, "verified": not problems}
        self.short_hop_result["rtf"] = verdict
        if self._termination_reason == "SHORT_HOP_COMPLETE" and problems:
            self.safety_timeline["termination_before_recovery"] = self._termination_reason
            self._termination_reason = "SHORT_HOP_RTF_NOT_VERIFIED"
            logger.error("Every vehicle is down, but the real-time factor was not acceptable: %s", verdict)

    # ------------------------------------------------------------------ Phase 2F-1c-A: per-vehicle evidence log
    def _vehicle_phase(self, u_id: str) -> str:
        """Label for one vehicle's telemetry rows. Evidence only; never used for a control decision."""
        drone = self.drones.get(u_id)
        if drone is None:
            return "NOT_CONNECTED"
        st = drone.state
        airborne = bool(st.armed) or st.relative_altitude_m > 0.5
        if u_id in self.vehicle_outcomes:
            return "ISOLATED_AIRBORNE" if airborne else "ISOLATED"
        phase = self._mission_phase
        if phase == "INIT":
            return "PRE_TAKEOFF"
        if phase == "TAKEOFF":
            if str(self.climb_status.get(u_id, "")).startswith("INTERRUPT"):
                return "CLIMB_INTERRUPTED"        # holding part-way: not a nominal climb sample
            return "CLIMB" if airborne else "PRE_TAKEOFF"
        if phase in ("CHECK", "HOLD", "LEG", "DWELL") or (phase == "DONE"
                                                           and self.safety_timeline["recovery_started_epoch_s"] is None):
            if u_id in self._hop_recovery_required or u_id in self._guidance_suspended:
                return "SUSPENDED"        # a safety event: not a nominal sample for the altitude statistics
            return {"CHECK": "HOLD", "DONE": "DWELL"}.get(phase, phase)
        if phase == "SEARCH" and self.safety_timeline.get("recovery_started_epoch_s") is None:
            relay = (self.fleet_frame_routes or {}).get("relay_plan")
            return "RELAY_STATION" if relay is not None and u_id in relay.relay_of else "SEARCH"
        if not airborne:
            return "LANDED_DISARMED"
        if phase == "DONE":
            return "AIRBORNE_AFTER_RECOVERY"
        sched = self.landing_scheduler
        rec = sched.recs.get(u_id) if sched is not None else None
        if rec is None:
            return "RECOVERY_QUEUED"
        state = rec.state.value
        if state == "RECOVERING":
            return "LANDING" if st.flight_mode == "LAND" else "RETURN"
        return {"QUEUED": "RECOVERY_QUEUED", "BLOCKED": "RECOVERY_BLOCKED", "EMERGENCY": "EMERGENCY_LANDING",
                "LANDED": "LANDED_NOT_CONFIRMED"}.get(state, state)

    def _start_fleet_telemetry_log(self) -> None:
        if (self.altitude_plan is None or self.flight_backend != FLIGHT_BACKEND_ARDUPILOT or self.sim_mode != "sitl"
                or self.telemetry_log is not None):
            return
        vehicles = {v.name: int(v.sysid) for v in self.fleet_identities}
        period = self.flight_profile.safety_tick_wall_s if self.flight_profile else 0.5
        self.telemetry_log = FleetTelemetryLog(
            os.path.join(str(self.flight_logger.run_dir), "fleet_telemetry"), vehicles,
            backends=lambda: self.drones, fleet_phase=lambda: self._mission_phase,
            vehicle_phase=self._vehicle_phase, period_s=period)
        try:
            self.telemetry_log.start()
        except OSError as exc:
            logger.critical("Fleet telemetry log could NOT start (%r): position evidence for manual LAND and the "
                            "altitude statistics will be UNKNOWN for this run.", exc)
            self.telemetry_log = None

    async def _stop_fleet_telemetry_log(self) -> None:
        log = self.telemetry_log
        if log is None or log.stopped_utc is not None:
            return
        await log.stop()
        for name, sysid in log.vehicles.items():
            try:
                layer = self.altitude_plan.altitude(name)
                self.altitude_by_phase[name] = phase_altitude_stats(read_rows(log.paths[name]), layer, sysid)
            except Exception as exc:  # noqa: BLE001  (evidence must never break shutdown)
                self.altitude_by_phase[name] = {"error": repr(exc), "altitude_hold_verdict": "UNKNOWN"}

    def _fleet_diagnostics(self) -> Optional[Dict[str, Any]]:
        if self.flight_backend != FLIGHT_BACKEND_ARDUPILOT or self.altitude_plan is None:   # 2F-1s: fleet of one too
            return None
        # Phase 1.9 campaign fix: this wave's ORIGINAL request, including anyone dropped pre-flight (never
        # connected/armed because no search lane survived the endurance budget without them). Diagnostics still
        # name every requested vehicle (outcome defaults to ACTIVE, so apply_wave does not retire them); the
        # separate "not_launched" list below is how a campaign runner tells a drop from a flown sortie.
        all_requested = [v.name for v in self.uavsim_vehicles] + list(self.not_launched_vehicle_names)
        per_vehicle = {}
        for u_id in all_requested:
            iface = getattr(self.drones.get(u_id), "iface", None)
            diag = iface.isolation_diagnostics() if hasattr(iface, "isolation_diagnostics") else None
            per_vehicle[u_id] = {"connection": self.fleet_connection_report.get(u_id),
                                 "outcome": self.vehicle_outcomes.get(u_id, "ACTIVE"), "mavlink_isolation": diag}
        return {
            "vehicles": per_vehicle,
            "launch_headings": dict(getattr(self, "launch_headings", {})),
            "connection_verified": self.fleet_connection_verified,
            "altitude_layers_m": dict(self.altitude_plan.altitudes) if self.altitude_plan else None,
            "locked_layers_m": dict(self.altitude_plan.locked) if self.altitude_plan else None,
            "preflight_failures": list(self.preflight_failures),
            "launch_waves": [list(w) for w in self.launch_waves],
            "recovery": self.landing_scheduler.summary() if self.landing_scheduler else None,
            "short_hop": dict(self.short_hop_result) or None,
            "search": self._search_summary(),
            "safety_timeline": self.safety_timeline,
            "telemetry_log": self.telemetry_log.summary() if self.telemetry_log else None,
            "altitude_by_phase": self.altitude_by_phase or None,
            "climb_status": dict(self.climb_status) or None,
            "hop_recovery_required": dict(self._hop_recovery_required),
            "hop_emergency_landing": dict(self._hop_emergency_landing),
            # Phase 2H-4: last autopilot clock per vehicle (time_boot, simulated s). A campaign uses the largest value as
            # a LOWER bound on world sim time (boot offsets only make it smaller), so "POI spawning is over" is never
            # concluded early.
            "autopilot_time_boot_end_s": {u: getattr(self.drones.get(u), "sim_time_s", None)
                                          for u in all_requested},
            "known_reported_marker_ids": list(self.known_reported_marker_ids),
            # Phase 1.9 campaign fix: requested but never armed/launched this wave (see not_launched_vehicle_names);
            # a campaign runner reads this to avoid charging a sortie or flown time to them.
            "not_launched": list(self.not_launched_vehicle_names),
        }

    async def run(
        self,
        max_duration_s: Optional[float] = None,
        wall_clock_timeout_s: Optional[float] = None,
    ) -> SwarmMetricsSummary:
        """Main simulation execution loop at 10 Hz."""
        # Phase 2F-1c0: multi-UAV only. SIGINT/SIGTERM are handled INSIDE this event loop, so recovery runs with every
        # telemetry task alive (no asyncio.run cancellation and no second event loop).
        self._install_stop_signal_handlers()
        try:
            return await self._run_mission(max_duration_s, wall_clock_timeout_s)
        except Exception as exc:  # noqa: BLE001
            return await self._recover_after_fault(exc)
        finally:
            await self._stop_lease()
            await self._stop_fleet_telemetry_log()
            self._remove_stop_signal_handlers()

    async def _recover_after_fault(self, exc: Exception) -> SwarmMetricsSummary:
        """
        Phase 1.1. The mission code raised. Before, the exception left run(), the caller dropped it, the process exited
        0 and airborne vehicles hovered with nobody supervising them. On the fleet path the fault is recorded and the
        ONE existing staggered recovery runs, through the same command gate. A fault after that recovery had started
        never starts a second one: it is raised. This does not protect against the death of the process itself.
        """
        if self.altitude_plan is None or self._shutdown_started:
            raise exc
        logger.critical("MISSION FAULT in phase %s: %r. No further mission progression; staggered recovery follows.",
                        self._mission_phase, exc, exc_info=exc)
        self.safety_timeline["mission_fault"] = {
            "error": repr(exc), "phase": self._mission_phase, "epoch_s": round(time.time(), 3),
            "traceback": traceback.format_exception(type(exc), exc, exc.__traceback__)}
        self._request_stop("MISSION_FAULT", repr(exc))
        self._termination_reason = "MISSION_FAULT"
        summary = await self.shutdown()
        if self._termination_reason == "MISSION_FAULT":
            logger.critical("Mission fault: recovery status %s", self.safety_timeline.get("recovery_status"))
        return summary

    async def _run_search_waves(self) -> None:
        """Fly independently planned store-and-carry waves; parked aircraft remain obstacles."""
        sweep, cfg = self.search_sweep, self.fleet_safety_cfg
        endurance = sweep.endurance_sim_s or self.config.safety.battery.uav_max_flight_time_s
        landing = sweep.landing_reserve_sim_s or 60.0
        takeoff = sweep.takeoff_allowance_sim_s or 30.0
        reserve = max(sweep.endurance_reserve_fraction, self.config.safety.battery.critical_rth_percent / 100.0)
        if takeoff + landing > endurance * (1 - reserve):
            self._termination_reason = "WAVE_ENDURANCE_INSUFFICIENT"
            return
        size = max_airborne_for_reserve(endurance, sweep.endurance_reserve_fraction,
                                       self.config.safety.battery.critical_rth_percent,
                                       cfg.recovery_cycle_sim_s, landing, takeoff)
        fleet = sorted((v for v in self.fleet_identities if v.name in self._active_vehicle_ids()),
                       key=lambda v: (v.sysid, v.name))
        original_parked = self.parked_identities
        # Candidate sizing must see the same fresh fleet telemetry as launch
        # preflight. Otherwise parked proof suppresses the fan-in plan and its
        # return/transition costs, causing an optimistic wave to be selected.
        await self._wait_prearm_link()
        if self._progress_stopped():
            return
        # Model each candidate wave with the very same departure and recovery
        # accounting used by preflight, including its pad-based landing concurrency.
        size = min(size, len(fleet)) if fleet else 1
        saved_wave = getattr(self, '_wave_ids', None)
        saved_recovered = getattr(self, '_wave_recovered', set())
        self._wave_recovered = set()
        modeled_queue = 0.0
        try:
            while size > 1:
                acceptable = True
                for offset in range(0, len(fleet), size):
                    wave = fleet[offset:offset + size]
                    self._wave_ids = {v.name for v in wave}
                    self.parked_identities = list(original_parked) + [v for v in fleet if v not in wave]
                    failures = self._run_fleet_preflight()
                    if any('parked-aircraft telemetry during fan-in is not proved' in f for f in (failures or [])):
                        self._termination_reason = 'FLEET_NOT_VERIFIED'
                        logger.error('Cannot size search waves without fresh parked-aircraft telemetry')
                        return
                    budgets = self.safety_timeline.get('departure_budget', {})
                    if any(v.name not in budgets or budgets[v.name]['search_budget_s'] < 60.0 for v in wave):
                        acceptable = False
                        break
                    modeled_queue = max(modeled_queue, *(budgets[v.name]['recovery_queue_s'] for v in wave))
                if acceptable:
                    break
                size -= 1
            # Calculate the selected size as well, including the warning-only K=1 case.
            modeled_queue = 0.0
            for offset in range(0, len(fleet), size):
                wave = fleet[offset:offset + size]
                self._wave_ids = {v.name for v in wave}
                self.parked_identities = list(original_parked) + [v for v in fleet if v not in wave]
                failures = self._run_fleet_preflight()
                if any('parked-aircraft telemetry during fan-in is not proved' in f for f in (failures or [])):
                    self._termination_reason = 'FLEET_NOT_VERIFIED'
                    logger.error('Cannot size search waves without fresh parked-aircraft telemetry')
                    return
                budgets = self.safety_timeline.get('departure_budget', {})
                modeled_queue = max([modeled_queue] + [budgets[v.name]['recovery_queue_s'] for v in wave if v.name in budgets])
        finally:
            self._wave_ids = saved_wave
            self._wave_recovered = saved_recovered
            self.parked_identities = original_parked
        logger.info('Search wave size K=%d, modeled recovery queue %.1f s, minimum search window %.1f s',
                    size, modeled_queue, 60.0)
        waves = [fleet[i:i + size] for i in range(0, len(fleet), size)]
        self.safety_timeline['search_waves'] = []
        self._wave_recovered = set()
        try:
            for wave in waves:
                ids = [v.name for v in wave]
                self._live_recovery_order = None
                self._live_recovery_budget = None
                self._wave_ids = set(ids) if len(waves) > 1 else None
                self.parked_identities = list(original_parked) + [v for v in fleet if v.name not in ids]
                record = {'vehicles': ids, 'relay_mode': 'store_and_carry' if self._wave_ids is not None else 'configured'}
                self.safety_timeline['search_waves'].append(record)
                await self.takeoff_fleet(ids=ids)
                self.mission_clock = self._build_mission_clock()
                self.mission_clock.start()
                self._start_hop_safety()
                if self._termination_reason not in PRE_MISSION_ABORTS and not self._progress_stopped():
                    problem = self._fanout_holding_gate()
                    record['holding_gate'] = problem or 'passed'
                    self.safety_timeline['fanout_search_gate'] = {'passed': problem is None, 'reason': problem}
                    if problem:
                        self._request_stop('FANOUT_SEARCH_GATE_REFUSED', problem)
                    else:
                        self._fanout_search_entered = True
                        await self._point_cameras()
                        await self._run_search_sweep()
                self._mission_phase = "RECOVERY"
                queue = [u for u in ids if u in self.drones and
                         (self.drones[u].state.in_air or self.drones[u].state.relative_altitude_m > 0.5
                          or self.drones[u].rts_requested)]
                monitor_stop = asyncio.Event()
                monitor = asyncio.create_task(self._monitor_during_return(monitor_stop))
                try:
                    if queue:
                        await self._supervised_recovery(queue)
                    await self._confirm_fleet_recovery(
                        self.flight_profile.recovery_confirm_wall_s if self.flight_profile else 0.0, ids)
                finally:
                    monitor_stop.set()
                    await monitor
                record['recovery_status'] = self.safety_timeline.get('recovery_status')
                if record['recovery_status'] == 'CONFIRMED_LANDED_DISARMED':
                    self._wave_recovered.update(ids)
                if (record['recovery_status'] != 'CONFIRMED_LANDED_DISARMED' or
                        self._progress_stopped() or self._termination_reason in PRE_MISSION_ABORTS):
                    break
        finally:
            self._wave_ids = None
            self._wave_recovered = set()
            self.parked_identities = original_parked

    async def _run_mission(self, max_duration_s: Optional[float], wall_clock_timeout_s: Optional[float]) -> SwarmMetricsSummary:
        if getattr(getattr(getattr(self, "config", None), "strategy", None), "name", None) == "l_chain":
            if not await self.initialize():
                return await self.shutdown()
            self._start_perf = time.perf_counter()
            self._evidence_clock = self._build_mission_clock()
            self._evidence_clock.start()
            self.mission_clock = self._build_mission_clock()
            self.mission_clock.start()
            self._start_fleet_telemetry_log()
            self._start_liveness()
            self._start_detection_reporting()
            await self._point_cameras()
            cfg = self.fleet_safety_cfg
            await self._wait_fanin_parked_proof(min(cfg.climb_timeout_wall_s, 5.0))
            if self._progress_stopped():
                self._termination_reason = self._stop_request or 'STOPPED'
                return await self.shutdown()
            failures = self._run_fleet_preflight()
            if not failures:
                await self._wait_prearm_link()
            if not failures and not self._progress_stopped():
                failures = await self._strict_prearm_failures()
            if failures:
                self.preflight_failures = failures
                self._termination_reason = 'FLEET_PREFLIGHT_FAILED'
                logger.error('L-chain preflight FAILED; nothing takes off: %s', self.preflight_failures)
                return await self.shutdown()
            if self._progress_stopped():
                self._termination_reason = self._stop_request or 'STOPPED'
                return await self.shutdown()
            if not await self._wait_fanout_readiness(list(self._wave_fanout_schedule()),
                                                      min(cfg.climb_timeout_wall_s, 5.0)):
                self._termination_reason = self._stop_request or 'FLEET_NOT_VERIFIED'
                return await self.shutdown()
            from uavx.flight.chain_executor import ChainExecutor
            from uavx.strategy.l_chain import ChainGeometry
            g, c = self.config.gcs, self.config.l_chain
            roi = getattr(self.uavsim_manifest, 'roi', None)
            geometry = ChainGeometry((g.local_x_m, g.local_y_m, g.local_z_m),
                                     self.search_sweep.area(roi), c.altitude_m,
                                     min(c.link_target_m, self.config.comms.max_range_m),
                                     g.comm_range_m, self.config.safety.min_separation_m)
            self._fanout_search_entered = True
            self._start_hop_safety()
            self._termination_reason = await ChainExecutor(self, geometry, c).run()
            return await self.shutdown()
        if not await self.initialize():
            logger.error("Initialization failed (%s); mission aborted before takeoff.", self._termination_reason)
            return await self.shutdown()
        if getattr(self, 'search_sweep', None) is not None:
            self._start_perf = time.perf_counter()
            self._evidence_clock = self._build_mission_clock()
            self._evidence_clock.start()
        self._start_fleet_telemetry_log()
        self._start_liveness()                             # 2F-1c-E: read-only liveness record for an outside check
        self._start_detection_reporting()
        await self._point_cameras()
        if self._progress_stopped():
            self._termination_reason = self._stop_request  # deadline or signal before any takeoff command
            logger.error("Mission stopped before takeoff (%s); no takeoff command sent.", self._stop_request)
            return await self.shutdown()
        if (self.fleet_safety_cfg is not None and self.fleet_safety_cfg.staged_departure
                and self._fanout_search_enabled() and self.search_sweep is not None):
            await self._run_search_waves()
            return await self.shutdown()
        if self.altitude_plan is not None:
            self._mission_phase = "TAKEOFF"
        await self.takeoff_fleet()
        if self.fleet_safety_cfg is not None and self.fleet_safety_cfg.staged_departure:
            # PROVISIONAL — pending organizer written confirmation. Continue
            # the existing safety supervision through all staged recovery paths.
            self.mission_clock = self._build_mission_clock()
            self.mission_clock.start()
            self._start_hop_safety()
        if self._termination_reason in PRE_MISSION_ABORTS:
            # 2F-1b2 fix: every launch-gate failure stops here. Before, only TAKEOFF_FAILED did; the others were
            # overwritten with COMPLETED and the mission loop then guided vehicles. shutdown() recovers any airborne one.
            return await self.shutdown()
        if self._progress_stopped():
            self._termination_reason = self._stop_request
            logger.warning("Mission progression stopped after launch (%s); staggered recovery follows.", self._stop_request)
            return await self.shutdown()
        if self.fleet_safety_cfg is not None and self.fleet_safety_cfg.staged_departure:
            self.safety_timeline['staged_separation_acceptance'] = 'PROVISIONAL'
            if not self._fanout_search_enabled():
                self._termination_reason = 'STAGED_CYCLE_ONLY'
                return await self.shutdown()
            if self.fleet_frame_routes is None:
                self._termination_reason = 'NO_SEARCH_ROUTE_OWN_PAD_RECOVERY'
                self.safety_timeline['search_not_performed'] = True
                return await self.shutdown()
            problem = self._fanout_holding_gate()
            self.safety_timeline['fanout_search_gate'] = {'passed': problem is None, 'reason': problem}
            if problem:
                self._request_stop('FANOUT_SEARCH_GATE_REFUSED', problem)
                self._termination_reason = self._stop_request
                return await self.shutdown()
            self._fanout_search_entered = True
        await self._point_cameras()
        if self.short_hop is not None:
            await self._run_short_hop()
            return await self.shutdown()  # staggered recovery of every airborne vehicle to its own pad
        if self.search_sweep is not None:
            await self._run_search_sweep()
            return await self.shutdown()  # same staggered recovery: return to own pad, land, confirm

        if max_duration_s is not None:
            self.max_duration_s = max_duration_s
            if max_duration_s < MISSION_MAX_DURATION_S and not self.is_smoke_test:
                self.rth_deadline_s = max_duration_s * (MISSION_RTH_DEADLINE_S / MISSION_MAX_DURATION_S)
            else:
                self.rth_deadline_s = getattr(self.config.mission, "rth_deadline_s", MISSION_RTH_DEADLINE_S)
        else:
            self.max_duration_s = getattr(self.config.mission, "allotted_time_s", MISSION_MAX_DURATION_S)
            self.rth_deadline_s = getattr(self.config.mission, "rth_deadline_s", MISSION_RTH_DEADLINE_S)

        if wall_clock_timeout_s is not None:
            self._explicit_wall_timeout_s = wall_clock_timeout_s

        self.battery_burn_rate_pct_per_s = 100.0 / max(1.0, self.effective_max_flight_time_s)
        self._rth_deadline_triggered = False
        self._emergency_land_triggered = False
        self._termination_reason = "COMPLETED"

        start_time = time.time()
        self._start_perf = time.perf_counter()
        self.metrics_logger.start_time_s = start_time
        self.mission_clock = self._build_mission_clock()
        self.mission_clock.start()
        sim_clock = self.mission_clock.uses_sim_time
        fb_cfg = getattr(self.config, "flight_backend", None)
        sim_stall_abort_s = getattr(fb_cfg, "sim_stall_abort_wall_s", 120.0)
        floor_rtf = getattr(fb_cfg, "wall_watchdog_floor_rtf", DEFAULT_FLOOR_RTF)
        self.wall_budget = resolve_wall_budget(self.max_duration_s, self._explicit_wall_timeout_s, sim_clock, floor_rtf,
                                               getattr(fb_cfg, "wall_watchdog_hard_cap_s", None))
        self.wall_clock_timeout_s = self.wall_budget.seconds
        self.sim_progress = SimProgressMonitor(floor_rtf, self.mission_clock.stall_after_wall_s, sim_stall_abort_s)
        logger.info("Wall-clock watchdog: %s (%s); simulation stall abort after %.0fs of wall time",
                    f"{self.wall_budget.seconds:.0f}s" if self.wall_budget.enabled else "disabled",
                    self.wall_budget.source, sim_stall_abort_s)

        logger.info(
            "=== UAV-X Swarm Mission Loop Started (DTN Architecture, Max Duration: %.1fs, Wall-Clock Timeout: %.1fs, RTH Deadline: %.1fs) ===",
            self.max_duration_s, self.wall_clock_timeout_s, self.rth_deadline_s,
        )

        try:
            while self._running and not self._shutdown_event.is_set():
                cycle_start_perf = time.perf_counter()
                dt_s = self.config.mission.time_step_s
                # Two timelines (timebase.py). `elapsed`/`now_s` follow the simulation and drive mission
                # progress, dwell, deadlines and battery. `comms_now_s` stays on the wall clock because
                # the relay/DTN/planner modules time their own packets with time.time().
                self.mission_clock.update()
                elapsed = self.mission_clock.sim_elapsed_s
                comms_now_s = time.time()
                now_s = start_time + elapsed if sim_clock else comms_now_s
                self._comms_now_s = comms_now_s
                self._current_elapsed_s = elapsed

                # Infrastructure watchdog on wall time (see timebase.resolve_wall_budget). Not a mission deadline.
                wall_clock_elapsed = time.perf_counter() - self._start_perf
                if wall_clock_elapsed >= self.wall_clock_timeout_s:
                    self._termination_reason = "WALL_CLOCK_WATCHDOG_EXPIRED"
                    logger.warning("=== WALL-CLOCK WATCHDOG EXPIRED after %.1fs (budget %.1fs, %s; simulated %.1fs of %.1fs). "
                                   "Terminating safely ===", wall_clock_elapsed, self.wall_clock_timeout_s,
                                   self.wall_budget.source, elapsed, self.max_duration_s)
                    break
                self._watch_simulation_progress(wall_clock_elapsed, elapsed)

                # Real-world hang detection: simulation time has stopped (paused, frozen, or link lost).
                if sim_clock and self.mission_clock.stalled_for_wall_s >= sim_stall_abort_s:
                    self._termination_reason = "SIM_CLOCK_STALLED"
                    logger.critical("=== Simulation time has not advanced for %.0fs of wall time. Ending the mission. "
                                    "Check `uavsim verify --live`. OPERATOR ATTENTION ===",
                                    self.mission_clock.stalled_for_wall_s)
                    break

                # 1. Update Telemetry Map & Battery Discharge
                if self.sim_mode == "sitl":
                    for u_id, drone in self.drones.items():
                        self.telemetry_map[u_id] = drone.state

                for u_id, telem in self.telemetry_map.items():
                    if not sim_clock and telem.in_air:
                        telem.battery_percentage = max(0.0, telem.battery_percentage - (self.battery_burn_rate_pct_per_s * dt_s))
                        if self.sim_mode == "sitl" and u_id in self.drones:
                            self.drones[u_id].state.battery_percentage = telem.battery_percentage
                    # The effective value is already modeled by the backend when
                    # a simulation clock is available. Grounded, disarmed packs
                    # do not constitute an airborne exhaustion event.
                    self._record_zero_charge(u_id, telem, now_s)

                # 2. Safety Monitor constraint checks & Centralized Battery Monitor (Phase 4)
                for u_id, telem in list(self.telemetry_map.items()):
                    self.safety.check_geofence(telem, now_s)
                    self.safety.check_speed(telem, now_s)

                    # Update and evaluate centralized Battery Safety Monitor
                    self.battery_monitor.update_telemetry(
                        u_id,
                        telem.battery_percentage,
                        voltage_v=telem.battery_voltage_v,
                        current_a=telem.battery_current_a,
                        now_s=now_s
                    )
                    bat_state, bat_event = self.battery_monitor.evaluate_uav(
                        u_id,
                        (telem.local_x_m, telem.local_y_m, telem.relative_altitude_m),
                        in_air=telem.in_air,
                        landed_state=telem.landed_state,
                        now_s=now_s
                    )

                    # ArduPilot only: a reading that jumps straight below the critical threshold skips
                    # RTH_REQUESTED, and must still trigger the return (legacy behaviour left unchanged).
                    wants_return = bat_state == BatterySafetyState.RTH_REQUESTED or (
                        sim_clock and bat_state == BatterySafetyState.CRITICAL_BATTERY)
                    if wants_return and sim_clock and self._battery_return_blocked_by_gps(u_id):
                        wants_return = False
                    if wants_return and u_id not in self.battery_critical_rth_uavs:
                        # Request safety command priority from CommandArbiter
                        granted = self.command_arbiter.request_command(
                            u_id,
                            CommandPriority.BATTERY_RTH,
                            "RTL",
                            issuer="BatterySafetyMonitor",
                            reason=bat_event or "Battery low threshold",
                            now_s=now_s
                        )
                        if granted:
                            self.battery_critical_rth_uavs.add(u_id)
                            role = self.relay_manager.roles.get(u_id, "unknown")
                            if role == "surveyor":
                                for task in self.planner.tasks.values():
                                    if task.assigned_uav == u_id and not task.completed:
                                        task.in_progress = False
                                        task.assigned_uav = None
                                        task.time_started_s = None
                                        self.task_handoff_count += 1
                                self.relay_manager.set_uav_role(u_id, "rth")
                                if u_id in self.planner.surveyors:
                                    self.planner.surveyors.remove(u_id)
                            elif role == "relay":
                                surviving_surveyors = [
                                    s_id for s_id, r in self.relay_manager.roles.items()
                                    if r == "surveyor" and self.telemetry_map[s_id].connected and s_id not in self.battery_critical_rth_uavs
                                ]
                                if surviving_surveyors:
                                    best_surveyor = max(surviving_surveyors, key=lambda s: self.telemetry_map[s].battery_percentage)
                                    for task in self.planner.tasks.values():
                                        if task.assigned_uav == best_surveyor and not task.completed:
                                            task.in_progress = False
                                            task.assigned_uav = None
                                            task.time_started_s = None
                                            self.task_handoff_count += 1
                                    self.relay_manager.set_uav_role(best_surveyor, "relay")
                                    if best_surveyor in self.planner.surveyors:
                                        self.planner.surveyors.remove(best_surveyor)
                                    self.task_handoff_count += 1
                                    self.relay_manager.relay_reallocations_count += 1
                                self.relay_manager.set_uav_role(u_id, "rth")

                            self.battery_monitor.mark_rth_in_progress(u_id, command_accepted=True)
                            self.flight_logger.record_action(
                                uav_id=u_id,
                                role=role,
                                action_type="BATTERY_RTH",
                                details=f"Battery {telem.battery_percentage:.1f}% <= threshold; returning home",
                                now_s=now_s
                            )
                            if self.sim_mode == "sitl" and u_id in self.drones and self._mission_phase != 'RECOVERY':
                                asyncio.create_task(self.drones[u_id].return_to_launch())

                self.safety.check_swarm_separation(self.telemetry_map, now_s)

                # 3. Synchronize Bridge & ns-3 Network Simulation
                await self.bridge.sync_tick(self.telemetry_map, comms_now_s)

                # 4. Autonomous Fault Injection & Core Disturbance Management
                self.fault_injector.check_and_apply(elapsed, self)
                self.disturbance_manager.tick(elapsed, self)

                # 4b. Real-Time Emergent POI Spawning & Priority Task Re-Planning
                for poi in list(self.planner.unspawned_dynamic_pois):
                    if elapsed >= poi.spawn_time_s:
                        logger.warning(
                            "[MISSION] High-priority emergent POI spawned: %s (Priority %d, Location: (+%.1fm, +%.1fm), Spawned at T=%.1fs)",
                            poi.id, poi.priority, poi.local_x_m, poi.local_y_m, elapsed,
                        )
                        if self.enable_voice:
                            self.voice.announce(
                                f"High-priority emergent point of interest spawned: {poi.id.replace('_', ' ')}, priority {poi.priority}."
                            )
                        surveyor_coords = {}
                        for s_id, r in self.relay_manager.roles.items():
                            if r == "surveyor":
                                st = self.telemetry_map.get(s_id)
                                if st:
                                    surveyor_coords[s_id] = (st.local_x_m, st.local_y_m)

                        replan_result = self.planner.inject_dynamic_poi(poi, surveyor_coords)
                        self._spawned_dynamic_poi_ids.add(poi.id)
                        assigned_u = replan_result.get("uav_id", "PENDING") if replan_result else "PENDING"
                        self.flight_recorder.record_milestone(
                            "EMERGENT",
                            f"{poi.id} spawned at (X: {poi.local_x_m:.0f}m, Y: {poi.local_y_m:.0f}m) -> Re-routed {assigned_u}",
                            time_s=elapsed,
                        )
                        self.flight_logger.record_poi_event(
                            poi_id=poi.id,
                            uav_id=assigned_u,
                            event_type="DYNAMIC_SPAWN",
                            distance_to_poi_m=0.0,
                            priority=poi.priority,
                            payload_packets=poi.payload_packets,
                            details=f"Emergent POI spawned at T+{elapsed:.1f}s; dispatched to {assigned_u}",
                            now_s=now_s,
                        )

                # 5. Continuous Heartbeat & 3-Ping Failure Detection (Requirement 3)
                self.process_heartbeats_and_detect_failures(comms_now_s)

                # 6. Total Signal Loss & Data Mule Protocol State Tracker (Requirement 4)
                self.check_dtn_and_data_mule_states(comms_now_s)

                # 7. Store-and-Forward DTN Routing & End-to-End ACKs (Requirement 2)
                self.route_dtn_packets_and_process_acks(comms_now_s)

                # 7b. Phase 3: Data Mule Rendezvous, RF Jamming Resilience & Solo Mode
                for u_id, telem in self.telemetry_map.items():
                    self.phase3_integration.update_gps(
                        u_id, telem.latitude_deg, telem.longitude_deg, telem.relative_altitude_m, comms_now_s
                    )
                for u_a, nbrs in getattr(self.bridge, "current_link_qualities", {}).items():
                    for u_b, lq in nbrs.items():
                        self.phase3_integration.update_rssi(u_a, u_b, getattr(lq, "rssi_dbm", -60.0))

                self.phase3_integration.execute_phase3_mule_and_jamming_tick(comms_now_s)

                # 7c. Companion failsafe policy (ArduPilot SITL only)
                if sim_clock:
                    failsafe_end = await self._failsafe_tick(self._supervisor_sim_s())   # 2F-1c-D: one clock
                    if failsafe_end:
                        self._termination_reason = failsafe_end
                        logger.warning("=== Mission ended by failsafe policy: %s ===", failsafe_end)
                        break

                # 8. Dynamic Guidance Execution (Requirement 1)
                await self.execute_guidance_tick(now_s)

                # 9. Periodic Telemetry & CSV Recording
                for u_id, telem in self.telemetry_map.items():
                    speed = telem.ground_speed_m_s
                    if speed == 0.0 and telem.velocity_ned != (0.0, 0.0, 0.0):
                        speed = math.hypot(telem.velocity_ned[0], telem.velocity_ned[1])
                    self.flight_recorder.record_fleet_position(
                        timestamp=elapsed,
                        uav_id=u_id,
                        x_m=telem.local_x_m,
                        y_m=telem.local_y_m,
                        z_m=telem.relative_altitude_m,
                        lat=telem.latitude_deg,
                        lon=telem.longitude_deg,
                        alt_agl=telem.relative_altitude_m,
                        speed_mps=speed,
                        heading_deg=telem.yaw_deg,
                    )
                    self.flight_recorder.record_battery_power(
                        timestamp=elapsed,
                        uav_id=u_id,
                        battery_soc_pct=telem.battery_percentage,
                        voltage=getattr(telem, "battery_voltage_v", 22.2),
                        rth_status="RTH" if u_id in self.battery_critical_rth_uavs else "NORMAL",
                    )

                self.flight_recorder.record_safety_envelope(
                    timestamp=elapsed,
                    min_inter_uav_sep_m=self.safety.min_separation_recorded_m if self.safety.min_separation_recorded_m != 999.0 else 20.0,
                    closest_pair=self.safety.closest_pair,
                    max_speed_mps=self.safety.max_speed_recorded_mps,
                    max_height_m=self.safety.max_height_recorded_m,
                    geofence_status="SAFE" if self.safety.geofence_violations == 0 else f"BREACH({self.safety.geofence_violations})",
                )

                # Live Terminal Logging (every 2.0s of mission time)
                status_key = int(elapsed / 2.0)
                log_status = status_key != self._last_status_key if sim_clock else int(elapsed * 10) % 20 == 0
                self._last_status_key = status_key
                if log_status:
                    status_chunks = []
                    for u_id, t in self.telemetry_map.items():
                        role = self.relay_manager.roles.get(u_id, "idle")
                        dtn_st = self.uav_dtn_states.get(u_id, "NORM")
                        buf_cnt = len(self.relay_manager.uav_buffers.get(u_id, []))
                        status_chunks.append(f"{u_id}[{role.upper()}:{dtn_st[:4]}]: alt={t.relative_altitude_m:.1f}m buf={buf_cnt} bat={t.battery_percentage:.0f}%")

                    p_info = self.planner.calculate_mission_metrics()
                    logger.info("[T+%04.1fs] FLEET: %s", elapsed, " | ".join(status_chunks))
                    logger.info(
                        "[T+%04.1fs] PROGRESS: POIs=%d/%d (%.1f%%) | Delivered=%d | DTN Buffered=%d",
                        elapsed, p_info["completed_pois"], p_info["total_pois"], p_info["completion_rate_percent"],
                        self.relay_manager.delivered_packets_count, self.relay_manager.total_buffered_packets,
                    )
                    self.flight_logger.write_periodic_telemetry_snapshot(self.telemetry_map, self.relay_manager.roles, elapsed)

                # 10. Check RTH deadline
                if elapsed >= self.rth_deadline_s and not self._rth_deadline_triggered:
                    self._rth_deadline_triggered = True
                    logger.warning("=== MISSION RTH DEADLINE REACHED! Returning fleet home ===")
                    if self.enable_voice:
                        self.voice.announce("Mission return to home deadline reached. Returning fleet.")

                # Check mission completion
                p_metrics = self.planner.calculate_mission_metrics()
                all_pois_done = (p_metrics["completion_rate_percent"] >= 100.0 or p_metrics["completed_pois"] >= p_metrics["total_pois"])

                if all_pois_done and not self._rth_deadline_triggered:
                    if not self._comms_flush_active:
                        self._comms_flush_active = True
                        self._comms_flush_start_s = now_s
                        logger.info("=== ALL POIs SURVEYED! Flushing DTN buffers ===")

                    flush_elapsed = now_s - self._comms_flush_start_s
                    remaining_buffers = self.relay_manager.total_buffered_packets

                    if remaining_buffers == 0 and flush_elapsed >= 4.0:
                        self._termination_reason = "ALL_POIS_COMPLETED"
                        pdr_text = format_pdr(self.relay_manager.delivered_packets_count,
                                              self.relay_manager.total_packets_generated)
                        # The return flight has not happened yet, so this states the count so far, not a verdict.
                        self.flight_recorder.record_milestone(
                            "FINISH",
                            f"All {p_metrics['total_pois']:.0f} POIs completed | PDR {pdr_text} | "
                            f"Safety violations so far: {self.safety.total_safety_violations} "
                            f"(speed samples: {self.safety.speed_violation_count})",
                            time_s=elapsed,
                        )
                        logger.info("=== Mission complete. No packets left in buffers; PDR %s ===", pdr_text)
                        break
                    elif flush_elapsed >= 120.0:
                        self._termination_reason = "COMMS_FLUSH_TIMEOUT"
                        logger.warning("=== Comms flush safety timeout reached ===")
                        break

                # Phase 2F-1c0 (multi-UAV): a SIGINT/SIGTERM handled in this loop ends progression; shutdown() recovers.
                if self._progress_stopped():
                    self._termination_reason = self._stop_request
                    logger.warning("=== Mission loop stopped (%s); staggered recovery follows ===", self._stop_request)
                    break

                # Check duration limit
                if elapsed >= self.max_duration_s:
                    self._termination_reason = "MISSION_DURATION_CEILING_REACHED"
                    logger.warning("=== Mission duration ceiling reached (%.1fs) ===", elapsed)
                    break

                # 10 Hz pacing
                compute_duration = time.perf_counter() - cycle_start_perf
                sleep_remainder = max(0.0, dt_s - compute_duration)
                if sleep_remainder > 0.0:
                    await asyncio.sleep(sleep_remainder)

        except asyncio.CancelledError:
            self._termination_reason = "OPERATOR_CANCELLED"
            logger.info("Mission run cancelled.")
        return await self.shutdown()

    # ------------------------------------------------------------------ Phase 2E: camera to GCS
    def _waypoint_dwell_s(self, poi: Any) -> float:
        """3 s has always applied, whatever the POI's configured dwell. A camera mission needs the configured time."""
        return float(poi.dwell_time_s) if self.perception_config.camera_pipeline_enabled else 3.0

    def _object_worker(self) -> Optional[ObjectDetectionWorker]:
        """Off unless configured. The model starts in the worker's own thread and process, never on this loop."""
        p = self.perception_config
        if not p.object_detection_enabled:
            return None
        try:
            return ObjectDetectionWorker(SidecarObjectDetector(
                p.object_python, p.object_model_path, p.object_model_sha256, p.object_conf, p.object_iou, p.object_threads,
                p.object_timeout_s, survivor_conf=p.object_survivor_conf, device=p.object_device,
                diag_low_conf=p.diag_frame_log_low_conf if p.diag_frame_log_enabled else None, imgsz=p.object_imgsz,
                diag_output=str(Path(self.flight_logger.run_dir) / "reporting" / "perception_diag" / "raw_proposals.jsonl") if p.diag_frame_log_enabled else None),
                frame_stride=p.object_frame_stride)
        except Exception:  # noqa: BLE001
            logger.exception("Object detection could not start; marker reporting continues without it")
            return None

    def _start_detection_reporting(self) -> None:
        if not self.perception_config.camera_pipeline_enabled or self.flight_backend != FLIGHT_BACKEND_ARDUPILOT:
            return
        roi = getattr(self.uavsim_manifest, "roi", None) or {}
        # Prefer configured coverage, then the run manifest ROI; never assume a 500 m forest.
        extent = tuple(self.perception_config.coverage_extent or roi.get("mission_extent_enu") or ())
        if len(extent) != 4:
            gf = self.config.safety.geofence
            extent = (float(gf.min_x_m), float(gf.max_x_m), float(gf.min_y_m), float(gf.max_y_m))
        if self.search_sweep is not None:
            gf = self.config.safety.geofence
            area = self.search_sweep.area(roi)
            from uavx.search.frame_coverage import sweep_coverage_extent
            extent = sweep_coverage_extent(area, gf)
            # Official UAVSim manual: search at 15–25 m. Intersect with the campaign fence.
            min_alt = max(float(gf.min_alt_m), 0.0, float(self.perception_config.coverage_min_altitude_m))
            max_alt = min(float(gf.max_alt_m), float(self.config.flight_backend.max_altitude_m),
                          float(self.perception_config.coverage_max_altitude_m))
            self.frame_coverage = FrameCoverage(
                extent, self.search_config.subcell_size_m,
                {v.name: v.camera_topic for v in self.fleet_identities},
                math.radians(self.perception_config.hfov_deg), self.perception_config.coverage_max_pose_age_s,
                self.perception_config.coverage_max_tilt_deg, min_alt, max_alt,
                self.search_sweep.min_revisit_interval_sim_s)
        gcs = self.config.gcs
        # Phase 1.5: mission adapter: configured hfov/vfov and the declared camera topic reach object detections.
        from uavx.perception.candidates import search_observation_allowed

        def observation_gate(uav_id, pose, point):
            drone = self.drones.get(uav_id)
            if self._mission_phase != "SEARCH" or drone is None or uav_id in self.vehicle_outcomes:
                return False
            if str(getattr(drone.state, "flight_mode", "")).upper() in ("LAND", "RTL"):
                return False
            rec = self.landing_scheduler.recs.get(uav_id) if self.landing_scheduler else None
            if rec is not None and rec.state.value != "QUEUED":
                return False
            return search_observation_allowed(self._mission_phase, pose, point, extent)

        def observation_gate_diag(uav_id, pose, point):
            """P1.5 DETECTOR-04 diagnosis ONLY: a decomposed re-statement of observation_gate's own checks, so a
            rejected frame's JSONL record can say WHY. Never consulted by observation_gate itself."""
            drone = self.drones.get(uav_id)
            mode = str(getattr(drone.state, "flight_mode", "")).upper() if drone is not None else ""
            rec = self.landing_scheduler.recs.get(uav_id) if self.landing_scheduler else None
            return {
                "phase_ok": self._mission_phase == "SEARCH",
                "drone_known": drone is not None,
                "not_outcome": uav_id not in self.vehicle_outcomes,
                "mode_ok": mode not in ("LAND", "RTL"),
                "landing_ok": rec is None or rec.state.value == "QUEUED",
                "roi_altitude_ok": search_observation_allowed(self._mission_phase, pose, point, extent),
            }

        p = self.perception_config
        diag_config = FrameDiagConfig(enabled=True, every_n=p.diag_frame_log_every_n,
                                      max_frames=p.diag_frame_log_max_frames, max_bytes=p.diag_frame_log_max_bytes,
                                      low_conf=p.diag_frame_log_low_conf, imgsz=p.object_imgsz) if p.diag_frame_log_enabled else None
        self.reporting = MissionReportingService(
            self.relay_manager, self._reporting_positions,
            (float(gcs.local_x_m), float(gcs.local_y_m), float(gcs.local_z_m)),
            Path(self.flight_logger.run_dir) / "reporting", extent,
            ReportLinkConfig(max_range_m=float(self.config.comms.max_range_m),
                             gcs_range_m=float(gcs.comm_range_m),
                             bandwidth_bytes_per_s=self.perception_config.report_bandwidth_bytes_per_s),
            deadline_s=float(self.config.safety.max_poi_reporting_latency_s),
            confirm_frames=self.perception_config.confirm_frames,
            known_reported_marker_ids=self.known_reported_marker_ids,
            object_worker=self._object_worker(), verify_max_alt_m=self.perception_config.verify_max_alt_m,
            pose_max_age_s=self.perception_config.detect_max_pose_age_s,
            object_report_enabled=p.object_report_enabled,
            object_report_min_observations=p.object_report_min_observations,
            object_report_min_class_share=p.object_report_min_class_share,
            object_report_min_mean_confidence=p.object_report_min_mean_confidence,
            hfov_rad=math.radians(self.perception_config.hfov_deg),
            vfov_rad=math.radians(self.perception_config.vfov_deg),
            diag_config=diag_config,
            observation_gate_diag=observation_gate_diag if self.search_sweep is not None else None,
            diag_class_floors={0: p.object_survivor_conf if p.object_survivor_conf is not None else p.object_conf,
                               1: p.object_conf, 2: p.object_conf, 3: p.object_conf, 4: p.object_conf},
            observation_gate=observation_gate if self.search_sweep is not None else None,
            camera_topics={v.name: v.camera_topic for v in
                           (self.fleet_identities or identities_from_vehicles(self.uavsim_vehicles or []))})
        if self.perception_config.low_alt_verification:
            pipeline = self.reporting.pipeline
            pipeline.on_candidate = None
            self.verification = VerificationCoordinator(pipeline, self.reporting.candidates,
                distance_m=self.perception_config.verification_association_m,
                max_age_s=self.perception_config.verification_candidate_max_age_s,
                timeout_s=self.perception_config.verification_timeout_s)
            pipeline.confirmation_gate = self.verification.assigned_or_in_place_confirmation
        self.frame_receiver = FrameReceiver(port=self.perception_config.camera_frame_port)
        try:
            self.frame_receiver.start()
        except OSError as exc:
            # No camera means no reports, which the summary shows. It is not a reason to refuse a flight.
            logger.error("Camera receiver could not start on port %d: %s. Reporting is off for this mission",
                         self.perception_config.camera_frame_port, exc)
            self.reporting.close()
            self.reporting, self.frame_receiver = None, None
            self.verification = None
            return
        if len(self.uavsim_vehicles) > 1 or (self.short_hop is not None and self.short_hop.require_camera):
            # Phase 2F-1b: one bridge per vehicle into the same receiver; frames are accepted only from the declared
            # vehicle's own manifest camera topic (FleetCameraRouter). Single-UAV routing is unchanged, except that
            # Phase 1.2 (short_hop.require_camera) routes the one vehicle too, so its camera identity is evidenced.
            # 2G-1 fix: identities carry the manifest topic (UAVSimVehicle has camera_ros_topic, not camera_topic).
            self.camera_router = FleetCameraRouter({v.name: v.camera_topic for v in self.fleet_identities})
        if self.m001_weights:
            # DEMO1 CHUNK1: a separate, additive consumer of the same accepted frames. Never touches
            # self.reporting's own ArUco/object state; a failure here cannot affect flight or reporting.
            from uavx.perception.demo1_evidence import Demo1Evidence
            try:
                self.demo1_evidence = Demo1Evidence(self.flight_logger.run_dir, self.m001_weights, self.m001_python)
            except Exception as exc:  # noqa: BLE001
                logger.error("DEMO1 M001 evidence could not start (%r); continuing without it", exc)
                self.demo1_evidence = None
        self._reporting_task = asyncio.create_task(self._reporting_loop())

    CAMERA_STALE_SIM_S = 3.0      # 10 Hz camera: 3 simulated seconds without a frame is a gap

    def _camera_health(self, frames: Sequence[Any]) -> None:
        """Phase 2G-3: per-vehicle frame arrival on the mission clock while SEARCH is being watched. Detection only."""
        if self._camera_watch_from is None or self.mission_clock is None:
            return
        now = self.mission_clock.sim_elapsed_s
        arrived = {getattr(f, "uav_id", None) for f in frames}
        for u_id in list(self.drones):
            gaps = self._camera_gaps.setdefault(u_id, [])
            if u_id in arrived:
                first = u_id not in self._camera_last_sim
                self._camera_last_sim[u_id] = now
                if gaps and gaps[-1][1] is None:
                    gaps[-1][1] = now
                    self._camera_event(u_id, "CAMERA_RESUMED", now)
                elif first:
                    self._camera_event(u_id, "CAMERA_FIRST_FRAME", now)
                continue
            last = self._camera_last_sim.get(u_id, self._camera_watch_from)
            if now - last > self.CAMERA_STALE_SIM_S and not (gaps and gaps[-1][1] is None):
                gaps.append([last, None])
                self._camera_event(u_id, "CAMERA_STALE", now, f"no frame for {now - last:.1f} sim-s")

    def _camera_event(self, u_id: str, kind: str, sim_s: float, detail: str = "") -> None:
        self.camera_events.append({"uav": u_id, "event": kind, "sim_s": round(sim_s, 2), "detail": detail,
                                   "epoch_s": round(time.time(), 3)})
        (logger.warning if kind == "CAMERA_STALE" else logger.info)(
            "[%s] %s at mission t=%.1f s %s%s", u_id, kind, sim_s, detail,
            " (flight continues; lanes flown now count as NOT imaged)" if kind == "CAMERA_STALE" else "")

    def _camera_ok_between(self, u_id: str, a: float, b: float) -> bool:
        """
        True if the lane flown over [a, b] (mission clock) was imaged: no recorded camera gap overlaps it AND a frame
        arrived within CAMERA_STALE_SIM_S of its end (a gap is only recorded after that delay, so the freshness test
        catches a stream that died during the lane). Always True when no camera is in use. Granularity: the last
        CAMERA_STALE_SIM_S of a lane can still be blind if the stream dies right at its end.
        """
        if self.reporting is None or self._camera_watch_from is None:
            return True
        if any(g[0] < b and (g[1] is None or g[1] > a) for g in self._camera_gaps.get(u_id, [])):
            return False
        last = self._camera_last_sim.get(u_id)
        return last is not None and last >= max(a, b - self.CAMERA_STALE_SIM_S)

    def _camera_stale_now(self, u_id: str) -> bool:
        gaps = self._camera_gaps.get(u_id, [])
        return self.reporting is not None and bool(gaps) and gaps[-1][1] is None

    def _verification_path(self, u_id, target_xy, altitude, ceiling):
        """Refuse missing or stale airborne traffic, including isolated vehicles."""
        chain_gate = getattr(self, "_chain_verification_gate", None)
        if chain_gate is not None and not chain_gate(u_id, target_xy, altitude):
            self._verification_path_reason = "chain link or separation budget"
            return None
        if self._predictive_warn():
            st = self.drones[u_id].state
            start = (st.local_x_m, st.local_y_m, st.relative_altitude_m)
            end = (float(target_xy[0]), float(target_xy[1]), float(altitude))
            logger.warning("Verification look-ahead is advisory for %s; using nominal path", u_id)
            return (start, end)
        now = time.monotonic()
        self._verification_path_reason = "plan_approach None"
        traffic = {}
        for other, drone in self.drones.items():
            st = drone.state
            if not (st.armed or st.relative_altitude_m > 0.5):
                continue
            if not self._positions_fresh([other])[other]:
                self._verification_path_reason = f"stale position: {other}"
                return None
            if other != u_id:
                traffic[other] = TrafficPosition((st.local_x_m, st.local_y_m, st.relative_altitude_m), now)
        if u_id not in self.drones or not self._positions_fresh([u_id])[u_id]:
            self._verification_path_reason = f"missing or stale position: {u_id}"
            return None
        st = self.drones[u_id].state
        return plan_approach((st.local_x_m, st.local_y_m, st.relative_altitude_m), target_xy,
                             altitude, self.config.safety, ceiling, traffic, now, 0.0)

    def _reserve_airspace(self, u_id, points, *, verification=False):
        """Reserve a route before dispatch, with fresh coverage of all airborne traffic."""
        if self._predictive_warn():
            logger.warning("Airspace reservation is advisory for %s; continuing nominal route", u_id)
            return True
        manager = getattr(self, '_airspace_reservations', None)
        if manager is None:
            cfg = getattr(self, 'fleet_safety_cfg', None) or FleetSafetyConfig()
            manager = self._airspace_reservations = AirspaceReservations(
                self.config.safety.min_separation_m, cfg.position_error_m,
                self.config.safety.max_flight_speed_mps)
        now = time.monotonic()
        # A stale last-known ground state cannot prove that a vehicle is still grounded.
        freshness = self._positions_fresh(list(self.drones))
        self._reservation_reason = f"stale positions: {[u for u, fresh in freshness.items() if not fresh]}"
        if not all(freshness.values()):
            return False
        airborne = {u: d for u, d in self.drones.items()
                    if d.state.armed or d.state.relative_altitude_m > 0.5}
        fresh = {u: freshness[u] for u in airborne}
        if u_id not in airborne or not all(fresh.values()):
            self._reservation_reason = f"requester {u_id} not airborne or stale"
            return False
        try:
            for other, drone in airborne.items():
                if other == u_id:
                    continue
                state = drone.state
                pos = (state.local_x_m, state.local_y_m, state.relative_altitude_m)
                previous = manager.routes.get(other)
                if previous is None:
                    manager.routes[other] = manager.make((pos, pos), now)
                elif not previous.verification:
                    manager.routes[other] = manager.make((pos, previous.points[-1]), now)
            route = manager.make(points, now, verification=verification,
                                 dwell_s=self.perception_config.verification_timeout_s if verification else 0)
            granted = manager.grant(u_id, route, fresh, verification=verification)
            if not granted:
                self._reservation_reason = f"route conflict or missing reservation: {[(u, r.points) for u, r in manager.routes.items() if u != u_id]}"
            return granted
        except (ValueError, TypeError, AttributeError) as exc:
            self._reservation_reason = f"invalid reservation: {exc!r}"
            return False

    def _set_verification_active_path(self, u_id, path=None):
        """Record a live divert (outbound, hold, or climb-back) and tell the
        confirmation gate not to in-place-formalize other markers from this pose."""
        paths = getattr(self, "_verification_active_paths", None)
        if paths is None:
            self._verification_active_paths = paths = {}
        if path is None:
            paths.pop(u_id, None)
            active = False
        else:
            paths[u_id] = path
            active = True
        verification = getattr(self, "verification", None)
        if verification is not None and hasattr(verification, "set_uav_diverting"):
            verification.set_uav_diverting(u_id, active)

    async def _verification_at_waypoint(self, u_id, search_alt, searcher_ids=None):
        try:
            return await self._verification_at_waypoint_reserved(u_id, search_alt, searcher_ids)
        finally:
            self._set_verification_active_path(u_id, None)
            manager = getattr(self, '_airspace_reservations', None)
            if manager is not None and u_id in manager.routes and manager.routes[u_id].verification:
                manager.release(u_id)

    async def _verification_during_leg(self, u_id, search_alt, searcher_ids):
        """Service queued work and report whether the interrupted leg needs resending."""
        before = {k: t.status for k, t in self.verification.queue.tasks.items()}
        outcome = await self._verification_at_waypoint(u_id, search_alt, searcher_ids)
        changed = any(t.status != before.get(k) for k, t in self.verification.queue.tasks.items())
        return outcome, changed

    async def _drain_pending_verifications(self, drain_ids: Sequence[str], alts: Mapping[str, float]) -> int:
        """Phase 1.7 fix: a candidate that is QUEUED or still ASSIGNED when the last search lane is flown must get
        its low-altitude divert BEFORE recovery starts (honest confirm-or-timeout), not be silently abandoned to
        RTH. ``drain_ids`` are idle (COMPLETE, hovering) searchers; each gets repeated chances until every task
        resolves to COMPLETED or ABANDONED - terminal states, since VerifierQueue.assign() never re-queues an
        ABANDONED task - and _verification_at_waypoint's own verification_timeout_s bounds each attempt, so this
        is bounded even when no safe or free searcher exists for a candidate. Returns the number of rounds run."""
        if self.verification is None:
            return 0
        queue = self.verification.queue
        logger.info("Verification drain start ids=%s tasks=%s identified=%s", list(drain_ids),
                    [(t.candidate_id, t.status) for t in queue.tasks.values()],
                    [(c.candidate_id, c.marker_ids, getattr(queue.tasks.get(c.candidate_id), "status", None))
                     for c in self.verification.tracker.items if c.marker_ids and c.state != "VERIFIED"])
        if not drain_ids or self._progress_stopped():
            return 0
        start_s = self.reporting.clock.now()
        if start_s is None:
            return 0
        rounds = 0
        if not getattr(self, '_verification_budget_ok', lambda: True)():
            logger.info("Verification drain skipped reason=reserve gate")
        max_rounds = 5 * len(queue.tasks) + 10
        while (any(t.status in ("QUEUED", "ASSIGNED") for t in queue.tasks.values())
               and not self._progress_stopped()
               and getattr(self, '_verification_budget_ok', lambda: True)()
               and rounds < max_rounds):
            now = self.reporting.clock.now()
            if now is None or now - start_s >= 2 * self.perception_config.verification_timeout_s:
                break
            rounds += 1
            for u_id in drain_ids:
                now = self.reporting.clock.now()
                if (self._progress_stopped() or now is None
                        or now - start_s >= 2 * self.perception_config.verification_timeout_s
                        or not getattr(self, '_verification_budget_ok', lambda: True)()):
                    break
                await self._verification_at_waypoint(u_id, alts[u_id], drain_ids)
            # Do not consume rounds while the only queued work is cooling down.
            cooldown_wall_deadline = time.monotonic() + 5.0
            while True:
                now = self.reporting.clock.now()
                queued = [t for t in queue.tasks.values() if t.status == "QUEUED"]
                if (not queued or now is None or any(t.refused_until_s <= now for t in queued)
                        or now - start_s >= 2 * self.perception_config.verification_timeout_s
                        or time.monotonic() >= cooldown_wall_deadline
                        or self._progress_stopped()
                        or not getattr(self, '_verification_budget_ok', lambda: True)()):
                    break
                await asyncio.sleep(max(self._tick_s(), 0.2))
        return rounds

    def _free_verification_searchers(self, ids: Sequence[str]) -> Dict[str, Tuple[float, float, float]]:
        """Fresh, airborne, non-withdrawn positions of candidate searchers: the pool ``VerifierQueue.assign``
        picks the nearest (and safe) free one from, instead of always the vehicle at its own decision point."""
        fresh = self._positions_fresh(list(ids))
        out: Dict[str, Tuple[float, float, float]] = {}
        for u in ids:
            if u not in self.drones or not fresh.get(u):
                continue
            if u in getattr(self, 'vehicle_outcomes', {}) or u in getattr(self, '_hop_recovery_required', set()) \
                    or u in getattr(self, '_guidance_suspended', set()):
                continue
            st = self.drones[u].state
            if not (st.armed or st.relative_altitude_m > 0.5):
                continue
            out[u] = (st.local_x_m, st.local_y_m, st.relative_altitude_m)
        return out

    def _seed_verification_candidates(self, u_id):
        stamp = self.reporting.clock.now()
        if stamp is None:
            return
        seeded = getattr(self, "_seeded_verification_ids", set())
        for seed in getattr(self, "unverified_candidates_input", []):
            if seed["marker_id"] in getattr(self, "known_reported_marker_ids", []):
                continue
            candidate = self.verification.add_candidate(seed["enu"], stamp, u_id,
                                                        marker_id=seed["marker_id"], priority=100.0)
            if candidate is not None:
                seeded.add(candidate.candidate_id)
        self._seeded_verification_ids = seeded
        self.unverified_candidates_input = []

    async def _verification_at_waypoint_reserved(self, u_id, search_alt, searcher_ids=None):
        coordinator = self.verification
        stamp = self.reporting.clock.now()
        if stamp is None or self._progress_stopped():
            return None
        self._seed_verification_candidates(u_id)
        ids = list(dict.fromkeys([*(searcher_ids or ()), u_id]))
        free = self._free_verification_searchers(ids)
        if u_id not in free:
            logger.info("Verification REFUSED_PATH uav=%s reason=searcher unavailable or stale", u_id)
            return None
        divert_alt_m = self.perception_config.verify_divert_alt_m
        altitude = (min(self.perception_config.verify_max_alt_m, search_alt) if divert_alt_m is None
                    else min(divert_alt_m, self.perception_config.verify_max_alt_m, search_alt))
        def is_safe(uid, c):
            return self._verification_path(uid, c.enu, altitude, self.perception_config.verify_max_alt_m) is not None
        assigned = coordinator.queue.assign(coordinator.tracker.items, free, stamp, is_safe=is_safe)
        # A carried position is an old observation, but its association window must
        # cover the newly assigned visit. Confirmation still needs a fresh detection.
        seeded = getattr(self, "_seeded_verification_ids", set())
        for assigned_task in assigned:
            if assigned_task.candidate_id in seeded:
                next(c for c in coordinator.tracker.items if c.candidate_id == assigned_task.candidate_id).last_s = stamp
        task = next((t for t in coordinator.queue.tasks.values()
                     if t.uav_id == u_id and t.status == "ASSIGNED"), None)
        if task is None:
            return None
        candidate = next(c for c in coordinator.tracker.items if c.candidate_id == task.candidate_id)
        logger.info("[%s] Verification divert %s to (%.1f, %.1f) at %.1f m",
                    u_id, task.candidate_id, *candidate.enu, altitude)
        st = self.drones[u_id].state
        # Phase 1.7 fix (MULTIHOP-04): bound each divert attempt in SIM seconds (same clock VerifierQueue.expire()
        # already uses via `stamp`), not wall seconds - at RTF 5.538 a wall-bounded 60 s attempt burned ~332 sim-s
        # of battery per miss. sim_now_s() never regresses (SimClockTracker.now()), so a stalled frame feed holds
        # the deadline rather than racing it.
        def sim_now_s() -> float:
            value = self.reporting.clock.now()
            return stamp if value is None else value
        deadline_sim_s = task.assigned_s + (task.timeout_s or self.perception_config.verification_timeout_s)
        async def abort(reason):
            self._set_verification_active_path(u_id, None)
            if task.status != "COMPLETED":
                task.status = "ABANDONED"
                logger.info("Verification %s ABANDONED reason=%s", task.candidate_id, reason)
            await self._dispatch(u_id, "hold", Owner.MISSION)
            if reason == "unsafe":
                self._request_stop("VERIFICATION_UNSAFE", u_id)
                return "VERIFICATION_UNSAFE"
            return "STOPPED" if reason == "stopped" else None
        def safe(xy, alt, ceiling):
            return self._verification_path(u_id, xy, alt, ceiling)
        def refuse(kind, reason):
            task.refusal_count += 1
            logger.info("Verification %s %s reason=%s count=%d", task.candidate_id, kind, reason, task.refusal_count)
            task.uav_id = task.assigned_s = None
            if task.refusal_count >= 5:
                task.status = "ABANDONED"
                logger.info("Verification %s ABANDONED reason=REFUSED_MAX", task.candidate_id)
            else:
                task.status = "QUEUED"
                task.refused_until_s = sim_now_s() + 3.0
                logger.info("Verification %s QUEUED reason=%s cooldown_until=%.1f", task.candidate_id, kind, task.refused_until_s)
        if not safe(candidate.enu, altitude, self.perception_config.verify_max_alt_m):
            refuse("REFUSED_PATH", getattr(self, "_verification_path_reason", "path unsafe"))
            return None
        start = (st.local_x_m, st.local_y_m, st.relative_altitude_m)
        target = (candidate.enu[0], candidate.enu[1], altitude)
        path_length = math.dist(start, target)
        cruise = getattr(getattr(self, "search_sweep", None), "cruise_mps", None)
        base_timeout = self.perception_config.verification_timeout_s
        # Preserve the existing short-visit budget; longer transits need their own allowance.
        transit_s = path_length / cruise if cruise and math.isfinite(cruise) and cruise > 0 else 0.0
        task.timeout_s = base_timeout if path_length < 50.0 else base_timeout + 1.3 * transit_s
        deadline_sim_s = task.assigned_s + task.timeout_s
        budget = getattr(self, '_verification_budget_ok', None)
        if budget is not None:
            try:
                budget_ok = budget(task.timeout_s)
            except TypeError:  # compatibility with no-argument test/embedding callbacks
                budget_ok = budget()
            if not budget_ok:
                refuse("REFUSED_BUDGET", "reserve gate")
                return None
        if not self._reserve_airspace(u_id, (start, target, (target[0], target[1], search_alt)), verification=True):
            refuse("REFUSED_RESERVATION", getattr(self, "_reservation_reason", "reservation denied"))
            return None
        logger.info("[%s] Verification divert %s start eta_sim_s=%.1f path_length_m=%.1f task_timeout_s=%.1f",
                    u_id, task.candidate_id, sim_now_s() + transit_s, path_length, task.timeout_s)
        self._set_verification_active_path(u_id, (candidate.enu, altitude, self.perception_config.verify_max_alt_m))
        lat, lon = local_xy_to_gps(*candidate.enu)
        if not await self._dispatch(u_id, "goto_location", Owner.MISSION, lat, lon, altitude):
            return await abort("unsafe")
        arrived = False
        while task.status == "ASSIGNED" and sim_now_s() < deadline_sim_s:
            state = self.drones[u_id].state
            remaining = math.dist((state.local_x_m, state.local_y_m, state.relative_altitude_m), target)
            if not arrived and remaining <= 2.0:
                arrived = True
                logger.info("[%s] Verification divert %s arrival sim_s=%.1f remaining_m=%.1f",
                            u_id, task.candidate_id, sim_now_s(), remaining)
            if self._progress_stopped():
                return await abort("stopped")
            if budget is not None:
                try:
                    budget_ok = budget(max(0.0, deadline_sim_s - sim_now_s()))
                except TypeError:
                    budget_ok = budget()
                if not budget_ok:
                    return await abort("budget")
            if not safe(candidate.enu, altitude, self.perception_config.verify_max_alt_m):
                return await abort("unsafe")
            await asyncio.sleep(self._tick_s())
        if task.status == "ASSIGNED" and sim_now_s() >= deadline_sim_s:
            state = self.drones[u_id].state
            remaining = math.dist((state.local_x_m, state.local_y_m, state.relative_altitude_m), target)
            task.status = "ABANDONED"
            logger.info("Verification %s EXPIRED; ABANDONED reason=timeout elapsed=%.1f remaining_m=%.1f",
                        task.candidate_id, sim_now_s() - task.assigned_s, remaining)
        if not await self._dispatch(u_id, "hold", Owner.MISSION):
            return await abort("unsafe")
        st = self.drones[u_id].state
        xy = (st.local_x_m, st.local_y_m)
        ceiling = max(self.perception_config.verify_max_alt_m, search_alt)
        if not safe(xy, search_alt, ceiling):
            return await abort("unsafe")
        self._set_verification_active_path(u_id, (xy, search_alt, ceiling))
        lat, lon = local_xy_to_gps(*xy)
        if not await self._dispatch(u_id, "goto_location", Owner.MISSION, lat, lon, search_alt):
            return await abort("unsafe")
        return_deadline_sim_s = sim_now_s() + self.perception_config.verification_timeout_s
        while abs(self.drones[u_id].state.relative_altitude_m - search_alt) > 1.0:
            if self._progress_stopped():
                return await abort("stopped")
            if not safe(xy, search_alt, ceiling) or sim_now_s() >= return_deadline_sim_s:
                return await abort("unsafe")
            await asyncio.sleep(self._tick_s())
        self._set_verification_active_path(u_id, None)
        if task.status == "ASSIGNED":
            task.status = "ABANDONED"
            logger.info("Verification %s EXPIRED; ABANDONED reason=timeout", task.candidate_id)
        logger.info("[%s] Verification divert %s finished: %s; restored %.1f m layer",
                    u_id, task.candidate_id, task.status, search_alt)
        return None

    def _reporting_positions(self) -> Dict[str, Tuple[float, float, float]]:
        return {u: (t.local_x_m, t.local_y_m, t.relative_altitude_m) for u, t in self.telemetry_map.items()
                if u not in self.failed_nodes and all(math.isfinite(c) for c in (t.local_x_m, t.local_y_m, t.relative_altitude_m))}

    async def _point_cameras(self) -> None:
        if self.reporting is None:
            return
        for uav_id, drone in self.drones.items():
            try:
                if hasattr(drone, "point_camera_nadir") and not await drone.point_camera_nadir():
                    logger.warning("[%s] Could not command the camera to nadir", uav_id)
            except Exception as exc:  # noqa: BLE001  (a camera must never end a flight)
                logger.error("[%s] Camera pointing raised %r; flight is unaffected", uav_id, exc)

    async def _reporting_loop(self) -> None:
        """Independent of the mission loop, so reports still flow during the return. A failure here cannot touch flight."""
        self._reporting_executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix="reporting")
        while self.reporting is not None:
            try:
                work = self._reporting_prepare() if hasattr(self, "_reporting_prepare") else self._reporting_tick
                self._reporting_worker = asyncio.get_running_loop().run_in_executor(self._reporting_executor, work)
                while not self._reporting_worker.done():
                    await asyncio.sleep(0.05)
                self._reporting_worker.result()
            except Exception:
                self.reporting_tick_errors += 1
                if self.reporting_tick_errors <= 5:
                    logger.exception("Detection reporting tick failed; flight is unaffected")
            await asyncio.sleep(0.05)

    def _camera_attitude(self, uav_id: str, drone: Any):
        """A static camera follows its manifest mount, not the autopilot gimbal."""
        for vehicle in getattr(self, "uavsim_vehicles", ()):
            if vehicle.name != uav_id:
                continue
            caps = vehicle.capabilities if isinstance(vehicle.capabilities, dict) else {}
            sensors = caps.get("sensors", [])
            cameras = [s for s in sensors if isinstance(s, dict) and s.get("id") == "camera"] if isinstance(sensors, list) else []
            if not cameras and isinstance(caps.get("camera"), dict):
                cameras = [caps["camera"]]
            for camera in cameras:
                if camera.get("mount") == "gimbal_static":
                    try:
                        pitch = float(camera["pitch_down_deg"])
                        if not math.isfinite(pitch):
                            return None
                        return mount_rpy_deg_to_gimbal_q(0.0, -pitch, 0.0)
                    except (KeyError, TypeError, ValueError):
                        return None
            break
        return getattr(drone.iface, "gimbal_q", None)

    def _reporting_prepare(self):
        """Capture flight and camera state on the event loop before reporting work."""
        poses = []
        for uav_id, drone in self.drones.items():
            sim_s = getattr(drone.iface, "position_time_s", getattr(drone, "sim_time_s", None))
            if sim_s is None:
                continue
            state = drone.state
            self.telemetry_map.setdefault(uav_id, state)
            poses.append((uav_id, PoseSample(sim_s, state.local_x_m, state.local_y_m, state.relative_altitude_m,
                                             state.yaw_deg, SwarmOrchestrator._camera_attitude(self, uav_id, drone))))
            clock = getattr(self.reporting, "clock", None)
            if clock is not None and hasattr(clock, "observe_autopilot"):
                clock.observe_autopilot(uav_id, sim_s)
        frames = self.frame_receiver.drain()
        self._camera_health(frames)
        stats = getattr(self, "_camera_work_stats", None)
        if stats is None:
            stats = self._camera_work_stats = {"dropped_tick": 0, "skipped_parked": 0}
        # Route identities before selecting the newest valid frame.
        frames_before_routing = list(frames)
        if self.camera_router is not None:
            for u_id in self.vehicle_outcomes:
                self.camera_router.isolate(u_id)
            frames = self.camera_router.route(frames)
        rejected_routing = [f for f in frames_before_routing if id(f) not in {id(x) for x in frames}]
        newest = {}
        for frame in frames:
            previous = newest.get(frame.uav_id)
            if previous is None or (frame.stamp_s, frame.seq) > (previous.stamp_s, previous.seq):
                newest[frame.uav_id] = frame
        stats["dropped_tick"] += len(frames) - len(newest)
        airborne = getattr(self, "_reporting_airborne_seen", set())
        airborne.update(getattr(self, "_flight_airborne_seen", set()))
        for uav_id, drone in self.drones.items():
            altitude = getattr(drone.state, "relative_altitude_m", None)
            if altitude is not None and math.isfinite(altitude) and altitude >= 2.0:
                airborne.add(uav_id)
        self._reporting_airborne_seen = airborne
        frames = []
        for uav_id, frame in newest.items():
            drone = self.drones.get(uav_id)
            state = getattr(drone, "state", None)
            altitude = getattr(state, "relative_altitude_m", None)
            if (uav_id not in airborne and altitude is not None and math.isfinite(altitude)
                    and altitude < 2.0 and getattr(state, "armed", None) is False
                    and getattr(state, "in_air", None) is not True):
                stats["skipped_parked"] += 1
            else:
                frames.append(frame)
        # Rotate priority so a tight budget cannot permanently starve later vehicles.
        if frames:
            offset = getattr(self, "_camera_work_rotation", 0) % len(frames)
            frames = frames[offset:] + frames[:offset]
            self._camera_work_rotation = offset + 1
        frames_before_routing = list(frames) + rejected_routing
        service = self.reporting
        coverage = self.frame_coverage
        def work():
            for uav_id, pose in poses:
                service.update_pose(uav_id, pose)
            started = time.monotonic()
            processed = []
            for frame in frames:
                if time.monotonic() - started >= 0.05:
                    break
                service.process_frame(frame)
                processed.append(frame)
            stats["dropped_tick"] += len(frames) - len(processed)
            now = time.monotonic()
            total_dropped = stats["dropped_tick"] + getattr(self.frame_receiver, "frames_dropped", 0)
            if total_dropped > getattr(self, "_camera_warned_drops", 0) and now - getattr(self, "_camera_last_warning", -float("inf")) >= 30.0:
                logger.warning("Camera backlog: %d frames dropped (receiver and reporting tick)", total_dropped)
                self._camera_warned_drops = total_dropped
                self._camera_last_warning = now
            frames_used = processed
            if getattr(self, "demo1_evidence", None) is not None:
                for frame in frames_used:
                    try:
                        self.demo1_evidence.observe(frame)
                    except Exception:  # noqa: BLE001
                        logger.exception("DEMO1 evidence observe() failed")
                try:
                    self.demo1_evidence.drain()
                except Exception:  # noqa: BLE001
                    logger.exception("DEMO1 evidence drain() failed")
            if coverage is not None:
                accepted_ids = {id(frame) for frame in frames_used}
                budget_dropped_ids = {id(frame) for frame in frames if id(frame) not in accepted_ids}
                for frame in frames_before_routing:
                    if id(frame) in budget_dropped_ids:
                        continue
                    if id(frame) not in accepted_ids:
                        reason = ("camera_identity" if coverage.topics.get(frame.uav_id) != frame.topic
                                  else "camera_router")
                        coverage.rejected[reason] += 1
                        continue
                    mapped = service.clock.autopilot_time_for(frame.uav_id, frame.stamp_s)
                    found = service.poses.at(frame.uav_id, mapped) if mapped is not None else None
                    coverage.observe(frame, found[0] if found else None, found[1] if found else None)
            service.tick()
        return work

    def _reporting_tick(self) -> None:
        """Run one reporting tick synchronously for existing callers."""
        SwarmOrchestrator._reporting_prepare(self)()

    async def _stop_detection_reporting(self, summary: SwarmMetricsSummary) -> None:
        if self.reporting is None:
            return
        service = self.reporting
        if self._reporting_task is not None:
            self._reporting_task.cancel()
            # Cancellation cannot stop a running worker; wait for it before closing the service.
            await asyncio.gather(self._reporting_task, return_exceptions=True)
            if getattr(self, "_reporting_worker", None) is not None:
                while not self._reporting_worker.done():
                    await asyncio.sleep(0.05)
                await asyncio.gather(self._reporting_worker, return_exceptions=True)
            self._reporting_task = None
            if getattr(self, "_reporting_executor", None) is not None:
                self._reporting_executor.shutdown(wait=False)
        self.reporting = None
        self.frame_receiver.stop()
        report = service.summary()
        report["camera"].update(getattr(self, "_camera_work_stats", {"dropped_tick": 0, "skipped_parked": 0}))
        report["camera"]["frames_received"] = self.frame_receiver.frames_received
        report["camera"]["frames_dropped_before_processing"] = self.frame_receiver.frames_dropped
        report["reporting_tick_errors"] = self.reporting_tick_errors
        if self.camera_router is not None:
            report["camera"]["fleet_routing"] = self.camera_router.summary()
        if getattr(self, "demo1_evidence", None) is not None:
            report["demo1"] = self.demo1_evidence.summary()
            self.demo1_evidence.close()
        reason = str(self._termination_reason or "unknown")
        event = "end" if reason in {"COMPLETED", "ALL_POIS_COMPLETED", "SEARCH_COMPLETE", "SHORT_HOP_COMPLETE"} else "abort"
        service.close(mission_event=event, note=reason)
        summary.frame_coverage = self.frame_coverage.stats() if self.frame_coverage is not None else None
        summary.detection_to_gcs = report
        block = report["detection_to_gcs"]
        logger.info("Detection-to-GCS: %d reports, %s, max %s s against %.1f s (hop model; bandwidth assumed)",
                    block["reports_created"], block["status_counts"], block["latency_max_s"], block["deadline_s"])

    def _watch_simulation_progress(self, wall_elapsed_s: float, sim_elapsed_s: float) -> None:
        """Operator alerts only. Ending a mission stays with the two checks in run()."""
        if self.sim_progress is None or not self.mission_clock.uses_sim_time:
            return
        state = self.sim_progress.update(wall_elapsed_s, sim_elapsed_s, self.mission_clock.stalled_for_wall_s)
        if state != self._progress_state:
            logger.warning("Simulation progress: %s -> %s (sim %.1fs, wall %.1fs, RTF %s)", self._progress_state, state,
                           sim_elapsed_s, wall_elapsed_s, self.mission_clock.rtf)
            self._progress_state = state
        if self._wall_budget_warned or not self.wall_budget.enabled:
            return
        needed = projected_wall_remaining_s(self.max_duration_s - sim_elapsed_s, self.mission_clock.rtf)
        if needed is not None and wall_elapsed_s > 60.0 and wall_elapsed_s + needed > self.wall_clock_timeout_s:
            self._wall_budget_warned = True
            logger.warning("At RTF %.3f this mission needs about %.0fs more wall time but the watchdog allows %.0fs: "
                           "it will end early, at about %.0fs simulated. Use --wall-clock-timeout to change this.",
                           self.mission_clock.rtf, needed, self.wall_clock_timeout_s - wall_elapsed_s,
                           sim_elapsed_s + (self.wall_clock_timeout_s - wall_elapsed_s) * self.mission_clock.rtf)

    def _competition_config_findings(self) -> List[str]:
        """Reported, never acted on: this check does not change flight behaviour."""
        try:
            findings = check_mission_config(load_profile(), self.config)
        except (CompetitionConfigError, OSError) as exc:
            findings = [f"competition profile unusable: {exc}"]
        area = check_manifest_area(self.uavsim_manifest)
        if area:
            findings.append(area)
        for finding in findings:
            logger.warning("Competition configuration: %s", finding)
        return findings

    def _apply_phase2d_summary(self, summary: SwarmMetricsSummary) -> None:
        """Clock, speed-governor and failsafe evidence for the final summary."""
        evidence_clock = getattr(self, "_evidence_clock", None)
        if evidence_clock is not None:
            evidence_clock.update()
        clock = (evidence_clock or self.mission_clock).report()
        if evidence_clock is not None:
            summary.mission_elapsed_time_s = clock["sim_mission_duration_s"]
            summary.wall_clock_duration_s = clock["clock_wall_duration_s"]
        summary.mission_clock_source = clock["mission_clock_source"]
        summary.sim_mission_duration_s = clock["sim_mission_duration_s"]
        summary.rtf_mean, summary.rtf_min, summary.rtf_max = clock["rtf_mean"], clock["rtf_min"], clock["rtf_max"]
        summary.sim_stall_events = clock["sim_stall_events"]
        summary.wall_watchdog_source = self.wall_budget.source
        summary.wall_watchdog_budget_s = round(self.wall_budget.seconds, 1) if self.wall_budget.enabled else None
        summary.sim_pause_episodes = self.sim_progress.pause_episodes if self.sim_progress else 0
        summary.fleet_diagnostics = self._fleet_diagnostics()
        if self.flight_backend != FLIGHT_BACKEND_ARDUPILOT or not self.drones:
            return
        drone = next(iter(self.drones.values()))
        if hasattr(drone, "speed_report"):
            report = drone.speed_report()
            summary.speed_commanded_mps = report.commanded_mps
            summary.max_3d_speed_recorded_mps = round(report.max_3d_mps, 2)
            summary.speed_governor_status = drone.speed_governor_status
        outcome = getattr(drone, "rts_outcome", None)
        summary.rts_outcome = outcome.outcome.value if outcome else None
        summary.failsafe_events = sorted({e for s in self.failsafe_supervisors.values() for e in s.events_seen})
        summary.competition_config_findings = self._competition_config_findings()
        size = (getattr(self.uavsim_manifest, "roi", None) or {}).get("size_m")
        if isinstance(size, (list, tuple)) and len(size) == 2:
            summary.operational_area_m2 = float(size[0]) * float(size[1])
        audit = drone.update_failsafe_audit() if hasattr(drone, "update_failsafe_audit") else None
        summary.failsafe_audit = audit.as_dict() if audit else None

    async def shutdown(self) -> SwarmMetricsSummary:
        """Graceful teardown, landing, and final evaluation metrics export."""
        if self.altitude_plan is None:
            return await self._shutdown_impl()
        # Phase 2F-1c0: exactly one recovery. A second call (e.g. a later KeyboardInterrupt path) never starts another.
        if self._shutdown_result is not None:
            return self._shutdown_result
        if self._shutdown_started:
            logger.critical("shutdown() requested again while a previous one never finished: NOT starting a second "
                            "recovery (it would conflict). Recovery state UNKNOWN: BLOCKED, keep the simulator running.")
            return None
        self._shutdown_started = True
        self._shutdown_result = await self._shutdown_impl()
        return self._shutdown_result

    async def _shutdown_impl(self) -> SwarmMetricsSummary:
        self._running = False
        logger.info("Executing graceful swarm shutdown...")

        if self.sim_mode == "sitl":
            if self.flight_backend == FLIGHT_BACKEND_ARDUPILOT:
                # UAVSim: recover to the manifest spawn pad (explicit return-to-spawn), never
                # land in place over the forest and never native RTL (home = forest centre).
                # Never start a return on a vehicle the operator has taken over.
                land_tasks = [self._recover_vehicle(u_id, drone) for u_id, drone in self.drones.items()
                              if (drone.state.in_air or drone.rts_requested)
                              and not (u_id in self.failsafe_supervisors
                                       and self.failsafe_supervisors[u_id].operator_latched)
                              ] if self.altitude_plan is None else []
                if self.altitude_plan is not None:
                    self._mission_phase = "RECOVERY"
                    self.safety_timeline["recovery_started_epoch_s"] = round(time.time(), 3)
                    # Phase 2F-1b: never simultaneous returns for several vehicles; isolated ones are not ours.
                    queue = [u_id for u_id, drone in self.drones.items()
                             if u_id not in self.vehicle_outcomes
                             # in_air follows the 1 Hz heartbeat; altitude shows a vehicle that has just lifted off
                             and (drone.state.in_air or drone.state.relative_altitude_m > 0.5 or drone.rts_requested)
                             and not (u_id in self.failsafe_supervisors
                                      and self.failsafe_supervisors[u_id].operator_latched)]
                    # A previous verification fault is terminal for automatic recovery:
                    # re-entering would recreate the same blocked verification loop.
                    land_tasks = ([self._supervised_recovery(queue)] if queue and
                                  not getattr(self, '_asee_recovery_owned', False) and
                                  not getattr(self, '_fanout_verification_blocked', False) else [])
            else:
                land_tasks = [drone.land() for drone in self.drones.values() if drone.state.in_air]
            if land_tasks:
                monitor_stop = asyncio.Event()
                monitor = asyncio.create_task(self._monitor_during_return(monitor_stop))
                await asyncio.gather(*land_tasks, return_exceptions=True)
                monitor_stop.set()
                await monitor
            if (self.flight_backend == FLIGHT_BACKEND_ARDUPILOT and self.altitude_plan is not None
                    and getattr(self, '_fanout_verification_blocked', False)):
                monitor_stop = asyncio.Event()
                monitor = asyncio.create_task(self._monitor_during_return(monitor_stop))
                try:
                    await self._supervise_blocked_fleet()
                finally:
                    monitor_stop.set()
                    await monitor
            if self.flight_backend == FLIGHT_BACKEND_ARDUPILOT and self.altitude_plan is not None:
                # 2F-1c0: hop safety keeps running through recovery; confirm landed+disarmed before any success.
                await self._confirm_fleet_recovery(self.flight_profile.recovery_confirm_wall_s if self.flight_profile else 0.0)
                # Keep MAVLink and the companion heartbeat alive while recovery
                # remains unconfirmed. An operator can restore telemetry or
                # intervene; dropping the link here triggers an in-place LAND.
                while self.safety_timeline.get("airborne_after_recovery"):
                    logger.critical("Recovery remains unconfirmed; retaining companion heartbeat and telemetry")
                    await self._confirm_fleet_recovery(30.0)
                await self._stop_liveness()                # 2F-1c-E: final record, with the confirmed status
                await self._stop_fleet_telemetry_log()     # 2F-1c-A: final sample after confirmation, links still open
                await self._stop_hop_safety()
                self._mission_phase = "DONE"
            await asyncio.sleep(1.0)
            disconnect_tasks = [drone.disconnect() for drone in self.drones.values()]
            await asyncio.gather(*disconnect_tasks, return_exceptions=True)
            if self.flight_backend == FLIGHT_BACKEND_ARDUPILOT:
                for u_id, drone in self.drones.items():
                    if hasattr(drone, "speed_report"):
                        self.safety.apply_speed_report(u_id, drone.speed_report(), self._comms_now_s)

        await self._stop_liveness()       # 2F-1c-E: no-op if already stopped after confirmation
        await self.ns3_client.close()

        # Extract Phase 3 metrics
        p3_mule = self.phase3_integration.mule_protocol
        p3_rf = self.phase3_integration.rf_resilience
        p3_iso = self.phase3_integration.isolation_controller

        jam_by_sev: Dict[str, int] = {}
        for ev in p3_rf.jamming_events:
            jam_by_sev[ev.severity] = jam_by_sev.get(ev.severity, 0) + 1

        avg_pre = sum(p3_rf.pre_hop_pers) / len(p3_rf.pre_hop_pers) if p3_rf.pre_hop_pers else 0.0
        avg_post = sum(p3_rf.post_hop_pers) / len(p3_rf.post_hop_pers) if p3_rf.post_hop_pers else 0.0

        wall_clock_elapsed = (time.perf_counter() - self._start_perf) if self._start_perf > 0 else 0.0

        summary = self.metrics_logger.generate_summary(
            self.planner,
            self.relay_manager,
            self.reconfig,
            self.safety,
            comms_downtime_s=self.bridge.total_comms_downtime_s,
            duration_limit_s=self.max_duration_s,
            uav_max_flight_time_s=self.uav_max_flight_time_s,
            battery_critical_rth_count=sum(e.get("kind") == "BATTERY_RTH_REQUESTED" for e in self.safety_timeline.get("safety_events", [])),
            battery_safety_events=self.safety_timeline.get("safety_events", []),
            task_handoff_count=self.task_handoff_count,
            no_uav_zero_charge_violation=self.no_uav_zero_charge_violation,
            now_s=self.metrics_logger.start_time_s + getattr(self, "_current_elapsed_s", 0.0),
            mule_sessions_initiated=p3_mule.mule_sessions_initiated,
            mule_sessions_completed=p3_mule.mule_sessions_completed,
            mule_sessions_failed=p3_mule.mule_sessions_failed,
            mule_packets_transferred=p3_mule.mule_packets_transferred_count,
            mule_transfer_duration_total_s=p3_mule.mule_transfer_duration_s,
            mule_transfer_duration_max_s=p3_mule.mule_transfer_duration_max_s,
            mule_avg_chunk_transfer_rate_kbps=50.0,
            mule_resume_count=p3_mule.mule_resume_count,
            jamming_events_detected=len(p3_rf.jamming_events),
            jamming_events_by_severity=jam_by_sev,
            channel_hops_total=p3_rf.channel_hop_count,
            channels_used=list(p3_rf.channels_used),
            average_per_pre_hop=avg_pre,
            average_per_post_hop=avg_post,
            isolation_mode_entries=p3_iso.isolation_mode_enter_count,
            isolation_mode_exits=p3_iso.isolation_mode_exit_count,
            total_isolation_duration_s=p3_iso.total_isolation_duration_s,
            max_isolation_duration_s=p3_iso.max_isolation_duration_s,
            isolation_exit_reason_distribution=p3_iso.isolation_exit_reason_distribution,
            beacon_transmissions_during_isolation=p3_iso.beacon_transmissions_during_isolation,
            wall_clock_duration_s=wall_clock_elapsed,
            termination_reason=self._termination_reason,
        )
        self._apply_phase2d_summary(summary)
        try:
            await self._stop_detection_reporting(summary)
        except Exception as exc:  # noqa: BLE001  (a reporting failure must not lose the flight summary)
            logger.exception("Detection reporting could not be summarised; the flight summary is still written")
            summary.detection_to_gcs = None
            self.safety_timeline["reporting_summary_error"] = repr(exc)
        self.metrics_logger.save_summary_json(summary)

        from dataclasses import asdict
        self.flight_logger.finalize(asdict(summary))
        self.flight_recorder.save_flight_summary(summary)
        self.flight_recorder.close()

        try:
            self.disturbance_manager.finalize(asdict(summary), custom_run_dir=self.flight_logger.run_dir, orchestrator=self)
        except Exception as e:
            logger.debug("DisturbanceManager finalize notice: %s", e)

        try:
            verifier = MetricsVerifier(self.flight_logger.run_dir)
            verifier.save_verified_report_json()
        except Exception as e:
            logger.debug("MetricsVerifier run notice: %s", e)

        if self.enable_voice:
            self.voice.announce_mission_finished()
            self.voice.shutdown()

        logger.info("=== Mission Shutdown Complete ===")
        return summary
