"""Offline contract for the P1.7 1 km configuration."""
from pathlib import Path

import pytest
import yaml

from uavx.competition import EvaluationParams, apply_evaluation_params, gcs_direct_range_findings
from uavx.config import load_mission_config
from uavx.flight.search_sweep import SearchSweep

CONFIG = Path(__file__).resolve().parents[3] / 'config/p1_7_multihop_1km.yaml'


def test_p1_7_config_uses_manifest_geometry_and_preserves_safety():
    raw = yaml.safe_load(CONFIG.read_text())
    cfg = load_mission_config(str(CONFIG))
    assert raw['flight_backend']['search_sweep']['extent'] == [-575.0, -525.0, -44.0, 44.0]
    assert 'coverage_extent' not in raw['perception']
    sweep = SearchSweep.from_dict(raw['flight_backend']['search_sweep'])
    roi = {'mission_extent_enu': [-600, 510, -500, 500]}
    # Explicit extent wins over the official 1 km manifest ROI, which starts west of x=-500
    # and is not one-relay hop-reachable from the 20 m GCS radius.
    assert sweep.area(roi) == (-575.0, -525.0, -44.0, 44.0)
    gf = cfg.safety.geofence
    assert (gf.min_x_m, gf.max_x_m, gf.min_y_m, gf.max_y_m) == (-650, 520, -520, 520)
    assert cfg.gcs.local_x_m == -615
    assert cfg.safety.min_separation_m == 20
    assert cfg.planner.enforce_plan_budget is True
    assert cfg.perception.camera_pipeline_enabled and cfg.perception.low_alt_verification
    assert cfg.perception.verify_max_alt_m == 16.5
    # MULTIHOP-04 fix: the divert target must sit comfortably below the 16.5 m confirmation ceiling, not on it.
    assert cfg.perception.verify_divert_alt_m == 15.0
    assert cfg.perception.verify_divert_alt_m < cfg.perception.verify_max_alt_m
    assert cfg.safety.battery.critical_rth_percent == 20.0
    # Measured on P1.7-2UAV-MULTIHOP-03 (RTF up to 6.96, telemetry_rate_hz 5 -> up to 1.39 simulated seconds
    # between fresh poses): 1.5 s covers that with a small margin, still under 2 position-update periods.
    assert cfg.perception.detect_max_pose_age_s == 1.5
    assert cfg.perception.aruco_dict_name == 'DICT_4X4_50'
    assert cfg.perception.confirm_frames == 2
    assert not cfg.search.fleet_frame_routes
    assert cfg.flight_backend.local_frame == 'manifest_origin'
    assert cfg.mission.allotted_time_s == 1200.0
    assert cfg.mission.rth_deadline_s == 900.0
    assert cfg.flight_backend.fleet_safety['enforce_min_separation'] is True
    assert cfg.flight_backend.fleet_safety['prearm_enforce_min_separation'] is False
    assert cfg.flight_backend.fleet_safety['abort_on_pre_takeoff_telemetry_stale'] is False

    assert raw["flight_backend"]["uavsim_vehicles"] == "2"
    assert sweep.relays == 1
    assert sweep.relay_comm_range_m == 0.0
    assert sweep.relay_safety_margin == 0.9


def test_direct_gcs_radius_is_a_distinct_explicit_field_not_conflated_with_r_comm():
    """
    uavx.config.GCSConfig.comm_range_m and uavx.competition.CLARIFIED_DIRECT_GCS_RANGE_M (the organizer-REPORTED
    20 m direct-GCS radius) are a rule separate from inter-UAV R_COMM (comms.max_range_m, 100 m). This phase's
    config now sets gcs.comm_range_m to the clarified 20 m: flight/relay_plan.py's chain_stations/plan_relays
    take a GCS-specific cutoff and hold only the GCS-facing station to it, so tightening this value no longer
    makes the relay planner accept a station the reporting layer (uavx.reporting.link.ReportLink, which enforces
    the same separate cutoff - see test_p1_7_multihop_gcs_link.py) would then reject on the final hop. See
    P1_7_GCS_LINK_REPORT.md and test_p1_7_multihop_relay_gcs_cutoff.py for the relay-planner side of this.
    """
    cfg = load_mission_config(str(CONFIG))
    assert cfg.gcs.comm_range_m == 20.0 != cfg.comms.max_range_m == 100.0
    findings = gcs_direct_range_findings(cfg.gcs.comm_range_m)
    assert findings == []       # already at the clarified 20 m

    gcs_range_before = cfg.gcs.comm_range_m
    apply_evaluation_params(EvaluationParams(r_safe_m=20.0, r_comm_m=50.0, t_max_battery_s=1200.0), cfg)
    assert cfg.comms.max_range_m == 50.0
    assert cfg.gcs.comm_range_m == gcs_range_before      # R_COMM must never flow into the direct-GCS radius

def test_p1_7_two_uav_constructs_without_fleet_routes_and_lowers_gcs_facing_relay(tmp_path):
    """1 searcher + 1 relay, official 6 m pads, low-alt verification, in-flight separation.

    Must not auto-enter fleet_frame_routes (that pairing is still refused). The GCS-facing
    relay — the vehicle on the pad nearer the GCS — holds min_layer_alt_m (15 m) so the
    3-D 20 m GCS hop can be planned; the searcher stays on the 20 m base layer.
    """
    from uavx.config import load_mission_config
    from uavx.flight.relay_plan import plan_relays, assign_roles, horizontal_reach_m
    from uavx.swarm_orchestrator import SwarmOrchestrator
    from uavx.tests.test_phase2f_multi_uav import fleet_manifest
    from uavx.flight.search_sweep import SearchSweep

    cfg = load_mission_config(str(CONFIG))
    cfg.logging.output_dir = str(tmp_path / "metrics")
    if hasattr(cfg.perception, "object_detection_enabled"):
        cfg.perception.object_detection_enabled = False
    pads = {
        0: {"spawn": {"enu": [-606.0, -15.0, 0.06, 0, 0, 0]}},
        1: {"spawn": {"enu": [-606.0, -9.0, 0.06, 0, 0, 0]}},
    }
    orch = SwarmOrchestrator(
        config=cfg, sim_mode="sitl", is_smoke_test=True,
        custom_log_dir=str(tmp_path / "run"),
        uavsim_manifest=fleet_manifest(n=2, overrides=pads),
    )
    assert len(orch.uavsim_vehicles) == 2
    assert getattr(orch, "fleet_frame_routes", None) in (None, {})
    assert orch.fleet_safety_cfg.enforce_min_separation is True

    gcs_xy = (cfg.gcs.local_x_m, cfg.gcs.local_y_m)
    relays, searchers = assign_roles(orch.fleet_identities, 1, gcs_xy)
    assert len(relays) == 1 and len(searchers) == 1
    # UAV1 at (-606, -9) is closer to GCS (-615, 0) than UAV0 at (-606, -15).
    assert relays[0].name.endswith("_1") or relays[0].sysid == 2
    relay_alt = orch.altitude_plan.altitude(relays[0].name)
    search_alt = orch.altitude_plan.altitude(searchers[0].name)
    assert relay_alt == pytest.approx(orch.fleet_safety_cfg.min_layer_alt_m)
    assert search_alt == pytest.approx(cfg.flight_backend.fleet_safety["base_layer_alt_m"])
    assert search_alt - relay_alt + 1e-9 >= orch.fleet_safety_cfg.required_vertical_separation_m

    sweep = SearchSweep.from_dict(cfg.flight_backend.search_sweep)
    gf = cfg.safety.geofence
    gcs = (cfg.gcs.local_x_m, cfg.gcs.local_y_m, cfg.gcs.local_z_m)
    area = (gf.min_x_m, gf.max_x_m, gf.min_y_m, gf.max_y_m)
    alts = {v.name: orch.altitude_plan.altitude(v.name) for v in orch.fleet_identities}
    plan = plan_relays(orch.fleet_identities, 1, gcs, area, alts, cfg.comms.max_range_m,
                       sweep.relay_safety_margin, gf, sweep.geofence_margin_m,
                       gcs_comm_range_m=cfg.gcs.comm_range_m)
    assert plan.problems == []
    assert plan.stations
    assert plan.stations[0].distance_to_previous_m <= cfg.gcs.comm_range_m
    assert plan.stations[0].position[2] == pytest.approx(relay_alt)
    # 20 m searcher layer still cannot be the GCS-facing hop (honest residual of that layer).
    reach_20 = horizontal_reach_m(cfg.gcs.comm_range_m * sweep.relay_safety_margin,
                                  cfg.flight_backend.fleet_safety["base_layer_alt_m"] - gcs[2])
    assert reach_20 == 0.0




# Planted P1.7 test-world markers (pushpak_test_scene_p1_7.json). Hardcoded so the
# offline test does not need the world repo; runtime still must not read this GT.
P17_PLANTED_MARKERS = {
    0: (-555.0, 20.0),
    1: (-545.0, -25.0),
    2: (-535.0, 40.0),
    3: (-535.0, -40.0),
    4: (-540.0, 0.0),
    5: (-525.0, 25.0),
    6: (-525.0, -25.0),
    7: (-550.0, -10.0),
}


def test_p1_7_search_extent_covers_planted_targets_inside_one_relay_hop():
    """The first runtime is a hop-reachable evidence test, not a 1 km coverage claim.

    Attempt 1 (94e512d) planned the official 1 km strip, exhausted the 600 s search
    budget at 7% coverage, and never flew over the planted markers (0/0 reports).
    """
    import math
    from uavx.flight.relay_plan import plan_search_with_relays
    from uavx.tests.test_phase2f_multi_uav import fleet_manifest
    from uavx.swarm_orchestrator import SwarmOrchestrator

    cfg = load_mission_config(str(CONFIG))
    sweep = SearchSweep.from_dict(cfg.flight_backend.search_sweep)
    xmin, xmax, ymin, ymax = sweep.extent
    assert (xmin, xmax, ymin, ymax) == (-575.0, -525.0, -44.0, 44.0)
    for mid, (x, y) in P17_PLANTED_MARKERS.items():
        assert xmin - 1e-9 <= x <= xmax + 1e-9, (mid, x)
        assert ymin - 1e-9 <= y <= ymax + 1e-9, (mid, y)

    pads = {
        0: {"spawn": {"enu": [-606.0, -15.0, 0.06, 0, 0, 0]}},
        1: {"spawn": {"enu": [-606.0, -9.0, 0.06, 0, 0, 0]}},
    }
    # Smoke construct only needs a log dir; use a throwaway under /tmp if the
    # caller did not pass tmp_path — this test is not tmp_path-parametrized, so
    # plan from config + a lightweight fleet instead of a full orchestrator when possible.
    from types import SimpleNamespace
    from uavx.tests.test_phase2f_multi_uav import fleet_manifest as _fm
    # Build identities the same way the construct test does, via a short orchestrator.
    import tempfile, os
    td = tempfile.mkdtemp(prefix="p17ext-")
    cfg.logging.output_dir = str(Path(td) / "metrics")
    if hasattr(cfg.perception, "object_detection_enabled"):
        cfg.perception.object_detection_enabled = False
    orch = SwarmOrchestrator(
        config=cfg, sim_mode="sitl", is_smoke_test=True,
        custom_log_dir=str(Path(td) / "run"),
        uavsim_manifest=fleet_manifest(n=2, overrides=pads),
    )
    gcs = (cfg.gcs.local_x_m, cfg.gcs.local_y_m, cfg.gcs.local_z_m)
    alts = {v.name: orch.altitude_plan.altitude(v.name) for v in orch.fleet_identities}
    roi = {"mission_extent_enu": [-500.0, 500.0, -500.0, 500.0]}  # official 1 km; must be ignored
    endurance = cfg.safety.battery.uav_max_flight_time_s
    plans, relay, problems, connectivity = plan_search_with_relays(
        sweep, orch.fleet_identities, alts, roi, cfg.safety.geofence, gcs,
        cfg.comms.max_range_m, endurance, enforce_plan_budget=True,
        gcs_comm_range_m=cfg.gcs.comm_range_m,
    )
    assert problems == [], problems
    assert relay is not None and relay.problems == []
    assert len(plans) == 1
    plan = next(iter(plans.values()))
    assert tuple(plan["strip"]) == (xmin, xmax, ymin, ymax)
    assert plan["est_sim_s"] < sweep.max_search_sim_s
    assert plan["altitude_m"] == pytest.approx(20.0)
    profile = next(iter(connectivity.values()))["with_relays"]
    assert profile["connected_fraction"] >= 0.95, profile
    # Station stays on the 15 m layer and inside the raw 20 m GCS radius.
    st = relay.stations[0].position
    assert st[2] == pytest.approx(15.0)
    assert math.dist(st, gcs) <= cfg.gcs.comm_range_m + 1e-6


def test_p1_7_lane_spacing_images_every_planted_marker():
    """Every planted marker's x must fall inside the imaging swath of at least one flown lane.

    Lane spacing (flight/search_sweep.py SearchSweep.lane_spacing_m) is the SHORTER camera footprint side times
    (1 - overlap): conservative so neighbouring lanes never leave a gap, but that same shrink also means the strip
    width is NOT simply covered edge to edge by the lanes' centre lines - a marker near the strip edge could in
    principle fall outside every lane's actual (wider, un-shrunk) footprint. This computes the real footprint from
    SearchSweep/footprint_m (not a hardcoded number) so a future overlap or extent change that breaks coverage of
    any of the eight planted markers fails here instead of silently losing a marker at runtime.
    """
    from uavx.flight.search_sweep import SearchSweep, footprint_m

    cfg = load_mission_config(str(CONFIG))
    sweep = SearchSweep.from_dict(cfg.flight_backend.search_sweep)
    xmin, xmax, ymin, ymax = sweep.extent
    altitude_m = 20.0        # the P1.7 base searcher layer (fleet_safety.base_layer_alt_m)
    pad = (-606.0, -15.0)    # searcher pad, as in the construct tests above
    waypoints = sweep.lanes((xmin, xmax, ymin, ymax), altitude_m, pad)
    lane_xs = sorted({x for x, _ in waypoints})
    swath_m = min(footprint_m(altitude_m))
    for mid, (x, y) in P17_PLANTED_MARKERS.items():
        assert any(abs(x - lx) <= swath_m / 2.0 for lx in lane_xs), (mid, x, lane_xs, swath_m)
        assert ymin - 1e-9 <= y <= ymax + 1e-9, (mid, y)


def test_explicit_fleet_routes_still_refuse_low_alt_verification(tmp_path):
    from uavx.swarm_orchestrator import SwarmOrchestrator
    from uavx.tests.test_p1_4_fleet_search_executor import cfg_for
    cfg = cfg_for(tmp_path)
    cfg.perception.low_alt_verification = True
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    with pytest.raises(ValueError, match="fleet_frame_routes with perception.low_alt_verification"):
        orch._plan_fleet_frame_routes(cfg, cfg.flight_backend)

def test_p1_7_frame_coverage_uses_search_extent_not_1km_manifest():
    """Attempt 2 (c46c6c2) aborted in INIT: intersecting the hop-reachable box with the
    official 1 km ROI (west edge x=-500) yielded an empty interval, so FrameCoverage
    raised and the vehicles never took off.
    """
    from uavx.search.frame_coverage import FrameCoverage, sweep_coverage_extent

    cfg = load_mission_config(str(CONFIG))
    sweep = SearchSweep.from_dict(cfg.flight_backend.search_sweep)
    roi = {"mission_extent_enu": [-500.0, 500.0, -500.0, 500.0]}
    area = sweep.area(roi)
    gf = cfg.safety.geofence
    extent = sweep_coverage_extent(area, gf)
    assert extent[0] < extent[1] and extent[2] < extent[3]
    for mid, (x, y) in P17_PLANTED_MARKERS.items():
        assert extent[0] <= x <= extent[1], (mid, x, extent)
        assert extent[2] <= y <= extent[3], (mid, y, extent)
    # Document the old intersection that made INIT fail.
    manifest = roi["mission_extent_enu"]
    old = (max(area[0], manifest[0], gf.min_x_m), min(area[1], manifest[1], gf.max_x_m),
           max(area[2], manifest[2], gf.min_y_m), min(area[3], manifest[3], gf.max_y_m))
    assert old[0] >= old[1]
    FrameCoverage(extent, 2.0, {"u0": "cam/u0"}, 1.0, 0.5, 30.0, 0.0, 40.0, 0.0)

