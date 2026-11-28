"""
Phase 2G-1: autonomous ROI search sweep on the hardened fleet path. MOCKED ONLY (fake backends, no simulator).

Geometry tests check the plan itself (footprint, lane spacing, full strip coverage, start corner, fleet strips, geofence).
Orchestrator tests fly the real SwarmOrchestrator with config/uavsim_1uav_search_sweep.yaml against SafeFake and check
the safety behaviour the short hop already has: gated commands to the own sysid only, deadline/stop/safety withdraw
guidance, leg timeout and budget end the sweep, and every outcome ends in the existing confirmed recovery.
"""
import asyncio
import json
import math
from dataclasses import asdict
from types import SimpleNamespace

import pytest

import uavx.swarm_orchestrator as orch_mod
from uavx.config import load_mission_config
from uavx.coordinates import gps_to_local_xy
from uavx.flight.search_sweep import SearchSweep, footprint_m
from uavx.swarm_orchestrator import SwarmOrchestrator
from uavx.tests.test_phase2f_1b2_short_hop import HopFake, calls_of
from uavx.tests.test_phase2f_1c0_safety import (SafeFake, assert_recovered_and_confirmed, at_phase,  # noqa: F401
                                                expire_deadline, safe)
from uavx.tests.test_phase2f_multi_uav import fleet_fake, fleet_manifest  # noqa: F401  (fixtures)

SEARCH_YAML = "config/uavsim_1uav_search_sweep.yaml"
V0, V1 = "ardupilot_iris_gimbal_0", "ardupilot_iris_gimbal_1"
GF = SimpleNamespace(min_x_m=-400.0, max_x_m=270.0, min_y_m=-270.0, max_y_m=270.0)


def ident(name, sysid, pad):
    return SimpleNamespace(name=name, sysid=sysid, pad=pad)


# ------------------------------------------------------------------------------------------------ geometry
def test_footprint_matches_the_uavsim_camera():
    w, h = footprint_m(20.0)
    assert w == pytest.approx(2 * 20 * math.tan(1.0)) and h == pytest.approx(w * 0.75)
    assert (round(w, 1), round(h, 1)) == (62.3, 46.7)
    with pytest.raises(ValueError):
        footprint_m(0.0)


def test_lanes_cover_the_whole_strip_with_the_shorter_footprint_side():
    s = SearchSweep.from_dict({"overlap": 0.2})
    strip = (-250.0, -130.0, -100.0, 100.0)
    wps = s.lanes(strip, 20.0, pad=(-356.0, -15.0))
    xs = sorted({x for x, _ in wps})
    spacing = s.lane_spacing_m(20.0)
    assert spacing == pytest.approx(46.73 * 0.8, abs=0.01)
    assert len(xs) == math.ceil(120.0 / spacing) == 4 and len(wps) == 8
    half_view = footprint_m(20.0)[1] / 2           # each lane sees at least +-half of the shorter side
    assert xs[0] - strip[0] <= half_view and strip[1] - xs[-1] <= half_view
    assert all(b - a <= spacing + 1e-9 for a, b in zip(xs, xs[1:]))
    assert all(strip[2] <= y <= strip[3] for _, y in wps)


def test_sweep_starts_at_the_corner_nearest_the_pad_and_alternates():
    s = SearchSweep()
    wps = s.lanes((-250.0, -130.0, -100.0, 100.0), 20.0, pad=(-356.0, -15.0))
    assert wps[0][0] == min(x for x, _ in wps)                      # west lane first (pads are west)
    assert wps[0][1] == -100.0 and wps[1][1] == 100.0 and wps[2][1] == 100.0 and wps[3][1] == -100.0
    east = s.lanes((-250.0, -130.0, -100.0, 100.0), 20.0, pad=(0.0, 150.0))
    assert east[0] == (max(x for x, _ in east), 100.0)               # pad east and north -> start north-east


def test_fleet_gets_disjoint_strips_in_pad_order_covering_the_area():
    s = SearchSweep()
    fleet = [ident(V1, 2, (-356.0, -9.0)), ident(V0, 1, (-356.0, -15.0)), ident("c", 3, (-350.0, 0.0))]
    plans, problems = s.plan(fleet, {V0: 20.0, V1: 25.0, "c": 30.0}, {"mission_extent_enu": [-250, 250, -250, 250]}, GF)
    assert problems == []
    strips = [plans[n]["strip"] for n in (V0, V1, "c")]               # same pad x -> sysid order, then larger x
    assert strips[0][0] == -250.0 and strips[-1][1] == 250.0
    assert all(a[1] == pytest.approx(b[0]) for a, b in zip(strips, strips[1:]))
    for n, p in plans.items():
        assert all(p["strip"][0] <= x <= p["strip"][1] for x, _ in p["waypoints"])
        assert p["altitude_m"] == {V0: 20.0, V1: 25.0, "c": 30.0}[n]
        assert p["est_sim_s"] == pytest.approx(p["path_m"] / 5.0, abs=0.2)


def test_plan_rejects_waypoints_outside_the_geofence_and_too_many_lanes():
    s = SearchSweep.from_dict({"extent": [-250, 290, -100, 100]})            # east lane beyond x_max - margin
    _, problems = s.plan([ident(V0, 1, (-356.0, -15.0))], {V0: 20.0}, None, GF)
    assert problems and "outside the geofence" in problems[0]
    s = SearchSweep.from_dict({"max_lanes": 3})
    _, problems = s.plan([ident(V0, 1, (-356.0, -15.0))], {V0: 20.0}, {"mission_extent_enu": [-250, 250, -250, 250]}, GF)
    assert problems and "exceeds max_lanes" in problems[0]


def test_area_comes_from_the_profile_else_the_manifest_roi_else_refuses():
    assert SearchSweep.from_dict({"extent": [0, 10, 0, 10]}).area({"mission_extent_enu": [-1, 1, -1, 1]}) == (0, 10, 0, 10)
    assert SearchSweep().area({"mission_extent_enu": [-1, 1, -2, 2]}) == (-1, 1, -2, 2)
    _, problems = SearchSweep().plan([ident(V0, 1, (0, 0))], {V0: 20.0}, {}, GF)
    assert problems and "no search area" in problems[0]
    assert SearchSweep().plan([], {}, {"mission_extent_enu": [-1, 1, -1, 1]}, GF)[1] == ["no vehicle to search with"]


@pytest.mark.parametrize("bad", [{"nonsense": 1}, {"overlap": 0.95}, {"overlap": -0.1}, {"cruise_mps": 0},
                                 {"max_search_sim_s": 0}, {"hold_sim_s": -1}, {"extent": [1, 0, 0, 1]},
                                 {"extent": [0, 1, 0]}, {"deadline_wall_s": 0}])
def test_bad_settings_are_refused(bad):
    with pytest.raises(ValueError):
        SearchSweep.from_dict(bad)


def test_coverage_fraction_counts_only_completed_lanes_and_leg_timeout_scales_with_distance():
    wps = [(0, 0), (0, 1), (1, 1), (1, 0)]
    assert [SearchSweep.coverage_fraction(wps, r) for r in range(5)] == [0, 0, 0.5, 0.5, 1.0]
    s = SearchSweep()
    assert s.leg_timeout_wall_s(10.0) == 60.0 and s.leg_timeout_wall_s(200.0) == pytest.approx(160.0)


# ------------------------------------------------------------------------------------------------ orchestrator
def fast(**sweep):
    def mutate(c):
        c.perception.camera_pipeline_enabled = False      # no camera socket in mocked runs (one test enables it)
        c.flight_backend.search_sweep.update({"hold_sim_s": 1.0, "safety_tick_wall_s": 0.05,
                                              "recovery_confirm_wall_s": 0.3, "wait_timeout_wall_s": 5.0,
                                              "min_leg_timeout_wall_s": 5.0, **sweep})
    return mutate


def search_orch(tmp_path, mutate_cfg=None, manifest_n=1, yaml=SEARCH_YAML, **kw):
    cfg = load_mission_config(yaml)
    cfg.logging.output_dir = str(tmp_path / "metrics")
    if mutate_cfg:
        mutate_cfg(cfg)
    return SwarmOrchestrator(config=cfg, sim_mode="sitl", is_smoke_test=True, custom_log_dir=str(tmp_path / "run"),
                             uavsim_manifest=fleet_manifest(n=manifest_n), **kw)


def run(orch):
    return asyncio.run(orch.run(max_duration_s=600.0))


def goto_xy(fake):
    return [(round(x, 2), round(y, 2), alt) for (x, y), alt in
            ((gps_to_local_xy(c[1], c[2]), c[3]) for c in calls_of(fake, "goto_location"))]


def test_config_selects_the_search_profile_not_the_short_hop(safe, tmp_path):
    orch = search_orch(tmp_path, fast())
    assert orch.search_sweep is not None and orch.short_hop is None and orch.flight_profile is orch.search_sweep
    assert orch.safety_timeline["deadline_source"].startswith("PROCESS_START+1800")
    assert orch.config.perception.coverage_extent == (-250.0, -130.0, -100.0, 100.0)


def test_short_hop_and_search_together_are_refused(safe, tmp_path):
    def both(c):
        fast()(c)
        c.flight_backend.short_hop = {"hold_sim_s": 1.0}
    with pytest.raises(ValueError, match="mutually exclusive"):
        search_orch(tmp_path, both)


def test_complete_single_uav_search_flies_every_lane_in_order_then_recovers(safe, tmp_path):
    orch = search_orch(tmp_path, fast())
    summary = run(orch)
    assert orch._termination_reason == "SEARCH_COMPLETE"
    (f,) = safe.instances
    plan = orch.search_result["plans"][V0]
    assert goto_xy(f) == [(round(x, 2), round(y, 2), 20.0) for x, y in plan["waypoints"]]   # exact order, own layer
    assert len(plan["waypoints"]) == 8
    assert calls_of(f, "takeoff") == [("takeoff", 20.0)] and calls_of(f, "return_to_spawn") == [("return_to_spawn",)]
    kinds = {c[0] for c in f.calls}
    assert not kinds & {"land", "arm", "set_mode", "goto_local"}
    assert all(e["uav"] == V0 for e in orch.safety_timeline["commands"])
    leg = orch.search_result["legs"][V0]
    assert leg["outcome"] == "COMPLETE" and leg["reached"] == 8 and leg["coverage_fraction"] == 1.0
    tl = summary.fleet_diagnostics["safety_timeline"]
    assert tl["recovery_status"] == "CONFIRMED_LANDED_DISARMED" and tl["recovery_supervisor"]["status"] == "COMPLETED"
    s = summary.fleet_diagnostics["search"]
    assert "waypoints" not in s["plans"][V0] and s["plans"][V0]["n_waypoints"] == 8
    json.dumps(asdict(summary), default=str)


def test_budget_exhausted_ends_the_sweep_with_hold_and_recovery(safe, tmp_path):
    orch = search_orch(tmp_path, fast(max_search_sim_s=2.0))
    run(orch)
    (f,) = safe.instances
    assert orch._termination_reason == "SEARCH_BUDGET_EXHAUSTED"
    assert orch.search_result["legs"][V0]["outcome"] == "BUDGET_EXHAUSTED"
    assert len(calls_of(f, "goto_location")) < 8 and calls_of(f, "hold")
    assert orch.safety_timeline["recovery_status"] == "CONFIRMED_LANDED_DISARMED"


def test_leg_timeout_holds_and_recovers_as_partial(safe, tmp_path):
    HopFake.frozen_sysids = {1}
    orch = search_orch(tmp_path, fast(min_leg_timeout_wall_s=0.3, leg_timeout_rtf_floor=1000.0))
    run(orch)
    (f,) = safe.instances
    assert orch._termination_reason == "SEARCH_PARTIAL"
    assert orch.search_result["legs"][V0]["outcome"] == "LEG_TIMEOUT" and len(calls_of(f, "goto_location")) == 1
    assert calls_of(f, "hold") and calls_of(f, "return_to_spawn")
    assert orch.safety_timeline["recovery_status"] == "CONFIRMED_LANDED_DISARMED"


def test_deadline_during_search_sends_no_further_waypoint_and_recovers(safe, tmp_path):
    orch = search_orch(tmp_path, fast())
    fired = at_phase(orch, "SEARCH", expire_deadline, lambda: len(calls_of(safe.instances[0], "goto_location")) >= 2)
    run(orch)
    (f,) = safe.instances
    assert fired and orch._termination_reason == "WALL_CLOCK_DEADLINE"
    assert orch.safety_timeline["deadline_activated"]["phase"] == "SEARCH"
    assert len(calls_of(f, "goto_location")) <= 3
    assert_recovered_and_confirmed(orch, safe, both=False)


def test_safety_event_withdraws_guidance_and_recovers(safe, tmp_path):
    orch = search_orch(tmp_path, fast())
    fired = at_phase(orch, "SEARCH", lambda o: o._hop_safety_event(V0, "GEOFENCE", "test", needs_recovery=True),
                     lambda: len(calls_of(safe.instances[0], "goto_location")) >= 1)
    run(orch)
    (f,) = safe.instances
    assert fired and orch._termination_reason == "SAFETY_RECOVERY_REQUIRED"
    assert orch.search_result["legs"][V0]["outcome"] in ("SUSPENDED", "STOPPED")
    assert len(calls_of(f, "goto_location")) <= 2
    # OA-03: a safety stop with all vehicles later landed+disarmed is DISARMED_ATTENTION_REQUIRED,
    # not a normal CONFIRMED_LANDED_DISARMED (see 5502a2d climb-suite test update). Test-only.
    assert orch.safety_timeline["recovery_status"] == "DISARMED_ATTENTION_REQUIRED"


def test_plan_outside_the_geofence_is_rejected_before_any_waypoint(safe, tmp_path):
    def outside(c):
        fast()(c)
        c.flight_backend.search_sweep["extent"] = [200.0, 400.0, -50.0, 50.0]
    orch = search_orch(tmp_path, outside)
    run(orch)
    (f,) = safe.instances
    assert orch._termination_reason == "SEARCH_PLAN_REJECTED" and orch.search_result["plan_problems"]
    assert not calls_of(f, "goto_location")
    assert orch.safety_timeline["recovery_status"] == "CONFIRMED_LANDED_DISARMED"


def test_two_vehicle_search_each_flies_only_its_own_strip_at_its_own_layer(safe, tmp_path):
    def two(c):
        fast()(c)
        c.flight_backend.uavsim_vehicles = "2"
        c.flight_backend.search_sweep["extent"] = [-250.0, -10.0, -100.0, 100.0]
    orch = search_orch(tmp_path, two, manifest_n=2)
    run(orch)
    assert orch._termination_reason == "SEARCH_COMPLETE"
    by = {f.uav_id: f for f in safe.instances}
    p0, p1 = orch.search_result["plans"][V0], orch.search_result["plans"][V1]
    assert p0["strip"][1] == pytest.approx(p1["strip"][0]) and p0["altitude_m"] != p1["altitude_m"]
    for name, p in ((V0, p0), (V1, p1)):
        pts = goto_xy(by[name])
        assert pts and all(p["strip"][0] <= x <= p["strip"][1] and alt == p["altitude_m"] for x, _, alt in pts)
    assert {e["uav"] for e in orch.safety_timeline["commands"]} == {V0, V1}
    assert orch.safety_timeline["recovery_status"] == "CONFIRMED_LANDED_DISARMED"


def test_detection_reporting_runs_during_the_search(safe, tmp_path):
    def cam(c):
        fast()(c)
        c.perception.camera_pipeline_enabled = True
        c.perception.camera_frame_port = 0          # ephemeral port: no clash with a real bridge
    orch = search_orch(tmp_path, cam)
    seen = {}
    at_phase(orch, "SEARCH", lambda o: seen.update(reporting=o.reporting is not None,
                                                    receiver=o.frame_receiver is not None))
    run(orch)
    assert seen == {"reporting": True, "receiver": True}
    # 2G-3: no bridge sends frames here, so every lane is flown blind: honestly NOT a complete search
    assert orch._termination_reason == "SEARCH_INCOMPLETE_IMAGING"
    assert len(orch.search_result["legs"][V0]["lanes_not_imaged"]) == 4


# ------------------------------------------------------------------------------------------------ 2G-1 camera-topic fix
def cam_manifest(n):
    """Manifest in the live schema: the camera topic is in capabilities.sensors[].ros.topic (as UAVSim writes it)."""
    return fleet_manifest(n=n, overrides={i: {"capabilities": {"sensors": [
        {"id": "camera", "kind": "camera.rgb", "ros": {"topic": f"/ardupilot_iris_gimbal_{i}/gimbal_cam/image_raw"}}]}}
        for i in range(n)})


def test_fleet_identities_carry_the_manifest_camera_topic():
    from uavx.flight.fleet_safety import identities_from_vehicles
    from uavx.flight.uavsim_binding import load_uavsim_manifest
    m = load_uavsim_manifest(cam_manifest(2))
    ids = identities_from_vehicles(m.vehicles)
    assert [i.camera_topic for i in ids] == [f"/ardupilot_iris_gimbal_{i}/gimbal_cam/image_raw" for i in range(2)]


@pytest.mark.parametrize("n", [1, 2])
def test_camera_enabled_fleet_preflight_passes_with_real_manifest_topics(safe, tmp_path, n):
    def cam(c):
        fast()(c)
        c.perception.camera_pipeline_enabled = True
        c.perception.camera_frame_port = 0
        c.flight_backend.uavsim_vehicles = str(n)
        c.flight_backend.search_sweep["extent"] = [-250.0, -10.0, -100.0, 100.0]
    cfg = load_mission_config(SEARCH_YAML)
    cfg.logging.output_dir = str(tmp_path / "metrics")
    cam(cfg)
    orch = SwarmOrchestrator(config=cfg, sim_mode="sitl", is_smoke_test=True, custom_log_dir=str(tmp_path / "run"),
                             uavsim_manifest=cam_manifest(n))
    routed = {}
    at_phase(orch, "SEARCH", lambda o: routed.update(
        {u: h.expected_topic for u, h in o.camera_router.health.items()} if o.camera_router else {"single": None}))
    run(orch)
    # 2G-3: no frames are sent in this test, so the lanes are not imaged; the point here is the preflight passing
    assert orch.preflight_failures == [] and orch._termination_reason == "SEARCH_INCOMPLETE_IMAGING"
    if n == 2:                                    # one bridge per vehicle, routed by its own manifest topic
        assert routed == {f"ardupilot_iris_gimbal_{i}": f"/ardupilot_iris_gimbal_{i}/gimbal_cam/image_raw" for i in range(2)}
    else:
        assert routed == {"single": None}         # single-UAV routing unchanged (no router)
