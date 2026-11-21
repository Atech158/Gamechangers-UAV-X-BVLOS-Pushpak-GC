"""
Phase 2G-2: revisits for rescue sites that appear after first coverage. MOCKED ONLY (fake backends, no simulator).

Planner tests drive CoverageTracker.plan_revisit directly (deterministic, no clocks). Orchestrator tests fly the real
SwarmOrchestrator with config/uavsim_1uav_search_sweep.yaml (revisit on) against SafeFake, whose simulated clock
advances 0.5 s per read. The duplicate-reporting test uses the real detection/reporting path on synthetic frames.
"""
import asyncio
import json
from dataclasses import asdict

import pytest

from uavx.coordinates import gps_to_local_xy
from uavx.flight.search_sweep import CoverageTracker, SearchSweep
from uavx.tests.test_phase2f_1b2_short_hop import HopFake, calls_of
from uavx.tests.test_phase2f_1c0_safety import (SafeFake, assert_recovered_and_confirmed, at_phase,  # noqa: F401
                                                expire_deadline, safe)
from uavx.tests.test_phase2f_multi_uav import fleet_fake, fleet_manifest  # noqa: F401  (fixtures)
from uavx.tests.test_phase2g_1_search_sweep import V0, V1, fast, search_orch

PAD = (-356.0, -15.0)
WPS = [(-235.0, -100.0), (-235.0, 100.0), (-205.0, 100.0), (-205.0, -100.0),
       (-175.0, -100.0), (-175.0, 100.0), (-145.0, 100.0), (-145.0, -100.0)]


def tracker_visited(times=(0.0, 50.0, 100.0, 150.0)):
    t = CoverageTracker(WPS)
    for k, ts in enumerate(times):
        t.mark(k, ts)
    return t


def cfg(**kw):
    base = {"revisit": 1, "min_revisit_interval_sim_s": 120.0, "max_search_sim_s": 2000.0, "cruise_mps": 5.0,
            "endurance_sim_s": 3000.0, "endurance_reserve_fraction": 0.25, "landing_reserve_sim_s": 60.0}
    base.update(kw)
    return SearchSweep.from_dict(base)


def plan(t, c, now, pos=(-145.0, -100.0), search_elapsed=200.0, flight_elapsed=230.0):
    return t.plan_revisit(c, now, pos, PAD, search_elapsed, flight_elapsed, c.endurance_sim_s)


# ------------------------------------------------------------------------------------------------ planner (pure)
def test_lanes_are_waypoint_pairs_with_stable_ids_and_visits():
    t = CoverageTracker(WPS, strip_index=2)
    assert [l.lane_id for l in t.lanes] == [(2, 0), (2, 1), (2, 2), (2, 3)] and not t.all_visited()
    for k in range(4):
        t.mark(k, 10.0 * k)
    assert t.all_visited() and t.oldest_age_s(100.0) == 100.0
    t.mark_by_id((2, 1), 99.0)
    assert t.lanes[1].visits == 2 and t.lanes[1].last_visit_sim_s == 99.0
    with pytest.raises(ValueError):
        CoverageTracker(WPS[:3])
    with pytest.raises(KeyError):
        t.mark_by_id((0, 0), 1.0)


def test_recently_searched_lanes_are_not_searched_again():
    p = plan(tracker_visited(), cfg(), now=200.0)        # ages 200, 150, 100, 50 -> only lanes 0 and 1 are due
    assert p.reason == "PLANNED" and {r[0] for r in p.route} == {(0, 0), (0, 1)}
    p = plan(tracker_visited(), cfg(), now=110.0)        # nothing is 120 s old yet
    assert p.reason == "NONE_DUE" and p.route == []


def test_targets_after_first_coverage_get_revisits_oldest_first_nearest_routed():
    c = cfg()
    p = plan(tracker_visited(), c, now=400.0)            # every lane due
    assert p.reason == "PLANNED" and len(p.route) == 4 and p.candidates == 4
    first = p.route[0]
    assert first[0] == (0, 3) and first[1] == (-145.0, -100.0)   # nearest lane, entered at its nearer end
    pts = {pt for r in p.route for pt in (r[1], r[2])}
    assert pts <= set(WPS)                                       # only already validated strip waypoints: geofence holds
    assert p.est_sim_s <= p.budget_sim_s


def test_budget_keeps_the_oldest_lanes_and_skips_what_does_not_fit():
    c = cfg(max_search_sim_s=200.0 + 120.0)              # 120 sim-s left: room for about one lane plus the way home
    p = plan(tracker_visited(), c, now=400.0)
    assert p.reason == "PLANNED" and 1 <= len(p.route) < 4 and p.est_sim_s <= p.budget_sim_s


def test_insufficient_endurance_plans_nothing_and_says_why():
    c = cfg(endurance_sim_s=400.0)                       # 400 x 0.75 - 230 used - 60 landing = 10 s
    p = plan(tracker_visited(), c, now=400.0)
    assert p.route == [] and p.reason == "INSUFFICIENT_ENDURANCE"


def test_insufficient_mission_time_plans_nothing_and_says_why():
    c = cfg(max_search_sim_s=210.0)                      # 10 s left of the search budget
    p = plan(tracker_visited(), c, now=400.0)
    assert p.route == [] and p.reason == "INSUFFICIENT_TIME"


def test_planning_is_deterministic_and_ties_break_on_lane_id():
    t1, t2 = tracker_visited((5.0, 5.0, 5.0, 5.0)), tracker_visited((5.0, 5.0, 5.0, 5.0))
    p1, p2 = plan(t1, cfg(), now=400.0), plan(t2, cfg(), now=400.0)
    assert p1 == p2
    c = cfg(max_search_sim_s=200.0 + 110.0)
    assert plan(t1, c, now=400.0) == plan(t2, c, now=400.0)


@pytest.mark.parametrize("bad", [{"revisit": 2}, {"endurance_reserve_fraction": 1.0}, {"min_revisit_interval_sim_s": -1},
                                 {"landing_reserve_sim_s": -5}, {"max_revisit_rounds": -1}])
def test_bad_revisit_settings_are_refused(bad):
    with pytest.raises(ValueError):
        SearchSweep.from_dict(bad)


# ------------------------------------------------------------------------------------------------ orchestrator
def revisit(**kw):
    base = {"revisit": 1, "min_revisit_interval_sim_s": 5.0, "max_search_sim_s": 400.0, "endurance_sim_s": 5000.0,
            "max_revisit_rounds": 2}
    base.update(kw)
    return fast(**base)


def goto_points(fake):
    return [(round(x, 1), round(y, 1), c[3]) for c in calls_of(fake, "goto_location") for x, y in [gps_to_local_xy(c[1], c[2])]]


def test_first_coverage_then_revisits_within_the_own_strip_then_safe_return(safe, tmp_path):
    orch = search_orch(tmp_path, revisit())
    summary = asyncio.run(orch.run(max_duration_s=600.0))
    assert orch._termination_reason == "SEARCH_COMPLETE"
    (f,) = safe.instances
    leg = orch.search_result["legs"][V0]
    assert leg["outcome"] == "COMPLETE" and leg["revisit_rounds"] >= 1 and leg["revisit_lanes"] >= 1
    plan_wps = {(round(x, 1), round(y, 1)) for x, y in orch.search_result["plans"][V0]["waypoints"]}
    pts = goto_points(f)
    assert len(pts) > len(plan_wps) and all((x, y) in plan_wps and alt == 20.0 for x, y, alt in pts)
    cov = orch.search_result["coverage"][V0]
    assert all(l["visits"] >= 1 for l in cov) and any(l["visits"] >= 2 for l in cov)
    assert calls_of(f, "return_to_spawn") == [("return_to_spawn",)]
    assert_recovered_and_confirmed(orch, safe, both=False)
    s = summary.fleet_diagnostics["search"]
    assert s["revisit_plans"][0]["reason"] in ("PLANNED", "NONE_DUE")
    json.dumps(asdict(summary), default=str)


def test_no_revisit_without_endurance_and_still_a_safe_return(safe, tmp_path):
    orch = search_orch(tmp_path, revisit(endurance_sim_s=60.0))
    asyncio.run(orch.run(max_duration_s=600.0))
    assert orch._termination_reason == "SEARCH_COMPLETE"
    leg = orch.search_result["legs"][V0]
    assert leg["revisit_rounds"] == 0 and leg["revisit_end"] == "INSUFFICIENT_ENDURANCE"
    assert all(l["visits"] == 1 for l in orch.search_result["coverage"][V0])
    assert len(calls_of(safe.instances[0], "goto_location")) == 8
    assert_recovered_and_confirmed(orch, safe, both=False)


def test_nothing_due_waits_for_lanes_to_age_then_revisits(safe, tmp_path):
    orch = search_orch(tmp_path, revisit(min_revisit_interval_sim_s=40.0, max_revisit_rounds=1))
    asyncio.run(orch.run(max_duration_s=600.0))
    reasons = [p["reason"] for p in orch.search_result["revisit_plans"]]
    assert "NONE_DUE" in reasons and "PLANNED" in reasons and reasons.index("NONE_DUE") < reasons.index("PLANNED")
    assert orch.search_result["legs"][V0]["revisit_rounds"] == 1
    assert_recovered_and_confirmed(orch, safe, both=False)


def test_deadline_during_revisit_stops_and_recovers(safe, tmp_path):
    orch = search_orch(tmp_path, revisit(max_revisit_rounds=5))
    fired = at_phase(orch, "SEARCH", expire_deadline,
                     lambda: orch.search_result.get("legs", {}).get(V0, {}).get("revisit_rounds", 0) >= 1)
    asyncio.run(orch.run(max_duration_s=600.0))
    assert fired and orch._termination_reason == "WALL_CLOCK_DEADLINE"
    n = len(calls_of(safe.instances[0], "goto_location"))
    assert orch.search_result["legs"][V0]["outcome"] == "STOPPED"
    assert_recovered_and_confirmed(orch, safe, both=False)
    assert len(calls_of(safe.instances[0], "goto_location")) == n          # nothing after the stop


def test_safety_interruption_during_revisit_recovers(safe, tmp_path):
    orch = search_orch(tmp_path, revisit(max_revisit_rounds=5))
    fired = at_phase(orch, "SEARCH", lambda o: o._hop_safety_event(V0, "BATTERY_LOW", "test", needs_recovery=True),
                     lambda: orch.search_result.get("legs", {}).get(V0, {}).get("revisit_rounds", 0) >= 1)
    asyncio.run(orch.run(max_duration_s=600.0))
    assert fired and orch._termination_reason == "SAFETY_RECOVERY_REQUIRED"
    assert orch.search_result["legs"][V0]["outcome"] in ("SUSPENDED", "STOPPED")
    assert_recovered_and_confirmed(orch, safe, both=False)


def test_two_vehicle_revisits_stay_in_each_vehicles_strip_and_layer(safe, tmp_path):
    def two(c):
        revisit()(c)
        c.flight_backend.uavsim_vehicles = "2"
        c.flight_backend.search_sweep["extent"] = [-250.0, -10.0, -100.0, 100.0]
    orch = search_orch(tmp_path, two, manifest_n=2)
    asyncio.run(orch.run(max_duration_s=600.0))
    assert orch._termination_reason == "SEARCH_COMPLETE"
    by = {f.uav_id: f for f in safe.instances}
    for name in (V0, V1):
        p = orch.search_result["plans"][name]
        wps = {(round(x, 1), round(y, 1)) for x, y in p["waypoints"]}
        pts = goto_points(by[name])
        assert all((x, y) in wps and alt == p["altitude_m"] for x, y, alt in pts)
        assert orch.search_result["legs"][name]["revisit_rounds"] >= 1
        assert {l["lane_id"][0] for l in orch.search_result["coverage"][name]} == {p["strip_index"]}
    assert orch.safety_timeline["recovery_status"] == "CONFIRMED_LANDED_DISARMED"


def test_revisit_off_keeps_the_single_pass_behaviour(safe, tmp_path):
    orch = search_orch(tmp_path, fast())
    asyncio.run(orch.run(max_duration_s=600.0))
    leg = orch.search_result["legs"][V0]
    assert leg["revisit_rounds"] == 0 and leg["revisit_end"] is None
    assert len(calls_of(safe.instances[0], "goto_location")) == 8


# ------------------------------------------------------------------------------------------------ reporting
def test_a_marker_seen_again_on_a_revisit_is_not_reported_twice_but_a_new_one_is(tmp_path):
    from uavx.tests.test_phase2e_reporting import Mission
    mission = Mission(tmp_path)
    mission.step([(4, -292.0, 18.0)], n=15)                  # first coverage: marker 4 found
    mission.t += 300.0                                        # a revisit five simulated minutes later
    mission.step([(4, -292.0, 18.0), (5, -305.0, 2.0)], n=15)   # marker 4 again, marker 5 appeared meanwhile
    packets = mission.service.link.all_packets
    assert sorted(p.detection.marker_id for p in packets) == [4, 5]
    assert mission.service.registry.targets[4].sightings > 15
    mission.service.close()


# ------------------------------------------------------------------------------------------------ G3 camera check tool
def _load_checker():
    import importlib.util
    spec = importlib.util.spec_from_file_location("check_camera_frames", "scripts/check_camera_frames.py")
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def _frame(uav=V0, topic=f"/{V0}/gimbal_cam/image_raw", seq=1, stamp=10.0, w=640, h=480, enc="rgb8"):
    from uavx.perception.camera_pipeline import RawCameraFrame
    return RawCameraFrame(uav, topic, seq, stamp, w, h, enc, w * 3, bytes(w * 3 * h))


def test_camera_check_reads_the_manifest_topic_and_passes_a_good_stream():
    chk = _load_checker()
    expected = chk.expected_topics(fleet_manifest(n=2), 1)
    assert expected == {V0: f"/{V0}/gimbal_cam/image_raw"}
    out = chk.evaluate([_frame(seq=i, stamp=10.0 + 0.1 * i) for i in range(6)], expected, 5)
    assert out["verdict"] == "PASS" and out["vehicles"][V0]["frames"] == 6


@pytest.mark.parametrize("frames,why", [
    ([], "need 5"),
    ([_frame(seq=i, stamp=10.0 + 0.1 * i, w=320) for i in range(6)], "not 640x480"),
    ([_frame(seq=i, stamp=10.0) for i in range(6)], "not increasing"),
    ([_frame(seq=i, stamp=10.0 + 0.1 * i) for i in range(6)] + [_frame(uav=V1, topic=f"/{V1}/gimbal_cam/image_raw")],
     "unexpected vehicle"),
    ([_frame(seq=i, stamp=10.0 + 0.1 * i, topic=f"/{V1}/gimbal_cam/image_raw") for i in range(6)], "unexpected"),
])
def test_camera_check_fails_closed(frames, why):
    chk = _load_checker()
    out = chk.evaluate(frames, chk.expected_topics(fleet_manifest(n=2), 1), 5)
    assert out["verdict"] == "FAIL" and any(why in p for p in out["problems"]), out["problems"]


def test_camera_check_end_to_end_over_the_real_wire_format(tmp_path):
    import socket
    import threading
    from uavx.perception.camera_source import FrameReceiver, encode_frame
    chk = _load_checker()
    rx = FrameReceiver(port=0, queue_per_uav=1000)
    rx.start()

    def send():
        with socket.create_connection(("127.0.0.1", rx.port)) as s:
            for i in range(6):
                s.sendall(encode_frame(_frame(seq=i, stamp=20.0 + 0.1 * i)))
    t = threading.Thread(target=send)
    t.start()
    try:
        frames = chk.collect(rx, 5.0, lambda fs: len(fs) >= 6, poll_s=0.05)
    finally:
        t.join()
        rx.stop()
    out = chk.evaluate(frames, {V0: f"/{V0}/gimbal_cam/image_raw"}, 5, rx.protocol_errors)
    assert out["verdict"] == "PASS" and out["vehicles"][V0]["frames"] == 6


# ------------------------------------------------------------------------------------------------ G4 plan check tool
def _load_plan_checker():
    import importlib.util
    spec = importlib.util.spec_from_file_location("search_plan_check", "scripts/search_plan_check.py")
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


LIVE_MANIFEST = "phase_reports/phase_2F/evidence/live/2F1s_FIRST_FLIGHT_01/worker/manifest.json"


def test_plan_check_passes_the_search_config_on_the_real_run_manifest():
    out = _load_plan_checker().check("config/uavsim_1uav_search_sweep.yaml", LIVE_MANIFEST)
    assert out["verdict"] == "PASS", out["problems"]
    v = out["vehicles"][V0]
    assert v["lanes"] == 4 and v["altitude_m"] == 20.0 and v["min_geofence_margin_m"] >= 10.0
    assert v["camera_topic"] == f"/{V0}/gimbal_cam/image_raw"            # the 2G-1 attribution fix, on live data
    assert v["first_pass_flight_est_sim_s"] <= v["usable_endurance_sim_s"]


def test_plan_check_fails_closed_on_a_plan_outside_the_geofence(tmp_path):
    import yaml
    raw = yaml.safe_load(open("config/uavsim_1uav_search_sweep.yaml"))
    raw["flight_backend"]["search_sweep"]["extent"] = [200.0, 300.0, -50.0, 50.0]
    p = tmp_path / "bad.yaml"
    p.write_text(yaml.safe_dump(raw))
    out = _load_plan_checker().check(str(p), LIVE_MANIFEST)
    assert out["verdict"] == "FAIL" and any("outside the geofence" in x for x in out["problems"])


def test_plan_check_fails_without_the_hardened_path_or_with_too_little_endurance(tmp_path):
    import yaml
    raw = yaml.safe_load(open("config/uavsim_1uav_search_sweep.yaml"))
    raw["flight_backend"]["uavsim_vehicles"] = None
    p = tmp_path / "legacy.yaml"
    p.write_text(yaml.safe_dump(raw))
    assert "hardened fleet path is off" in _load_plan_checker().check(str(p), LIVE_MANIFEST)["problems"][0]
    raw = yaml.safe_load(open("config/uavsim_1uav_search_sweep.yaml"))
    raw["flight_backend"]["search_sweep"]["endurance_sim_s"] = 300.0
    p.write_text(yaml.safe_dump(raw))
    out = _load_plan_checker().check(str(p), LIVE_MANIFEST)
    assert out["verdict"] == "FAIL" and any("usable endurance" in x for x in out["problems"])
