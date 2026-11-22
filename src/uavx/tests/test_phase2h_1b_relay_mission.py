"""
Phase 2H-1b: relay roles in the hardened search sweep, flown through the real SwarmOrchestrator. MOCKED ONLY.

STATUS: WRITTEN, NOT RUN (development-only mode, 2026-11-22). Ledger: reports/DEFERRED_TESTS.md DT-102.

Uses config/uavsim_2uav_search_relay.yaml (relays: 1) against SafeFake/HopFake, whose goto moves the vehicle to the
target at once and whose simulated clock advances 0.5 s per read. Fleet pads come from fleet_manifest: V0 (-356, -15),
V1 (-356, -9). Config GCS (-365, 0, 1.5): V1 is nearer (12.7 m vs 17.5 m), so V1 is the relay and V0 searches the whole
area x[-250, -130] y[-100, 100]. Expected station positions are computed with relay_plan itself at the relay's real
layer altitude, so the test checks the wiring, not the planner arithmetic (test_phase2h_1_relay_plan.py does that).
"""
import asyncio
import math

import pytest

from uavx.config import load_mission_config
from uavx.coordinates import gps_to_local_xy
from uavx.flight.relay_plan import chain_stations
from uavx.swarm_orchestrator import SwarmOrchestrator
from uavx.tests.test_phase2f_1b2_short_hop import HopFake, calls_of
from uavx.tests.test_phase2f_1c0_safety import SafeFake, safe  # noqa: F401  (fixture)
from uavx.tests.test_phase2f_multi_uav import fleet_fake, fleet_manifest  # noqa: F401  (fixtures)

RELAY_YAML = "config/uavsim_2uav_search_relay.yaml"
V0, V1 = "ardupilot_iris_gimbal_0", "ardupilot_iris_gimbal_1"
AREA = (-250.0, -130.0, -100.0, 100.0)


def fast(**sweep):
    def mutate(c):
        c.perception.camera_pipeline_enabled = False
        c.flight_backend.search_sweep.update({"hold_sim_s": 1.0, "safety_tick_wall_s": 0.05,
                                              "recovery_confirm_wall_s": 0.3, "wait_timeout_wall_s": 5.0,
                                              "min_leg_timeout_wall_s": 5.0, **sweep})
    return mutate


def relay_orch(tmp_path, mutate_cfg=None, manifest_n=2, vehicles="2"):
    cfg = load_mission_config(RELAY_YAML)
    cfg.logging.output_dir = str(tmp_path / "metrics")
    cfg.flight_backend.uavsim_vehicles = vehicles
    if mutate_cfg:
        mutate_cfg(cfg)
    return SwarmOrchestrator(config=cfg, sim_mode="sitl", is_smoke_test=True, custom_log_dir=str(tmp_path / "run"),
                             uavsim_manifest=fleet_manifest(n=manifest_n))


def run(orch):
    return asyncio.run(orch.run(max_duration_s=600.0))


def goto_xy(fake):
    return [(round(x, 2), round(y, 2), alt) for (x, y), alt in
            ((gps_to_local_xy(c[1], c[2]), c[3]) for c in calls_of(fake, "goto_location"))]


def test_config_has_one_relay_and_the_2g_area(safe, tmp_path):
    orch = relay_orch(tmp_path, fast())
    assert orch.search_sweep.relays == 1.0
    assert orch.search_sweep.extent == AREA


def test_relay_holds_its_station_while_the_other_vehicle_searches_the_whole_area(safe, tmp_path):
    orch = relay_orch(tmp_path, fast())
    summary = run(orch)
    assert orch._termination_reason == "SEARCH_COMPLETE"
    by = {f.uav_id: f for f in safe.instances}
    res = orch.search_result
    # roles: V1 (pad nearest the GCS) relays, V0 searches the WHOLE area (one strip, unchanged 2G lanes)
    assert res["relay"]["searchers"] == [V0] and list(res["relay"]["stations"]) == [V1]
    assert list(res["plans"]) == [V0] and tuple(res["plans"][V0]["strip"]) == AREA
    # relay station: one gated goto to the station at the relay's own layer, nothing else from the mission path
    alt1 = orch.altitude_plan.altitude(V1)
    g = orch.config.gcs
    (st,), problems = chain_stations((g.local_x_m, g.local_y_m, g.local_z_m), AREA, [alt1], 100.0 * 0.9)
    assert problems == []
    assert goto_xy(by[V1]) == [(pytest.approx(st.position[0], abs=0.05), pytest.approx(st.position[1], abs=0.05), alt1)]
    assert res["relay"]["stations"][V1]["position"] == pytest.approx([round(c, 1) for c in st.position], abs=0.051)
    assert res["relay"]["legs"][V1]["outcome"] == "ON_STATION" and res["relay"]["degraded"] is False
    assert res["relay"]["legs"][V1]["on_station_sim_s"] is not None
    # searcher: every lane in order at its own layer; relay not counted as a searcher
    assert goto_xy(by[V0]) == [(round(x, 2), round(y, 2), orch.altitude_plan.altitude(V0))
                               for x, y in res["plans"][V0]["waypoints"]]
    assert set(res["legs"]) == {V0} and res["legs"][V0]["outcome"] == "COMPLETE"
    # connectivity: the relay adds connected path; the summary stays JSON-safe (no inf)
    conn = res["relay"]["connectivity"][V0]
    assert conn["with_relays"]["connected_fraction"] > conn["without_relays"]["connected_fraction"]
    assert all(v is None or not (isinstance(v, float) and math.isinf(v)) for v in conn["with_relays"].values())
    # safety: own sysid only, no land/arm/mode from the mission path, both recovered and confirmed
    for f in safe.instances:
        assert not {c[0] for c in f.calls} & {"land", "arm", "set_mode", "goto_local"}
        assert calls_of(f, "return_to_spawn") == [("return_to_spawn",)]
    assert {e["uav"] for e in orch.safety_timeline["commands"]} == {V0, V1}
    assert summary.fleet_diagnostics["safety_timeline"]["recovery_status"] == "CONFIRMED_LANDED_DISARMED"
    assert "relay" in summary.fleet_diagnostics["search"]


def test_one_vehicle_with_a_relay_is_rejected_before_any_movement(safe, tmp_path):
    orch = relay_orch(tmp_path, fast(), manifest_n=1, vehicles="1")
    run(orch)
    (f,) = safe.instances
    assert orch._termination_reason == "SEARCH_PLAN_REJECTED"
    assert any("at least 2 vehicles" in p for p in orch.search_result["plan_problems"])
    assert not calls_of(f, "goto_location")
    assert orch.safety_timeline["recovery_status"] == "CONFIRMED_LANDED_DISARMED"


def test_relay_endurance_shortfall_is_rejected_before_any_movement(safe, tmp_path):
    # usable = 300 x 0.75 - 60 = 165 sim-s < 30 + 1 + 2 x ~15.7 + 600
    orch = relay_orch(tmp_path, fast(endurance_sim_s=300.0))
    run(orch)
    assert orch._termination_reason == "SEARCH_PLAN_REJECTED"
    assert any("usable endurance" in p for p in orch.search_result["plan_problems"])
    assert all(not calls_of(f, "goto_location") for f in safe.instances)
    assert orch.safety_timeline["recovery_status"] == "CONFIRMED_LANDED_DISARMED"


def test_relay_that_never_reaches_its_station_degrades_but_the_search_completes(safe, tmp_path):
    HopFake.frozen_sysids = {2}                      # V1 (sysid 2) ignores gotos: its leg times out
    orch = relay_orch(tmp_path, fast(min_leg_timeout_wall_s=0.3, leg_timeout_rtf_floor=1000.0))
    run(orch)
    by = {f.uav_id: f for f in safe.instances}
    res = orch.search_result
    assert res["relay"]["legs"][V1]["outcome"] == "LEG_TIMEOUT" and res["relay"]["degraded"] is True
    assert res["relay"]["legs"][V1]["on_station_sim_s"] is None
    assert calls_of(by[V1], "hold")                  # the relay is held, then recovered with the other vehicle
    assert orch._termination_reason == "SEARCH_COMPLETE" and res["legs"][V0]["outcome"] == "COMPLETE"
    assert orch.safety_timeline["recovery_status"] == "CONFIRMED_LANDED_DISARMED"


def test_without_relays_the_2g_two_vehicle_split_is_unchanged(safe, tmp_path):
    orch = relay_orch(tmp_path, fast(relays=0.0))
    run(orch)
    assert "relay" not in orch.search_result
    assert set(orch.search_result["plans"]) == {V0, V1}
    assert orch._termination_reason == "SEARCH_COMPLETE"


# ------------------------------------------------------------------------- G4 plan check with relays (DT-102b)
REAL_2UAV_MANIFEST = "phase_reports/phase_2E/evidence/fleet_scaling/runs/F2/manifest.json"   # live, committed


def _load_plan_checker():
    import importlib.util
    spec = importlib.util.spec_from_file_location("search_plan_check", "scripts/search_plan_check.py")
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def test_plan_check_plans_the_relay_exactly_like_the_mission_on_a_real_2uav_manifest():
    out = _load_plan_checker().check(RELAY_YAML, REAL_2UAV_MANIFEST)
    assert out["verdict"] == "PASS", out["problems"]
    assert set(out["vehicles"]) == {V0}                       # the relay is not checked as a searcher
    r = out["relay"]
    assert r["searchers"] == [V0] and list(r["stations"]) == [V1]
    st = r["stations"][V1]
    assert -281.0 <= st["position"][0] <= -276.0 and abs(st["position"][1]) <= 0.5   # hand-derived: about (-277, 0)
    assert st["position"][2] == st["altitude_m"] and st["min_geofence_margin_m"] >= 10.0
    c = r["connectivity"][V0]
    assert c["with_relays"]["connected_fraction"] > c["without_relays"]["connected_fraction"]
    assert out["vehicles"][V0]["lanes"] >= 3                 # whole area at the searcher's own layer

