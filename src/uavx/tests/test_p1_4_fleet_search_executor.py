"""Phase 1.4: validated fleet frame routes flown by the 7-10 UAV executor (fakes only; no simulator).

Ten synthetic pads 40 m apart along x, south of the search area; R_SAFE comes from the mission config
(safety.min_separation_m), never a literal in the code under test.
"""
import asyncio
import math

import pytest

from uavx.config import load_mission_config
from uavx.coordinates import gps_to_local_xy
from uavx.flight import airspace_reservation
from uavx.flight.fleet_search_plan import plan_gap_revisits, validate_interrupted_returns
from uavx.swarm_orchestrator import SwarmOrchestrator
from uavx.tests.test_phase2f_1b2_short_hop import HopFake, calls_of
from uavx.tests.test_phase2f_1c0_safety import SafeFake, at_phase, safe  # noqa: F401  (fixture)
from uavx.tests.test_phase2f_multi_uav import fleet_fake, fleet_manifest  # noqa: F401  (fixtures)

SEARCH_YAML = "config/uavsim_1uav_search_sweep.yaml"
PADS = {i: {"spawn": {"enu": [-230.0 + 40.0 * i, -120.0, 0.195, 0, 0, 0.04]}} for i in range(10)}


def cfg_for(tmp_path, n=10, routes=True, r_safe=None, **sweep):
    c = load_mission_config(SEARCH_YAML)
    c.logging.output_dir = str(tmp_path / "metrics")
    c.perception.camera_pipeline_enabled = False
    c.mission.time_step_s = 0.01
    c.flight_backend.uavsim_vehicles = str(n)
    c.flight_backend.fleet_safety = dict(c.flight_backend.fleet_safety or {}, climb_timeout_wall_s=5.0)
    c.flight_backend.search_sweep.update({"extent": [-250.0, 150.0, -100.0, 100.0], "hold_sim_s": 1.0,
                                          "safety_tick_wall_s": 0.02, "recovery_confirm_wall_s": 0.3,
                                          "wait_timeout_wall_s": 5.0, "min_leg_timeout_wall_s": 5.0, **sweep})
    c.search.fleet_frame_routes = routes
    c.search.fleet_reservation_retry_wall_s = 0.01
    c.search.fleet_reservation_retries = 3
    if r_safe is not None:
        c.safety.min_separation_m = r_safe
    # Serial (one-descent-at-a-time) recovery of n pads alone costs well over the mission default
    # 1200 s once n gets into the 7-10 range; these fixtures exercise route validation, reservations
    # and gap revisits, not endurance budgeting (see test_p1_4_fleet_search_plan.py for that), so give
    # them enough configured endurance to be flyable under the honest serial-recovery budget.
    c.safety.battery.uav_max_flight_time_s = max(c.safety.battery.uav_max_flight_time_s, 400.0 * n)
    return c


def make(tmp_path, cfg, n=10):
    return SwarmOrchestrator(config=cfg, sim_mode="sitl", is_smoke_test=True, custom_log_dir=str(tmp_path / "run"),
                             uavsim_manifest=fleet_manifest(n=n, overrides=PADS))


def goto_xy(fake):
    return [tuple(round(v, 1) for v in gps_to_local_xy(c[1], c[2])) for c in calls_of(fake, "goto_location")]


def watch_separation(orch, monkeypatch):
    dists = []
    original = orch._separation_tick

    def tick(now):
        flying = [s for s in orch.telemetry_map.values() if s.armed or s.relative_altitude_m > .5]
        dists.extend(math.dist((a.local_x_m, a.local_y_m, a.relative_altitude_m),
                               (b.local_x_m, b.local_y_m, b.relative_altitude_m))
                     for i, a in enumerate(flying) for b in flying[i + 1:])
        original(now)
    monkeypatch.setattr(orch, "_separation_tick", tick)
    return dists


def test_ten_uav_search_flies_validated_routes_in_order_with_reservations(safe, tmp_path, monkeypatch):
    orch = make(tmp_path, cfg_for(tmp_path))
    dists = watch_separation(orch, monkeypatch)
    asyncio.run(orch.run(max_duration_s=600))
    res = orch.search_result
    assert orch._termination_reason == "SEARCH_COMPLETE", res.get("plan_problems")
    by = {f.uav_id: f for f in safe.instances}
    routes = orch.fleet_frame_routes["routes"]
    assert len(routes) == 10 and len({f.vehicle.sysid for f in safe.instances}) == 10
    for name, route in routes.items():
        # every lane point in route order, nothing else; the return leg is the recovery's job
        assert goto_xy(by[name]) == [tuple(round(v, 1) for v in p) for p in route[1:-1]]
        assert res["legs"][name]["outcome"] == "COMPLETE"
    total = sum(len(r) - 2 for r in routes.values())
    rs = res["reservations"]
    assert rs["granted"] == total and rs["released"] == total and rs["denied"] == 0
    assert dists and min(dists) >= orch.config.safety.min_separation_m
    order = [v.name for v in orch.horizontal_transition_plan.vehicles]
    assert orch.landing_scheduler.order == list(reversed(order))
    assert orch.safety_timeline["recovery_status"] == "CONFIRMED_LANDED_DISARMED"
    assert all(not f.state.armed for f in safe.instances)


def test_denied_reservation_holds_retries_then_recovers_the_fleet(safe, tmp_path, monkeypatch):
    orch = make(tmp_path, cfg_for(tmp_path))
    victim = sorted(orch.fleet_frame_routes["routes"])[3]
    original = airspace_reservation.AirspaceReservations.grant
    seen = {}

    def grant(self, name, route, traffic, **kw):
        seen[name] = seen.get(name, 0) + 1
        if name == victim and seen[name] >= 2:
            return False          # e.g. another vehicle drifted onto this segment
        return original(self, name, route, traffic, **kw)
    monkeypatch.setattr(airspace_reservation.AirspaceReservations, "grant", grant)
    asyncio.run(orch.run(max_duration_s=600))
    rs = orch.search_result["reservations"]
    assert orch._termination_reason == "SEARCH_AIRSPACE_DENIED"
    assert orch.search_result["legs"][victim]["outcome"] == "AIRSPACE_DENIED"
    assert rs["denied"] == 4 and [h["uav"] for h in rs["holds"]] == [victim]   # 1 try + 3 bounded retries
    fake = next(f for f in safe.instances if f.uav_id == victim)
    assert calls_of(fake, "hold") and len(calls_of(fake, "goto_location")) == 1   # never flew the denied segment
    order = [v.name for v in orch.horizontal_transition_plan.vehicles]
    assert orch.landing_scheduler.order == list(reversed(order))
    assert orch.safety_timeline["recovery_status"] == "CONFIRMED_LANDED_DISARMED"
    assert all(not f.state.armed for f in safe.instances)


class StubCoverage:
    def __init__(self, cells):
        self.cells = cells

    def uncovered_cells(self):
        return list(self.cells)

    def stats(self):
        return {"stub": True}


def test_frame_gap_revisits_are_route_validated_reserved_and_flown(safe, tmp_path):
    orch = make(tmp_path, cfg_for(tmp_path, revisit=1))
    lanes = orch.fleet_frame_routes["lanes"]
    name = sorted(lanes)[0]
    x = lanes[name][0][0][0]
    outside_x = min(a[0] for ls in lanes.values() for a, _ in ls) - 100.0     # in no vehicle's lane block
    orch.frame_coverage = StubCoverage([(x, 0.0), (outside_x, 0.0)])
    asyncio.run(orch.run(max_duration_s=600))
    rv = orch.search_result["frame_revisits"]
    assert orch._termination_reason == "SEARCH_COMPLETE"
    assert rv["status"] == "COMPLETE" and list(rv["cells"]) == [name] and rv["unassigned"] == 1
    fake = next(f for f in safe.instances if f.uav_id == name)
    cell = tuple(round(v, 1) for v in rv["cells"][name][0])
    assert goto_xy(fake)[-1] == cell
    rs = orch.search_result["reservations"]
    assert rs["granted"] == rs["released"] == sum(len(r) - 2 for r in orch.fleet_frame_routes["routes"].values()) + 1


def test_ten_uav_search_without_the_switch_stays_refused(safe, tmp_path):
    with pytest.raises(ValueError, match="fleet_frame_routes"):
        make(tmp_path, cfg_for(tmp_path, routes=False))


def test_two_uav_enforced_search_plans_and_rechecks_routes(safe, tmp_path):
    cfg = cfg_for(tmp_path, n=2, routes=False, r_safe=20.0, extent=[-250.0, 250.0, -250.0, 250.0])
    cfg.flight_backend.fleet_safety["enforce_min_separation"] = True
    orch = SwarmOrchestrator(config=cfg, sim_mode="sitl", is_smoke_test=True, custom_log_dir=str(tmp_path / "run"),
                             uavsim_manifest=fleet_manifest(n=2, overrides=COLUMN))
    assert orch.short_hop is None and len(orch.fleet_frame_routes["routes"]) == 2
    orch.drones = {v.name: object() for v in orch.fleet_identities}
    assert not [e for e in asyncio.run(orch._strict_prearm_failures()) if "enforce_min_separation" in e]

    routes = orch.fleet_frame_routes["routes"]
    first, second = list(routes)
    routes[second] = list(routes[first])
    assert any("enforce_min_separation: fleet frame routes" in e
               for e in asyncio.run(orch._strict_prearm_failures()))
    orch.fleet_frame_routes = None
    assert any("no validated fleet frame routes" in e for e in asyncio.run(orch._strict_prearm_failures()))
    orch.fleet_safety_cfg.prearm_enforce_min_separation = False
    assert not any("enforce_min_separation" in e for e in asyncio.run(orch._strict_prearm_failures()))
    assert orch.fleet_safety_cfg.enforce_min_separation is True


COLUMN = {i: {"spawn": {"enu": [0.0, 30.0 * i, 0.195, 0, 0, 0.04]}} for i in range(10)}   # pads at the GCS


def test_six_uav_search_with_central_pad_column_flies_separated_pad_bands(safe, tmp_path, monkeypatch):
    """Harness finding 2: six pads in a column INSIDE the area. Layered search breached R_SAFE; with the switch the
    six vehicles fly validated pad bands at one layer, every airborne pair >= R_SAFE, under the horizontal executor."""
    cfg = cfg_for(tmp_path, n=6, extent=[-250.0, 250.0, -250.0, 250.0])
    orch = SwarmOrchestrator(config=cfg, sim_mode="sitl", is_smoke_test=True, custom_log_dir=str(tmp_path / "run"),
                             uavsim_manifest=fleet_manifest(n=6, overrides=COLUMN))
    assert orch.horizontal_transition_plan is not None and orch.fleet_safety_cfg.enforce_min_separation
    dists = watch_separation(orch, monkeypatch)
    asyncio.run(orch.run(max_duration_s=3000))
    assert orch._termination_reason == "SEARCH_COMPLETE", orch.search_result.get("plan_problems")
    alts = {round(s.relative_altitude_m) for s in orch.telemetry_map.values()}
    assert dists and min(dists) >= orch.config.safety.min_separation_m
    assert len({p["altitude_m"] for p in orch.search_result["plans"].values()}) == 1   # one shared layer
    assert orch.safety_timeline["recovery_status"] == "CONFIRMED_LANDED_DISARMED" and alts == {0}


def test_switch_without_a_search_or_with_one_vehicle(safe, tmp_path):
    with pytest.raises(ValueError, match="at least two"):
        make(tmp_path, cfg_for(tmp_path, n=1), n=1)


def test_outside_pad_with_no_search_band_remains_in_validated_routes(safe, tmp_path):
    orch = SwarmOrchestrator(config=cfg_for(tmp_path, extent=[-250.0, 250.0, -250.0, 250.0]), sim_mode="sitl",
                             is_smoke_test=True, custom_log_dir=str(tmp_path / "r2"),
                             uavsim_manifest=fleet_manifest(n=10, overrides=COLUMN))
    fr = orch.fleet_frame_routes
    (idle,) = [name for name, lanes in fr["lanes"].items() if not lanes]
    assert fr["routes"][idle] == [(0.0, 270.0), (0.0, 270.0)]
    assert validate_interrupted_returns(fr["routes"], fr["min_separation_m"], fr["position_error_m"])


def test_configured_r_safe_changes_the_plan(safe, tmp_path):
    a = make(tmp_path, cfg_for(tmp_path, r_safe=20.0)).fleet_frame_routes
    b = make(tmp_path, cfg_for(tmp_path, r_safe=30.0)).fleet_frame_routes
    assert a["min_separation_m"] == 20.0 and b["min_separation_m"] == 30.0
    assert a["lanes"] != b["lanes"]           # strip buffers follow R_SAFE
    with pytest.raises(ValueError):
        make(tmp_path, cfg_for(tmp_path, r_safe=45.0))   # 40 m pads/strips cannot hold R_SAFE 45 + 2 x error


def test_gap_revisit_planner_refuses_a_cell_that_breaks_separation(caplog):
    routes = {"a": [(0, -20), (0, 0), (0, 100), (0, -20)], "b": [(40, -20), (40, 0), (40, 100), (40, -20)]}
    lanes = {"a": [((0, 0), (0, 100))], "b": [((40, 0), (40, 100))]}
    validate_interrupted_returns(routes, 20, 1)
    visits, unassigned = plan_gap_revisits(routes, lanes, [(1, 50), (20, 50)], 20, 1, merge_m=10, max_cells=4)
    assert visits == {"a": [(5.0, 55.0)], "b": []} and unassigned == [(25.0, 55.0)]
    visits, unassigned = plan_gap_revisits(routes, lanes, [(14, 50)], 30, 1, merge_m=30, max_cells=4)
    assert not any(visits.values()) and unassigned == [(15.0, 45.0)]
    assert "clearance" in caplog.text


def test_fleet_relay_plan_flies_only_validated_search_and_station_routes(safe, tmp_path):
    cfg = cfg_for(tmp_path, n=2, extent=[-150.0, 150.0, -100.0, 100.0], relays=1,
                  relay_comm_range_m=50, max_search_sim_s=100)
    cfg.gcs.local_x_m, cfg.gcs.local_y_m = -230.0, -200.0
    orch = make(tmp_path, cfg, n=2)
    fr = orch.fleet_frame_routes
    relay = fr['relay_plan']
    assert list(relay.relay_of) == [orch.fleet_identities[0].name]
    assert validate_interrupted_returns(fr['routes'], fr['min_separation_m'], fr['position_error_m'])
    asyncio.run(orch.run(max_duration_s=600))
    assert orch._termination_reason == 'SEARCH_COMPLETE', orch.search_result
    assert set(orch.search_result['plans']) == set(relay.searchers)
    assert set(orch.search_result['relay']['legs']) == set(relay.relay_of)
    by = {f.uav_id: f for f in safe.instances}
    for name, route in fr['routes'].items():
        assert goto_xy(by[name]) == [tuple(round(v, 1) for v in p) for p in route[1:-1]]
    assert orch.safety_timeline['recovery_status'] == 'CONFIRMED_LANDED_DISARMED'


def test_fleet_relay_crossing_is_rejected_before_launch(safe, tmp_path, caplog):
    cfg = cfg_for(tmp_path, n=3, extent=[-150.0, 150.0, -100.0, 100.0], relays=1,
                  relay_comm_range_m=100, max_search_sim_s=100)
    cfg.safety.predictive_checks_mode = 'warn'
    cfg.gcs.local_x_m, cfg.gcs.local_y_m = -230.0, -120.0
    with caplog.at_level('WARNING'):
        orch = make(tmp_path, cfg, n=3)
    assert orch.fleet_frame_routes
    assert any('predict' in record.message.lower() for record in caplog.records)
    assert not safe.instances


def test_relay_corridor_reassigns_safe_segments_and_checks_returns(safe, tmp_path):
    cfg = cfg_for(tmp_path, n=6, extent=[-250.0, 250.0, -250.0, 250.0],
                  relays=1, relay_comm_range_m=100, max_search_sim_s=100)
    cfg.gcs.local_x_m, cfg.gcs.local_y_m = -365.0, 0.0
    pads = {i: {"spawn": {"enu": [0.0, 30.0 * i, 0.195, 0, 0, 0.04]}} for i in range(6)}
    orch = SwarmOrchestrator(config=cfg, sim_mode="sitl", is_smoke_test=True,
                             custom_log_dir=str(tmp_path / "corridor"),
                             uavsim_manifest=fleet_manifest(n=6, overrides=pads))
    fr = orch.fleet_frame_routes
    relay = next(iter(fr['relay_plan'].relay_of))
    assert fr['unflown_lanes'][relay]
    assert not fr['lanes'][relay]
    assert any(a[1] < 0 and b[1] < 0 for name, lanes in fr['lanes'].items()
               if name != relay for a, b in lanes)
    assert validate_interrupted_returns(fr['routes'], fr['min_separation_m'], fr['position_error_m'])
    assert not safe.instances


def test_history_reorder_failure_keeps_valid_routes(safe, tmp_path, monkeypatch):
    from uavx.coverage_history import CoverageHistory
    import uavx.flight.fleet_search_plan as fleet_plan

    extent = [-250.0, 250.0, -250.0, 250.0]
    cfg = cfg_for(tmp_path, n=6, extent=extent, relays=1,
                  relay_comm_range_m=100, max_search_sim_s=100)
    cfg.gcs.local_x_m, cfg.gcs.local_y_m = -365.0, 0.0
    pads = {i: {"spawn": {"enu": [0.0, 30.0 * i, 0.195, 0, 0, 0.04]}} for i in range(6)}
    orch = SwarmOrchestrator(config=cfg, sim_mode="sitl", is_smoke_test=True,
                             custom_log_dir=str(tmp_path / "history"),
                             uavsim_manifest=fleet_manifest(n=6, overrides=pads))
    orch.coverage_history_input = CoverageHistory(tuple(extent), 25.0).to_dict()

    def fail_reorder(*args, **kwargs):
        raise ValueError("routes violate separation 22 m")

    monkeypatch.setattr(fleet_plan, "order_routes_by_history", fail_reorder)
    fr = orch._plan_fleet_frame_routes(cfg, cfg.flight_backend)
    assert validate_interrupted_returns(fr['routes'], fr['min_separation_m'], fr['position_error_m'])


# ------------------------------------------------------------------- P1.? runtime endurance deadline / on-station


def test_relay_not_confirmed_on_station_fails_closed_before_any_search_leg(safe, tmp_path):
    """A relay that never reaches its station (frozen: every goto times out) must stop the fleet-frame-route
    search before any searcher flies a lane, not degrade and continue (that degraded path is the LEGACY,
    non-fleet-frame relay executor's tested behaviour, unchanged; see test_phase2h_1b_relay_mission.py)."""
    cfg = cfg_for(tmp_path, n=2, extent=[-150.0, 150.0, -100.0, 100.0], relays=1, relay_comm_range_m=50,
                  max_search_sim_s=100, min_leg_timeout_wall_s=0.3, leg_timeout_rtf_floor=1000.0)
    cfg.gcs.local_x_m, cfg.gcs.local_y_m = -230.0, -200.0
    orch = make(tmp_path, cfg, n=2)
    fr = orch.fleet_frame_routes
    relay_name = next(iter(fr['relay_plan'].relay_of))
    searcher_name = next(n for n in fr['routes'] if n != relay_name)
    relay_sysid = next(v.sysid for v in orch.fleet_identities if v.name == relay_name)
    HopFake.frozen_sysids = {relay_sysid}
    asyncio.run(orch.run(max_duration_s=600))
    assert orch._termination_reason == "RELAY_NOT_ON_STATION"
    by = {f.uav_id: f for f in safe.instances}
    assert not calls_of(by[searcher_name], "goto_location")   # the searcher never started a lane
    assert orch.safety_timeline["recovery_status"] == "CONFIRMED_LANDED_DISARMED"


def test_relay_drifting_off_an_already_confirmed_station_fails_closed(safe, tmp_path):
    """Once a relay is confirmed on station, drifting off it (not merely logged) ends mission progression;
    staggered recovery still runs and still confirms landed/disarmed."""
    cfg = cfg_for(tmp_path, n=2, extent=[-150.0, 150.0, -100.0, 100.0], relays=1, relay_comm_range_m=50,
                  max_search_sim_s=100)
    cfg.gcs.local_x_m, cfg.gcs.local_y_m = -230.0, -200.0
    orch = make(tmp_path, cfg, n=2)
    fr = orch.fleet_frame_routes
    relay_name = next(iter(fr['relay_plan'].relay_of))

    def drift(o):
        st = o.drones[relay_name].state
        st.local_x_m += 1000.0    # far outside station_tolerance_m (default 10 m)

    at_phase(orch, "SEARCH", drift, when=lambda: orch.search_result.get("relay", {}).get("legs", {})
             .get(relay_name, {}).get("on_station_sim_s") is not None)
    asyncio.run(orch.run(max_duration_s=600))
    assert orch._termination_reason == "RELAY_OFF_STATION"
    assert orch.safety_timeline["recovery_status"] == "CONFIRMED_LANDED_DISARMED"


def test_live_endurance_deadline_ends_search_before_the_nominal_sweep_budget(safe, tmp_path, monkeypatch):
    """The pre-flight endurance estimate is nominal; the live deadline (real elapsed sim time, same `launch`,
    `queue_s` and `reserve_s` the pre-flight check trusted) must independently end a vehicle's search once it
    is due, well before the (deliberately huge) nominal sweep budget would ever stop it."""
    import uavx.flight.fleet_search_plan as fsp
    cfg = cfg_for(tmp_path, max_search_sim_s=1e6)
    orch = make(tmp_path, cfg)
    real_breakdown = fsp.endurance_breakdown

    def due_at_once(routes, order, **kw):
        b = real_breakdown(routes, order, **kw)
        return {**b, "launch": {n: 0.0 for n in order}, "queue_s": {n: kw["endurance_s"] for n in order},
                "reserve_s": 0.0}

    monkeypatch.setattr(fsp, "endurance_breakdown", due_at_once)
    asyncio.run(orch.run(max_duration_s=600))
    res = orch.search_result
    assert any(leg["outcome"] == "ENDURANCE_DEADLINE" for leg in res["legs"].values())
    assert orch.safety_timeline["recovery_status"] == "CONFIRMED_LANDED_DISARMED"
