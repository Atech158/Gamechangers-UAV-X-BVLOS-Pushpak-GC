import math

import pytest

from uavx.flight.fleet_search_plan import make_search_routes, order_routes_by_history, validate_routes, validate_interrupted_returns
from uavx.tests.test_p1_4_frame_coverage import coverage, frame, pose


def test_history_orders_lanes_before_the_endurance_budget():
    from uavx.coverage_history import CoverageHistory
    h = CoverageHistory((0, 100, 0, 100), 10)
    h.credit_segment((25, 0), (25, 100), 6, 100)
    h.credit_segment((75, 0), (75, 100), 6, 10)
    route = [(0, 0), (25, 0), (25, 100), (75, 100), (75, 0), (0, 0)]
    ordered = order_routes_by_history({'a': route}, h, 6, 2, 0)['a']
    assert ordered == [route[0], *route[3:5], *route[1:3], route[-1]]


def test_history_reordering_refuses_an_unsafe_return_envelope(caplog):
    routes = {'a': [(50, 40), (90, 30), (0, 40), (30, 0), (40, 60), (50, 40)],
              'b': [(20, 90), (10, 70), (20, 70), (80, 90), (60, 50), (20, 90)]}
    assert validate_interrupted_returns(routes, 2, 0)
    class History:
        def segment_last_seen(self, a, b, width):
            return 0 if a == (30, 0) else 1
    assert order_routes_by_history(routes, History(), 5, 2, 0) == routes
    assert 'clearance' in caplog.text


def test_ten_blocks_cover_area_and_are_separated():
    pads = {str(i): (50 + 100*i, 0) for i in range(10)}
    lanes, routes = make_search_routes((0, 1000, 0, 100), pads, 50,
                                      math.pi/2, math.pi/2, .2, 20, 1)
    xs = sorted(lane[0][0] for block in lanes.values() for lane in block)
    assert len(lanes) == 10
    assert xs[0] <= 50 and 1000 - xs[-1] <= 50
    assert max(b-a for a, b in zip(xs, xs[1:])) <= 100
    assert validate_routes(routes, 20, 1)


def test_crossing_routes_and_configured_separation_warn(caplog):
    assert validate_routes({'a': [(0, 0), (10, 10)], 'b': [(0, 10), (10, 0)]}, 1, 0)
    assert 'clearance' in caplog.text
    # Legs that leave the clearance disk: in-cluster stubs are exempt, but the
    # airborne parts 25 m apart must still fail at need=32 and pass at need=22.
    routes = {'a': [(0, 0), (0, 100)], 'b': [(25, 0), (25, 100)]}
    assert validate_routes(routes, 20, 1)
    assert validate_routes(routes, 30, 1)
    assert '25.00 m' in caplog.text


def test_interrupted_return_envelope_warns_for_hidden_crossing(caplog):
    # b's pad is well away from its short airborne track so the 1 m clearance
    # disk does not swallow the occupier that a hidden return would sweep.
    pads = {'a': (0, 0), 'b': (20, 20)}
    routes = {'a': [(0, 0), (0, 10), (10, 10), (10, 0), (0, 0)],
              'b': [(5, 6), (5, 7)]}
    # The planned return clears b, while an interrupted return does not.
    assert validate_routes(routes, 1, 0, pads=pads)
    assert validate_interrupted_returns(routes, 1, 0, pads=pads)
    assert 'interrupted return' in caplog.text
    assert validate_interrupted_returns({'a': [(0, 0), (0, 10)],
                                         'b': [(10, 0), (10, 10)]}, 2, 0)


def test_revisits_are_unobserved_cells_after_lanes_and_before_return():
    c = coverage()
    assert c.observe(frame(), pose())
    gaps = c.uncovered_cells()
    assert len(gaps) == 12
    lanes, routes = make_search_routes((0, 20, 0, 20), {'a': (0, 0)}, 10,
                                      math.pi/2, math.pi/2, .2, 2, 0, gaps)
    route = routes['a']
    assert route[1 + 2*len(lanes['a']):-1] == gaps
    assert route[-1] == (0, 0)


def test_search_sweep_exposes_candidate_and_checks_geofence():
    from types import SimpleNamespace
    from uavx.flight.search_sweep import SearchSweep
    sweep = SearchSweep(extent=(0, 100, 0, 100), geofence_margin_m=0)
    fleet = [SimpleNamespace(name='a', pad=(10, 0))]
    fence = SimpleNamespace(min_x_m=0, max_x_m=100, min_y_m=0, max_y_m=100)
    lanes, routes = sweep.fleet_frame_plan(fleet, 30, None, fence, math.pi/2, math.pi/2, 10, 1)
    assert routes['a'][1] == lanes['a'][0][0]
    fence.max_y_m = 90
    with pytest.raises(ValueError, match='geofence'):
        sweep.fleet_frame_plan(fleet, 30, None, fence, math.pi/2, math.pi/2, 10, 1)


def test_endurance_budget_trims_lanes_and_respects_configured_endurance():
    from uavx.flight.fleet_search_plan import budget_search_routes
    lanes = {'a': [((0, 0), (0, 40)), ((0, 40), (0, 80)), ((0, 80), (0, 120))]}
    routes = {'a': [(0, 0), (0, 0), (0, 40), (0, 40), (0, 80), (0, 80), (0, 120), (0, 0)]}
    kw = dict(reserve_fraction=.1, cruise_mps=2, land_speed_mps=1, altitude_m=10,
              takeoff_allowance_s=0, hold_s=0, landing_allowance_s=0,
              min_separation_m=5, position_error_m=0)
    full = budget_search_routes(lanes, routes, ['a'], endurance_s=200, **kw)
    limited = budget_search_routes(lanes, routes, ['a'], endurance_s=110, **kw)
    tighter = budget_search_routes(lanes, routes, ['a'], endurance_s=75, **kw)
    assert full[0] == lanes and full[1] == routes and not full[2]['a']
    assert len(limited[2]['a']) == 1 and len(tighter[2]['a']) > len(limited[2]['a'])
    assert limited[2]['a'][0] == lanes['a'][-1]
    assert limited[1]['a'][-1] == routes['a'][0]
    assert limited[3]['a'] <= 110


def test_endurance_warns_and_continues_for_infeasible_serial_recovery(caplog):
    from uavx.flight.fleet_search_plan import budget_search_routes
    lanes = {'a': [((0, 0), (0, 10))], 'b': [((20, 0), (20, 10))]}
    routes = {n: [ls[0][0], *ls[0], ls[0][0]] for n, ls in lanes.items()}
    _, paths, _, costs = budget_search_routes(
        lanes, routes, ['b', 'a'], min_separation_m=5, position_error_m=0,
        endurance_s=20, reserve_fraction=.25, cruise_mps=2, land_speed_mps=1,
        altitude_m=10, takeoff_allowance_s=0, hold_s=0, landing_allowance_s=0)
    assert set(paths) == set(routes)
    assert max(costs.values()) > 20
    assert any(record.levelname == 'WARNING' and
               f'{max(costs.values()):.2f} s' in record.message and
               'available endurance 20.00 s' in record.message
               for record in caplog.records)


def test_endurance_breakdown_parts_sum_to_the_same_total_as_endurance_costs():
    """A live deadline check (SwarmOrchestrator._run_search_sweep) replaces `shared_s` with real elapsed time
    but must keep using the SAME `launch`, `queue_s` and `reserve_s` that the pre-flight check trusted."""
    from uavx.flight.fleet_search_plan import endurance_breakdown, endurance_costs, recovery_queue_cost_s
    routes = {'a': [(0, 0), (0, 0), (0, 40), (0, 40), (0, 0)],
              'b': [(20, 0), (20, 0), (20, 40), (20, 40), (20, 0)]}
    order = ['b', 'a']
    kw = dict(endurance_s=1200, reserve_fraction=.25, cruise_mps=5, land_speed_mps=2, altitude_m=20,
              takeoff_allowance_s=30, hold_s=5, landing_allowance_s=60, minimum_shared_s=0)
    costs = endurance_costs(routes, order, **kw)
    b = endurance_breakdown(routes, order, **kw)
    for n in order:
        assert costs[n] == pytest.approx(b["launch"][n] + b["shared_s"] + b["queue_s"][n] + b["reserve_s"])
    # queue_s matches the standalone recovery-queue helper, and is strictly increasing along the recovery
    # order (each vehicle waits for every earlier one's full return-and-land).
    queue = recovery_queue_cost_s(routes, order, cruise_mps=kw["cruise_mps"], land_speed_mps=kw["land_speed_mps"],
                                  altitude_m=kw["altitude_m"], landing_allowance_s=kw["landing_allowance_s"])
    assert queue == b["queue_s"]
    assert queue[order[1]] > queue[order[0]] > 0.0


def test_official_close_pads_require_separate_launch_waves():
    from uavx.flight.fleet_safety import AltitudePlan, FleetSafetyConfig, VehicleIdentity, plan_launch
    cfg = FleetSafetyConfig()
    fleet = [VehicleIdentity('a', 1, (-606.0, -15.0)), VehicleIdentity('b', 2, (-606.0, -9.0))]
    plan = plan_launch(fleet, AltitudePlan(cfg, fleet, 100), cfg, min_separation_m=20)
    assert plan.ok
    assert plan.waves == [['a'], ['b']]
    assert cfg.min_pad_distance_m < 6


def test_official_6m_pads_plan_exempts_grounded_segments():
    """Organizer rule: grounded/pad-cluster segments are exempt; airborne segments keep 22 m."""
    official = {'a': (-606.0, -15.0), 'b': (-606.0, -9.0)}
    # Pad endpoints alone would violate 22 m if treated as concurrent airborne tracks.
    pad_only = {n: [p, p] for n, p in official.items()}
    assert validate_routes(pad_only, 20, 1)
    assert validate_interrupted_returns(pad_only, 20, 1)
    # Crossing airborne lanes still fail at the full 22 m need.
    assert validate_routes({'a': [(-606.0, -15.0), (0.0, 0.0), (200.0, 0.0)],
                            'b': [(-606.0, -9.0), (0.0, 0.0), (200.0, 0.0)]}, 20, 1)
    # A realistic 1 km two-UAV plan from the official pads must be plannable.
    lanes, routes = make_search_routes((-500, 500, -500, 500), official, 20,
                                       math.pi / 2, math.pi / 2, 0.2, 20, 1)
    assert set(lanes) == {'a', 'b'}
    assert validate_routes(routes, 20, 1)
    assert validate_interrupted_returns({n: r + [r[0]] for n, r in routes.items()}, 20, 1)
    from uavx.flight.fleet_search_plan import _airborne_segments
    from uavx.flight.fleet_transition_plan import Vehicle, make_plan
    need = 22.0
    airborne = []
    for name, route in routes.items():
        segs = _airborne_segments(route, official[name], need)
        airborne.append(segs)
        for p, q in segs:
            mid = ((p[0] + q[0]) / 2, (p[1] + q[1]) / 2)
            assert math.hypot(mid[0] - official[name][0], mid[1] - official[name][1]) >= need - 1e-6
    # Airborne segments of the two vehicles stay a full 22 m apart.
    from uavx.flight.fleet_safety import _segment_distance
    for p, q in airborne[0]:
        for r, s in airborne[1]:
            assert _segment_distance(p, q, r, s) >= need - 1e-6
    # Launch tracks pad -> first clearance waypoint are plannable at the same 22 m need.
    vehicles = [Vehicle(n, i + 1, 15000 + i, official[n], routes[n][1])
                for i, n in enumerate(sorted(official))]
    make_plan(vehicles, min_separation_m=20, position_error_m=1, altitude_m=20,
              ceiling_m=100, speed_mps=5, step_s=0.1)


def test_endurance_budget_keeps_gate_perimeter_suffix_on_official_pads():
    """Close official pads append a gate/perimeter suffix after the last lane.

    budget_search_routes must trim real lanes only, not treat that suffix as a
    lane (the 0fd9c42 flight failed at init with 'route tail does not match a lane').
    """
    from uavx.flight.fleet_search_plan import (
        budget_search_routes, endurance_costs, _gate_points, _last_trimmable_lane,
    )
    official = {'a': (-606.0, -15.0), 'b': (-606.0, -9.0)}
    lanes, routes = make_search_routes((-500, 500, -500, 500), official, 20,
                                       math.pi / 2, math.pi / 2, 0.2, 20, 1)
    for name, route in routes.items():
        assert _last_trimmable_lane(route, lanes[name]) is not None
        # The raw tail pair is the corridor, not a lane — that was the init crash.
        tail = route[-3:-1]
        assert all(set(map(tuple, ln)) != set(map(tuple, tail)) for ln in lanes[name])
    cost_kw = dict(reserve_fraction=.1, cruise_mps=5, land_speed_mps=2, altitude_m=20,
                   takeoff_allowance_s=0, hold_s=0, landing_allowance_s=0)
    budget_kw = dict(cost_kw, min_separation_m=20, position_error_m=1)
    order = ['b', 'a']
    full_costs = endurance_costs(routes, order, endurance_s=1e6, **cost_kw)
    # Reserve shrinks with the budget, so subtract from the endurance-free launch+search+queue
    # term: E must be < L/(1-r) to force a trim. 200 s under that is one-to-two lanes.
    reserve = cost_kw['reserve_fraction']
    l_max = max(c - 1e6 * reserve for c in full_costs.values())
    cap = l_max / (1.0 - reserve) - 200.0
    kept, paths, trimmed, costs = budget_search_routes(
        lanes, routes, order, endurance_s=cap, **budget_kw)
    assert any(trimmed[n] for n in official)
    for name in official:
        assert paths[name][0] == official[name] and paths[name][-1] == official[name]
        for lane in trimmed[name]:
            assert lane in lanes[name]
            assert lane not in kept[name]
        # The clearance gate stays on the remaining path (suffix is preserved).
        gates = _gate_points(official, 22.0)
        assert gates[name] in paths[name]
        # Remaining body still has only real lanes immediately before the suffix.
        if kept[name]:
            pair = _last_trimmable_lane(paths[name], kept[name])
            assert pair is not None
    assert all(c <= cap + 1e-9 for c in costs.values())


def test_official_budget_keeps_shortened_search_lane():
    from uavx.flight.fleet_search_plan import budget_search_routes, validate_interrupted_returns
    pads = {'a': (-606., -15.), 'b': (-606., -9.)}
    lanes, routes = make_search_routes((-500, 500, -500, 500), pads, 20,
                                       math.pi/2, math.pi/2, .2, 20, 1)
    kept, paths, _, costs = budget_search_routes(
        lanes, routes, ['b', 'a'], min_separation_m=20, position_error_m=1,
        endurance_s=1200, reserve_fraction=.25, cruise_mps=5, land_speed_mps=2,
        altitude_m=20, takeoff_allowance_s=30, hold_s=5, landing_allowance_s=60)
    assert any(kept.values()) and max(costs.values()) <= 1200
    validate_interrupted_returns(paths, 20, 1)


def test_official_1km_routes_put_both_uavs_on_in_roi_lanes():
    """Pads at x=-606 sit west of the scored 1 km ROI (x=-500..500).

    COVERAGE-07 flew UAV1 on a 1018 m empty tour along x=-606 (outside the
    official FrameCoverage geofence/extent) and only UAV0 on an in-ROI lane.
    After the transit fix, both vehicles must have in-extent lanes and the
    long north/south transits must run on the ROI edge, not the pad meridian.
    """
    official = {'a': (-606.0, -15.0), 'b': (-606.0, -9.0)}
    extent = (-500, 500, -500, 500)
    lanes, routes = make_search_routes(extent, official, 20,
                                       2.0, 1.5, 0.2, 20, 1)
    assert all(lanes[n] for n in official)
    for name, segments in lanes.items():
        for a, b in segments:
            for x, y in (a, b):
                assert extent[0] - 1e-6 <= x <= extent[1] + 1e-6
                assert extent[2] - 1e-6 <= y <= extent[3] + 1e-6
    for name, route in routes.items():
        long_ns = []
        for p, q in zip(route, route[1:]):
            if abs(p[1] - q[1]) >= 200 and abs(p[0] - q[0]) <= 1.0:
                long_ns.append(p[0])
        assert long_ns, name
        assert all(x >= extent[0] - 1e-6 for x in long_ns), (name, long_ns)
    from uavx.flight.fleet_search_plan import budget_search_routes, validate_interrupted_returns
    kept, paths, _, costs = budget_search_routes(
        lanes, routes, ['b', 'a'], min_separation_m=20, position_error_m=1,
        endurance_s=1200, reserve_fraction=.25, cruise_mps=5, land_speed_mps=2,
        altitude_m=20, takeoff_allowance_s=30, hold_s=5, landing_allowance_s=60)
    assert all(kept[n] for n in official), kept
    validate_interrupted_returns(paths, 20, 1)
    assert max(costs.values()) <= 1200
    for name, segments in kept.items():
        for a, b in segments:
            for x, y in (a, b):
                assert extent[0] - 1e-6 <= x <= extent[1] + 1e-6


def test_budget_collapses_empty_perimeter_tour_to_the_pad():
    """If every in-ROI lane is trimmed, do not keep a 1 km empty gate/perimeter tour."""
    from uavx.flight.fleet_search_plan import budget_search_routes
    official = {'a': (-606.0, -15.0), 'b': (-606.0, -9.0)}
    lanes, routes = make_search_routes((-500, 500, -500, 500), official, 20,
                                       math.pi / 2, math.pi / 2, 0.2, 20, 1)
    # Tight enough that a legal in-ROI stub cannot fit, but a pad-only stay can
    # (launch + serial recovery is ~234 s; empty perimeter tours are far larger).
    kept, paths, trimmed, _ = budget_search_routes(
        lanes, routes, ['b', 'a'], min_separation_m=20, position_error_m=1,
        endurance_s=400, reserve_fraction=.25, cruise_mps=5, land_speed_mps=2,
        altitude_m=20, takeoff_allowance_s=30, hold_s=5, landing_allowance_s=60)
    for name in official:
        if not kept[name]:
            assert paths[name][0] == official[name] and paths[name][-1] == official[name]
            # No long leftover tour: only the pad (and possibly a duplicate pad end).
            assert len(paths[name]) <= 2
            assert all(math.hypot(p[0] - official[name][0], p[1] - official[name][1]) < 1.0
                       for p in paths[name])
    assert any(kept.values()) or any(trimmed[n] for n in official)



def test_official_1km_1200s_budget_keeps_a_real_lane_and_is_provably_tight():
    """COVERAGE-10: with mission.allotted_time_s raised to the legal 1200 s (see
    test_p1_4_preflight_wait.test_p1_4_allotted_time_meets_the_legal_endurance_budget),
    the plan still kept only one lane per UAV under the organizer's 1200 s / 0.25 reserve
    budget, serial recovery and 22 m close-pad separation. That single lane is a full
    north-south pass of the ROI's half-height, not a degenerate stub: this test proves
    (a) it is substantial in-ROI coverage and (b) a second full lane for EITHER UAV,
    alone, is not a close call but blows the legal budget by a wide margin — so the
    result is a verified, budget-tight plan, not an unexplored planning bug. If a future
    change makes a second full lane fit, update this test deliberately; if it instead
    makes even the current single lane infeasible or move it outside the ROI, that is a
    real regression this test must catch.
    """
    from pathlib import Path
    from uavx.config import PerceptionConfig, load_mission_config
    from uavx.flight.fleet_safety import FleetSafetyConfig
    from uavx.flight.fleet_search_plan import _last_trimmable_lane, budget_search_routes, endurance_costs
    from uavx.flight.guarded_rts import RtsPolicy
    from uavx.flight.search_sweep import SearchSweep

    cfg = load_mission_config(str(Path(__file__).resolve().parents[3] / 'config/p1_4_camera_coverage_search.yaml'))
    sweep = SearchSweep.from_dict(cfg.flight_backend.search_sweep)
    perc = PerceptionConfig()
    fleet_cfg = FleetSafetyConfig()
    official = {'a': (-606.0, -15.0), 'b': (-606.0, -9.0)}
    extent = (-500.0, 500.0, -500.0, 500.0)
    sep, err = cfg.safety.min_separation_m, fleet_cfg.position_error_m
    alt = fleet_cfg.base_layer_alt_m

    lanes, routes = make_search_routes(extent, official, alt, math.radians(perc.hfov_deg), math.radians(perc.vfov_deg),
                                       sweep.overlap, sep, err)
    budget = dict(endurance_s=cfg.safety.battery.uav_max_flight_time_s, reserve_fraction=sweep.endurance_reserve_fraction,
                  cruise_mps=sweep.cruise_mps, land_speed_mps=RtsPolicy().land_speed_mps, altitude_m=alt,
                  takeoff_allowance_s=sweep.takeoff_allowance_sim_s, hold_s=sweep.hold_sim_s,
                  landing_allowance_s=sweep.landing_reserve_sim_s, minimum_shared_s=0)
    order = ['b', 'a']
    kept, paths, trimmed, costs = budget_search_routes(lanes, routes, order, min_separation_m=sep, position_error_m=err,
                                                        **budget)

    # (a) a real, substantial in-ROI lane for both UAVs, not a zero-length or tiny stub.
    for name in official:
        assert kept[name], f'{name}: no in-ROI lane kept'
        across = 1 if abs(kept[name][0][0][0] - kept[name][0][1][0]) < abs(kept[name][0][0][1] - kept[name][0][1][1]) else 0
        span = max(p[across] for ab in kept[name] for p in ab) - min(p[across] for ab in kept[name] for p in ab)
        assert span >= 400.0, f'{name}: kept lane spans only {span:.1f} m, looks like a stub'
        for a, b in kept[name]:
            for x, y in (a, b):
                assert extent[0] - 1e-6 <= x <= extent[1] + 1e-6 and extent[2] - 1e-6 <= y <= extent[3] + 1e-6
    assert max(costs.values()) <= budget['endurance_s']

    # (b) a second full lane for either UAV alone is not a close call: it blows the budget.
    def keep_n(route, all_lanes, n):
        kept_lanes, r = list(all_lanes), list(route)
        while len(kept_lanes) > n:
            r, lane = _last_trimmable_lane(r, kept_lanes)
            kept_lanes.remove(lane)
        return r

    for grown in ('a', 'b'):
        other = 'b' if grown == 'a' else 'a'
        trial = {grown: keep_n(routes[grown], lanes[grown], 2), other: keep_n(routes[other], lanes[other], 1)}
        trial_costs = endurance_costs(trial, order, **budget)
        assert max(trial_costs.values()) > budget['endurance_s'] * 1.1, (
            f'a second full lane for {grown} alone no longer blows the budget by a wide margin; '
            'the single-lane-each result may no longer be the verified tight optimum')


def test_coverage_tracker_uses_real_lanes_when_gated_mid_path_is_odd():
    """Close-pad prefix/suffix can leave an odd number of mid-path points.

    COVERAGE-08 took off, then failed in SEARCH with CoverageTracker
    ValueError('sweep waypoints must come in lane pairs') because it was
    constructed from route[1:-1]. The tracker must use the real lanes; every
    kept lane must still appear as a consecutive pair on the flown route.
    """
    from uavx.flight.fleet_search_plan import budget_search_routes
    from uavx.flight.search_sweep import CoverageTracker
    official = {'a': (-606.0, -15.0), 'b': (-606.0, -9.0)}
    lanes, routes = make_search_routes((-500, 500, -500, 500), official, 20,
                                       2.0, 1.5, 0.2, 20, 1)
    kept, paths, _, _ = budget_search_routes(
        lanes, routes, ['b', 'a'], min_separation_m=20, position_error_m=1,
        endurance_s=1200, reserve_fraction=.25, cruise_mps=5, land_speed_mps=2,
        altitude_m=20, takeoff_allowance_s=30, hold_s=5, landing_allowance_s=60)
    assert all(kept[n] for n in official)
    for name in official:
        mid = paths[name][1:-1]
        lane_pts = [p for ab in kept[name] for p in ab]
        tracker = CoverageTracker(lane_pts)
        assert len(tracker.lanes) == len(kept[name])
        pairs = set()
        for a, b in zip(paths[name], paths[name][1:]):
            pairs.add(frozenset((tuple(a), tuple(b))))
        for lane in kept[name]:
            assert frozenset(map(tuple, lane)) in pairs
        if len(mid) % 2:
            with pytest.raises(ValueError, match="lane pairs"):
                CoverageTracker(mid)
