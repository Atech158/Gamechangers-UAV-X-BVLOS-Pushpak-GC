import math

import pytest

from uavx.flight.fleet_search_plan import make_search_routes, validate_routes, validate_interrupted_returns
from uavx.tests.test_p1_4_frame_coverage import coverage, frame, pose


def test_ten_blocks_cover_area_and_are_separated():
    pads = {str(i): (50 + 100*i, 0) for i in range(10)}
    lanes, routes = make_search_routes((0, 1000, 0, 100), pads, 50,
                                      math.pi/2, math.pi/2, .2, 20, 1)
    xs = sorted(lane[0][0] for block in lanes.values() for lane in block)
    assert len(lanes) == 10
    assert xs[0] <= 50 and 1000 - xs[-1] <= 50
    assert max(b-a for a, b in zip(xs, xs[1:])) <= 100
    assert validate_routes(routes, 20, 1)


def test_crossing_routes_and_configured_separation_are_enforced():
    with pytest.raises(ValueError, match='separation'):
        validate_routes({'a': [(0, 0), (10, 10)], 'b': [(0, 10), (10, 0)]}, 1, 0)
    routes = {'a': [(0, 0), (0, 10)], 'b': [(25, 0), (25, 10)]}
    assert validate_routes(routes, 20, 1)
    with pytest.raises(ValueError, match='separation'):
        validate_routes(routes, 30, 1)


def test_interrupted_return_envelope_rejects_hidden_crossing():
    routes = {'a': [(0, 0), (0, 10), (10, 10), (10, 0), (0, 0)],
              'b': [(5, 6), (5, 7)]}
    # The planned return clears b, while an interrupted return does not.
    assert validate_routes(routes, 1, 0)
    with pytest.raises(ValueError, match='interrupted returns'):
        validate_interrupted_returns(routes, 1, 0)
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
