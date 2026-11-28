"""Pure staged geometry checks; these do not enable the executor."""
import json
import math
from pathlib import Path

import pytest
import yaml
from types import SimpleNamespace

from uavx.flight.fleet_safety import VehicleIdentity, FleetSafetyConfig
from uavx.flight.staged_departure import StoppingBudget
from uavx.flight.staged_geometry import generate_staged_holding, validate_staged_geometry

MANIFEST = Path.home() / 'grokbot_runs/oa_inputs/webots_v1_n10_manifest.json'


def real_fleet():
    if not MANIFEST.exists():
        pytest.skip('external real manifest unavailable')
    data = json.loads(MANIFEST.read_text())
    return [VehicleIdentity(v['name'], v['sysid'], tuple(v['spawn']['enu'][:2])) for v in data['vehicles']]


def test_configured_layout_measured_margin_and_official_fence():
    """config/first_autonomous_10uav.yaml no longer hardcodes fleet_safety.holding_points (fanout_params/1km
    task): the old literal list was tuned for neither this 500x500 OA-MEAS-BRAKE-03 manifest nor the 1 km
    world, so the preflight now derives the holding fan at runtime via generate_staged_holding. This test
    does the same, against the same measured margin and official fence as before; required_m is unaffected
    by where the holding points actually sit (it only depends on r_safe/position_error/stopping_margin_m)."""
    fleet = real_fleet()
    data = yaml.safe_load(Path('config/first_autonomous_10uav.yaml').read_text())
    cfg = FleetSafetyConfig.from_dict(data['flight_backend']['fleet_safety'])
    budget = StoppingBudget(cfg.a_min_mps2, cfg.processing_delay_s, cfg.command_response_latency_s,
                            cfg.position_uncertainty_m, cfg.tracking_error_m)
    margin = budget.distance(4.8, cfg.telemetry_age_max_s) + cfg.hold_drift_m + cfg.position_uncertainty_m + cfg.tracking_error_m
    fence = SimpleNamespace(min_x_m=-385, max_x_m=270, min_y_m=-270, max_y_m=270)
    holding = generate_staged_holding(fleet, {v.name: 20 for v in fleet}, fence, 20,
                                      cfg.position_error_m, margin)
    result = validate_staged_geometry(fleet, {v.name: 20 for v in fleet}, holding, 20,
                                      cfg.position_error_m, stopping_margin_m=margin, fence=fence,
                                      hold_fence_margin_m=cfg.hold_drift_m + cfg.position_error_m + cfg.position_uncertainty_m)
    assert len(fleet) == len(holding) == 10
    assert result.required_m == pytest.approx(38.396, abs=0.001)
    assert not result.problems
    assert min(result.minima.values()) >= result.required_m


@pytest.mark.parametrize('y,margin', [(270, 0), (270, 5.630234), (264.369766, 5.630234), (-270, 0)])
def test_hold_on_fence_or_margin_boundary_is_rejected(y, margin):
    fleet = [VehicleIdentity('a', 1, (0, 0))]
    fence = SimpleNamespace(min_x_m=-385, max_x_m=270, min_y_m=-270, max_y_m=270)
    result = validate_staged_geometry(fleet, {'a': 20}, {'a': (0, y)}, 20, 1,
                                      fence=fence, hold_fence_margin_m=margin)
    assert any('outside geofence' in problem for problem in result.problems)


def test_real_manifest_serial_geometry():
    fleet = real_fleet()
    layers = {v.name: 20 for v in fleet}
    north = (-48, -24, 48, 24, 0)
    holding = {v.name: (-295 if i < 5 else -322, north[i % 5]) for i, v in enumerate(fleet)}
    result = validate_staged_geometry(fleet, layers, holding, 20, 1)
    assert len(fleet) == 10
    assert not result.problems
    assert all(math.isfinite(x) and x >= 22 for x in result.minima.values())


def test_colliding_hold_is_rejected():
    fleet = real_fleet()
    layers = {v.name: 20 + 5 * i for i, v in enumerate(fleet)}
    holding = {v.name: (-300, 0) for v in fleet}
    assert validate_staged_geometry(fleet, layers, holding, 20, 1).problems


def test_stopping_margin_is_added_to_separation_floor():
    fleet = [VehicleIdentity('a', 1, (0, 0)), VehicleIdentity('b', 2, (0, 40))]
    layers = {'a': 20, 'b': 20}
    holding = {'a': (50, 0), 'b': (50, 40)}
    result = validate_staged_geometry(fleet, layers, holding, 20, 1, stopping_margin_m=20)
    assert result.required_m == 42
    assert result.problems


def test_exit_crossing_held_aircraft_is_rejected_even_with_distant_endpoints():
    fleet = [VehicleIdentity('a', 1, (0, 0)), VehicleIdentity('b', 2, (0, 30))]
    result = validate_staged_geometry(fleet, {'a': 20, 'b': 20},
                                      {'a': (40, 30), 'b': (80, 30)}, 20, 1)
    assert any(problem.startswith('exit:') for problem in result.problems)
    assert result.minima['exit'] == 0


def test_parked_physical_obstacles_are_checked_independently_of_armed_separation():
    fleet = [VehicleIdentity('a', 1, (0, 0))]
    parked = [VehicleIdentity('b', 2, (2, 0))]
    result = validate_staged_geometry(fleet, {'a': 20}, {'a': (40, 0)}, 20, 1, parked)
    assert any('physical:' in p for p in result.problems)


def test_parked_pad_under_low_exit_track_is_rejected():
    fleet = [VehicleIdentity('a', 1, (0, 0))]
    parked = [VehicleIdentity('b', 2, (10, 0))]
    result = validate_staged_geometry(fleet, {'a': 2}, {'a': (40, 0)}, 20, 1, parked)
    assert any('exit/return' in p for p in result.problems)


def test_predictive_closest_approach_before_breach():
    from uavx.flight.staged_geometry import predicted_closest_distance
    assert predicted_closest_distance((0, 0, 0), (1, 0, 0), (30, 0, 0), (-1, 0, 0), 5) == 20
    with pytest.raises(ValueError):
        predicted_closest_distance((float('nan'), 0, 0), (0, 0, 0), (30, 0, 0), (0, 0, 0), 5)


@pytest.mark.parametrize('count', range(1, 11))
def test_real_manifest_each_departure_and_reverse_landing_transition(count):
    fleet = real_fleet()[:count]
    north = (-48, -24, 48, 24, 0)
    holding = {v.name: (-295 if i < 5 else -322, north[i % 5]) for i, v in enumerate(fleet)}
    result = validate_staged_geometry(fleet, {v.name: 20 for v in fleet}, holding, 20, 1,
                                      parked=real_fleet()[count:])
    assert not result.problems
    assert all(distance >= result.required_m for distance in result.minima.values())
