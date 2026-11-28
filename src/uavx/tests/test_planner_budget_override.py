import pytest

from uavx.config import PlannerConfig, SafetyConfig, load_mission_config
from uavx.flight.fleet_transition_plan import Vehicle, make_plan, validate_plan


def test_transition_override_keeps_other_validation():
    vehicles = [Vehicle('a', 1, 1001, (0, 0), (50, 0)),
                Vehicle('b', 2, 1002, (0, 10), (50, 10))]
    kw = dict(min_separation_m=20, position_error_m=1, altitude_m=20,
              ceiling_m=40, speed_mps=5, step_s=1)
    with pytest.raises(ValueError, match='tracks violate'):
        make_plan(vehicles, **kw)
    plan = make_plan(vehicles, enforce_plan_budget=False, **kw)
    assert validate_plan(plan, enforce_plan_budget=False) == []
    assert validate_plan(plan)
    with pytest.raises(ValueError, match='ceiling'):
        make_plan(vehicles, enforce_plan_budget=False, **(kw | {'altitude_m': 50}))


def test_profile_and_safety_config():
    assert PlannerConfig().enforce_plan_budget is True
    cfg = load_mission_config('config/first_autonomous_10uav.yaml')
    assert cfg.flight_backend.uavsim_vehicles == '1,2,3,4,5,6,7,8,9,10'
    assert cfg.safety.separation_guard == 'brake_backoff'
    assert cfg.planner.enforce_plan_budget is False
    assert cfg.safety.max_flight_speed_mps == 5
    assert cfg.safety.min_separation_m == 20
    assert cfg.flight_backend.fleet_safety['staged_departure'] is True
    assert cfg.flight_backend.fleet_safety['enforce_min_separation'] is True
    with pytest.raises(ValueError):
        SafetyConfig(separation_guard='brake_backoff', max_flight_speed_mps=5.1)
    assert load_mission_config('config/default_mission.yaml').planner.enforce_plan_budget is True
    assert load_mission_config('config/default_mission.yaml').safety.separation_guard == 'none'
