import pytest

from uavx.flight.fleet_safety import AltitudePlan, AltitudePlanError, FleetSafetyConfig, VehicleIdentity


def test_shared_altitude_lock_and_removal():
    cfg = FleetSafetyConfig()
    fleet = [VehicleIdentity('a', 1, (0, 0)), VehicleIdentity('b', 2, (30, 0))]
    plan = AltitudePlan.shared(cfg, fleet, 40, 20)
    assert plan.lock('a') == plan.altitude('b') == 20
    plan.remove_before_takeoff('b')
    assert plan.altitude('a') == 20
    with pytest.raises(AltitudePlanError):
        plan.remove_before_takeoff('a')


def test_shared_altitude_rejects_invalid_height_and_override():
    fleet = [VehicleIdentity('a', 1, (0, 0))]
    with pytest.raises(AltitudePlanError):
        AltitudePlan.shared(FleetSafetyConfig(), fleet, 40, 41)
    with pytest.raises(AltitudePlanError):
        AltitudePlan.shared(FleetSafetyConfig(altitude_overrides={'a': 25}), fleet, 40, 20)
