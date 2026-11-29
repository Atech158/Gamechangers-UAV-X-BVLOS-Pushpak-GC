from uavx.flight.fleet_safety import AltitudePlan, FleetSafetyConfig, LandingScheduler, VehicleIdentity


def test_off_pad_protects_pad_and_corridor_at_configured_separation():
    cfg = FleetSafetyConfig()
    fleet = [VehicleIdentity('a', 1, (-606., -15.)), VehicleIdentity('b', 2, (-606., -9.))]
    scheduler = LandingScheduler(fleet, AltitudePlan(cfg, fleet, 100.), cfg)
    scheduler.mark_blocked('b', 'RECOVERY_LANDED_OFF_PAD', (-605.4, -7.), landed_off_pad=True)
    assert not scheduler.column_clear('a', {'a': (-445., -469., 20.)})[0]
    scheduler.recs['b'].zone = (-700., -200.)
    assert scheduler.column_clear('a', {'a': (-445., -469., 20.)})[0]
    scheduler.recs['b'].zone = (-525., -242.)
    assert not scheduler.column_clear('a', {'a': (-445., -469., 20.)})[0]
