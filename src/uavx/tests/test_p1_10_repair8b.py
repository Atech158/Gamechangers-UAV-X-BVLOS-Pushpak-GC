import asyncio

from uavx.tests.test_p1_10_serial_recovery import fake_recovery


def test_ceiling_lane_is_refit_with_hover_margin():
    orch, _ = fake_recovery()
    orch.fleet_safety_cfg.max_layer_alt_m = 40
    orch.config.safety.geofence.max_alt_m = 40
    orch.config.flight_backend.max_altitude_m = 40
    # The configured base would formerly command HIGH exactly at the ceiling.
    orch.fleet_safety_cfg.recovery_tier_base_m = 15
    asyncio.run(asyncio.wait_for(orch._recover_fanout_search(list('abc')), 2))
    evidence = orch.safety_timeline['fanout_recovery']
    assert evidence['status'] == 'COMPLETED'
    high, = set(evidence['tiers'].values())
    legs = [e['target'][2] for e in evidence['events'] if e['event'] == 'LEG_STARTED']
    assert legs
    assert all(alt in (high - 25, high) and alt < 40 for alt in legs)
    assert high < 40 - 0.3
    assert high + 0.18 <= 40
    assert high != 40
