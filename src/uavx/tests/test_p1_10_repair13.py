from uavx.tests.test_p1_10_serial_recovery import fake_recovery


def test_stageb_local_spares_are_fast_before_and_after_landings():
    import math
    import time
    from types import SimpleNamespace as NS

    orch, _ = fake_recovery()
    fence = orch.config.safety.geofence
    fence.min_x_m, fence.max_x_m = -650, 520
    fence.min_y_m, fence.max_y_m = -520, 520
    names = 'abcdefghij'
    orch.fleet_identities = [NS(name=n, sysid=i + 1, pad=(-609., (i - 4.5) * 6))
                             for i, n in enumerate(names)]
    orch.drones = {n: NS(state=NS(local_x_m=-436 + i * 25, local_y_m=30))
                   for i, n in enumerate(names)}
    fleet = {identity.name: identity for identity in orch.fleet_identities}
    center = (-609., 0.)

    for landed in (set(), set(names[:6])):
        for name in landed:
            orch.drones[name].state.local_x_m, orch.drones[name].state.local_y_m = fleet[name].pad
        start = time.perf_counter()
        wave = orch._plan_recovery_release_wave(set(names) - landed, fleet, landed)
        assert time.perf_counter() - start < 1
        assert 2 <= len(wave) <= 3
        pads = [pad for _, pad, _ in wave]
        assert all(math.dist(a, b) >= 30 for i, a in enumerate(pads) for b in pads[i + 1:])
        assert all(fence.min_x_m + 20 <= x <= fence.max_x_m - 20 and
                   fence.min_y_m + 20 <= y <= fence.max_y_m - 20 and
                   math.dist((x, y), center) <= 150 for x, y in pads)
        assert all(math.dist(p, fleet[n].pad) >= 30 for p in pads for n in landed)


def test_stageb12_holder_blocks_low_corridor_even_in_warning_mode():
    orch, _ = fake_recovery()
    orch.config.safety.geofence.min_x_m = -1000
    orch._staged_live_guard = lambda: None
    orch._predictive_warn = lambda: True
    mover, holder = orch.drones['a'].state, orch.drones['b'].state
    mover.local_x_m, mover.local_y_m, mover.relative_altitude_m = -381, 30, 15
    holder.local_x_m, holder.local_y_m, holder.relative_altitude_m = -436, 30, 15
    holder.velocity_ned = (0, 0, 0)
    problem = orch._fanout_recovery_leg_guard('a', (-612, 3, 15), ['b'])
    assert problem and 'release corridor clearance' in problem
    holder.relative_altitude_m = 39.5
    assert orch._fanout_recovery_leg_guard('a', (-612, 3, 15), ['b']) is None
    # A descent under a nearby holder still has to clear its entire column.
    holder.local_x_m, holder.local_y_m, holder.relative_altitude_m = -612, 3, 15
    assert orch._fanout_recovery_leg_guard('a', (-612, 3, 0), ['b'])


def test_emergency_aircraft_warns_in_warning_mode(caplog):
    orch, _ = fake_recovery()
    orch._staged_live_guard = lambda: None
    orch._predictive_warn = lambda: True
    orch._fanout_obstacles = lambda: {'b': 'EMERGENCY_PROTECTED'}
    mover, emergency = orch.drones['a'].state, orch.drones['b'].state
    mover.local_x_m, mover.local_y_m, mover.relative_altitude_m = 0, 0, 15
    emergency.local_x_m, emergency.local_y_m, emergency.relative_altitude_m = 50, 2, 15
    assert orch._fanout_recovery_leg_guard('a', (100, 0, 15), []) is None
    assert 'emergency obstacle clearance' in caplog.text


def test_spare_pads_pack_westbound_apron():
    import math
    orch, _ = fake_recovery()
    orch.config.safety.geofence.min_x_m = -650
    for identity, pad in zip(orch.fleet_identities, [(-606, -15), (-606, -9), (-606, -3)]):
        identity.pad = pad
    for name, y in zip('abc', [-100, 30, 160]):
        st = orch.drones[name].state
        st.local_x_m, st.local_y_m = -400, y
    fleet = {identity.name: identity for identity in orch.fleet_identities}
    wave = orch._plan_recovery_release_wave(set('abc'), fleet, set())
    assert len(wave) >= 2
    assert all(math.dist(a[1], b[1]) >= 30 for i, a in enumerate(wave) for b in wave[i + 1:])


def test_stageb12_close_pair_escape():
    import asyncio
    import math
    orch, commands = fake_recovery()
    orch.config.safety.geofence.min_x_m = -650
    orch.fleet_identities = orch.fleet_identities[:2]
    for name, position in [('a', (-436, 30, 15)), ('b', (-425, 25, 15))]:
        st = orch.drones[name].state
        st.local_x_m, st.local_y_m, st.relative_altitude_m = position
        st.velocity_ned = (0, 0, 0)
    asyncio.run(asyncio.wait_for(orch._recover_fanout_search(list('ab')), 2))
    assert all((n, 'goto_location') in commands for n in 'ab')
    a, b = orch.drones['a'].state, orch.drones['b'].state
    assert math.dist((a.local_x_m, a.local_y_m, a.relative_altitude_m),
                     (b.local_x_m, b.local_y_m, b.relative_altitude_m)) > 20
    assert orch.safety_timeline['fanout_recovery']['status'] == 'COMPLETED'
