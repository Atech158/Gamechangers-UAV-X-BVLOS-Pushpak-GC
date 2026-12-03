import asyncio
import random
from types import SimpleNamespace as NS

from uavx.flight.pad_layout import official_apron_pads, pad_geometry_report, select_spread_pads
from uavx.flight.pad_reservations import PadReservationTable
from uavx.flight.chain_executor import ChainExecutor


def test_parallel_serial_and_expiry(caplog):
    t = PadReservationTable()
    assert t.request('a', (0, 0), 'landing', 0)
    assert not t.request('b', (6, 0), 'takeoff', 0)
    assert t.request('c', (25, 0), 'landing', 0)
    assert t.max_parallel([(0, 0), (6, 0), (25, 0)]) == 2
    assert len(t.expire_stale(10, 10)) == 2
    assert 'Expired stale' in caplog.text
    t.tick(10)
    assert 'b' in t.granted


def test_chain_watchdog_expires_only_fresh_distant_landing_holds():
    ex = ChainExecutor.__new__(ChainExecutor)
    ex.pad_reservations = PadReservationTable()
    for name, pad, kind in [('far', (0, 0), 'landing'), ('near', (100, 0), 'landing'),
                            ('stale', (200, 0), 'landing'), ('takeoff', (300, 0), 'takeoff')]:
        assert ex.pad_reservations.request(name, pad, kind, 0)
    drones = {n: NS(state=NS(local_x_m=x, local_y_m=0), rx_age_s=lambda kind: 0.1)
              for n, x in [('far', 31), ('near', 130), ('stale', 240), ('takeoff', 340)]}
    drones['stale'].rx_age_s = lambda kind: 1000
    ex.orch = NS(drones=drones, _telemetry_capable=lambda drone: True)
    released = []
    ex._release_pad = lambda name: (released.append(name), ex.pad_reservations.release(name))
    ex._expire_distant_landing_holds(119.9)
    assert not released
    ex._expire_distant_landing_holds(120)
    assert released == ['far']
    assert set(ex.pad_reservations.granted) == {'near', 'stale', 'takeoff'}


def test_aging_and_urgent_landing():
    t = PadReservationTable(aging_landings=2)
    t.request('holder', (0, 0), 'landing', 0)
    t.request('launch', (0, 0), 'takeoff', 0)
    for i in range(2):
        t.request(f'land{i}', (0, 0), 'landing', i)
        t.release('holder' if i == 0 else 'land0')
        t.tick(i + 1)
        assert f'land{i}' in t.granted
    t.request('urgent', (0, 0), 'landing', 3, battery=10)
    t.release('land1')
    t.tick(3)
    assert 'urgent' in t.granted
    t.release('urgent')
    t.request('another', (0, 0), 'landing', 4)
    assert 'launch' in t.granted


def test_random_requests_are_safe_and_drain():
    rng = random.Random(17)
    t = PadReservationTable(max_wait_s=10)
    for i in range(300):
        if t.granted and rng.random() < .55:
            t.release(rng.choice(list(t.granted)))
        t.request(str(i), (rng.randrange(8) * 8, 0), rng.choice(['landing', 'takeoff']), i)
        t.tick(i)
        holds = list(t.granted.values())
        assert all(not t.conflicts(a.pad, b.pad) for j, a in enumerate(holds) for b in holds[j+1:])
    now = 300
    while t.waiting or t.granted:
        assert t.granted
        for name in list(t.granted):
            t.release(name)
        t.tick(now)
        now += 1


def test_spread_pads_geometry():
    pads = official_apron_pads()
    chosen = select_spread_pads(pads, 14)
    assert len(set(chosen)) == 14 and set(chosen) <= set(pads)
    assert {(-606, -15), (-606, 15), (-624, -15), (-624, 15)} <= set(chosen)
    report = pad_geometry_report(chosen, 25)
    assert report['min_pairwise_distance_m'] == 6
    assert report['max_parallel_landings'] == PadReservationTable().max_parallel(chosen)


def test_returning_active_peer_blocks_pad_column_until_disarmed():
    ex = ChainExecutor.__new__(ChainExecutor)
    ex.active = ['returning']
    ex.in_transit = 'returning'
    ex._active_slots = lambda: [(100, 100, 30)]
    ex._leg_reservations = {}
    ex.pad_reservations = PadReservationTable()
    ex.identities = {'returning': NS(pad=(0, 0))}
    state = NS(armed=True, in_air=True, local_x_m=0, local_y_m=0, relative_altitude_m=2)
    ex.orch = NS(drones={'returning': NS(state=state)}, climb_status={'returning': 'RETURNING'},
                 config=NS(safety=NS(min_separation_m=20)))
    assert ex._leg_clear('launch', (12, 0, 0), (12, 0, 30)) == (False, 'returning')
    state.armed = state.in_air = False
    assert ex._leg_clear('launch', (12, 0, 0), (12, 0, 30)) == (True, None)


def test_ground_relaunch_failure_is_retried():
    async def run():
        ex = ChainExecutor.__new__(ChainExecutor)
        state = NS(armed=False, in_air=False, relative_altitude_m=0, local_x_m=0, local_y_m=0)
        ex.orch = NS(drones={'u': NS(state=state)}, _tick_s=lambda: .001)
        ex.identities = {'u': NS(pad=(0, 0))}
        ex._deadline_deferred = set()
        ex.launched, ex.starts = set(), {}
        ex.launching, ex._launch_targets, ex._climb_releases = {'u'}, {}, {}
        ex.active, ex.order, ex.failure = [], ['u'], None
        ex._slots = lambda n: []
        events = []
        ex._event = lambda event, **kw: events.append(event)
        attempts = []
        async def launch(*args):
            attempts.append(1)
            return len(attempts) == 2
        ex._launch_one = launch
        await ex._fill_parked('u', (0, 0, 30))
        assert len(attempts) == 2 and ex.failure is None and 'relaunch_retry' in events
    asyncio.run(run())
