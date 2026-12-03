import math

from uavx.flight.apron_supervisor import ApronSupervisor


def supervisor():
    return ApronSupervisor({'a': (-612, 3), 'b': (-624, 9), 'c': (-606, -3)})


def test_atomic_admission_and_measured_release():
    s = supervisor()
    s.request('LAUNCH', 'a', 0)
    assert s.admit('LAUNCH', 'a')[0]
    s.request('LANDING', 'b', 1, 100)
    assert s.admit('LANDING', 'b') == (False, 'a')
    assert len(s.active) == 1 and len(s.pending) == 1
    assert s.observe('a', (-570, 31, 25))  # measured climb-column exit
    assert ('LAUNCH', 'a') in s.active
    assert s.observe('a', (-550, 31, 25))
    assert s.admit('LANDING', 'b')[0]
    assert not s.observe('b', (-624, 9, 0), landed=True, disarmed=False)
    assert s.observe('b', (-624, 9, 0), landed=True, disarmed=True)


def test_deadline_priority_and_timeout():
    s = supervisor()
    s.request('LAUNCH', 'a', 0)
    s.request('LANDING', 'b', 1, 30, 0)
    s.request('LANDING', 'c', 2, 20, 2)
    assert s.admit('LAUNCH', 'a') == (False, 'c')
    assert s.admit('LANDING', 'b') == (False, 'c')
    assert s.admit('LANDING', 'c')[0]
    assert [(r.vehicle, waited) for r, waited in s.expired(30)] == [('b', 29)]


def test_frozen_evidence_serialized():
    s = supervisor()
    s.request('LAUNCH', 'a', 900)
    assert s.admit('LAUNCH', 'a')[0]
    s.request('LANDING', 'b', 900, 1000)
    assert not s.admit('LANDING', 'b')[0]
    s.observe('a', (-593.9, -3.9, 15.5))
    assert ('LAUNCH', 'a') in s.active
    assert s.observe('a', (-550, 31, 25))
    assert s.admit('LANDING', 'b')[0]
    assert s.observe('b', (-624, 9, 0), landed=True, disarmed=True)


def test_apron_kinematic_serial_operations():
    """Exercise transaction progress with airborne traffic and calibrated climbs."""
    pads = {'l1': (-612., 3.), 'l2': (-642., 3.), 'l3': (-672., 3.),
            'r1': (-630., 3.), 'r2': (-612., -65.), 'r3': (-672., -65.)}
    s = ApronSupervisor(pads)
    names = list(pads)
    positions = {n: (*pads[n], 0.) for n in names[:3]}
    positions.update({n: (-480., 150. + 80 * i, 25.) for i, n in enumerate(names[3:])})
    airborne = set(names[3:])
    for i, n in enumerate(names):
        s.request('LAUNCH' if i < 3 else 'LANDING', n, 0, 2000 + i, i)
    now = 0

    def segment_distance(p, a, b):
        delta = tuple(b[i] - a[i] for i in range(3))
        length2 = sum(x*x for x in delta)
        t = max(0., min(1., sum((p[i] - a[i])*delta[i] for i in range(3)) / length2)) if length2 else 0.
        return math.dist(p, tuple(a[i] + t*delta[i] for i in range(3)))

    def check(n, start, target):
        flying = list(airborne)
        assert all(math.dist(positions[a], positions[b]) >= 20.
                   for i, a in enumerate(flying) for b in flying[i + 1:])
        assert all(segment_distance(positions[peer], start, target) >= 22.
                   for peer in flying if peer != n)
        held = []
        for req in s.active.values():
            held += [r for r in s.resources(req)
                     if not (req.op == 'LAUNCH' and req.vehicle in s.pad_clear
                             and r.startswith(('pad:', 'climb:')))]
        assert len(held) == len(set(held))
        assert now < 2000

    def move(n, target, speed):
        start = positions[n]
        check(n, start, target)
        nonlocal now
        while math.dist(positions[n], target) > 0.001:
            p = positions[n]
            distance = math.dist(p, target)
            positions[n] = tuple(p[i] + (target[i] - p[i]) * min(1., speed / distance) for i in range(3))
            now += 1
            check(n, start, target)

    # EDF landing requests precede launch requests; only one owns the apron.
    for n in names[3:]:
        assert s.admit('LANDING', n)[0]
        move(n, (*pads[n], 25.), 5.)
        move(n, (*pads[n], 0.), 1.5)
        airborne.remove(n)
        assert s.observe(n, positions[n], landed=True, disarmed=True)
    for n in names[:3]:
        assert s.admit('LAUNCH', n)[0]
        now += 16  # calibrated ground phase
        airborne.add(n)
        move(n, (*pads[n], 24.), .6)  # 24 m in 40 s
        move(n, (-550., 31., 24.), 5.)
        assert s.observe(n, positions[n])
        move(n, (-100., -200. - 50 * names.index(n), 25.), 5.)
    assert not s.pending and not s.active


def test_second_frozen_state_waits_for_climb_exit():
    s = ApronSupervisor({'u5': (-606., -3.), 'u10': (-624., -9.)})
    s.request('LAUNCH', 'u5', 0)
    assert s.admit('LAUNCH', 'u5')[0]
    s.request('LANDING', 'u10', 1, 200)
    assert not s.observe('u5', (-606., -3., 17.4))
    assert s.admit('LANDING', 'u10') == (False, 'u5')
    assert s.observe('u5', (-550., 31., 25.))
    assert s.admit('LANDING', 'u10')[0]
    assert s.observe('u10', (-624., -9., 0.), landed=True, disarmed=True)


def test_approach_physical_order_then_release():
    from uavx.flight.asee_lchain import l_slots, mouth_point
    s = ApronSupervisor({'u5': (-612., 3.), 'u10': (-624., -9.)})
    p5 = (-523., 0., 25.)
    p10 = (*l_slots(-475.)[5], 25.)
    mouth5 = (*mouth_point(-3.), 10.)
    mouth10 = (*mouth_point(-9.), 25.)
    s.request('LANDING', 'u5', 602., 800., 0)
    s.request('LANDING', 'u10', 602., 700., 5)
    s.update_approaches({'u5': (p5, mouth5), 'u10': (p10, (-470., 0., 25.), mouth10)},
                        {'u5': p5, 'u10': p10}, {})
    assert s.admit('LANDING', 'u10') == (False, 'u5')
    assert s.landing_choice().vehicle == 'u5'
    assert s.admit('LANDING', 'u5')[0]
    assert s.observe('u5', (-612., 3., 0.), landed=True, disarmed=True)
    s.update_approaches({'u10': (p10, (-470., 0., 25.), mouth10)}, {'u5': (-612., 3., 0.), 'u10': p10}, {})
    assert s.admit('LANDING', 'u10')[0]


def test_free_corridors_use_deadline_and_reservations_block():
    s = supervisor()
    s.request('LANDING', 'b', 0., 100., 0)
    s.request('LANDING', 'c', 0., 50., 1)
    routes = {'b': ((0., 0., 25.), (100., 0., 25.)),
              'c': ((0., 100., 25.), (100., 100., 25.))}
    positions = {'b': (0., 0., 25.), 'c': (0., 100., 25.)}
    s.update_approaches(routes, positions, {})
    assert s.landing_choice().vehicle == 'c'
    assert s.admit('LANDING', 'b') == (False, 'c')
    s.update_approaches(routes, positions, {'a': ((50., 80., 25.), (50., 120., 25.))})
    assert s.admit('LANDING', 'c') == (False, 'a')
    assert s.admit('LANDING', 'b')[0]
