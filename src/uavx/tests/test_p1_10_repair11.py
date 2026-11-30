from types import SimpleNamespace

from uavx.swarm_orchestrator import SwarmOrchestrator


def test_return_priority_changes_release_order():
    orchestrator = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orchestrator.battery_rth_threshold_pct = 20.0
    orchestrator.drones = {name: SimpleNamespace(state=SimpleNamespace(
        battery_percentage=pct, local_x_m=0, local_y_m=0))
        for name, pct in [('a', 25), ('b', 40), ('c', 30)]}
    fleet = {name: SimpleNamespace(pad=(0, 0), sysid=i)
             for i, name in enumerate(orchestrator.drones)}
    orchestrator.battery_critical_rth_uavs = set()
    assert orchestrator._fanout_recovery_order(fleet, fleet) == ['a', 'c', 'b']
    orchestrator.battery_critical_rth_uavs = {'b', 'c'}
    assert orchestrator._fanout_recovery_order(fleet, fleet) == ['c', 'b', 'a']


def test_zero_effective_charge_records_active_vehicle_once():
    orchestrator = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orchestrator.no_uav_zero_charge_violation = True
    orchestrator.safety_timeline = {}
    state = SimpleNamespace(armed=True, in_air=True, relative_altitude_m=14.6, battery_percentage=0.0)
    orchestrator._record_zero_charge('UAV7', state, 123.0)
    orchestrator._record_zero_charge('UAV7', state, 124.0)
    assert not orchestrator.no_uav_zero_charge_violation
    assert orchestrator.safety_timeline['zero_charge_events'] == [
        {'uav': 'UAV7', 'sim_time_s': 123.0, 'effective_battery_pct': 0.0}]


def test_zero_charge_on_disarmed_ground_vehicle_is_not_recorded():
    orchestrator = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orchestrator.no_uav_zero_charge_violation = True
    orchestrator.safety_timeline = {}
    state = SimpleNamespace(armed=False, in_air=False, relative_altitude_m=0.0, battery_percentage=0.0)
    orchestrator._record_zero_charge('UAV7', state, 123.0)
    assert orchestrator.no_uav_zero_charge_violation


def test_official_apron_cannot_fit_ten_separated_descent_pads():
    """The 24-pad, 4x6 official grid has only six 2x2 blocks.

    Ten selected pads necessarily put two in one block, whose diameter is
    sqrt(6**2 + 6**2), far below the measured 20 m separation gate.
    """
    import itertools
    import math

    blocks = [{(6 * x, 6 * y) for x in range(bx, bx + 2)
               for y in range(by, by + 2)}
              for bx in (0, 2) for by in (0, 2, 4)]
    assert len(set().union(*blocks)) == 24
    assert max(math.dist(a, b) for block in blocks
               for a, b in itertools.combinations(block, 2)) < 20
    assert len(blocks) < 10


def test_wave_pad_packing_and_priority():
    import itertools
    import math
    from uavx.flight.fanout_recovery import plan_recovery_wave

    pads = [(6*x, 6*y) for x in range(4) for y in range(6)]
    positions = [('low', (0, 0)), ('next', (18, 30)), ('last', (0, 30))]
    assignment = plan_recovery_wave(positions, pads)
    assert len(assignment) >= 2
    assert assignment['low'] == (0, 0)
    assert all(math.dist(a, b) >= 20 for a, b in itertools.combinations(assignment.values(), 2))


def _apron_grid():
    """The real 24-pad official apron: 4 columns x 6 rows, 6 m spacing (repair11b_wire)."""
    return [(6 * x, 6 * y) for x in range(4) for y in range(6)]


def test_live_release_wave_packs_multiple_and_prioritizes_lowest_battery():
    """repair11b_wire item 1/3/7a/7b/7c: the live executor's wave planner
    (_plan_recovery_release_wave, which calls plan_recovery_wave) must pack more than
    one vehicle per wave on the real apron geometry, release the lowest-effective-charge
    vehicle first, and give distinct bearings to simultaneous movers."""
    import math
    from uavx.swarm_orchestrator import SwarmOrchestrator

    orchestrator = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orchestrator.config = SimpleNamespace(safety=SimpleNamespace(min_separation_m=20.0))
    orchestrator.battery_rth_threshold_pct = 20.0
    orchestrator.battery_critical_rth_uavs = set()
    orchestrator.parked_identities = []
    pads = _apron_grid()
    fleet = {f'uav{i}': SimpleNamespace(pad=pad, sysid=i) for i, pad in enumerate(pads, start=1)}
    # Three vehicles holding off-apron at distinct offsets, with distinct batteries.
    recovering = [('uav1', -10.0, 25.0), ('uav2', 0.0, 40.0), ('uav3', 10.0, 30.0)]
    orchestrator.drones = {name: SimpleNamespace(state=SimpleNamespace(
        local_x_m=-400.0, local_y_m=y, battery_percentage=pct, armed=True))
        for name, y, pct in recovering}
    remaining = {name for name, _y, _pct in recovering}

    wave = orchestrator._plan_recovery_release_wave(remaining, fleet, set())

    # (7a) wave size >= 2 on official apron geometry.
    assert len(wave) >= 2
    # (7c) lowest battery (uav1, 25%) is released first.
    names = [name for name, _pad, _bearing in wave]
    assert names[0] == 'uav1'
    # (7b) simultaneous movers get distinct approach bearings.
    bearings = [round(bearing, 3) for _name, _pad, bearing in wave]
    assert len(set(bearings)) == len(bearings)
    # Assigned pads are mutually separated by the configured minimum.
    import itertools
    pads_chosen = [pad for _name, pad, _bearing in wave]
    assert all(math.dist(a, b) >= 20.0 for a, b in itertools.combinations(pads_chosen, 2))


def test_wave_queue_budget_keeps_margin_above_critical_for_ten_uav():
    """repair11b_wire item 4/7d: recovery_queue_wait_s must charge landing_s once per WAVE
    (sized by the real planner, plan_recovery_wave, on the real apron geometry) instead of
    once per vehicle position. For a clocked N=10 fleet at the configured
    recovery_cycle_sim_s=130.0 (config/p1_10_ten_uav_1km.yaml), the one-at-a-time estimate
    was observed at ~935 sim-s / 508 wall-s before the first descent (STAGEB-07); the
    wave-packed estimate must land far below that sim-s figure, and the resulting recovery
    queue wait must still leave every vehicle above the 20% critical-RTH threshold at the
    configured 5%/min discharge rate (config safety.battery.discharge_rate_per_min)."""
    from uavx.flight.fanout_launch import recovery_queue_wait_s
    from uavx.flight.fanout_recovery import plan_recovery_wave

    pads = _apron_grid()
    names = [f'uav{i}' for i in range(1, 11)]
    positions = [(name, pad) for name, pad in zip(names, pads[:10])]
    wave_size = max(1, len(plan_recovery_wave(positions, pads, separation_m=20.0)))
    assert wave_size >= 2

    cycle_s = 130.0
    serial_wait = recovery_queue_wait_s(names, cycle_s, 1)
    wave_wait = recovery_queue_wait_s(names, cycle_s, wave_size)
    assert max(wave_wait.values()) < max(serial_wait.values())
    assert max(wave_wait.values()) < 935.0

    discharge_rate_per_min = 5.0
    battery_pct_at_takeoff = 60.0
    battery_at_last_landing = battery_pct_at_takeoff - max(wave_wait.values()) * discharge_rate_per_min / 60.0
    assert battery_at_last_landing > 20.0
