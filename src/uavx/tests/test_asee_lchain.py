import math
import pytest

from uavx.flight.asee_lchain import (l_slots, launch_route, holding_route, holding_slot,
    mouth_point, mouth_hold, margin, opening_sweep_y, snake_follower_target)


def test_slots_follow_polyline_and_keep_indices():
    slots = l_slots(-475)
    assert len(slots) == 14
    assert slots[0] == pytest.approx((-523.35, 0))
    assert all(math.dist(a, b) <= 95.00001 for a, b in zip(slots, slots[1:]))
    assert l_slots(475)[0] == slots[0]


def test_routes_and_holds():
    slots = l_slots(-475)
    assert launch_route(0, 3, slots[0]) == ((-585., 3), slots[0])
    assert launch_route(6, 3, slots[6])[1:4] == ((-575., 31.), (-435., 31.), (-435., -440.))
    assert holding_route(2, -1)[-1] == holding_slot(2, -1) == (-525., -93.)
    assert mouth_point(50) == (-588., 13.)
    assert mouth_hold(-1) == (-584., 17., 12.)


def test_sweep_margin_and_snake():
    assert opening_sweep_y(0, 0) == -475
    assert opening_sweep_y(1000, 0) == 475
    assert margin([338, 373]) == 0
    assert snake_follower_target((0, 0), (10, 0)) == (32, 0)
    assert snake_follower_target((0, 0), (40, 0)) == (34, 0)
    assert snake_follower_target((0, 0), (30, 0)) == (32, 0)

from unittest.mock import AsyncMock, Mock
from uavx.tests.test_l_chain_executor import chain_fake


def test_rotation_head_descending_leg_has_priority_over_follower_reservation(chain_fake):
    import asyncio
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    head, follower = ex.order
    ex.asee_state = 'ROTATING'
    ex._asee_queue = [head, follower]
    for n, pos in ((head, (-602.3, -11.8, 25.)), (follower, (-576.2, 5.9, 25.))):
        s = orch.drones[n].state
        s.local_x_m, s.local_y_m, s.relative_altitude_m = pos
        s.velocity_ned = (0., 0., 0.)
        s.armed = s.in_air = True
    ex._leg_reservations[follower] = ((-576.2, 5.9, 25.), (-610., -14., 25.))
    ex._allowed = Mock(return_value=True)
    orch._dispatch = AsyncMock(return_value=True)
    asyncio.run(ex._asee_move(head, (-624., -15., 10.)))
    assert head in ex._leg_reservations
    assert ex._leg_reservations[head][1][2] < 25.
    orch._dispatch.assert_awaited_once()


def test_adjacent_launch_climb_clear_of_receding_predecessor(chain_fake):
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    predecessor, launcher = ex.order
    state = orch.drones[predecessor].state
    state.local_x_m, state.local_y_m = -580., -15.
    state.velocity_ned = (5., 0., 0.)
    state.armed = state.in_air = True
    ex._leg_reservations[predecessor] = ((-606., -15., 25.), (-435., -15., 25.))
    orch.mission_clock.sim_elapsed_s = 15.
    assert ex._leg_clear(launcher, (-606., 15., 0.), (-606., 15., 25.))[0]


def test_deadline_does_not_cancel_started_launch_leg(chain_fake):
    import asyncio
    from uavx.flight.chain_executor import RotationChoice
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    leader, launcher = ex.order
    ex.active = [leader]
    ex.launched.add(launcher)
    ex._initial_launch = True
    ex.asee_state = 'ROTATING'
    ex._rotation_choice = Mock(return_value=RotationChoice(0, 'individual_deadline', -1., (-1.,)))
    ex._leg_clear = Mock(return_value=(True, None))
    ex._allowed = Mock(return_value=True)
    assert asyncio.run(ex._wait_leg_clear(launcher, (-580., 15., 25.)))
    assert launcher not in ex._deadline_deferred


def test_assembly_reserve_gate_does_not_use_fleet_slack(chain_fake):
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    ex._execution_slack = Mock(side_effect=AssertionError('fleet gate called'))
    ex.launched = set(ex.order)
    ex._return_distance = Mock(return_value=10.)
    assert ex._asee_reserve_ok(0.)


def test_assembly_requires_every_airborne_slot(chain_fake):
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    ex.active = list(ex.order)
    ex._active_slots = Mock(side_effect=lambda: tuple(ex._position(n) for n in ex.order))
    orch.drones[ex.order[-1]].state.in_air = False
    ex._check_formation_complete()
    assert ex.asee_state == 'ASSEMBLING'
    orch.drones[ex.order[-1]].state.in_air = True
    ex._check_formation_complete()
    assert ex.asee_state == 'OPENING_SWEEP'


def test_opening_ignores_discretionary_return(chain_fake):
    import asyncio
    from uavx.flight.chain_executor import RotationChoice
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    ex.asee_state = 'OPENING_SWEEP'
    ex._asee_origin = 0
    ex.active = list(ex.order)
    ex._rotation_choice = Mock(return_value=RotationChoice(0, 'staggered_return', -1, (1, 1)))
    ex._asee_move = AsyncMock()
    ex._execution_slack = Mock(side_effect=AssertionError('fleet gate called'))
    assert asyncio.run(ex._asee_tick(10)) is None
    assert ex.rotation_task is None


def test_rotation_queue_order_and_landing_gates(chain_fake):
    import asyncio
    from uavx.flight.chain_executor import RotationChoice
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    ex.asee_state = 'OPENING_SWEEP'
    ex._asee_origin = 0
    ex.active = list(ex.order)
    ex._rotation_choice = Mock(return_value=RotationChoice(None, 'wait', 1, (1, 1)))
    ex._asee_battery = Mock(return_value=1000.)
    ex._asee_early_rotation_safe = Mock(return_value=True)
    assert asyncio.run(ex._asee_tick(600)) is None
    assert ex._asee_queue == ex.order
    name = ex.order[0]
    pad = ex.identities[name].pad
    state = orch.drones[name].state
    state.local_x_m, state.local_y_m = pad
    state.velocity_ned = (0., 0., 0.)
    ex._asee_connected_set = Mock(side_effect=[{'peer'}, set()])
    assert not ex._asee_land_ready(name)
    ex._asee_connected_set.side_effect = None
    ex._asee_connected_set.return_value = set()
    assert ex._asee_land_ready(name)
    state.velocity_ned = (1., 0., 0.)
    assert not ex._asee_land_ready(name)


def test_lane_prediction_ignores_overlapping_reservations(chain_fake):
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    a, b = ex.order
    for name, x in ((a, 0.), (b, 75.)):
        state = orch.drones[name].state
        state.local_x_m, state.local_y_m = x, 0.
        state.velocity_ned = (5., 0., 0.)
    ex._leg_reservations[b] = ((0., 0., 25.), (150., 0., 25.))
    assert ex._leg_clear(a, (0., 0., 25.), (40., 0., 25.))[0]
    orch.drones[b].state.local_x_m = 21.
    assert not ex._leg_clear(a, (0., 0., 25.), (40., 0., 25.))[0]


@pytest.mark.parametrize("battery", [1000., 200.])
def test_final_recovery_uses_ordered_mouth_queue(chain_fake, battery):
    import asyncio
    from types import SimpleNamespace as NS
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    third = 'u3'
    ex.order.append(third)
    ex.identities[third] = NS(pad=(-600., 200.))
    orch.drones[third] = NS(state=NS(local_x_m=-588., local_y_m=13., relative_altitude_m=25.,
                                    armed=True, in_air=True, velocity_ned=(0., 0., 0.)))
    from uavx.flight.apron_supervisor import ApronSupervisor
    ex._apron = ApronSupervisor({n: ex.identities[n].pad for n in ex.order})
    ex.launched = set(ex.order)
    for n in ex.order:
        state = orch.drones[n].state
        state.local_x_m, state.local_y_m = -550., ex.identities[n].pad[1]
        state.velocity_ned = (0., 0., 0.)
    moves, lands = [], []
    async def move(n, target, **kwargs):
        moves.append((n, target[:2]))
        orch.drones[n].state.local_x_m, orch.drones[n].state.local_y_m = target[:2]
    async def land(n):
        lands.append(n)
        orch.drones[n].state.armed = orch.drones[n].state.in_air = False
        orch.drones[n].state.relative_altitude_m = 0.
        return True
    ex._asee_move = move
    ex._asee_land = land
    ex._asee_land_ready = Mock(return_value=True)
    ex._asee_battery = Mock(return_value=battery)
    ex._confirm = AsyncMock(return_value=True)
    ex._report = Mock()
    async def recover():
        try:
            return await asyncio.wait_for(ex._recover_all(), 1.)
        except TimeoutError:
            pytest.fail(f'queue={ex._asee_queue} active={ex._apron.active} pending={ex._apron.pending} lands={lands}')
    assert asyncio.run(recover())
    assert lands == sorted(ex.order, key=lambda n: (ex._asee_arc((-550., ex.identities[n].pad[1])), ex.order.index(n)))
    assert all((n, mouth_point(ex.identities[n].pad[1])) in moves for n in ex.order)
    assert all((n, ex.identities[n].pad[:2]) in moves for n in ex.order)
    orch._recover_fanout_search.assert_not_awaited()


def test_vertex_clearance_waits_for_measured_exit_and_time(chain_fake):
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    leader, follower = ex.order[:2]
    vertex = (-575., 31.)
    ex._asee_vertices[follower] = (vertex,)
    ex._asee_vertex_visits[(leader, vertex)] = (True, None)
    ex._position = Mock(side_effect=lambda n: (-575., 31., 25.) if n == leader else (-610., 31., 25.))
    orch.mission_clock.sim_elapsed_s = 16.
    assert ex._asee_leg_clear(follower, (-610., 31., 25.), (-580., 31., 25.))[0] is False
    assert (follower, vertex) in ex._asee_vertex_holds


def test_stop_recovery_waits_when_clearance_is_not_verified(chain_fake):
    import asyncio
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    orch._progress_stopped = Mock(return_value=True)
    orch._staged_live_guard = Mock(return_value="unsafe separation")
    ex._event = Mock()
    ex._hold_separation = AsyncMock(return_value=True)
    async def check():
        with pytest.raises(asyncio.TimeoutError):
            await asyncio.wait_for(ex._recover_all(), .05)
    asyncio.run(check())
    assert ex.failure != 'RECOVERY_INFEASIBLE'
    ex._hold_separation.assert_awaited()


SPREAD = [(-624., -15.), (-624., 15.), (-606., -15.), (-606., 15.),
          (-618., -3.), (-606., -3.), (-624., 3.), (-618., 9.),
          (-612., -9.), (-612., 3.), (-624., -9.), (-624., -3.),
          (-624., 9.), (-618., -15.)]
BEST_VEHICLES = [5, 11, 9, 12, 2, 10, 4, 13, 6, 3, 7, 8, 0, 1]
BEST_ORDER = [5, 4, 7, 8, 9, 12, 13, 11, 10, 2, 6, 3, 1, 0]


def test_preflight_spread_schedules():
    from uavx.flight.asee_feasibility import evaluate
    bad = evaluate(list(range(14)), SPREAD)
    good = evaluate(BEST_ORDER, [SPREAD[i] for i in BEST_VEHICLES])
    assert bad['R_max'] is None
    assert good['T'] == pytest.approx(522.7, abs=.1)
    assert good['search_window'] == pytest.approx(68.26, abs=.1)


def test_recovery_landing_defers_conflicting_launch(chain_fake):
    ex, _ = chain_fake
    ex.cfg.asee_mode = True
    a, b = ex.order
    ex.asee_state = 'ROTATING'
    ex._asee_queue = [b]
    ex.identities[a] = type('Identity', (), {'pad': (0., 0.)})()
    ex.identities[b] = type('Identity', (), {'pad': (25., 0.)})()
    assert not ex._launch_window_available(a)
    ex._asee_queue = []
    ex.asee_state = 'ASSEMBLING'
    ex._apron.request('LANDING', b, 0., 100., 1)
    assert not ex._launch_window_available(a)
    ex._apron.cancel_pending('LANDING', b)
    assert ex._launch_window_available(a)


def test_follower_reservation_cannot_block_head_at_50m(chain_fake):
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    head, follower = ex.order
    ex.asee_state = 'ROTATING'
    ex._asee_queue = [head, follower]
    for n, x in ((head, 0.), (follower, 50.)):
        state = orch.drones[n].state
        state.local_x_m, state.local_y_m, state.relative_altitude_m = x, 0., 25.
        state.velocity_ned = (0., 0., 0.)
        state.armed = state.in_air = True
    ex._leg_reservations[follower] = ((50., 0., 25.), (0., 0., 25.))
    assert ex._leg_clear(head, (0., 0., 25.), (5., 0., 25.))[0]


def test_slot_order_deterministically_breaks_mutual_reservations(chain_fake):
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    head, follower = ex.order
    ex.asee_state = 'ROTATING'
    ex._asee_queue = [head, follower]
    for n, x in ((head, 0.), (follower, 50.)):
        state = orch.drones[n].state
        state.local_x_m, state.local_y_m, state.relative_altitude_m = x, 0., 25.
        state.velocity_ned = (0., 0., 0.)
        state.armed = state.in_air = True
    ex._leg_reservations[head] = ((0., 0., 25.), (50., 0., 25.))
    ex._leg_reservations[follower] = ((50., 0., 25.), (0., 0., 25.))
    assert ex._leg_clear(head, (0., 0., 25.), (5., 0., 25.))[0]
    assert not ex._leg_clear(follower, (50., 0., 25.), (45., 0., 25.))[0]


def test_configured_slot_mapping_routes_and_launch_sequence(chain_fake):
    from uavx.flight.chain_executor import ChainExecutor
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    ex.cfg.asee_slot_of_vehicle = {'u1': 1, 'u2': 0}
    ex.cfg.asee_launch_order = [1, 0]
    mapped = ChainExecutor(orch, ex.geometry, ex.cfg)
    assert mapped.order == ['u2', 'u1']
    assert mapped._asee_launch_order == ['u1', 'u2']
    mapped.active = ['u1', 'u2']
    slots = l_slots(-475.)
    assert mapped._active_slots() == ((*slots[1], 25.), (*slots[0], 25.))
    assert launch_route(mapped.order.index('u1'), 3., slots[1])[1] == (-575., 31.)


def test_climb_column_obeys_vertex_visit(chain_fake):
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    leader, launcher = ex.order
    vertex = (-585., 0.)
    ex._asee_vertices[launcher] = (vertex,)
    ex._asee_vertex_visits[(leader, vertex)] = (True, None)
    ex._position = Mock(side_effect=lambda n: (-585., 0., 25.) if n == leader else (-606., 0., 0.))
    orch.mission_clock.sim_elapsed_s = 20.
    assert not ex._asee_leg_clear(launcher, (-606., 0., 0.), (-606., 0., 25.))[0]


def test_configured_slot_mapping_accepts_fleet_index_keys(chain_fake):
    # YAML keys are fleet indices (sysid order), not vehicle names; lightsim names are e.g. ardupilot_iris_gimbal_N.
    from uavx.flight.chain_executor import ChainExecutor
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    first, second = ex.order
    ex.cfg.asee_slot_of_vehicle = {0: 1, 1: 0}
    ex.cfg.asee_launch_order = [1, 0]
    mapped = ChainExecutor(orch, ex.geometry, ex.cfg)
    assert mapped._asee_mapping_valid
    assert mapped.order == [second, first]
    assert mapped._asee_launch_order == [first, second]


def test_reciprocal_launch_wait_gives_advanced_vehicle_clear_leg(chain_fake):
    import asyncio
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    a, b = ex.order
    ex._asee_vertices = {a: ((-585., -15.),), b: ((-585., 15.),)}
    ex._position = Mock(side_effect=lambda n: (-586.8, -15., 24.) if n == a else (-606., 15., 25.))
    for n in (a, b):
        orch.drones[n].state.armed = orch.drones[n].state.in_air = True
        orch.drones[n].state.velocity_ned = (0., 0., 0.)
    orch._dispatch = AsyncMock(return_value=True)
    ex._asee_wait_for[b] = a
    asyncio.run(ex._asee_note_wait(a, b))
    assert ex._asee_cycle_yields[b][0] == a
    assert ex._asee_leg_clear(a, ex._position(a), (-580., 8., 25.))[0]
    assert not ex._asee_leg_clear(b, ex._position(b), (-585., 15., 25.))[0]


def test_reciprocal_rotation_wait_favours_head(chain_fake):
    import asyncio
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    launcher, head = ex.order
    ex.asee_state = 'ROTATING'
    ex._asee_queue = [head]
    orch._dispatch = AsyncMock(return_value=True)
    ex._asee_wait_for[launcher] = head
    asyncio.run(ex._asee_note_wait(head, launcher))
    assert ex._asee_cycle_yields[launcher][0] == head


def test_own_vertex_does_not_inherit_another_route(chain_fake):
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    a, b = ex.order
    ex._asee_vertices = {a: ((-585., -3.),), b: ((-585., 15.),)}
    ex._asee_vertex_visits[(a, (-585., -3.))] = (True, None)
    ex._position = Mock(side_effect=lambda n: (-610., -3., 25.) if n == a else (-610., 15., 25.))
    orch.drones[a].state.armed = orch.drones[a].state.in_air = False
    assert ex._asee_leg_clear(b, (-610., 15., 25.), (-585., 15., 25.))[0]


def test_asee_concurrent_admission_uses_measured_pad_clearance(chain_fake):
    import asyncio
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    ex.cfg.max_concurrent_launches = 1
    a, b = ex.order
    ex._climb_releases[a] = asyncio.Event()
    pad = ex.identities[b].pad
    ex._position = Mock(return_value=(pad[0], pad[1], 25.))
    assert ex._launch_window_available(b)
    ex._position = Mock(return_value=(pad[0], pad[1], 24.))
    assert not ex._launch_window_available(b)


def test_asee_order_and_fifteen_second_gap(chain_fake):
    import asyncio
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    first, second = ex._asee_launch_order
    ex._asee_initial_pending.add(first)
    assert not ex._asee_takeoff_turn(second)
    ex.launched.add(first)
    assert ex._asee_takeoff_turn(second)
    ex._climb_releases[first] = asyncio.Event()
    ex._position = Mock(return_value=(1000., 1000., 25.))
    ex._asee_last_launch = 10.
    orch.mission_clock.sim_elapsed_s = 24.9
    assert not ex._launch_window_available(second)
    orch.mission_clock.sim_elapsed_s = 25.
    assert ex._launch_window_available(second)


def test_adjacent_pads_do_not_become_vertices(chain_fake):
    import asyncio
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    leader, launcher = ex.order
    ex.identities[leader].pad = (-624., -9.)
    ex.identities[launcher].pad = (-606., -15.)
    ex._asee_vertices = {leader: ((-585., -9.),), launcher: ((-585., -15.),)}
    ex._climb_releases[leader] = asyncio.Event()
    ex._asee_last_launch = 0.
    orch.mission_clock.sim_elapsed_s = 15.
    ex._position = Mock(side_effect=lambda n: (-624., -9., 25.) if n == leader else (-606., -15., 0.))
    orch.drones[leader].state.armed = orch.drones[leader].state.in_air = True
    orch.drones[leader].state.velocity_ned = (0., 0., 0.)
    assert ex._launch_window_available(launcher)
    # The separate 22 m leg gate can still defer movement at this position.
    ex._asee_leg_clear(launcher, (-606., -15., 0.), (-606., -15., 25.))
    assert not ex._asee_vertex_holds


def test_climb_column_checks_other_routes_vertices(chain_fake):
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    peer, launcher = ex.order
    ex.identities[launcher].pad = (-606., 0.)
    ex._asee_vertices = {peer: ((-585., 0.),), launcher: ((-585., 30.),)}
    ex._position = Mock(side_effect=lambda n: (-585., 0., 25.) if n == peer else (-606., 0., 0.))
    orch.drones[peer].state.armed = orch.drones[peer].state.in_air = True
    orch.drones[peer].state.velocity_ned = (0., 0., 0.)
    assert not ex._asee_leg_clear(launcher, (-606., 0., 0.), (-606., 0., 25.))[0]
    assert (launcher, (-585., 0.)) in ex._asee_vertex_holds


def test_rotation_head_resolves_one_way_outbound_block(chain_fake):
    import asyncio
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    launcher, head = ex.order
    ex.asee_state = 'ROTATING'
    ex._asee_queue = [head]
    ex._asee_initial_pending.add(launcher)
    ex._position = Mock(side_effect=lambda n: (50., 0., 25.) if n == launcher else (0., 0., 25.))
    for n in (launcher, head):
        orch.drones[n].state.armed = orch.drones[n].state.in_air = True
        orch.drones[n].state.velocity_ned = (0., 0., 0.)
    ex._leg_reservations[launcher] = ((50., 0., 25.), (0., 0., 25.))
    orch._dispatch = AsyncMock(return_value=True)
    asyncio.run(ex._asee_note_wait(head, launcher))
    assert ex._asee_cycle_yields[launcher][0] == head
    assert ex._asee_leg_clear(head, (0., 0., 25.), (5., 0., 25.))[0]
    assert not ex._asee_leg_clear(launcher, (50., 0., 25.), (45., 0., 25.))[0]


def test_climb_column_can_reach_below_vertex_then_wait_for_exit(chain_fake):
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    peer, launcher = ex.order
    ex.identities[launcher].pad = (-606., -15.)
    vertex = (-585., -15.)
    ex._asee_vertices = {peer: (vertex,), launcher: (vertex,)}
    s = orch.drones[peer].state
    s.armed = s.in_air = True
    s.velocity_ned = (0., 0., 0.)
    positions = {peer: (-585., -15., 25.), launcher: (-606., -15., 0.)}
    ex._position = lambda n: positions[n]
    assert ex._asee_leg_clear(launcher, positions[launcher], (-606., -15., 17.))[0]
    positions[launcher] = (-606., -15., 17.)
    assert not ex._asee_leg_clear(launcher, positions[launcher], (-606., -15., 25.))[0]
    positions[peer] = (-550., -15., 25.)
    orch.mission_clock.sim_elapsed_s = 20.
    assert not ex._asee_leg_clear(launcher, positions[launcher], (-606., -15., 25.))[0]
    orch.mission_clock.sim_elapsed_s = 35.
    assert ex._asee_leg_clear(launcher, positions[launcher], (-606., -15., 25.))[0]


@pytest.mark.parametrize('altitude', [12.5, 25.])
def test_cycle_winner_clears_measured_safe_leg(chain_fake, altitude):
    import asyncio
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    winner, loser = ex.order
    ex._asee_vertices = {}
    for n, pos in ((winner, (-586.8, -9., 25.)), (loser, (-604.5, 15., altitude))):
        s = orch.drones[n].state
        s.local_x_m, s.local_y_m, s.relative_altitude_m = pos
        s.velocity_ned = (0., 0., 0.)
        s.armed = s.in_air = True
    orch._dispatch = AsyncMock(return_value=True)
    ex._asee_wait_for[loser] = winner
    asyncio.run(ex._asee_note_wait(winner, loser))
    # Force the same winner as the logged incident.
    ex._asee_cycle_yields = {loser: (winner, ex._position(winner))}
    assert ex._asee_leg_clear(winner, ex._position(winner), (-580., 11., 25.))[0]


def test_ordered_merge_waits_for_airborne_predecessor(chain_fake):
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    first, second = ex._asee_launch_order
    ex.launching.add(second)
    ex.identities[second].pad = (-606., -15.)
    ex._asee_vertices = {}
    s = orch.drones[first].state
    s.armed = s.in_air = True
    s.velocity_ned = (0., 0., 0.)
    s.local_x_m, s.local_y_m, s.relative_altitude_m = -560., 31., 25.
    start, end = (-585., -15., 25.), (-584., -10., 25.)
    assert not ex._asee_leg_clear(second, start, end)[0]
    s.local_x_m = -530.
    assert ex._asee_leg_clear(second, start, end)[0]


def test_cycle_loser_retreats_toward_pad_when_blocking_leg(chain_fake):
    import asyncio
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    winner, loser = ex.order
    ex.identities[loser].pad = (-624., 15.)
    ex._asee_vertices = {loser: ((-585., 15.),)}
    for n, pos in ((winner, (-582.027, 2.26, 25.)), (loser, (-600.291, 15., 15.198))):
        s = orch.drones[n].state
        s.local_x_m, s.local_y_m, s.relative_altitude_m = pos
        s.velocity_ned = (0., 0., 0.)
        s.armed = s.in_air = True
    ex._asee_cycle_yields[loser] = (winner, ex._position(winner))
    ex._allowed = Mock(return_value=True)
    ex._hold_separation = AsyncMock(return_value=False)
    orch._dispatch = AsyncMock(return_value=True)
    asyncio.run(ex._asee_retreat_yielding_peer(winner, loser, (-580., 11., 25.)))
    assert ex._leg_reservations[loser][1] == (-624., 15., 15.198)
    orch._dispatch.assert_awaited_once()
    assert not ex._asee_leg_clear(winner, ex._position(winner), (-580., 11., 25.))[0]
    state = orch.drones[loser].state
    state.local_x_m = -624.
    assert ex._asee_leg_clear(winner, ex._position(winner), (-580., 11., 25.))[0]


def test_staged_takeoff_waits_airborne_then_continues():
    import asyncio
    import time
    from uavx.flight.fleet_safety import VehicleIdentity
    from uavx.tests.test_fanout_executor import _bare_orchestrator, _planned_schedule
    fleet = [VehicleIdentity('a', 1, (0., 0.))]
    entry = _planned_schedule(fleet, {'a': (100., 0., 25.)})['a']
    orch = _bare_orchestrator(fleet, {'a': 25.})
    orch._fanout_wait_at = AsyncMock(return_value=True)
    calls = []
    async def dispatch(name, op, owner, *args):
        calls.append((op, args))
        return True
    orch._dispatch = dispatch
    async def exercise():
        clear = asyncio.Event()
        async def guard(name, target):
            calls.append(('guard', target))
            await clear.wait()
            return True
        task = asyncio.create_task(orch._fly_fanout_vehicle(
            'a', entry, time.monotonic(), leg_guard=guard,
            climb_complete=lambda: calls.append(('climbed', ())), takeoff_altitude=17.))
        for _ in range(50):
            if any(call[0] == 'guard' for call in calls):
                break
            await asyncio.sleep(.001)
        assert calls[0] == ('takeoff', (17.,))
        assert not task.done()
        assert not any(call[0] == 'goto_location' for call in calls)
        clear.set()
        assert await task
        assert any(call[0] == 'goto_location' and call[1][-1] == 25. for call in calls)
        assert any(call[0] == 'climbed' for call in calls)
    asyncio.run(exercise())


def test_rotation_admitted_launch_completes_before_follower_lands(chain_fake):
    import asyncio
    ex, orch = chain_fake
    head, follower = ex.order
    ex.cfg.asee_mode = True
    ex.asee_state = 'ROTATING'
    ex._asee_queue = [head, follower]
    ex._asee_initial_pending.add(head)
    ex._apron.request('LAUNCH', head, 0.)
    assert ex._apron.admit('LAUNCH', head)[0]
    for n, p in ((head, (-606., -3., 20.)), (follower, (-525., 50., 25.))):
        state = orch.drones[n].state
        state.local_x_m, state.local_y_m, state.relative_altitude_m = p
        state.armed = state.in_air = True
    ex._asee_battery = Mock(return_value=1000.)
    ex._asee_land_ready = Mock(return_value=False)
    ex._asee_move = AsyncMock()
    async def check():
        await ex._asee_tick(1.)
        assert ('LAUNCH', head) in ex._apron.active
        assert ('LANDING', follower) in ex._apron.pending
        state = orch.drones[head].state
        state.local_x_m, state.local_y_m = -550., 31.
        await ex._asee_tick(2.)
        assert ('LAUNCH', head) not in ex._apron.active
        assert ('LANDING', follower) in ex._apron.pending
        state.local_x_m = -500.
        await ex._asee_tick(2.5)
        assert ('LANDING', follower) in ex._apron.active
        ex._asee_initial_pending.remove(head)
        await ex._asee_tick(3.)
        assert head in ex._asee_queue
    asyncio.run(check())


def test_rotation_defers_unadmitted_unarmed_pending_launch(chain_fake):
    import asyncio
    ex, orch = chain_fake
    name = ex.order[0]
    ex.cfg.asee_mode = True
    ex.asee_state = 'ROTATING'
    ex._asee_queue = [name]
    ex._asee_initial_pending.add(name)
    ex._apron.request('LAUNCH', name, 0.)
    state = orch.drones[name].state
    state.relative_altitude_m = 0.
    state.armed = state.in_air = False
    ex._asee_battery = Mock(return_value=1000.)
    ex._asee_final = True
    async def check():
        await ex._asee_tick(1.)
        assert name in ex._deadline_deferred
        assert name not in ex._asee_queue
        assert ('LAUNCH', name) not in ex._apron.pending
        assert ('LAUNCH', name) not in ex._apron.active
    asyncio.run(check())


def test_deploy_oracle_matches_production_launch_admission(chain_fake):
    import asyncio
    from types import SimpleNamespace
    from uavx.flight.asee_feasibility import deploy, route
    ex, orch = chain_fake
    pads = [SPREAD[i] for i in BEST_VEHICLES]
    planned, _ = deploy(BEST_ORDER, pads)
    names = [str(i) for i in range(14)]
    ex.cfg.asee_mode = True
    ex.cfg.launch_spacing_s = 15.
    ex.cfg.max_concurrent_launches = 2
    ex.order = names
    ex._asee_launch_order = [names[i] for i in BEST_ORDER]
    ex.identities = {names[i]: SimpleNamespace(pad=pads[i]) for i in range(14)}
    from uavx.flight.apron_supervisor import ApronSupervisor
    ex._apron = ApronSupervisor({n: ex.identities[n].pad for n in names})
    orch.drones = {n: SimpleNamespace(state=SimpleNamespace(in_air=False, armed=False, relative_altitude_m=0.)) for n in names}
    starts = {}
    def position(name):
        i = int(name)
        if i not in starts:
            return (*pads[i], 0.)
        elapsed = orch.mission_clock.sim_elapsed_s - starts[i]
        if elapsed <= 40.:
            return (*pads[i], 24. if elapsed >= 40. else 0.)
        points = route(i, pads[i])
        distance = (elapsed - 40.) * 5.
        for a, b in zip(points, points[1:]):
            length = math.dist(a, b)
            if distance <= length:
                return (a[0] + distance / length * (b[0] - a[0]), a[1] + distance / length * (b[1] - a[1]), 25.)
            distance -= length
        return (*points[-1], 25.)
    ex._position = position
    now = 0
    for i in BEST_ORDER:
        name = names[i]
        while True:
            orch.mission_clock.sim_elapsed_s = now
            for j, start in starts.items():
                if now >= start + 40.:
                    ex._climb_releases[names[j]].set()
            available = ex._asee_takeoff_turn(name) and ex._launch_window_available(name)
            if available:
                break
            now += 1
            assert now <= planned[i] + 5.
        assert planned[i] <= now <= planned[i] + 5.
        starts[i] = now
        ex._asee_last_launch = now
        ex._asee_initial_pending.add(name)
        ex.launched.add(name)
        ex._climb_releases[name] = asyncio.Event()


def test_landed_disarmed_peer_does_not_hold_vertex(chain_fake):
    # rf4_bf34512: UAV5 landed on pad (-606,-3), 21 m from vertex (-585,-3), and kept 'occupying' it,
    # so UAV11 could never return to its pad (-624,-3).
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    landed, mover = ex.order
    vertex = (-585., -3.)
    ex._asee_vertices[mover] = (vertex,)
    ex._asee_vertex_visits[(landed, vertex)] = (True, None)
    state = orch.drones[landed].state
    state.armed = state.in_air = False
    ex._position = Mock(side_effect=lambda n: (-606., -3., 0.) if n == landed else (-570., 5., 25.))
    orch.mission_clock.sim_elapsed_s = 700.
    ex._asee_leg_clear(mover, (-570., 5., 25.), (-575., 0., 25.))
    assert (landed, vertex) not in ex._asee_vertex_visits


def test_rotation_approach_prefers_aircraft_ahead(chain_fake):
    import asyncio
    import json
    ex, orch = chain_fake
    ahead, behind = ex.order
    ex.cfg.asee_mode = True
    ex.sweep_y = -475.
    ex.asee_state = 'ROTATING'
    ex._asee_final = True
    ex._asee_queue = [ahead, behind]
    for n, p in ((ahead, (-523., 0., 25.)), (behind, (*l_slots(-475.)[5], 25.))):
        state = orch.drones[n].state
        state.local_x_m, state.local_y_m, state.relative_altitude_m = p
        state.armed = state.in_air = True
    ex._asee_battery = Mock(side_effect=lambda n, now: 500. if n == behind else 600.)
    ex._asee_land_ready = Mock(return_value=False)
    ex._asee_move = AsyncMock()
    async def exercise():
        await ex._asee_tick(602.)
        assert ('LANDING', ahead) in ex._apron.active
        assert ('LANDING', behind) not in ex._apron.pending
        state = orch.drones[ahead].state
        state.local_x_m, state.local_y_m = ex.identities[ahead].pad
        state.relative_altitude_m = 0.
        state.armed = state.in_air = False
        ex._asee_queue.remove(ahead)
        await ex._asee_tick(603.)
        assert ('LANDING', behind) in ex._apron.active
        assert ex._asee_move.await_args.args[1][:2] == (-470., 0.)
    asyncio.run(exercise())
    events = [json.loads(line) for line in ex._events_path.read_text().splitlines()]
    assert any(e['event'] == 'apron_admit' and e['vehicle'] == ahead for e in events)


def test_admitted_head_followers_restore_gcs_link(chain_fake):
    import asyncio
    ex, orch = chain_fake
    head, follower = ex.order
    ex.cfg.asee_mode = True
    ex.asee_state = 'ROTATING'
    ex._asee_queue = [head, follower]
    ex.sweep_y = -475.
    for name, pos in ((head, (-606., -3., 10.)), (follower, (-470., -41.65, 25.))):
        state = orch.drones[name].state
        state.local_x_m, state.local_y_m, state.relative_altitude_m = pos
        state.armed = state.in_air = True
        state.velocity_ned = (0., 0., 0.)
    orch.config.gcs.local_x_m, orch.config.gcs.local_y_m, orch.config.gcs.local_z_m = -615., 0., 0.
    orch.config.gcs.comm_range_m = 100.
    ex._asee_move = AsyncMock()
    assert not ex._asee_connected_without(head)
    asyncio.run(ex._asee_advance_followers(head))
    first = ex._asee_move.await_args.args[1]
    assert first[:2] == pytest.approx((-470., 0.))
    state = orch.drones[follower].state
    state.local_x_m, state.local_y_m = first[:2]
    asyncio.run(ex._asee_advance_followers(head))
    target = ex._asee_move.await_args.args[1]
    assert target[0] >= -560. and target[1] == 0.
    state.local_x_m, state.local_y_m = -523., 0.
    assert ex._asee_connected_without(head)


def test_land_gate_refusal_is_rate_limited(chain_fake):
    ex, orch = chain_fake
    name = ex.order[0]
    state = orch.drones[name].state
    state.local_x_m, state.local_y_m = ex.identities[name].pad
    state.velocity_ned = (0., 0., 0.)
    ex._asee_connected_set = Mock(side_effect=lambda excluded: {'peer'} if excluded is None else set())
    ex._event = Mock()
    for now in (0., 1., 10.):
        orch.mission_clock.sim_elapsed_s = now
        assert not ex._asee_land_ready(name)
    calls = [c for c in ex._event.call_args_list if c.args[0] == 'land_gate_refused']
    assert len(calls) == 2 and calls[0].kwargs['reason'] == 'comms'


def test_admitted_landing_timeout_is_infeasible(chain_fake):
    import asyncio
    ex, orch = chain_fake
    head = ex.order[0]
    ex.cfg.asee_mode = True
    ex.asee_state = 'ROTATING'
    ex._asee_queue = [head]
    ex._asee_final = True
    ex._event = Mock()
    ex._asee_battery = Mock(return_value=1000.)
    ex._apron.request('LANDING', head, 0., 1000.)
    assert ex._apron.admit('LANDING', head)[0]
    ex._asee_landing_deadlines[head] = (0., 120.)
    assert asyncio.run(ex._asee_tick(120.)) == 'RECOVERY_INFEASIBLE'
    assert any(c.args[0] == 'RECOVERY_INFEASIBLE' and c.kwargs['reason'] == 'landing_timeout'
               for c in ex._event.call_args_list)


def test_mid_chain_compaction_keeps_followers_on_route_and_restores_comms(chain_fake):
    import asyncio
    from types import SimpleNamespace as NS
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    ex.asee_state = 'ROTATING'
    ex.sweep_y = -475.
    slots = l_slots(ex.sweep_y)
    names = ['u%d' % i for i in range(7)]
    ex.order = names
    for i, name in enumerate(names):
        xy = slots[i] if i != 4 else (-606., -3.)
        orch.drones[name] = NS(state=NS(local_x_m=xy[0], local_y_m=xy[1],
                                        relative_altitude_m=25., armed=True, in_air=True,
                                        velocity_ned=(0., 0., 0.)))
        ex.identities[name] = NS(pad=(-606., -3.))
    head = names[4]
    ex._asee_charged = []
    orch.config.gcs.local_x_m, orch.config.gcs.local_y_m, orch.config.gcs.local_z_m = -615., 0., 0.
    orch.config.gcs.comm_range_m = 100.
    ex._asee_note_wait = AsyncMock(side_effect=AssertionError('snake wait'))
    ex._asee_retreat_yielding_peer = AsyncMock(side_effect=AssertionError('snake retreat'))
    # A reservation ahead of the first follower must constrain the next target too.
    ex._leg_reservations[names[3]] = ((*slots[3], 25.), (-470., -311.65, 25.))
    commands = []
    async def move(name, target, **kwargs):
        commands.append((name, target))
        x, y, z = target
        assert z == 25. and (x == -470. or y in (0., -475.))
        state = orch.drones[name].state
        state.local_x_m, state.local_y_m, state.relative_altitude_m = target
    ex._asee_move = AsyncMock(side_effect=move)
    assert not ex._asee_connected_without(head)
    for step in range(8):
        asyncio.run(ex._asee_advance_followers(head))
        if step == 0:
            assert commands[0][1][1] <= -356.65 + 1e-6
            ex._leg_reservations.pop(names[3])
        # Compare the two followers' positions along the horizontal/vertical L.
        def arc(name):
            x, y, _ = ex._position(name)
            return 145. - y if x == -470. else 620. + x + 470.
        assert arc(names[6]) - arc(names[5]) >= 45. - 1e-6
    assert commands and all(name in names[5:] for name, _ in commands)
    assert ex._asee_connected_without(head)


def test_snake_peer_clearance_does_not_trigger_wait_resolution(chain_fake):
    import asyncio
    ex, orch = chain_fake
    name, peer = ex.order
    ex.cfg.asee_mode = True
    ex._allowed = Mock(return_value=True)
    ex._hold_separation = AsyncMock(return_value=False)
    ex._leg_clear = Mock(return_value=(False, peer))
    ex._asee_note_wait = AsyncMock()
    ex._asee_retreat_yielding_peer = AsyncMock()
    asyncio.run(ex._asee_move(name, (-470., -10., 25.), snake_peers={peer}))
    ex._asee_note_wait.assert_not_awaited()
    ex._asee_retreat_yielding_peer.assert_not_awaited()


def test_relaunch_does_not_send_queue_head_across_l_to_mouth(chain_fake):
    import asyncio
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    ex.asee_state = 'ROTATING'
    ex.sweep_y = -475.
    head = ex.order[0]
    state = orch.drones[head].state
    state.local_x_m, state.local_y_m, state.relative_altitude_m = -428.35, -475., 25.
    ex._asee_queue = [head]
    ex._asee_battery = Mock(return_value=600.)
    ex._asee_move = AsyncMock()
    async def exercise():
        ex._asee_relaunch = asyncio.create_task(asyncio.sleep(60))
        try:
            await ex._asee_tick(705.)
            ex._asee_move.assert_not_awaited()
        finally:
            ex._asee_relaunch.cancel()
            await asyncio.gather(ex._asee_relaunch, return_exceptions=True)
    asyncio.run(exercise())


def test_asee_landing_registers_supervised_pad_and_clears_climb(chain_fake):
    import asyncio
    ex, orch = chain_fake
    name = ex.order[0]
    orch.climb_status = {name: 'CLIMBED'}
    ex._asee_final = True
    ex._acquire_pad = AsyncMock(return_value=True)
    ex._release_pad = Mock()
    ex._asee_land_ready = Mock(return_value=True)
    ex._confirm = AsyncMock(return_value=True)
    async def dispatch(vehicle, op, owner):
        assert vehicle in orch._fanout_active_pad_landings
        assert orch._fanout_pad_landings[vehicle] == ex.identities[vehicle].pad
        return True
    orch._dispatch = AsyncMock(side_effect=dispatch)
    assert asyncio.run(ex._asee_land(name))
    assert name not in orch.climb_status
    assert name not in orch._fanout_active_pad_landings


def test_relaunch_window_uses_apron_authority(chain_fake):
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    ex.asee_state = 'ROTATING'
    name = ex.order[0]
    ex._asee_charged = [name]
    ex._asee_recovery_conflict = Mock(side_effect=AssertionError('duplicate gate'))
    ex._apron_request = Mock(return_value=True)
    assert ex._launch_window_available(name)
    ex._apron_request.assert_called_once()


def test_final_recovery_converts_abandoned_airborne_launch(chain_fake):
    import asyncio
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    landing, launch = ex.order
    for n, pos in ((landing, (-500., 0., 25.)), (launch, (-600., 100., 10.))):
        state = orch.drones[n].state
        state.local_x_m, state.local_y_m, state.relative_altitude_m = pos
        state.armed = state.in_air = True
    ex._apron.request('LAUNCH', launch, 845.)
    assert ex._apron.admit('LAUNCH', launch)[0]
    ex._apron.request('LANDING', landing, 900., 1000.)
    ex._asee_battery = Mock(return_value=500.)
    ex._event = Mock()
    ex._confirm = AsyncMock(return_value=True)
    async def tick(now):
        assert ('LAUNCH', launch) not in ex._apron.active
        assert ex._apron.landing_choice().vehicle == launch
        assert ex._apron.admit('LANDING', launch)[0]
        ex.asee_state = 'RECOVERED'
    ex._asee_tick = tick
    assert asyncio.run(ex._recover_all())
    assert ('LANDING', launch) in ex._apron.active


def test_final_recovery_pending_landing_wait_is_bounded(chain_fake):
    import asyncio
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    ex._asee_final = True
    ex.asee_state = 'ROTATING'
    landing, blocker = ex.order
    ex._asee_queue = [landing]
    ex._asee_battery = Mock(return_value=500.)
    ex._event = Mock()
    orch.drones[blocker].state.local_x_m = -576.
    orch.drones[blocker].state.local_y_m = -21.
    ex._apron.request('LAUNCH', blocker, 0.)
    assert ex._apron.admit('LAUNCH', blocker)[0]
    ex._apron.request('LANDING', landing, 901., 1021.)
    assert asyncio.run(ex._asee_tick(1021.)) == 'RECOVERY_INFEASIBLE'
    assert any(c.args[0] == 'RECOVERY_INFEASIBLE' and c.kwargs['vehicle'] == landing
               and c.kwargs['blocker'] == blocker for c in ex._event.call_args_list)


def test_fp01_safety_stop_with_every_corridor_blocked_retries_before_infeasible(chain_fake):
    """Regression for FULLPHYS-FP01 (ckpt-asee-compliant-07272e4): gimbal_2, gimbal_10 and
    gimbal_13 stayed armed and airborne after a mid-flight altitude safety stop. The executor
    of record there declared RECOVERY_INFEASIBLE unconditionally on the stop itself (reason
    'clearance after safety stop is not verified', l_chain_events.jsonl sim_s 666.26), before
    ever attempting recovery; that dropped MAVLink, and ArduPilot's FS_GCS failsafe landed all
    three off their pads. fix1 (86d4ace) made the stop enter the real recovery loop instead, but
    the loop's only stall detector was gated on 'not _progress_stopped()', and a safety stop
    leaves _progress_stopped() true for the rest of the mission - so with every landing corridor
    genuinely blocked, the gate meant the detector could never fire: no bounded retry, and the
    loop would never reach a decision. This checks three things: (1) the first stall tick, at the
    moment a real FP01-style stop would hit, does NOT repeat the old immediate-infeasible bug;
    (2) each bounded retry is reported, with telemetry refreshed, and recovery is never reported
    as confirmed while still blocked; (3) once the retry budget is spent, it fails closed with
    RECOVERY_INFEASIBLE rather than spinning forever."""
    import asyncio
    from uavx.flight.chain_executor import ASEE_RECOVERY_STALL_WINDOW_S, ASEE_RECOVERY_STALL_RETRY_LIMIT
    from types import SimpleNamespace as NS
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    orch._progress_stopped = Mock(return_value=True)   # the safety stop is in effect for good
    ex._asee_final = True
    ex.asee_state = 'ROTATING'
    names = ['ardupilot_iris_gimbal_2', 'ardupilot_iris_gimbal_10', 'ardupilot_iris_gimbal_13']
    ex.order = names
    orch.drones.clear()
    ex._apron.pads = {}
    for i, n in enumerate(names):
        orch.drones[n] = NS(state=NS(local_x_m=-600. + i, local_y_m=0., relative_altitude_m=25.,
                                     armed=True, in_air=True))
        pad = (-606. - 6. * i, -15. + 10. * i)
        ex.identities[n] = NS(pad=pad)
        ex._apron.pads[n] = pad
    ex._asee_queue = list(names)
    ex._asee_battery = Mock(return_value=500.)
    ex._event = Mock()
    ex._asee_last_landing_s = 0.
    # Every landing corridor is blocked: this is the deadlock FIX1_RESULT.md left unresolved
    # ("the approach scheduler can still stall when every corridor is blocked").
    ex._apron.corridor_blocker = Mock(return_value='permanently_in_the_way')

    def tick(t):
        return asyncio.run(ex._asee_tick(t))

    window = ASEE_RECOVERY_STALL_WINDOW_S
    # Well inside the first window: must not reproduce the old unconditional-infeasible bug.
    assert tick(window - 1.) is None
    assert not any(c.args[0] == 'RECOVERY_INFEASIBLE' for c in ex._event.call_args_list)
    assert ex.failure is None

    # Exhaust the bounded retry budget one window at a time.
    t = window - 1.
    for attempt in range(1, ASEE_RECOVERY_STALL_RETRY_LIMIT + 1):
        t += 1.
        assert tick(t) is None, f'attempt {attempt}: must retry, not fail, within the bound'
        retry_calls = [c for c in ex._event.call_args_list if c.args[0] == 'recovery_stall_retry']
        assert retry_calls[-1].kwargs['attempt'] == attempt
        assert retry_calls[-1].kwargs['blocker'] == 'permanently_in_the_way'
        assert ex.failure is None
        assert not any(c.args[0] == 'RECOVERY_INFEASIBLE' for c in ex._event.call_args_list)
        t += window - 1.
        assert tick(t) is None

    # Budget spent: this must fail closed, never report success while still blocked.
    t += 1.
    assert tick(t) == 'RECOVERY_INFEASIBLE'
    assert ex.failure == 'RECOVERY_INFEASIBLE'
    infeasible_calls = [c for c in ex._event.call_args_list if c.args[0] == 'RECOVERY_INFEASIBLE']
    assert infeasible_calls and infeasible_calls[-1].kwargs['blocker'] == 'permanently_in_the_way'
    retry_calls = [c for c in ex._event.call_args_list if c.args[0] == 'recovery_stall_retry']
    assert len(retry_calls) == ASEE_RECOVERY_STALL_RETRY_LIMIT

    # No corridor was ever bypassed to get here: every admit() call this test exercised still
    # saw the blocked corridor and refused.
    assert all(('LANDING', n) not in ex._apron.active for n in names)


def test_fp01_recovery_infeasible_is_never_reported_as_confirmed(chain_fake):
    """The _recover_all loop that chain_executor.run() awaits must propagate a genuinely
    infeasible recovery as False (RECOVERY NOT CONFIRMED upstream), never as a successful
    'RECOVERED' - this is the guarantee that lets swarm_orchestrator's shutdown keep MAVLink and
    the heartbeat alive instead of disconnecting and triggering an in-place ArduPilot failsafe
    landing, as happened to gimbal_2/gimbal_10/gimbal_13 in FP01."""
    import asyncio
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    orch._progress_stopped = Mock(return_value=True)

    async def failing_tick(now):
        return 'RECOVERY_INFEASIBLE'
    ex._asee_tick = failing_tick
    assert asyncio.run(ex._recover_all()) is False
    assert ex.asee_state != 'RECOVERED'


def _sweep_fixture(chain_fake, rotating=False):
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    ex._formation_complete = True
    ex.sweep_y = -475.
    ex.asee_state = 'ROTATING' if rotating else 'OPENING_SWEEP'
    ex.active = list(ex.order)
    ex._asee_queue = []
    ex._asee_sweep_tick = 0.
    ex._allowed = Mock(return_value=True)
    ex._asee_connected_without = Mock(return_value=True)
    # Place the root at the first slot so the predicted fleet graph is connected.
    slots = l_slots(-475.)
    for n, pos in zip(ex.order, slots):
        state = orch.drones[n].state
        state.local_x_m, state.local_y_m = pos
        state.relative_altitude_m = ex.cfg.altitude_m
        state.in_air = state.armed = True
    g = orch.config.gcs
    g.local_x_m, g.local_y_m, g.local_z_m = (*slots[0], ex.cfg.altitude_m)
    return ex, orch


def test_sweep_advances_during_rotation_and_after_transition(chain_fake):
    ex, _ = _sweep_fixture(chain_fake)
    ex._asee_advance_sweep(1.)
    assert ex.sweep_y == pytest.approx(-471.9)
    ex.asee_state = 'ROTATING'
    ex._asee_advance_sweep(2.)
    assert ex.sweep_y == pytest.approx(-468.8)


def test_sweep_holds_for_tracking_and_comms_without_catchup(chain_fake):
    ex, orch = _sweep_fixture(chain_fake, rotating=True)
    # Cross-track error (off the L polyline) holds the sweep; along-track compaction does not.
    for d in orch.drones.values():
        d.state.local_x_m += 20.
        d.state.local_y_m += 20.
    ex._asee_advance_sweep(1.)
    assert ex.sweep_y == -475.
    for d in orch.drones.values():
        d.state.local_x_m -= 20.
        d.state.local_y_m -= 20.
    ex._asee_connected_without.return_value = False
    ex._asee_advance_sweep(10.)
    assert ex.sweep_y == -475.
    ex._asee_connected_without.return_value = True
    ex._asee_advance_sweep(11.)
    assert ex.sweep_y == pytest.approx(-471.9)


def test_compacted_slots_follow_sweep(chain_fake):
    ex, _ = _sweep_fixture(chain_fake, rotating=True)
    head, follower = ex.order
    ex._asee_queue = [head, follower]
    assert ex._asee_sweep_slots(-475.)[follower][:2] == l_slots(-475.)[0]
    # A longer chain has slots on the moving arm; the mapping uses the new geometry.
    from types import SimpleNamespace as NS
    for i in range(2, 8):
        name = f'extra{i}'
        ex.order.append(name)
        ex.active.append(name)
        ex.orch.drones[name] = NS(state=NS(in_air=True))
    assert ex._asee_sweep_slots(-400.)['extra7'][:2] == l_slots(-400.)[6]
    assert l_slots(-400.)[6] != l_slots(-475.)[6]


def test_sweep_holds_when_predicted_slots_lose_connectivity(chain_fake):
    ex, orch = _sweep_fixture(chain_fake, rotating=True)
    orch.config.comms.max_range_m = 10.
    orch.config.gcs.comm_range_m = 1.
    ex._asee_advance_sweep(1.)
    assert ex.sweep_y == -475.


def test_opening_transition_keeps_progress_on_next_rotation_tick(chain_fake):
    import asyncio
    from uavx.flight.chain_executor import RotationChoice
    ex, _ = _sweep_fixture(chain_fake)
    ex._asee_sweep_tick = 599.
    ex._rotation_choice = Mock(return_value=RotationChoice(None, 'wait', 1., (1., 1.)))
    ex._asee_battery = Mock(return_value=1000.)
    ex._asee_early_rotation_safe = Mock(return_value=True)
    ex._asee_move = AsyncMock()
    asyncio.run(ex._asee_tick(600.))
    assert ex.asee_state == 'ROTATING'
    first = ex.sweep_y
    # Isolate sweep scheduling from the apron transaction for this tick.
    ex._asee_queue = []
    asyncio.run(ex._asee_tick(601.))
    assert ex.sweep_y > first


def test_ordered_recovery_prediction_uses_serial_apron_and_individual_deadlines():
    from uavx.flight.chain_executor import predict_ordered_recovery
    entries = [dict(vehicle='head', start_s=0, transit_s=10, compaction_s=0),
               dict(vehicle='tail', start_s=100, transit_s=100, compaction_s=10)]
    result, makespan = predict_ordered_recovery(entries, 200, endurance=1200,
                                                reserve=.25, critical=.2, inflation=1.35)
    assert result[0]['predicted_completion'] == pytest.approx(246.5)
    assert result[1]['predicted_completion'] == pytest.approx(378.)
    assert result[0]['deadline'] == pytest.approx(759)
    assert result[1]['deadline'] == pytest.approx(859)
    assert makespan == pytest.approx(178.)


def test_recorded_seven_aircraft_queue_trigger_and_touchdowns():
    from uavx.flight.chain_executor import predict_ordered_recovery

    # First-sortie takeoff starts and recovery order from rf4_10773fc_asee_spread.
    starts = [0., 54.4, 98.5, 142.8, 196.8, 212., 239.5]
    names = ['10', '2', '13', '6', '3', '0', '1']
    # The recorded head admission was 27.1755 s after the old trigger.
    # Equal ready times reproduce its queue-dominated prediction without claiming
    # the event log recorded every aircraft's individual transit distance.
    entries = [dict(vehicle=n, start_s=start, transit_s=27.1755 / 1.35)
               for n, start in zip(names, starts)]
    initial = 659.6
    prediction, _ = predict_ordered_recovery(entries, initial, endurance=1200.,
                                              reserve=.25, critical=.20, inflation=1.35)
    # Decision lead is 10 s; the apron occupancy remains 33 s.
    new_trigger = initial + min(p['slack'] for p in prediction) - 10.
    old_admissions = [initial + 27.1755 + i * 33. * 1.35 for i in range(7)]
    old_trigger = initial + min(start + 759. - admission
                                for start, admission in zip(starts, old_admissions)) - 33. * 1.35
    assert new_trigger > old_trigger
    predicted, _ = predict_ordered_recovery(entries, new_trigger, endurance=1200.,
                                            reserve=.25, critical=.20, inflation=1.35)
    for entry, p in zip(entries, predicted):
        assert p['predicted_completion'] - entry['start_s'] <= 759.
        assert p['predicted_completion'] - p['predicted_admission'] == pytest.approx(33.)
        # A full 33 s actual apron occupancy matches the predicted touchdown.
        actual_touchdown = p['predicted_admission'] + 33.
        assert actual_touchdown - entry['start_s'] + 60. + 1.35 * 60. <= 900.


def test_measured_formation_requires_immediate_recovery():
    from uavx.flight.chain_executor import predict_ordered_recovery
    starts = {10: 0, 2: 39, 13: 94, 6: 137, 3: 181, 0: 197, 1: 238,
              8: 253, 7: 303, 9: 348, 4: 400, 12: 444, 11: 488, 5: 533}
    order = [5, 11, 9, 12, 2, 10, 4, 13, 6, 3, 7, 8, 0, 1]
    entries = [dict(vehicle=str(n), start_s=starts[n], transit_s=(95*i+40)/5,
                    compaction_s=63*i/5) for i, n in enumerate(order)]
    result, _ = predict_ordered_recovery(entries, 609, endurance=1200,
                                         reserve=.25, critical=.2, inflation=1.35)
    assert any(e['slack'] < 0 for e in result)
    # The recorded old run's per-vehicle minimum margins, independent of this model.
    old_margins = [-186, -192, 7, -108, 197, 182, -130, -28, -102, 379, -175, 545, 434, -142]
    assert sum(m < 0 for m in old_margins) == 8


def test_launch_admission_refuses_fleet_deadline_breach(chain_fake):
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    head, candidate = ex.order
    orch.drones[candidate].state.armed = orch.drones[candidate].state.in_air = False
    orch.drones[candidate].state.relative_altitude_m = 0.
    ex.starts[head] = 0.
    # The aircraft itself has a fresh battery; adding its earlier executor slot
    # must nevertheless protect the already-airborne aircraft's deadline.
    ex.order = [candidate, head]
    assert ex._asee_launch_deadline_ok(candidate, 600.)
    assert not ex._asee_launch_deadline_ok(candidate, 750.)
    assert 'launch_refused_deadline' in ex._events_path.read_text()


def test_prediction_compares_touchdown_to_deadline():
    from uavx.flight.chain_executor import predict_ordered_recovery
    entries = [dict(vehicle='a', start_s=0., transit_s=0.)]
    result, _ = predict_ordered_recovery(entries, 750., endurance=1200., reserve=.25,
                                         critical=.20, inflation=1.35)
    assert result[0]['predicted_admission'] == 750.
    assert result[0]['deadline'] == 759.
    assert result[0]['slack'] == -24.
    assert result[0]['predicted_completion'] > result[0]['deadline']


def test_deadline_during_launch_finishes_transaction_then_recovers(chain_fake, monkeypatch):
    import asyncio
    from types import SimpleNamespace
    import uavx.flight.asee_feasibility as feasibility
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    names = [f'u{i}' for i in range(14)]
    ex.order = ex._asee_launch_order = names
    ex._asee_mapping_valid = True
    ex.identities = {n: SimpleNamespace(pad=(-600., 30. * i)) for i, n in enumerate(names)}
    for n in names:
        orch.drones[n] = SimpleNamespace(state=SimpleNamespace(
            armed=False, in_air=False, relative_altitude_m=0., velocity_ned=(0., 0., 0.)))
    ex._launch_window_available = Mock(return_value=True)
    ex._asee_reserve_ok = Mock(return_value=True)
    ex._asee_launch_deadline_ok = Mock(return_value=True)
    monkeypatch.setattr(feasibility, 'evaluate', lambda *args: {
        'margins_at_T': {0: 1.}, 'R_max': 1., 'T': 1., 'search_window': 1.})

    async def exercise():
        started = asyncio.Event()
        async def launch(name, target):
            state = orch.drones[name].state
            state.armed = state.in_air = True
            state.relative_altitude_m = 25.
            started.set()
            await asyncio.Event().wait()
        async def tick(now):
            await asyncio.Event().wait()
        def gate(now):
            return started.is_set()
        async def recover():
            assert names[0] in ex.active
            return True
        orch._dispatch = AsyncMock(return_value=True)
        ex._launch_one = AsyncMock(side_effect=launch)
        ex._asee_tick = AsyncMock(side_effect=tick)
        ex._asee_deadline_gate = Mock(side_effect=gate)
        ex._recover_all = AsyncMock(side_effect=recover)
        assert await asyncio.wait_for(ex.run(), 2.) == 'deadline_recovery_start'
        ex._recover_all.assert_awaited_once()
        assert ex._launch_one.await_count == 1
        assert orch._dispatch.await_count >= 1
    asyncio.run(exercise())


def test_launch_refusal_does_not_stop_airborne_outbound_workers(chain_fake, monkeypatch):
    import asyncio
    from types import SimpleNamespace
    import uavx.flight.asee_feasibility as feasibility
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    names = [f'u{i}' for i in range(14)]
    ex.order = ex._asee_launch_order = names
    ex._asee_mapping_valid = True
    ex.identities = {n: SimpleNamespace(pad=(-600., 30. * i)) for i, n in enumerate(names)}
    for n in names:
        orch.drones[n] = SimpleNamespace(state=SimpleNamespace(
            armed=False, in_air=False, relative_altitude_m=0., velocity_ned=(0., 0., 0.)))
    ex._launch_window_available = Mock(return_value=True)
    ex._asee_reserve_ok = Mock(return_value=True)
    ex._asee_launch_deadline_ok = Mock(side_effect=lambda n, now: n != names[1])
    ex._asee_deadline_gate = Mock(return_value=False)
    ex._asee_tick = AsyncMock(return_value=None)
    monkeypatch.setattr(feasibility, 'evaluate', lambda *args: {
        'margins_at_T': {0: 1.}, 'R_max': 1., 'T': 1., 'search_window': 1.})
    async def exercise():
        async def launch(name, target):
            await asyncio.sleep(.01)
            assert not ex._asee_deadline_stop
            ex.active.append(name)
            ex.launched.add(name)
            ex._asee_in_slot.add(name)
            return True
        async def recover():
            assert names[0] in ex._asee_in_slot
            return True
        ex._launch_one = AsyncMock(side_effect=launch)
        ex._recover_all = AsyncMock(side_effect=recover)
        assert await asyncio.wait_for(ex.run(), 2.) == 'deadline_recovery_start'
    asyncio.run(exercise())


def test_deployment_stall_watchdog_reports_reason(chain_fake):
    ex, orch = chain_fake
    name = ex.order[0]
    ex._initial_launch = True
    orch.drones[name].state.velocity_ned = (0., 0., 0.)
    ex._asee_stall_reason[name] = 'leg_clearance'
    ex._asee_deployment_watchdog(0.)
    ex._asee_deployment_watchdog(61.)
    assert 'deployment_stall' in ex._events_path.read_text()
    assert 'leg_clearance' in ex._events_path.read_text()


def test_partial_fleet_followers_compact_in_physical_order_without_outward_moves(chain_fake):
    import asyncio
    from types import SimpleNamespace as NS
    ex, orch = chain_fake
    names = [f'p{i}' for i in range(9)]
    ex.order = list(reversed(names)) + [f'ground{i}' for i in range(5)]
    ex.sweep_y = -475.
    ex._asee_final = True
    ex._asee_queue = names[:]
    ex._asee_charged = []
    slots = l_slots(-475.)
    for i, name in enumerate(names):
        xy = slots[i + (1 if i >= 3 else 0)]
        orch.drones[name] = NS(state=NS(local_x_m=xy[0], local_y_m=xy[1],
            relative_altitude_m=25., armed=True, in_air=True, velocity_ned=(0., 0., 0.)))
        ex._asee_vertices[name] = ()
    moves = []
    async def move(name, target, **kwargs):
        assert ex._asee_arc(target) <= ex._asee_arc(ex._position(name)) + 1e-6
        moves.append(name)
    ex._asee_move = move
    asyncio.run(ex._asee_advance_followers(names[0]))
    assert moves and all(n in names[1:] for n in moves)


def test_landing_preserves_connected_aircraft_but_allows_disconnected_peer(chain_fake):
    ex, orch = chain_fake
    head, peer = ex.order
    ex.cfg.asee_mode = True
    orch.config.gcs.local_x_m, orch.config.gcs.local_y_m, orch.config.gcs.local_z_m = -615., 0., 0.
    orch.config.gcs.comm_range_m = 100.
    a, b = orch.drones[head].state, orch.drones[peer].state
    a.local_x_m, a.local_y_m = ex.identities[head].pad
    orch.config.gcs.local_y_m = a.local_y_m
    a.relative_altitude_m = 25.
    a.armed = a.in_air = True
    a.velocity_ned = (0., 0., 0.)
    b.armed = b.in_air = True
    b.relative_altitude_m = 25.
    b.local_x_m, b.local_y_m = -300., 0.
    assert ex._asee_land_ready(head)
    b.local_x_m, b.local_y_m = a.local_x_m + 70., a.local_y_m
    orch.config.gcs.comm_range_m = 45.
    assert not ex._asee_land_ready(head)


def test_deadline_prediction_excludes_unadmitted_pending_and_orders_by_position(chain_fake):
    ex, orch = chain_fake
    first, second = ex.order
    ex.sweep_y = -475.
    # Reverse physical order relative to the assigned slots.
    orch.drones[first].state.local_x_m, orch.drones[first].state.local_y_m = -470., -200.
    orch.drones[second].state.local_x_m, orch.drones[second].state.local_y_m = -550., 0.
    prediction, _ = ex._asee_deadline_prediction(100.)
    assert [e['vehicle'] for e in prediction] == [second, first]
    s = orch.drones[first].state
    s.armed = s.in_air = False
    s.relative_altitude_m = 0.
    ex._asee_initial_pending.add(first)
    without, _ = ex._asee_deadline_prediction(100.)
    ex._asee_initial_pending.clear()
    baseline, _ = ex._asee_deadline_prediction(100.)
    assert without == baseline
    candidate, _ = ex._asee_deadline_prediction(100., extra=first)
    assert {e['vehicle'] for e in candidate} == {first, second}
    ex._apron.request('LAUNCH', first, 100., 1000., 0)
    assert ex._apron.admit('LAUNCH', first)[0]
    admitted, _ = ex._asee_deadline_prediction(100.)
    assert {e['vehicle'] for e in admitted} == {first, second}


def test_recorded_3169485_recovery_admissions_are_conservative(chain_fake):
    # rf4_3169485_asee_spread: last telemetry at/before loop_exit 373.4 s;
    # admissions from l_chain_events.jsonl, pad positions from initial telemetry.
    from types import SimpleNamespace as NS
    ex, orch = chain_fake
    samples = [
        ('7', -554.505, 30.957, -618., 9., 373.4),
        ('8', -505.404, 30.999, -612., -9., 401.6),
        ('1', -435.025, -28.026, -624., 15., 431.4),
        ('0', -435., -159.067, -624., -15., 463.6),
        ('3', -435., -288.067, -606., 15., 495.8),
        ('2', -470., -326.65, -606., -15., 524.4),
        ('10', -470., -421.65, -624., -9., 553.),
        ('6', -377.919, -439.989, -624., 3., 585.2),
        ('13', -333.35, -475., -618., -15., 617.2),
    ]
    ex.sweep_y = -475.
    ex.order = [s[0] for s in samples]
    ex.identities = {n: NS(pad=(px, py)) for n, x, y, px, py, actual in samples}
    orch.drones = {n: NS(state=NS(local_x_m=x, local_y_m=y, relative_altitude_m=25.,
                                   armed=True, in_air=True))
                   for n, x, y, px, py, actual in samples}
    predicted, _ = ex._asee_deadline_prediction(373.4)
    actual = {n: t for n, x, y, px, py, t in samples}
    for entry in predicted:
        print(f"UAV{entry['vehicle']}: predicted {entry['predicted_admission']:.1f} s, "
              f"actual {actual[entry['vehicle']]:.1f} s")
        assert entry['predicted_admission'] >= actual[entry['vehicle']] - 1e-6


def test_orphan_airborne_is_queued_for_priority_own_pad_recovery(chain_fake):
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    ex._asee_final = True
    name = ex.order[0]
    state = orch.drones[name].state
    state.local_x_m, state.local_y_m = ex.identities[name].pad[:2]
    state.relative_altitude_m = 10.
    state.armed = state.in_air = True
    ex._event = Mock()
    ex._asee_battery = Mock(return_value=500.)
    ex._asee_queue_orphans(405.)
    assert ex._asee_queue[0] == name
    assert ('LANDING', name) in ex._apron.pending
    assert name in ex._apron.recovery_priority
    ex._event.assert_any_call('orphan_airborne', vehicle=name)


def test_priority_column_landing_blocks_other_landing_when_corridor_blocked(chain_fake):
    ex, orch = chain_fake
    priority, other = ex.order
    ex._apron.request('LANDING', priority, 405., 500.)
    ex._apron.recovery_priority.add(priority)
    ex._apron.request('LANDING', other, 405., 450.)
    ex._apron.corridor_blocker = Mock(side_effect=lambda n: other if n == priority else None)
    assert ex._apron.landing_choice() is None
    assert not ex._apron.admit('LANDING', other)[0]


def test_stopped_recovery_can_admit_clear_landing_before_blocked_priority(chain_fake):
    ex, orch = chain_fake
    priority, other = ex.order
    ex._apron.request('LANDING', priority, 405., 500.)
    ex._apron.recovery_priority.add(priority)
    ex._apron.request('LANDING', other, 405., 450.)
    ex._apron.corridor_blocker = Mock(side_effect=lambda n: other if n == priority else None)
    ex._apron.allow_clear_recovery_bypass = True
    assert ex._apron.landing_choice().vehicle == other
    assert ex._apron.admit('LANDING', other)[0]
    assert not ex._apron.admit('LANDING', priority)[0]


def test_started_launch_at_deadline_recovers_before_other_landing(chain_fake):
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    other, launch = ex.order
    state = orch.drones[launch].state
    state.local_x_m, state.local_y_m = ex.identities[launch].pad[:2]
    state.relative_altitude_m = 10.
    state.armed = state.in_air = True
    ex.launched.add(launch)
    ex.starts[launch] = 404.2
    ex._apron.request('LAUNCH', launch, 404.2)
    assert ex._apron.admit('LAUNCH', launch)[0]
    ex._apron.request('LANDING', other, 405., 410.)
    assert ex._asee_on_pad_column(launch)
    assert ex._apron.convert_launch_to_landing(launch, 405., 900., 1)
    assert ex._apron.landing_choice().vehicle == launch
    assert not ex._apron.admit('LANDING', other)[0]
    assert ex._apron.admit('LANDING', launch)[0]


def test_cancelled_fanout_cancels_pending_takeoff_dispatch():
    import asyncio
    import time
    from uavx.flight.fleet_safety import VehicleIdentity
    from uavx.tests.test_fanout_executor import _bare_orchestrator, _planned_schedule
    fleet = [VehicleIdentity('a', 1, (0., 0.))]
    entry = _planned_schedule(fleet, {'a': (100., 0., 25.)})['a']
    orch = _bare_orchestrator(fleet, {'a': 25.})

    async def exercise():
        started, cancelled = asyncio.Event(), asyncio.Event()
        async def dispatch(*args):
            started.set()
            try:
                await asyncio.Event().wait()
            finally:
                cancelled.set()
        orch._dispatch = dispatch
        worker = asyncio.create_task(orch._fly_fanout_vehicle('a', entry, time.monotonic()))
        await asyncio.wait_for(started.wait(), 1.)
        worker.cancel()
        await asyncio.gather(worker, return_exceptions=True)
        assert cancelled.is_set()
    asyncio.run(exercise())


def test_grounded_started_launch_cancelled_and_outbound_first(chain_fake):
    import asyncio
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    grounded, outbound = ex.order
    pad = ex.identities[grounded].pad
    for n, pos, airborne in ((grounded, (*pad[:2], 0.), False),
                             (outbound, (-593., 3., 25.), True)):
        s = orch.drones[n].state
        s.local_x_m, s.local_y_m, s.relative_altitude_m = pos
        s.armed = s.in_air = airborne
    orch.climb_status = {grounded: 'CLIMBING'}
    ex.launched.update(ex.order)  # launch_started precedes arming
    ex._apron.request('LAUNCH', grounded, 0.)
    assert ex._apron.admit('LAUNCH', grounded)[0]
    ex._asee_battery = Mock(return_value=500.)
    ex._confirm = AsyncMock(return_value=True)
    ex._event = Mock()
    async def tick(now):
        assert ex._asee_queue == [outbound]
        assert grounded not in ex.launched
        assert ('LAUNCH', grounded) not in ex._apron.active
        assert grounded not in ex._apron.recovery_priority
        ex.asee_state = 'RECOVERED'
    ex._asee_tick = tick
    assert asyncio.run(ex._recover_all())


def test_post_trigger_takeoff_dispatch_is_blocked(chain_fake):
    import asyncio
    from types import SimpleNamespace
    from uavx.flight.command_delivery import Owner
    from uavx.swarm_orchestrator import SwarmOrchestrator
    ex, fake = chain_fake
    name = ex.order[0]
    ex.cfg.asee_mode = True
    ex._asee_deadline_stop = True
    ex._event = Mock()
    state = fake.drones[name].state
    state.armed = state.in_air = False
    state.relative_altitude_m = 0.
    drone = SimpleNamespace(state=state, takeoff=AsyncMock())
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orch.drones = {name: drone}
    orch.command_ledger = Mock()
    orch._active_chain_executor = ex
    assert not asyncio.run(orch._dispatch(name, 'takeoff', Owner.CLIMB, 25.))
    drone.takeoff.assert_not_awaited()
    ex._event.assert_called_once_with('post_trigger_takeoff_blocked', vehicle=name)


def test_landing_gate_ignores_parked_aircraft_but_blocks_airborne(chain_fake):
    ex, orch = chain_fake
    landing, peer = ex.order
    pad = ex.identities[landing].pad
    for name in ex.order:
        state = orch.drones[name].state
        state.local_x_m, state.local_y_m = pad[:2]
        state.relative_altitude_m = 0.
        state.velocity_ned = (0., 0., 0.)
        state.armed = state.in_air = False
    ex._asee_connected_set = Mock(return_value=set())
    assert ex._asee_land_ready(landing)
    orch.drones[peer].state.armed = orch.drones[peer].state.in_air = True
    assert not ex._asee_land_ready(landing)


@pytest.mark.parametrize('floor,expected_n', [(0, 2), (7, 9)])
def test_coverage_admission_recorded_launch_timeline(chain_fake, monkeypatch, floor, expected_n):
    from types import SimpleNamespace
    import uavx.flight.chain_executor as ce
    monkeypatch.setattr(ce, 'ASEE_MIN_FLEET', floor)
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    ex.cfg.max_speed_mps = 5.
    ex.cfg.recovery_inflation = 1.35
    ex.order = [str(i) for i in range(14)]
    ex.identities = {str(i): SimpleNamespace(pad=SPREAD[BEST_VEHICLES[i]]) for i in range(14)}
    ex._event = Mock()
    times = [0., 38.8, 93.8, 137., 181.2, 196.4, 237.2, 252.4, 302.8, 347.6, 399.5]
    for slot, now in zip(BEST_ORDER, times):
        if now >= 40.6:
            ex._asee_launch_holds['5'] = 40.6
        name = str(slot)
        if not ex._asee_coverage_admit(name, now):
            break
        ex._asee_initial_admitted.add(name)
        ex._launch_admitted_at[name] = now
    event = ex._event.call_args
    assert event.args == ('deployment_capped',)
    n, window = event.kwargs['n'], event.kwargs['W']
    print(f'N={n} W={window:.1f}s')
    assert n == expected_n
    if floor == 0:
        # The 10 s trigger lead extends the window by 23 s; landing stays 33 s.
        assert window == pytest.approx(316.5, abs=0.2)
    proposed_window, proposed_proxy = ex._asee_deployment_proxy(
        list(ex._asee_initial_admitted) + [name], now, name)
    assert proposed_proxy <= event.kwargs['proxy']
    assert not ex._asee_coverage_admit(name, now + 100.)
    assert event.kwargs['proxy'] == pytest.approx(n * window)


def test_partial_fleet_assigns_contiguous_inward_slots_and_assembles(chain_fake):
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    ex.sweep_y = -475.
    a, b = ex.order
    ex.order += [f'parked{i}' for i in range(12)]
    ex.active = [b, a]
    for n, i in ((a, 2), (b, 5)):
        state = orch.drones[n].state
        state.local_x_m, state.local_y_m = l_slots(-475.)[i]
        state.relative_altitude_m = ex.cfg.altitude_m
        state.in_air = state.armed = True
    old = {n: ex._asee_arc(ex._position(n)) for n in ex.active}
    ex._asee_assign_partial_slots()
    assert ex._asee_partial_order == [a, b]
    assert all(ex._asee_arc(slot) <= old[n] for n, slot in zip(ex.active, ex._active_slots()))
    for n, slot in zip(ex.active, ex._active_slots()):
        state = orch.drones[n].state
        state.local_x_m, state.local_y_m, state.relative_altitude_m = slot
    ex._check_formation_complete()
    assert ex._formation_complete and ex.asee_state == 'OPENING_SWEEP'
    assert [ex._asee_arc(p) for p in ex._active_slots()] == pytest.approx([91.65, 186.65])


def test_partial_compaction_commands_only_inward(chain_fake):
    import asyncio
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    ex.sweep_y = -475.
    a, b = ex.order
    ex.active = [a, b]
    for n, i in ((a, 2), (b, 5)):
        state = orch.drones[n].state
        state.local_x_m, state.local_y_m = l_slots(-475.)[i]
        state.relative_altitude_m = ex.cfg.altitude_m
        state.in_air = state.armed = True
    ex._asee_assign_partial_slots()
    moves = []
    async def move(name, target, **kwargs):
        assert ex._asee_arc(target) <= ex._asee_arc(ex._position(name)) + 1e-6
        moves.append((name, target))
        state = orch.drones[name].state
        state.local_x_m, state.local_y_m, state.relative_altitude_m = target
        return True
    ex._asee_move = move
    for _ in range(12):
        asyncio.run(ex._asee_compact_partial())
    assert moves
    assert [ex._asee_arc(ex._position(n)) for n in ex.active] == pytest.approx([91.65, 186.65])


def test_initial_floor_slots_follow_launch_order_without_passing(chain_fake, monkeypatch):
    # Fixture geometry is the 7-aircraft fleet; pin it independent of the default fleet size.
    import uavx.flight.chain_executor as _ce
    monkeypatch.setattr(_ce, "ASEE_MIN_FLEET", 7)
    from types import SimpleNamespace
    ex, _ = chain_fake
    ex.cfg.asee_mode = True
    ex.order = [str(i) for i in range(14)]
    ex._asee_launch_order = [str(i) for i in (5, 12, 9, 3, 8, 4, 0, 1, 2, 6, 7, 10, 11, 13)]
    ex.identities = {n: SimpleNamespace(pad=(-615., 0.)) for n in ex.order}
    indices = [ex._asee_initial_slot_index(n) for n in ex._asee_launch_order[:7]]
    assert indices == list(range(6, -1, -1))
    slots = l_slots(-475.)
    # Every later aircraft terminates before the preceding aircraft's slot.
    assert all(ex._asee_arc(slots[a]) > ex._asee_arc(slots[b])
               for a, b in zip(indices, indices[1:]))
    for index in indices:
        assert launch_route(index, 0., slots[index])[-1] == slots[index]


def test_direct_partial_formation_starts_opening_sweep(chain_fake):
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    ex.sweep_y = -475.
    ex._asee_launch_order = list(ex.order)
    ex.active = list(ex.order)
    for n, index in zip(ex._asee_launch_order, (1, 0)):
        state = orch.drones[n].state
        state.local_x_m, state.local_y_m = l_slots(ex.sweep_y)[index]
        state.relative_altitude_m = ex.cfg.altitude_m
        state.in_air = state.armed = True
    ex._asee_assign_partial_slots()
    ex._check_formation_complete()
    assert ex._formation_complete
    assert ex.asee_state == 'OPENING_SWEEP'


def test_energy_order_launch_route_initial_clearance_and_connectivity():
    from uavx.flight.asee_lchain import launch_route_slot_clearances
    slots = l_slots(-475.)
    for i in range(1, 7):
        assert min(launch_route_slot_clearances(i, 0., -475.)) >= 22.
        assert math.dist(slots[i - 1], slots[i]) <= 95.000001


@pytest.mark.parametrize('slot,sweep_y', [(2, -6.5), (3, -101.5),
                                         (4, -196.5), (5, -291.5), (6, 31.)])
def test_energy_order_route_has_opening_range_clearance_counterexamples(slot, sweep_y):
    from uavx.flight.asee_lchain import launch_route_slot_clearances
    assert min(launch_route_slot_clearances(slot, 0., sweep_y)) < 22.


def test_capped_launch_slots_follow_energy_order(chain_fake):
    ex, _ = chain_fake
    ex.order = [str(i) for i in range(14)]
    ex._asee_launch_order = list(reversed(ex.order))
    ex._asee_capped_slotting = True
    assert [ex._asee_initial_slot_index(n) for n in ex._asee_launch_order[:7]] == list(range(7))


def test_capped_sweep_freezes_until_formation_settled(chain_fake):
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    ex._asee_capped_slotting = True
    ex._formation_complete = True
    ex._asee_initial_pending.add(ex.order[0])
    ex._asee_sweep_tick = 0.
    ex._event = Mock()
    initial = ex.sweep_y
    ex._asee_advance_sweep(10.)
    assert ex.sweep_y == initial
    assert any(call.args[0] == 'capped_sweep_interlock' for call in ex._event.call_args_list)


def test_capped_clearance_waits_retries_and_falls_back_without_duplicate_slots(chain_fake, monkeypatch):
    # Fixture geometry is the 7-aircraft fleet; pin it independent of the default fleet size.
    import uavx.flight.chain_executor as _ce
    monkeypatch.setattr(_ce, "ASEE_MIN_FLEET", 7)
    ex, orch = chain_fake
    ex.order = [str(i) for i in range(14)]
    ex._asee_launch_order = list(ex.order)
    ex._asee_capped_slotting = True
    ex._event = Mock()
    assert ex._asee_initial_slot_index('0') == 0
    ex._asee_launch_route_clear = Mock(return_value=False)
    orch.mission_clock.sim_elapsed_s = 0.
    assert not ex._asee_admit_clear_route('1')
    orch.mission_clock.sim_elapsed_s = 9.
    assert not ex._asee_admit_clear_route('1')
    assert ex._event.call_count == 1
    orch.mission_clock.sim_elapsed_s = 10.
    assert not ex._asee_admit_clear_route('1')
    assert ex._event.call_count == 2
    orch.mission_clock.sim_elapsed_s = 60.
    assert not ex._asee_admit_clear_route('1')
    assert not ex._asee_slot_fallback
    orch.mission_clock.sim_elapsed_s = 61.
    ex._asee_launch_route_clear.side_effect = [False, True]
    assert ex._asee_admit_clear_route('1')
    assert [ex._asee_initial_slot_index(str(i)) for i in range(7)] == [0, 6, 5, 4, 3, 2, 1]


def test_capped_route_guard_ignores_transit_but_checks_stationary_peer(chain_fake):
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    first, candidate = ex.order
    ex.order += [f'parked{i}' for i in range(12)]
    ex._asee_launch_order = list(ex.order)
    ex._asee_capped_slotting = True
    ex._asee_initial_slot_index(first)
    ex._asee_initial_admitted.add(first)
    state = orch.drones[first].state
    state.local_x_m, state.local_y_m = l_slots(ex.sweep_y)[1]
    state.relative_altitude_m = ex.cfg.altitude_m
    state.armed = state.in_air = True
    assert ex._asee_launch_route_clear(candidate)
    ex._asee_in_slot.add(first)
    assert not ex._asee_launch_route_clear(candidate)
    ex._asee_in_slot.clear()
    ex._asee_cycle_yields[first] = (candidate, 0)
    assert not ex._asee_launch_route_clear(candidate)


def test_capped_clearance_retry_admits_original_slot(chain_fake):
    ex, orch = chain_fake
    ex._asee_launch_order = list(ex.order)
    ex._asee_capped_slotting = True
    ex._event = Mock()
    ex._asee_launch_route_clear = Mock(side_effect=[False, True])
    orch.mission_clock.sim_elapsed_s = 0.
    assert not ex._asee_admit_clear_route(ex.order[0])
    orch.mission_clock.sim_elapsed_s = 1.
    assert ex._asee_admit_clear_route(ex.order[0])
    assert not ex._asee_slot_fallback
    assert not ex._asee_clearance_wait


def _ready_resortie(ex, orch):
    ex.cfg.asee_mode = True
    ex._asee_deployment_capped = True
    ex._asee_capped_slotting = True
    ex._asee_first_formation_duration = 100.
    ex._asee_partial_order = list(ex.order)
    ex.sweep_y = 180.
    orch.search_sweep.max_search_sim_s = 3600.
    orch.mission_clock.sim_elapsed_s = 1000.
    for n in ex.order:
        state = orch.drones[n].state
        state.local_x_m, state.local_y_m = ex.identities[n].pad
        state.relative_altitude_m = 0.
        state.armed = state.in_air = False


def test_resortie_preserves_frontier_and_resets_takeoff_bookkeeping(chain_fake):
    ex, orch = chain_fake
    _ready_resortie(ex, orch)
    ex.starts[ex.order[0]] = 42.
    ex._launch_admitted_at[ex.order[0]] = 41.
    assert ex._asee_resortie_plan() is not None
    ex._asee_prepare_resortie()
    assert ex.sweep_y == 180.
    assert not ex.starts and not ex._launch_admitted_at
    assert ex._asee_sortie == 2 and not ex._asee_deadline_stop
    n = ex.order[0]
    orch.drones[n].state.armed = orch.drones[n].state.in_air = True
    ex.starts[n] = 1010.
    predictions, _ = ex._asee_deadline_prediction(1100.)
    assert predictions[0]['deadline'] > 1010.
    assert predictions[0]['deadline'] < 1010. + orch.config.safety.battery.uav_max_flight_time_s


def test_resortie_requires_full_recovery_and_budget(chain_fake):
    ex, orch = chain_fake
    _ready_resortie(ex, orch)
    assert ex._asee_resortie_plan() is not None
    orch.drones[ex.order[0]].state.armed = True
    assert ex._asee_resortie_plan() is None
    orch.drones[ex.order[0]].state.armed = False
    orch.drones[ex.order[0]].state.local_x_m += 10.
    assert ex._asee_resortie_plan() is None
    orch.drones[ex.order[0]].state.local_x_m -= 10.
    orch.search_sweep.max_search_sim_s = 1100.
    assert ex._asee_resortie_plan() is None


def test_deadline_stop_blocks_sweep_before_final_recovery(chain_fake):
    import asyncio
    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    ex._asee_deadline_stop = True
    ex._formation_complete = True
    ex.asee_state = 'OPENING_SWEEP'
    ex._asee_sweep_tick = 0.
    before = ex.sweep_y
    ex._asee_advance_sweep(10.)
    assert ex.sweep_y == before
    assert asyncio.run(ex._asee_tick(10.)) == 'deadline_recovery_start'
    assert ex.sweep_y == before


def test_deadline_recovery_reenters_real_deployment_loop(chain_fake, monkeypatch):
    import asyncio
    from types import SimpleNamespace
    import uavx.flight.asee_feasibility as feasibility

    ex, orch = chain_fake
    names = [f'u{i}' for i in range(14)]
    ex.order = ex._asee_launch_order = names
    ex._asee_mapping_valid = True
    ex.identities = {n: SimpleNamespace(pad=(-600., 30. * i)) for i, n in enumerate(names)}
    for n in names:
        orch.drones[n] = SimpleNamespace(
            state=SimpleNamespace(armed=False, in_air=False, relative_altitude_m=0.,
                                  local_x_m=-600., local_y_m=30. * names.index(n),
                                  velocity_ned=(0., 0., 0.), battery_percentage=100.),
            rx_age_s=lambda _: 0.)
    _ready_resortie(ex, orch)
    ex._asee_sortie_started = 1000.
    ex._asee_deployment_capped = False
    ex._asee_partial_order = list(names[:7])
    ex._launch_window_available = Mock(return_value=True)
    ex._asee_launch_deadline_ok = Mock(return_value=True)
    ex._asee_reserve_ok = Mock(return_value=True)
    orch._dispatch = AsyncMock(return_value=True)
    ex._confirm = AsyncMock(return_value=True)
    monkeypatch.setattr(feasibility, 'evaluate', lambda *args: {
        'margins_at_T': {0: 1.}, 'R_max': 1., 'T': 1., 'search_window': 1.})
    events = []
    ex._event = lambda event, **data: events.append((event, data))

    async def exercise():
        started = set()
        async def launch(name, target):
            started.add(ex._asee_sortie)
            ex._asee_deployment_capped = True
            state = orch.drones[name].state
            state.armed = state.in_air = True
            state.relative_altitude_m = 25.
            ex.starts[name] = orch.mission_clock.sim_elapsed_s
            await asyncio.Event().wait()
        async def tick(now):
            if ex._asee_final:
                for name in names:
                    state = orch.drones[name].state
                    state.armed = state.in_air = False
                    state.relative_altitude_m = 0.
                ex._asee_queue.clear()
                ex._asee_set_state('RECOVERED')
            return None
        ex._launch_one = AsyncMock(side_effect=launch)
        ex._asee_tick = AsyncMock(side_effect=tick)
        ex._asee_deadline_gate = Mock(side_effect=lambda now: ex._asee_sortie in started)
        assert await asyncio.wait_for(ex.run(), 3.) == 'deadline_recovery_start'
        assert started == {1, 2}

    asyncio.run(exercise())
    labels = [event for event, _ in events]
    first_exit = labels.index('loop_exit')
    recovered = next(i for i, (event, data) in enumerate(events)
                     if event == 'asee_state' and data.get('state') == 'RECOVERED')
    decision = next(i for i, (event, data) in enumerate(events)
                    if event == 'resortie_decision' and data['allowed'])
    assert first_exit < recovered < decision < labels.index('resortie_start') < labels.index('termination')
    assert events[decision][1]['frontier'] == 180.
    assert ex.sweep_y == 180.


def test_frontier_route_chooses_shortest_clear_lane():
    from uavx.flight.asee_lchain import launch_route, launch_route_for_frontier, l_slots
    result = launch_route_for_frontier(6, 0., 183.44, ())
    existing = launch_route(6, 0., l_slots(183.44)[6])
    assert result[1] == 'south'
    assert result[3] == pytest.approx(sum(math.dist(a, b) for a, b in zip(result[0], result[0][1:])))
    assert result[3] < sum(math.dist(a, b) for a, b in zip(existing, existing[1:]))


def test_frontier_route_chooses_next_shortest_when_south_blocked():
    from uavx.flight.asee_lchain import launch_route, launch_route_for_frontier, l_slots
    result = launch_route_for_frontier(6, 0., 183.44, ((-300., -31.),))
    existing = launch_route(6, 0., l_slots(183.44)[6])
    assert result[1] == 'far_south'
    assert result[2] >= 22.
    assert result[3] < sum(math.dist(a, b) for a, b in zip(existing, existing[1:]))


def test_frontier_routes_clear_occupied_chain():
    from uavx.flight.asee_lchain import launch_route_for_frontier, launch_route_slot_clearances
    for i in range(1, 7):
        result = launch_route_for_frontier(i, 0., 183.44, (), occupied_slots=range(i))
        assert result is not None
        assert result[2] >= 22.
        if i >= 2:
            # The original northern lane passes too close to slot 1.
            assert min(launch_route_slot_clearances(i, 0., 183.44)) < 22.


def test_frontier_builder_does_not_change_original_launch_route():
    from uavx.flight.asee_lchain import launch_route, l_slots
    assert launch_route(2, 0., l_slots(-475.)[2]) == (
        (-585., 0.), (-575., 31.), (-435., 31.), (-435., l_slots(-475.)[2][1]), l_slots(-475.)[2])


def test_frontier_route_waits_for_blocker():
    from uavx.flight.asee_lchain import launch_route_for_frontier
    assert launch_route_for_frontier(2, 0., 183.44, [(-585., 0.)], occupied_slots=range(2)) is None


def test_frontier_inbound_path_blocks_crossing():
    from uavx.flight.asee_lchain import launch_route_for_frontier
    baseline = launch_route_for_frontier(2, 0., 183.44, ())
    assert baseline is not None
    # All lanes must cross this long barrier after leaving the apron.
    assert launch_route_for_frontier(2, 0., 183.44, (),
        inbound_paths=[((-550., -500.), (-550., 500.))]) is None


def test_frontier_west_leg_avoids_slot_three_south_route():
    from uavx.flight.asee_lchain import l_slots, launch_route_for_frontier
    target = l_slots(183.44)[3]
    south_path = ((-585., 0.), (-575., -31.), (target[0], -31.),
                  (target[0], target[1]), target)
    result = launch_route_for_frontier(2, 0., 183.44, (), inbound_paths=[south_path])
    assert result is not None
    assert result[1] == 'west'
    assert result[2] >= 22.
    assert result[3] < 400.


def test_sortie_two_holding_slots_follow_launch_order():
    from uavx.flight.chain_executor import ChainExecutor
    ex = ChainExecutor.__new__(ChainExecutor)
    ex.order = list('abcdefg')
    ex._asee_launch_order = ex.order[:]
    ex._asee_capped_slotting = True
    ex._asee_sortie = 2
    ex._asee_slot_assignments = {}
    ex._asee_slot_fallback = False
    assert [ex._asee_initial_slot_index(n) for n in ex.order] == list(range(7))


def test_frontier_outer_first_clears_inbound_routes_as_they_progress():
    from uavx.flight.asee_lchain import (
        _point_segment_distance, _segment_distance, l_slots, launch_route_for_frontier,
    )
    slots = l_slots(183.44)
    inbound_paths = []
    occupied_points = []
    for index in reversed(range(7)):
        result = launch_route_for_frontier(index, 0., 183.44, occupied_points,
                                           inbound_paths=inbound_paths)
        assert result is not None
        route = result[0]
        for point in occupied_points:
            assert min(_point_segment_distance(point, a, b)
                       for a, b in zip(route, route[1:])) >= 22. - 1e-9
        for path in inbound_paths:
            assert min((_segment_distance(a, b, c, d)
                       for a, b in zip(route[1:], route[2:])
                       for c, d in zip(path, path[1:])), default=math.inf) >= 22. - 1e-9
        # Earlier launches have progressed to within one metre of their slot.
        target = route[-1]
        previous = next(point for point in reversed(route[:-1]) if point != target)
        length = math.dist(previous, target)
        near = tuple(target[k] + (previous[k] - target[k]) / length for k in range(2))
        inbound_paths.append((near, target))
        occupied_points.extend((near, slots[index]))


def test_sortie2_north_holding_and_transfer_geometry():
    from uavx.flight.asee_lchain import holding_slot, holding_route, l_slots, _point_segment_distance
    import math

    slots = [holding_slot(i, 1) for i in range(7)]
    inside = lambda p: -650 <= p[0] <= 520 and -520 <= p[1] <= 520
    assert all(inside(p) for p in slots)
    assert all(math.dist(a, b) >= 32 for i, a in enumerate(slots) for b in slots[i + 1:])
    for i in range(7):
        route = holding_route(i, 1)
        assert all(_point_segment_distance(p, a, b) >= 22
                   for p in slots[:i] for a, b in zip(route, route[1:]))
    assert all(inside(p) for p in l_slots(475.)[:7])


def test_sortie2_holding_admission_in_trail_and_stationary_clearance(chain_fake):
    ex, orch = chain_fake
    leader, candidate = ex.order
    ex._asee_sortie = 2
    ex._asee_launch_order = ['unused0', 'unused1', leader, candidate]
    ex._asee_slot_assignments[leader] = 2
    ex._allowed = Mock(return_value=True)
    state = orch.drones[leader].state
    state.armed = state.in_air = True
    state.local_x_m, state.local_y_m = -572., 61.
    ex.launching.add(leader)
    assert ex._asee_launch_route_clear(candidate)
    state.local_y_m = 60.9
    assert not ex._asee_launch_route_clear(candidate)
    state.local_y_m = 61.
    ex._asee_in_slot.add(leader)
    assert not ex._asee_launch_route_clear(candidate)
    ex._asee_in_slot.clear()
    ex._asee_slot_assignments[leader] = 3
    assert not ex._asee_launch_route_clear(candidate)


def test_sortie2_sweep_requires_close_tracking(chain_fake):
    ex, orch = _sweep_fixture(chain_fake)
    ex._asee_sortie = 2
    ex._asee_sortie2_frontier = -475.
    ex.sweep_y = 300.
    for n, target in ex._asee_sweep_slots(ex.sweep_y).items():
        orch.drones[n].state.local_x_m, orch.drones[n].state.local_y_m = target[:2]
    orch.drones[ex.order[-1]].state.local_y_m += 4.
    ex._asee_advance_sweep(1.)
    assert ex.sweep_y == 300.


def test_asee_move_latches_carrot_until_relatch_distance():
    """F3: _asee_move keeps the same carrot setpoint until the vehicle approaches within relatch_dist."""
    from types import SimpleNamespace
    import asyncio
    import math
    from uavx.coordinates import gps_to_local_xy
    from uavx.flight.chain_executor import ChainExecutor

    dispatched = []
    pos = [0.0, 0.0, 25.0]

    class _Orch:
        def __init__(self):
            self.drones = {"u0": SimpleNamespace(state=SimpleNamespace(armed=True, local_x_m=0.0, local_y_m=0.0, relative_altitude_m=25.0))}
            self.mission_clock = SimpleNamespace(sim_elapsed_s=10.0)
        def _commandable(self, name):
            return True, "ok"
        def _staged_live_guard(self):
            return False
        async def _dispatch(self, name, op, owner, lat, lon, alt):
            dispatched.append(gps_to_local_xy(lat, lon) + (alt,))
            return True

    ex = object.__new__(ChainExecutor)
    ex.orch = _Orch()
    ex.cfg = SimpleNamespace(max_speed_mps=4.8, altitude_m=25.0, min_separation_m=20.0)
    ex._asee_carrot = {}
    ex._asee_wait_for = {}
    ex._leg_reservations = {}
    ex._asee_move_trace = {}
    ex._asee_blocked_events = {}
    ex._position = lambda n: tuple(pos)
    ex._allowed = lambda pt: True
    ex._hold_separation = lambda: asyncio.sleep(0, result=False)
    ex._leg_clear = lambda n, a, b, commanded_only=True: (True, None)
    ex._event = lambda *a, **kw: None
    ex._asee_move_blocked = lambda *a, **kw: None

    target = (50.0, 0.0, 25.0)
    asyncio.run(ex._asee_move("u0", target, tolerance=3.0))
    first_pose = dispatched[-1]
    assert 12.0 < first_pose[0] < 16.0

    # Small step forward (2.0 m): must keep the exact same latched carrot
    pos[0] = 2.0
    asyncio.run(ex._asee_move("u0", target, tolerance=3.0))
    assert math.dist(dispatched[-1][:2], first_pose[:2]) <= 1e-6

    # Approach within relatch_dist (~8.75 m from first_pose): must advance carrot
    pos[0] = first_pose[0] - 5.0
    asyncio.run(ex._asee_move("u0", target, tolerance=3.0))
    assert dispatched[-1][0] > first_pose[0] + 5.0
