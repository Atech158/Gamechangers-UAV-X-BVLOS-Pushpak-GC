"""Offline checks for the configuration and ordered-recovery primitives."""
import pytest
import yaml

from uavx.config import load_mission_config
from uavx.strategy.l_chain import ordered_rotation_decision


def test_chain_config_loads():
    cfg = load_mission_config('config/l_chain_14uav.yaml')
    assert cfg.strategy.name == 'l_chain'
    assert cfg.gcs.comm_range_m == 100
    assert len(cfg.flight_backend.uavsim_vehicles.split(',')) == 14
    assert cfg.l_chain.recovery_inflation == 1.35
    from uavx.flight.search_sweep import SearchSweep
    sweep = SearchSweep.from_dict(cfg.flight_backend.search_sweep)
    assert sweep.deadline_wall_s == 5400.0
    assert sweep.max_search_sim_s == 3600.0


@pytest.mark.parametrize('section,key,value', [
    ('l_chain', 'altitude_m', 40), ('l_chain', 'max_speed_mps', 5.01),
    ('l_chain', 'sweep_speed_mps', 3.2), ('l_chain', 'recovery_inflation', 1.34),
    ('safety', 'min_separation_m', 19.9), ('flight_backend', 'uavsim_vehicles', ','.join(map(str, range(15)))),
])
def test_rejects_unsafe_chain_config(tmp_path, section, key, value):
    with open('config/l_chain_14uav.yaml') as f:
        raw = yaml.safe_load(f)
    raw[section][key] = value
    p = tmp_path / 'config.yaml'
    p.write_text(yaml.safe_dump(raw))
    with pytest.raises(ValueError, match='unsafe l_chain'):
        load_mission_config(p)


def test_queue_uses_worst_live_airtime_and_inflated_queue():
    decision = ordered_rotation_decision([100, 200, 300], [10, 20, 30], 100, 1200, .25, .20)
    assert decision.action == 'sweep'
    assert decision.remaining_s == pytest.approx(900 - 60 - 1.35 * 230 - 300)
    later = ordered_rotation_decision([100, 200, 600], [10, 20, 30], 100, 1200, .25, .20)
    assert later.action == 'recover'
    assert ordered_rotation_decision([100, 200, 600], [10, 20, 30], 100, 1200, .25, .20, in_transit=True).action == 'wait'


def test_conservative_fourteen_vehicle_queue_is_infeasible():
    decision = ordered_rotation_decision([0] * 14, [0] * 14, 130, 1200, .25, .20)
    assert decision.action == 'recover'
    assert decision.remaining_s == pytest.approx(840 - 1.35 * 13 * 130)


def test_individual_deadline_overrides_order_and_late_queue_starts_rotation():
    from uavx.flight.chain_executor import select_rotation
    args = dict(cycle_s=130, endurance_s=1200, reserve_fraction=.25, critical_fraction=.20)
    late_queue = select_rotation([0] * 14, [0] * 14, **args)
    assert (late_queue.index, late_queue.reason) == (0, 'ordered')
    urgent = select_rotation([0, 840, 0], [0, 0, 0], **args)
    assert (urgent.index, urgent.reason) == (1, 'individual_deadline')
    assert select_rotation([0, 0], [0, 0], in_transit=True, **args).index is None


def test_measured_separation_and_root_extent_reachability():
    from uavx.flight.chain_executor import measured_separation_holds, root_can_reach_extent
    holds, minimum = measured_separation_holds([(0, 0, 0), (0, 0, 19), (100, 0, 0)], 20)
    assert holds == {0, 1}
    assert minimum == 19
    assert not root_can_reach_extent((-615, 0, 1.5), (-500, 500, -500, 500), 25, 100)
    with pytest.raises(ValueError):
        measured_separation_holds([(float('nan'), 0, 0)], 20)


def test_cycle_estimate_is_positive(tmp_path):
    with open('config/l_chain_14uav.yaml') as f:
        raw = yaml.safe_load(f)
    raw['l_chain']['rotation_cycle_estimate_s'] = 0
    path = tmp_path / 'config.yaml'
    path.write_text(yaml.safe_dump(raw))
    with pytest.raises(ValueError, match='unsafe l_chain'):
        load_mission_config(path)


def test_fourteen_slots_include_geofenced_corridor_root():
    import math
    from uavx.coordinates import local_xy_to_gps
    from uavx.flight.mavsdk_interface import UAVTelemetryState
    from uavx.safety.safety_monitor import SafetyMonitor
    from uavx.strategy.l_chain import ChainGeometry

    cfg = load_mission_config('config/l_chain_14uav.yaml')
    monitor = SafetyMonitor(cfg.safety)

    def allowed(p):
        lat, lon = local_xy_to_gps(p[0], p[1])
        state = UAVTelemetryState('test', in_air=True, latitude_deg=lat, longitude_deg=lon,
                                  local_x_m=p[0], local_y_m=p[1], relative_altitude_m=p[2])
        return monitor.check_geofence(state) is None

    root = (cfg.gcs.local_x_m, cfg.gcs.local_y_m, cfg.gcs.local_z_m)
    geometry = ChainGeometry(root, (-500, 500, -500, 500), cfg.l_chain.altitude_m,
                             cfg.l_chain.link_target_m, cfg.gcs.comm_range_m,
                             cfg.safety.min_separation_m, allowed)
    points = geometry.slots(14, -475)
    assert points[0][0] < -500
    assert all(allowed(p) for p in points)
    assert math.dist(root, points[0]) <= 95 + 1e-8
    assert all(math.dist(a, b) <= 95 + 1e-8 for a, b in zip(points, points[1:]))
    assert all(math.dist(a, b) >= 20 for i, a in enumerate(points) for b in points[i + 1:])
    with pytest.raises(ValueError, match='outside bounds'):
        ChainGeometry(root, geometry.bounds, 25, 95, 100).slots(14, -475)


@pytest.fixture
def chain_fake(tmp_path):
    from types import SimpleNamespace as NS
    from unittest.mock import AsyncMock, Mock
    from uavx.flight.chain_executor import ChainExecutor
    from uavx.flight.fanout_launch import ScheduledLaunch, TimedPoint, Trajectory
    from uavx.strategy.l_chain import ChainGeometry

    cfg = load_mission_config('config/l_chain_14uav.yaml')
    cfg.logging.output_dir = str(tmp_path)
    cfg.l_chain.asee_mode = False  # This fixture exercises the legacy executor.
    identities = [NS(name='u1', sysid=1, pad=(-600., -100.)), NS(name='u2', sysid=2, pad=(-600., 100.))]
    states = [NS(local_x_m=-522.95, local_y_m=0., relative_altitude_m=25., armed=True, in_air=True),
              NS(local_x_m=-470., local_y_m=-70., relative_altitude_m=25., armed=True, in_air=True)]
    drones = {v.name: NS(state=s) for v, s in zip(identities, states)}
    entries = {}
    for v in identities:
        trajectory = Trajectory(v.name, 'search', 'test', (TimedPoint(0., (*v.pad, 25.)),
                                                            TimedPoint(1., (-500., 0., 25.))))
        entries[v.name] = ScheduledLaunch(0, 'search', trajectory, 0.)
    clock = NS(sim_elapsed_s=0., update=Mock(), start=Mock())
    orch = NS(config=cfg, fleet_identities=identities, drones=drones, mission_clock=clock,
              _active_vehicle_ids=Mock(return_value={'u1', 'u2'}),
              _wave_fanout_schedule=Mock(return_value=entries), _fly_fanout_vehicle=AsyncMock(return_value=True),
              _fanout_wait_at=AsyncMock(return_value=True), _dispatch=AsyncMock(return_value=True),
              _hop_safety_tick=AsyncMock(), _staged_live_guard=Mock(return_value=None),
              _progress_stopped=Mock(return_value=False), _stop_request=None,
              _commandable=Mock(return_value=(True, '')), _reporting_tick=Mock(), _reporting_task=None,
              route_dtn_packets_and_process_acks=Mock(), _recover_fanout_search_tiered=AsyncMock(), _recover_fanout_search=AsyncMock(),
              _confirm_fleet_recovery=AsyncMock(), _recovery_ground_status=Mock(return_value='ON_PAD'),
              altitude_plan=NS(altitude=Mock(return_value=25.)),
              fleet_safety_cfg=NS(climb_timeout_wall_s=1., hold_speed_max_mps=.5), flight_profile=None,
              search_sweep=NS(endurance_reserve_fraction=.25, max_search_sim_s=10.),
              _tick_s=Mock(return_value=.001))
    geometry = ChainGeometry((-615, 0, 1.5), (-500, 500, -500, 500), 25, 95, 100)
    ex = ChainExecutor(orch, geometry, cfg.l_chain)
    return ex, orch


def test_opening_waits_for_all_aircraft_at_slots(chain_fake):
    import asyncio
    from unittest.mock import Mock

    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    ex.active = list(ex.order)
    slots = [ex._position(n) for n in ex.order]
    ex._active_slots = Mock(return_value=slots)
    ex._slots = Mock(return_value=slots)
    ex._allowed = Mock(return_value=True)
    initial_y = ex.sweep_y
    orch.drones[ex.order[-1]].state.in_air = False
    ex._check_formation_complete()
    asyncio.run(ex._move_chain())
    assert not ex._formation_complete
    assert ex.sweep_y == initial_y
    orch.drones[ex.order[-1]].state.in_air = True
    slots[-1] = (slots[-1][0] + 7, *slots[-1][1:])
    ex._check_formation_complete()
    assert not ex._formation_complete
    slots[-1] = ex._position(ex.order[-1])
    ex._check_formation_complete()
    assert ex._formation_complete
    asyncio.run(ex._move_chain())
    assert ex.sweep_y > initial_y


def test_chain_launch_uses_existing_fanout_and_arrival(chain_fake):
    import asyncio
    from unittest.mock import AsyncMock
    ex, orch = chain_fake
    ex._wait_leg_clear = AsyncMock(return_value=True)
    target = (-520., 0., 25.)
    assert asyncio.run(ex._launch_one('u1', target))
    args = orch._fly_fanout_vehicle.await_args.args
    assert args[0] == 'u1' and args[1].trajectory.points[-1].position == target
    orch._fanout_wait_at.assert_awaited_once_with('u1', target, 1., tolerance_m=ex.cfg.slot_tolerance_m)
    orch._fly_fanout_vehicle.reset_mock()
    orch._fly_fanout_vehicle.return_value = False
    assert not asyncio.run(ex._launch_one('u2', target))
    assert 'u2' not in ex.active


def test_chain_moves_are_clipped_and_refuse_unsafe_targets(chain_fake):
    import asyncio
    import math
    from unittest.mock import Mock
    from uavx.coordinates import gps_to_local_xy
    from uavx.flight.command_delivery import Owner
    ex, orch = chain_fake
    ex.active = ['u1']
    pos = ex._position('u1')
    ex._slots = Mock(return_value=[(-470., 0., 25.)])
    asyncio.run(ex._move_chain(1., advance=False))
    call = orch._dispatch.await_args.args
    assert call[:3] == ('u1', 'goto_location', Owner.CLIMB)
    assert math.dist(pos, (*gps_to_local_xy(call[3], call[4]), call[5])) == pytest.approx(5.)
    orch._dispatch.reset_mock()
    ex._slots.return_value = [(600., 0., 25.)]
    asyncio.run(ex._move_chain(1., advance=False))
    assert ex.failure == 'CHAIN_TARGET_REFUSED'
    orch._dispatch.assert_not_awaited()
    ex.failure = None
    ex._slots.return_value = [(-470., 0., 40.)]
    asyncio.run(ex._move_chain(1., advance=False))
    assert ex.failure == 'CHAIN_TARGET_REFUSED'
    orch._dispatch.assert_not_awaited()


def test_chain_separation_holds_both_and_freezes_sweep(chain_fake):
    import asyncio
    ex, orch = chain_fake
    ex.active = ['u1', 'u2']
    orch.drones['u2'].state.local_x_m = orch.drones['u1'].state.local_x_m + 10
    orch.drones['u2'].state.local_y_m = 0
    original = ex.sweep_y
    asyncio.run(ex._move_chain())
    assert ex.sweep_y == original
    assert {c.args[0] for c in orch._dispatch.await_args_list} == {'u1', 'u2'}
    assert all(c.args[1] == 'hold' for c in orch._dispatch.await_args_list)


def test_chain_rotation_confirms_before_recharge_and_uses_own_pad(chain_fake):
    import asyncio
    from unittest.mock import patch
    ex, orch = chain_fake
    ex.active = ['u1']
    ex.starts['u1'] = 0.
    orch.mission_clock.sim_elapsed_s = 100.
    with patch('uavx.mission_campaign.refresh_charge') as refresh:
        asyncio.run(ex._rotate_one('u1'))
    orch._recover_fanout_search.assert_awaited_once_with(['u1'])
    orch._confirm_fleet_recovery.assert_awaited_once()
    refresh.assert_not_called()
    assert ex.failure == 'RECOVERY_UNCONFIRMED'
    assert ex.campaign['u1'].sorties == 0
    assert all(c.args[1] != 'land' for c in orch._dispatch.await_args_list)


def test_chain_confirmed_recharge_precedes_relaunch(chain_fake):
    import asyncio
    from dataclasses import replace
    from unittest.mock import AsyncMock, patch
    ex, orch = chain_fake
    ex.active = ['u1']
    ex.starts['u1'] = 0.
    orch.mission_clock.sim_elapsed_s = 100.
    state = orch.drones['u1'].state
    state.armed = state.in_air = False
    ex.campaign_cfg = replace(ex.campaign_cfg, turnaround_s=0.)
    ex._launch_one = AsyncMock(return_value=True)
    with patch('uavx.mission_campaign.refresh_charge', wraps=__import__(
            'uavx.mission_campaign', fromlist=['refresh_charge']).refresh_charge) as refresh:
        asyncio.run(ex._rotate_one('u1'))
    refresh.assert_called_once()
    ex._launch_one.assert_awaited_once()
    assert ex.campaign['u1'].flown_since_charge_s == 0


def test_chain_tick_supervises_and_routes(chain_fake):
    import asyncio
    from unittest.mock import AsyncMock
    ex, orch = chain_fake
    ex._move_chain = AsyncMock(return_value=True)
    assert asyncio.run(ex._tick(5.)) is None
    orch._hop_safety_tick.assert_awaited_once()
    orch._staged_live_guard.assert_called_once()
    orch.route_dtn_packets_and_process_acks.assert_called_once_with(5.)
    orch._reporting_tick.assert_called_once()


def test_chain_final_recovery_requires_ground_confirmation(chain_fake):
    import asyncio
    ex, orch = chain_fake
    ex.launched = {'u1', 'u2'}
    assert not asyncio.run(ex._recover_all())
    orch._recover_fanout_search.assert_awaited_once_with(['u2', 'u1'])
    for drone in orch.drones.values():
        drone.state.armed = drone.state.in_air = False
    assert asyncio.run(ex._recover_all())
    assert [c.args[0] for c in orch._recover_fanout_search.await_args_list] == [['u2', 'u1'], ['u2', 'u1']]


@pytest.mark.parametrize('starts,cycle,expected', [({'u1': 0., 'u2': 0.}, 1000., 'u1'),
                                                    ({'u1': 0., 'u2': -1000.}, 130., 'u2')])
def test_chain_rotation_order_and_individual_override(chain_fake, starts, cycle, expected):
    import asyncio
    from unittest.mock import AsyncMock
    ex, orch = chain_fake
    ex.cfg.return_feasibility_model = "serial_legacy"
    ex.active = ['u1', 'u2']
    ex.starts = starts
    ex.cycle_s = cycle
    ex.opening_sweep_done = True
    ex._move_chain = AsyncMock(return_value=True)
    async def exercise():
        release = asyncio.Event()
        async def rotate(_name):
            await release.wait()
        ex._rotate_one = AsyncMock(side_effect=rotate)
        await ex._tick(0.)
        assert ex.rotation_task is not None
        first = ex.rotation_task
        await ex._tick(1.)
        assert ex.rotation_task is first
        release.set()
        await first

    asyncio.run(exercise())
    ex._rotate_one.assert_awaited_once_with(expected)


def test_chain_run_reports_unconfirmed_recovery_and_excludes_failed_launch(chain_fake):
    import asyncio
    from unittest.mock import AsyncMock
    ex, orch = chain_fake
    ex._wait_leg_clear = AsyncMock(return_value=True)
    ex._contract = AsyncMock()
    orch.search_sweep.max_search_sim_s = 0.
    orch._fly_fanout_vehicle.side_effect = [False, True]
    result = asyncio.run(ex.run())
    assert result == 'RECOVERY_UNCONFIRMED'
    assert ex.active == []
    orch._recover_fanout_search.assert_awaited_once_with(['u1'])
    assert orch._confirm_fleet_recovery.await_count == 2


def test_launch_leg_waits_until_peer_and_slot_clear(chain_fake):
    import asyncio
    from unittest.mock import Mock
    ex, orch = chain_fake
    ex.active = ['u2']
    state = orch.drones['u1'].state
    state.local_x_m, state.local_y_m = -600., 0.
    peer = orch.drones['u2'].state
    peer.local_x_m, peer.local_y_m = -500., 0.
    ex._active_slots = Mock(side_effect=lambda: [ex._position('u2')])

    async def exercise():
        task = asyncio.create_task(ex._wait_leg_clear('u1', (-400., 0., 25.)))
        for _ in range(20):
            if orch._hop_safety_tick.await_count:
                break
            await asyncio.sleep(.001)
        assert not task.done()
        assert orch._hop_safety_tick.await_count
        peer.local_y_m = 100.
        assert await asyncio.wait_for(task, .5)
    asyncio.run(exercise())
    assert 'leg_wait' in ex._events_path.read_text()


def test_rejoin_side_lane_and_arrival_before_release(chain_fake):
    import asyncio
    from unittest.mock import AsyncMock
    ex, orch = chain_fake
    ex.in_transit = 'u1'
    ex._wait_leg_clear = AsyncMock(return_value=True)
    target = (-470., -100., 25.)
    assert asyncio.run(ex._launch_one('u1', target))
    trajectory = orch._fly_fanout_vehicle.await_args.args[1].trajectory
    lane = [p.position for p in trajectory.points if p.position[0] == -572.]
    assert len(lane) == 1
    assert (-470. - lane[0][0]) >= orch.config.safety.min_separation_m + 5.
    assert lane[-1][1] == target[1]
    assert orch._fly_fanout_vehicle.await_args.kwargs['leg_guard'] == ex._wait_leg_clear
    orch._fanout_wait_at.assert_awaited_once()
    assert 'u1' in ex.active


def test_separation_hold_includes_rejoining_aircraft(chain_fake):
    import asyncio
    ex, orch = chain_fake
    ex.active = ['u2']
    ex.in_transit = 'u1'
    a, b = orch.drones['u1'].state, orch.drones['u2'].state
    b.local_x_m, b.local_y_m = a.local_x_m + 10., a.local_y_m
    assert asyncio.run(ex._hold_separation())
    assert {call.args[0] for call in orch._dispatch.await_args_list} == {'u1', 'u2'}


def test_contraction_moves_root_first_with_clipped_steps(chain_fake):
    import asyncio
    import math
    from uavx.coordinates import gps_to_local_xy
    ex, orch = chain_fake
    ex.active = ['u1', 'u2']
    positions = ex._slots(2)
    for name, position in zip(ex.active, positions):
        s = orch.drones[name].state
        s.local_x_m, s.local_y_m, s.relative_altitude_m = position
    targets = [(positions[0][0] - 15., positions[0][1], 25.),
               (positions[1][0] - 15., positions[1][1], 25.)]
    assert not asyncio.run(ex._move_chain(1., advance=False, targets=targets, root_first=True))
    orch._dispatch.assert_awaited_once()
    call = orch._dispatch.await_args.args
    assert call[0] == 'u1'
    assert math.dist(positions[0], (*gps_to_local_xy(call[3], call[4]), call[5])) == pytest.approx(5.)


def test_contraction_reduces_link_budget(chain_fake):
    import asyncio
    import json
    from uavx.coordinates import gps_to_local_xy
    ex, orch = chain_fake
    ex.active = ['u1', 'u2']
    for name, point in zip(ex.active, ex._slots(2)):
        state = orch.drones[name].state
        state.local_x_m, state.local_y_m, state.relative_altitude_m = point
    def tick():
        orch.mission_clock.sim_elapsed_s += 1.
    async def dispatch(name, operation, owner, *args):
        if operation == 'goto_location':
            state = orch.drones[name].state
            state.local_x_m, state.local_y_m = gps_to_local_xy(args[0], args[1])
            state.relative_altitude_m = args[2]
        return True
    orch.mission_clock.update.side_effect = tick
    orch._dispatch.side_effect = dispatch
    asyncio.run(ex._contract())
    events = [json.loads(line) for line in ex._events_path.read_text().splitlines()]
    budgets = [e['link_budget_m'] for e in events if e['event'] == 'contraction']
    assert budgets and budgets[0] < ex.geometry.link_budget
    assert budgets == sorted(budgets, reverse=True)


def test_single_recovery_leg_checks_other_chain_members(chain_fake):
    from unittest.mock import Mock
    from uavx.swarm_orchestrator import SwarmOrchestrator
    ex, orch = chain_fake
    a, b = orch.drones['u1'].state, orch.drones['u2'].state
    a.local_x_m, a.local_y_m, a.relative_altitude_m = -600., -100., 25.
    b.local_x_m, b.local_y_m, b.relative_altitude_m = -500., -100., 25.
    a.velocity_ned = b.velocity_ned = (0., 0., 0.)
    orch._fanout_obstacles = Mock(return_value={})
    orch.fleet_safety_cfg.position_error_m = 1.
    orch.fleet_safety_cfg.hold_speed_max_mps = .5
    problem = SwarmOrchestrator._fanout_recovery_leg_guard(orch, 'u1', (-400., -100., 25.), [])
    assert 'u1/u2' in problem and 'corridor clearance' in problem


def test_return_slack_remains_serial_even_for_separate_pads(chain_fake):
    from uavx.flight.chain_executor import return_queue_slack
    from unittest.mock import patch
    ex, _ = chain_fake
    ex.cfg.return_feasibility_model = "serial_legacy"
    ex.active = ['u1', 'u2']
    ex.starts = {'u1': 0., 'u2': 0.}
    ex._launch_targets = {}
    with patch('uavx.flight.chain_executor.return_queue_slack', wraps=return_queue_slack) as queue:
        ex._return_slack(10.)
    assert len(queue.call_args.args) == 2


def test_rejoining_aircraft_not_active_until_arrival_confirmed(chain_fake):
    import asyncio
    from unittest.mock import AsyncMock
    ex, orch = chain_fake
    ex.in_transit = 'u1'
    ex._wait_leg_clear = AsyncMock(return_value=True)
    target = (-470., -100., 25.)

    async def exercise():
        arrival = asyncio.Event()
        async def wait_at(*args, **kwargs):
            await arrival.wait()
            return True
        orch._fanout_wait_at.side_effect = wait_at
        task = asyncio.create_task(ex._launch_one('u1', target))
        for _ in range(20):
            if orch._fanout_wait_at.await_count:
                break
            await asyncio.sleep(.001)
        assert 'u1' not in ex.active
        assert not task.done()
        arrival.set()
        assert await task
        assert 'u1' in ex.active
    asyncio.run(exercise())


def test_fanout_checks_each_leg_immediately_before_dispatch():
    import asyncio
    import time
    from uavx.flight.fleet_safety import VehicleIdentity
    from uavx.tests.test_fanout_executor import _bare_orchestrator, _planned_schedule
    fleet = [VehicleIdentity('a', 1, (0., 0.))]
    schedule = _planned_schedule(fleet, {'a': (100., 0., 20.)})
    orch = _bare_orchestrator(fleet, {'a': 20.})
    orch.fleet_safety_cfg.staged_departure = False
    calls = []
    async def dispatch(name, op, owner, *args):
        calls.append(op)
        return True
    async def guard(name, target):
        calls.append('guard')
        return False
    orch._dispatch = dispatch
    assert not asyncio.run(orch._fly_fanout_vehicle('a', schedule['a'], time.monotonic(), leg_guard=guard))
    assert calls == ['takeoff', 'guard']


def test_side_lane_stays_clear_of_occupied_polyline(chain_fake):
    from unittest.mock import Mock
    ex, orch = chain_fake
    ex.active = ['u1', 'u2']
    a, b = orch.drones['u1'].state, orch.drones['u2'].state
    a.local_x_m, a.local_y_m = -500., -100.
    b.local_x_m, b.local_y_m = -500., 100.
    ex._active_slots = Mock(side_effect=lambda: [ex._position('u1'), ex._position('u2')])
    assert ex._side_lane_clear((-572., -100., 25.), (-572., 100., 25.))
    assert not ex._side_lane_clear((-520., -100., 25.), (-520., 100., 25.))


def test_lchain_recovery_uses_own_pad(chain_fake):
    from uavx.swarm_orchestrator import SwarmOrchestrator
    ex, orch = chain_fake
    orch._fanout_recovery_order = lambda remaining, fleet: sorted(remaining)
    orch.parked_identities = []
    orch._fanout_pad_landings = {}
    fleet = ex.identities
    result = SwarmOrchestrator._plan_recovery_release_wave(orch, {'u1'}, fleet, set())
    assert result[0][1] == fleet['u1'].pad


def test_lchain_recovery_timeout_escalates_to_hold(chain_fake):
    import asyncio
    from unittest.mock import AsyncMock
    from uavx.swarm_orchestrator import SwarmOrchestrator
    ex, orch = chain_fake
    orch.fleet_safety_cfg.recovery_timeout_wall_s = .01
    orch.safety_timeline = {'fanout_recovery': {}}
    orch._fanout_obstacles = lambda: {}
    async def stuck(_):
        await asyncio.sleep(10)
    orch._recover_fanout_search_tiered = stuck
    asyncio.run(SwarmOrchestrator._recover_fanout_search(orch, ['u1']))
    assert orch._termination_reason == 'SAFETY_RECOVERY_STALLED'
    orch._dispatch.assert_awaited_once()


def test_fourteen_vehicle_tick_budget_and_responsiveness(tmp_path):
    import asyncio
    import time
    from scripts.diag.profile_l_chain import build
    from uavx.flight.chain_executor import TICK_BUDGET_S
    ex = build(tmp_path)
    points = ex._slots(14)
    ex.active = list(ex.order)
    ex.starts = {name: 0 for name in ex.order}
    for name, point in zip(ex.order, points):
        state = ex.orch.drones[name].state
        state.local_x_m, state.local_y_m, state.relative_altitude_m = point
        state.armed = state.in_air = True
    async def exercise():
        ran = asyncio.Event()
        async def observer():
            await asyncio.sleep(0)
            ran.set()
        observer_task = asyncio.create_task(observer())
        started = time.monotonic()
        result = await ex._tick(0)
        elapsed = time.monotonic() - started
        assert ran.is_set()
        assert result is None
        assert elapsed < TICK_BUDGET_S
        if ex.rotation_task:
            ex.rotation_task.cancel()
            await asyncio.gather(ex.rotation_task, return_exceptions=True)
        await observer_task
    asyncio.run(exercise())


def test_tick_budget_stops_before_later_move(chain_fake, monkeypatch):
    import asyncio
    import time
    ex, orch = chain_fake
    ex.active = ['u1', 'u2']
    ex.starts = {'u1': 0, 'u2': 0}
    monkeypatch.setattr('uavx.flight.chain_executor.TICK_BUDGET_S', .001)
    original = ex._allowed
    def slow_allowed(point):
        time.sleep(.002)
        return original(point)
    ex._allowed = slow_allowed
    assert asyncio.run(ex._tick(0)) == 'CHAIN_TICK_BUDGET_EXCEEDED'
    orch._dispatch.assert_not_awaited()


def test_config_altitude_flows_to_plan_takeoff_and_monitor():
    import asyncio
    import time
    from types import SimpleNamespace as NS
    from unittest.mock import AsyncMock, Mock
    from uavx.flight.fleet_safety import FleetSafetyConfig, VehicleIdentity
    from uavx.flight.fanout_launch import ScheduledLaunch, TimedPoint, Trajectory
    from uavx.swarm_orchestrator import SwarmOrchestrator, _staged_altitude_plan
    from uavx.tests.test_fanout_executor import _bare_orchestrator

    cfg = load_mission_config('config/l_chain_14uav.yaml')
    fc = FleetSafetyConfig.from_dict(cfg.flight_backend.fleet_safety)
    identity = VehicleIdentity('u', 1, (-606., -15.))
    plan = _staged_altitude_plan(cfg, fc, [identity], 40.)
    assert plan.altitude('u') == cfg.l_chain.altitude_m == 25.
    assert fc.layer_tolerance_m == 1.5
    orch = _bare_orchestrator([identity], {'u': 15.})
    orch.altitude_plan = plan
    orch.fleet_safety_cfg = fc
    orch._fanout_search_enabled = lambda: False
    orch._dispatch = AsyncMock(return_value=True)
    trajectory = Trajectory('u', 'search', 'test', (TimedPoint(0., (-606., -15., 25.)), TimedPoint(1., (-605., -15., 25.))))
    entry = ScheduledLaunch(0, 'search', trajectory, 0.)
    assert asyncio.run(orch._fly_fanout_vehicle('u', entry, time.monotonic()))
    assert orch._dispatch.await_args_list[0].args[3] == 25.

    state = NS(armed=True, relative_altitude_m=26.51)
    orch.drones = {'u': NS(state=state)}
    orch._commandable = lambda name: (True, '')
    orch._telemetry_capable = lambda drone: False
    orch._deadline_check = Mock()
    orch._link_protection_tick = Mock()
    orch._autopilot_failsafe_tick = Mock()
    orch._flight_integrity_tick = Mock()
    orch._launched_vehicles = set()
    orch._flight_armed_seen = set()
    orch._flight_airborne_seen = set()
    orch._comms_now_s = 0.
    orch._separation_tick = Mock()
    orch._separation_guard_tick = AsyncMock()
    orch._supervisor_sim_s = lambda: 0.
    orch.launch_waves = [['u']]
    orch.vehicle_outcomes = {}
    orch.failsafe_supervisors = {}
    orch._hop_safety_event = Mock()
    orch._interrupt_climbs = AsyncMock()
    asyncio.run(SwarmOrchestrator._takeoff_safety_tick(orch, {}))
    event = orch._hop_safety_event.call_args
    assert event.args[1] == 'CLIMB_ALTITUDE_OVERSHOOT'
    assert 'layer 25.0 + 1.5' in event.args[2]
    assert orch._interrupt_climbs.await_args.args[0][0][2] == 'ALTITUDE_OVERSHOOT'

    # A returning vehicle can legitimately be above its launch layer while
    # another takeoff runs the same fleet-wide safety tick.
    orch.climb_status['u'] = 'RETURNING'
    orch._hop_safety_event.reset_mock()
    asyncio.run(SwarmOrchestrator._takeoff_safety_tick(orch, {}))
    orch._hop_safety_event.assert_not_called()


def test_rotation_claims_return_before_recovery_yields(chain_fake):
    import asyncio
    from unittest.mock import AsyncMock
    ex, orch = chain_fake
    ex.active = ['u1', 'u2']
    ex.starts = {'u1': 0., 'u2': 0.}
    ex._deadline_deferred = {'u2'}
    orch.climb_status = {'u1': 'CLIMBED', 'u2': 'CLIMBED'}
    seen = []

    async def recover(names):
        seen.append((names[0], orch.climb_status[names[0]]))
        await asyncio.sleep(0)

    orch._recover_fanout_search = recover
    ex._confirm = AsyncMock(return_value=True)
    ex.finishing = True
    asyncio.run(ex._rotate_one('u1'))
    assert seen == [('u2', 'RETURNING'), ('u1', 'RETURNING')]
    assert orch.climb_status == {'u1': 'LANDED', 'u2': 'LANDED'}


def test_blocked_leg_clearance_times_out(chain_fake):
    import asyncio
    from unittest.mock import Mock
    ex, orch = chain_fake
    orch.fleet_safety_cfg.climb_timeout_wall_s = .005
    ex._leg_clear = Mock(return_value=(False, 'peer'))
    ex._allowed = Mock(return_value=True)
    ex._hold_separation = __import__('unittest.mock', fromlist=['AsyncMock']).AsyncMock()
    assert not asyncio.run(ex._wait_leg_clear('u1', (-500., 0., 25.)))
    assert 'clearance timeout' in ex._events_path.read_text()


def test_initial_failed_launch_stops_before_next_vehicle(chain_fake):
    import asyncio
    from unittest.mock import AsyncMock, Mock
    ex, orch = chain_fake
    ex._slots = Mock(return_value=[(-520., 0., 25.), (-500., 0., 25.)])
    ex._launch_one = AsyncMock(return_value=False)
    ex._recover_all = AsyncMock(return_value=True)
    result = asyncio.run(ex.run())
    assert result == 'CHAIN_LAUNCH_FAILED'
    ex._launch_one.assert_awaited_once()


def test_launches_are_serial_until_previous_route_finishes(chain_fake):
    import asyncio
    from unittest.mock import AsyncMock, Mock
    ex, orch = chain_fake
    ex.cfg.max_concurrent_launches = 1
    ex._slots = Mock(return_value=[(-520., 0., 25.), (-500., 0., 25.)])
    ex._recover_all = AsyncMock(return_value=True)
    orch.search_sweep.max_search_sim_s = 0.

    async def exercise():
        first_started, finish_first = asyncio.Event(), asyncio.Event()
        calls = []
        async def launch(name, target):
            calls.append(name)
            if name == 'u1':
                first_started.set()
                await finish_first.wait()
            ex.launched.add(name)
            return True
        ex._launch_one = AsyncMock(side_effect=launch)
        task = asyncio.create_task(ex.run())
        await asyncio.wait_for(first_started.wait(), .5)
        await asyncio.sleep(.01)
        assert calls == ['u1']
        finish_first.set()
        await asyncio.wait_for(task, .5)
        assert calls == ['u1', 'u2']
    asyncio.run(exercise())


def test_search_budget_does_not_report_incomplete_coverage_as_completed(chain_fake):
    import asyncio
    from types import SimpleNamespace
    from unittest.mock import AsyncMock, Mock
    ex, orch = chain_fake
    ex._slots = Mock(return_value=[(-520., 0., 25.), (-500., 0., 25.)])
    ex._recover_all = AsyncMock(return_value=True)
    orch.search_sweep.max_search_sim_s = 0.
    orch.frame_coverage = SimpleNamespace(stats=lambda: {'fraction_observed': 0.25})
    async def launch(name, target):
        ex.active.append(name)
        ex.launched.add(name)
        ex.starts[name] = orch.mission_clock.sim_elapsed_s
        return True
    ex._launch_one = AsyncMock(side_effect=launch)
    assert asyncio.run(ex.run()) == 'COVERAGE_INCOMPLETE'


def test_search_budget_starts_after_deferred_launch_finishes(chain_fake):
    import asyncio
    from types import SimpleNamespace
    from unittest.mock import AsyncMock, Mock
    ex, orch = chain_fake
    ex._slots = Mock(return_value=[(-520., 0., 25.), (-500., 0., 25.)])
    ex._recover_all = AsyncMock(return_value=True)
    orch.search_sweep.max_search_sim_s = 10.
    orch.frame_coverage = SimpleNamespace(stats=lambda: {'fraction_observed': .25})
    ticks = []

    async def launch(name, target):
        if name == 'u2':
            return False
        ex.active.append(name)
        ex.launched.add(name)
        ex.starts[name] = 0.
        ex._deadline_deferred.add('u2')
        return True

    async def tick(now):
        ticks.append(now)
        if now == 20:
            ex.launched.add('u2')
        return None

    ex._launch_one = AsyncMock(side_effect=launch)
    ex._tick = AsyncMock(side_effect=tick)
    orch.drones['u2'].state.armed = False
    orch.drones['u2'].state.in_air = False
    orch.drones['u2'].state.relative_altitude_m = 0.
    def advance():
        orch.mission_clock.sim_elapsed_s += 1
        assert orch.mission_clock.sim_elapsed_s <= 40
    orch.mission_clock.update.side_effect = advance
    assert asyncio.run(ex.run()) == 'COVERAGE_INCOMPLETE'
    assert ticks[-1] == 30
    assert orch.mission_clock.sim_elapsed_s == 31


def test_reserved_unarmed_departure_blocks_crossing_leg(chain_fake):
    ex, _ = chain_fake
    ex._leg_reservations['u2'] = ((0., -30., 25.), (0., 30., 25.))
    assert ex._leg_clear('u1', (-30., 0., 25.), (30., 0., 25.)) == (False, 'u2')


def test_chain_verification_path_checks_links_and_separation():
    from types import SimpleNamespace as NS
    from uavx.flight.chain_executor import ChainExecutor

    executor = ChainExecutor.__new__(ChainExecutor)
    def drone(x, y, z=25):
        return NS(state=NS(local_x_m=x, local_y_m=y, relative_altitude_m=z, armed=True, in_air=True))
    executor.orch = NS(drones={'a': drone(50, 0), 'b': drone(100, 0)},
                       config=NS(safety=NS(min_separation_m=20)),
                       _positions_fresh=lambda ids: {i: True for i in ids})
    executor.active = ['a', 'b']
    executor.in_transit = None
    executor.returning = set()
    executor.geometry = NS(root=(0, 0, 0), root_range=100, link_budget=95)
    executor._allowed = lambda point: True
    assert executor._verification_gate('a', (50, 0), 15)
    assert not executor._verification_gate('a', (120, 0), 15)  # root link
    assert not executor._verification_gate('a', (90, 0), 15)  # peer separation


def test_chain_orchestrator_accepts_verification_with_fleet_routes(tmp_path):
    from uavx.swarm_orchestrator import SwarmOrchestrator
    from uavx.tests.test_p1_10_official_geometry import official_manifest

    cfg = load_mission_config('config/l_chain_14uav.yaml')
    cfg.logging.output_dir = str(tmp_path / 'metrics')
    orch = SwarmOrchestrator(cfg, sim_mode='sitl', is_smoke_test=True,
                             custom_log_dir=str(tmp_path / 'run'), uavsim_manifest=official_manifest(14))
    assert orch.config.strategy.name == 'l_chain'
    assert orch.fleet_frame_routes is None


def test_non_chain_fanout_still_rejects_verification_with_fleet_routes(tmp_path):
    from uavx.swarm_orchestrator import SwarmOrchestrator
    from uavx.tests.test_p1_10_official_geometry import official_manifest

    cfg = load_mission_config('config/l_chain_14uav.yaml')
    cfg.strategy.name = 'lawnmower'
    cfg.logging.output_dir = str(tmp_path / 'metrics')
    with pytest.raises(ValueError, match='fleet_frame_routes with perception.low_alt_verification'):
        SwarmOrchestrator(cfg, sim_mode='sitl', is_smoke_test=True,
                          custom_log_dir=str(tmp_path / 'run'), uavsim_manifest=official_manifest(14))


def test_chain_hands_queued_sighting_to_verification(chain_fake):
    import asyncio
    from types import SimpleNamespace as NS
    from unittest.mock import AsyncMock, Mock

    ex, orch = chain_fake
    ex.active = ['u1', 'u2']
    ex.starts = {'u1': 0, 'u2': 0}
    ex._move_chain = AsyncMock()
    ex._report = Mock()
    ex._active_slots = lambda: [ex._position(n) for n in ex.active]
    ex._verification_gate = Mock(return_value=True)
    candidate = NS(candidate_id='sighting', enu=ex._position('u1')[:2])
    task = NS(status='QUEUED', refused_until_s=0, candidate_id='sighting')
    orch.verification = NS(queue=NS(tasks={'sighting': task}), tracker=NS(items=[candidate]))
    orch.perception_config = orch.config.perception
    orch._verification_at_waypoint = AsyncMock()
    ex.cycle_s = 1

    async def run():
        assert await ex._tick(1) is None
        assert ex.verification_task is not None
        await ex.verification_task

    asyncio.run(run())
    orch._verification_at_waypoint.assert_awaited_once_with('u1', ex.cfg.altitude_m, ['u1'])
    assert orch._dispatch.await_count == 2
    assert orch._chain_verification_gate is None


def test_initial_western_launch_uses_outside_lane(chain_fake):
    import asyncio
    from unittest.mock import AsyncMock
    ex, orch = chain_fake
    ex._wait_leg_clear = AsyncMock(return_value=True)
    ex.active = ['u2']
    target = (-470., -300., 25.)
    assert asyncio.run(ex._launch_one('u1', target))
    points = [p.position for p in orch._fly_fanout_vehicle.await_args.args[1].trajectory.points]
    assert (-572., -300., 25.) in points
    assert points[-1] == target


@pytest.mark.parametrize('sweep_y, expected_y', [(-500., -475.), (500., 475.)])
def test_initial_horizontal_lane_inside_fence_at_sweep_edges(chain_fake, sweep_y, expected_y):
    import asyncio
    from unittest.mock import AsyncMock
    ex, orch = chain_fake
    ex.sweep_y = sweep_y
    ex._wait_leg_clear = AsyncMock(return_value=True)
    target = (-300., sweep_y, 25.)
    assert asyncio.run(ex._launch_one('u1', target))
    points = [p.position for p in orch._fly_fanout_vehicle.await_args.args[1].trajectory.points]
    assert (-572., expected_y, 25.) in points
    assert (-300., expected_y, 25.) in points
    assert abs(expected_y - sweep_y) >= orch.config.safety.min_separation_m + 5.
    assert all(ex._allowed(point) for point in points)


def test_initial_horizontal_lane_refused_without_full_clearance(chain_fake):
    import asyncio
    from unittest.mock import AsyncMock
    ex, orch = chain_fake
    ex.sweep_y = 0.
    orch.config.safety.geofence.min_y_m = -20.
    orch.config.safety.geofence.max_y_m = 20.
    ex._wait_leg_clear = AsyncMock(return_value=True)
    assert not asyncio.run(ex._launch_one('u1', (-300., 0., 25.)))
    orch._fly_fanout_vehicle.assert_not_awaited()
    assert 'no side lane' in ex._events_path.read_text()


def test_initial_lane_blocked_waits(chain_fake):
    import asyncio
    from unittest.mock import Mock
    ex, orch = chain_fake
    ex.active = ['u2']
    ex._active_slots = Mock(return_value=[(-470., -100., 25.)])
    orch.drones['u1'].state.local_x_m = -572.
    orch.drones['u1'].state.local_y_m = 0.
    orch.drones['u2'].state.local_x_m = -572.
    orch.drones['u2'].state.local_y_m = -50.
    ex._launch_lane_targets['u1'] = ((-572., -100., 25.),)
    orch.fleet_safety_cfg.climb_timeout_wall_s = .01
    assert not asyncio.run(ex._wait_leg_clear('u1', (-572., -100., 25.)))
    assert 'leg_wait' in ex._events_path.read_text()


def test_launch_age_starts_before_flight(chain_fake):
    import asyncio
    from unittest.mock import AsyncMock
    ex, orch = chain_fake
    ex._wait_leg_clear = AsyncMock(return_value=True)
    orch.mission_clock.sim_elapsed_s = 100.
    async def fly(*args, **kwargs):
        orch.mission_clock.sim_elapsed_s = 150.
        return True
    orch._fly_fanout_vehicle.side_effect = fly
    assert asyncio.run(ex._launch_one('u1', (-520., 0., 25.)))
    assert ex.starts['u1'] == 100.
    choice = ex._rotation_choice(150.)
    assert choice.individual_margins_s[0] == pytest.approx(ex._rotation_choice(100.).individual_margins_s[0] - 50.)


def test_launch_loop_defers_next_release_at_deadline(chain_fake):
    import asyncio
    from unittest.mock import AsyncMock, Mock
    ex, orch = chain_fake
    orch.search_sweep.max_search_sim_s = 0.
    ex._recover_all = AsyncMock(return_value=True)
    ex._slots = Mock(return_value=[(-520., 0., 25.), (-470., -70., 25.)])
    async def launch(name, target):
        ex.active.append(name)
        ex.starts[name] = -10000.
        ex._climb_releases[name].set()
        return True
    ex._launch_one = AsyncMock(side_effect=launch)
    assert asyncio.run(ex.run()) == 'COMPLETED'
    assert ex._launch_one.await_count == 1
    assert 'launch_deferred' in ex._events_path.read_text()


def test_blocked_initial_launch_stops_at_individual_deadline(chain_fake):
    import asyncio
    from unittest.mock import Mock
    ex, orch = chain_fake
    ex.active = ['u2']
    ex.starts['u2'] = 0.
    ex._initial_launch = True
    ex._leg_clear = Mock(return_value=(False, 'u2'))
    async def safety_tick():
        orch.mission_clock.sim_elapsed_s = 10000.
    orch._hop_safety_tick.side_effect = safety_tick
    assert not asyncio.run(ex._wait_leg_clear('u1', (-500., 0., 25.)))
    assert ex._leg_clear.call_count == 1
    assert 'individual_deadline' in ex._events_path.read_text()
    assert 'u1' not in ex._leg_reservations


def test_deadline_does_not_interrupt_noninitial_leg(chain_fake):
    import asyncio
    from unittest.mock import Mock
    ex, orch = chain_fake
    ex.active = ['u2']
    ex.starts['u2'] = -10000.
    ex._leg_clear = Mock(return_value=(True, None))
    assert asyncio.run(ex._wait_leg_clear('u1', (-500., 0., 25.)))
    assert 'u1' in ex._leg_reservations


def test_blocked_launch_deadline_reaches_recovery(chain_fake):
    import asyncio
    from unittest.mock import AsyncMock, Mock
    ex, orch = chain_fake
    ex._recover_all = AsyncMock(return_value=True)
    orch.drones['u2'].state.armed = orch.drones['u2'].state.in_air = False
    orch.drones['u2'].state.relative_altitude_m = 0.
    seen = []
    async def tick(now):
        seen.append(ex._rotation_choice(now).reason)
        orch.mission_clock.sim_elapsed_s += 11
    ex._tick = AsyncMock(side_effect=tick)
    # The fake advances past the cutoff after proving the deadline reaches tick.
    ex.launched.add('u2')
    ex._slots = Mock(return_value=[(-520., 0., 25.), (-470., -70., 25.)])
    ex._leg_clear = Mock(return_value=(False, 'u1'))
    async def safety_tick():
        orch.mission_clock.sim_elapsed_s = 10000.
    orch._hop_safety_tick.side_effect = safety_tick
    async def launch(name, target):
        if name == 'u1':
            ex.active.append(name)
            ex.launched.add(name)
            ex.starts[name] = 0.
            ex._climb_releases[name].set()
            return True
        return await ex._wait_leg_clear(name, target)
    ex._launch_one = AsyncMock(side_effect=launch)
    # This fake marks u2 as previously launched so the search window can end.
    async def finish_tick(now):
        await tick(now)
        ex.launched.add('u2')
    ex._tick.side_effect = finish_tick
    assert asyncio.run(ex.run()) == 'COMPLETED'
    assert seen == ['individual_deadline', 'individual_deadline']
    ex._recover_all.assert_awaited_once()
    assert 'individual_deadline' in ex._events_path.read_text()


def test_deadline_rotation_recovers_due_then_launches_parked_replacement(chain_fake):
    import asyncio
    from unittest.mock import AsyncMock, Mock
    ex, orch = chain_fake
    ex.active = ['u1']
    ex.launched = {'u1'}
    ex.starts['u1'] = 0.
    orch.mission_clock.sim_elapsed_s = 10000.
    orch.drones['u1'].state.armed = orch.drones['u1'].state.in_air = False
    ex._slots = Mock(return_value=[(-470., -70., 25.)])
    ex._launch_one = AsyncMock(return_value=True)
    assert ex._rotation_choice(10000.).reason == 'individual_deadline'
    asyncio.run(ex._rotate_one('u1'))
    orch._recover_fanout_search.assert_awaited_once_with(['u1'])
    ex._launch_one.assert_awaited_once_with('u2', (-470., -70., 25.))
    assert ex.campaign['u1'].sorties == 1


def test_interrupted_aircraft_are_tracked_and_recovered_after_due_vehicle(chain_fake):
    import asyncio
    from unittest.mock import AsyncMock, Mock, call
    ex, orch = chain_fake
    ex.active = ['u1', 'u2']
    ex.launched = {'u1', 'u2'}
    ex.starts = {'u1': 0., 'u2': 9000.}
    ex._deadline_deferred = {'u2'}
    orch.mission_clock.sim_elapsed_s = 10000.
    ex._confirm = AsyncMock(return_value=True)
    ex.finishing = True  # Stop after the confirmed recoveries.
    asyncio.run(ex._rotate_one('u1'))
    assert orch._recover_fanout_search.await_args_list == [call(['u2']), call(['u1'])]
    assert ex.active == []
    assert not ex._deadline_deferred


def test_airborne_deferred_launch_is_held_and_tracked(chain_fake):
    import asyncio
    from unittest.mock import AsyncMock, Mock
    ex, orch = chain_fake
    ex._recover_all = AsyncMock(return_value=True)
    ex._slots = Mock(return_value=[(-520., 0., 25.), (-470., -70., 25.)])
    async def launch(name, target):
        ex.launched.add(name)
        ex.starts[name] = 0. if name == 'u1' else 9999.
        if name == 'u1':
            ex.active.append(name)
            ex._climb_releases[name].set()
            orch.mission_clock.sim_elapsed_s = 10000.
            return True
        return await ex._wait_leg_clear(name, target)
    # Make the deadline arise while u2 is already launching.
    async def first_launch(name, target):
        if name == 'u1':
            ex.launched.add(name)
            ex.starts[name] = 0.
            ex.active.append(name)
            ex._climb_releases[name].set()
            return True
        orch.mission_clock.sim_elapsed_s = 10000.
        return await launch(name, target)
    ex._launch_one = AsyncMock(side_effect=first_launch)
    async def tick(now):
        assert ex.active == ['u1', 'u2']
        assert ex._deadline_deferred == {'u2'}
        assert any(c.args[:2] == ('u2', 'hold') for c in orch._dispatch.await_args_list)
        orch.mission_clock.sim_elapsed_s += 11
    ex._tick = AsyncMock(side_effect=tick)
    assert asyncio.run(ex.run()) == 'COMPLETED'
    ex._tick.assert_awaited_once()


def test_initial_launch_discards_adjacent_pad_fanout_vertices(chain_fake):
    import asyncio
    from unittest.mock import AsyncMock
    from uavx.flight.fanout_launch import ScheduledLaunch, TimedPoint, Trajectory
    ex, orch = chain_fake
    pad = (-606., -9., 0.)
    adjacent = (-606., -15., 25.)
    trajectory = Trajectory('u1', 'search', 'test', (TimedPoint(0., pad),
                            TimedPoint(1., adjacent)))
    orch._wave_fanout_schedule.return_value = {'u1': ScheduledLaunch(0, 'search', trajectory, 0.)}
    ex._wait_leg_clear = AsyncMock(return_value=True)
    assert asyncio.run(ex._launch_one('u1', (-470., -300., 25.)))
    points = [p.position for p in orch._fly_fanout_vehicle.await_args.args[1].trajectory.points]
    assert points[0] == pad
    assert adjacent not in points
    assert points[1] == (-572., -9., 25.)
    assert orch._fly_fanout_vehicle.await_args.kwargs['leg_guard'] == ex._wait_leg_clear
    ex._wait_leg_clear.assert_awaited_once_with('u1', (-606., -9., 25.))


def test_asee_launch_uses_original_segments_at_chain_altitude(chain_fake):
    import asyncio
    import math
    from unittest.mock import AsyncMock, Mock
    from uavx.flight.asee_lchain import launch_route
    from uavx.flight.fanout_launch import ScheduledLaunch, TimedPoint, Trajectory

    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    pad = (*ex.identities['u1'].pad, 0.)
    target = (-470., -300., 25.)
    trajectory = Trajectory('u1', 'search', 'test', (TimedPoint(0., pad), TimedPoint(1., target)))
    orch._wave_fanout_schedule.return_value = {'u1': ScheduledLaunch(0, 'search', trajectory, 0.)}
    ex._wait_leg_clear = AsyncMock(return_value=True)
    ex._allowed = Mock(return_value=True)
    legacy = []
    previous = pad
    for xy in launch_route(0, pad[1], target[:2]):
        destination = (*xy, 25.)
        count = max(1, math.ceil(math.dist(previous, destination) / 40.))
        legacy.extend(tuple(previous[i] + (destination[i] - previous[i]) * k / count
                            for i in range(3)) for k in range(1, count + 1))
        previous = destination
    position = [pad]
    moves = []
    ex._position = Mock(side_effect=lambda name: position[0])
    async def move(name, destination, tolerance):
        moves.append(destination)
        position[0] = destination
    ex._asee_move = AsyncMock(side_effect=move)
    orch.mission_clock.update.side_effect = lambda: setattr(orch.mission_clock, 'sim_elapsed_s', orch.mission_clock.sim_elapsed_s + 1.)
    assert asyncio.run(ex._launch_one('u1', target))
    points = orch._fly_fanout_vehicle.await_args.args[1].trajectory.points
    assert len(points) == 2 and points[0].position == pad
    assert points[1].time_s == pytest.approx(max(1., math.dist(pad, legacy[0]) / 5.))
    actual = [points[1].position, *moves[1:]]
    assert [p[:2] for p in actual] == [p[:2] for p in legacy]
    assert all(p[2] == target[2] for p in actual)


def test_staged_takeoff_reserves_full_climb_column(chain_fake, monkeypatch):
    import asyncio
    from unittest.mock import AsyncMock, Mock
    from uavx.flight.fanout_launch import ScheduledLaunch, TimedPoint, Trajectory

    ex, orch = chain_fake
    ex.cfg.asee_mode = True
    pad = (*ex.identities['u1'].pad, 0.)
    target = (-470., -300., 25.)
    trajectory = Trajectory('u1', 'search', 'test', (TimedPoint(0., pad), TimedPoint(1., target)))
    orch._wave_fanout_schedule.return_value = {'u1': ScheduledLaunch(0, 'search', trajectory, 0.)}
    monkeypatch.setattr('uavx.flight.asee_lchain.launch_route',
                        lambda *args: ((pad[0] + 40., pad[1]), target[:2]))
    ex._asee_vertices['other'] = {(pad[0] + 20., pad[1])}
    ex._wait_leg_clear = AsyncMock(return_value=True)
    ex._allowed = Mock(return_value=True)
    orch._fly_fanout_vehicle.return_value = False
    assert not asyncio.run(ex._launch_one('u1', target))
    ex._wait_leg_clear.assert_awaited_once_with('u1', (*pad[:2], 25.))
    assert orch._fly_fanout_vehicle.await_args.kwargs['takeoff_altitude'] < 25.


def test_adjacent_airborne_pad_blocks_climb_clearance(chain_fake):
    import asyncio
    ex, orch = chain_fake
    ex.active = ['u2']
    ex._active_slots = lambda: [(-606., -15., 25.)]
    orch.drones['u1'].state.local_x_m = -606.
    orch.drones['u1'].state.local_y_m = -9.
    orch.drones['u2'].state.local_x_m = -606.
    orch.drones['u2'].state.local_y_m = -15.
    orch.fleet_safety_cfg.climb_timeout_wall_s = .01
    assert not asyncio.run(ex._wait_leg_clear('u1', (-606., -9., 25.)))
    assert 'leg_wait' in ex._events_path.read_text()


def test_previous_reservation_wait_checks_deadlines(chain_fake):
    import asyncio
    import json
    ex, orch = chain_fake
    ex.active = ['u2']
    ex.starts['u2'] = 0.
    ex._initial_launch = True
    ex._leg_reservations['u1'] = ((0., 0., 25.), (100., 100., 25.))
    async def tick():
        orch.mission_clock.sim_elapsed_s = 10000.
    orch._hop_safety_tick.side_effect = tick
    assert not asyncio.run(asyncio.wait_for(ex._wait_leg_clear('u1', (-500., 0., 25.)), 1.))
    events = [json.loads(line) for line in ex._events_path.read_text().splitlines()]
    assert any(e['event'] == 'leg_wait' and 'u2' in e['margins_s'] for e in events)
    assert any(e['event'] == 'launch_deferred' and e['margins_s']['u2'] <= 0 for e in events)


def test_initial_clearance_timeout_is_deferred(chain_fake):
    import asyncio
    from unittest.mock import Mock
    ex, orch = chain_fake
    ex._initial_launch = True
    orch.fleet_safety_cfg.climb_timeout_wall_s = .005
    ex._leg_clear = Mock(return_value=(False, 'u2'))
    ex._allowed = Mock(return_value=True)
    assert not asyncio.run(asyncio.wait_for(ex._wait_leg_clear('u1', (-500., 0., 25.)), 1.))
    assert 'u1' in ex._deadline_deferred
    assert 'clearance timeout' in ex._events_path.read_text()


def test_parked_replacement_launches_before_holders_finish_respacing(chain_fake):
    import asyncio
    from unittest.mock import AsyncMock, Mock
    ex, orch = chain_fake
    ex.active = ['u1']
    ex.launched = {'u1'}
    ex.starts['u1'] = 0.
    ex._slots = Mock(return_value=[(-520., 0., 25.), (-470., -70., 25.)])
    ex._launch_one = AsyncMock(return_value=True)
    assert ex._position('u1') != (-520., 0., 25.)
    asyncio.run(asyncio.wait_for(ex._fill_parked('u2'), .5))
    ex._launch_one.assert_awaited_once_with('u2', (-470., -70., 25.))


def test_fanout_clearance_timeout_is_deferred_for_chain(chain_fake):
    import asyncio
    from unittest.mock import AsyncMock
    ex, orch = chain_fake
    ex._wait_leg_clear = AsyncMock(return_value=True)
    async def blocked(*args, **kwargs):
        kwargs['clearance_timeout']()
        return False
    orch._fly_fanout_vehicle.side_effect = blocked
    assert not asyncio.run(ex._launch_one('u1', (-520., 0., 25.)))
    assert 'u1' in ex._deadline_deferred
    assert 'fanout clearance timeout' in ex._events_path.read_text()


def test_fanout_clearance_timeout_callback_does_not_stop_mission():
    import asyncio
    import time
    from uavx.flight.fleet_safety import VehicleIdentity
    from uavx.tests.test_fanout_executor import _bare_orchestrator, _planned_schedule
    fleet = [VehicleIdentity('a', 1, (0., 0.))]
    orch = _bare_orchestrator(fleet, {'a': 20.})
    schedule = _planned_schedule(fleet, {'a': (100., 0., 20.)})
    orch.fleet_safety_cfg.climb_timeout_wall_s = 0.
    callbacks = []
    assert not asyncio.run(orch._fly_fanout_vehicle(
        'a', schedule['a'], time.monotonic(), clearance_timeout=lambda: callbacks.append('deferred')))
    assert callbacks == ['deferred']
    assert not orch._stop_request


def test_launch_reservation_blocks_holder_motion_envelope(chain_fake):
    from unittest.mock import Mock
    ex, orch = chain_fake
    ex.active = ['u2']
    peer = orch.drones['u2'].state
    peer.local_x_m, peer.local_y_m = -500., -50.
    ex._active_slots = Mock(return_value=[(-500., 50., 25.)])
    assert ex._leg_clear('u1', (-550., 0., 25.), (-450., 0., 25.)) == (False, 'u2')


def test_parked_insertion_waits_for_changed_holder_slot(chain_fake):
    import asyncio
    from types import SimpleNamespace
    from unittest.mock import AsyncMock, Mock
    ex, orch = chain_fake
    ex.active = ['u2']
    ex.launched = {'u2'}
    ex.starts['u2'] = 0.
    ex._slots = Mock(return_value=[(-520., 0., 25.), (-400., -70., 25.)])
    ex._rotation_choice = Mock(return_value=SimpleNamespace(individual_margins_s=(100.,)))
    ex._launch_one = AsyncMock(return_value=True)

    async def exercise():
        task = asyncio.create_task(ex._fill_parked('u1'))
        await asyncio.sleep(.01)
        ex._launch_one.assert_not_awaited()
        orch.drones['u2'].state.local_x_m = -400.
        await asyncio.wait_for(task, .5)
        ex._launch_one.assert_awaited_once()
    asyncio.run(exercise())


def test_recharged_own_pad_vehicle_becomes_eligible_again():
    from types import SimpleNamespace as NS
    from uavx.flight.chain_executor import ChainExecutor
    from uavx.mission_campaign import CampaignConfig, CampaignVehicle
    ex = ChainExecutor.__new__(ChainExecutor)
    ex.order, ex.active, ex.launched = ['u'], [], {'u'}
    ex.launching = set()
    ex.campaign_cfg = CampaignConfig()
    ex.campaign = {'u': CampaignVehicle('u', 1, sorties=1, flown_since_charge_s=100, ready_at_sim_s=120)}
    state = NS(armed=False, in_air=False, battery_percentage=80., local_x_m=0., local_y_m=0.)
    ex.identities = {'u': NS(pad=(0., 0.))}
    ex.orch = NS(drones={'u': NS(state=state, rx_age_s=lambda kind: 0.)},
                 _recovery_ground_status=lambda name: 'ON_PAD')
    assert ex._ready_parked(119) is None
    assert ex._ready_parked(121) is None
    state.battery_percentage = 100.
    assert ex._ready_parked(121) == 'u'
    ex.orch._recovery_ground_status = lambda name: 'OFF_PAD'
    assert ex._ready_parked(121) is None


def test_battery_request_forces_the_named_individual_rotation(chain_fake):
    ex, _ = chain_fake
    ex.active = ['u1', 'u2']
    ex.starts = {'u1': 0., 'u2': 0.}
    ex.battery_rotation_requests = {'u2'}
    choice = ex._rotation_choice(10.)
    assert choice.index == 1 and choice.reason == 'individual_deadline'
    assert choice.individual_margins_s[1] <= 0


def test_rejoin_moves_tail_first_and_blocks_step_into_holder(chain_fake):
    import asyncio
    from unittest.mock import Mock
    ex, orch = chain_fake
    ex.active = ['u1', 'u2']
    for name, y in [('u1', 0.), ('u2', -30.)]:
        state = orch.drones[name].state
        state.local_x_m, state.local_y_m = -470., y
    from types import SimpleNamespace as NS
    orch.drones['replacement'] = NS(state=NS(armed=False, in_air=False))
    ex.in_transit = 'replacement'
    ex._rejoin_slots = {'u1': (-470., -20., 25.), 'u2': (-470., -60., 25.)}
    # The replacement is on the ground; the tail moves first.
    asyncio.run(ex._move_chain(1., advance=False))
    assert orch._dispatch.await_args.args[0] == 'u2'
    # Once the tail is held, a step that would cross the 22 m buffer is refused.
    orch._dispatch.reset_mock()
    ex.in_transit = None
    ex._rejoin_slots = None
    ex._active_slots = Mock(return_value=[(-470., -20., 25.), (-470., -30., 25.)])
    orch.drones['u2'].state.local_y_m = -23.
    asyncio.run(ex._move_chain(1., advance=False))
    assert all(call.args[0] != 'u1' for call in orch._dispatch.await_args_list)


def test_later_fresh_recovery_confirmation_supersedes_initial_timeout(chain_fake):
    import asyncio
    from unittest.mock import AsyncMock
    ex, _ = chain_fake
    ex.launched = {'u1'}
    ex._contract = AsyncMock()
    ex._confirm = AsyncMock(side_effect=[False, True])
    assert asyncio.run(ex._recover_all())
    assert ex._confirm.await_count == 2


def test_opening_sweep_defers_only_ordered_rotation(chain_fake):
    import asyncio
    import json
    from unittest.mock import AsyncMock, Mock
    from uavx.flight.chain_executor import RotationChoice
    ex, orch = chain_fake
    ex.active = ['u1', 'u2']
    ex.starts = {'u1': 0., 'u2': 0.}
    ex._move_chain = AsyncMock()
    ex._ready_parked = Mock(return_value=None)
    ex._rotate_one = AsyncMock()
    ordered = RotationChoice(0, 'ordered', -1., (100., 100.))
    ex._rotation_choice = Mock(return_value=ordered)

    async def exercise():
        await ex._tick(1.)
        await ex._tick(2.)
        assert ex.rotation_task is None
        ex._rotation_choice.return_value = RotationChoice(0, 'individual_deadline', -1., (0., 100.))
        await ex._tick(3.)
        assert ex.in_transit == 'u1'
        await ex.rotation_task
        ex.rotation_task = None
        ex.in_transit = None
        ex._rotation_choice = Mock(wraps=type(ex)._rotation_choice.__get__(ex))
        ex.battery_rotation_requests = {'u2'}
        await ex._tick(4.)
        assert ex.in_transit == 'u2'
        await ex.rotation_task
        ex.rotation_task = None
        ex.in_transit = None
        ex.opening_sweep_done = True
        ex._rotation_choice = Mock(return_value=ordered)
        await ex._tick(5.)
        assert ex.in_transit == 'u1'
        await ex.rotation_task
    asyncio.run(exercise())
    events = [json.loads(line)['event'] for line in ex._events_path.read_text().splitlines()]
    assert events.count('opening_sweep_defer_ordered') == 1


@pytest.mark.parametrize('error, hold, advances', [(10., False, True), (20., False, False), (10., True, False)])
def test_sweep_advance_tolerance_and_hold(chain_fake, error, hold, advances):
    import asyncio
    from unittest.mock import AsyncMock, Mock
    ex, orch = chain_fake
    ex._formation_complete = True
    ex.active = ['u1']
    pos = ex._position('u1')
    ex._slots = Mock(return_value=[(pos[0] + error, pos[1], pos[2])])
    ex._hold_separation = AsyncMock(return_value=hold)
    old = ex.sweep_y
    asyncio.run(ex._move_chain())
    assert (ex.sweep_y > old) is advances
    assert ex.cfg.slot_tolerance_m == 6.
    if error == 10. and not hold:
        assert orch._dispatch.await_count == 1  # Still outside the assembly tolerance.


def test_opening_sweep_completes_at_upper_bound(chain_fake):
    import asyncio
    from unittest.mock import AsyncMock, Mock
    ex, _ = chain_fake
    ex._formation_complete = True
    ex.active = ['u1']
    ex.sweep_y = ex.geometry.bounds[3] - 1.
    ex._slots = Mock(return_value=[ex._position('u1')])
    ex._hold_separation = AsyncMock(return_value=False)
    asyncio.run(ex._move_chain())
    assert ex.opening_sweep_done and ex.sweep_y == ex.geometry.bounds[3]
    assert ex.direction == -1
    assert 'opening_sweep_complete' in ex._events_path.read_text()


@pytest.mark.parametrize('field,value', [('sweep_advance_tolerance_m', 5.),
                                         ('sweep_advance_tolerance_m', float('nan')),
                                         ('opening_sweep_defer_rotation', 'false')])
def test_new_chain_config_rejects_invalid_values(tmp_path, field, value):
    import yaml
    with open('config/l_chain_14uav.yaml') as f:
        raw = yaml.safe_load(f)
    raw['l_chain'][field] = value
    path = tmp_path / 'mission.yaml'
    path.write_text(yaml.safe_dump(raw))
    with pytest.raises(ValueError, match='unsafe l_chain'):
        load_mission_config(path)


def test_opening_sweep_deferral_can_be_disabled(chain_fake):
    import asyncio
    from unittest.mock import AsyncMock, Mock
    from uavx.flight.chain_executor import RotationChoice
    ex, _ = chain_fake
    ex.active = ['u1']
    ex.cfg.opening_sweep_defer_rotation = False
    ex._rotation_choice = Mock(return_value=RotationChoice(0, 'ordered', -1., (1.,)))
    ex._move_chain = AsyncMock()
    ex._rotate_one = AsyncMock()
    async def exercise():
        await ex._tick(1.)
        assert ex.in_transit == 'u1'
        await ex.rotation_task
    asyncio.run(exercise())


def test_return_admission_blocks_ordered_return(chain_fake):
    ex, orch = chain_fake
    ex.in_transit = 'u1'
    assert ex._return_pending()
    ex.in_transit = None
    orch.climb_status = {'u1': 'RETURNING'}
    assert ex._return_pending()


def test_return_blocker_yields_only_with_guarded_clearance(chain_fake):
    import asyncio
    from unittest.mock import Mock
    ex, orch = chain_fake
    ex.in_transit = 'u1'
    orch.drones['u1'].state.velocity_ned = (0., 0.)
    orch.drones['u2'].state.velocity_ned = (0., 0.)
    ex.starts['u2'] = 0
    ex.launching.add('u2')
    ex._climb_releases['u2'] = asyncio.Event()
    ex._climb_releases['u2'].set()
    ex._position = lambda n: (0., 0., 20.) if n == 'u1' else (50., 25., 20.)
    ex.identities['u1'] = __import__('types').SimpleNamespace(pad=(100., 0.))
    ex._allowed = Mock(return_value=True)
    ex._leg_clear = Mock(return_value=(False, 'u1'))
    asyncio.run(ex._yield_return_blocker('u1', 'u1/u2: release corridor clearance 25 m', 10))
    assert not ex._return_yields
    assert ex._leg_clear.called


def test_return_blocker_yields_when_leg_is_safe(chain_fake):
    import asyncio
    from types import SimpleNamespace
    from unittest.mock import Mock
    ex, orch = chain_fake
    ex.in_transit = 'u1'
    orch.drones['u1'].state.velocity_ned = (0., 0.)
    orch.drones['u2'].state.velocity_ned = (0., 0.)
    ex.starts['u2'] = 0
    ex.launching.add('u2')
    ex._climb_releases['u2'] = asyncio.Event()
    ex._climb_releases['u2'].set()
    ex._position = lambda n: (0., 0., 20.) if n == 'u1' else (50., 25., 20.)
    ex.identities['u1'] = SimpleNamespace(pad=(100., 0.))
    ex._allowed = Mock(return_value=True)
    ex._leg_clear = Mock(return_value=(True, None))
    asyncio.run(ex._yield_return_blocker('u1', 'u1/u2: release corridor clearance 25 m', 10))
    assert ex._return_yields['u2'] == (50., 65., 20.)
    assert [call.args[1] for call in orch._dispatch.await_args_list] == ['hold', 'hold', 'goto_location']


def test_return_blocker_escape_checks_stationary_return_not_its_corridor(chain_fake):
    ex, orch = chain_fake
    ex.in_transit = 'u1'
    ex.identities['u1'].pad = (100., 0.)
    orch.drones['u1'].state.local_x_m = 0.
    orch.drones['u1'].state.local_y_m = 0.
    orch.drones['u2'].state.local_x_m = 50.
    orch.drones['u2'].state.local_y_m = 5.
    start, end = (50., 5., 25.), (50., 45., 25.)
    assert not ex._leg_clear('u2', start, end)[0]
    assert ex._leg_clear('u2', start, end, escape_return='u1')[0]
    assert not ex._leg_clear('u2', (10., 5., 25.), (10., 45., 25.), escape_return='u1')[0]


@pytest.mark.parametrize('battery,age,expected_full', [(100., 0., True), (98., 0., False), (100., 999., False)])
def test_rotation_recharge_uses_fresh_measured_full_battery(chain_fake, battery, age, expected_full):
    import asyncio
    ex, orch = chain_fake
    ex.active = ['u1']
    ex.starts['u1'] = 0.
    orch.mission_clock.sim_elapsed_s = 100.
    state = orch.drones['u1'].state
    state.armed = state.in_air = False
    state.local_x_m, state.local_y_m = ex.identities['u1'].pad
    state.battery_percentage = battery
    orch.drones['u1'].rx_age_s = lambda kind: age
    asyncio.run(ex._rotate_one('u1'))
    vehicle = ex.campaign['u1']
    assert vehicle.ready_at_sim_s == (100. if expected_full else
        100. + ex.campaign_cfg.turnaround_s + ex.campaign_cfg.recharge_full_s)
    assert vehicle.flown_since_charge_s == (0. if expected_full else 100.)


def test_return_blocker_waits_for_return_to_stop(chain_fake):
    import asyncio
    from unittest.mock import Mock
    ex, orch = chain_fake
    ex.in_transit = 'u1'
    ex.starts['u2'] = 0
    ex.launching.add('u2')
    ex._climb_releases['u2'] = asyncio.Event()
    ex._climb_releases['u2'].set()
    orch.drones['u1'].state.velocity_ned = (2., 0.)
    ex._leg_clear = Mock(return_value=(True, None))
    asyncio.run(ex._yield_return_blocker('u1', 'u1/u2: release corridor clearance 25 m', 10))
    assert not ex._return_yields
    ex._leg_clear.assert_not_called()
    assert [call.args[1] for call in orch._dispatch.await_args_list] == ['hold']


def test_return_blocker_tries_guarded_oblique_exit(chain_fake):
    import asyncio
    from types import SimpleNamespace
    from unittest.mock import Mock
    ex, orch = chain_fake
    ex.in_transit = 'u1'
    ex.launching.add('u2')
    ex._climb_releases['u2'] = asyncio.Event()
    ex._climb_releases['u2'].set()
    orch.drones['u1'].state.velocity_ned = (0., 0.)
    orch.drones['u2'].state.velocity_ned = (0., 0.)
    ex._position = lambda n: (0., 0., 20.) if n == 'u1' else (50., 0., 20.)
    ex.identities['u1'] = SimpleNamespace(pad=(100., 0.))
    ex._allowed = Mock(return_value=True)
    ex._leg_clear = Mock(side_effect=lambda name, start, end, **kw:
                         (abs(end[0] - 50.) > 1., 'obstacle'))
    asyncio.run(ex._yield_return_blocker('u1', 'u1/u2: release corridor clearance 0 m', 10))
    assert 'u2' in ex._return_yields
    assert abs(ex._return_yields['u2'][0] - 50.) > 1.


def test_displaced_launch_rejoins_reserved_leg_after_return(chain_fake):
    import asyncio
    from unittest.mock import AsyncMock, Mock
    ex, orch = chain_fake
    ex.launching.add('u2')
    ex.in_transit = None
    position = [0., 0., 25.]
    ex._position = lambda name: tuple(position)
    previous = ((0., 0., 25.), (50., 0., 25.))
    ex._return_displaced_launches['u2'] = previous
    ex._allowed = Mock(return_value=True)
    ex._leg_clear = Mock(return_value=(True, None))
    async def dispatch(*args):
        position[:] = previous[1]
        return True
    orch._dispatch = AsyncMock(side_effect=dispatch)
    assert asyncio.run(ex._wait_leg_clear('u2', (90., 0., 25.)))
    assert 'u2' not in ex._return_displaced_launches
    orch._dispatch.assert_awaited_once()
    assert ex._leg_clear.call_args_list[0].args == ('u2', (0., 0., 25.), previous[1])


def test_return_blocker_waits_for_blocker_to_stop(chain_fake):
    import asyncio
    from types import SimpleNamespace
    from unittest.mock import Mock
    ex, orch = chain_fake
    ex.in_transit = 'u1'
    ex.launching.add('u2')
    ex._climb_releases['u2'] = asyncio.Event()
    ex._climb_releases['u2'].set()
    orch.drones['u1'].state.velocity_ned = (0., 0.)
    orch.drones['u2'].state.velocity_ned = (2., 0.)
    ex._position = lambda n: (0., 0., 20.) if n == 'u1' else (50., 25., 20.)
    ex.identities['u1'] = SimpleNamespace(pad=(100., 0.))
    ex._allowed = Mock(return_value=True)
    ex._leg_clear = Mock(return_value=(True, None))
    asyncio.run(ex._yield_return_blocker('u1', 'u1/u2: release corridor clearance 25 m', 10))
    assert not ex._return_yields
    assert [call.args[1] for call in orch._dispatch.await_args_list] == ['hold', 'hold']


def test_recovery_wave_schedule_deadline_and_pad_groups():
    from uavx.flight.chain_executor import recovery_wave_schedule, return_queue_slack
    from uavx.flight.pad_reservations import PadReservationTable
    table = PadReservationTable(25)
    entries = [dict(vehicle=str(i), pad=pad, margin_s=margin, return_duration_s=100.)
               for i, (pad, margin) in enumerate([((0, 0), 300), ((0, 10), 310),
                                                   ((0, 30), 320), ((30, 0), 330),
                                                   ((30, 30), 340)])]
    schedule = recovery_wave_schedule(entries, table.conflicts, 2)
    assert [e['vehicle'] for e in schedule if e['wave_index'] == 0] == ['0', '2']
    for wave in set(e['wave_index'] for e in schedule):
        group = [e for e in schedule if e['wave_index'] == wave]
        assert len(group) <= 2
        assert all(not table.conflicts(a['pad'], b['pad']) for i, a in enumerate(group) for b in group[i+1:])
    assert min(e['entry_slack_s'] for e in schedule) >= 30
    assert schedule[0]['entry_slack_s'] == 300
    assert return_queue_slack([300], [100]) == 200
    assert len({e['wave_index'] for e in recovery_wave_schedule(entries, table.conflicts, 1)}) == 5


def test_legacy_slack_matches_original_and_detail(chain_fake):
    from uavx.flight.chain_executor import return_queue_slack
    ex, _ = chain_fake
    ex.cfg.return_feasibility_model = 'serial_legacy'
    ex.active = ['u1', 'u2']
    ex.starts = {'u1': 0., 'u2': 15.}
    detail = ex._return_slack(161., detail=True)
    entries = detail['entries']
    expected = return_queue_slack([e['margin_s'] for e in entries],
                                  [e['return_duration_s'] for e in entries], capacity=1)
    assert detail['slack_s'] == expected == ex._return_slack(161.)


def test_batch_recovery_bookkeeping(chain_fake):
    import asyncio
    ex, orch = chain_fake
    ex.active = ['u1', 'u2']
    ex.starts = {'u1': 0., 'u2': 10.}
    orch.mission_clock.sim_elapsed_s = 100.
    for drone in orch.drones.values():
        drone.state.armed = drone.state.in_air = False
    async def recover(batch):
        assert batch == ['u1', 'u2']
        assert ex.returning == set(batch)
        assert all(orch.climb_status[n] == 'RETURNING' for n in batch)
    orch.climb_status = {}
    orch._recover_fanout_search.side_effect = recover
    asyncio.run(ex._rotate_one('u1', ['u1', 'u2']))
    assert not ex.active and not ex.returning and ex.in_transit is None
    assert [ex.campaign[n].sorties for n in ('u1', 'u2')] == [1, 1]
    assert [ex.campaign[n].flown_since_charge_s for n in ('u1', 'u2')] == [100, 90]
    orch._recover_fanout_search.assert_awaited_once_with(['u1', 'u2'])


@pytest.mark.parametrize('key,value', [('return_feasibility_model', 'invalid'),
    ('max_parallel_returns', 0), ('max_parallel_returns', 5),
    ('max_concurrent_launches', 0), ('max_concurrent_launches', 4),
    ('max_concurrent_launches', 1.5)])
def test_chain_rejects_invalid_scheduling_config(tmp_path, key, value):
    with open('config/l_chain_14uav.yaml') as f:
        raw = yaml.safe_load(f)
    raw['l_chain'][key] = value
    path = tmp_path / 'config.yaml'
    path.write_text(yaml.safe_dump(raw))
    with pytest.raises(ValueError, match='unsafe l_chain'):
        load_mission_config(path)


def test_five_drone_161_second_wave_budget():
    from uavx.flight.chain_executor import recovery_wave_schedule
    from uavx.flight.pad_reservations import PadReservationTable
    from uavx.strategy.l_chain import recovery_deadline
    table = PadReservationTable(25.)
    pads = [(-624., -15.), (-624., 15.), (-606., -15.), (-606., 15.), (-618., -3.)]
    entries = []
    for i, pad in enumerate(pads):
        estimate = 80. + i * 10.
        age = 161. - i * 20.
        entries.append(dict(vehicle=str(i), pad=pad,
                            margin_s=recovery_deadline(1200., estimate, .25, .20, 1.35) - age,
                            return_duration_s=1.35 * estimate))
    scheduled = recovery_wave_schedule(entries, table.conflicts, 2)
    assert min(e['entry_slack_s'] for e in scheduled) >= 30.


def test_launch_window_checks_capacity_and_reservations(chain_fake):
    import asyncio
    ex, _ = chain_fake
    async def exercise():
        ex._climb_releases['u1'] = asyncio.Event()
        ex.cfg.max_concurrent_launches = 1
        assert not ex._launch_window_available('u2')
        ex.cfg.max_concurrent_launches = 2
        assert ex._launch_window_available('u2')
        ex.pad_reservations.request('u1', ex.identities['u2'].pad, 'takeoff', 0.)
        assert not ex._launch_window_available('u2')
        ex._climb_releases['u1'].set()
        ex.cfg.max_concurrent_launches = 1
        assert ex._launch_window_available('u2')  # existing acquisition gate handles the hold
    asyncio.run(exercise())


def test_guarded_return_route_clears_holder_column(chain_fake):
    import math
    from unittest.mock import Mock
    from uavx.flight.fleet_safety import _segment_distance
    ex, orch = chain_fake
    ex.active = ['u1', 'u2']
    a, b = orch.drones['u1'].state, orch.drones['u2'].state
    a.local_x_m, a.local_y_m = -400., 0.
    b.local_x_m, b.local_y_m = -500., 0.
    ex._active_slots = Mock(return_value=((-400., 0., 25.), (-500., 0., 25.)))
    ex._allowed = Mock(side_effect=lambda p: -700 <= p[0] <= 100 and -300 <= p[1] <= 300 and p[2] < 40)
    route = ex._plan_return_route('u1')
    assert route is not None
    path, length = route
    points = [ex._position('u1'), *path, (*ex.identities['u1'].pad, 25.)]
    assert all(_segment_distance(a[:2], b[:2], (-500., 0.), (-500., 0.)) >= 30.
               for a, b in zip(points, points[1:]))
    assert length >= math.dist(points[0], (*ex.identities['u1'].pad, 0.))


def test_guarded_return_route_rejects_fence_crossing(chain_fake):
    from unittest.mock import Mock
    ex, orch = chain_fake
    ex.active = ['u1', 'u2']
    ex._allowed = Mock(side_effect=lambda p: p[0] > -550.)
    assert ex._plan_return_route('u1') is None


def test_return_distance_never_shorter_than_direct(chain_fake):
    import math
    ex, orch = chain_fake
    ex.active = ['u1', 'u2']
    position = ex._position('u1')
    direct = math.dist(position, (*ex.identities['u1'].pad, 0.))
    ex._route_estimates['u1'] = (orch.mission_clock.sim_elapsed_s, direct + 100., position)
    assert ex._return_distance('u1', position) >= direct + 100.
    ex.starts = {'u1': 0., 'u2': 0.}
    entry = next(e for e in ex._return_slack(0., detail=True)['entries'] if e['vehicle'] == 'u1')
    assert entry['distance_m'] >= direct + 100.


def test_guarded_return_no_path_falls_back(chain_fake):
    import asyncio
    from unittest.mock import Mock
    ex, orch = chain_fake
    ex._plan_return_route = Mock(return_value=None)
    ex._event = Mock()
    assert not asyncio.run(ex._route_return_batch(['u1']))
    ex._event.assert_called_once_with('return_route_fallback', vehicle='u1')
    orch._dispatch.assert_not_awaited()


def test_queued_relaunch_uses_new_sortie_admission(chain_fake):
    ex, orch = chain_fake
    ex.active = []
    ex.starts['u1'] = 0.  # stale prior sortie, including an old launched marker
    ex.launched.add('u1')
    ex._launch_admitted_at['u1'] = 1628.2
    ex._launch_targets['u1'] = ex._position('u1')
    entry = ex._return_slack(1628.8, detail=True)['entries'][0]
    assert entry['start_s'] == 1628.2
    assert entry['age_at_due'] == pytest.approx(.6)
    ex.starts['u1'] = 1628.5
    assert ex._return_slack(1628.8, detail=True)['entries'][0]['age_at_due'] == pytest.approx(.3)


def test_resource_schedule_releases_fast_landing_independently():
    from uavx.flight.chain_executor import recovery_resource_schedule
    entries = [dict(vehicle='slow', pad=(0, 0), margin_s=100, transit_s=200),
               dict(vehicle='fast', pad=(30, 0), margin_s=101, transit_s=0),
               dict(vehicle='next', pad=(60, 0), margin_s=102, transit_s=0)]
    result = recovery_resource_schedule(entries, lambda a, b: False, 1, 81)
    assert result[2]['landing_start_s'] == 81
    assert result[2]['hover_wait_s'] == 81


def test_resource_schedule_conflicting_pads_and_capacity():
    from uavx.flight.chain_executor import recovery_resource_schedule
    from uavx.flight.pad_reservations import PadReservationTable
    table = PadReservationTable(25)
    entries = [dict(vehicle=str(i), pad=p, margin_s=100+i, transit_s=0)
               for i, p in enumerate(((0, 0), (10, 0), (40, 0)))]
    result = recovery_resource_schedule(entries, table.conflicts, 2, 81)
    assert [e['landing_start_s'] for e in result] == [0, 81, 0]
    assert all(e['descent_capacity'] == 2 for e in result)


def test_resource_capacity_uses_fleet_config(chain_fake):
    ex, orch = chain_fake
    ex.cfg.return_feasibility_model = 'resource_parallel'
    ex.active = ['u1', 'u2']
    ex.starts = {'u1': 0., 'u2': 0.}
    orch.fleet_safety_cfg.max_concurrent_descents = 1
    detail = ex._return_slack(10., detail=True)
    assert detail['capacity'] == 1
    assert all(e['descent_capacity'] == 1 for e in detail['entries'])


def test_grounded_pending_launch_cannot_trigger_airborne_recall(chain_fake):
    import asyncio
    from unittest.mock import AsyncMock
    ex, orch = chain_fake
    ex.cfg.return_feasibility_model = 'resource_parallel'
    ex.active = ['u1']
    ex.starts = {'u1': 0., 'u2': -10000.}
    ex._launch_targets['u2'] = (-470., -70., 25.)
    ex._launch_admitted_at['u2'] = -10000.
    orch.drones['u2'].state.armed = orch.drones['u2'].state.in_air = False
    orch.drones['u2'].state.relative_altitude_m = 0.
    ex._move_chain = AsyncMock(return_value=True)
    ex._run_launch_worker = AsyncMock()
    ex._rotate_one = AsyncMock()

    assert ex._execution_slack(100.) < ex.cfg.rotation_lead_s
    assert ex._execution_slack(100., airborne_only=True) > ex.cfg.rotation_lead_s
    asyncio.run(ex._tick(100.))
    ex._rotate_one.assert_not_awaited()

    # Once physically airborne, the same launch is part of the recall model.
    orch.drones['u2'].state.armed = orch.drones['u2'].state.in_air = True
    orch.drones['u2'].state.relative_altitude_m = 25.
    detail = ex._return_slack(100., detail=True, airborne_only=True)
    assert {entry['vehicle'] for entry in detail['entries']} == {'u1', 'u2'}


def test_return_blocker_never_moves_before_climb_complete(chain_fake):
    import asyncio
    ex, orch = chain_fake
    ex.active = ['u1']
    ex.launching.add('u2')
    ex._climb_releases['u2'] = asyncio.Event()
    orch._dispatch.reset_mock()
    asyncio.run(ex._yield_return_blocker_one('u1', 'u1/u2: release corridor clearance', 0.))
    orch._dispatch.assert_not_awaited()


def test_concurrent_return_flag_validation(tmp_path):
    with open('config/l_chain_14uav.yaml') as f:
        raw = yaml.safe_load(f)
    assert load_mission_config('config/l_chain_14uav.yaml').l_chain.concurrent_returns is False
    for value in (True, False, 'true', 1):
        raw['l_chain']['concurrent_returns'] = value
        path = tmp_path / 'config.yaml'
        path.write_text(yaml.safe_dump(raw))
        if isinstance(value, bool):
            assert load_mission_config(path).l_chain.concurrent_returns is value
        else:
            with pytest.raises(ValueError, match='unsafe l_chain'):
                load_mission_config(path)


def test_approach_fixes_geometry_and_cache(chain_fake):
    import math
    from unittest.mock import Mock
    from uavx.flight.staged_geometry import _point_segment
    ex, orch = chain_fake
    ex.identities['u1'].pad = (-600., -10.)
    ex.identities['u2'].pad = (-600., 10.)
    orch.fleet_safety_cfg.hold_drift_m = 2
    orch.fleet_safety_cfg.tracking_error_m = 3
    ex._allowed = Mock(return_value=True)
    ex._event = Mock()
    fixes = ex._approach_fixes()
    assert len(fixes) >= 2
    for i, f in enumerate(fixes):
        assert math.dist(f[:2], (-600., 0.)) == pytest.approx(80)
        assert f[0] >= -600 and f[2] == ex.cfg.altitude_m
        for g in fixes[i + 1:]:
            assert math.dist(f, g) >= 35
            for identity in ex.identities.values():
                assert _point_segment(g[:2], f[:2], identity.pad) >= 35
                assert _point_segment(f[:2], g[:2], identity.pad) >= 35
    assert ex._approach_fixes() is fixes
    ex._event.assert_called_once()


def test_concurrent_routing_and_serial_edf_landing(chain_fake):
    import asyncio
    from unittest.mock import AsyncMock, Mock
    from uavx.flight.chain_executor import RotationChoice
    ex, orch = chain_fake
    ex.cfg.concurrent_returns = True
    ex.active = ['u1', 'u2']
    ex.starts = {'u1': 0., 'u2': -10.}
    ex.opening_sweep_done = True
    ex._move_chain = AsyncMock(return_value=True)
    ex._hold_separation = AsyncMock(return_value=False)
    ex._run_launch_worker = AsyncMock()
    ex._approach_fixes = Mock(return_value=((0., 0., 25.), (0., 100., 25.)))
    ex._execution_slack = Mock(return_value=1000.)
    ex._rotation_choice = Mock(side_effect=lambda now: RotationChoice(
        next((i for i, n in enumerate(ex.active) if n not in ex._return_state), None),
        'ordered', 100., (100., 50.)))
    async def exercise():
        route_release, land_release = asyncio.Event(), asyncio.Event()
        async def route(name):
            await route_release.wait()
            ex._return_state[name] = 'HOLDING'
        order = []
        async def land(name):
            order.append(name)
            ex._return_state[name] = 'LANDING'
            await land_release.wait()
            ex._return_state.pop(name)
            ex._fix_of.pop(name)
            ex.returning = set(ex._return_state)
        ex._route_to_fix = AsyncMock(side_effect=route)
        ex._land_one = AsyncMock(side_effect=land)
        await ex._tick(0.)
        await ex._tick(1.)
        assert set(ex._return_state.values()) == {'ROUTING'}
        assert len(ex._routing_tasks) == 2
        route_release.set()
        await asyncio.gather(*ex._routing_tasks.values())
        ex._return_slack = Mock(return_value={'entries': [
            {'vehicle': 'u1', 'margin_s': 100}, {'vehicle': 'u2', 'margin_s': 50}]})
        await ex._service_concurrent_returns(2.)
        await asyncio.sleep(0)
        assert order == ['u2']
        await ex._service_concurrent_returns(2.)
        assert order == ['u2']
        land_release.set()
        await ex._landing_task
        await ex._service_concurrent_returns(3.)
        await ex._landing_task
        assert order == ['u2', 'u1']
    asyncio.run(exercise())


def test_resource_schedule_limits_returners():
    from uavx.flight.chain_executor import recovery_resource_schedule
    entries = [dict(vehicle=str(i), margin_s=1000 + i, transit_s=10., pad=(i * 100, 0))
               for i in range(4)]
    scheduled = recovery_resource_schedule(entries, lambda a, b: False, 1, 20., return_capacity=2)
    assert [e['release_s'] for e in scheduled] == [10., 10., 40., 60.]
    assert [e['landing_start_s'] for e in scheduled] == [10., 30., 50., 70.]


def test_failed_fix_routing_never_dispatches_unchecked_leg(chain_fake):
    import asyncio
    from unittest.mock import Mock, AsyncMock
    ex, orch = chain_fake
    ex.cfg.concurrent_returns = True
    ex._fix_of['u1'] = (0., 0., 25.)
    ex._return_state['u1'] = 'ROUTING'
    ex._plan_return_route = Mock(return_value=None)
    ex._safe_return_hold = Mock(return_value=True)
    orch._dispatch = AsyncMock(return_value=True)
    asyncio.run(ex._route_to_fix('u1'))
    assert ex._plan_return_route.call_count == 3
    assert ex._return_state['u1'] == 'HOLDING'
    assert all(call.args[1] == 'hold' for call in orch._dispatch.await_args_list)


def test_return_obstacles_include_remaining_route(chain_fake):
    ex, orch = chain_fake
    ex._return_routes['u2'] = [((10., 20., 25.), (30., 40., 25.))]
    assert ((10., 20.), (30., 40.)) in ex._return_obstacles('u1')


def test_contraction_skips_airborne_vehicle_outside_chain(chain_fake):
    import asyncio
    from unittest.mock import AsyncMock
    ex, orch = chain_fake
    ex.active = ['u1']
    orch.drones['u2'].state.in_air = True
    ex._move_chain = AsyncMock()
    asyncio.run(ex._contract())
    ex._move_chain.assert_not_awaited()
    assert 'airborne vehicle outside chain' in ex._events_path.read_text()


def test_leg_clear_checks_airborne_return_route(chain_fake):
    ex, orch = chain_fake
    orch.drones['u2'].state.in_air = True
    ex._return_routes['u2'] = [((0., -30., 25.), (0., 30., 25.))]
    assert ex._leg_clear('u1', (-30., 0., 25.), (30., 0., 25.)) == (False, 'u2')


def test_chain_step_does_not_move_toward_airborne_launcher(chain_fake):
    import asyncio
    from unittest.mock import Mock
    ex, orch = chain_fake
    ex.active = ['u1']
    orch.drones['u1'].state.local_x_m = -500.
    orch.drones['u1'].state.local_y_m = 0.
    orch.drones['u2'].state.local_x_m = -477.
    orch.drones['u2'].state.local_y_m = 0.
    ex.launching.add('u2')
    ex._slots = Mock(return_value=[(-450., 0., 25.)])
    asyncio.run(ex._move_chain(1., advance=False))
    orch._dispatch.assert_not_awaited()


def test_concurrent_launch_rejects_conflicting_return_pad(chain_fake):
    from unittest.mock import Mock
    ex, _ = chain_fake
    ex.cfg.concurrent_returns = True
    ex._return_state['u2'] = 'HOLDING'
    ex.pad_reservations.conflicts = Mock(return_value=True)
    assert ex._launch_return_blocked('u1', (-520., 0., 25.))


def test_concurrent_launch_admits_clear_resources(chain_fake):
    from unittest.mock import Mock
    ex, _ = chain_fake
    ex.cfg.concurrent_returns = True
    ex._return_state['u2'] = 'HOLDING'
    ex.pad_reservations.conflicts = Mock(return_value=False)
    ex._execution_slack = Mock(return_value=ex.cfg.rotation_lead_s + 1.)
    ex._allowed = Mock(return_value=True)
    ex._leg_clear = Mock(return_value=(True, None))
    assert not ex._launch_return_blocked('u1', (-520., 0., 25.))
    assert ex._leg_clear.call_count == 2
    ex._execution_slack.return_value = ex.cfg.rotation_lead_s - 1.
    assert ex._launch_return_blocked('u1', (-520., 0., 25.))


def test_leg_clear_checks_returner_leg_reservation(chain_fake):
    ex, orch = chain_fake
    orch.drones['u2'].state.local_x_m = 100.
    orch.drones['u2'].state.local_y_m = 100.
    ex.returning.add('u2')
    ex._leg_reservations['u2'] = ((0., -30., 25.), (0., 30., 25.))
    assert ex._leg_clear('u1', (-30., 0., 25.), (30., 0., 25.)) == (False, 'u2')


def test_contraction_step_stops_if_launch_begins(chain_fake):
    import asyncio
    ex, orch = chain_fake
    ex.active = ['u1']
    ex.launching.add('u2')
    asyncio.run(ex._move_chain(1., advance=False, root_first=True))
    orch._dispatch.assert_not_awaited()
    assert ex._contraction_blocked


def test_initial_deployment_rotation_priorities_and_early_return(chain_fake):
    from unittest.mock import Mock
    from uavx.flight.chain_executor import RotationChoice
    ex, orch = chain_fake
    ex.phase = 'INITIAL_DEPLOYMENT'
    ex.active = ['u1']
    ex.starts = {'u1': 0.}
    orch.drones['u1'].state.battery_percentage = 80.
    entry = dict(vehicle='u1', margin_s=400., entry_slack_s=300.,
                 wait_before_start_s=100., return_duration_s=150.)
    schedule = dict(entries=[entry], slack_s=300., model='serial', endurance=1200.)
    ex._real_schedule = Mock(return_value=schedule)
    ex._event = Mock()
    choice = RotationChoice(0, 'staggered_return', 300., (400.,))
    assert ex._deployment_choice(100., choice).index is None
    ex.phase = 'STEADY'
    assert choice.index == 0
    ex.phase = 'INITIAL_DEPLOYMENT'
    orch.drones['u1'].state.battery_percentage = 25.
    assert ex._deployment_choice(100., choice).reason == 'battery_reserve'
    orch.drones['u1'].state.battery_percentage = 80.
    entry['margin_s'] = 0.
    assert ex._deployment_choice(100., choice).reason == 'individual_deadline'
    entry.update(margin_s=180., entry_slack_s=10.)
    assert ex._deployment_choice(100., choice).reason == 'recovery_queue_mandatory'
    ex._early_return('u1', 'recovery_queue_mandatory', 100.)
    event, = ex._event.call_args.args
    values = ex._event.call_args.kwargs
    assert event == 'early_return'
    assert {'vehicle', 'phase', 'trigger', 'classification', 'battery_pct', 'sortie_elapsed_s',
            'est_recovery_s', 'est_recovery_energy_pct', 'protected_reserve_pct',
            'recovery_queue_delay_s', 'recovery_slack_s', 'margin_s', 'model'} <= values.keys()
    assert values['classification'] == 'mandatory'


def test_initial_deployment_infeasible_after_admission_timeout(chain_fake):
    from unittest.mock import Mock
    ex, _ = chain_fake
    ex.phase = 'INITIAL_DEPLOYMENT'
    schedule = dict(entries=[dict(vehicle='u1', entry_slack_s=1000.)], slack_s=1000., model='serial')
    ex._real_schedule = Mock(return_value=schedule)
    ex._event = Mock()
    ex._deployment_admission_refused(0., -1., None)
    ex._deployment_admission_refused(121., -1., None)
    assert ex.phase == 'STEADY'
    event = next(c for c in ex._event.call_args_list if c.args[0] == 'FORMATION_INFEASIBLE')
    assert event.kwargs['limiting_constraint'] == 'serial_return_execution'
    assert event.kwargs['target_n'] == len(ex.order)


def test_loop_exit_reason_survives_failed_recovery(chain_fake):
    import asyncio
    import json
    from unittest.mock import AsyncMock, Mock
    ex, orch = chain_fake
    ex._slots = Mock(return_value=[(-520., 0., 25.), (-500., 0., 25.)])
    async def launch(name, target):
        ex.active.append(name)
        ex.launched.add(name)
        ex.starts[name] = 0.
        ex._climb_releases[name].set()
        return True
    ex._launch_one = AsyncMock(side_effect=launch)
    ex._tick = AsyncMock(return_value='rotation_reserve_exhausted')
    ex._recover_all = AsyncMock(return_value=False)
    assert asyncio.run(ex.run()) == 'RECOVERY_UNCONFIRMED'
    events = [json.loads(line) for line in ex._events_path.read_text().splitlines()]
    assert next(e for e in events if e['event'] == 'loop_exit')['reason'] == 'rotation_reserve_exhausted'
    assert events[-1]['loop_reason'] == 'rotation_reserve_exhausted'
