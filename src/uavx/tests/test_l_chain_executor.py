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
              route_dtn_packets_and_process_acks=Mock(), _recover_fanout_search_tiered=AsyncMock(),
              _confirm_fleet_recovery=AsyncMock(), _recovery_ground_status=Mock(return_value='ON_PAD'),
              fleet_safety_cfg=NS(climb_timeout_wall_s=1.), flight_profile=None,
              search_sweep=NS(endurance_reserve_fraction=.25, max_search_sim_s=10.),
              _tick_s=Mock(return_value=.001))
    geometry = ChainGeometry((-615, 0, 1.5), (-500, 500, -500, 500), 25, 95, 100)
    ex = ChainExecutor(orch, geometry, cfg.l_chain)
    return ex, orch


def test_chain_launch_uses_existing_fanout_and_arrival(chain_fake):
    import asyncio
    ex, orch = chain_fake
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
    orch._recover_fanout_search_tiered.assert_awaited_once_with(['u1'])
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
    orch._recover_fanout_search_tiered.assert_awaited_once_with(['u1', 'u2'])
    for drone in orch.drones.values():
        drone.state.armed = drone.state.in_air = False
    assert asyncio.run(ex._recover_all())


@pytest.mark.parametrize('starts,cycle,expected', [({'u1': 0., 'u2': 0.}, 1000., 'u1'),
                                                    ({'u1': 0., 'u2': -1000.}, 130., 'u2')])
def test_chain_rotation_order_and_individual_override(chain_fake, starts, cycle, expected):
    import asyncio
    from unittest.mock import AsyncMock
    ex, orch = chain_fake
    ex.active = ['u1', 'u2']
    ex.starts = starts
    ex.cycle_s = cycle
    ex._move_chain = AsyncMock(return_value=True)
    ex._rotate_one = AsyncMock()

    async def exercise():
        await ex._tick(0.)
        assert ex.rotation_task is not None
        first = ex.rotation_task
        await ex._tick(1.)
        assert ex.rotation_task is first
        await first

    asyncio.run(exercise())
    ex._rotate_one.assert_awaited_once_with(expected)


def test_chain_run_reports_unconfirmed_recovery_and_excludes_failed_launch(chain_fake):
    import asyncio
    ex, orch = chain_fake
    orch.search_sweep.max_search_sim_s = 0.
    orch._fly_fanout_vehicle.side_effect = [False, True]
    result = asyncio.run(ex.run())
    assert result == 'RECOVERY_UNCONFIRMED'
    assert ex.active == ['u2']
    orch._recover_fanout_search_tiered.assert_awaited_once_with(['u1', 'u2'])
    orch._confirm_fleet_recovery.assert_awaited_once()
