import asyncio
import math
from types import SimpleNamespace
from unittest.mock import AsyncMock

from uavx.flight.fleet_safety import FleetSafetyConfig
from uavx.swarm_orchestrator import SwarmOrchestrator


def test_pad_gate_waits_for_fresh_position():
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orch.fleet_safety_cfg = FleetSafetyConfig()
    orch.fleet_identities = [SimpleNamespace(name='u', pad=(-606., -15.))]
    orch.drones = {'u': SimpleNamespace(state=SimpleNamespace(
        armed=False, local_x_m=-606., local_y_m=-15., relative_altitude_m=0.))}
    orch._takeoff_safety_tick = AsyncMock()
    orch._progress_stopped = lambda: False
    orch._tick_s = lambda: .001
    calls = []
    def commandable(_):
        calls.append(1)
        return (len(calls) >= 3, 'link not fresh (position age None)')
    orch._commandable = commandable
    orch._request_stop = lambda *a: (_ for _ in ()).throw(AssertionError('unexpected stop'))

    assert asyncio.run(orch._wait_wave_on_pad(['u'], 1)) is True
    assert len(calls) == 3
    assert orch._takeoff_safety_tick.await_count == 3


def test_pad_gate_fails_closed_on_timeout():
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orch.fleet_safety_cfg = FleetSafetyConfig()
    orch.fleet_identities = [SimpleNamespace(name='u', pad=(-606., -15.))]
    orch.drones = {'u': SimpleNamespace(state=SimpleNamespace(
        armed=False, local_x_m=-606., local_y_m=-15., relative_altitude_m=0.))}
    orch._takeoff_safety_tick = AsyncMock()
    orch._progress_stopped = lambda: False
    orch._commandable = lambda _: (False, 'link not fresh (position age None)')
    stops = []
    orch._request_stop = lambda *args: stops.append(args)

    assert asyncio.run(orch._wait_wave_on_pad(['u'], 0)) is False
    assert stops[0][0] == 'LAUNCH_PAD_NOT_CONFIRMED'


def test_preflight_defaults_and_wait_for_position():
    cfg = FleetSafetyConfig.from_dict({})
    assert cfg.prearm_enforce_min_separation is True
    assert cfg.abort_on_pre_takeoff_telemetry_stale is True
    cfg.abort_on_pre_takeoff_telemetry_stale = False
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orch.fleet_safety_cfg = cfg
    orch.climb_status = {}
    orch.drones = {'u': SimpleNamespace(state=SimpleNamespace(armed=True, relative_altitude_m=20))}
    orch._takeoff_safety_tick = AsyncMock()
    orch._progress_stopped = lambda: False
    orch._tick_s = lambda: 0.001
    calls = []
    def commandable(_):
        calls.append(1)
        return (len(calls) >= 3, 'link not fresh (position age None)')
    orch._commandable = commandable
    async def dispatch(*args):
        assert len(calls) >= 3
        return True
    orch._dispatch = dispatch
    orch._hop_safety_event = lambda *a, **k: (_ for _ in ()).throw(AssertionError('unexpected safety abort'))
    result = asyncio.run(orch._climb_wave_supervised(['u'], {'u': 20}, 1, {}))
    assert result == {'u': 'CLIMBED'}


def test_clearance_target_clears_every_avoid_pad_on_an_official_6m_row():
    """UAV 0 and UAV 4 are 24 m apart on official 6 m pads, so they can share a wave.
    The next wave (UAV 1 and UAV 5) has pads 6 m from UAV 0 and UAV 4. A centroid
    step of only 22 m along the row lands UAV 4 16 m from pad 5 — still inside the
    bubble. The target must be outside every avoid pad's clearance."""
    from types import SimpleNamespace as NS
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orch.fleet_identities = [
        NS(name=f'u{i}', pad=(-356., -15. + 6.0 * i)) for i in range(6)
    ]
    orch.fleet_frame_routes = None
    need = 22.0
    # Same packing takeoff_fleet uses on this row: previous wave {0, 4}, next {1, 5}.
    next_pads = [orch.fleet_identities[1].pad, orch.fleet_identities[5].pad]
    for name in ('u0', 'u4'):
        target = orch._clearance_target(name, next_pads, need)
        own = next(v.pad for v in orch.fleet_identities if v.name == name)
        for pad in list(next_pads) + [own]:
            assert math.hypot(target[0] - pad[0], target[1] - pad[1]) >= need - 1e-9, (name, target, pad)

def test_clearance_holds_next_wave_until_previous_is_outside_official_pad_bubble():
    from types import SimpleNamespace as NS
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orch.config = NS(safety=NS(min_separation_m=20))
    orch.fleet_safety_cfg = FleetSafetyConfig()
    orch.fleet_identities = [NS(name='a', pad=(-606., -15.)), NS(name='b', pad=(-606., -9.))]
    orch.fleet_frame_routes = None
    orch.altitude_plan = NS(altitude=lambda _: 20)
    state = NS(armed=True, relative_altitude_m=20., local_x_m=-606., local_y_m=-15.)
    orch.drones = {'a': NS(state=state)}
    orch.climb_status = {'a': 'CLIMBED'}  # dispatch already returned
    orch._active_vehicle_ids = lambda: ['a', 'b']
    orch._commandable = lambda _: (True, '')
    orch._progress_stopped = lambda: False
    orch._tick_s = lambda: .001
    orch._dispatch = AsyncMock(return_value=True)
    calls = []
    async def tick(_):
        calls.append(state.local_y_m)
        if len(calls) == 3:
            state.local_y_m = -40.
    orch._takeoff_safety_tick = tick
    asyncio.run(orch._clear_previous_wave(['a'], ['b'], 1))
    assert len(calls) == 3
    assert all(abs(y + 9) <= 22 for y in calls)
    assert orch._dispatch.await_count == 1
    assert orch._dispatch.await_args.args[1] == 'goto_location'


def test_pad_gate_reports_world_frame_offset_when_ekf_home_pose_is_not_the_pad():
    # COVERAGE-06: vehicles were on the official pads in GPS, disarmed, and commandable,
    # but published local ENU stayed near (0, 0) (EKF3 origin = own pad) while the
    # identity pad is world ENU. The gate must not confirm, and the stop reason must
    # name the offset (not an empty 'unconfirmed: ').
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orch.fleet_safety_cfg = FleetSafetyConfig()
    orch.fleet_identities = [SimpleNamespace(name='u', pad=(-606., -15.))]
    orch.drones = {'u': SimpleNamespace(state=SimpleNamespace(
        armed=False, local_x_m=0.012, local_y_m=0.013, relative_altitude_m=0.))}
    orch._takeoff_safety_tick = AsyncMock()
    orch._progress_stopped = lambda: False
    orch._commandable = lambda _: (True, '')
    stops = []
    orch._request_stop = lambda *args: stops.append(args)

    assert asyncio.run(orch._wait_wave_on_pad(['u'], 0)) is False
    assert stops[0][0] == 'LAUNCH_PAD_NOT_CONFIRMED'
    detail = stops[0][1]
    assert 'unconfirmed:' in detail
    assert '606' in detail
    assert 'manifest pad' in detail
    assert not detail.rstrip().endswith('unconfirmed:')


def test_p1_4_config_uses_manifest_origin_frame():
    from pathlib import Path
    from uavx.config import load_mission_config
    cfg = load_mission_config(str(Path(__file__).resolve().parents[3] / 'config/p1_4_camera_coverage_search.yaml'))
    assert cfg.flight_backend.local_frame == 'manifest_origin'


def test_p1_4_allotted_time_meets_the_legal_endurance_budget():
    """mission.allotted_time_s is OUR flight-clock cap, not an organizer limit.

    It must not sit below the organizer's legal endurance budget (test/params.yaml
    T_MAX_BATTERY = 20 min = 1200 s, matched here by safety.battery.uav_max_flight_time_s)
    less the configured route-planning reserve (search_sweep.endurance_reserve_fraction):
    at 300 s (COVERAGE-10) the mission clock cut off a planned in-ROI lane whose own
    1200 s / 0.25 reserve budget already fit. It also must not exceed either the
    organizer battery limit or the 45 min / 2700 s operational ceiling (Rule 1): those
    are not per-UAV endurance to raise this flight clock past.
    """
    from pathlib import Path
    from uavx.config import MISSION_MAX_DURATION_S, load_mission_config
    from uavx.flight.search_sweep import SearchSweep
    cfg = load_mission_config(str(Path(__file__).resolve().parents[3] / 'config/p1_4_camera_coverage_search.yaml'))
    sweep = SearchSweep.from_dict(cfg.flight_backend.search_sweep)
    endurance_s = cfg.safety.battery.uav_max_flight_time_s
    assert sweep.endurance_sim_s == 0.0  # 0 = use safety.battery.uav_max_flight_time_s, as documented in the yaml
    legal_budget_s = endurance_s * (1.0 - sweep.endurance_reserve_fraction)
    assert cfg.mission.allotted_time_s >= legal_budget_s
    assert cfg.mission.allotted_time_s <= endurance_s
    assert cfg.mission.allotted_time_s <= MISSION_MAX_DURATION_S
    # RTH must still trigger strictly before the mission clock runs out, and not so
    # early it cuts off the reserve-adjusted legal budget it is meant to protect.
    assert legal_budget_s <= cfg.mission.rth_deadline_s < cfg.mission.allotted_time_s

