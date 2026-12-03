import asyncio
from types import SimpleNamespace

from tools.lightweight_sim.clock import VirtualClock, run_virtual
from tools.lightweight_sim.backend import MockArduPilotBackend


def test_timeout_cancels_tasks_before_restoring_monotonic_clock():
    import time
    import pytest
    observed = []
    async def pending():
        try:
            await asyncio.sleep(100)
        finally:
            observed.append(time.monotonic())
    async def mission():
        asyncio.create_task(pending())
        await asyncio.sleep(100)
    with pytest.raises(TimeoutError):
        run_virtual(mission(), VirtualClock(), 1)
    assert observed == [0.0]


def test_virtual_clock_advances_backend_and_restores_time():
    import time
    original = time.monotonic
    clock = VirtualClock()
    vehicle = SimpleNamespace(spawn_enu=(0., 0., 0.), sysid=1)
    b = MockArduPilotBackend(vehicle, 'u1', clock=clock, max_speed_mps=5, max_flight_time_s=1200)
    async def fly():
        assert await b.connect()
        assert await b._command('prearm_guided', b.iface.set_mode, 'GUIDED', deadline_s=15.)
        assert b.state.flight_mode == 'GUIDED'
        assert await b.takeoff(10)
        assert b.state.relative_altitude_m == 10
        assert b.state.battery_percentage < 100
        assert await b.land()
        await asyncio.sleep(4)
        assert not b.state.armed
        assert b.iface.landed_state_raw == 1
        b.state.battery_percentage = 50.
        before = b.state.battery_percentage
        await asyncio.sleep(30)
        assert b.state.battery_percentage > before
        assert b.iface.battery_remaining_raw == round(b.state.battery_percentage)
    run_virtual(fly(), clock, 90)
    assert clock.now > 0
    assert time.monotonic is original


def test_evaluation_counts_observed_armed_vehicle_and_separation():
    from uavx.config import load_mission_config
    from tools.lightweight_sim.evaluation import evaluate
    cfg = load_mission_config('config/l_chain_14uav.yaml')
    vehicles = [{'name':'a','spawn':{'enu':[-606,0,0]}}, {'name':'b','spawn':{'enu':[-606,30,0]}}]
    def state(name, y):
        return {'id':name,'x':-606,'y':y,'z':10,'armed':True,'in_air':True,'battery':90,'deadline_margin_s':None}
    ticks = [{'t':10,'uavs':[state('a',0),state('b',30)]}]
    result = evaluate(ticks, [], vehicles, cfg, 'STOPPED', None)
    assert result['launched_n'] == 2
    assert result['min_pairwise_airborne_3d']['distance_m'] == 30
    assert not result['all_landed_own_pad']
    assert result['min_individual_deadline_margin_s']['a'] is not None
