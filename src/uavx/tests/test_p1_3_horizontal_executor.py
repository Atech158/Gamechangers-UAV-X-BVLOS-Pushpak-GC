"""Ten-vehicle executor regression with synthetic, separated pads."""
import asyncio
import math

import pytest

from uavx.config import load_mission_config
from uavx.swarm_orchestrator import SwarmOrchestrator
from uavx.tests.test_phase2f_1b2_short_hop import HopFake, hop, calls_of  # noqa: F401
from uavx.tests.test_phase2f_multi_uav import fleet_fake, fleet_manifest  # noqa: F401


def make_orch(tmp_path, separation=20):
    cfg = load_mission_config('config/uavsim_2uav_short_hop.yaml')
    cfg.logging.output_dir = str(tmp_path / 'metrics')
    cfg.safety.min_separation_m = separation
    cfg.mission.time_step_s = 0.01
    cfg.flight_backend.fleet_safety['climb_timeout_wall_s'] = 0.3
    cfg.flight_backend.short_hop.update(hold_sim_s=0, dwell_sim_s=0, safety_tick_wall_s=0.01)
    manifest = fleet_manifest(n=10, overrides={i: {'spawn': {'enu': [-356, -135 + 27*i, 0.195, 0, 0, 0.04]}} for i in range(10)})
    return SwarmOrchestrator(config=cfg, sim_mode='sitl', is_smoke_test=True,
        custom_log_dir=str(tmp_path / 'run'), uavsim_manifest=manifest, uavsim_vehicles=10)


def test_ten_vehicle_short_hop(hop, tmp_path, monkeypatch):
    orch = make_orch(tmp_path)
    ticks, launches = [], []
    original_tick = orch._separation_tick
    original_takeoff = HopFake.takeoff
    async def takeoff(self, altitude_m=15):
        launches.append(self.uav_id)
        return await original_takeoff(self, altitude_m)
    def tick(now):
        flying = [s for s in orch.telemetry_map.values() if s.armed or s.relative_altitude_m > .5]
        ticks.extend(math.dist((a.local_x_m, a.local_y_m, a.relative_altitude_m),
                               (b.local_x_m, b.local_y_m, b.relative_altitude_m))
                     for i, a in enumerate(flying) for b in flying[i+1:])
        original_tick(now)
    monkeypatch.setattr(HopFake, 'takeoff', takeoff)
    monkeypatch.setattr(orch, '_separation_tick', tick)
    asyncio.run(orch.run(max_duration_s=600))
    order = [v.name for v in orch.horizontal_transition_plan.vehicles]
    assert orch._termination_reason == 'SHORT_HOP_COMPLETE'
    assert launches == order
    assert set(orch.altitude_plan.altitudes.values()) == {orch.horizontal_transition_plan.altitude_m}
    assert ticks and min(ticks) >= orch.config.safety.min_separation_m
    assert HopFake.recovery_order == list(reversed(order))
    assert all(not f.state.armed for f in HopFake.instances)


def test_stalled_climb_stops_later_launches_and_recovers(hop, tmp_path, monkeypatch):
    orch = make_orch(tmp_path)
    original = HopFake.takeoff
    async def stalled(self, altitude_m=15):
        if self.vehicle.sysid == 2:
            self.calls.append(('takeoff', altitude_m))
            self.state.armed = self.state.in_air = True
            self.state.local_x_m, self.state.local_y_m = self.vehicle.spawn_enu[:2]
            return True
        return await original(self, altitude_m)
    monkeypatch.setattr(HopFake, 'takeoff', stalled)
    asyncio.run(orch.run(max_duration_s=600))
    assert orch.safety_timeline['horizontal_launch_faults']
    assert sum(bool(calls_of(f, 'takeoff')) for f in HopFake.instances) == 2
    assert all(not f.state.armed for f in HopFake.instances)


def test_larger_r_safe_refuses_same_tracks(hop, tmp_path):
    with pytest.raises(ValueError, match='tracks'):
        make_orch(tmp_path, separation=30)


def test_stale_telemetry_stops_launches(hop, tmp_path, monkeypatch):
    orch = make_orch(tmp_path)
    original = orch._commandable
    def commandable(u_id, need_position=True):
        if orch._mission_phase == 'TAKEOFF' and orch.drones[u_id].state.armed:
            return False, 'link not fresh (position age)'
        return original(u_id, need_position)
    monkeypatch.setattr(orch, '_commandable', commandable)
    asyncio.run(orch.run(max_duration_s=600))
    assert sum(bool(calls_of(f, 'takeoff')) for f in HopFake.instances) == 1
    assert any(e['kind'] == 'CLIMB_TELEMETRY_STALE' for e in orch.safety_timeline['safety_events'])
    assert all(not f.state.armed for f in HopFake.instances)
