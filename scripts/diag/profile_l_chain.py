#!/usr/bin/env python3
"""Offline synthetic-state profile; no simulator, network, or flight commands."""
import asyncio
import cProfile
import io
import pstats
import tempfile
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import AsyncMock, Mock

from uavx.config import load_mission_config
from uavx.flight.chain_executor import ChainExecutor
from uavx.flight.fanout_launch import ScheduledLaunch, TimedPoint, Trajectory, plan_fanout_launch
from uavx.flight.staged_departure import StoppingBudget
from uavx.flight.fleet_safety import FleetSafetyConfig
from uavx.swarm_orchestrator import SwarmOrchestrator
from types import MethodType
from uavx.flight.fleet_safety import VehicleIdentity
from uavx.strategy.l_chain import ChainGeometry


def build(directory):
    cfg = load_mission_config('config/l_chain_14uav.yaml')
    cfg.logging.output_dir = str(directory)
    pads = [(x, y) for x, ys in [(-606., range(-15, 16, 6)),
                                   (-612., range(-15, 16, 6)),
                                   (-618., range(-15, -8, 6))] for y in ys]
    fleet = [VehicleIdentity(f'ardupilot_iris_gimbal_{i}', i + 1, pad)
             for i, pad in enumerate(pads)]
    drones = {v.name: NS(state=NS(local_x_m=v.pad[0], local_y_m=v.pad[1],
                    relative_altitude_m=13.6 if i == 0 else 0., armed=i == 0, in_air=i == 0))
              for i, v in enumerate(fleet)}
    clock = NS(sim_elapsed_s=0., update=Mock())
    entries = {v.name: ScheduledLaunch(i, 'search', Trajectory(v.name, 'search', 'profile',
               (TimedPoint(0., (*v.pad, 25.)), TimedPoint(1., (-520., -100., 25.)))), 0.)
               for i, v in enumerate(fleet)}
    orch = NS(config=cfg, fleet_identities=fleet, drones=drones, mission_clock=clock,
        _active_vehicle_ids=lambda: {v.name for v in fleet}, _wave_fanout_schedule=lambda: entries,
        _fly_fanout_vehicle=AsyncMock(return_value=True), _fanout_wait_at=AsyncMock(return_value=True),
        _dispatch=AsyncMock(return_value=True), _hop_safety_tick=AsyncMock(),
        _staged_live_guard=lambda: None, _progress_stopped=lambda: False, _stop_request=None,
        _commandable=lambda name: (True, ''), _reporting_tick=lambda: None, _reporting_task=None,
        route_dtn_packets_and_process_acks=lambda now: None,
        altitude_plan=NS(altitude=lambda name: cfg.l_chain.altitude_m, lock=lambda name: None),
        fleet_safety_cfg=NS(climb_timeout_wall_s=1.),
        search_sweep=NS(endurance_reserve_fraction=.25, max_search_sim_s=600.), _tick_s=lambda: .01)
    g = cfg.gcs
    geometry = ChainGeometry((g.local_x_m, g.local_y_m, g.local_z_m), (-500., 500., -500., 500.),
                             cfg.l_chain.altitude_m, cfg.l_chain.link_target_m,
                             g.comm_range_m, cfg.safety.min_separation_m)
    orch.climb_status = {}
    orch._fanout_search_enabled = lambda: False
    orch._takeoff_safety_tick = AsyncMock()
    orch._fly_fanout_vehicle = MethodType(SwarmOrchestrator._fly_fanout_vehicle, orch)
    ex = ChainExecutor(orch, geometry, cfg.l_chain)
    ex._event = lambda *args, **kwargs: None
    return ex


async def exercise(ex):
    # Initial planning and first launch/clearance, then a 14-member tick workload.
    slots = ex._slots(14)
    cfg = ex.orch.config
    fc = FleetSafetyConfig.from_dict(cfg.flight_backend.fleet_safety)
    budget = StoppingBudget(fc.a_min_mps2, fc.processing_delay_s, fc.command_response_latency_s,
                            fc.position_uncertainty_m, fc.tracking_error_m)
    plan = plan_fanout_launch(ex.orch.fleet_identities, {n: 'search' for n in ex.order},
        dict(zip(ex.order, slots)), speed_mps=cfg.safety.max_flight_speed_mps,
        fence=cfg.safety.geofence, min_alt_m=cfg.safety.geofence.min_alt_m,
        max_alt_m=cfg.safety.geofence.max_alt_m, r_safe_m=cfg.safety.min_separation_m,
        position_error_m=fc.position_error_m, budget=budget, telemetry_age_s=fc.telemetry_age_max_s,
        hold_drift_m=fc.hold_drift_m, curve_offset_m=120., start_s_step=5., max_delay_steps=40)
    print(f'fanout planner: scheduled={len(plan.schedule)} refused={len(plan.refused)}')
    await ex._launch_one(ex.order[0], slots[0])
    ex.active = list(ex.order)
    ex.starts = {name: 0. for name in ex.order}
    for name, point in zip(ex.order, slots):
        state = ex.orch.drones[name].state
        state.local_x_m, state.local_y_m, state.relative_altitude_m = point
        state.armed = state.in_air = True
    for _ in range(100):
        await ex._tick(0.)
        if ex.rotation_task:
            ex.rotation_task.cancel()
            await asyncio.gather(ex.rotation_task, return_exceptions=True)
            ex.rotation_task = None
            ex.in_transit = None


def main():
    with tempfile.TemporaryDirectory() as tmp:
        ex = build(Path(tmp))
        profile = cProfile.Profile()
        profile.enable()
        asyncio.run(exercise(ex))
        profile.disable()
        output = io.StringIO()
        pstats.Stats(profile, stream=output).strip_dirs().sort_stats('cumulative').print_stats(30)
        print(output.getvalue())


if __name__ == '__main__':
    main()
