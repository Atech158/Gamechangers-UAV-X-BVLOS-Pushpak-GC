import asyncio
from dataclasses import replace
import json
import math
import time
from pathlib import Path
from unittest.mock import patch

from .backend import MockArduPilotBackend
from .clock import VirtualClock, run_virtual
from .mock_camera import CameraSource
from uavx.config import load_mission_config
from uavx.competition import evaluation_params_path, load_evaluation_params, apply_evaluation_params
from uavx.coordinates import GCS_ORIGIN_LAT, GCS_ORIGIN_LON, GCS_ORIGIN_ALT
from uavx.perception.mission_reporting import MissionReportingService
from uavx.flight.recovery_supervisor import RecoveryWatch
from uavx.timebase import MissionClock
import uavx.swarm_orchestrator as orch
import uavx.flight.chain_executor as chain


def run(args):
    out = Path(args.out).resolve(); out.mkdir(parents=True, exist_ok=True)
    root = Path(args.src).resolve()
    cfg = load_mission_config(root / 'config/l_chain_14uav.yaml')
    cfg.logging.output_dir = str(out)
    params = load_evaluation_params(evaluation_params_path())
    apply_evaluation_params(params, cfg)
    cfg.flight_backend.uavsim_vehicles = ','.join(str(i + 1) for i in range(args.num_uavs))
    pads = [(x, y) for x, ys in [(-606., range(-15, 16, 6)), (-612., range(-15, 16, 6)), (-618., range(-15, -8, 6))] for y in ys][:args.num_uavs]
    if getattr(args, 'pad_set', 'rows') == 'spread':
        from uavx.flight.pad_layout import official_apron_pads, select_spread_pads
        pads = [tuple(p) for p in select_spread_pads(official_apron_pads(), args.num_uavs)]
    vehicles = [{'name': f'ardupilot_iris_gimbal_{i}', 'sysid': i+1, 'index': i, 'backend': 'ardupilot', 'spawn': {'enu': [x,y,0,0,0,0]}, 'endpoints': {'mavlink': f'udp:127.0.0.1:{14550+i}'}, 'capabilities': {'sensors': [{'id': 'camera', 'mount': 'gimbal_static', 'pitch_down_deg': 90.0}]}} for i,(x,y) in enumerate(pads)]
    manifest = {'schema_version': 4, 'world': {'name': 'lightsim', 'origin': {'latitude_deg': GCS_ORIGIN_LAT, 'longitude_deg': GCS_ORIGIN_LON, 'elevation_m': GCS_ORIGIN_ALT}}, 'roi': {'size_m': [1000,1000], 'mission_extent_enu': [-500,500,-500,500]}, 'gcs': {'pose_enu': [-615,0,1.5,0,0,0], 'pads': len(pads)}, 'vehicles': vehicles}
    targets = json.loads(Path(args.pois).read_text()) if args.pois else []
    clock = VirtualClock(); instances = {}; ticks = []; events = []; holder = {}; error = None
    wall_start = time.monotonic()
    class LightSimBackend(MockArduPilotBackend):
        def __init__(self, **kw):
            super().__init__(**kw, clock=clock)
            instances[self.uav_id] = self
    camera = CameraSource(instances, targets, clock, math.radians(cfg.perception.hfov_deg))
    def service(*a, **kw):
        kw['detector'] = camera
        return MissionReportingService(*a, **kw)
    original = chain.ChainExecutor
    class RecordingChain(original):
        def __init__(self, *a, **kw):
            super().__init__(*a, **kw); holder['chain'] = self
        def _event(self, event, **values):
            events.append(dict(event=event, sim_s=clock.now, **values))
            super()._event(event, **values)
    async def sample(swarm):
        while True:
            ex = holder.get('chain'); now = swarm.mission_clock.sim_elapsed_s if swarm.mission_clock else 0
            margins = {}
            if ex and ex.active:
                try: margins = dict(zip(ex.active, ex._rotation_choice(now).individual_margins_s))
                except (KeyError, ValueError): pass
            nodes = {}; states = []
            for v in vehicles:
                b = instances.get(v['name']); s = b.state if b else None
                x,y = v['spawn']['enu'][:2]
                if s: x,y = s.local_x_m,s.local_y_m
                z = s.relative_altitude_m if s else 0
                nodes[v['name']] = (x,y,z)
                states.append(dict(id=v['name'], x=x, y=y, z=z, velocity=list(s.velocity_ned) if s else [0,0,0], battery=s.battery_percentage if s else 100, mode=s.flight_mode if s else 'PARKED', armed=s.armed if s else False, in_air=s.in_air if s else False, chain_state=('rotation' if ex and ex.in_transit == v['name'] else 'leg_wait' if events and events[-1].get('event') == 'leg_wait' and events[-1].get('vehicle') == v['name'] and clock.now-events[-1]['sim_s'] < 1 else 'active' if ex and v['name'] in ex.active else 'parked'), deadline_margin_s=margins.get(v['name'])))
            nodes['GCS'] = (-615,0,1.5)
            names = list(nodes); links = [[a,b] for i,a in enumerate(names) for b in names[i+1:] if math.dist(nodes[a],nodes[b]) <= params.r_comm_m]
            ticks.append({'t':clock.now,'uavs':states,'links':links})
            await asyncio.sleep(1)
    async def mission():
        with patch.object(orch, 'FrameReceiver', lambda **kw: camera), patch.object(orch, 'MissionReportingService', service), patch.object(orch, 'AsyncArduPilotBackend', LightSimBackend), patch.object(orch, 'MissionClock', lambda *a, **kw: MissionClock(*a, **(kw | {'wall_source':lambda:clock.now}))), patch.object(orch, 'RecoveryWatch', lambda *a, **kw: RecoveryWatch(*a, **(kw | {'clock':lambda:clock.now}))), patch.object(chain, 'ChainExecutor', RecordingChain):
            swarm = orch.SwarmOrchestrator(cfg, sim_mode='sitl', is_smoke_test=False, custom_log_dir=str(out), flight_backend='ardupilot', uavsim_manifest=manifest, uavsim_vehicles=[v['name'] for v in vehicles])
            holder['swarm'] = swarm
            sampler = asyncio.create_task(sample(swarm))
            try: await swarm.run(max_duration_s=args.max_sim_s)
            finally:
                sampler.cancel(); await asyncio.gather(sampler, return_exceptions=True)
    try: run_virtual(mission(), clock, limit_s=args.max_sim_s)
    except Exception as exc: error = repr(exc)
    (out/'log.json').write_text(json.dumps({'label':'SYNTHETIC - not YOLO validation' + ('; INSTANT_RECHARGE=ON (organiser-approved)' if getattr(args,'instant_recharge',False) else '; INSTANT_RECHARGE=OFF'),'ticks':ticks, 'events':events}))
    swarm=holder.get('swarm'); ex=holder.get('chain')
    from .evaluation import evaluate, report
    termination = getattr(swarm, '_termination_reason', None)
    if error and termination in (None, 'COMPLETED'):
        termination = 'SIMULATION_ERROR'
    summary = evaluate(ticks, events, vehicles, cfg, termination, error)
    coverage = getattr(swarm, 'frame_coverage', None)
    summary['search_coverage'] = coverage.stats() if coverage is not None else None
    safety = (getattr(swarm, 'safety_timeline', {}) or {}).get('safety_events', [])
    stop = (getattr(swarm, 'safety_timeline', {}) or {}).get('stop')
    summary['safety_stops'] = [stop] if stop and 'SAFETY' in str(stop) else []
    summary['safety_events'] = safety
    summary['battery_rth_events'] = [e for e in safety if 'BATTERY_RTH' in str(e.get('kind', ''))]
    report_path = out / 'reporting' / 'reporting_summary.json'
    if report_path.exists():
        report_data = json.loads(report_path.read_text())
        summary['pois_reported'] = [t for t in (report_data.get('targets') or {}).get('targets', []) if t.get('reporting_state') in ('GCS_CONFIRMED', 'LATE')]
    summary['instant_recharge'] = bool(getattr(args, 'instant_recharge', False))
    summary['pad_set'] = getattr(args, 'pad_set', 'rows')
    summary['label'] = summary.get('label', '') + ('; INSTANT_RECHARGE=ON (organiser-approved)' if summary['instant_recharge'] else '; INSTANT_RECHARGE=OFF')
    summary['simulated_s'] = clock.now
    summary['wall_s'] = time.monotonic() - wall_start
    summary['requested_speedup'] = args.speedup
    summary['actual_speedup'] = clock.now / summary['wall_s'] if summary['wall_s'] else None
    (out/'summary.json').write_text(json.dumps(summary, indent=2))
    report(out, ticks, summary)
    print(json.dumps(summary, indent=2))
