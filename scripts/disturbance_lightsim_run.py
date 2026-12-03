#!/usr/bin/env python3
"""Run the external lightsim with evaluator-side disturbances and an observation feed."""
import argparse
import asyncio
from collections import deque
from dataclasses import asdict
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src'))
sys.path.insert(0, '/home/azureuser/uavx-wt-lightsim-recovery')
from uavx.disturbance.controller_protocol import RecordingControllerStub
from uavx.disturbance.evaluator_injection import EvaluatorInjectionRegistry
from uavx.disturbance.observations import HeartbeatObservation, LinkObservation, PdrSample
from uavx.disturbance.models import DisturbanceRequest, DisturbanceType
from uavx.disturbance.supervisor import DisturbanceSupervisor


class Injector:
    """Registry adapter: only simulator effects, never planner or flight commands."""
    def __init__(self, backends, camera):
        self.backends, self.camera = backends, camera

    def submit_request(self, req, swarm, now):
        if req.disturbance_type.value == 'UAV_FAILURE':
            backend = self.backends.get(req.target)
            if backend is None:
                return SimpleNamespace(status='FAILED')
            backend.inject_failure('disconnect')
        elif req.disturbance_type.value == 'EMERGENCY_TASK':
            matches = [t for t in self.camera.targets if str(t['id']) == req.target]
            if not matches:
                return SimpleNamespace(status='FAILED')
            matches[0]['spawn_s'] = now
        else:
            return swarm.disturbance_manager.submit_request(req, swarm, now)
        return SimpleNamespace(status='SUCCESS')


class Feed:
    def __init__(self, output, supervisor):
        self.output, self.supervisor = output, supervisor
        self.window = deque()
        self.last_routes = {}
        self.route_loss_ts = {}

    def emit(self, observation):
        row = asdict(observation)
        row['observation_type'] = type(observation).__name__
        with self.output.open('a') as f:
            f.write(json.dumps(row) + '\n')
        self.supervisor.observe(observation)

    def sample(self, now, backends, swarm):
        relay = getattr(swarm, 'relay_manager', None)
        points = {name: (b.state.local_x_m, b.state.local_y_m, b.state.local_z_m)
                  for name, b in backends.items() if b.state.connected}
        gcs = relay.gcs_id if relay else 'GCS_0'
        points[gcs] = (-615., 0., 1.5)
        def range_route(start):
            seen, pending = set(), [(start, (start,))]
            while pending:
                node, path = pending.pop(0)
                if node == gcs: return path
                if node in seen or node not in points: continue
                seen.add(node)
                for other in points:
                    override = relay.link_overrides.get((node, other)) if relay else None
                    if other not in seen and math.dist(points[node], points[other]) <= (relay.max_comm_range_m if relay else 200) and (override is None or override.is_connected):
                        pending.append((other, path + (other,)))
            return ()
        for name, backend in sorted(backends.items()):
            age = backend.rx_age_s('heartbeat')
            self.emit(HeartbeatObservation(source='backend.rx_age_s', clock_domain='sim', timestamp=now,
                evidence_refs=(f'backend:{name}:heartbeat@{now}',), uav_id=name,
                last_seen_age=age, fresh=age is not None and age <= 3,
                is_relay=bool(relay and relay.roles.get(name) == 'relay')))
            if relay and name in relay.connectivity_graph and relay.connectivity_graph[name]:
                route = relay.find_route_to_gcs(name)
                source = 'relay_manager.connectivity_graph'
            else:
                route = range_route(name)
                source = 'lightsim_range_model'
            up = bool(route)
            prior_route = self.last_routes.get(name, ())
            if up:
                self.last_routes[name] = tuple(route)
                self.route_loss_ts.pop(name, None)
            else:
                self.route_loss_ts.setdefault(name, now)
            if name in points:
                self.emit(LinkObservation(source=source, clock_domain='sim', timestamp=now,
                    evidence_refs=(f'relay:route:{name}@{now}',), target=name, up=up,
                    isolated_uav=None if up else name, gcs_reachable=up,
                    prior_route=prior_route if not up and now - self.route_loss_ts[name] <= 3 else (),
                    route_loss_ts=self.route_loss_ts.get(name) if not up else None))
        if relay:
            generated, delivered = relay.total_packets_generated, relay.delivered_packets_count
            self.window.append((now, generated, delivered))
            while len(self.window) > 1 and self.window[1][0] <= now - 30:
                self.window.popleft()
            _, g0, d0 = self.window[0]
            g, d = generated-g0, delivered-d0
            # Delivery may refer to packets generated before the window; do not misattribute them.
            if 0 <= d <= g and g:
                self.emit(PdrSample(source='relay_manager.packet_counters', clock_domain='sim', timestamp=now,
                    evidence_refs=(f'relay:packet_counters@{self.window[0][0]}-{now}',), target='GCS_0', generated=g, delivered=d))
        self.supervisor.tick(now, 'sim')


def apply_due(schedule, now, registry, swarm):
    while schedule and schedule[0]['at_s'] <= now:
        row = schedule.pop(0)
        target = row['target']
        if row['type'] != 'EMERGENCY_TASK':
            aliases = {f'UAV_{i+1}': name for i, name in enumerate(sorted(registry.manager.backends))}
            target = '-'.join(aliases.get(part, part) for part in target.split('-'))
        params = {k: row[k] for k in ('duration_s', 'loss_rate') if k in row}
        if 'loss_rate' in params: params['rate'] = params.pop('loss_rate')
        request = DisturbanceRequest(row['event_id'], DisturbanceType(row['type']), target, params)
        result = registry.submit(request, swarm, now, 'sim')
        if result.status in ('FAILED', 'REJECTED'):
            raise RuntimeError(f"Injection {row['event_id']} failed: {getattr(result, 'error_details', result.status)}")


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--src', default=str(ROOT)); p.add_argument('--num-uavs', type=int, default=3)
    p.add_argument('--max-sim-s', type=float, default=600); p.add_argument('--out', required=True)
    p.add_argument('--pois'); p.add_argument('--disturbances', required=True)
    args = p.parse_args()
    out = Path(args.out); out.mkdir(parents=True, exist_ok=True)
    protected = [out / n for n in ('disturbance_observations.jsonl', 'disturbance_injections.json', 'disturbance_events.jsonl', 'disturbance_summary.json', 'disturbance_evaluator_report.json')]
    if any(p.exists() for p in protected):
        raise SystemExit('disturbance output already exists; move it before rerunning')
    schedule = json.loads(Path(args.disturbances).read_text())
    if not isinstance(schedule, list): raise ValueError('disturbances must be a JSON list')
    ids = set()
    for row in schedule:
        if row['event_id'] in ids or not math.isfinite(float(row['at_s'])) or float(row['at_s']) < 0:
            raise ValueError('duplicate event ID or invalid time')
        ids.add(row['event_id']); row['at_s'] = float(row['at_s'])
    schedule.sort(key=lambda x: x['at_s'])
    from tools.lightweight_sim import runner
    supervisor = DisturbanceSupervisor(RecordingControllerStub())
    feed = Feed(protected[0], supervisor); protected[0].touch()
    holder = {}
    camera_cls = runner.CameraSource
    def camera_factory(instances, targets, clock, hfov):
        for row in schedule:
            if row['type'] == 'EMERGENCY_TASK':
                matches = [t for t in targets if str(t['id']) == str(row['target'])]
                if not matches: raise ValueError('emergency target must match an ID in --pois')
                matches[0]['spawn_s'] = float('inf')
        camera = camera_cls(instances, targets, clock, hfov)
        holder.update(camera=camera, backends=instances, clock=clock)
        return camera
    original = runner.orch.SwarmOrchestrator
    class InstrumentedSwarm(original):
        async def run(self, *a, **kw):
            registry = EvaluatorInjectionRegistry(Injector(holder['backends'], holder['camera']), supervisor)
            holder['registry'] = registry
            async def observe():
                while True:
                    now = holder['clock'].now
                    apply_due(schedule, now, registry, self)
                    self.disturbance_manager.tick(now, self)
                    feed.sample(now, holder['backends'], self)
                    await asyncio.sleep(1)
            parent = asyncio.current_task()
            task = asyncio.create_task(observe())
            def on_done(done):
                if not done.cancelled() and done.exception() is not None: parent.cancel()
            task.add_done_callback(on_done)
            try: return await super().run(*a, **kw)
            finally:
                if not task.done(): task.cancel()
                await asyncio.gather(task, return_exceptions=True)
                if not task.cancelled() and task.exception(): raise task.exception()
    args.speedup = 1; args.instant_recharge = False; args.pad_set = 'rows'
    with patch.object(runner, 'CameraSource', camera_factory), patch.object(runner.orch, 'SwarmOrchestrator', InstrumentedSwarm):
        runner.run(args)
    registry = holder.get('registry')
    if registry:
        protected[1].write_text(json.dumps([asdict(x) for x in registry.records.values()], indent=2) + '\n')
        (out / 'disturbance_live_requests.json').write_text(json.dumps([asdict(x) for x in supervisor.controller.requests.values()], indent=2, default=str) + '\n')
    if schedule: print(f'{len(schedule)} scheduled injection(s) not reached', file=sys.stderr)
    from disturbance_lightsim_check import check
    check(out)

if __name__ == '__main__': main()
