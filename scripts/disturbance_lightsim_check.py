#!/usr/bin/env python3
"""Replay explicit autonomy-visible observations and evaluator injection timestamps."""
import argparse
import json
import sys
from pathlib import Path
from types import SimpleNamespace
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))
from uavx.disturbance.controller_protocol import RecordingControllerStub
from uavx.disturbance.evaluator_injection import EvaluatorInjectionRegistry, InjectionMetadata
from uavx.disturbance.event_store import EventStore
from uavx.disturbance.supervisor import DisturbanceSupervisor
from uavx.disturbance.observations import HeartbeatObservation, LinkObservation, PdrSample, PerceptionObservation, ReportAckObservation


def check(root):
    root = Path(root)
    outputs = [root / name for name in ('disturbance_events.jsonl', 'disturbance_summary.json', 'disturbance_evaluator_report.json')]
    if any(p.exists() for p in outputs): raise SystemExit('output already exists; move it before rerunning')
    store = EventStore(outputs[0]); sup = DisturbanceSupervisor(RecordingControllerStub(), store)
    registry = EvaluatorInjectionRegistry(SimpleNamespace(), sup)
    injection_file = root / 'disturbance_injections.json'
    injections = json.loads(injection_file.read_text()) if injection_file.exists() else []
    timeline = [(r['injection_ts'], 0, r) for r in injections]
    types = {c.__name__: c for c in (HeartbeatObservation, LinkObservation, PdrSample, PerceptionObservation, ReportAckObservation)}
    feed = root / 'disturbance_observations.jsonl'
    rows = [json.loads(line) for line in feed.read_text().splitlines() if line.strip()] if feed.exists() else []
    timeline += [(r['timestamp'], 1, r) for r in rows]
    for ts, kind, row in sorted(timeline, key=lambda x: (x[0], x[1])):
        if kind == 0:
            metadata = InjectionMetadata(**row); registry.records[metadata.event_id] = metadata
            sup.register_injection(metadata.event_id, metadata.type, metadata.target, ts, metadata.clock_domain)
        else:
            row = dict(row); cls = types[row.pop('observation_type')]
            sup.observe(cls(**row)); sup.tick(ts, 'sim')
    outputs[0].touch(exist_ok=True)
    registry.export_report(outputs[2])
    summary = {'events': len(store.records), 'observations': len(rows), 'injections': len(injections),
               'limitations': 'Only explicit observations are used; deferred requests do not establish recovery or mission impact.'}
    outputs[1].write_text(json.dumps(summary, indent=2) + '\n')
    print(json.dumps(summary))
    return summary


def main():
    p = argparse.ArgumentParser(); p.add_argument('directory', type=Path); check(p.parse_args().directory)
if __name__ == '__main__': main()
