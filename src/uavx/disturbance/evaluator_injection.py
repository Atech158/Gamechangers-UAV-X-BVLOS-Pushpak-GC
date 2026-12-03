"""Evaluator-only metadata. Never pass this registry or hidden truth to autonomy."""
from dataclasses import asdict, dataclass
import json
from pathlib import Path
from typing import Any, Optional
from .command_parser import DisturbanceCommandParser

@dataclass(frozen=True)
class InjectionMetadata:
    event_id: str
    type: str
    target: str
    params: dict
    injection_ts: Optional[float]
    clock_domain: str
    hidden_truth: Any = None

class EvaluatorInjectionRegistry:
    def __init__(self, manager, supervisor=None):
        self.manager = manager
        self.supervisor = supervisor
        self.records = {}
    def submit(self, request, orchestrator, timestamp, clock_domain='sim', hidden_truth=None):
        req = DisturbanceCommandParser.parse_command_line(request) if isinstance(request, str) else DisturbanceCommandParser.parse_dict(request) if isinstance(request, dict) else request
        result = self.manager.submit_request(req, orchestrator, timestamp)
        if req.event_id not in self.records and result.status not in ('REJECTED', 'FAILED'):
            self.records[req.event_id] = InjectionMetadata(req.event_id, req.disturbance_type.value, req.target, dict(req.params), timestamp, clock_domain, hidden_truth)
            if self.supervisor is not None and timestamp is not None:
                self.supervisor.register_injection(req.event_id, req.disturbance_type.value, req.target, timestamp, clock_domain)
        return result
    def correlate(self, event, window_s):
        candidates = [r for r in self.records.values() if r.type == event.type and r.target == event.target and r.clock_domain == event.clock_domain and r.injection_ts is not None and event.detection_ts is not None and 0 <= event.detection_ts-r.injection_ts <= window_s]
        return max(candidates, key=lambda r:r.injection_ts, default=None)

    def export_report(self, path):
        """Write evaluator-only injection metadata and matching supervisor outcomes."""
        rows = []
        outcomes = self.supervisor.store.records if self.supervisor else {}
        for event_id, metadata in self.records.items():
            event = outcomes.get(event_id)
            rows.append({'injection': asdict(metadata),
                         'outcome': event.to_dict() if event else None})
        for event_id, event in outcomes.items():
            if event_id not in self.records:
                rows.append({'injection': None, 'outcome': event.to_dict()})
        destination = Path(path)
        destination.write_text(json.dumps({'events': rows}, indent=2, sort_keys=True) + '\n', encoding='utf8')
        return destination
