"""Append-only snapshots; duplicate event creation never replaces an event."""
from dataclasses import asdict, dataclass, field
import json
from pathlib import Path
from typing import Optional

@dataclass
class EventRecord:
    event_id: str
    type: str
    target: str
    origin: str
    clock_domain: str
    injection_ts: Optional[float] = None
    detection_ts: Optional[float] = None
    response_ts: Optional[float] = None
    recovery_status: str = 'PENDING'
    recovery_ts: Optional[float] = None
    mission_impact: Optional[dict] = None
    mission_impact_reason: Optional[str] = 'controller has not reported impact'
    evidence_refs: list = field(default_factory=list)
    transition_history: list = field(default_factory=list)
    linked_injections: list = field(default_factory=list)
    merged_event_id: Optional[str] = None
    condition_persisted_until: Optional[float] = None
    cause_event_id: Optional[str] = None
    @property
    def state(self):
        return self.transition_history[-1]['state']
    def to_dict(self):
        row = asdict(self)
        for name, start, end in [('detection_latency', self.injection_ts, self.detection_ts), ('response_latency', self.detection_ts, self.response_ts), ('recovery_latency', self.detection_ts, self.recovery_ts)]:
            row[name + '_s'] = end - start if start is not None and end is not None and end >= start else None
            row[name + '_reason'] = None if row[name + '_s'] is not None else 'timestamp missing or out of order'
        return row

class EventStore:
    def __init__(self, path=None):
        self.path = Path(path) if path else None
        self.records = {}
    def create(self, record):
        if record.event_id in self.records:
            return False
        self.records[record.event_id] = record
        self.append(record)
        return True
    def append(self, record):
        if self.records.get(record.event_id) is not record:
            raise ValueError('unknown event')
        if self.path:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            with self.path.open('a', encoding='utf8') as f:
                f.write(json.dumps(record.to_dict(), sort_keys=True) + '\n')
