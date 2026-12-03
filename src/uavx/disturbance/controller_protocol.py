"""Request-only boundary: the mission controller retains all command authority."""
from dataclasses import dataclass
from enum import Enum
from typing import Protocol, Tuple

class RequestKind(str, Enum):
    REASSIGN_TASKS = 'REASSIGN_TASKS'
    REPLACE_RELAY_OR_REROUTE = 'REPLACE_RELAY_OR_REROUTE'
    BUFFER_AND_RETRY_REPORTS = 'BUFFER_AND_RETRY_REPORTS'
    PRIORITISE_EMERGENCY_TASK = 'PRIORITISE_EMERGENCY_TASK'
    REQUEST_SAFE_TERMINATION = 'REQUEST_SAFE_TERMINATION'

@dataclass(frozen=True)
class RecoveryRequest:
    event_id: str
    request_id: str
    kind: RequestKind
    target: str
    reason: str
    evidence_refs: Tuple[str, ...]
    created_ts: float

@dataclass(frozen=True)
class Decision:
    status: str
    evidence_refs: Tuple[str, ...] = ()

class MissionControllerPort(Protocol):
    def submit_request(self, req: RecoveryRequest) -> Decision: ...

class RecordingControllerStub:
    def __init__(self, status='deferred'):
        self.status = status
        self.requests = {}
    def submit_request(self, req):
        if req.request_id not in self.requests:
            self.requests[req.request_id] = req
        elif self.requests[req.request_id] != req:
            raise ValueError('request ID reused with different contents')
        return Decision(self.status)
