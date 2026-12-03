"""Immutable autonomy-visible inputs. Timestamps are monotonic within clock_domain."""
from dataclasses import dataclass
from typing import Optional, Tuple

@dataclass(frozen=True, kw_only=True)
class Observation:
    source: str
    clock_domain: str
    timestamp: float
    evidence_refs: Tuple[str, ...] = ()
    def __post_init__(self):
        if self.clock_domain not in ('sim', 'mission'):
            raise ValueError('clock_domain must be sim or mission')

@dataclass(frozen=True, kw_only=True)
class HeartbeatObservation(Observation):
    uav_id: str
    last_seen_age: Optional[float]
    fresh: bool
    is_relay: bool = False

@dataclass(frozen=True, kw_only=True)
class LinkObservation(Observation):
    target: str
    up: bool
    isolated_uav: Optional[str] = None
    gcs_reachable: Optional[bool] = None
    buffered_reports_delivered: bool = False
    prior_route: Tuple[str, ...] = ()
    route_loss_ts: Optional[float] = None

@dataclass(frozen=True, kw_only=True)
class PdrSample(Observation):
    target: str
    delivered: int
    generated: int
    @property
    def pdr(self):
        if self.generated < 0 or self.delivered < 0 or self.delivered > self.generated:
            raise ValueError('invalid packet counts')
        return self.delivered / self.generated if self.generated else None

@dataclass(frozen=True, kw_only=True)
class PerceptionObservation(Observation):
    detection_id: str
    verified: bool = False
    uav_id: Optional[str] = None

@dataclass(frozen=True, kw_only=True)
class ReportAckObservation(Observation):
    detection_id: str
    gcs_receipt_ts: Optional[float]
    ack_ts: Optional[float]
    target: Optional[str] = None
    buffered_reports_delivered: bool = False

@dataclass(frozen=True, kw_only=True)
class ControllerResult(Observation):
    request_id: str
    status: str
    details: tuple = ()
    mission_impact: Optional[dict] = None

@dataclass(frozen=True, kw_only=True)
class SafetyOutcome(Observation):
    mission_stopped: bool
    fleet_landed_disarmed: bool = False
