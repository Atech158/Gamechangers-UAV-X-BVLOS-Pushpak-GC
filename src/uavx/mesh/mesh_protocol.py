"""
Compact Mesh Protocol Data Structures for Swarm & GCS Communication.
Enforces bandwidth efficiency over the 100m multi-hop mesh.
"""

from __future__ import annotations

import enum
import json
import time
from dataclasses import asdict, dataclass, field
from typing import Any, Dict, List, Optional, Tuple


class MessageType(enum.Enum):
    HEARTBEAT = "HEARTBEAT"
    TELEMETRY = "TELEMETRY"
    CHUNK_LEASE_REQUEST = "CHUNK_LEASE_REQUEST"
    CHUNK_LEASE_GRANT = "CHUNK_LEASE_GRANT"
    CHUNK_PROGRESS = "CHUNK_PROGRESS"
    CHUNK_COMPLETION_REPORT = "CHUNK_COMPLETION_REPORT"
    GCS_VALIDATION_RESULT = "GCS_VALIDATION_RESULT"
    MARKER_CONFIRMED = "MARKER_CONFIRMED"
    ROLE_ASSIGNMENT = "ROLE_ASSIGNMENT"
    NETWORK_RECOVERY_ALERT = "NETWORK_RECOVERY_ALERT"
    STATE_SYNC_REQUEST = "STATE_SYNC_REQUEST"
    STATE_SYNC_RESPONSE = "STATE_SYNC_RESPONSE"
    DTN_ACK = "DTN_ACK"


@dataclass
class MeshMessage:
    """
    Standard envelope for all inter-UAV and UAV-GCS logical mesh traffic.
    """
    msg_id: str
    msg_type: MessageType
    source_id: str
    destination_id: str  # specific node_id or "BROADCAST" or "GCS"
    payload: Dict[str, Any] = field(default_factory=dict)
    timestamp_s: float = field(default_factory=time.time)
    ttl_hops: int = 10
    hop_count: int = 0
    route_trace: List[str] = field(default_factory=list)
    requires_ack: bool = False

    def to_json(self) -> str:
        d = asdict(self)
        d["msg_type"] = self.msg_type.value
        return json.dumps(d)

    @classmethod
    def from_json(cls, json_str: str) -> MeshMessage:
        data = json.loads(json_str)
        data["msg_type"] = MessageType(data["msg_type"])
        return cls(**data)


@dataclass
class TelemetryPayload:
    uav_id: str
    pos_x: float
    pos_y: float
    pos_z: float
    heading_deg: float
    speed_mps: float
    battery_pct: float
    role: str
    active_chunk_id: Optional[str] = None
    isolation_time_s: float = 0.0

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


@dataclass
class ChunkProgressPayload:
    chunk_id: str
    uav_id: str
    coverage_ratio: float
    unresolved_gaps: int
    confirmed_markers: List[int]
    timestamp_s: float

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


@dataclass
class MarkerConfirmedPayload:
    marker_id: int
    pos_x: float
    pos_y: float
    pos_z: float
    discovered_by: str
    timestamp_s: float

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)
