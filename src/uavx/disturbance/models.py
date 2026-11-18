"""
Disturbance Data Models and Error Codes for UAV-X Swarm.
Defines types, lifecycle states, request models, event records, and error codes
for the core disturbance-injection framework.
"""

from __future__ import annotations
import enum
import time
from dataclasses import dataclass, field, asdict
from typing import Dict, List, Optional, Any, Tuple


class DisturbanceType(str, enum.Enum):
    """Supported disturbance types."""
    UAV_FAILURE = "UAV_FAILURE"
    COMMS_OUTAGE = "COMMS_OUTAGE"
    PACKET_LOSS = "PACKET_LOSS"
    EMERGENCY_TASK = "EMERGENCY_TASK"


class DisturbanceLifecycleState(str, enum.Enum):
    """Lifecycle state machine for a disturbance event."""
    SCHEDULED = "SCHEDULED"
    ACTIVE = "ACTIVE"
    COMPLETED = "COMPLETED"
    CANCELLED = "CANCELLED"
    REJECTED = "REJECTED"
    FAILED = "FAILED"


class DisturbanceErrorCode(str, enum.Enum):
    """Standardized error codes for disturbance validation, application, and recovery."""
    ERR_NONE = "ERR_NONE"
    ERR_DIST_INVALID_TYPE = "ERR_DIST_INVALID_TYPE"
    ERR_DIST_INVALID_TARGET = "ERR_DIST_INVALID_TARGET"
    ERR_DIST_INVALID_PARAM = "ERR_DIST_INVALID_PARAM"
    ERR_DIST_GEOFENCE_VIOLATION = "ERR_DIST_GEOFENCE_VIOLATION"
    ERR_DIST_DUPLICATE_EVENT = "ERR_DIST_DUPLICATE_EVENT"
    ERR_DIST_APPLICATION_FAILED = "ERR_DIST_APPLICATION_FAILED"
    ERR_DIST_NODE_ALREADY_FAILED = "ERR_DIST_NODE_ALREADY_FAILED"
    ERR_DIST_LINK_NOT_FOUND = "ERR_DIST_LINK_NOT_FOUND"
    ERR_DIST_TIMED_OUT = "ERR_DIST_TIMED_OUT"
    ERR_DIST_PARSER_ERROR = "ERR_DIST_PARSER_ERROR"


@dataclass
class DisturbanceRequest:
    """
    Validated request to inject a disturbance either immediately or scheduled at a mission-relative time.
    """
    event_id: str
    disturbance_type: DisturbanceType
    target: str                                    # e.g., "UAV_3", "UAV_3-GCS_0", "E1"
    params: Dict[str, Any] = field(default_factory=dict)  # mode, duration_s, rate, x, y, priority, etc.
    scheduled_time_s: float = 0.0                  # Mission elapsed seconds (0.0 = immediate)
    raw_command: str = ""                          # Original CLI or script string


@dataclass
class DisturbanceEventRecord:
    """
    Authoritative record of a disturbance's lifecycle, application metrics, and recovery outcome.
    """
    event_id: str
    disturbance_type: str
    target: str
    requested_params: Dict[str, Any] = field(default_factory=dict)
    scheduled_time_s: float = 0.0
    applied_time_s: Optional[float] = None
    completed_time_s: Optional[float] = None
    lifecycle_state: str = DisturbanceLifecycleState.SCHEDULED.value
    status: str = "SCHEDULED"                      # "SCHEDULED", "ACTIVE", "SUCCESS", "FAILED", "REJECTED"
    error_code: str = DisturbanceErrorCode.ERR_NONE.value
    error_details: str = ""
    detection_time_s: Optional[float] = None       # When swarm detected failure (e.g. 3-ping heartbeat loss)
    recovery_time_s: Optional[float] = None        # When swarm executed recovery (e.g. task reallocation)
    previous_state: Dict[str, Any] = field(default_factory=dict)
    resulting_state: Dict[str, Any] = field(default_factory=dict)
    run_id: str = ""

    def to_dict(self) -> Dict[str, Any]:
        """Convert record to dictionary for JSON Lines serialization."""
        return asdict(self)
