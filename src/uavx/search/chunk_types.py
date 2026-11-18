"""
Chunk Types and Data Structures for Global Forest Coverage.
Defines states, metadata, leases, scan reports, and GCS validation models.
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field
from enum import Enum
from typing import Any, Dict, List, Optional, Tuple


class ChunkState(str, Enum):
    """
    Authoritative state lifecycle of a search chunk in the forest arena.
    """
    UNSCANNED = "UNSCANNED"
    RESERVED = "RESERVED"
    IN_PROGRESS = "IN_PROGRESS"
    PENDING_VALIDATION = "PENDING_VALIDATION"
    COMPLETED = "COMPLETED"
    RESCAN_REQUIRED = "RESCAN_REQUIRED"
    INTERRUPTED = "INTERRUPTED"


@dataclass
class ChunkMetadata:
    """
    Data model representing a discrete partition (chunk) of the global search area.
    """
    chunk_id: str
    x_min: float
    x_max: float
    y_min: float
    y_max: float
    center_x: float
    center_y: float
    state: ChunkState = ChunkState.UNSCANNED
    assigned_uav: Optional[str] = None
    lease_holder: Optional[str] = None
    lease_expires_at_s: Optional[float] = None
    progress_fraction: float = 0.0
    subcells_total: int = 100
    subcells_scanned: int = 0
    scan_quality: float = 1.0
    discovered_marker_ids: List[int] = field(default_factory=list)
    version: int = 1
    updated_at_s: float = field(default_factory=time.time)
    rescan_reason: Optional[str] = None

    @property
    def center(self) -> Tuple[float, float]:
        return (self.center_x, self.center_y)

    def is_lease_expired(self, now_s: Optional[float] = None) -> bool:
        """True if chunk has a lease that has expired."""
        curr_time = now_s if now_s is not None else time.time()
        if self.lease_expires_at_s is not None:
            return curr_time > self.lease_expires_at_s
        return False

    def is_available(self, now_s: Optional[float] = None) -> bool:


        """
        Check if chunk is available for a new lease.
        A chunk is available if UNSCANNED or RESCAN_REQUIRED, or if its lease has expired.
        """
        curr_time = now_s if now_s is not None else time.time()
        if self.state in (ChunkState.COMPLETED, ChunkState.PENDING_VALIDATION):
            return False
        if self.state in (ChunkState.UNSCANNED, ChunkState.RESCAN_REQUIRED, ChunkState.INTERRUPTED):
            return True
        if self.state in (ChunkState.RESERVED, ChunkState.IN_PROGRESS):
            if self.lease_expires_at_s is not None and curr_time > self.lease_expires_at_s:
                return True
        return False

    def is_lease_valid(self, uav_id: str, now_s: Optional[float] = None) -> bool:
        """True if the given UAV holds an unexpired lease."""
        curr_time = now_s if now_s is not None else time.time()
        if self.lease_holder == uav_id:
            if self.lease_expires_at_s is None or curr_time <= self.lease_expires_at_s:
                return True
        return False

    def contains(self, x: float, y: float) -> bool:
        """True if (x, y) coordinates fall within this chunk boundaries."""
        return (self.x_min <= x <= self.x_max) and (self.y_min <= y <= self.y_max)

    def to_dict(self) -> Dict[str, Any]:
        return {
            "chunk_id": self.chunk_id,
            "x_min": self.x_min,
            "x_max": self.x_max,
            "y_min": self.y_min,
            "y_max": self.y_max,
            "center_x": self.center_x,
            "center_y": self.center_y,
            "state": self.state.value,
            "assigned_uav": self.assigned_uav,
            "lease_holder": self.lease_holder,
            "lease_expires_at_s": self.lease_expires_at_s,
            "progress_fraction": self.progress_fraction,
            "subcells_total": self.subcells_total,
            "subcells_scanned": self.subcells_scanned,
            "scan_quality": self.scan_quality,
            "discovered_marker_ids": list(self.discovered_marker_ids),
            "version": self.version,
            "updated_at_s": self.updated_at_s,
            "rescan_reason": self.rescan_reason,
        }

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> ChunkMetadata:
        return cls(
            chunk_id=data["chunk_id"],
            x_min=data["x_min"],
            x_max=data["x_max"],
            y_min=data["y_min"],
            y_max=data["y_max"],
            center_x=data["center_x"],
            center_y=data["center_y"],
            state=ChunkState(data["state"]),
            assigned_uav=data.get("assigned_uav"),
            lease_holder=data.get("lease_holder"),
            lease_expires_at_s=data.get("lease_expires_at_s"),
            progress_fraction=data.get("progress_fraction", 0.0),
            subcells_total=data.get("subcells_total", 100),
            subcells_scanned=data.get("subcells_scanned", 0),
            scan_quality=data.get("scan_quality", 1.0),
            discovered_marker_ids=list(data.get("discovered_marker_ids", [])),
            version=data.get("version", 1),
            updated_at_s=data.get("updated_at_s", 0.0),
            rescan_reason=data.get("rescan_reason"),
        )


@dataclass
class ScanReport:
    """
    Report generated by a surveyor upon completion or interruption of local chunk scan.
    Submitted to GCS for authoritative validation.
    """
    chunk_id: str
    uav_id: str
    usable_coverage_estimate: float  # 0.0 - 1.0
    image_quality_summary: float     # 0.0 - 1.0
    unresolved_scan_gaps: int
    detected_markers: List[int]
    marker_positions: Dict[int, Tuple[float, float, float]] = field(default_factory=dict)
    candidate_status: Dict[str, Any] = field(default_factory=dict)
    completion_timestamp: float = field(default_factory=time.time)
    report_version: int = 1

    def to_dict(self) -> Dict[str, Any]:
        return {
            "chunk_id": self.chunk_id,
            "uav_id": self.uav_id,
            "usable_coverage_estimate": self.usable_coverage_estimate,
            "image_quality_summary": self.image_quality_summary,
            "unresolved_scan_gaps": self.unresolved_scan_gaps,
            "detected_markers": self.detected_markers,
            "marker_positions": {str(k): list(v) for k, v in self.marker_positions.items()},
            "candidate_status": self.candidate_status,
            "completion_timestamp": self.completion_timestamp,
            "report_version": self.report_version,
        }

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> ScanReport:
        marker_pos = {
            int(k): (float(v[0]), float(v[1]), float(v[2]))
            for k, v in data.get("marker_positions", {}).items()
        }
        return cls(
            chunk_id=data["chunk_id"],
            uav_id=data["uav_id"],
            usable_coverage_estimate=data["usable_coverage_estimate"],
            image_quality_summary=data["image_quality_summary"],
            unresolved_scan_gaps=data["unresolved_scan_gaps"],
            detected_markers=data["detected_markers"],
            marker_positions=marker_pos,
            candidate_status=data.get("candidate_status", {}),
            completion_timestamp=data.get("completion_timestamp", time.time()),
            report_version=data.get("report_version", 1),
        )


@dataclass
class ValidationResult:
    """
    GCS-authoritative validation response broadcast to the swarm.
    """
    chunk_id: str
    approved: bool
    resulting_state: ChunkState
    reason: str
    validation_timestamp: float = field(default_factory=time.time)
    version: int = 1
    discovered_markers: List[int] = field(default_factory=list)

    def to_dict(self) -> Dict[str, Any]:
        return {
            "chunk_id": self.chunk_id,
            "approved": self.approved,
            "resulting_state": self.resulting_state.value,
            "reason": self.reason,
            "validation_timestamp": self.validation_timestamp,
            "version": self.version,
            "discovered_markers": self.discovered_markers,
        }
