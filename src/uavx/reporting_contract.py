"""
Detection-to-GCS reporting: event schemas and timing rules (Phase 2D-FIX). Producers: uavx.perception.camera_pipeline
and uavx.reporting (Phase 2E).

The 10 s requirement runs from target detection to the GCS holding the report AND its evidence image. So:
  * no receipt means PENDING, never compliant, whatever the local detection latency was;
  * every time in a timeline must be on one declared clock, because comparing clocks gives meaningless durations;
  * wall time is rejected: the simulation may run slower or faster than real time.

Clock facts, measured live in Phase 2E (phase_reports/phase_2E, sections 4 and 7). All clocks advance at the simulation rate.
Between vehicles, image stamps share the world clock (within one frame) and time_boot_ms agrees within about 0.02 s, even for a
late-spawned drone. GPS_RAW_INT.time_usec was about 31 s off on a late-spawned drone, and SYSTEM_TIME about 3 s between drones
launched together. The reference is therefore the world clock, not GPS time as Phase 2D-FIX proposed.

These schemas deliberately have no field for a site's position or appearance time from the simulator.
Those are ground truth (UAVSim manual section 8), and an autonomous stack must not receive them.
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field
from enum import Enum
from typing import Any, Dict, List, Optional, Tuple

from uavx.competition import OFFICIAL_LIMITS


class ClockSource(str, Enum):
    GPS_TIME = "GPS_TIME"                  # GPS_RAW_INT.time_usec: not comparable between vehicles (see above)
    AUTOPILOT_BOOT = "AUTOPILOT_BOOT"      # time_boot_ms: valid only within one vehicle's own timeline
    CAMERA_STAMP = "CAMERA_STAMP"          # image header stamp: must be mapped to the reference before use
    WORLD_SIM = "WORLD_SIM"                # the simulation's world clock, as carried by every drone's image stamps


REFERENCE_CLOCK = ClockSource.WORLD_SIM


@dataclass(frozen=True)
class SimStamp:
    seconds: float
    clock: ClockSource
    node_id: str               # the node whose clock produced this stamp


@dataclass(frozen=True)
class CameraObservation:
    observation_id: str
    uav_id: str
    camera_topic: str
    observed_at: SimStamp      # the image header stamp, which is on the reference clock
    image_sha256: str
    frame_seq: Optional[int] = None


@dataclass(frozen=True)
class TargetDetection:
    detection_id: str
    observation_id: str
    uav_id: str
    marker_id: int             # ArUco 4x4_50 id read from the image
    detected_at: SimStamp      # when the detector decided; this starts the reporting clock
    estimated_enu: Tuple[float, float]   # the vehicle's own estimate, from its image and telemetry
    confidence: float
    details: Dict[str, Any] = field(default_factory=dict)   # the frame, pixel and pose behind the estimate, for audit


@dataclass(frozen=True)
class EvidenceReference:
    evidence_id: str
    detection_id: str
    observation_id: str
    sha256: str
    uri: str
    size_bytes: int


@dataclass(frozen=True)
class ReportPacketCreated:
    packet_id: str
    detection_id: str
    evidence_id: Optional[str]     # None if the evidence travels separately; it must still arrive in time
    created_at: SimStamp
    source_uav: str


@dataclass(frozen=True)
class PacketHop:
    packet_id: str
    from_node: str
    to_node: str
    forwarded_at: SimStamp
    range_m: float


@dataclass(frozen=True)
class GcsReceipt:
    packet_id: str
    detection_id: str
    received_at: SimStamp
    evidence_received: bool
    evidence_sha256: Optional[str] = None


@dataclass(frozen=True)
class GcsAcknowledgement:
    packet_id: str
    detection_id: str
    acked_at: SimStamp
    received_by_uav_at: Optional[SimStamp] = None   # a late ACK does not make the report late; it is logged


class ReportStatus(str, Enum):
    WITHIN_DEADLINE = "WITHIN_DEADLINE"
    LATE = "LATE"
    PENDING = "PENDING"               # no qualifying GCS receipt yet: not a compliance claim
    EVIDENCE_MISSING = "EVIDENCE_MISSING"
    INVALID_TIMELINE = "INVALID_TIMELINE"


@dataclass
class ReportTiming:
    detection_id: str
    status: ReportStatus
    latency_s: Optional[float] = None    # detection to the first receipt that had verified evidence
    deadline_s: float = 0.0
    problems: List[str] = field(default_factory=list)

    def as_dict(self) -> Dict[str, Any]:
        out = asdict(self)
        out["status"] = self.status.value
        return out


def _clock_problems(stamps: List[Tuple[str, SimStamp]], reference: ClockSource) -> List[str]:
    problems = []
    for label, stamp in stamps:
        if stamp.clock != reference:
            problems.append(f"{label} is on {stamp.clock.value}, not the reference {reference.value}")
        if not math.isfinite(stamp.seconds):
            problems.append(f"{label} is not a finite time")
    return problems


def evaluate_report(detection: TargetDetection, receipts: List[GcsReceipt], evidence: Optional[EvidenceReference],
                    deadline_s: float = OFFICIAL_LIMITS.reporting_deadline_s,
                    now: Optional[SimStamp] = None, reference: Optional[ClockSource] = None) -> ReportTiming:
    """
    Latency runs from detected_at to the earliest receipt carrying verified evidence. `now` lets a report still
    without a receipt become LATE once the deadline has passed. Receipts for other detections are ignored.
    """
    result = ReportTiming(detection.detection_id, ReportStatus.PENDING, deadline_s=deadline_s)
    own = [r for r in receipts if r.detection_id == detection.detection_id]
    stamps = [("detected_at", detection.detected_at)] + [(f"received_at[{r.packet_id}]", r.received_at) for r in own]
    if now is not None:
        stamps.append(("now", now))
    result.problems = _clock_problems(stamps, reference or REFERENCE_CLOCK)
    if evidence is not None and evidence.detection_id != detection.detection_id:
        result.problems.append(f"evidence {evidence.evidence_id} belongs to detection {evidence.detection_id}")
    for r in own:
        if r.received_at.seconds < detection.detected_at.seconds:
            result.problems.append(f"receipt {r.packet_id} predates its detection")
    if result.problems:
        result.status = ReportStatus.INVALID_TIMELINE
        return result

    t0 = detection.detected_at.seconds
    expected = evidence.sha256 if evidence is not None else None
    qualifying = [r for r in own if r.evidence_received and expected is not None and r.evidence_sha256 == expected]
    if qualifying:
        first = min(r.received_at.seconds for r in qualifying)
        result.latency_s = first - t0
        result.status = ReportStatus.WITHIN_DEADLINE if result.latency_s <= deadline_s else ReportStatus.LATE
    elif now is not None and now.seconds - t0 > deadline_s:
        result.status = ReportStatus.LATE
    elif own:
        result.status = ReportStatus.EVIDENCE_MISSING
    return result
