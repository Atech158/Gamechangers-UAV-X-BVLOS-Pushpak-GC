"""
GCS side of detection reporting. Holds reports and their image evidence, verifies integrity, and produces the receipts
that stop the reporting clock. A report counts only once its evidence has arrived and matches its hash.

All times are simulated seconds on one reference clock; there is no wall time in this file.
"""

from __future__ import annotations

import logging
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional

from uavx.competition import OFFICIAL_LIMITS
from uavx.reporting.evidence import verify_blob
from uavx.reporting_contract import (
    ClockSource, EvidenceReference, GcsAcknowledgement, GcsReceipt, ReportPacketCreated, ReportStatus, ReportTiming,
    SimStamp, TargetDetection, evaluate_report,
)

logger = logging.getLogger(__name__)


@dataclass(frozen=True)
class ReportPacket:
    """What travels to the GCS. The image goes separately and is checked against `evidence.sha256`."""
    created: ReportPacketCreated
    detection: TargetDetection
    evidence: EvidenceReference

    @property
    def packet_id(self) -> str:
        return self.created.packet_id


class GcsReportReceiver:
    def __init__(self, reference: ClockSource, evidence_dir: Optional[str | Path] = None, node_id: str = "GCS_0",
                 deadline_s: float = OFFICIAL_LIMITS.reporting_deadline_s,
                 event_sink: Optional[Callable[[str, Any], None]] = None):
        self.reference = reference
        self.node_id = node_id
        self.deadline_s = float(deadline_s)
        self.evidence_dir = Path(evidence_dir) if evidence_dir else None
        self._emit = event_sink or (lambda kind, event: None)
        self.reports: Dict[str, ReportPacket] = {}            # packet_id ->
        self.by_detection: Dict[str, str] = {}                # detection_id -> packet_id
        self.by_marker: Dict[int, str] = {}                   # marker_id -> first detection_id
        self.receipts: List[GcsReceipt] = []
        self.acks: Dict[str, GcsAcknowledgement] = {}
        self._verified: Dict[str, bool] = {}
        self._early_evidence: Dict[str, bytes] = {}           # evidence that overtook its report
        self.duplicate_reports = 0
        self.duplicate_evidence = 0
        self.duplicate_target_reports = 0                     # a new detection of a marker the GCS already has
        self.integrity_failures = 0
        self.unknown_evidence = 0

    def _stamp(self, now_s: float) -> SimStamp:
        return SimStamp(now_s, self.reference, self.node_id)

    def on_report(self, packet: ReportPacket, now_s: float) -> None:
        pid = packet.packet_id
        if pid in self.reports:
            self.duplicate_reports += 1
            return
        marker = packet.detection.marker_id
        if marker in self.by_marker and self.by_marker[marker] != packet.detection.detection_id:
            self.duplicate_target_reports += 1
        self.by_marker.setdefault(marker, packet.detection.detection_id)
        self.reports[pid] = packet
        self.by_detection[packet.detection.detection_id] = pid
        self._verified[pid] = False
        receipt = GcsReceipt(pid, packet.detection.detection_id, self._stamp(now_s), evidence_received=False)
        self.receipts.append(receipt)
        self._emit("GcsReceipt", receipt)
        early = self._early_evidence.pop(pid, None)
        if early is not None:
            self.on_evidence(pid, early, now_s)

    def on_evidence(self, packet_id: str, blob: Optional[bytes], now_s: float) -> bool:
        """True if the evidence is verified. False means the sender must resend it; nothing is credited."""
        packet = self.reports.get(packet_id)
        if packet is None:
            if blob is None:
                self.unknown_evidence += 1
            else:
                self._early_evidence[packet_id] = blob
            return False
        if self._verified.get(packet_id):
            self.duplicate_evidence += 1
            return True
        if not verify_blob(blob, packet.evidence.sha256):
            self.integrity_failures += 1
            logger.warning("[GCS] Evidence for %s failed its integrity check", packet_id)
            self._emit("EvidenceRejected", {"packet_id": packet_id, "received_at_s": now_s,
                                            "size_bytes": 0 if blob is None else len(blob)})
            return False
        self._verified[packet_id] = True
        if self.evidence_dir is not None:
            self.evidence_dir.mkdir(parents=True, exist_ok=True)
            (self.evidence_dir / f"{packet.detection.detection_id}.jpg").write_bytes(blob)
        receipt = GcsReceipt(packet_id, packet.detection.detection_id, self._stamp(now_s), evidence_received=True,
                             evidence_sha256=packet.evidence.sha256)
        self.receipts.append(receipt)
        self._emit("GcsReceipt", receipt)
        ack = GcsAcknowledgement(packet_id, packet.detection.detection_id, self._stamp(now_s))
        self.acks[packet_id] = ack
        self._emit("GcsAcknowledgement", ack)
        return True

    def is_confirmed(self, packet_id: str) -> bool:
        return self._verified.get(packet_id, False)

    def timing_for(self, packet: ReportPacket, now_s: Optional[float]) -> ReportTiming:
        now = None if now_s is None else self._stamp(now_s)
        return evaluate_report(packet.detection, self.receipts, packet.evidence, self.deadline_s, now, self.reference)

    def summary(self, all_packets: List[ReportPacket], now_s: Optional[float]) -> Dict[str, Any]:
        """
        Every report that was ever created, whether or not it arrived, so a lost report counts against compliance.
        `compliant` is None with no reports, since nothing was measured.
        """
        timings = [self.timing_for(p, now_s) for p in all_packets]
        counts = {status.value: sum(t.status == status for t in timings) for status in ReportStatus}
        latencies = [t.latency_s for t in timings if t.latency_s is not None]
        created = len(all_packets)
        return {
            "metric": "detection_to_gcs_receipt_with_verified_evidence",
            "clock": self.reference.value,
            "deadline_s": self.deadline_s,
            "reports_created": created,
            "status_counts": counts,
            "latency_max_s": round(max(latencies), 3) if latencies else None,
            "latency_mean_s": round(sum(latencies) / len(latencies), 3) if latencies else None,
            "compliant": None if created == 0 else counts[ReportStatus.WITHIN_DEADLINE.value] == created,
            "duplicate_reports": self.duplicate_reports,
            "duplicate_evidence": self.duplicate_evidence,
            "duplicate_target_reports": self.duplicate_target_reports,
            "integrity_failures": self.integrity_failures,
            "timings": [t.as_dict() for t in timings],
        }


def event_as_dict(event: Any) -> Dict[str, Any]:
    return asdict(event) if hasattr(event, "__dataclass_fields__") else dict(event)
