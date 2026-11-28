"""
Joins the camera pipeline, evidence store, target registry, report link and GCS receiver, one tick at a time. It runs only
when a mission enables it. It sends the vehicle no commands except pointing the camera, which is done by the caller.
"""

from __future__ import annotations

import json
import logging
import math
import time
from dataclasses import asdict
from pathlib import Path
from typing import Any, Callable, Dict, Iterable, Optional, Tuple

from uavx.competition import OFFICIAL_LIMITS
from uavx.perception.aruco_detector import ArUcoDetector
from uavx.perception.camera_pipeline import CAMERA_HFOV_RAD, POSE_MAX_AGE_S, CameraPipeline, PoseHistory, PoseSample, RawCameraFrame, SimClockTracker, project_pixel_to_ground
from uavx.perception.candidates import CandidateTracker
from uavx.perception.objects import FrameRef, ObjectDetectionWorker, with_ground
from uavx.planner.target_registry import CoverageGrid, ReportingState, TargetRegistry, footprint_half_extents
from uavx.relay.relay_manager import RelayManager
from uavx.reporting.evidence import EvidenceStore
from uavx.reporting.gcs_receiver import GcsReportReceiver, ReportPacket
from uavx.reporting.link import Position, ReportLink, ReportLinkConfig
from uavx.reporting_contract import ClockSource, ReportPacketCreated, ReportStatus, SimStamp, TargetDetection

logger = logging.getLogger(__name__)


class DetectionReportingService:
    def __init__(self, relay: RelayManager, positions: Callable[[], Dict[str, Position]], gcs_position: Position,
                 output_dir: str | Path, search_extent: Tuple[float, float, float, float],
                 link_config: Optional[ReportLinkConfig] = None, hfov_rad: float = CAMERA_HFOV_RAD,
                 deadline_s: float = OFFICIAL_LIMITS.reporting_deadline_s, detector: Optional[Any] = None,
                 confirm_frames: int = 2, message_filter: Optional[Callable] = None, coverage_cell_m: float = 25.0,
                 known_reported_marker_ids: Iterable[int] = (), object_worker: Optional[ObjectDetectionWorker] = None,
                 verify_max_alt_m: Optional[float] = None, pose_max_age_s: float = POSE_MAX_AGE_S):
        self.candidates = CandidateTracker() if object_worker is not None or verify_max_alt_m is not None else None
        self.object_worker, self.object_errors, self.object_counts = object_worker, 0, {}
        self.reference = ClockSource.WORLD_SIM
        self.output_dir = Path(output_dir)
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self._events = open(self.output_dir / "reporting_events.jsonl", "a", encoding="utf-8")
        self.hfov_rad = hfov_rad
        self.clock = SimClockTracker()
        self.poses = PoseHistory()
        self.registry = TargetRegistry()
        self.coverage = CoverageGrid(search_extent, coverage_cell_m)
        self.detector = detector or ArUcoDetector(hfov_deg=math.degrees(hfov_rad), tuned_for_small_markers=True,
                                                  candidate_verification_enabled=False)
        self.pipeline = CameraPipeline(self.detector, self.poses, self.clock, hfov_rad, confirm_frames,
                                       on_sighting=self._on_sighting,
                                       known_reported_marker_ids=known_reported_marker_ids,
                                       verify_max_alt_m=verify_max_alt_m, on_candidate=self._on_marker_candidate,
                                       pose_max_age_s=pose_max_age_s)
        self.evidence = EvidenceStore(self.output_dir / "evidence_uav")
        self.gcs = GcsReportReceiver(self.reference, self.output_dir / "evidence_gcs", relay.gcs_id, deadline_s,
                                     event_sink=self._log_event)
        self.link = ReportLink(relay, self.gcs, positions, gcs_position, link_config, self.reference, self._log_event,
                               message_filter=message_filter)
        self.first_frame_wall_s: Optional[float] = None

    # ------------------------------------------------------------------ logging
    def _log_event(self, kind: str, event: Any) -> None:
        record = {"event": kind, "wall_unix_s": round(time.time(), 3)}
        record.update(asdict(event) if hasattr(event, "__dataclass_fields__") else dict(event))
        self._events.write(json.dumps(record, default=str) + "\n")
        self._events.flush()

    def _on_sighting(self, marker_id: int, uav_id: str, position: Tuple[float, float], stamp_s: float, steady: bool) -> None:
        self.registry.observe(marker_id, uav_id, position, stamp_s, steady)

    # ------------------------------------------------------------------ inputs
    def update_pose(self, uav_id: str, sample: PoseSample) -> None:
        self.poses.add(uav_id, sample)
        self.clock.observe_autopilot(uav_id, sample.autopilot_s)

    def process_frame(self, frame: RawCameraFrame) -> None:
        result = self.pipeline.process(frame)
        if result.observation is None:
            return
        for detection in result.detections:
            self._handle_detection(detection, result.frame_bgr, frame)
        pose = result.footprint_pose
        self._submit_objects(result, frame, pose)
        if pose is not None and pose.z > 1.0:
            half_w, half_h = footprint_half_extents(pose.z, self.hfov_rad, frame.width, frame.height)
            self.coverage.mark_footprint(pose.x, pose.y, half_w, half_h, frame.stamp_s)

    def _on_marker_candidate(self, marker_id: int, uav_id: str, position: Tuple[float, float], stamp_s: float) -> None:
        if self.candidates is not None:
            c = self.candidates.add(position, stamp_s, uav_id, marker_id=marker_id)
            if c is not None and c.observations == 1:
                self._log_event("CandidateFound", c.as_dict())

    def _submit_objects(self, result: Any, frame: RawCameraFrame, pose: Optional[PoseSample]) -> None:
        """Hands the frame to the worker and returns. Marker reporting above is already done and never waits for it."""
        if self.object_worker is None:
            return
        try:
            self.object_worker.submit(result.frame_bgr, FrameRef(
                result.observation.observation_id, frame.uav_id, frame.seq, frame.stamp_s, frame.width, frame.height, pose))
        except Exception:  # noqa: BLE001
            self.object_errors += 1

    def _drain_objects(self) -> None:
        if self.object_worker is None:
            return
        try:
            for r in self.object_worker.drain():
                r = with_ground(r, lambda u, v, w, h, p: project_pixel_to_ground(u, v, w, h, p, self.hfov_rad))
                for b in r.boxes:
                    self.object_counts[b.class_name] = self.object_counts.get(b.class_name, 0) + 1
                    c = self.candidates.add(b.ground_enu, r.frame.stamp_s, r.frame.uav_id, b.class_name, b.confidence)
                    if c is not None and c.observations == 1:
                        self._log_event("CandidateFound", c.as_dict())
                self._log_event("ObjectDetection", r.event())
        except Exception:  # noqa: BLE001
            self.object_errors += 1

    def _handle_detection(self, detection: TargetDetection, image: Any, frame: RawCameraFrame) -> None:
        self._log_event("TargetDetection", detection)
        if self.candidates is not None:
            c = self.candidates.verify(detection.estimated_enu, detection.detection_id)
            if c is not None:
                self._log_event("CandidateVerified", c.as_dict())
        target, is_new = self.registry.add_detection(detection.marker_id, detection.detection_id, detection.uav_id,
                                                     detection.detected_at.seconds, detection.estimated_enu,
                                                     detection.confidence, self.coverage,
                                                     bool(detection.details.get("position_steady", True)))
        if not is_new:
            return
        logger.warning("[Reporting] Marker %d detected by %s at (%.1f, %.1f), confidence %.2f, sim t=%.2fs%s",
                       detection.marker_id, detection.uav_id, detection.estimated_enu[0], detection.estimated_enu[1],
                       detection.confidence, detection.detected_at.seconds,
                       " (area already surveyed: it appeared later)" if target.area_previously_surveyed else "")
        reference, blob = self.evidence.save(detection.detection_id, detection.observation_id, image,
                                             {"uav_id": detection.uav_id, "marker_id": detection.marker_id,
                                              "frame_seq": frame.seq, "frame_stamp_s": frame.stamp_s,
                                              "topic": frame.topic, "estimated_enu": list(detection.estimated_enu),
                                              "confidence": detection.confidence, "details": detection.details})
        self._log_event("EvidenceReference", reference)
        now = max(self.clock.now() or detection.detected_at.seconds, detection.detected_at.seconds)
        created = ReportPacketCreated(f"RPT_{detection.detection_id}", detection.detection_id, reference.evidence_id,
                                      SimStamp(now, self.reference, detection.uav_id), detection.uav_id)
        self.link.submit(ReportPacket(created, detection, reference), blob, now)
        self.registry.update_reporting_state(detection.marker_id, ReportingState.REPORT_SENT)

    # ------------------------------------------------------------------ one tick
    def tick(self) -> None:
        self._drain_objects()
        now = self.clock.now()
        if now is None:
            return
        self.link.tick(now)
        for packet in self.link.all_packets:
            marker = packet.detection.marker_id
            if self.gcs.is_confirmed(packet.packet_id):
                timing = self.gcs.timing_for(packet, now)
                state = ReportingState.GCS_CONFIRMED if timing.status == ReportStatus.WITHIN_DEADLINE else ReportingState.LATE
                self.registry.update_reporting_state(marker, state)
            elif packet.packet_id in self.gcs.reports:
                self.registry.update_reporting_state(marker, ReportingState.GCS_PARTIAL)

    def summary(self) -> Dict[str, Any]:
        now = self.clock.now()
        return {
            "detection_to_gcs": self.gcs.summary(self.link.all_packets, now),
            "camera": self.pipeline.stats(),
            "link": self.link.stats(),
            "targets": self.registry.summary(),
            "coverage": self.coverage.summary(now),
            "clock_now_s": now,
            **({} if self.candidates is None else {"candidates": self.candidates.summary()}),
            **({} if self.object_worker is None else {"objects": {
                **self.object_worker.summary(), "boxes_by_class": dict(self.object_counts), "errors": self.object_errors}}),
        }

    def close(self) -> None:
        try:
            (self.output_dir / "reporting_summary.json").write_text(json.dumps(self.summary(), indent=2, default=str) + "\n")
        finally:
            if self.object_worker is not None:
                self.object_worker.shutdown()
            self._events.close()
