"""
Joins the camera pipeline, evidence store, target registry, report link and GCS receiver, one tick at a time. It runs only
when a mission enables it. It sends the vehicle no commands except pointing the camera, which is done by the caller.
"""

from __future__ import annotations

import json
import logging
import math
import time
from collections import deque
from dataclasses import asdict
from pathlib import Path
from typing import Any, Callable, Deque, Dict, Iterable, Optional, Tuple

from uavx.competition import OFFICIAL_LIMITS
from uavx.perception.aruco_detector import ArUcoDetector
from uavx.perception.camera_pipeline import CAMERA_HFOV_RAD, POSE_MAX_AGE_S, CameraPipeline, PoseHistory, PoseSample, RawCameraFrame, SimClockTracker, project_pixel_to_ground
from uavx.perception.candidates import CandidateTracker, object_marker_id
from uavx.perception.objects import FrameRef, ObjectDetectionWorker, with_ground
from uavx.planner.target_registry import CoverageGrid, ReportingState, TargetRegistry, footprint_half_extents
from uavx.relay.relay_manager import RelayManager
from uavx.reporting.evidence import EvidenceStore
from uavx.reporting.gcs_receiver import GcsReportReceiver, ReportPacket
from uavx.reporting.link import Position, ReportLink, ReportLinkConfig
from uavx.reporting_contract import ClockSource, ReportPacketCreated, ReportStatus, SimStamp, TargetDetection

logger = logging.getLogger(__name__)


class DetectionReportingService:
    # Bounded cache of recently-submitted object frames, keyed by observation_id, so the confirming frame's image
    # is still available when a candidate crosses the object-report threshold (which happens on a later tick,
    # after the worker's async round trip). Only populated when object_report_enabled is True.
    _OBJECT_FRAME_CACHE_MAX = 64

    def __init__(self, relay: RelayManager, positions: Callable[[], Dict[str, Position]], gcs_position: Position,
                 output_dir: str | Path, search_extent: Tuple[float, float, float, float],
                 link_config: Optional[ReportLinkConfig] = None, hfov_rad: float = CAMERA_HFOV_RAD,
                 deadline_s: float = OFFICIAL_LIMITS.reporting_deadline_s, detector: Optional[Any] = None,
                 confirm_frames: int = 2, message_filter: Optional[Callable] = None, coverage_cell_m: float = 25.0,
                 known_reported_marker_ids: Iterable[int] = (), object_worker: Optional[ObjectDetectionWorker] = None,
                 verify_max_alt_m: Optional[float] = None, pose_max_age_s: float = POSE_MAX_AGE_S,
                 object_report_enabled: bool = False, object_report_min_observations: int = 3,
                 object_report_min_class_share: float = 0.6, object_report_min_mean_confidence: float = 0.3):
        self.candidates = CandidateTracker() if object_worker is not None or verify_max_alt_m is not None else None
        self.object_worker, self.object_errors, self.object_counts = object_worker, 0, {}
        # P1.5-1UAV-DETECTOR-05 fix: object classes verify and report independent of any ArUco marker. Default
        # OFF: with this False, nothing below in this class ever runs, so existing behaviour is unchanged byte
        # for byte. ON (config/p1_5_detector_search_v2.yaml): class-confidence + multi-frame consistency is the
        # verification basis, not altitude -- verify_max_alt_m only ever gated ArUco markers.
        self.object_report_enabled = bool(object_report_enabled)
        self.object_report_min_observations = max(1, int(object_report_min_observations))
        self.object_report_min_class_share = float(object_report_min_class_share)
        self.object_report_min_mean_confidence = float(object_report_min_mean_confidence)
        self._object_reported_candidates: set[str] = set()
        self._object_frame_cache: Dict[str, Any] = {}
        self._object_frame_order: Deque[str] = deque()
        self.reference = ClockSource.WORLD_SIM
        self.output_dir = Path(output_dir)
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self._events = open(self.output_dir / "reporting_events.jsonl", "a", encoding="utf-8")
        self._official = open(self.output_dir / "uavsim_logging.jsonl", "a", encoding="utf-8")
        self._official_started = False
        self._official_claims: Dict[str, Dict[str, Any]] = {}
        self._official_routes: Dict[str, list[str]] = {}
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
        if kind == "PacketHop":
            stamp = event["forwarded_at"].seconds
            self._official_start(stamp)
            sender, receiver = event["from_node"], event["to_node"]
            self._official_write({"kind": "comms", "sim_time": stamp,
                                  "vehicle": receiver if sender == self.link.relay.gcs_id else sender,
                                  "from": sender, "to": receiver, "type": event["kind"],
                                  "summary": f"Packet {event['packet_id']} forwarded"})
            if event["kind"] == "REPORT":
                route = self._official_routes.setdefault(event["packet_id"], [])
                if not route or route[-1] != sender:
                    route.append(sender)
                if receiver != self.link.relay.gcs_id:
                    route.append(receiver)
        elif kind == "GcsReceipt" and not event.evidence_received:
            self._official_flush_claim(event.packet_id)

    def _official_write(self, record: Dict[str, Any]) -> None:
        stamp = record.get("sim_time")
        if isinstance(stamp, bool) or not isinstance(stamp, (int, float)) or not math.isfinite(stamp):
            raise ValueError("a finite simulation time is required")
        self._official.write(json.dumps(record, allow_nan=False) + "\n")
        self._official.flush()

    def _official_start(self, stamp: float) -> None:
        if not self._official_started:
            self._official_write({"kind": "mission", "sim_time": stamp, "event": "start",
                                  "note": "Reporting started; first camera timestamp"})
            self._official_start_stamp = stamp
            self._official_started = True

    def _official_claim(self, detection: TargetDetection, reference: Any, packet_id: str) -> None:
        self._official_start(detection.detected_at.seconds)
        self._official_claims[packet_id] = {"kind": "report", "sim_time": detection.detected_at.seconds,
            "vehicle": detection.uav_id, "marker_id": detection.marker_id, "image": reference.uri}

    def _official_flush_claim(self, packet_id: str) -> None:
        claim = self._official_claims.pop(packet_id, None)
        if claim is not None:
            route = self._official_routes.pop(packet_id, [])
            if len(route) > 1:
                claim["vehicles"] = route
            self._official_write(claim)

    def _on_sighting(self, marker_id: int, uav_id: str, position: Tuple[float, float], stamp_s: float, steady: bool) -> None:
        self.registry.observe(marker_id, uav_id, position, stamp_s, steady)

    # ------------------------------------------------------------------ inputs
    def update_pose(self, uav_id: str, sample: PoseSample) -> None:
        self.poses.add(uav_id, sample)
        self.clock.observe_autopilot(uav_id, sample.autopilot_s)

    def process_frame(self, frame: RawCameraFrame) -> None:
        self._official_start(frame.stamp_s)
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
            submitted = self.object_worker.submit(result.frame_bgr, FrameRef(
                result.observation.observation_id, frame.uav_id, frame.seq, frame.stamp_s, frame.width, frame.height, pose))
            if submitted is not False and getattr(self, "object_report_enabled", False):
                self._cache_object_frame(result.observation.observation_id, result.frame_bgr)
        except Exception:  # noqa: BLE001
            self.object_errors += 1

    def _cache_object_frame(self, observation_id: str, frame_bgr: Any) -> None:
        if frame_bgr is None:
            return
        self._object_frame_cache[observation_id] = frame_bgr.copy()
        self._object_frame_order.append(observation_id)
        while len(self._object_frame_order) > self._OBJECT_FRAME_CACHE_MAX:
            self._object_frame_cache.pop(self._object_frame_order.popleft(), None)

    def _drain_objects(self) -> None:
        if self.object_worker is None:
            return
        try:
            if getattr(self, "object_report_enabled", False):
                self.candidates.merge_same_class()
            for r in self.object_worker.drain():
                r = with_ground(r, lambda u, v, w, h, p: project_pixel_to_ground(u, v, w, h, p, self.hfov_rad))
                for b in r.boxes:
                    self.object_counts[b.class_name] = self.object_counts.get(b.class_name, 0) + 1
                    c = self.candidates.add(b.ground_enu, r.frame.stamp_s, r.frame.uav_id, b.class_name, b.confidence)
                    if c is not None and c.observations == 1:
                        self._log_event("CandidateFound", c.as_dict())
                    if c is not None:
                        self._consider_object_report(c, r.frame.uav_id, r.frame.frame_seq, r.frame.stamp_s,
                                                     r.frame.camera_topic, r.frame.observation_id)
                self._log_event("ObjectDetection", r.event())
        except Exception:  # noqa: BLE001
            self.object_errors += 1

    def _consider_object_report(self, candidate: Any, uav_id: str, frame_seq: int, stamp_s: float,
                                topic: Optional[str], observation_id: str) -> None:
        """Object-class verification and reporting, independent of any ArUco marker (P1.5-1UAV-DETECTOR-05)."""
        if not getattr(self, "object_report_enabled", False) or candidate.candidate_id in self._object_reported_candidates:
            return
        ready = self.candidates.object_verification_ready(
            candidate, getattr(self, "object_report_min_observations", 3),
            getattr(self, "object_report_min_class_share", 0.6),
            getattr(self, "object_report_min_mean_confidence", 0.3))
        if ready is None:
            return
        image = self._object_frame_cache.pop(observation_id, None)
        if image is None:
            return  # the confirming frame's buffer aged out of the cache; retried on the next qualifying frame
        class_name, mean_confidence = ready
        marker_id = object_marker_id(candidate.candidate_id)
        detection_id = f"DET_OBJ_{candidate.candidate_id}_{uav_id}_{frame_seq:07d}"
        detection = TargetDetection(
            detection_id=detection_id, observation_id=observation_id, uav_id=uav_id, marker_id=marker_id,
            detected_at=SimStamp(stamp_s, self.reference, uav_id), estimated_enu=candidate.enu,
            confidence=mean_confidence,
            details={"object_class": class_name, "candidate_id": candidate.candidate_id, "topic": topic,
                     "frame_seq": frame_seq, "source": "OBJECT_DETECTOR",
                     "observations": candidate.class_obs.get(class_name, 0)})
        if candidate.state != "VERIFIED":
            self.candidates.verify_object(candidate, detection_id)
            self._log_event("CandidateVerified", candidate.as_dict())
        self._object_reported_candidates.add(candidate.candidate_id)
        self._handle_object_detection(detection, image)

    def _handle_detection(self, detection: TargetDetection, image: Any, frame: RawCameraFrame) -> None:
        self._log_event("TargetDetection", detection)
        c = None
        if self.candidates is not None:
            c = self.candidates.verify(detection.estimated_enu, detection.detection_id, marker_id=detection.marker_id)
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
        self._official_claim(detection, reference, created.packet_id)
        self.link.submit(ReportPacket(created, detection, reference), blob, now)
        self.registry.update_reporting_state(detection.marker_id, ReportingState.REPORT_SENT)
        if c is not None and self.object_report_enabled:
            self._cache_object_frame(detection.observation_id, image)
            self._consider_object_report(c, detection.uav_id, frame.seq, detection.detected_at.seconds,
                                         frame.topic, detection.observation_id)

    def _handle_object_detection(self, detection: TargetDetection, image: Any) -> None:
        """Object-only verification path (P1.5-1UAV-DETECTOR-05): the SAME report pipeline as `_handle_detection`,
        keyed by a synthetic negative marker_id so it never collides with a real ArUco detection. Called at most
        once per candidate: `candidates.verify_object` already flipped its state to VERIFIED, and `registry.
        add_detection` is itself idempotent per marker_id as a second safety net."""
        self._log_event("TargetDetection", detection)
        target, is_new = self.registry.add_detection(detection.marker_id, detection.detection_id, detection.uav_id,
                                                     detection.detected_at.seconds, detection.estimated_enu,
                                                     detection.confidence, self.coverage,
                                                     bool(detection.details.get("position_steady", True)))
        if not is_new:
            return
        logger.warning("[Reporting] Object %s (class %s) verified by %s at (%.1f, %.1f), confidence %.2f, sim t=%.2fs%s",
                       detection.details.get("candidate_id"), detection.details.get("object_class"), detection.uav_id,
                       detection.estimated_enu[0], detection.estimated_enu[1], detection.confidence,
                       detection.detected_at.seconds,
                       " (area already surveyed: it appeared later)" if target.area_previously_surveyed else "")
        reference, blob = self.evidence.save(detection.detection_id, detection.observation_id, image,
                                             {"uav_id": detection.uav_id, "object_class": detection.details.get("object_class"),
                                              "candidate_id": detection.details.get("candidate_id"),
                                              "frame_seq": detection.details.get("frame_seq"),
                                              "frame_stamp_s": detection.detected_at.seconds,
                                              "topic": detection.details.get("topic"),
                                              "estimated_enu": list(detection.estimated_enu),
                                              "confidence": detection.confidence, "details": detection.details})
        self._log_event("EvidenceReference", reference)
        now = max(self.clock.now() or detection.detected_at.seconds, detection.detected_at.seconds)
        created = ReportPacketCreated(f"RPT_{detection.detection_id}", detection.detection_id, reference.evidence_id,
                                      SimStamp(now, self.reference, detection.uav_id), detection.uav_id)
        self._official_claim(detection, reference, created.packet_id)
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

    def close(self, mission_event: str = "end", note: str = "Reporting stopped") -> None:
        try:
            (self.output_dir / "reporting_summary.json").write_text(json.dumps(self.summary(), indent=2, default=str) + "\n")
        finally:
            if self.object_worker is not None:
                self.object_worker.shutdown()
            for packet_id in list(self._official_claims):
                self._official_flush_claim(packet_id)
            stamp = self.clock.now()
            if stamp is None and self._official_started:
                stamp = self._official_start_stamp
            if self._official_started and stamp is not None:
                self._official_write({"kind": "mission", "sim_time": stamp, "event": mission_event, "note": note})
            self._official.close()
            self._events.close()
