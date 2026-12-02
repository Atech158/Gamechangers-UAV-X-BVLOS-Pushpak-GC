"""Phase 1.5: mission-side adapter over the reporting service (reporting/service.py is P1.7-owned and unchanged).

Object detections from the detector worker carry the vehicle's declared camera topic (FrameRef.camera_topic) and are
placed on the ground with the CONFIGURED vertical field of view (perception.vfov_deg) as well as the horizontal one.
With the default UAVSim camera (640x480, square pixels) the configured vfov equals the square-pixel value, so ground
positions are unchanged; a camera with non-square pixels is no longer projected as if it had square ones.
Marker (ArUco) reporting, GCS delivery and coverage are the base service's, untouched.

P1.5 DETECTOR-04 diagnosis (perception/diag.py): with `diag_config` None or disabled (the default), `self.diag` is
None and every method below runs exactly as before. Enabled, it ALSO logs the submission-time gate decision for
every frame and joins it with the detector's raw proposals for a sampled subset; it never changes `allowed`, never
changes what is submitted to the worker, and never changes a reported detection.
"""
from __future__ import annotations

from dataclasses import replace
from typing import Any, Dict, Optional

from uavx.perception.camera_pipeline import RawCameraFrame, project_pixel_to_ground
from uavx.perception.diag import FrameDiagConfig, FrameDiagLogger
from uavx.perception.objects import FrameRef, with_ground
from uavx.reporting.service import DetectionReportingService


class MissionReportingService(DetectionReportingService):
    def __init__(self, *args: Any, camera_topics: Optional[Dict[str, str]] = None,
                 vfov_rad: Optional[float] = None, observation_gate=None,
                 diag_config: Optional[FrameDiagConfig] = None, observation_gate_diag=None,
                 diag_class_floors: Optional[Dict[int, float]] = None, **kwargs: Any):
        super().__init__(*args, **kwargs)
        self.camera_topics = dict(camera_topics or {})
        self.vfov_rad = vfov_rad
        self.observation_gate = observation_gate
        # Diagnostic-only, decomposed re-statement of `observation_gate`'s own checks (never the gate itself):
        # see swarm_orchestrator._start_detection_reporting. Used only to label WHY observation_gate rejected a
        # frame; its return value is logged, never acted on.
        self.observation_gate_diag = observation_gate_diag
        self.diag: Optional[FrameDiagLogger] = FrameDiagLogger(self.output_dir, diag_config) \
            if diag_config is not None and diag_config.enabled else None
        self.diag_class_floors = dict(diag_class_floors or {})
        self.candidate_extent = (self.coverage.xmin, self.coverage.xmax, self.coverage.ymin, self.coverage.ymax)
        self.pipeline.observation_gate = observation_gate
        # Disable ArUco error correction so a partially-read code is rejected rather than
        # "corrected" into the wrong id. Do not impose a large min_marker_side_px here:
        # official hfov is ~114.6 deg, so a ~0.5-1 m plate at 20 m search altitude is
        # only ~5-12 px on a 640-wide frame (r4 reported 11.8 px).
        if hasattr(self.detector, "detector_params"):
            self.detector.detector_params.errorCorrectionRate = 0.0
            if self.detector._detector is not None:
                self.detector._detector.setDetectorParameters(self.detector.detector_params)

    def in_extent(self, point):
        xmin, xmax, ymin, ymax = self.candidate_extent
        return xmin <= point[0] <= xmax and ymin <= point[1] <= ymax

    def project(self, u: float, v: float, w: int, h: int, pose: Any):
        return project_pixel_to_ground(u, v, w, h, pose, self.hfov_rad, vfov_rad=self.vfov_rad)

    def _diag_gate_reasons(self, frame: RawCameraFrame, pose: Any) -> Dict[str, Any]:
        diag_gate = getattr(self, "observation_gate_diag", None)
        if diag_gate is not None and pose is not None:
            try:
                return dict(diag_gate(frame.uav_id, pose, (pose.x, pose.y)))
            except Exception:  # noqa: BLE001  diagnostics never raise into the mission
                return {"diag_gate_error": True}
        reasons: Dict[str, Any] = {"pose_present": pose is not None}
        if pose is not None:
            reasons["roi_inside"] = self.in_extent((pose.x, pose.y))
        return reasons

    def _submit_objects(self, result: Any, frame: RawCameraFrame, pose: Any) -> None:
        gate = getattr(self, "observation_gate", None)
        allowed = not (gate is not None and (pose is None or not gate(frame.uav_id, pose, (pose.x, pose.y))))
        diag = getattr(self, "diag", None)
        want_detail = False
        if diag is not None:
            want_detail = diag.log_gate(
                result.observation.observation_id, frame.uav_id, frame.seq, frame.stamp_s, frame.width, frame.height,
                pose, allowed, None if allowed else self._diag_gate_reasons(frame, pose),
                pose_age_s=getattr(result, "pose_age_s", None))
        if self.object_worker is None or not allowed:
            return
        gate = getattr(self, "observation_gate", None)
        if gate is not None and (pose is None or not gate(frame.uav_id, pose, (pose.x, pose.y))):
            return
        try:
            fref = FrameRef(result.observation.observation_id, frame.uav_id, frame.seq, frame.stamp_s, frame.width,
                            frame.height, pose, camera_topic=self.camera_topics.get(frame.uav_id),
                            diag_requested=want_detail)
            submitted = self.object_worker.submit(result.frame_bgr, fref)
            if submitted is not False and getattr(self, "object_report_enabled", False):
                self._cache_object_frame(fref.observation_id, result.frame_bgr)
            if want_detail and diag is not None:
                diag.save_frame(fref.observation_id, result.frame_bgr)
        except Exception:  # noqa: BLE001  (same contract as the base: marker reporting never waits or fails here)
            self.object_errors += 1

    def _diag_raw_drop_reasons(self, raw_boxes, kept):
        """Diagnostic labelling only, best-effort: which raw (low-floor) proposal became one of today's reported
        boxes, and -- for the rest -- whether that is because its own class floor was not met (reported for every
        run in the mission config: perception.object_conf / object_survivor_conf) or because per-class NMS at the
        production threshold preferred an overlapping box instead."""
        out = []
        for cls, conf, xyxy in raw_boxes:
            key = (int(cls), tuple(round(v, 1) for v in xyxy))
            if key in kept:
                reason = "KEPT"
            else:
                floor = getattr(self, "diag_class_floors", {}).get(int(cls))
                reason = "BELOW_CLASS_FLOOR" if floor is not None and conf < floor else "NMS_OR_NOT_IN_PRODUCTION_PASS"
            out.append({"class": int(cls), "confidence": round(float(conf), 4), "xyxy_px": [round(v, 1) for v in xyxy],
                       "reason": reason})
        return out

    def _drain_objects(self) -> None:
        if self.object_worker is None:
            return
        diag = getattr(self, "diag", None)
        try:
            if getattr(self, "object_report_enabled", False):
                self.candidates.merge_same_class()
            for r in self.object_worker.drain():
                r = with_ground(r, self.project)
                if r.frame.camera_topic is None and r.frame.uav_id in self.camera_topics:
                    r = replace(r, frame=replace(r.frame, camera_topic=self.camera_topics[r.frame.uav_id]))
                post_filter = []
                for b in r.boxes:
                    gate = getattr(self, "observation_gate", None)
                    # Phase was checked at submission; check only the projected ROI here, since the worker is asynchronous.
                    roi_ok = not (gate is not None and (b.ground_enu is None or not self.in_extent(b.ground_enu)))
                    if diag is not None:
                        post_filter.append({"class": b.class_name, "confidence": round(b.confidence, 4),
                                            "xyxy_px": [round(v, 1) for v in b.xyxy_px], "ground_enu": b.ground_enu,
                                            "roi_ok": roi_ok})
                    if not roi_ok:
                        continue
                    self.object_counts[b.class_name] = self.object_counts.get(b.class_name, 0) + 1
                    c = self.candidates.add(b.ground_enu, r.frame.stamp_s, r.frame.uav_id, b.class_name, b.confidence)
                    if c is not None and c.observations == 1:
                        self._log_event("CandidateFound", c.as_dict())
                    if c is not None:
                        self._consider_object_report(c, r.frame.uav_id, r.frame.frame_seq, r.frame.stamp_s,
                                                     r.frame.camera_topic, r.frame.observation_id)
                if diag is not None:
                    kept = {(b.class_id, tuple(round(v, 1) for v in b.xyxy_px)) for b in r.boxes}
                    raw = r.diag_raw or {}
                    diag.complete(r.frame.observation_id, {
                        "status": r.status, "inference_ms": r.inference_ms, "error": r.error,
                        "unknown_classes": r.unknown_classes, "post_filter_boxes": post_filter,
                        "diagnostic_queue": raw.get("queue"),
                        "raw_nms_on": raw.get("nms_on"),
                        "raw_nms_off_with_drop_reason": self._diag_raw_drop_reasons(raw.get("nms_off") or [], kept),
                        "raw_imgsz": raw.get("imgsz"), "raw_orig_shape": raw.get("orig_shape"),
                        "raw_letterbox": raw.get("letterbox"), "raw_low_conf": raw.get("low_conf"),
                        "raw_latency_ms": raw.get("latency_ms"),
                    })
                self._log_event("ObjectDetection", r.event())
            if diag is not None and hasattr(self.object_worker, "summary"):
                diag.note_worker_stats(self.object_worker.summary())
        except Exception:  # noqa: BLE001
            self.object_errors += 1

    def close(self, mission_event: str = "end", note: str = "Reporting stopped") -> None:
        diag = getattr(self, "diag", None)
        if diag is not None:
            diag.close()
        super().close(mission_event=mission_event, note=note)
