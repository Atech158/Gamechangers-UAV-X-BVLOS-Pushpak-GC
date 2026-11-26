"""Phase 1.5: mission-side adapter over the reporting service (reporting/service.py is P1.7-owned and unchanged).

Object detections from the detector worker carry the vehicle's declared camera topic (FrameRef.camera_topic) and are
placed on the ground with the CONFIGURED vertical field of view (perception.vfov_deg) as well as the horizontal one.
With the default UAVSim camera (640x480, square pixels) the configured vfov equals the square-pixel value, so ground
positions are unchanged; a camera with non-square pixels is no longer projected as if it had square ones.
Marker (ArUco) reporting, GCS delivery and coverage are the base service's, untouched.
"""
from __future__ import annotations

from dataclasses import replace
from typing import Any, Dict, Optional

from uavx.perception.camera_pipeline import RawCameraFrame, project_pixel_to_ground
from uavx.perception.objects import FrameRef, with_ground
from uavx.reporting.service import DetectionReportingService


class MissionReportingService(DetectionReportingService):
    def __init__(self, *args: Any, camera_topics: Optional[Dict[str, str]] = None,
                 vfov_rad: Optional[float] = None, **kwargs: Any):
        super().__init__(*args, **kwargs)
        self.camera_topics = dict(camera_topics or {})
        self.vfov_rad = vfov_rad

    def project(self, u: float, v: float, w: int, h: int, pose: Any):
        return project_pixel_to_ground(u, v, w, h, pose, self.hfov_rad, vfov_rad=self.vfov_rad)

    def _submit_objects(self, result: Any, frame: RawCameraFrame, pose: Any) -> None:
        if self.object_worker is None:
            return
        try:
            self.object_worker.submit(result.frame_bgr, FrameRef(
                result.observation.observation_id, frame.uav_id, frame.seq, frame.stamp_s, frame.width, frame.height,
                pose, camera_topic=self.camera_topics.get(frame.uav_id)))
        except Exception:  # noqa: BLE001  (same contract as the base: marker reporting never waits or fails here)
            self.object_errors += 1

    def _drain_objects(self) -> None:
        if self.object_worker is None:
            return
        try:
            for r in self.object_worker.drain():
                r = with_ground(r, self.project)
                if r.frame.camera_topic is None and r.frame.uav_id in self.camera_topics:
                    r = replace(r, frame=replace(r.frame, camera_topic=self.camera_topics[r.frame.uav_id]))
                for b in r.boxes:
                    self.object_counts[b.class_name] = self.object_counts.get(b.class_name, 0) + 1
                    c = self.candidates.add(b.ground_enu, r.frame.stamp_s, r.frame.uav_id, b.class_name, b.confidence)
                    if c is not None and c.observations == 1:
                        self._log_event("CandidateFound", c.as_dict())
                self._log_event("ObjectDetection", r.event())
        except Exception:  # noqa: BLE001
            self.object_errors += 1
