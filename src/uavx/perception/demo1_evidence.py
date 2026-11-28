"""DEMO1 CHUNK1: M001 real-model evidence recorder, plus the existing ArUco decoder, written to
<log-dir>/demo1/. Off unless a weights path is given. Reuses uavx.perception.objects
(ObjectDetectionWorker / SidecarObjectDetector, the same sidecar-process contract the five-class
model already used) for M001 inference, and a fresh uavx.perception.aruco_detector.ArUcoDetector
instance for markers. ultralytics/torch are imported only inside the sidecar subprocess (see
scripts/object_detector_sidecar.py), never in this (mission) process, and only once a worker starts.

No ground truth, target coordinates or evaluation seeds are read here: only the camera frames and
autopilot telemetry already flowing through the mission's own camera pipeline.
"""
from __future__ import annotations

import hashlib
import json
import logging
import os
import time
from collections import deque
from pathlib import Path
from typing import Deque, Dict, Optional, Tuple

import cv2
import numpy as np

from uavx.perception.aruco_detector import ArUcoDetector
from uavx.perception.camera_pipeline import FrameRejected, RawCameraFrame, decode_frame
from uavx.perception.objects import FrameRef, ObjectDetectionWorker, ObjectDetectorError, SidecarObjectDetector

logger = logging.getLogger(__name__)

M001_REQUIRED_SHA256 = "c847a45dec3212c382ca36f8efb15749584d3abb518d7d09f3e955dbf8f80586"
_RING_LEN = 12


def verify_m001_weights(weights_path: str) -> str:
    """Return the sha256 of the weights file. Raises ObjectDetectorError if it does not exist or
    does not match the required checksum. No fallback: a mismatch is never silently accepted."""
    if not os.path.isfile(weights_path):
        raise ObjectDetectorError("MODEL_NOT_FOUND", weights_path)
    digest = hashlib.sha256(Path(weights_path).read_bytes()).hexdigest()
    if digest != M001_REQUIRED_SHA256:
        raise ObjectDetectorError("CHECKSUM_MISMATCH", f"{digest} != required {M001_REQUIRED_SHA256}")
    return digest


class Demo1Evidence:
    """Call `observe(raw_frame)` for every accepted camera frame and `drain()` periodically
    (e.g. once per reporting tick). Never raises into the caller; a failure here must not affect
    flight. `detector` is injectable for tests (anything with .submit(image, FrameRef)/.drain()/
    .summary(), matching ObjectDetectionWorker)."""

    def __init__(self, log_dir: str, weights_path: Optional[str] = None, python: str = "python3",
                 conf: float = 0.25, iou: float = 0.7, threads: int = 2, rate_hz: float = 2.0,
                 annotate_interval_s: float = 5.0, detector: Optional[object] = None,
                 aruco: Optional[ArUcoDetector] = None):
        self.dir = Path(log_dir) / "demo1"
        self.dir.mkdir(parents=True, exist_ok=True)
        self.model_sha256: Optional[str] = None
        self.worker = detector
        if self.worker is None and weights_path is not None:
            self.model_sha256 = verify_m001_weights(weights_path)
            self.worker = ObjectDetectionWorker(
                SidecarObjectDetector(python, weights_path, (self.model_sha256,), conf, iou, threads),
                frame_stride=1, max_pending=4)
        self.aruco = aruco if aruco is not None else ArUcoDetector()
        self.rate_hz = max(0.1, float(rate_hz))
        self.annotate_interval_s = float(annotate_interval_s)
        self._last_submit_sim: Dict[str, float] = {}
        self._last_annotate_sim: Dict[str, float] = {}
        self.frames_seen: Dict[str, int] = {}
        self._recent: Dict[str, Deque[Tuple[int, float, np.ndarray]]] = {}
        self._det_path = self.dir / "detections.jsonl"
        self._aruco_path = self.dir / "aruco.jsonl"
        self._det_fh = self._det_path.open("a", encoding="utf-8")
        self._aruco_fh = self._aruco_path.open("a", encoding="utf-8")
        self._summary_path = self.dir / "summary.json"
        self._ready_logged = False

    def observe(self, raw: RawCameraFrame) -> None:
        self.frames_seen[raw.uav_id] = self.frames_seen.get(raw.uav_id, 0) + 1
        try:
            image = decode_frame(raw)
        except FrameRejected:
            return
        bgr = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR) if image.ndim == 2 else image
        gray = image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        try:
            corners, ids = self.aruco.detect_markers(gray)
        except Exception:  # noqa: BLE001  evidence recording must never affect flight
            logger.exception("Demo1 ArUco detection failed for %s", raw.uav_id)
            corners, ids = None, None
        markers_here = []
        if ids is not None and len(ids):
            for corner, raw_id in zip(corners, np.asarray(ids).flatten()):
                marker_id = int(raw_id)
                if not self.aruco.is_valid_id(marker_id):
                    continue
                pts = corner.reshape(4, 2)
                markers_here.append((marker_id, pts))
                self._aruco_fh.write(json.dumps({
                    "uav_id": raw.uav_id, "sim_time": raw.stamp_s, "marker_id": marker_id,
                    "corners": [[round(float(x), 2), round(float(y), 2)] for x, y in pts]}) + "\n")
            self._aruco_fh.flush()

        ring = self._recent.setdefault(raw.uav_id, deque(maxlen=_RING_LEN))
        ring.append((raw.seq, raw.stamp_s, bgr))

        last = self._last_submit_sim.get(raw.uav_id, -1e9)
        if self.worker is not None and raw.stamp_s - last >= 1.0 / self.rate_hz:
            self._last_submit_sim[raw.uav_id] = raw.stamp_s
            try:
                self.worker.submit(bgr, FrameRef(
                    f"DEMO1_{raw.uav_id}_{raw.seq}", raw.uav_id, raw.seq, raw.stamp_s, raw.width, raw.height))
            except Exception:  # noqa: BLE001
                logger.exception("Demo1 M001 submit failed for %s", raw.uav_id)

        annotate_due = raw.stamp_s - self._last_annotate_sim.get(raw.uav_id, -1e9) >= self.annotate_interval_s
        if markers_here or annotate_due:
            self._last_annotate_sim[raw.uav_id] = raw.stamp_s
            self._save_annotated(raw.uav_id, raw.seq, raw.stamp_s, bgr, markers_here, ())

    def drain(self) -> None:
        """Pull any ready M001 results and append them to detections.jsonl with an annotated frame."""
        if self.worker is None:
            return
        if not self._ready_logged and getattr(self.worker, "health", None) == "READY":
            self._ready_logged = True
            logger.info("DEMO1 M001 sidecar READY (weights sha256 %s)", self.model_sha256)
        try:
            results = self.worker.drain()
        except Exception:  # noqa: BLE001
            logger.exception("Demo1 M001 drain failed")
            return
        for r in results:
            f = r.frame
            if not r.boxes:
                continue
            for b in r.boxes:
                self._det_fh.write(json.dumps({
                    "uav_id": f.uav_id, "sim_time": f.stamp_s, "wall_time": round(time.time(), 3),
                    "frame_seq": f.frame_seq, "class_id": b.class_id, "class_name": b.class_name,
                    "conf": round(b.confidence, 3), "bbox_xyxy": [round(v, 1) for v in b.xyxy_px],
                    "model_sha256": r.model_sha256}) + "\n")
            self._det_fh.flush()
            image = self._find_in_ring(f.uav_id, f.frame_seq)
            if image is not None:
                self._save_annotated(f.uav_id, f.frame_seq, f.stamp_s, image, (), r.boxes)

    def _find_in_ring(self, uav_id: str, seq: int) -> Optional[np.ndarray]:
        for s, _stamp, image in self._recent.get(uav_id, ()):
            if s == seq:
                return image
        return None

    def _save_annotated(self, uav_id: str, seq: int, sim_time: float, bgr: np.ndarray,
                        markers, boxes) -> None:
        try:
            img = bgr.copy()
            for marker_id, pts in markers:
                cv2.polylines(img, [pts.astype(np.int32)], True, (0, 200, 255), 2)
                corner = pts[0]
                cv2.putText(img, f"ArUco {marker_id}", (int(corner[0]), max(0, int(corner[1]) - 6)),
                           cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 255), 1, cv2.LINE_AA)
            for b in boxes:
                x1, y1, x2, y2 = (int(round(v)) for v in b.xyxy_px)
                cv2.rectangle(img, (x1, y1), (x2, y2), (0, 255, 0), 2)
                cv2.putText(img, f"{b.class_name} {b.confidence:.2f}", (x1, max(0, y1 - 6)),
                           cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
            cv2.putText(img, f"{uav_id} t={sim_time:.2f}s", (6, 18),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 0), 1, cv2.LINE_AA)
            cv2.imwrite(str(self.dir / f"{uav_id}_{seq:07d}.jpg"), img)
        except Exception:  # noqa: BLE001  evidence recording must never affect flight
            logger.exception("Demo1 annotated frame save failed for %s seq %s", uav_id, seq)

    def latest_frame_path(self, uav_id: str) -> Optional[Path]:
        candidates = sorted(self.dir.glob(f"{uav_id}_*.jpg"))
        return candidates[-1] if candidates else None

    def summary(self) -> Dict:
        out = {"frames_seen": dict(self.frames_seen), "model_sha256": self.model_sha256}
        if self.worker is not None:
            out["m001"] = self.worker.summary()
        return out

    def close(self) -> None:
        summary = self.summary()
        try:
            self._summary_path.write_text(json.dumps(summary, indent=2))
        except Exception:  # noqa: BLE001
            logger.exception("Demo1 summary.json write failed")
        logger.info("DEMO1 evidence shutdown: frames_seen=%s m001=%s",
                   summary["frames_seen"], summary.get("m001"))
        if self.worker is not None:
            try:
                self.worker.shutdown()
            except Exception:  # noqa: BLE001
                logger.exception("Demo1 M001 worker shutdown")
        for fh in (self._det_fh, self._aruco_fh):
            try:
                fh.close()
            except Exception:  # noqa: BLE001
                pass
