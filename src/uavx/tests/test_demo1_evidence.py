"""DEMO1 CHUNK1 Milestone 1: M001 evidence recorder + existing ArUco decoder. Fake detector only
(no ultralytics/torch dependency); the sha256-refusal test uses the REAL M001 weights file and its
REQUIRED checksum (verified separately: see demo1_claude_status.md). One fixture is a REAL saved
sim camera frame (reports/zen5_benchmark/Z5_20261122/runs/01_N1_r1/16_camera_v0.png, read-only,
never modified); a synthetic blank frame is used only for plumbing and is labelled as such.
"""
from __future__ import annotations

import json
from pathlib import Path

import cv2
import numpy as np
import pytest

from uavx.perception.camera_pipeline import RawCameraFrame
from uavx.perception.demo1_evidence import Demo1Evidence, M001_REQUIRED_SHA256, verify_m001_weights
from uavx.perception.objects import FrameRef, ObjectBox, ObjectDetectionResult, ObjectDetectorError

REAL_FRAME_PNG = (Path(__file__).resolve().parents[3] / "reports" / "zen5_benchmark" / "Z5_20261122"
                  / "runs" / "01_N1_r1" / "16_camera_v0.png")
M001_WEIGHTS = Path("/home/azureuser/uavx-artifacts/models/m001/best.pt")


def _raw_frame_from_real_png(seq: int = 1, stamp_s: float = 1.0) -> RawCameraFrame:
    """A REAL saved sim camera frame, re-encoded as rgb8 bytes (not synthetic)."""
    bgr = cv2.imread(str(REAL_FRAME_PNG))
    assert bgr is not None, f"missing fixture {REAL_FRAME_PNG}"
    rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
    h, w = rgb.shape[:2]
    return RawCameraFrame("uav1", "/uav1/camera", seq, stamp_s, w, h, "rgb8", w * 3, rgb.tobytes())


def _synthetic_blank_frame(seq: int = 1, stamp_s: float = 1.0) -> RawCameraFrame:
    """SYNTHETIC: a blank frame for plumbing only, not a real sim capture."""
    w, h = 64, 48
    data = np.zeros((h, w, 3), np.uint8).tobytes()
    return RawCameraFrame("uav1", "/uav1/camera", seq, stamp_s, w, h, "rgb8", w * 3, data)


class FakeM001Worker:
    """Stands in for ObjectDetectionWorker without ultralytics/torch: submit() records a request,
    drain() returns one scripted OK detection for the first frame only."""

    def __init__(self):
        self.submitted = []
        self._first = True
        self.health = "READY"

    def submit(self, image, frame: FrameRef):
        self.submitted.append((frame.uav_id, frame.frame_seq))
        return True

    def drain(self):
        if not self._first or not self.submitted:
            return []
        self._first = False
        uav_id, seq = self.submitted[0]
        ref = FrameRef("obs", uav_id, seq, 1.0, 64, 48)
        box = ObjectBox(0, "survivor", 0.91, (2.0, 2.0, 20.0, 20.0))
        return [ObjectDetectionResult(ref, "OK", (box,), 5.0, model_id="m001", model_sha256=M001_REQUIRED_SHA256)]

    def summary(self):
        return {"health": "READY", "submitted": len(self.submitted)}

    def shutdown(self):
        pass


def test_sha256_refusal_has_no_fallback_real_weights():
    """The REAL M001 weights file must verify against the required checksum."""
    if not M001_WEIGHTS.is_file():
        pytest.skip("M001 weights not present on this host")
    assert verify_m001_weights(str(M001_WEIGHTS)) == M001_REQUIRED_SHA256


def test_sha256_mismatch_refuses_to_load(tmp_path):
    bad = tmp_path / "best.pt"
    bad.write_bytes(b"not the real model")
    with pytest.raises(ObjectDetectorError) as exc:
        verify_m001_weights(str(bad))
    assert exc.value.code == "CHECKSUM_MISMATCH"


def test_missing_weights_file_refuses_to_load(tmp_path):
    with pytest.raises(ObjectDetectorError) as exc:
        verify_m001_weights(str(tmp_path / "does_not_exist.pt"))
    assert exc.value.code == "MODEL_NOT_FOUND"


def test_runs_without_m001_when_no_weights_given(tmp_path):
    """Mission still runs (ArUco keeps working) with M001 entirely off: no detector object at all."""
    ev = Demo1Evidence(str(tmp_path))
    assert ev.worker is None
    ev.observe(_synthetic_blank_frame())
    ev.drain()
    assert ev.frames_seen == {"uav1": 1}
    assert (Path(tmp_path) / "demo1" / "detections.jsonl").read_text() == ""
    ev.close()


def test_real_frame_through_aruco_and_m001_rate_limit_and_evidence_files(tmp_path):
    fake = FakeM001Worker()
    ev = Demo1Evidence(str(tmp_path), detector=fake)
    # Two frames 0.1s apart: well under the <=2 Hz (0.5 s) submit cadence, so only the first is submitted.
    ev.observe(_raw_frame_from_real_png(seq=1, stamp_s=1.0))
    ev.observe(_raw_frame_from_real_png(seq=2, stamp_s=1.1))
    assert fake.submitted == [("uav1", 1)]
    ev.drain()
    det_lines = (Path(tmp_path) / "demo1" / "detections.jsonl").read_text().strip().splitlines()
    assert len(det_lines) == 1
    row = json.loads(det_lines[0])
    assert row["uav_id"] == "uav1" and row["class_name"] == "survivor" and row["class_id"] == 0
    assert row["model_sha256"] == M001_REQUIRED_SHA256
    assert row["bbox_xyxy"] == [2.0, 2.0, 20.0, 20.0]
    assert ev.frames_seen == {"uav1": 2}
    annotated = sorted((Path(tmp_path) / "demo1").glob("uav1_*.jpg"))
    assert annotated, "a detection must produce an annotated frame"
    ev.close()


def test_aruco_marker_sighting_is_logged_with_corners(tmp_path):
    marker_img = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), 3, 200)
    canvas = np.full((480, 640, 3), 255, np.uint8)
    canvas[40:240, 40:240] = cv2.cvtColor(marker_img, cv2.COLOR_GRAY2BGR)
    rgb = cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB)
    frame = RawCameraFrame("uav1", "/uav1/camera", 1, 2.5, 640, 480, "rgb8", 640 * 3, rgb.tobytes())
    ev = Demo1Evidence(str(tmp_path))
    ev.observe(frame)
    lines = (Path(tmp_path) / "demo1" / "aruco.jsonl").read_text().strip().splitlines()
    assert len(lines) == 1
    row = json.loads(lines[0])
    assert row["uav_id"] == "uav1" and row["marker_id"] == 3 and row["sim_time"] == 2.5
    assert len(row["corners"]) == 4 and len(row["corners"][0]) == 2
    annotated = sorted((Path(tmp_path) / "demo1").glob("uav1_*.jpg"))
    assert annotated, "a marker sighting must produce an annotated frame"
    ev.close()


def test_close_writes_summary_json_and_logs_ready_and_shutdown(tmp_path, caplog):
    import logging
    fake = FakeM001Worker()
    ev = Demo1Evidence(str(tmp_path), detector=fake)
    with caplog.at_level(logging.INFO, logger="uavx.perception.demo1_evidence"):
        ev.observe(_raw_frame_from_real_png(seq=1, stamp_s=1.0))
        ev.drain()  # worker.health == "READY" here: must log once, with the sha256
        ev.close()
    assert any("DEMO1 M001 sidecar READY" in r.message for r in caplog.records)
    assert any("DEMO1 evidence shutdown" in r.message for r in caplog.records)
    summary = json.loads((Path(tmp_path) / "demo1" / "summary.json").read_text())
    assert summary["frames_seen"] == {"uav1": 1}
    assert summary["m001"]["submitted"] == 1
