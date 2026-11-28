import hashlib
import math
import sys
import time

import numpy as np
import pytest

from uavx.perception.objects import FrameRef, MockObjectDetector, ObjectDetectionWorker, SidecarObjectDetector
from uavx.perception.camera_pipeline import NADIR_Q, PoseSample, project_pixel_to_ground


def wait_for(predicate):
    end = time.monotonic() + 3
    while not predicate() and time.monotonic() < end:
        time.sleep(.005)
    assert predicate()


def test_bounded_queue_nonblocking_and_identity():
    detector = MockObjectDetector({1: [(0, .8, (0, 0, 2, 2))]}, delay_s=.2)
    worker = ObjectDetectionWorker(detector, max_pending=2)
    wait_for(lambda: worker.health == 'READY')
    image = np.zeros((4, 4, 3), dtype=np.uint8)
    pose = PoseSample(1, 2, 3, 4, 0)
    start = time.monotonic()
    for n in range(20):
        worker.submit(image, FrameRef(str(n), str(n), 1, 1., 4, 4, pose, '/camera'))
    assert time.monotonic() - start < .1
    assert len(worker._pending) <= 2
    assert worker.stats.replaced >= 17
    wait_for(lambda: bool(worker._results))
    result = worker.drain()[0]
    assert result.frame.camera_topic == '/camera' and result.frame.pose == pose
    assert result.model_id == 'mock' and result.inference_ms >= 150
    worker.shutdown()


def test_bad_hash_disables_worker(tmp_path):
    path = tmp_path / 'weights.pt'
    path.write_bytes(b'bad')
    worker = ObjectDetectionWorker(SidecarObjectDetector(sys.executable, str(path), [hashlib.sha256(b'good').hexdigest()]))
    wait_for(lambda: worker.health == 'FAILED')
    assert 'CHECKSUM_MISMATCH' in worker.failure and worker.drain() == []
    worker.shutdown()


def test_exception_produces_no_boxes():
    worker = ObjectDetectionWorker(MockObjectDetector(fail=True), max_consecutive_errors=1)
    wait_for(lambda: worker.health == 'READY')
    worker.submit(np.zeros((4, 4, 3), dtype=np.uint8), FrameRef('a', 'u', 1, 1, 4, 4))
    wait_for(lambda: worker.health == 'FAILED')
    result = worker.drain()[0]
    assert result.status == 'ERROR' and not result.boxes
    worker.shutdown()


def test_vertical_fov_controls_projection():
    pose = PoseSample(1, 0, 0, 20, 0, NADIR_Q)
    x, y = project_pixel_to_ground(50, 0, 100, 100, pose, math.radians(60), vfov_rad=math.radians(40))
    assert math.hypot(x, y) == pytest.approx(20 * math.tan(math.radians(20)))


def test_unknown_class_dropped_and_counted():
    import json
    detector = SidecarObjectDetector('', '', [])
    class Process:
        def poll(self):
            return None
    detector._proc = Process()
    detector._write = lambda *args: None
    detector._readline = lambda *args: json.dumps({'id': 'a', 'boxes': [[4, .9, [0, 0, 2, 2]], [9, .8, [0, 0, 2, 2]]]}).encode()
    result = detector.detect(np.zeros((4, 4, 3), dtype=np.uint8), FrameRef('a', 'u', 1, 1, 4, 4))
    assert [b.class_name for b in result.boxes] == ['signal_fire']
    assert result.unknown_classes == 1


@pytest.mark.skipif(not __import__('os').environ.get('P15_REAL_REPLAY_IMAGE'), reason='requires explicitly supplied real RGB replay frame')
def test_optional_real_checkpoint_replay():
    import os
    import cv2
    image = cv2.imread(os.environ['P15_REAL_REPLAY_IMAGE'])
    assert image is not None
    path = '/home/azureuser/uavx-artifacts/models/m001/best.pt'
    expected = os.environ['P15_MODEL_SHA256']
    detector = SidecarObjectDetector(os.environ['P15_MODEL_PYTHON'], path, [expected], timeout_s=30)
    try:
        detector.initialize()
        h, w = image.shape[:2]
        assert detector.detect(image, FrameRef('replay', 'replay', 1, 1, w, h)).status in ('OK', 'EMPTY')
    finally:
        detector.shutdown()
