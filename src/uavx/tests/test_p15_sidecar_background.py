import importlib.util
from pathlib import Path
import queue
from types import SimpleNamespace

import numpy as np

spec = importlib.util.spec_from_file_location('p15_sidecar', Path(__file__).resolve().parents[3] / 'scripts/object_detector_sidecar.py')
sidecar = importlib.util.module_from_spec(spec)
spec.loader.exec_module(sidecar)


class StubModel:
    def __init__(self):
        self.calls = []

    def predict(self, image, **kwargs):
        self.calls.append(kwargs)
        boxes = SimpleNamespace(cls=np.array([0, 2]), conf=np.array([.3, .1]),
                                xyxy=np.array([[0, 0, 2, 2], [1, 1, 3, 3]]))
        return [SimpleNamespace(boxes=boxes)]


def test_diagnostic_does_not_change_production_inference_or_boxes():
    image = np.zeros((4, 4, 3), dtype=np.uint8)
    model = StubModel()
    header = {'id': 'a', 'w': 4, 'h': 4}
    off, count = sidecar.process_frame(model, image, header, image.tobytes(), .25, .25, .7, 640, None, 0)
    assert off['boxes'] == [[0, .3, [0., 0., 2., 2.]]]
    q = queue.Queue(maxsize=1)
    on, count = sidecar.process_frame(model, image, {**header, 'diag': True}, image.tobytes(), .25, .25, .7, 640, q, count)
    assert on['boxes'] == off['boxes']
    assert model.calls[0] == model.calls[1]
    assert on['diag_queue'] == {'dropped_total': 0, 'dropped': False}
    full, count = sidecar.process_frame(model, image, {**header, 'diag': True}, image.tobytes(), .25, .25, .7, 640, q, count)
    assert full['boxes'] == off['boxes']
    assert full['diag_queue'] == {'dropped_total': 1, 'dropped': True}
    assert count == 1
