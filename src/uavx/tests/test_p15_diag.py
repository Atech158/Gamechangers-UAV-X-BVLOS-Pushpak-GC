import json

import numpy as np

from uavx.perception.diag import FrameDiagConfig, FrameDiagLogger


def records(path):
    return [json.loads(line) for line in (path / 'perception_diag' / 'diag.jsonl').read_text().splitlines()]


def test_disabled_creates_nothing(tmp_path):
    log = FrameDiagLogger(tmp_path, FrameDiagConfig())
    assert not log.log_gate('a', 'u', 1, 1, 4, 4, None, True)
    log.save_frame('a', np.zeros((4, 4, 3), dtype=np.uint8))
    log.close()
    assert not list(tmp_path.iterdir())


def test_byte_cap_and_pending_records(tmp_path):
    log = FrameDiagLogger(tmp_path, FrameDiagConfig(enabled=True, max_bytes=1))
    assert log.log_gate('a', 'u', 1, 1, 4, 4, None, True)
    assert log.save_frame('a', np.zeros((4, 4, 3), dtype=np.uint8)) is None
    log.close()
    items = records(tmp_path)
    assert any(r.get('reason') == 'max_bytes' for r in items)
    assert next(r for r in items if r.get('frame_id') == 'a')['detection']['status'] == 'NOT_COMPLETED_OR_DROPPED'
    assert not list((tmp_path / 'perception_diag' / 'frames').iterdir())
