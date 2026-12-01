import hashlib
from unittest.mock import patch

import pytest
import yaml

from uavx.config import load_mission_config
from uavx.perception.objects import ObjectDetectorError, SidecarObjectDetector
from uavx.swarm_orchestrator import SwarmOrchestrator


PARENT = 'config/p1_10_ten_uav_1km.yaml'
M001 = 'config/uavsim_10uav_m001.yaml'


def test_m001_config_and_safety():
    parent, cfg = load_mission_config(PARENT), load_mission_config(M001)
    assert cfg.safety == parent.safety
    assert cfg.comms == parent.comms
    assert cfg.flight_backend == parent.flight_backend
    assert cfg.fleet == parent.fleet and cfg.search == parent.search
    assert cfg.safety.min_separation_m == 20
    assert cfg.safety.geofence.max_alt_m == 40
    assert cfg.safety.battery.critical_rth_percent == 20
    p = cfg.perception
    assert p.object_detection_enabled and p.object_device == 'cpu' and p.object_frame_stride == 5
    assert p.object_model_path == '/home/azureuser/uavx-artifacts/models/m001/best.pt'
    assert p.object_model_sha256 == ('c847a45dec3212c382ca36f8efb15749584d3abb518d7d09f3e955dbf8f80586',)
    assert (p.object_report_enabled, p.object_report_min_observations, p.object_report_min_class_share,
            p.object_report_min_mean_confidence) == (True, 3, .6, .3)
    assert parent.strategy.name == cfg.strategy.name == 'lawnmower'
    assert parent.perception.object_device == 'cpu'


def test_checksum_fail_closed(tmp_path):
    path = tmp_path / 'weights'
    detector = SidecarObjectDetector('python', str(path), ['wrong'])
    with pytest.raises(ObjectDetectorError, match='MODEL_NOT_FOUND'):
        detector.initialize()
    path.write_bytes(b'weights')
    with pytest.raises(ObjectDetectorError, match='CHECKSUM_MISMATCH'):
        detector.initialize()


@pytest.mark.parametrize('device', ['cpu', 'cuda', 'CUDA'])
def test_device_config_and_argv(device, tmp_path):
    raw = yaml.safe_load(open(PARENT))
    raw['perception']['object_device'] = device
    cfg_path = tmp_path / 'mission.yaml'
    cfg_path.write_text(yaml.safe_dump(raw))
    cfg = load_mission_config(cfg_path)
    assert cfg.perception.object_device == device.lower()
    weights = tmp_path / 'weights'
    weights.write_bytes(b'weights')
    detector = SidecarObjectDetector('python', str(weights), [hashlib.sha256(b'weights').hexdigest()], device=device)
    with patch('uavx.perception.objects.subprocess.Popen', side_effect=OSError('test')) as popen:
        with pytest.raises(ObjectDetectorError):
            detector.initialize()
    argv = popen.call_args.args[0]
    assert argv[argv.index('--device') + 1] == device.lower()


def test_invalid_device_worker_fails_closed():
    class Dummy:
        perception_config = load_mission_config(M001).perception
    Dummy.perception_config.object_device = 'invalid'
    assert SwarmOrchestrator._object_worker(Dummy()) is None


def test_worker_passes_device():
    class Dummy:
        perception_config = load_mission_config(M001).perception
    Dummy.perception_config.object_device = 'cuda'
    with patch('uavx.swarm_orchestrator.SidecarObjectDetector') as detector, \
         patch('uavx.swarm_orchestrator.ObjectDetectionWorker'):
        SwarmOrchestrator._object_worker(Dummy())
    assert detector.call_args.kwargs['device'] == 'cuda'
