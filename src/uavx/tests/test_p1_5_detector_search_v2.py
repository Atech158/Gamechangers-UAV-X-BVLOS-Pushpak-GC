from pathlib import Path

import pytest
import yaml

from uavx.config import load_mission_config
from uavx.perception.objects import SidecarObjectDetector

ROOT = Path(__file__).resolve().parents[3]


def test_blind_config_and_validation_calibration():
    path = ROOT / 'config/p1_5_detector_search_v2.yaml'
    raw = yaml.safe_load(path.read_text())
    cfg = load_mission_config(str(path))
    p = cfg.perception
    assert p.object_imgsz == 960
    assert [p.object_survivor_conf] + [p.object_conf] * 4 == [0.25] * 5
    assert p.diag_frame_log_enabled and p.object_detection_enabled
    assert raw['points_of_interest'] == []
    assert 'extent' not in raw['flight_backend']['search_sweep']
    assert 'coverage_extent' not in raw['perception']
    assert 'harness' not in path.read_text().lower().replace('no harness', '')
    assert 15 < cfg.flight_backend.fleet_safety['base_layer_alt_m'] < 25


def test_detector_image_size_validation_and_default():
    assert SidecarObjectDetector('python', 'weights', []).imgsz == 640
    assert SidecarObjectDetector('python', 'weights', [], imgsz=960).imgsz == 960
    for value in (0, 641, True):
        with pytest.raises(ValueError):
            SidecarObjectDetector('python', 'weights', [], imgsz=value)


def test_configured_size_reaches_sidecar_process(tmp_path):
    import hashlib
    import json
    import sys

    weights = tmp_path / 'weights'
    weights.write_bytes(b'weights')
    script = tmp_path / 'sidecar.py'
    script.write_text('import json, sys\nfrom pathlib import Path\n'
                      'Path(__file__).with_name("args.json").write_text(json.dumps(sys.argv))\n'
                      'print(json.dumps({"names": {"0":"survivor", "1":"wreckage", '
                      '"2":"tent", "3":"supply_crate", "4":"signal_fire"}}), flush=True)\n'
                      'sys.stdin.read()\n')
    detector = SidecarObjectDetector(sys.executable, str(weights), [hashlib.sha256(b'weights').hexdigest()],
                                     script=str(script), imgsz=960)
    try:
        detector.initialize()
        args = json.loads((tmp_path / 'args.json').read_text())
        assert args[args.index('--imgsz') + 1] == '960'
    finally:
        detector.shutdown()


def test_v2_only_changes_documented_detector_settings():
    import copy

    original = yaml.safe_load((ROOT / 'config/p1_5_detector_search.yaml').read_text())
    v2 = yaml.safe_load((ROOT / 'config/p1_5_detector_search_v2.yaml').read_text())
    expected = copy.deepcopy(original)
    expected['mission']['name'] = 'Phase1_5_OneUAV_Detector_Search_V2'
    expected['perception']['object_survivor_conf'] = 0.25
    expected['perception']['object_imgsz'] = 960
    # P1.5-1UAV-DETECTOR-05 fix: object classes verify/report independent of any ArUco marker. Opt-in, so only v2
    # turns it on; code defaults stay off (config.py PerceptionConfig.object_report_enabled = False).
    expected['perception']['object_report'] = {
        'enabled': True, 'min_observations': 3, 'min_class_share': 0.6, 'min_mean_confidence': 0.3,
    }
    # DETECTOR-05 TASK 2: 600.0 was a tighter cap than the existing endurance/landing-reserve math already
    # allowed (~840 s); 800.0 uses more of that already-safe margin without touching any reserve or battery
    # parameter. See the comment beside it in the v2 file.
    expected['flight_backend']['search_sweep']['max_search_sim_s'] = 800.0
    assert v2 == expected
