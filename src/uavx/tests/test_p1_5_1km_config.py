"""Offline contract for the P1.5 1 km configuration."""
from pathlib import Path

from uavx.config import load_mission_config

CONFIG = Path(__file__).resolve().parents[3] / 'config/p1_5_detector_search.yaml'


def test_p1_5_1km_yaml_uses_manifest_origin():
    cfg = load_mission_config(str(CONFIG))
    assert cfg.flight_backend.local_frame == 'manifest_origin'
    assert cfg.flight_backend.fleet_safety['enforce_min_separation'] is True
