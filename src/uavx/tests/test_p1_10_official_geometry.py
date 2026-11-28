"""Fail-closed P1.10 checks using the official generator's apron geometry."""
import pytest

from uavx.config import load_mission_config
from uavx.swarm_orchestrator import SwarmOrchestrator
from uavx.tests.test_phase2f_multi_uav import fleet_manifest


def official_manifest(n):
    # pushpak_webots.manifest.pad_positions: six pads per row, second row west.
    manifest = fleet_manifest(n=n)
    manifest['gcs']['pose_enu'][0] = -615.0
    manifest['roi'] = {'size_m': [1000, 1000], 'mission_extent_enu': [-500, 500, -500, 500]}
    for i, vehicle in enumerate(manifest['vehicles']):
        vehicle['spawn']['enu'][:2] = [-606.0 - (i // 6) * 6.0, -15.0 + (i % 6) * 6.0]
    return manifest


@pytest.mark.parametrize('n,relays,extent', [
    (3, 1, [-600, -400, -60, 60]),
    (10, 2, [-600, -400, -60, 60]),
    (10, 2, [-500, 500, -500, 500]),
])
def test_official_apron_routes_are_refused(n, relays, extent, tmp_path):
    cfg = load_mission_config('config/p1_10_ten_uav_1km.yaml')
    cfg.flight_backend.fleet_safety.update(staged_departure=False, departure='staged_holds')
    cfg.flight_backend.uavsim_vehicles = ','.join(map(str, range(1, n + 1)))
    cfg.flight_backend.search_sweep.update(relays=relays, extent=extent)
    cfg.logging.output_dir = str(tmp_path / 'metrics')
    with pytest.raises(ValueError, match='routes violate separation 22 m'):
        SwarmOrchestrator(config=cfg, sim_mode='sitl', is_smoke_test=True,
                          custom_log_dir=str(tmp_path / 'run'), uavsim_manifest=official_manifest(n))
