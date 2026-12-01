"""P1.8 pre-takeoff routing with the actual mission configuration."""
from pathlib import Path

import pytest
import yaml

from uavx.config import load_mission_config
from uavx.flight.relay_plan import assign_roles
from uavx.swarm_orchestrator import FleetRoutePlanningError, SwarmOrchestrator
from uavx.tests.test_phase2f_multi_uav import fleet_manifest

ROOT = Path(__file__).resolve().parents[3]
CONFIG = ROOT / 'config/p1_8_1km_mission.yaml'
PADS = {0: {'spawn': {'enu': [-606., -15., 0.06, 0, 0, 0]}},
        1: {'spawn': {'enu': [-606., -9., 0.06, 0, 0, 0]}}}


def construct(tmp_path, explicit=False):
    cfg = load_mission_config(str(CONFIG))
    cfg.logging.output_dir = str(tmp_path / 'metrics')
    cfg.search.fleet_frame_routes = explicit
    return SwarmOrchestrator(config=cfg, sim_mode='sitl', is_smoke_test=True,
                             custom_log_dir=str(tmp_path / 'run'),
                             uavsim_manifest=fleet_manifest(n=2, overrides=PADS))


def test_real_config_uses_layered_routes_and_one_relay(tmp_path):
    raw = yaml.safe_load(CONFIG.read_text())
    assert 'fleet_frame_routes' not in raw.get('search', {})
    orch = construct(tmp_path)
    assert orch.fleet_frame_routes in (None, {})
    assert orch.fleet_safety_cfg.enforce_min_separation
    relays, searchers = assign_roles(orch.fleet_identities, 1, (-615., 0.))
    assert len(relays) == len(searchers) == 1
    assert orch.search_sweep.relays == 1
    assert orch.altitude_plan.altitude(relays[0].name) == pytest.approx(orch.fleet_safety_cfg.min_layer_alt_m)
    assert yaml.safe_load((ROOT / 'config/p1_8_1km_campaign.yaml').read_text())['campaign']['wave_size'] == 2


def test_explicit_fleet_routes_still_refused(tmp_path):
    with pytest.raises(FleetRoutePlanningError, match='fleet_frame_routes with perception.low_alt_verification is not validated yet'):
        construct(tmp_path, explicit=True)


def test_searcher_layer_and_verification_altitude(tmp_path):
    orch = construct(tmp_path)
    _, searchers = assign_roles(orch.fleet_identities, 1, (-615., 0.))
    search_alt = orch.altitude_plan.altitude(searchers[0].name)
    assert search_alt == pytest.approx(20.0)
    assert orch.perception_config.verify_divert_alt_m <= orch.perception_config.verify_max_alt_m == 16.5
