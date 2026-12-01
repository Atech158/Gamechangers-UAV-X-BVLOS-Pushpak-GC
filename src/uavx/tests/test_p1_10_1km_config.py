"""Offline configuration contract and the outstanding fail-closed fleet gate."""
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml

from uavx.config import load_mission_config
from uavx.flight.fleet_safety import FleetSafetyConfig
from uavx.flight.search_sweep import SearchSweep
from uavx.swarm_orchestrator import SwarmOrchestrator

CONFIG = Path(__file__).resolve().parents[3] / 'config/p1_10_full_campaign.yaml'


def test_campaign_geometry_and_safety():
    raw = yaml.safe_load(CONFIG.read_text())
    cfg = load_mission_config(str(CONFIG))
    assert cfg.flight_backend.uavsim_vehicles == ','.join(map(str, range(1, 11)))
    assert 'extent' not in raw['flight_backend']['search_sweep']
    assert 'coverage_extent' not in raw['perception']
    sweep = SearchSweep.from_dict(raw['flight_backend']['search_sweep'])
    assert sweep.area({'mission_extent_enu': [-600, 510, -500, 500]}) == (-600, 510, -500, 500)
    with pytest.raises(ValueError, match='no search area'):
        sweep.area({})
    gf = cfg.safety.geofence
    assert (gf.min_x_m, gf.max_x_m, gf.min_y_m, gf.max_y_m) == (-650, 520, -520, 520)
    assert cfg.gcs.local_x_m == -615
    assert cfg.safety.min_separation_m == 20
    assert cfg.safety.battery.critical_rth_percent == 20
    assert cfg.planner.enforce_plan_budget is True
    assert cfg.perception.camera_pipeline_enabled and cfg.perception.low_alt_verification
    assert cfg.perception.aruco_dict_name == 'DICT_4X4_50'
    assert cfg.search.fleet_frame_routes and sweep.relays == 2
    flags = cfg.flight_backend.fleet_safety
    assert flags['prearm_enforce_min_separation'] is False
    assert flags['abort_on_pre_takeoff_telemetry_stale'] is False
    defaults = FleetSafetyConfig()
    assert defaults.prearm_enforce_min_separation is True
    assert defaults.abort_on_pre_takeoff_telemetry_stale is True
    assert flags['enforce_min_separation'] is True


def test_fleet_verification_is_rejected_before_planning():
    cfg = load_mission_config(str(CONFIG))
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    with pytest.raises(ValueError, match='fleet_frame_routes with perception.low_alt_verification is not validated'):
        orch._plan_fleet_frame_routes(cfg, SimpleNamespace(search_sweep=cfg.flight_backend.search_sweep))


def test_fanout_constructor_cannot_bypass_low_altitude_gate():
    from uavx.tests.test_fanout_launch import shifted_world_manifest

    cfg = load_mission_config(str(CONFIG))
    cfg.flight_backend.fleet_safety['departure'] = 'fanout'
    with pytest.raises(ValueError, match='fleet_frame_routes with perception.low_alt_verification is not validated'):
        SwarmOrchestrator(cfg, flight_backend='ardupilot', uavsim_manifest=shifted_world_manifest(),
                          uavsim_vehicles='1,2,3,4,5,6,7,8,9,10')
