"""Offline P1.8 configuration and campaign continuity contract."""
from pathlib import Path

import pytest
import yaml

from scripts.run_mission_campaign import campaign_config
from uavx.config import load_mission_config
from uavx.flight.fleet_safety import FleetSafetyConfig
from uavx.flight.search_sweep import SearchSweep
from uavx.mission_campaign import (CampaignState, CampaignVehicle, WaveRequest, WaveResult,
                                   SAFE_RECOVERY, apply_wave, choose_wave, evaluate)

ROOT = Path(__file__).resolve().parents[3]
MISSION = ROOT / 'config/p1_8_1km_mission.yaml'
CAMPAIGN = ROOT / 'config/p1_8_1km_campaign.yaml'


def test_phase_config():
    raw = yaml.safe_load(MISSION.read_text())
    cfg = load_mission_config(str(MISSION))
    assert raw['flight_backend']['search_sweep']['extent'] == [-490.0, -431.0833285746209, -470.0, 470.0]
    assert 'coverage_extent' not in raw['perception']
    sweep = SearchSweep.from_dict(raw['flight_backend']['search_sweep'])
    assert sweep.area({'mission_extent_enu': [-600, 510, -500, 500]}) == (-490.0, -431.0833285746209, -470.0, 470.0)
    assert sweep.area({}) == (-490.0, -431.0833285746209, -470.0, 470.0)
    gf = cfg.safety.geofence
    assert (gf.min_x_m, gf.max_x_m, gf.min_y_m, gf.max_y_m) == (-650, 520, -520, 520)
    assert cfg.gcs.local_x_m == -615 and cfg.gcs.local_y_m == 0
    assert cfg.safety.min_separation_m == 20 and cfg.planner.enforce_plan_budget
    assert cfg.safety.battery.uav_max_flight_time_s == 1200
    assert cfg.safety.battery.critical_rth_percent == 20
    assert cfg.flight_backend.fleet_safety['enforce_min_separation'] is True
    assert not cfg.flight_backend.fleet_safety['prearm_enforce_min_separation']
    assert not cfg.flight_backend.fleet_safety['abort_on_pre_takeoff_telemetry_stale']
    assert FleetSafetyConfig().prearm_enforce_min_separation
    assert FleetSafetyConfig().abort_on_pre_takeoff_telemetry_stale


def test_energy_recharge_and_late_delivery():
    cfg = campaign_config(str(CAMPAIGN), load_mission_config(str(MISSION)))
    assert cfg.endurance_s == 1200 and cfg.usable_per_charge_s == 840
    assert cfg.recharge_full_s > 0 and cfg.last_poi_spawn_s == 1800
    state = CampaignState({'v': CampaignVehicle('v', 1)})
    req = WaveRequest(0, ['v'], [], 0)
    res = WaveResult('DONE', SAFE_RECOVERY, list(range(9)), list(range(9)), 900, {'v': 840})
    assert apply_wave(cfg, state, req, res) is None
    ready = 900 + cfg.turnaround_s + cfg.recharge_full_s
    state.sim_now_s = ready - 0.01
    assert choose_wave(cfg, state) == []
    assert state.vehicles['v'].flown_since_charge_s == 840
    state.sim_now_s = ready
    assert choose_wave(cfg, state) == ['v']
    state.sim_now_s = 1800
    assert evaluate(cfg, state)[0] != 'COMPLETE'
    req = WaveRequest(1, ['v'], list(range(9)), 1800)
    res = WaveResult('DONE', SAFE_RECOVERY, [9], [9], 1850, {'v': 50})
    assert apply_wave(cfg, state, req, res) is None
    assert evaluate(cfg, state)[0] == 'COMPLETE'
    state.sim_now_s = 1799
    assert evaluate(cfg, state)[0] != 'COMPLETE'


def test_wave_and_time_bounds_cannot_report_an_incomplete_campaign_complete():
    """The TEAM safety bounds (max_waves, max_campaign_sim_s) are not an official end time: hitting either one
    with markers still missing must report BUDGET_EXHAUSTED, never COMPLETE, so a campaign cannot be read as a
    pass just because it stopped. Uses the real P1.8 campaign config (max_waves=20, max_campaign_sim_s=3600)."""
    cfg = campaign_config(str(CAMPAIGN), load_mission_config(str(MISSION)))
    state = CampaignState({'v': CampaignVehicle('v', 1)})
    state.delivered = list(range(9))                      # one marker (9) never delivered
    state.waves = [{"index": i} for i in range(cfg.max_waves)]
    state.sim_now_s = cfg.max_campaign_sim_s - 1.0
    verdict, reason = evaluate(cfg, state)
    assert verdict == 'BUDGET_EXHAUSTED' and '9' in reason
    state.waves = []
    state.sim_now_s = cfg.max_campaign_sim_s
    verdict, reason = evaluate(cfg, state)
    assert verdict == 'BUDGET_EXHAUSTED' and '9' in reason
