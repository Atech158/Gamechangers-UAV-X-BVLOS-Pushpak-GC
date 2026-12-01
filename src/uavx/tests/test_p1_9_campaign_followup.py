import asyncio
from pathlib import Path

import yaml

from uavx.mission_campaign import CampaignConfig, MissionCampaign, WaveResult, SAFE_RECOVERY


def test_baseline_schedules_all_ten_without_recharge():
    settings = yaml.safe_load(Path('config/campaign_default.yaml').read_text())['campaign']
    cfg = CampaignConfig.from_dict({**settings, 'wave_size': 3, 'recharge_full_s': 0})
    seen = []
    async def run_wave(req):
        seen.append(req)
        return WaveResult('SEARCH_COMPLETE', SAFE_RECOVERY, [], [], req.sim_now_s + 900, {}, {})
    result = asyncio.run(MissionCampaign(cfg, [(f'v{i}', i + 1) for i in range(10)], run_wave).run())
    assert [len(r.vehicles) for r in seen] == [3, 3, 3, 1]
    assert {v for r in seen for v in r.vehicles} == {f'v{i}' for i in range(10)}
    assert all(r.sim_now_s < cfg.max_campaign_sim_s for r in seen)
    assert not cfg.recharge_enabled and result['verdict'] == 'BUDGET_EXHAUSTED'


def test_complete_requires_all_used_and_precedes_no_expired_watchdog():
    from uavx.mission_campaign import CampaignState, CampaignVehicle, evaluate
    cfg = CampaignConfig()
    state = CampaignState({'a': CampaignVehicle('a', 1, sorties=1), 'b': CampaignVehicle('b', 2)},
                          delivered=list(cfg.marker_ids), sim_now_s=1800)
    assert evaluate(cfg, state)[0] != 'COMPLETE'
    state.vehicles['b'].sorties = 1
    state.sim_now_s = cfg.max_campaign_sim_s
    assert evaluate(cfg, state)[0] == 'BUDGET_EXHAUSTED'


def test_camera_gap_is_not_credited_across_campaign_waves():
    from types import SimpleNamespace
    from uavx.coverage_history import CoverageHistory
    from uavx.flight.search_sweep import SearchSweep, footprint_m
    from uavx.swarm_orchestrator import SwarmOrchestrator
    from uavx.tests.test_phase2h_5_coverage import AREA, PAD, lane

    clock = SimpleNamespace(sim_elapsed_s=100.0)
    camera = SimpleNamespace(_camera_watch_from=0.0, mission_clock=clock, drones={'v0': object()},
        _camera_gaps={}, _camera_last_sim={}, reporting=object(), CAMERA_STALE_SIM_S=3.0,
        _camera_event=lambda *args: None)
    SwarmOrchestrator._camera_health(camera, [])
    assert not SwarmOrchestrator._camera_ok_between(camera, 'v0', 10, 100)
    async def run_wave(req):
        if req.index == 0:
            observed = []
            if SwarmOrchestrator._camera_ok_between(camera, 'v0', 10, 100):
                observed.append(lane('v0', -235, 10, 100))
            return WaveResult('SEARCH_COMPLETE', SAFE_RECOVERY, [], [], 900, {}, {}, observed_lanes=observed)
        history = CoverageHistory.from_dict(req.coverage_history)
        half = min(footprint_m(20)) / 2
        assert history.lane_last_seen(-235, -100, 100, half) is None
        plan = SearchSweep().lanes(AREA, 20, PAD,
            lambda x, y0, y1, alt: history.lane_last_seen(x, y0, y1, half))
        assert any(x == -235 for x, _ in plan)
        return WaveResult('OPERATOR_SIGINT', SAFE_RECOVERY, [], [], 1800, {}, {},
                          observed_lanes=[lane(req.vehicles[0], -235, 1000, 1100)])
    cfg = CampaignConfig.from_dict({'coverage_cell_m': 30})
    result = asyncio.run(MissionCampaign(cfg, [(f'v{i}', i + 1) for i in range(4)], run_wave,
                                         search_extent=AREA).run())
    assert result['waves'][0]['coverage_lanes_merged'] == 0
    assert result['waves'][1]['coverage_lanes_merged'] == 1
