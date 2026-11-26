import asyncio
import json

import pytest

from uavx.competition import apply_evaluation_params, load_evaluation_params
from uavx.config import load_mission_config
from uavx.mission_campaign import CampaignConfig, CampaignResumeError, MissionCampaign, resume_campaign
from uavx.relay.relay_manager import RelayManager
from uavx.reporting.link import ReportLink, ReportLinkConfig
from uavx.tests.test_phase2e_reporting import CLOCK, GCS, Net, packet


def test_competition_reporting_uses_loaded_range(tmp_path, monkeypatch):
    path = tmp_path / 'params.yaml'
    path.write_text('R_COMM: 75\nR_SAFE: 25\nT_MAX_BATTERY: 15\n')
    mission = load_mission_config()
    apply_evaluation_params(load_evaluation_params(path), mission)
    relay = RelayManager(mission)
    net = Net({'U1': (GCS[0] + 76, GCS[1], GCS[2])})
    from types import SimpleNamespace
    from uavx.swarm_orchestrator import SwarmOrchestrator, FLIGHT_BACKEND_ARDUPILOT
    import uavx.swarm_orchestrator as module
    captured = []
    class Service:
        def __init__(self, relay_arg, positions, gcs, run_dir, extent, config, **kwargs):
            captured.append(ReportLink(relay_arg, net.gcs, positions, gcs, config, reference=CLOCK))
        def close(self):
            pass
    class Receiver:
        def __init__(self, **kwargs):
            pass
        def start(self):
            raise OSError('socket deliberately disabled in test')
    monkeypatch.setattr(module, 'MissionReportingService', Service)
    monkeypatch.setattr(module, 'FrameReceiver', Receiver)
    from uavx.config import PerceptionConfig
    perception = PerceptionConfig()
    perception.camera_pipeline_enabled = True
    orch = SimpleNamespace(perception_config=perception, flight_backend=FLIGHT_BACKEND_ARDUPILOT,
        uavsim_manifest=None, config=mission, relay_manager=relay, _reporting_positions=lambda: net.pos,
        flight_logger=SimpleNamespace(run_dir=tmp_path), known_reported_marker_ids=[], _object_worker=lambda: None,
        search_sweep=None, fleet_identities=[], uavsim_vehicles=[])
    SwarmOrchestrator._start_detection_reporting(orch)
    link = captured[0]
    link.gcs_position = GCS
    assert relay.find_route_to_gcs('U1', graph=link._graph(link._positions()))
    assert link._route_from('U1', link._positions()) is None
    net.pos['U1'] = (GCS[0] + 75, GCS[1], GCS[2])
    assert link._route_from('U1', link._positions()) == ['U1', relay.gcs_id]


def test_interrupted_wave_receipts_and_recovery(tmp_path):
    path = tmp_path / 'campaign.json'
    cfg = CampaignConfig()
    fleet = [('u1', 1)]
    async def crash(req):
        raise RuntimeError('interrupted')
    campaign = MissionCampaign(cfg, fleet, crash, record_path=path)
    campaign.state.sim_now_s = 100
    campaign.state.unresolved = {1: {'position': None}, 2: {'position': None}}
    asyncio.run(campaign.run())
    with pytest.raises(CampaignResumeError, match='unconfirmed vehicles'):
        resume_campaign(path, cfg, fleet, crash, gcs_received_marker_ids=[1])
    resumed = resume_campaign(path, cfg, fleet, crash, gcs_received_marker_ids=[1], recovery_confirmed=True)
    assert resumed.state.delivered == [1] and list(resumed.state.unresolved) == [2]
    assert resumed.state.sim_now_s == 100
    net = Net({'U1': (-300., 0., 20.)})
    p, blob = packet()
    net.gcs.on_report(p, 100)
    net.gcs.on_report(p, 101)
    assert len(net.gcs.reports) == 1 and net.gcs.duplicate_reports == 1


def test_ack_cancels_retry_already_in_network():
    net = Net({'U1': (-300., 0., 20.)})
    p, blob = packet()
    net.link.submit(p, blob, net.t)
    while not net.gcs.is_confirmed(p.packet_id):
        net.run(.05)
    # The ACK is pending: a timeout can already have queued another copy.
    net.link._resend(p.packet_id, net.t, False)
    assert net.link.resends_total == 1
    net.run(2)
    assert net.gcs.duplicate_reports == 0 and net.link.stats()['acknowledged'] == 1


def test_marker_only_lane_is_replanned():
    from uavx.coverage_history import CoverageHistory
    from uavx.flight.search_sweep import SearchSweep
    from uavx.mission_campaign import WaveRequest, WaveResult, apply_wave
    from uavx.tests.test_phase2h_5_coverage import AREA, PAD, HW20, lane
    cfg = CampaignConfig.from_dict({'coverage_cell_m': 30})
    async def unused(req):
        raise AssertionError('not called')
    campaign = MissionCampaign(cfg, [('v0', 1)], unused, search_extent=AREA)
    h = campaign.state.coverage
    h.credit_lane(-235, -100, 100, HW20, 10)
    observed = lane('v0', -235, 100, 200)
    observed['coverage_kind'] = 'MARKER_ONLY'
    req = WaveRequest(0, ['v0'], [], 0)
    res = WaveResult('SEARCH_COMPLETE', 'CONFIRMED_LANDED_DISARMED', [], [], 300, {}, {}, [observed])
    assert apply_wave(cfg, campaign.state, req, res) is None
    assert campaign.state.waves[0]['marker_only_lanes'] == [observed]
    history = CoverageHistory.from_dict(h.to_dict())
    assert history.lane_last_seen(-235, -100, 100, HW20) is None
    waypoints = SearchSweep().lanes(AREA, 20, PAD, lambda x, y0, y1, alt: history.lane_last_seen(x, y0, y1, HW20))
    assert any(x == -235 for x, _ in waypoints)
