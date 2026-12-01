import asyncio
import json

import pytest

from uavx.competition import apply_evaluation_params, load_evaluation_params
from uavx.config import load_mission_config
from uavx.mission_campaign import CampaignConfig, CampaignResumeError, MissionCampaign, resume_campaign
from uavx.relay.relay_manager import RelayManager
from uavx.reporting.link import ReportLink, ReportLinkConfig
from uavx.tests.test_phase2e_reporting import CLOCK, GCS, Net, packet
from uavx.tests.test_phase2f_1c0_safety import at_phase, fakes, safe, set_battery  # noqa: F401  (fixture)
from uavx.tests.test_phase2f_multi_uav import fleet_fake  # noqa: F401  (fixture)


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


# ----------------------------------------------------------------------------------------------------------- item B
def test_recovery_preempts_pending_relay_reassignment_and_search_dispatch(safe, tmp_path, monkeypatch):
    """2H-6 relay failure (a reassignment decision becomes pending) and 2F-1c0 battery-critical recovery (needs_recovery)
    land while a relay reassignment and V0's own next search leg are both still in flight. _hop_safety_task is its own
    asyncio task, started before SEARCH and polled on its own clock, independently of the search/relay gather; the stop
    it requests therefore does not wait for either piece of pending work. And because ConnectivityMonitor.relay_recovery's
    candidate pool already excludes an inactive vehicle (connectivity_monitor.py: `samples[n].active`), the vehicle that
    needs recovery never takes on relay duty or a new search leg afterwards. Legs are held in flight (never SafeFake's
    usual instant teleport) so the independent hop-safety and connectivity ticks get real wall-clock turns before
    anything "arrives" - the same technique test_phase2h_6_connectivity.py uses for its own relay-reassignment test."""
    from uavx.tests.test_phase2f_1b2_short_hop import calls_of
    from uavx.tests.test_phase2h_1b_relay_mission import fast as relay_fast, relay_orch, run as relay_run
    from uavx.tests.test_phase2h_6_connectivity import fly_until

    V0, V1, V2 = ("ardupilot_iris_gimbal_0", "ardupilot_iris_gimbal_1", "ardupilot_iris_gimbal_2")

    def conf(c):
        relay_fast()(c)
        c.flight_backend.connectivity = {"relay_replacement": "nearest_searcher"}
    orch = relay_orch(tmp_path, conf, manifest_n=3, vehicles="3")
    fly_until(safe, monkeypatch, lambda: orch._mission_phase != "SEARCH" or bool(orch._hop_recovery_required))

    search_gotos = []

    def act(o):
        search_gotos.append(len(calls_of(fakes(safe)[V0], "goto_location")))
        safe.ages.__setitem__(3, {"position": 20.0})      # V2 (relay, sysid 3) link lost: a reassignment is pending
        set_battery(1, 5.0)(o)                            # V0 (sysid 1) battery critical: needs recovery
    fired = at_phase(orch, "SEARCH", act)
    recover = orch._recover_fleet_staggered

    async def link_restored_then_recover(*a, **kw):
        safe.ages.pop(3, None)
        return await recover(*a, **kw)
    orch._recover_fleet_staggered = link_restored_then_recover
    relay_run(orch)
    assert fired
    res = orch.search_result
    # the recovery command was issued without waiting for the pending relay reassignment or search leg to resolve
    assert orch._hop_recovery_required.get(V0) == "BATTERY_CRITICAL_BATTERY"
    assert res["legs"][V0]["outcome"] == "SUSPENDED"
    assert res["legs"][V0]["reached"] < res["legs"][V0]["total"]
    # V0 never got a new relay or search dispatch after the fault: its very first (still in-flight) leg is the last one
    assert len(calls_of(fakes(safe)[V0], "goto_location")) <= search_gotos[0] + 1
    assert all(r["vehicle"] != V0 for r in res.get("relay_reassignments", []))         # never took relay duty either
    assert orch.safety_timeline["recovery_status"] == "LANDED_DISARMED_OPERATOR_INTERVENTION_REQUIRED"


# ----------------------------------------------------------------------------------------------------------- item D
def test_object_detector_failure_mid_sweep_marks_remaining_lanes_marker_only(safe, tmp_path, monkeypatch):
    """swarm_orchestrator's own coverage-kind wiring (the `credit()` closure in _run_search_sweep): once
    ObjectDetectionWorker.health stops reporting READY, every lane credited from then on is MARKER_ONLY, and
    mission_campaign.apply_wave must not fold those lanes into the coverage history. The worker double flips health
    deterministically on the count of lanes already observed (no real detector thread or camera transport: those are
    covered separately in test_phase2g_3_camera_e2e.py); _camera_ok_between is stubbed True so every lane is credited,
    isolating the coverage-kind classification from the (separately tested) camera-freshness gate."""
    from uavx.flight.search_sweep import footprint_m
    from uavx.mission_campaign import CampaignConfig, MissionCampaign, WaveRequest, WaveResult, apply_wave
    from uavx.tests.test_phase2g_1_search_sweep import V0, fast as search_fast, run as search_run, search_orch

    class FlippingWorker:
        def __init__(self, host, flip_after):
            self.host, self.flip_after = host, flip_after

        @property
        def health(self):
            n = len(self.host.search_result.get("observed_lanes", []))
            return "READY" if n < self.flip_after else "FAILED"

    def cam(c):
        search_fast()(c)
        c.perception.camera_pipeline_enabled = True
        c.perception.camera_frame_port = 0
    import uavx.swarm_orchestrator as module
    class Receiver:
        def __init__(self, **kwargs):
            pass
        def start(self):
            pass
        def stop(self):
            pass
    monkeypatch.setattr(module, "FrameReceiver", Receiver)
    orch = search_orch(tmp_path, cam)
    monkeypatch.setattr(orch, "_camera_ok_between", lambda u, a, b: True)
    at_phase(orch, "HOLD", lambda o: setattr(o.reporting, "object_worker", FlippingWorker(o, 2)))
    search_run(orch)
    lanes = orch.search_result["observed_lanes"]
    assert len(lanes) == 4
    assert [l["coverage_kind"] for l in lanes] == ["OBJECTS_AND_MARKERS", "OBJECTS_AND_MARKERS",
                                                    "MARKER_ONLY", "MARKER_ONLY"]
    cfg = CampaignConfig.from_dict({"coverage_cell_m": 30})

    async def unused(req):
        raise AssertionError("not called")
    campaign = MissionCampaign(cfg, [(V0, 1)], unused, search_extent=orch.config.perception.coverage_extent)
    req = WaveRequest(0, [V0], [], 0)
    sim_end = max(l["t_end_abs"] for l in lanes) + 10.0
    res = WaveResult("SEARCH_COMPLETE", "CONFIRMED_LANDED_DISARMED", [], [], sim_end, {}, {}, lanes)
    assert apply_wave(cfg, campaign.state, req, res) is None
    assert campaign.state.waves[0]["coverage_lanes_merged"] == 2
    assert len(campaign.state.waves[0]["marker_only_lanes"]) == 2
    for l in lanes[2:]:
        hw = min(footprint_m(l["alt"])) / 2.0
        assert campaign.state.coverage.lane_last_seen(l["x"], l["y0"], l["y1"], hw) is None
