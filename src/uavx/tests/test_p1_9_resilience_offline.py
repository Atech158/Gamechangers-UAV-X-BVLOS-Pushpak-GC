"""Offline groundwork only: these tests do not establish flight readiness."""
import asyncio
import json

import pytest

from uavx.flight.fleet_safety import assess_battery, BatteryLevel
from uavx.mission_campaign import CampaignConfig, MissionCampaign
from uavx.perception.camera_router import FleetCameraRouter
from uavx.resilience.fault_injection import (FakeWall, camera_frame, degraded_rtf, drop_link,
    frozen_clock, lost_frames, restore_link, stale_battery, telemetry, delay_ack_delivery_until)
from uavx.timebase import SimProgressMonitor
from uavx.tests.test_phase2e_reporting import Net, packet
from uavx.tests.test_phase2d_compliance import adapter, FakeConn


def test_stale_battery_is_unknown():
    assessment = assess_battery(**stale_battery())
    assert assessment.level == BatteryLevel.UNKNOWN and not assessment.valid


def test_foreign_telemetry_is_dropped():
    conn = FakeConn()
    conn.queue.append(telemetry(sysid=42))
    iface = adapter(conn)
    iface.poll_telemetry(timeout_s=0.1)
    assert iface.foreign_messages == 1
    assert iface.foreign_detail[(42, 1, "HEARTBEAT", "TELEMETRY_OTHER_SYSID")] == 1


def test_partition_holds_then_delivers():
    net = Net({"U1": (-300.0, 0.0, 20.0)})
    p, blob = packet()
    drop_link(net.relay, "U1", net.relay.gcs_id)
    net.link.submit(p, blob, net.t)
    net.run(1.0)
    assert not net.gcs.is_confirmed(p.packet_id)
    assert net.link.stats()["undelivered_at_source"] == 1
    restore_link(net.relay, "U1", net.relay.gcs_id)
    net.run(2.0)
    assert net.gcs.is_confirmed(p.packet_id)
    assert len(net.gcs.reports) == 1
    assert sum(r.evidence_received for r in net.gcs.receipts) == 1


def test_delayed_evidence_ack_retries():
    net = Net({"U1": (-300.0, 0.0, 20.0)},
              message_filter=delay_ack_delivery_until(105.0, lambda: net.t))
    p, blob = packet()
    net.link.submit(p, blob, net.t)
    net.run(3.0)
    assert net.link.stats()["acknowledged"] == 0
    net.run(8.0)
    assert net.gcs.is_confirmed(p.packet_id) and net.link.stats()["acknowledged"] == 1
    assert net.link.stats()["resends"] >= 1


def test_camera_loss_and_foreign_frame():
    wall = FakeWall()
    router = FleetCameraRouter({"u1": "/u1/camera"}, no_stream_after_wall_s=2, wall=wall)
    assert router.route([camera_frame()])
    assert not router.route([camera_frame(uav_id="other", seq=2, stamp_s=2)])
    assert router.unknown_vehicle_frames == 1
    assert lost_frames(router, wall, 2) == "STREAM_LOST"


def test_rtf_and_frozen_sim_clock_are_distinguished():
    m = SimProgressMonitor(floor_rtf=0.1, crawl_window_wall_s=10, hang_after_wall_s=20)
    assert degraded_rtf(m) == "CRAWLING"
    assert frozen_clock(m, 20) == "HUNG"


def test_wave_exception_stops_and_records(tmp_path):
    async def crash(request):
        raise RuntimeError("injected wave crash")
    path = tmp_path / "campaign.json"
    campaign = MissionCampaign(CampaignConfig(), [("u1", 1)], crash, record_path=path)
    result = asyncio.run(campaign.run())
    assert result["verdict"] == "STOPPED_UNSAFE"
    assert "injected wave crash" in json.loads(path.read_text())["detail"]


def test_blocked_safety_tick_has_independent_recovery():
    import time
    from uavx.resilience.safety_watchdog import SafetyTickWatchdog
    async def run():
        calls = []
        watchdog = SafetyTickWatchdog(asyncio.get_running_loop(), lambda: calls.append("recovery"),
                                      lambda: calls.append("fallback"), .05, .3)
        watchdog.start()
        time.sleep(.12)  # blocks the safety tick and the event loop
        await asyncio.sleep(.08)
        watchdog.stop()
        assert calls == ["recovery"]
        assert not watchdog.thread.is_alive()
    asyncio.run(run())


def test_watchdog_healthy_and_blocked_loop():
    import time
    from uavx.resilience.safety_watchdog import SafetyTickWatchdog
    async def run():
        calls = []
        watchdog = SafetyTickWatchdog(asyncio.get_running_loop(), lambda: calls.append("recovery"),
                                      lambda: calls.append("fallback"), .05, .05)
        watchdog.start()
        for _ in range(8):
            await asyncio.sleep(.02)
            watchdog.heartbeat()
        assert calls == []
        time.sleep(.2)
        assert calls == ["fallback"]
        await asyncio.sleep(.02)
        watchdog.stop()
        assert calls == ["fallback", "recovery"]
        assert not watchdog.thread.is_alive()
    asyncio.run(run())


def test_orchestrator_blocked_tick_requests_recovery_once():
    import time
    from types import SimpleNamespace
    from uavx.swarm_orchestrator import SwarmOrchestrator
    async def run():
        calls = []
        orch = SimpleNamespace(_hop_safety_task=None, _safety_watchdog=None,
                               flight_profile=SimpleNamespace(safety_tick_wall_s=.02),
                               safety_watchdog_threshold_s=.05, safety_watchdog_grace_s=.3,
                               _safety_tick_hang_recovery=lambda: calls.append("recovery"),
                               _safety_tick_hang_fallback=lambda: calls.append("fallback"))
        async def tick():
            time.sleep(.12)
        orch._hop_safety_tick = tick
        orch._hop_safety_loop = lambda: SwarmOrchestrator._hop_safety_loop(orch)
        SwarmOrchestrator._start_hop_safety(orch)
        await asyncio.sleep(.16)
        await SwarmOrchestrator._stop_hop_safety(orch)
        assert calls == ["recovery"]
        assert orch._safety_watchdog is None
    asyncio.run(run())


def test_watchdog_fallback_uses_serialized_safe_landing():
    from concurrent.futures import ThreadPoolExecutor
    from types import SimpleNamespace
    from uavx.swarm_orchestrator import SwarmOrchestrator
    calls = []
    state = SimpleNamespace(flight_mode="GUIDED", armed=True, relative_altitude_m=10,
                            local_x_m=0, local_y_m=0)
    iface = SimpleNamespace(telemetry=state, position_received=True,
                            set_mode=lambda mode, timeout_s: calls.append(mode))
    executor = ThreadPoolExecutor(max_workers=1)
    drone = SimpleNamespace(iface=iface, state=state, safe_landing_zone=SimpleNamespace(contains=lambda x, y: True),
                            _executor=executor, rts_requested=False)
    orch = SimpleNamespace(drones={"u1": drone}, vehicle_outcomes={}, failsafe_supervisors={})
    SwarmOrchestrator._safety_tick_hang_fallback(orch)
    executor.shutdown(wait=True)
    assert calls == ["LAND"] and drone.rts_requested
    orch.drones["u2"] = drone
    SwarmOrchestrator._safety_tick_hang_fallback(orch)
    assert calls == ["LAND"]  # fleet separation cannot be supervised while the loop is blocked


@pytest.mark.parametrize("failure", [True, False])
def test_reporting_cannot_block_safety(failure):
    import time
    from types import SimpleNamespace
    from uavx.swarm_orchestrator import SwarmOrchestrator
    async def run():
        calls = []
        def report():
            if failure:
                raise RuntimeError("report failure")
            time.sleep(2)
        orch = SimpleNamespace(reporting=object(), reporting_tick_errors=0, _reporting_tick=report)
        task = asyncio.create_task(SwarmOrchestrator._reporting_loop(orch))
        await asyncio.sleep(.02)
        orch.reporting = None  # prevent another reporting tick while exercising safety
        start = time.monotonic()
        from uavx.safety.failsafe_policy import FailsafeAction
        async def dispatch(uav, action, owner):
            calls.append(action)
            return True
        orch._dispatch = dispatch
        orch._guidance_suspended = set()
        orch._hop_emergency_landing = {}
        orch._hop_safety_event = lambda *args, **kwargs: None
        decision = SimpleNamespace(action=FailsafeAction.FORCED_LAND, events=[], detail="critical")
        drone = SimpleNamespace(rts_requested=False)
        orch.landing_scheduler = None
        try:
            await SwarmOrchestrator._apply_hop_failsafe(orch, "u1", drone, decision, False)
            assert time.monotonic() - start < .1 and calls == ["forced_land"]
        finally:
            orch.reporting = None
            task.cancel()
        await asyncio.gather(task, return_exceptions=True)
        if getattr(orch, "_reporting_worker", None):
            while not orch._reporting_worker.done():
                await asyncio.sleep(.05)
            await asyncio.gather(orch._reporting_worker, return_exceptions=True)
        orch._reporting_executor.shutdown(wait=False)
    asyncio.run(run())


@pytest.mark.xfail(strict=True, reason="P1.9 GAP: mission-process death recovery requires external autopilot failsafe verification")
def test_process_death_has_verified_external_recovery():
    assert hasattr(MissionCampaign, "verified_process_death_recovery")


def test_campaign_persists_unconfirmed_before_wave_and_refuses_restart(tmp_path):
    from uavx.mission_campaign import resume_campaign, CampaignResumeError
    path = tmp_path / "campaign.json"
    async def interrupted(request):
        record = json.loads(path.read_text())
        assert record["in_flight_unconfirmed"] == request.vehicles
        raise SystemExit("process death")
    cfg = CampaignConfig()
    campaign = MissionCampaign(cfg, [("u1", 1)], interrupted, record_path=path)
    with pytest.raises(SystemExit):
        asyncio.run(campaign.run())
    assert json.loads(path.read_text())["in_flight_unconfirmed"] == ["u1"]
    with pytest.raises(CampaignResumeError, match="unconfirmed vehicles"):
        resume_campaign(path, cfg, [("u1", 1)], interrupted)


@pytest.mark.parametrize("mode", ["loss", "delay"])
def test_ack_fault_retries_are_idempotent(mode):
    net = Net({"U1": (-300.0, 0.0, 20.0)})
    attempts = []
    def channel(packet_id, now):
        attempts.append(now)
        if mode == "loss":
            return None if len(attempts) <= 2 else 0.0
        return 6.0
    from uavx.reporting.link import ReportLink
    from uavx.tests.test_phase2e_reporting import CLOCK, GCS
    net.link = ReportLink(net.relay, net.gcs, lambda: net.pos, GCS, reference=CLOCK, ack_channel=channel)
    p, blob = packet()
    net.link.submit(p, blob, net.t)
    net.run(12)
    assert net.link.stats()["acknowledged"] == 1
    assert net.link.stats()["resends"] >= 1
    assert net.gcs.is_confirmed(p.packet_id)
    assert len(net.gcs.reports) == 1
    assert sum(r.evidence_received for r in net.gcs.receipts) == 1
    assert net.gcs.duplicate_reports > 0


def test_resume_preserves_unresolved_and_delivered_and_rejects_clock_regression(tmp_path):
    from uavx.mission_campaign import resume_campaign, CampaignResumeError, WaveResult
    path = tmp_path / "record.json"
    seen = []
    async def first(req):
        return WaveResult("OPERATOR_SIGINT", "CONFIRMED_LANDED_DISARMED", [1], [1, 2], 900, {}, {},
                          unresolved=[{"marker_id": 2, "position": [0, 0], "detected_at_s": 800}])
    cfg = CampaignConfig()
    fleet = [("u1", 1), ("u2", 2), ("u3", 3), ("u4", 4)]
    asyncio.run(MissionCampaign(cfg, fleet, first, record_path=path).run())
    async def second(req):
        seen.append(req)
        return WaveResult("OPERATOR_SIGINT", "CONFIRMED_LANDED_DISARMED", [2], [2], 1000, {}, {})
    resumed = resume_campaign(path, cfg, fleet, second)
    assert list(resumed.state.unresolved) == [2]
    result = asyncio.run(resumed.run())
    assert seen[0].known_reported_marker_ids == [1] and seen[0].sim_now_s == 900
    assert result["delivered_marker_ids"] == [1, 2] and result["unresolved"] == {}
    record = json.loads(path.read_text())
    record["sim_now_s"] = 100
    path.write_text(json.dumps(record))
    with pytest.raises(CampaignResumeError, match="clock"):
        resume_campaign(path, cfg, fleet, second)


def test_blind_wave_is_not_credited_and_next_plan_recovers_lane():
    from uavx.coverage_history import CoverageHistory
    from uavx.flight.search_sweep import SearchSweep, footprint_m
    from uavx.mission_campaign import WaveResult, wave_result_from_summary
    from uavx.tests.test_phase2h_5_coverage import AREA, PAD, lane
    seen = []
    async def run_wave(req):
        seen.append(req)
        if req.index == 0:
            # The sweep records the failed lane in legs, never in observed_lanes.
            summary = {"termination_reason": "SEARCH_COMPLETE", "fleet_diagnostics": {
                "safety_timeline": {"recovery_status": "CONFIRMED_LANDED_DISARMED"},
                "autopilot_time_boot_end_s": {"v0": 900},
                "search": {"legs": {"v0": {"lanes_not_imaged": ["blind"]}},
                           "observed_lanes": [lane("v0", -205, 100, 200)]}}}
            return wave_result_from_summary(summary, req.vehicles)
        history = CoverageHistory.from_dict(req.coverage_history)
        half = min(footprint_m(20)) / 2
        assert history.lane_last_seen(-235, -100, 100, half) is None
        waypoints = SearchSweep().lanes(AREA, 20, PAD,
            lambda x, y0, y1, alt: history.lane_last_seen(x, y0, y1, half))
        assert any(x == -235 for x, _ in waypoints)
        return WaveResult("OPERATOR_SIGINT", "CONFIRMED_LANDED_DISARMED", [], [], 1800, {}, {},
                          observed_lanes=[lane("v2", -235, 1000, 1100)])
    cfg = CampaignConfig.from_dict({"coverage_cell_m": 30})
    fleet = [(f"v{i}", i + 1) for i in range(4)]
    record = asyncio.run(MissionCampaign(cfg, fleet, run_wave, search_extent=AREA).run())
    assert record["waves"][1]["coverage_lanes_merged"] == 1
