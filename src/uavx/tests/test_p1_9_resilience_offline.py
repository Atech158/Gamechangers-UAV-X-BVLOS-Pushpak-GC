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


@pytest.mark.xfail(strict=True, reason="P1.9 GAP: independent safety-tick hang watchdog and aircraft recovery not established")
def test_blocked_safety_tick_has_independent_recovery():
    # A frozen simulation clock monitor requires the caller to run; it cannot detect a blocked caller.
    assert hasattr(SimProgressMonitor, "independent_tick_watchdog")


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
