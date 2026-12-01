import math

from uavx.tests.test_phase2c_guarded_rts import KinematicAutopilot, SPAWN
from uavx.tests.test_p1_8_1km_config import MISSION, CAMPAIGN
from scripts.run_mission_campaign import campaign_config
from uavx.config import load_mission_config
from uavx.mission_campaign import (CampaignState, CampaignVehicle, WaveRequest, WaveResult,
                                   SAFE_RECOVERY, apply_wave, MissionCampaign, resume_campaign)


def test_campaign_records_first_heading_and_resumes(tmp_path):
    cfg = campaign_config(str(CAMPAIGN), load_mission_config(str(MISSION)))
    c = MissionCampaign(cfg, [('v', 1)], None, record_path=tmp_path / 'record.json')
    req = WaveRequest(0, ['v'], [], 0)
    result = WaveResult('DONE', SAFE_RECOVERY, [], [], 100, {'v': 10}, launch_headings={'v': 91.2})
    apply_wave(cfg, c.state, req, result)
    c._save()
    resumed = resume_campaign(tmp_path / 'record.json', cfg, [('v', 1)], None)
    assert resumed.state.vehicles['v'].launch_heading_deg == 91.2
    apply_wave(cfg, resumed.state, WaveRequest(1, ['v'], [], 100),
               WaveResult('DONE', SAFE_RECOVERY, [], [], 200, {'v': 10}, launch_headings={'v': 200}))
    assert resumed.state.vehicles['v'].launch_heading_deg == 91.2


def test_pad_heading_before_land_and_timeout(caplog):
    caplog.set_level("INFO")
    for succeed in (True, False):
        ap = KinematicAutopilot(enu=(SPAWN[0], SPAWN[1], 20))
        ap.land_heading_deg = 90
        ap.attitude_yaw_deg = 200
        ap.rx_age_s = lambda _: 0
        calls = []
        original = ap.send_position_target_enu
        def send(x, y, z, yaw=None):
            calls.append((ap.sim, yaw, ap.mode))
            if yaw is not None and succeed:
                ap.attitude_yaw_deg = yaw
            return original(x, y, z, yaw)
        ap.send_position_target_enu = send
        start = ap.sim
        result = ap.make().run()
        assert result.ok and 'LAND' in ap.mode_requests
        yaw_calls = [c for c in calls if c[1] is not None]
        assert yaw_calls and yaw_calls[0][2] == 'GUIDED'
        assert ap.sim - start >= (0 if succeed else 20)
    assert 'LAND-HEADING target=90.0' in caplog.text


def test_emergency_does_not_align():
    ap = KinematicAutopilot(enu=(SPAWN[0], SPAWN[1], 20))
    ap.land_heading_deg = 90
    calls = []
    original = ap.send_position_target_enu
    ap.send_position_target_enu = lambda x, y, z, yaw=None: (calls.append(yaw), original(x, y, z, yaw))[1]
    ap.make()._forced_descent('test')
    assert not calls


def test_takeoff_leaves_yaw_unspecified():
    from types import SimpleNamespace
    from uavx.flight.ardupilot_interface import ArduPilotFlightInterface
    iface = ArduPilotFlightInterface('v')
    sent = []
    iface._conn = SimpleNamespace(mav=SimpleNamespace(command_long_send=lambda *args: sent.append(args)))
    iface._telemetry.armed = True
    iface._telemetry.relative_altitude_m = 20
    iface._require_lease = lambda _: None
    iface.poll_telemetry = lambda **_: None
    assert iface.takeoff(20)
    assert math.isnan(sent[0][7])  # MAV_CMD_NAV_TAKEOFF param 4: retain heading
