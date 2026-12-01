"""Connection stream requests and real telemetry freshness, without a simulator."""
from types import SimpleNamespace
from unittest.mock import MagicMock

from pymavlink import mavutil

from uavx.flight.ardupilot_interface import ArduPilotFlightInterface


def message(kind, **fields):
    return SimpleNamespace(get_type=lambda: kind, get_srcSystem=lambda: 2,
                           get_srcComponent=lambda: 1, **fields)


def connect(monkeypatch, messages):
    conn = MagicMock()
    conn.flightmode = "STABILIZE"
    conn.motors_armed.return_value = False
    conn.wait_heartbeat.return_value = message("HEARTBEAT")
    conn.recv_match.side_effect = [*messages, None]
    monkeypatch.setattr(mavutil, "mavlink_connection", lambda *args, **kwargs: conn)
    iface = ArduPilotFlightInterface("uav_2", sysid=2, mavlink_endpoint="tcp:127.0.0.1:5770")
    assert iface.connect()
    return iface, conn


def test_connect_requests_streams_and_receives_telemetry(monkeypatch):
    iface, conn = connect(monkeypatch, [
        message("GLOBAL_POSITION_INT", lat=100000000, lon=200000000, alt=1000, relative_alt=0, hdg=0),
        message("LOCAL_POSITION_NED", x=0, y=0, z=-0.19, vx=0, vy=0, vz=0, time_boot_ms=1000),
        message("GPS_RAW_INT", fix_type=6, satellites_visible=10),
        message("ATTITUDE", roll=0.1, pitch=0.2, yaw=0.3),
        message("SYS_STATUS", battery_remaining=100, voltage_battery=12000, current_battery=100),
    ])
    conn.mav.request_data_stream_send.assert_called_once_with(2, 1, mavutil.mavlink.MAV_DATA_STREAM_ALL, 4, 1)
    calls = [call.args for call in conn.mav.command_long_send.call_args_list]
    assert {args[4]: args[5] for args in calls} == {
        33: 200000, 24: 500000, 30: 200000, 32: 200000,
        0: 1000000, 1: 1000000, 245: 1000000, 158: 200000, 285: 200000,
    }
    assert all(args[:4] == (2, 1, mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0) for args in calls)
    assert all(iface.rx_age_s(kind) is not None for kind in ("position", "global_position", "gps", "attitude", "battery"))
    assert iface.telemetry.gps_fix_type == "FIX_6"
    assert iface.telemetry.battery_percentage == 100
    assert iface.telemetry.roll_deg != 0


def test_unsolicited_heartbeat_and_landed_state_do_not_create_position(monkeypatch):
    iface, _ = connect(monkeypatch, [message("HEARTBEAT"), message("EXTENDED_SYS_STATE", landed_state=1)])
    assert iface.rx_age_s("heartbeat") is not None
    assert iface.rx_age_s("position") is None
    assert not iface.position_received
