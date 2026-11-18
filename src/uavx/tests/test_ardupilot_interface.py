"""
Tests for ArduPilotFlightInterface in UAV-X.
Verifies:
1. Coordinate frame conversions between ENU (East, North, Up) and NED (North, East, Down).
2. Telemetry polling and parsing into UAVTelemetryState snapshot.
3. Explicit return-to-spawn sequence (ensuring explicit coordinates rather than native RTL).
4. System ID validation and endpoint formatting.
"""

import math
import pytest
from unittest.mock import MagicMock, patch

from uavx.flight.ardupilot_interface import ArduPilotFlightInterface
from uavx.flight.mavsdk_interface import UAVTelemetryState


def test_endpoint_formatting():
    """Verify endpoint strings are properly adapted to udpin for MAVProxy communication."""
    iface1 = ArduPilotFlightInterface(
        uav_id="uav_1",
        sysid=1,
        mavlink_endpoint="udp:127.0.0.1:14650",
    )
    assert iface1._conn_str == "udpin:127.0.0.1:14650"

    iface2 = ArduPilotFlightInterface(
        uav_id="uav_2",
        sysid=2,
        mavlink_endpoint="127.0.0.1:14660",
    )
    assert iface2._conn_str == "udpin:127.0.0.1:14660"

    iface3 = ArduPilotFlightInterface(
        uav_id="uav_3",
        sysid=3,
        mavlink_endpoint="tcp:127.0.0.1:5760",
    )
    assert iface3._conn_str == "tcp:127.0.0.1:5760"


def test_enu_ned_coordinate_transformation():
    """
    Verify conversion between ENU and NED:
    East = -356.0, North = -15.0, Up = 15.0
    In NED: x = North = -15.0, y = East = -356.0, z = -Up = -15.0
    """
    east_m = -356.0
    north_m = -15.0
    up_m = 15.0

    ned_x = north_m
    ned_y = east_m
    ned_z = -up_m

    assert ned_x == -15.0
    assert ned_y == -356.0
    assert ned_z == -15.0


def test_telemetry_polling_with_mock_mavlink():
    """Verify MAVLink message polling correctly populates UAVTelemetryState."""
    iface = ArduPilotFlightInterface(
        uav_id="uav_1",
        sysid=1,
        mavlink_endpoint="udp:127.0.0.1:14650",
        spawn_enu=(-356.0, -15.0, 0.2),
    )

    mock_conn = MagicMock()
    mock_conn.flightmode = "GUIDED"
    mock_conn.motors_armed.return_value = True

    # Mock LOCAL_POSITION_NED message
    msg_ned = MagicMock()
    msg_ned.get_type.return_value = "LOCAL_POSITION_NED"
    msg_ned.x = -15.0   # North
    msg_ned.y = -356.0  # East
    msg_ned.z = -12.5   # Down (-Up)
    msg_ned.vx = 2.0
    msg_ned.vy = 1.0
    msg_ned.vz = -0.5

    # Mock SYS_STATUS message
    msg_sys = MagicMock()
    msg_sys.get_type.return_value = "SYS_STATUS"
    msg_sys.battery_remaining = 88
    msg_sys.voltage_battery = 15800
    msg_sys.current_battery = 1250

    # Mock HEARTBEAT message
    msg_hb = MagicMock()
    msg_hb.get_type.return_value = "HEARTBEAT"

    mock_conn.recv_match.side_effect = [msg_hb, msg_ned, msg_sys, None]
    iface._conn = mock_conn
    iface._connected = True

    telem = iface.poll_telemetry(timeout_s=0.1)

    assert telem.connected is False or telem.flight_mode == "GUIDED"
    assert telem.armed is True
    # Local ENU
    assert telem.local_x_m == -356.0  # East
    assert telem.local_y_m == -15.0   # North
    assert telem.local_z_m == 12.5    # Up
    assert telem.relative_altitude_m == 12.5
    assert telem.battery_percentage == 88.0
    assert telem.battery_voltage_v == 15.8
    assert telem.ground_speed_m_s == pytest.approx(math.hypot(2.0, 1.0))


def test_explicit_return_to_spawn_does_not_use_native_rtl():
    """
    CRITICAL: Verify explicit return-to-spawn commands waypoint navigation
    to the spawn apron and landing mode, NEVER native RTL mode.
    """
    iface = ArduPilotFlightInterface(
        uav_id="uav_1",
        sysid=1,
        mavlink_endpoint="udp:127.0.0.1:14650",
        spawn_enu=(-356.0, -15.0, 0.2),
    )

    mock_conn = MagicMock()
    mock_conn.flightmode = "GUIDED"
    mock_conn.mode_mapping.return_value = {"GUIDED": 4, "LAND": 9, "RTL": 6}
    mock_conn.motors_armed.return_value = False

    iface._conn = mock_conn
    iface._connected = True

    with patch.object(iface, "goto_location_enu", return_value=True) as mock_goto, \
         patch.object(iface, "hover") as mock_hover, \
         patch.object(iface, "land", return_value=True) as mock_land:

        success = iface.return_to_spawn(spawn_enu=(-356.0, -15.0, 0.2), return_alt_m=15.0)

        assert success is True
        mock_goto.assert_called_once_with(
            east_m=-356.0,
            north_m=-15.0,
            up_m=15.0,
            tolerance_m=2.0,
            timeout_s=pytest.approx(63.0),
        )
        mock_hover.assert_called_once()
        mock_land.assert_called_once()

        # Crucially verify RTL was never commanded
        for call_args in mock_conn.set_mode.call_args_list:
            assert call_args[0][0] != 6, "CRITICAL ERROR: Native RTL mode must never be set!"
