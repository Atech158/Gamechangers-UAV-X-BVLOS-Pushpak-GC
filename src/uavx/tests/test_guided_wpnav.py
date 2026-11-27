"""Offline coverage for GUIDED wp_nav configuration and position target caching."""
import asyncio

import pytest

from uavx.tests.test_phase2d_compliance import FakeConn, FakeMsg, ConfigFakeAdapter, adapter, make_vehicle
from uavx.flight.ardupilot_async_backend import AsyncArduPilotBackend


@pytest.fixture(autouse=True)
def fast_params(monkeypatch):
    import uavx.flight.ardupilot_interface as mod
    monkeypatch.setattr(mod, "PARAM_REPLY_WALL_S", 0.01)


def conn_with_options(options):
    return FakeConn(params={"WP_SPD": 4.8, "WP_SPD_UP": 2.5, "WP_SPD_DN": 1.5,
                            "GUID_OPTIONS": options})


def test_set_verified_preserves_other_bits():
    conn = conn_with_options(5)
    result = adapter(conn).configure_speed_limits(4.8)
    assert result.ok and result.guid_options_status == "SET_VERIFIED"
    assert (result.guid_options_before, result.guid_options_after) == (5, 69)
    assert ("param_set", "GUID_OPTIONS", 69) in conn.sent


def test_already_set_is_not_written():
    conn = conn_with_options(69)
    result = adapter(conn).configure_speed_limits(4.8)
    assert result.ok and result.guid_options_status == "ALREADY_SET"
    assert not [m for m in conn.sent if m[0] == "param_set"]


def test_rejected_options_prevent_takeoff():
    conn = conn_with_options(5)
    conn.echo_override = 5
    result = adapter(conn).configure_speed_limits(4.8)
    assert not result.ok and result.guid_options_status == result.status == "REJECTED"
    fake = ConfigFakeAdapter(result)
    backend = AsyncArduPilotBackend(make_vehicle(), interface=fake, speed_margin_mps=0.2)
    assert asyncio.run(backend.takeoff(15)) is False
    assert not fake.takeoff_called


def test_unsupported_options_continue_with_warning(caplog):
    conn = FakeConn(params={"WP_SPD": 4.8, "WP_SPD_UP": 2.5, "WP_SPD_DN": 1.5})
    result = adapter(conn).configure_speed_limits(4.8)
    assert result.ok and result.guid_options_status == "UNSUPPORTED"
    assert "GUID_OPTIONS: UNSUPPORTED" in caplog.text


def test_options_not_written_if_armed_during_read():
    conn = conn_with_options(0)
    iface = adapter(conn)
    read = iface._read_param
    def arm_during_read(name):
        value = read(name)
        if name == "GUID_OPTIONS":
            iface._telemetry.armed = True
        return value
    iface._read_param = arm_during_read
    result = iface.configure_speed_limits(4.8)
    assert not result.ok and result.guid_options_status == "REJECTED"
    assert not [m for m in conn.sent if m[0] == "param_set"]


def test_target_dedup_changes_and_mode_transition():
    conn = FakeConn()
    iface = adapter(conn)
    assert iface.send_position_target_enu(1, 2, 20, 10)
    assert [m[0] for m in conn.sent] == ["setpoint", "command"]
    assert iface.send_position_target_enu(1.01, 2, 20, 10)
    assert len([m for m in conn.sent if m[0] == "setpoint"]) == 1
    assert iface.send_position_target_enu(1.2, 2, 20, 10)
    assert iface.send_position_target_enu(1.2, 2, 20, 11)
    assert len([m for m in conn.sent if m[0] == "setpoint"]) == 3
    for mode in ("LOITER", "GUIDED"):
        conn.flightmode = mode
        conn.queue.append(FakeMsg("HEARTBEAT"))
        iface.poll_telemetry()
    assert iface.send_position_target_enu(1.2, 2, 20, 11)
    assert [m[0] for m in conn.sent][-2:] == ["setpoint", "command"]
    assert len([m for m in conn.sent if m[0] == "setpoint"]) == 4
