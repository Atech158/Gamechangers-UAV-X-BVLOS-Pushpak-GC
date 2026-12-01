"""Exercise the actual MAVLink receive path with independently controlled clocks."""
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

from uavx.flight.ardupilot_interface import ArduPilotFlightInterface


def msg(kind, **fields):
    return SimpleNamespace(get_type=lambda: kind, get_srcSystem=lambda: 2,
                           get_srcComponent=lambda: 1, **fields)


@pytest.fixture
def link(monkeypatch):
    clock = [100.0]
    monkeypatch.setattr('uavx.flight.ardupilot_interface.time.monotonic', lambda: clock[0])
    iface = ArduPilotFlightInterface('uav', sysid=2)
    conn = MagicMock()
    conn.flightmode = 'GUIDED'
    conn.motors_armed.return_value = False
    iface._conn = conn

    def receive(*messages):
        conn.recv_match.side_effect = [*messages, None]
        iface.poll_telemetry()

    def position(boot):
        return msg('LOCAL_POSITION_NED', time_boot_ms=int(boot * 1000),
                   x=0, y=0, z=0, vx=0, vy=0, vz=0)

    return clock, iface, receive, position


def test_low_rtf_and_dead_link(link):
    clock, iface, receive, position = link
    receive(position(10), msg('HEARTBEAT'))
    for i in range(1, 6):
        clock[0] += 1.3
        receive(position(10 + i * .2))
        assert iface.rx_age_s('heartbeat') <= 5
        assert iface.rx_age_s('position') <= 5
    assert clock[0] - iface._rx_monotonic['heartbeat'] > 5
    receive(msg('HEARTBEAT'))
    clock[0] += 5.01
    assert iface.rx_age_s('heartbeat') > 5
    assert iface.rx_age_s('position') > 5


def test_heartbeat_stall_with_advancing_clock(link):
    clock, iface, receive, position = link
    receive(position(10), msg('HEARTBEAT'))
    for i in range(1, 7):
        clock[0] += 1
        receive(position(10 + i))
    assert iface.rx_age_s('heartbeat') > 5


def test_missing_or_stalled_clock_fails_closed(link):
    clock, iface, receive, position = link
    receive(msg('HEARTBEAT'))
    clock[0] += 6
    receive(msg('HEARTBEAT'))
    clock[0] += 6
    assert iface.rx_age_s('heartbeat') > 5
    receive(position(10), msg('HEARTBEAT'))
    clock[0] += 1
    receive(position(11))
    clock[0] += 5.1
    receive(position(11))
    assert iface.rx_age_s('heartbeat') > 5
