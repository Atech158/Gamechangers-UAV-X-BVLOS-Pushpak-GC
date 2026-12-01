"""Offline checks; LAND and subsequent DISARM_DELAY auto-disarm require a SITL rerun."""
import asyncio
from pathlib import Path

import pytest

from uavx.config import load_mission_config
from uavx.flight.ardupilot_async_backend import AsyncArduPilotBackend
from uavx.tests import test_phase1_1_first_flight as first
from uavx.tests import test_phase2d_compliance as compliance
from uavx.tests.test_phase2d_fix_failsafe import HeartbeatConn
import uavx.swarm_orchestrator as orch_mod

ROOT = Path(__file__).resolve().parents[3]
CONFIG = ROOT / 'config/p1_9_resilience.yaml'
OVERLAY = ROOT / 'config/uavsim_link_failsafe_overlay.parm'


def params():
    result = {}
    for line in OVERLAY.read_text().splitlines():
        line = line.split('#', 1)[0].strip()
        if line:
            key, value = line.split()
            result[key] = int(value)
    return result


def test_overlay_configuration_contract():
    cfg, p = load_mission_config(str(CONFIG)), params()
    assert cfg.flight_backend.companion_heartbeat_sysid == p['MAV_GCS_SYSID'] == 250
    if p['FS_GCS_ENABLE'] != 0:
        assert cfg.flight_backend.companion_heartbeat_sysid is not None
        assert cfg.flight_backend.fleet_safety['require_link_failsafe'] is True
    assert cfg.flight_backend.fleet_safety['link_failsafe_drill'] is True
    assert p['FS_GCS_ENABLE'] == 5
    assert p['FS_DR_ENABLE'] == 1
    assert p['FS_OPTIONS'] & 8
    assert p['FS_OPTIONS'] == 24  # no other option is enabled, including RTL alternatives


def test_loaded_config_reaches_real_backend_and_enables_heartbeat(tmp_path, monkeypatch):
    cfg = load_mission_config(str(CONFIG))
    cfg.logging.output_dir = str(tmp_path / 'metrics')
    orch = orch_mod.SwarmOrchestrator(config=cfg, sim_mode='sitl', is_smoke_test=True,
                                      custom_log_dir=str(tmp_path / 'run'), uavsim_manifest=first.manifest(n=1))
    calls = []
    class StopConstruction(Exception):
        pass
    def construct(**kwargs):
        calls.append(kwargs)
        raise StopConstruction
    monkeypatch.setattr(orch_mod, 'AsyncArduPilotBackend', construct)
    with pytest.raises(StopConstruction):
        asyncio.run(orch._initialize_ardupilot_backend())
    iface = compliance.adapter(HeartbeatConn())
    enabled = []
    original = iface.enable_companion_heartbeat
    def enable(sysid):
        enabled.append(sysid)
        original(sysid)
    iface.enable_companion_heartbeat = enable
    kwargs = calls[0]
    kwargs.pop('world_origin_geo', None)
    backend = AsyncArduPilotBackend(**kwargs, interface=iface)
    assert backend.companion_heartbeat_sysid == 250
    assert enabled == [250]


def test_heartbeat_stops_after_supervision_lease_expires():
    conn = HeartbeatConn()
    iface = compliance.adapter(conn)
    iface.enable_companion_heartbeat(load_mission_config(str(CONFIG)).flight_backend.companion_heartbeat_sysid)
    iface.renew_companion_lease()
    iface._maybe_send_companion_heartbeat()
    sent = iface.companion_heartbeats_sent
    assert sent == 1
    iface._companion_lease_until = 0
    iface._companion_hb_last -= 2
    iface._maybe_send_companion_heartbeat()
    assert iface.companion_heartbeats_sent == sent


@pytest.mark.parametrize("rate", [7, 10])
def test_companion_sim_clock_cadence_and_withhold(monkeypatch, rate):
    import uavx.flight.ardupilot_interface as interface_mod

    clock = [0.0]
    monkeypatch.setattr(interface_mod.time, "monotonic", lambda: clock[0])
    iface = compliance.adapter(HeartbeatConn())
    iface.enable_companion_heartbeat(250)
    iface.renew_companion_lease(100)
    sends = []
    for step in range(201):
        clock[0] = step * 0.05
        iface.autopilot_time_s = clock[0] * rate
        before = iface.companion_heartbeats_sent
        iface._maybe_send_companion_heartbeat()
        if iface.companion_heartbeats_sent != before:
            sends.append(iface.autopilot_time_s)
    assert max(b - a for a, b in zip(sends, sends[1:])) <= 1.5
    iface.withhold_companion_heartbeat = True
    clock[0] += 2
    iface.autopilot_time_s += 20
    iface._maybe_send_companion_heartbeat()
    assert iface.companion_heartbeats_sent == len(sends)
    iface.withhold_companion_heartbeat = False
    iface._companion_lease_until = clock[0] - 1
    iface._maybe_send_companion_heartbeat()
    assert iface.companion_heartbeats_sent == len(sends)
