from types import SimpleNamespace

from uavx.flight import ardupilot_interface as module


def test_jittered_poll_at_high_rtf_and_lease_expiry(monkeypatch, caplog):
    clock = [10.0]
    sends = []
    monkeypatch.setattr(module.time, 'monotonic', lambda: clock[0])
    iface = module.ArduPilotFlightInterface('test')
    iface._conn = SimpleNamespace(mav=SimpleNamespace(heartbeat_send=lambda *args: sends.append(clock[0])))
    iface.enable_companion_heartbeat(250)
    iface.renew_companion_lease(10)
    for step in [0, .08, .19, .31, .46, .61, .80, .92, 1.10, 1.25]:
        clock[0] = 10 + step
        iface.autopilot_time_s = step * 5.5
        iface._maybe_send_companion_heartbeat()
    assert len(sends) > 3
    assert max(b - a for a, b in zip(sends, sends[1:])) * 5.5 < 3
    clock[0] = 21
    count = len(sends)
    iface._maybe_send_companion_heartbeat()
    iface._maybe_send_companion_heartbeat()
    assert len(sends) == count
    assert caplog.text.count('WITHHELD') == 1


def test_drill_withhold_stops_sends(monkeypatch):
    monkeypatch.setattr(module.time, 'monotonic', lambda: 10.0)
    sends = []
    iface = module.ArduPilotFlightInterface('test')
    iface._conn = SimpleNamespace(mav=SimpleNamespace(heartbeat_send=lambda *args: sends.append(1)))
    iface.enable_companion_heartbeat(250)
    iface.withhold_companion_heartbeat = True
    iface._maybe_send_companion_heartbeat()
    assert not sends


def test_long_gap_warns_using_audited_timeout(monkeypatch, caplog):
    clock = [0.0]
    monkeypatch.setattr(module.time, 'monotonic', lambda: clock[0])
    iface = module.ArduPilotFlightInterface('test')
    iface._conn = SimpleNamespace(mav=SimpleNamespace(heartbeat_send=lambda *args: None))
    iface.enable_companion_heartbeat(250)
    iface.param_values['FS_GCS_TIMEOUT'] = 5.0
    iface.autopilot_time_s = 0.0
    iface._maybe_send_companion_heartbeat()
    clock[0] = .6
    iface.autopilot_time_s = 3.3
    iface._maybe_send_companion_heartbeat()
    assert 'Companion heartbeat gap' in caplog.text
    assert iface.companion_hb_max_sim_gap >= 3.3
