from docker.panel import IdleOrchestrator
from uavx.disturbance.console_app import DisturbanceConsole


def test_idle_panel_is_labelled_and_has_no_flights(tmp_path):
    panel = DisturbanceConsole(IdleOrchestrator(), str(tmp_path))
    assert panel.orch._mission_phase == "IDLE_NO_MISSION"
    assert panel.orch.drones == {}
    assert (tmp_path / "demo1" / "console_token").read_text() == panel.token
