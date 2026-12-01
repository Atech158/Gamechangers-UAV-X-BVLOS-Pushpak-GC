from types import SimpleNamespace

from uavx.swarm_orchestrator import SwarmOrchestrator


def test_warn_verification_and_reservation_use_nominal_route(caplog):
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orch.config = SimpleNamespace(safety=SimpleNamespace(predictive_checks_mode="warn"))
    state = SimpleNamespace(local_x_m=1.0, local_y_m=2.0, relative_altitude_m=3.0)
    orch.drones = {"u1": SimpleNamespace(state=state)}
    assert orch._verification_path("u1", (10.0, 20.0), 15.0, 30.0) == (
        (1.0, 2.0, 3.0), (10.0, 20.0, 15.0))
    assert orch._reserve_airspace("u1", ((1.0, 2.0, 3.0), (10.0, 20.0, 15.0)))
    assert "advisory" in caplog.text
