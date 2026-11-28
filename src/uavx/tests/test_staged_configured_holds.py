from types import SimpleNamespace as NS

import pytest

from uavx.flight.fleet_safety import FleetSafetyConfig, VehicleIdentity
from uavx.swarm_orchestrator import SwarmOrchestrator


@pytest.mark.parametrize('second, expected', [((40, 60), None), ((40, 30), 'hold:'),
                                              ((40, 120), 'outside geofence'), (None, 'staged geometry invalid')])
def test_configured_holds_use_measured_margin_and_fail_closed(monkeypatch, second, expected):
    import uavx.swarm_orchestrator as module
    import uavx.flight.staged_geometry as geometry
    import uavx.flight.staged_measurement as measurement

    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orch.fleet_identities = [VehicleIdentity('a', 1, (0, 0)), VehicleIdentity('b', 2, (0, 60))]
    orch.parked_identities = []
    points = {'1': (40, 0)}
    if second is not None:
        points['2'] = second
    orch.fleet_safety_cfg = FleetSafetyConfig(staged_departure=True, holding_points=points,
        a_min_mps2=2.916, processing_delay_s=0.000773, command_response_latency_s=0.595728,
        telemetry_age_max_s=0.019411, position_uncertainty_m=1.5, tracking_error_m=0.429252,
        hold_drift_m=5.630234)
    orch.altitude_plan = NS(altitudes={'a': 20, 'b': 20})
    orch._active_vehicle_ids = lambda: ['a', 'b']
    orch.drones = {name: NS(state=NS()) for name in ('a', 'b')}
    fence = NS(min_x_m=-100, max_x_m=100, min_y_m=-100, max_y_m=100)
    orch.config = NS(safety=NS(min_separation_m=20, max_flight_speed_mps=5, geofence=fence),
                     flight_backend=NS(speed_command_margin_mps=0.2), fleet=[],
                     planner=NS(enforce_plan_budget=False))
    orch._altitude_ceiling = lambda cfg: 40
    orch.perception_config = NS(camera_pipeline_enabled=False)
    orch.fleet_connection_verified = True
    orch.safety_timeline = {}
    orch.staged_holding_points = {'stale': (1, 1)}
    monkeypatch.setattr(module, 'plan_launch', lambda *args, **kwargs: NS(waves=[], problems=[]))
    monkeypatch.setattr(module, 'fleet_preflight', lambda **kwargs: [])
    monkeypatch.setattr(measurement, 'validate_measurement', lambda *args: [])
    def no_fan(*args, **kwargs):
        pytest.fail('configured holds must never be replaced by a generated fan')
    monkeypatch.setattr(geometry, 'generate_staged_holding', no_fan)

    failures = orch._run_fleet_preflight()
    if expected is None:
        assert not failures
        assert orch.staged_holding_points == {'a': points['1'], 'b': points['2']}
        assert orch.safety_timeline['staged_geometry']['required_m'] == pytest.approx(38.4, abs=0.01)
    else:
        assert any(expected in problem for problem in failures)
        assert orch.staged_holding_points == {}
