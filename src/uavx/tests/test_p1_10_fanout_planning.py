"""Offline fan-out and holding-origin route planning on the official apron."""
from types import SimpleNamespace

import pytest

from uavx.config import load_mission_config
from uavx.swarm_orchestrator import SwarmOrchestrator
from uavx.tests.test_p1_10_official_geometry import official_manifest


def make_plan(path, n, tmp_path):
    cfg = load_mission_config(path)
    cfg.logging.output_dir = str(tmp_path / 'metrics')
    orch = SwarmOrchestrator(cfg, flight_backend='ardupilot', uavsim_manifest=official_manifest(n),
                             uavsim_vehicles=','.join(map(str, range(1, n + 1))),
                             custom_log_dir=str(tmp_path / 'run'))
    for v in orch.fleet_identities:
        orch.drones[v.name] = SimpleNamespace(state=SimpleNamespace(battery_percentage=100., armed=False, in_air=False),
                                              iface=SimpleNamespace(_target_system=v.sysid))
    orch.fleet_connection_verified = True
    return orch


def test_smoke_plan_proves_both_legs_and_budget(tmp_path):
    orch = make_plan('config/p1_10_smoke_minimal.yaml', 3, tmp_path)
    assert orch._run_fleet_preflight() == []
    timeline = orch.safety_timeline
    assert timeline['fanout_launch']['passed']
    proof = timeline['fanout_fleet_routes']
    assert proof['passed'] and proof['start'] == 'holding'
    assert proof['required_separation_m'] == 22
    assert proof['route_separation_validation'] == 'passed'
    assert proof['interrupted_return_validation'] == proof['relay_plan'] == proof['plan_budget'] == 'passed'
    assert len(timeline['departure_budget']) == 3
    assert all(x['limiting'] is None and x['planned_search_s'] > 0 for x in timeline['departure_budget'].values())
    routes = orch.fleet_frame_routes
    assert len(routes['relay_plan'].searchers) == 2 and len(routes['relay_plan'].relay_of) == 1
    assert all(tuple(route[0]) == tuple(route[-1]) == tuple(orch.staged_holding_points[name])
               for name, route in routes['routes'].items())
    assert all(tuple(entry.trajectory.points[-1].position[:2]) == tuple(routes['routes'][name][0])
               for name, entry in orch.fanout_schedule.items())
    assert not routes['dropped_searchers']


def test_ten_vehicle_current_extent_warns_after_fanout_proof(tmp_path, caplog):
    orch = make_plan('config/p1_10_ten_uav_1km.yaml', 10, tmp_path)
    failures = orch._run_fleet_preflight()
    assert orch.safety_timeline['fanout_launch']['passed']
    assert failures == []
    assert 'fanout fleet routes: area too narrow for separated strips' in caplog.text
    assert orch.safety_timeline['fanout_fleet_routes']['passed'] is False
    assert orch.fleet_frame_routes is None


def test_route_failure_cannot_reuse_previous_plan(tmp_path, monkeypatch, caplog):
    orch = make_plan('config/p1_10_smoke_minimal.yaml', 3, tmp_path)
    assert not orch._run_fleet_preflight()
    def refuse(*args, **kwargs):
        raise ValueError('injected route refusal')
    monkeypatch.setattr(orch, '_plan_fleet_frame_routes', refuse)
    assert not orch._run_fleet_preflight()
    assert 'fanout fleet routes: injected route refusal' in caplog.text
    assert orch.fleet_frame_routes is None
    assert not orch.safety_timeline['fanout_fleet_routes']['passed']


def test_fanout_failure_warns_and_continues(tmp_path, monkeypatch, caplog):
    orch = make_plan('config/p1_10_smoke_minimal.yaml', 3, tmp_path)
    assert not orch._run_fleet_preflight()
    monkeypatch.setattr(orch, '_plan_fanout_departure', lambda *args: ['fanout: injected refusal'])
    failures = orch._run_fleet_preflight()
    assert not failures
    assert 'fanout: injected refusal' in caplog.text
    assert 'fanout fleet routes: complete fanout schedule required' in caplog.text
    assert orch.fleet_frame_routes is not None
    assert not orch.safety_timeline['fanout_fleet_routes']['passed']
    assert 'fanout_launch' not in orch.safety_timeline


def test_low_alt_gate_still_refuses_fanout(tmp_path):
    cfg = load_mission_config('config/p1_10_smoke_minimal.yaml')
    cfg.perception.low_alt_verification = True
    with pytest.raises(ValueError, match='fleet_frame_routes with perception.low_alt_verification'):
        SwarmOrchestrator(cfg, flight_backend='ardupilot', uavsim_manifest=official_manifest(3),
                          uavsim_vehicles='1,2,3', custom_log_dir=str(tmp_path / 'run'))


def test_non_fanout_warns_for_official_pad_routes(tmp_path, caplog):
    cfg = load_mission_config('config/p1_10_smoke_minimal.yaml')
    cfg.flight_backend.fleet_safety.update(staged_departure=False, departure='staged_holds')
    cfg.flight_backend.search_sweep['extent'] = [-600, -400, -60, 60]
    SwarmOrchestrator(cfg, flight_backend='ardupilot', uavsim_manifest=official_manifest(3),
                      uavsim_vehicles='1,2,3', custom_log_dir=str(tmp_path / 'run'))
    assert 'routes clearance' in caplog.text


def test_smoke_plan_relay_connectivity_is_full_and_lanes_are_real(tmp_path):
    """The planned search path (hold -> lanes -> hold) for every searcher stays inside relay
    reach the whole time: connected_fraction == 1.0, not the 0%/43% the pre-fix [-550,-490,40,160]
    extent gave 115+ m from the GCS. Each searcher also gets >= 2 real, footprint-spaced lanes
    (not the degenerate single lane that reports 0 m spacing)."""
    from uavx.flight.relay_plan import connectivity_profile

    orch = make_plan('config/p1_10_smoke_minimal.yaml', 3, tmp_path)
    assert orch._run_fleet_preflight() == []
    fr = orch.fleet_frame_routes
    relay = fr['relay_plan']
    assert relay is not None and len(relay.searchers) == 2
    g = orch.config.gcs
    gcs = (float(g.local_x_m), float(g.local_y_m), float(g.local_z_m))
    for name in relay.searchers:
        route = fr['routes'][name]
        pad, waypoints = route[0], route[1:-1]
        lanes = fr['lanes'][name]
        assert len(lanes) >= 2
        spacing = {tuple(round(c, 2) for c in a) for a, _ in lanes}
        assert len(spacing) == len(lanes)          # each lane at a distinct, non-degenerate position
        profile = connectivity_profile(pad, waypoints, fr['altitude_m'], gcs, relay.stations,
                                       relay.safe_range_m, 5.0, pad=pad, gcs_safe_range_m=relay.gcs_safe_range_m)
        assert profile.connected_fraction == 1.0, (name, profile)
        assert profile.longest_disconnected_m == 0.0


def test_smoke_old_station_lane_clearance_warns_and_continues(tmp_path, caplog):
    orch = make_plan('config/p1_10_smoke_minimal.yaml', 3, tmp_path)
    orch.config.flight_backend.search_sweep.update(extent=[-588., -508., -20., 0.], overlap=0.2)
    failures = orch._run_fleet_preflight()
    assert not failures
    assert 'predicted station-lane clearance' in caplog.text


def test_smoke_fixed_markers_inside_lane_camera_footprints(tmp_path):
    from uavx.flight.search_sweep import footprint_m

    orch = make_plan('config/p1_10_smoke_minimal.yaml', 3, tmp_path)
    assert orch._run_fleet_preflight() == []
    fr = orch.fleet_frame_routes
    extent = orch.config.flight_backend.search_sweep['extent']
    radius = min(footprint_m(fr['altitude_m'])) / 2
    lanes = [segment for segments in fr['lanes'].values() for segment in segments]
    for x, y in [(-570, -8), (-520, -12), (-568, -17)]:
        assert extent[0] <= x <= extent[1] and extent[2] <= y <= extent[3]
        assert any(abs(x - a[0]) <= radius and min(a[1], b[1]) <= y <= max(a[1], b[1])
                   for a, b in lanes)
