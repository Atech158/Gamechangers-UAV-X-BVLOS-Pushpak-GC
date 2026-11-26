from uavx.competition import apply_evaluation_params, load_evaluation_params
from uavx.config import load_mission_config
from uavx.flight.airspace_reservation import AirspaceReservations
from uavx.swarm_orchestrator import SwarmOrchestrator
from uavx.tests.test_phase1_1_first_flight import ONE
from types import SimpleNamespace


def scenario(separation=20, stale=False, traffic_y=0):
    reservations = AirspaceReservations(separation, 1, 5)
    traffic = reservations.make(((50, -50 + traffic_y, 20), (50, 50 + traffic_y, 20)), 0)
    assert reservations.grant('b', traffic, {})
    approach = reservations.make(((0, 0, 20), (100, 0, 10), (100, 0, 20)), 0,
                                 verification=True, dwell_s=10)
    return reservations, approach, reservations.grant('a', approach, {'a': True, 'b': not stale}, verification=True)


def test_crossing_and_stale_reservations_deny():
    assert not scenario()[2]
    assert not scenario(stale=True, traffic_y=200)[2]


def test_strict_search_reservations_deny_crossing_until_release():
    manager = AirspaceReservations(20, 1, 5, separate_search=True)
    first = manager.make(((0, 0, 20), (100, 0, 20)), 0)
    second = manager.make(((50, -50, 20), (50, 50, 20)), 0)
    assert manager.grant('a', first, {})
    assert not manager.grant('b', second, {'a': True, 'b': True})
    manager.release('a')
    assert manager.grant('b', second, {'b': True})


def test_clear_approach_and_future_traffic_are_reserved_until_release():
    manager, _, granted = scenario(traffic_y=200)
    assert granted
    crossing = manager.make(((50, -50, 20), (50, 50, 20)), 100)
    assert not manager.grant('b', crossing, {'a': True, 'b': True})
    manager.release('a')
    assert manager.grant('b', crossing, {'b': True})


def test_evaluation_r_safe_changes_reservation(tmp_path):
    cfg = load_mission_config(ONE)
    params = tmp_path / 'params.yaml'
    def permitted(value):
        params.write_text(f'R_SAFE: {value}\nR_COMM: 100\nT_MAX_BATTERY: 20\n')
        apply_evaluation_params(load_evaluation_params(params), cfg)
        return scenario(cfg.safety.min_separation_m, traffic_y=75)[2]
    assert permitted(20)
    assert not permitted(30)


def test_orchestrator_respects_committed_segment_and_telemetry():
    cfg = load_mission_config(ONE)
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orch.config, orch.perception_config = cfg, cfg.perception
    def drone(x, y):
        return SimpleNamespace(state=SimpleNamespace(local_x_m=x, local_y_m=y,
                                                     relative_altitude_m=20, armed=True))
    orch.drones = {'a': drone(0, 0), 'b': drone(50, -50)}
    freshness = {'a': True, 'b': True}
    orch._positions_fresh = lambda ids: {u: freshness[u] for u in ids}
    assert orch._reserve_airspace('b', ((50, -50, 20), (50, 50, 20)))
    approach = ((0, 0, 20), (100, 0, 10), (100, 0, 20))
    assert not orch._reserve_airspace('a', approach, verification=True)
    freshness['b'] = False
    assert not orch._reserve_airspace('a', ((0, 0, 20), (0, 0, 10)), verification=True)
