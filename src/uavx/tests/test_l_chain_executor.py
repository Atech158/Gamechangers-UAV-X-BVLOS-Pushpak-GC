"""Offline checks for the configuration and ordered-recovery primitives."""
import pytest
import yaml

from uavx.config import load_mission_config
from uavx.strategy.l_chain import ordered_rotation_decision


def test_chain_config_loads():
    cfg = load_mission_config('config/l_chain_14uav.yaml')
    assert cfg.strategy.name == 'l_chain'
    assert cfg.gcs.comm_range_m == 100
    assert len(cfg.flight_backend.uavsim_vehicles.split(',')) == 14
    assert cfg.l_chain.recovery_inflation == 1.35


@pytest.mark.parametrize('section,key,value', [
    ('l_chain', 'altitude_m', 40), ('l_chain', 'max_speed_mps', 5.01),
    ('l_chain', 'sweep_speed_mps', 3.2), ('l_chain', 'recovery_inflation', 1.34),
    ('safety', 'min_separation_m', 19.9), ('flight_backend', 'uavsim_vehicles', ','.join(map(str, range(15)))),
])
def test_rejects_unsafe_chain_config(tmp_path, section, key, value):
    with open('config/l_chain_14uav.yaml') as f:
        raw = yaml.safe_load(f)
    raw[section][key] = value
    p = tmp_path / 'config.yaml'
    p.write_text(yaml.safe_dump(raw))
    with pytest.raises(ValueError, match='unsafe l_chain'):
        load_mission_config(p)


def test_queue_uses_worst_live_airtime_and_inflated_queue():
    decision = ordered_rotation_decision([100, 200, 300], [10, 20, 30], 100, 1200, .25, .20)
    assert decision.action == 'sweep'
    assert decision.remaining_s == pytest.approx(900 - 60 - 1.35 * 230 - 300)
    later = ordered_rotation_decision([100, 200, 600], [10, 20, 30], 100, 1200, .25, .20)
    assert later.action == 'recover'
    assert ordered_rotation_decision([100, 200, 600], [10, 20, 30], 100, 1200, .25, .20, in_transit=True).action == 'wait'


def test_conservative_fourteen_vehicle_queue_is_infeasible():
    decision = ordered_rotation_decision([0] * 14, [0] * 14, 130, 1200, .25, .20)
    assert decision.action == 'recover'
    assert decision.remaining_s == pytest.approx(840 - 1.35 * 13 * 130)


def test_individual_deadline_overrides_order_and_late_queue_starts_rotation():
    from uavx.flight.chain_executor import select_rotation
    args = dict(cycle_s=130, endurance_s=1200, reserve_fraction=.25, critical_fraction=.20)
    late_queue = select_rotation([0] * 14, [0] * 14, **args)
    assert (late_queue.index, late_queue.reason) == (0, 'ordered')
    urgent = select_rotation([0, 840, 0], [0, 0, 0], **args)
    assert (urgent.index, urgent.reason) == (1, 'individual_deadline')
    assert select_rotation([0, 0], [0, 0], in_transit=True, **args).index is None


def test_measured_separation_and_root_extent_reachability():
    from uavx.flight.chain_executor import measured_separation_holds, root_can_reach_extent
    holds, minimum = measured_separation_holds([(0, 0, 0), (0, 0, 19), (100, 0, 0)], 20)
    assert holds == {0, 1}
    assert minimum == 19
    assert not root_can_reach_extent((-615, 0, 1.5), (-500, 500, -500, 500), 25, 100)
    with pytest.raises(ValueError):
        measured_separation_holds([(float('nan'), 0, 0)], 20)


def test_cycle_estimate_is_positive(tmp_path):
    with open('config/l_chain_14uav.yaml') as f:
        raw = yaml.safe_load(f)
    raw['l_chain']['rotation_cycle_estimate_s'] = 0
    path = tmp_path / 'config.yaml'
    path.write_text(yaml.safe_dump(raw))
    with pytest.raises(ValueError, match='unsafe l_chain'):
        load_mission_config(path)


def test_fourteen_slots_include_geofenced_corridor_root():
    import math
    from uavx.coordinates import local_xy_to_gps
    from uavx.flight.mavsdk_interface import UAVTelemetryState
    from uavx.safety.safety_monitor import SafetyMonitor
    from uavx.strategy.l_chain import ChainGeometry

    cfg = load_mission_config('config/l_chain_14uav.yaml')
    monitor = SafetyMonitor(cfg.safety)

    def allowed(p):
        lat, lon = local_xy_to_gps(p[0], p[1])
        state = UAVTelemetryState('test', in_air=True, latitude_deg=lat, longitude_deg=lon,
                                  local_x_m=p[0], local_y_m=p[1], relative_altitude_m=p[2])
        return monitor.check_geofence(state) is None

    root = (cfg.gcs.local_x_m, cfg.gcs.local_y_m, cfg.gcs.local_z_m)
    geometry = ChainGeometry(root, (-500, 500, -500, 500), cfg.l_chain.altitude_m,
                             cfg.l_chain.link_target_m, cfg.gcs.comm_range_m,
                             cfg.safety.min_separation_m, allowed)
    points = geometry.slots(14, -475)
    assert points[0][0] < -500
    assert all(allowed(p) for p in points)
    assert math.dist(root, points[0]) <= 95 + 1e-8
    assert all(math.dist(a, b) <= 95 + 1e-8 for a, b in zip(points, points[1:]))
    assert all(math.dist(a, b) >= 20 for i, a in enumerate(points) for b in points[i + 1:])
    with pytest.raises(ValueError, match='outside bounds'):
        ChainGeometry(root, geometry.bounds, 25, 95, 100).slots(14, -475)
