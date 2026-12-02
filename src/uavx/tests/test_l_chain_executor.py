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
