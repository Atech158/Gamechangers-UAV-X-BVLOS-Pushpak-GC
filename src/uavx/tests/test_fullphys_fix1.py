"""Regression checks for the fleet simulation clock."""
import pytest
from uavx.timebase import FleetSimSource, MissionClock


def test_asynchronous_fleet_samples_do_not_count_time_twice_at_slow_rtf():
    samples = {'a': 100., 'b': 300., 'c': 500.}
    wall = [0.]
    source = FleetSimSource(lambda: samples.copy())
    clock = MissionClock(sim_source=source, wall_source=lambda: wall[0])
    clock.start()
    for i in range(1, 11):
        wall[0] = i * 2.0
        for name, start in [('a', 100.), ('b', 300.), ('c', 500.)]:
            samples[name] = start + i
            clock.update()
    assert clock.sim_elapsed_s == pytest.approx(10.)
    assert clock.report()['clock_wall_duration_s'] == pytest.approx(20.)

@pytest.mark.parametrize('value', [0, -1, True, 1.5])
def test_fleet_size_rejects_invalid_values(tmp_path, value):
    import yaml
    from pathlib import Path
    from uavx.config import load_mission_config
    raw = yaml.safe_load(Path('config/l_chain_14uav.yaml').read_text())
    raw.setdefault('l_chain', {})['asee_fleet_size'] = value
    path = tmp_path / 'mission.yaml'
    path.write_text(yaml.safe_dump(raw))
    with pytest.raises(ValueError):
        load_mission_config(path)


def test_fleet_size_accepts_small_fleet(tmp_path):
    import yaml
    from pathlib import Path
    from uavx.config import load_mission_config
    raw = yaml.safe_load(Path('config/l_chain_14uav.yaml').read_text())
    raw.setdefault('l_chain', {})['asee_fleet_size'] = 3
    path = tmp_path / 'mission.yaml'
    path.write_text(yaml.safe_dump(raw))
    assert load_mission_config(path).l_chain.asee_fleet_size == 3
