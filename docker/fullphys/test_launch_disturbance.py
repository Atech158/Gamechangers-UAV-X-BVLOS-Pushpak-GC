import importlib.util
from pathlib import Path

import pytest

spec = importlib.util.spec_from_file_location('submission_launch', Path(__file__).with_name('launch.py'))
launch = importlib.util.module_from_spec(spec)
spec.loader.exec_module(launch)


def test_mission_options_and_command(tmp_path):
    path = tmp_path / 'events.yaml'
    path.write_text('events: []')
    opts, remaining = launch.mission_options(['--fleet-size', '2', '--disturbances', 'fail u1; outage u2'], {'DISTURBANCE_FILE': str(path)})
    launch.validate_disturbance_file(opts.disturbance_file)
    assert remaining == ['--fleet-size', '2']
    cmd = launch.build_mission_command(2, opts.disturbance_file, opts.disturbances)
    assert cmd[-4:] == ['--disturbance-file', str(path), '--disturbances', 'fail u1; outage u2']
    assert cmd[cmd.index('--uavsim-vehicles') + 1] == '1,2'
    assert '--disturbance-file' not in launch.build_mission_command(1)


def test_file_validation_and_cli_override(tmp_path):
    missing = tmp_path / 'missing'
    opts, _ = launch.mission_options(['--disturbance-file', str(missing)], {'DISTURBANCE_FILE': 'other'})
    assert opts.disturbance_file == str(missing)
    with pytest.raises(OSError):
        launch.validate_disturbance_file(opts.disturbance_file)
