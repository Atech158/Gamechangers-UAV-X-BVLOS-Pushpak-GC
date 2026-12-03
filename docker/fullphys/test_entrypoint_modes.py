import importlib.util
import os
from pathlib import Path
import subprocess
import sys

import yaml

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]


def entrypoint(tmp_path, sim=None, args=(), launch_status=0):
    ros = tmp_path / 'setup.bash'
    ros.write_text(':\n')
    python = tmp_path / 'python'
    python.write_text(f'#!/bin/sh\necho WEBOTS_LAUNCH "$@"\nexit {launch_status}\n')
    python.chmod(0o755)
    lightsim = tmp_path / 'lightsim'
    lightsim.write_text('#!/bin/sh\necho LIGHTSIM_LAUNCH "$@"\n')
    lightsim.chmod(0o755)
    script = (HERE / 'entrypoint.sh').read_text().replace('/opt/ros/humble/setup.bash', str(ros)).replace('/usr/bin/python3', str(python)).replace('/opt/pushpak/app/docker/lightsim-entrypoint.sh', str(lightsim))
    path = tmp_path / 'entrypoint.sh'
    path.write_text(script)
    env = os.environ.copy()
    env.pop('PUSHPAK_SIM', None)
    if sim is not None:
        env['PUSHPAK_SIM'] = sim
    return subprocess.run(['bash', str(path), *args], env=env, text=True, capture_output=True)


def test_default_and_explicit_webots(tmp_path):
    for sim in (None, 'webots'):
        result = entrypoint(tmp_path, sim)
        assert result.returncode == 0
        assert 'WEBOTS_LAUNCH /opt/pushpak/launch.py --mission' in result.stdout
        assert 'LIGHTSIM_LAUNCH' not in result.stdout


def test_lightsim_is_explicit(tmp_path):
    result = entrypoint(tmp_path, 'lightsim')
    assert result.returncode == 0
    assert 'LIGHTWEIGHT SIMULATOR (explicitly selected, NOT full physics)' in result.stdout
    assert 'LIGHTSIM_LAUNCH mission' in result.stdout


def test_no_fallback_on_failure(tmp_path):
    result = entrypoint(tmp_path, 'webots', launch_status=7)
    assert result.returncode == 7
    assert 'LIGHTSIM_LAUNCH' not in result.stdout


def test_invalid_simulator(tmp_path):
    result = entrypoint(tmp_path, 'unknown')
    assert result.returncode == 2
    assert 'Invalid PUSHPAK_SIM' in result.stderr


def test_candidate_config_and_default_fleet(tmp_path):
    output = tmp_path / 'config.yaml'
    env = os.environ.copy()
    for key in ('FLEET_SIZE', 'PARAMS_FILE', 'PUSHPAK_EVAL_PARAMS', 'ENDURANCE_S', 'COMM_RANGE_M', 'R_SAFE'):
        env.pop(key, None)
    result = subprocess.run([sys.executable, str(HERE / 'parameters.py'), '--config', str(REPO / 'config/l_chain_14uav.yaml'), '--output', str(output)], env=env, text=True, capture_output=True, check=True)
    assert '"fleet_size": 14' in result.stdout
    assert yaml.safe_load(output.read_text())['mission']['name'] == 'L_Chain_14_UAV_Rescue_Campaign'
    spec = importlib.util.spec_from_file_location('fullphys_launch', HERE / 'launch.py')
    launch = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(launch)
    cmd = launch.build_mission_command(8)
    assert cmd[cmd.index('--config') + 1] == str(launch.WORK / 'config.yaml')
    assert '--evaluation-params' in cmd
    assert 'l_chain_14uav.yaml' in (HERE / 'parameters.py').read_text()
