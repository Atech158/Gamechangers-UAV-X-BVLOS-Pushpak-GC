#!/usr/bin/env python3
"""Run the organiser's simulator with the Webots adapter in this container."""
import argparse
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path
import yaml

ROOT = Path('/opt/pushpak')
OUT = Path(os.getenv('OUTPUT_DIR', '/output'))
WORK = Path('/tmp/pkdocker')
stop_requested = False
child = None
exit_codes = {}

def write_summary(mode, count, rc, started):
    summary = {'mode': mode.removeprefix('--'), 'fleet_size': count,
               'config': str(ROOT/'app/config/l_chain_14uav.yaml'),
               'effective_config': str(WORK/'config.yaml'), 'exit_codes': {**exit_codes, 'overall': rc},
               'wall_time_s': time.monotonic() - started, 'sim_time_s': None}
    (OUT/'fullphys_summary.json').write_text(json.dumps(summary, indent=2) + '\n')

def on_signal(sig, _frame):
    global stop_requested
    stop_requested = True
    print(f'SIGNAL {sig}: requesting child shutdown', flush=True)
    if child and child.poll() is None:
        child.send_signal(signal.SIGTERM if 'smoke_one.py' in child.args else signal.SIGINT)

for signum in (signal.SIGTERM, signal.SIGINT):
    signal.signal(signum, on_signal)

def run(cmd, name, timeout=None):
    global child
    print('RUN', name, cmd, flush=True)
    with (OUT / (name + '.log')).open('w') as log:
        child = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT)
        try:
            rc = child.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            child.send_signal(signal.SIGINT)
            try:
                child.wait(timeout=30)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
            rc = 124
        finally:
            child = None
    exit_codes[name] = rc
    print(f'{name} exit={rc}', flush=True)
    return rc

def configure(args):
    WORK.mkdir(parents=True, exist_ok=True)
    cmd = ['/usr/bin/python3', str(ROOT/'parameters.py'), '--output', str(WORK/'config.yaml')]
    cmd.extend(args)
    subprocess.run(cmd, check=True)
    config = yaml.safe_load((WORK/'config.yaml').read_text())
    count = int(os.environ.get('FLEET_SIZE', '14'))
    # The parameter parser validates the count; use the CLI value if supplied.
    for i, arg in enumerate(args):
        if arg == '--fleet-size': count = int(args[i+1])
        elif arg.startswith('--fleet-size='): count = int(arg.split('=', 1)[1])
    if MODE == '--smoke': count = 1
    os.environ['FLEET_SIZE'] = str(count)
    scenario_path = os.environ.get('SCENARIO', str(Path(os.environ['UAVSIM_DIR'])/'scenarios/forest_rescue.yaml'))
    for i, arg in enumerate(args):
        if arg == '--scenario': scenario_path = args[i+1]
        elif arg.startswith('--scenario='): scenario_path = arg.split('=', 1)[1]
    scenario = yaml.safe_load(Path(scenario_path).read_text())
    scenario['fleet'] = [{'type':'ardupilot_iris_gimbal', 'count':count, 'backend_config': {'param_files': [
        str(ROOT/'app/config/uavsim_iris_gimbal_mount.parm'),
        str(ROOT/'ardupilot/libraries/SITL/examples/Webots_Python/params/iris.parm'),
        str(ROOT/'adapter/params/safety_overlay.parm'), str(ROOT/'adapter/params/webots_iris_documented.parm'),
        str(ROOT/'adapter/params/uavsim_link_failsafe_overlay.parm')]}}]
    scenario['supervisor'] = 'subprocess'
    scenario['ros2'] = {'bridge':False, 'clock':False}
    scenario['gazebo'] = {'headless':True, 'verbosity':3, 'start':True}
    scenario['logging'] = {'enabled':True, 'team':'pushpak'}
    scenario.setdefault('backends', {}).setdefault('ardupilot', {})['extra_out'] = ['127.0.0.1:{extra_port}']
    (WORK/'scenario.yaml').write_text(yaml.safe_dump(scenario, sort_keys=False))
    config['flight_backend']['uavsim_vehicles'] = ','.join(str(i) for i in range(1, count+1))
    (WORK/'config.yaml').write_text(yaml.safe_dump(config, sort_keys=False))
    for name in ('config.yaml', 'scenario.yaml', 'evaluation_params.yaml'):
        (OUT / name).write_bytes((WORK / name).read_bytes())
    print('EFFECTIVE fleet_size=', count, 'scenario=', scenario_path, flush=True)
    return count

def recording_ready():
    deadline = time.monotonic() + 45
    while time.monotonic() < deadline:
        for pidfile in Path(os.environ['UAVSIM_LOG_DIR']).glob('pushpak_*/poselog.pid'):
            try:
                pid = int(pidfile.read_text().strip()); os.kill(pid, 0)
                text = Path(f'/proc/{pid}/cmdline').read_bytes().replace(b'\0', b' ').decode()
                log = (pidfile.parent/'poselog.log')
                bag = pidfile.parent/'bag'
                if 'uavsim.poselog' in text and 'uavsim.poselog uavsim.poselog' not in text and ((log.exists() and 'recording' in log.read_text(errors='replace')) or (bag.exists() and any(bag.rglob('*.db3')))):
                    print('POSELOG_RECORDING_OK pid=', pid, flush=True); return True
            except (OSError, ValueError): pass
        if stop_requested: break
        time.sleep(1)
    print('POSELOG_NOT_RECORDING', flush=True)
    return False

def mission_options(args, environment):
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument('--disturbance-file', default=environment.get('DISTURBANCE_FILE'))
    parser.add_argument('--disturbances')
    return parser.parse_known_args(args)


def build_mission_command(count, disturbance_file=None, disturbances=None):
    cmd = ['/usr/bin/python3', '-u', str(ROOT/'app/scripts/run_swarm_mission.py'), '--config', str(WORK/'config.yaml'), '--evaluation-params', str(WORK/'evaluation_params.yaml'), '--sim-mode', 'sitl', '--flight-backend', 'ardupilot', '--uavsim-manifest', '/tmp/uavsim/rescue/manifest.json', '--uavsim-vehicles', ','.join(str(i) for i in range(1, count+1))]
    if disturbance_file:
        cmd.extend(['--disturbance-file', disturbance_file])
    if disturbances:
        cmd.extend(['--disturbances', disturbances])
    return cmd


def validate_disturbance_file(path):
    if path:
        with open(path, 'rb'):
            pass


def main():
    global MODE
    started = time.monotonic()
    exit_codes.clear()
    count = None
    rc = 1
    parser = argparse.ArgumentParser(description='PUSHPAK simulator submission entrypoint')
    parser.add_argument('mode', nargs='?', default='--mission')
    # Parse modes manually because argparse treats --mission as an option.
    MODE = sys.argv[1] if len(sys.argv)>1 else '--mission'
    if MODE not in ('--mission','--smoke','--check','--help'):
        print(f'FULL_PHYSICS_FAILED invalid mode: {MODE}', flush=True)
        return 2
    if MODE == '--help':
        print('Usage: image [--mission|--smoke|--check|--help] [--params-file PATH] [--fleet-size N] [--endurance-s S] [--comm-range-m M] [--r-safe M] [--scenario PATH] [--disturbance-file PATH] [--disturbances "CMD;..."]')
        return 0
    print(f'PUSHPAK_SIM=webots FULL_PHYSICS {MODE.removeprefix("--")} config={ROOT / "app/config/l_chain_14uav.yaml"}', flush=True)
    OUT.mkdir(parents=True, exist_ok=True)
    WORK.mkdir(parents=True, exist_ok=True)
    os.environ.update(WEBOTS_HOME=str(ROOT/'webots'), PUSHPAK_WEBOTS_ADAPTER='1',
        UAVSIM_DIR='/workspace/uavsim' if Path('/workspace/uavsim/uavsim').is_dir() else str(ROOT/'uavsim'),
        ARDUPILOT_ROOT=str(ROOT/'ardupilot'), PUSHPAK_SCENE_ASSETS=str(ROOT/'scene'),
        PUSHPAK_WEBOTS_SRC=str(ROOT/'adapter'), PUSHPAK_WEBOTS_CONTROLLERS=str(ROOT/'adapter/controllers'),
        PUSHPAK_WEBOTS_PROTOS=str(ROOT/'ardupilot/libraries/SITL/examples/Webots_Python/protos'),
        PUSHPAK_ROS_WRAPPER=str(ROOT/'ros-python.sh'), UAVSIM_LOG_DIR=str(OUT/'uavsim_runs'),
        DISPLAY=':99', PUSHPAK_WEBOTS_MODE='fast', PUSHPAK_WEBOTS_GIMBAL='1', LIBGL_ALWAYS_SOFTWARE='1')
    os.environ['PATH'] = str(ROOT/'bin')+':'+str(ROOT/'adapter/gz_adapter/bin')+':'+str(ROOT/'ardupilot/Tools/autotest')+':'+os.environ['PATH']
    os.environ['PYTHONPATH'] = str(ROOT/'app/src')+':'+str(ROOT/'adapter/gz_adapter/pylib')+':'+os.environ['UAVSIM_DIR']+':'+os.environ.get('PYTHONPATH', '')
    if MODE == '--check':
        checks = [['/usr/bin/python3','-c','import yaml,jsonschema,pymavlink,ultralytics,cv2,rclpy,rosbag2_py; assert hasattr(cv2,"aruco")'],
                  [str(ROOT/'ardupilot/build/sitl/bin/arducopter'),'--help'],
                  ['xvfb-run','-a',str(ROOT/'webots/webots'),'--version']]
        for i, cmd in enumerate(checks):
            try:
                check_rc = run(cmd, 'check_'+str(i), timeout=45)
            except Exception as exc:
                print(f'FULL_PHYSICS_FAILED check {i}: {exc}', flush=True)
                write_summary(MODE, None, 1, started); return 1
            if check_rc:
                print(f'FULL_PHYSICS_FAILED check {i}', flush=True)
                write_summary(MODE, None, 1, started); return 1
        print('CHECK_OK', flush=True); write_summary(MODE, None, 0, started); return 0
    try:
        opts, config_args = mission_options(sys.argv[2:], os.environ if MODE == '--mission' else {})
        if MODE == '--mission':
            validate_disturbance_file(opts.disturbance_file)
        count = configure(config_args)
    except Exception as exc:
        print('FULL_PHYSICS_FAILED configuration:', exc, flush=True); write_summary(MODE, count, 2, started); return 2
    xvfb = None
    up_attempted = False
    rc = 1
    try:
        with (OUT/'xvfb.log').open('w') as log:
            xvfb = subprocess.Popen(['Xvfb', ':99', '-screen', '0', '1920x1080x24', '-ac', '+extension', 'GLX', '+render', '-noreset'], stdout=log, stderr=subprocess.STDOUT)
        time.sleep(1)
        if xvfb.poll() is not None: raise RuntimeError('Xvfb failed')
        up_attempted = True
        if run(['uavsim','up',str(WORK/'scenario.yaml'),'--team','pushpak'], 'uavsim_up', timeout=360): raise RuntimeError('uavsim up failed; see /output/uavsim_up.log')
        if stop_requested: raise RuntimeError('interrupted')
        manifest = json.loads(Path('/tmp/uavsim/rescue/manifest.json').read_text())
        if len(manifest.get('vehicles', [])) != count: raise RuntimeError('manifest vehicle count mismatch')
        if not recording_ready(): raise RuntimeError('official poselog not recording')
        if run(['/usr/bin/python3',str(ROOT/'cal_gps.py')], 'calibration', timeout=600): raise RuntimeError('GPS/calibration failed')
        cal = json.loads((OUT/'cal_gps.json').read_text())
        expected = {'AHRS_EKF_TYPE':3., 'FS_GCS_ENABLE':5., 'MAV_GCS_SYSID':250., 'MOT_THST_EXPO':0.}
        if any(any(abs(rec.get('saved', {}).get(k, float('inf'))-v)>1e-6 for k,v in expected.items()) for rec in cal.get('cals', [])):
            raise RuntimeError('calibration parameter check failed')
        if stop_requested: raise RuntimeError('interrupted')
        if MODE == '--smoke': cmd = ['/usr/bin/python3',str(ROOT/'smoke_one.py'),str(OUT/'smoke.json')]
        else: cmd = build_mission_command(count, opts.disturbance_file, opts.disturbances)
        rc = run(cmd, 'smoke' if MODE == '--smoke' else 'mission')
        if rc: print(f'FULL_PHYSICS_FAILED {MODE} exit={rc}', flush=True)
    except Exception as exc:
        print('FULL_PHYSICS_FAILED', exc, flush=True)
    finally:
        if up_attempted:
            try:
                down_rc = run(['uavsim','down',str(WORK/'scenario.yaml')], 'uavsim_down', timeout=120)
            except Exception as exc:
                print(f'FULL_PHYSICS_FAILED uavsim down: {exc}', flush=True)
                down_rc = 1
            if down_rc:
                print(f'FULL_PHYSICS_FAILED uavsim down exit={down_rc}', flush=True)
                if rc == 0: rc = 1
        if xvfb:
            xvfb.terminate()
            try: xvfb.wait(timeout=10)
            except subprocess.TimeoutExpired: xvfb.kill(); xvfb.wait()
    rc = 130 if stop_requested else rc
    if stop_requested: print('FULL_PHYSICS_FAILED interrupted', flush=True)
    write_summary(MODE, count, rc, started)
    return rc

if __name__ == '__main__':
    sys.exit(main())
