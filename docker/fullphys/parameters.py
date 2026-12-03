#!/usr/bin/env python3
"""Validate evaluator inputs and write isolated runtime configuration."""
import argparse
import json
import math
import os
from pathlib import Path
import yaml


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--params-file', default=os.getenv('PARAMS_FILE', os.getenv('PUSHPAK_EVAL_PARAMS', '/workspace/test/params.yaml')))
    parser.add_argument('--fleet-size', type=int, default=int(os.getenv('FLEET_SIZE', '14')))
    parser.add_argument('--endurance-s', type=float, default=os.getenv('ENDURANCE_S'))
    parser.add_argument('--comm-range-m', type=float, default=os.getenv('COMM_RANGE_M'))
    parser.add_argument('--r-safe', type=float, default=os.getenv('R_SAFE'))
    parser.add_argument('--scenario', default=os.getenv('SCENARIO', '/opt/pushpak/uavsim/scenarios/forest_rescue.yaml'))
    parser.add_argument('--config', default='/opt/pushpak/app/config/l_chain_14uav.yaml')
    parser.add_argument('--output', default='/tmp/pkdocker/run_config.yaml')
    args = parser.parse_args()
    params_path = Path(args.params_file)
    params = yaml.safe_load(params_path.read_text()) if params_path.is_file() else {}
    if not isinstance(params, dict):
        parser.error('parameter file must contain a mapping')
    if (os.getenv('PARAMS_FILE') or os.getenv('PUSHPAK_EVAL_PARAMS')) and not params_path.is_file():
        parser.error('PARAMS_FILE does not exist')
    def positive(value, name):
        try:
            value = float(value)
        except (ValueError, TypeError):
            parser.error(f'{name} must be a positive finite number')
        if not math.isfinite(value) or value <= 0:
            parser.error(f'{name} must be a positive finite number')
        return value
    if not 1 <= args.fleet_size <= 14:
        parser.error('fleet size must be 1..14')
    endurance = positive(args.endurance_s if args.endurance_s is not None else float(params.get('T_MAX_BATTERY', 20)) * 60, 'endurance')
    comm = positive(args.comm_range_m if args.comm_range_m is not None else params.get('R_COMM', 100), 'communication range')
    safe = positive(args.r_safe if args.r_safe is not None else params.get('R_SAFE', 20), 'R_SAFE')
    config = yaml.safe_load(Path(args.config).read_text())
    config['safety']['min_separation_m'] = safe
    config['safety']['battery']['uav_max_flight_time_s'] = endurance
    config['comms']['default_nominal_range_m'] = comm
    config['comms']['max_range_m'] = comm
    config['perception']['object_python'] = '/usr/bin/python3'
    config['perception']['object_model_path'] = '/opt/pushpak/model/best.pt'
    config['logging']['output_dir'] = '/output/logs'
    out = Path(args.output)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(yaml.safe_dump(config, sort_keys=False))
    # The mission applies the same evaluation parameters as the lightweight runner.
    (out.parent / 'evaluation_params.yaml').write_text(yaml.safe_dump(
        {'R_SAFE': safe, 'R_COMM': comm, 'T_MAX_BATTERY': endurance / 60.0}))
    print(json.dumps({'params_file': str(params_path), 'fleet_size': args.fleet_size, 'endurance_s': endurance, 'comm_range_m': comm, 'r_safe': safe, 'scenario': args.scenario, 'run_config': str(out)}, sort_keys=True))

if __name__ == '__main__':
    main()
