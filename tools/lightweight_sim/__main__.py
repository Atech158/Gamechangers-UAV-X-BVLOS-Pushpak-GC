import argparse
import sys
from pathlib import Path

def main():
    p = argparse.ArgumentParser()
    p.add_argument('command', choices=['run'])
    p.add_argument('--num-uavs', type=int, default=14)
    p.add_argument('--speedup', type=float, default=20)
    p.add_argument('--out', required=True)
    p.add_argument('--pois')
    p.add_argument('--max-sim-s', type=float, default=4800)
    p.add_argument('--src', default=str(Path(__file__).resolve().parents[2]))
    p.add_argument('--instant-recharge', action='store_true', help='organiser-approved instantaneous recharge after own-pad landing (default off)')
    p.add_argument('--pad-set', choices=['rows','spread'], default='rows', help='home pads: legacy rows (default) or maximally spread subset of the 24-pad apron (uavx.flight.pad_layout)')
    a = p.parse_args()
    sys.path.insert(0, str(Path(a.src).resolve() / 'src'))
    from . import backend
    backend.INSTANT_RECHARGE = bool(a.instant_recharge)
    from .runner import run
    run(a)

if __name__ == '__main__':
    main()
