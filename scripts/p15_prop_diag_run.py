#!/usr/bin/env python3
"""DIAGNOSTIC HARNESS - NOT A MISSION RUN.

Preflight-only route validation. Live execution is deliberately unavailable until
route execution and speed control are integrated with the mission supervisor.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src'))
from uavx.config import load_mission_config  # noqa: E402
from uavx.flight.fleet_search_plan import endurance_costs  # noqa: E402
from uavx.flight.guarded_rts import RtsPolicy  # noqa: E402
from uavx.flight.search_sweep import SearchSweep  # noqa: E402
from p15_prop_diag import generate_waypoints  # noqa: E402


def validate_route(scene, config, pad):
    """Build and estimate a diagnostic route, without authorizing flight.

    Includes the mission's worst-position recovery queue and reserve estimate,
    slower pass segments and dwell. This remains an optimistic estimate: it
    does not model vertical movement, acceleration or link/safety delays.
    """
    sweep = SearchSweep.from_dict(config.flight_backend.search_sweep)
    gf = config.safety.geofence
    margin = sweep.geofence_margin_m
    bounds = (gf.min_x_m + margin, gf.max_x_m - margin,
              gf.min_y_m + margin, gf.max_y_m - margin)
    pad = tuple(float(v) for v in pad)
    if len(pad) != 2 or not all(math.isfinite(v) for v in pad):
        raise ValueError('invalid pad')
    if not (bounds[0] <= pad[0] <= bounds[1] and bounds[2] <= pad[1] <= bounds[3]):
        raise ValueError('pad outside geofence margin')
    points = generate_waypoints(scene, bounds)
    ceiling = min(float(gf.max_alt_m), float(config.flight_backend.max_altitude_m))
    if any(not float(gf.min_alt_m) <= p.altitude_agl_m <= ceiling for p in points):
        raise ValueError('diagnostic altitude outside geofence or backend limit')
    cruise = min(sweep.cruise_mps, float(config.safety.max_flight_speed_mps)
                 - float(config.flight_backend.speed_command_margin_mps))
    if not math.isfinite(cruise) or cruise <= 0:
        raise ValueError('invalid commanded cruise speed')
    xy = [pad] + [(p.x, p.y) for p in points] + [pad]
    budget = dict(endurance_s=min(float(config.safety.battery.uav_max_flight_time_s),
                                  sweep.endurance_sim_s or float(config.safety.battery.uav_max_flight_time_s)),
                  reserve_fraction=sweep.endurance_reserve_fraction, cruise_mps=cruise,
                  land_speed_mps=RtsPolicy().land_speed_mps, altitude_m=max(p.altitude_agl_m for p in points),
                  takeoff_allowance_s=sweep.takeoff_allowance_sim_s, hold_s=sweep.hold_sim_s,
                  landing_allowance_s=sweep.landing_reserve_sim_s, minimum_shared_s=0)
    cost = endurance_costs({'diagnostic': xy}, ['diagnostic'], **budget)['diagnostic']
    extra_pass_s = sum(math.dist(xy[i], xy[i + 1]) * (1 / min(cruise, p.speed_mps) - 1 / cruise)
                       for i, p in enumerate(points) if p.kind == 'pass_end')
    dwell_s = sum(p.dwell_s for p in points)
    total = cost + extra_pass_s + dwell_s
    search_lower = sum(math.dist(xy[i], xy[i + 1]) / (min(cruise, p.speed_mps)
                       if p.kind == 'pass_end' else cruise) + p.dwell_s for i, p in enumerate(points))
    if total > budget['endurance_s']:
        raise ValueError('diagnostic route exceeds endurance estimate including reserve')
    if search_lower > sweep.max_search_sim_s:
        raise ValueError('diagnostic route exceeds configured search budget even optimistically')
    return points, {'estimated_endurance_s': total, 'search_lower_bound_s': search_lower,
                    'search_budget_s': sweep.max_search_sim_s}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scene', required=True)
    parser.add_argument('--pad', nargs=2, type=float, required=True, metavar=('X', 'Y'))
    parser.add_argument('--dry-check', action='store_true', required=True)
    args = parser.parse_args(argv)
    config = load_mission_config(str(ROOT / 'config/p1_5_detector_search_v2.yaml'))
    points, estimate = validate_route(json.loads(Path(args.scene).read_text()), config, args.pad)
    print(json.dumps({'status': 'PREFLIGHT_ONLY', 'waypoints': len(points), **estimate}))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
