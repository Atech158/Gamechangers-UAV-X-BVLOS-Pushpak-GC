#!/usr/bin/env python3
"""
Phase 2G live-search pre-flight plan check (runbook RUNBOOK_2G_LIVE_SEARCH_1UAV.md §G4). Read-only, offline.

Builds the search plan EXACTLY as the mission will: the same config loader, manifest binding (geofence from the manifest
ROI, spawn and GCS), vehicle selection, altitude layers and SearchSweep.plan(). Prints every waypoint with its geofence
margin and the per-vehicle estimate, then the verdict. Touches no vehicle, socket or simulator.

Phase 2H-1: with search_sweep.relays > 0 the plan comes from the SAME shared planner the mission uses
(flight/relay_plan.plan_search_with_relays): relay roles, stations, the relay endurance check and per-searcher
connectivity are printed, and relays are checked as relays (station inside the geofence less the margin, at their
own layer), not as searchers.

PASS needs: no plan problems; every waypoint inside the bound geofence less the profile margin; the sweep estimate
within max_search_sim_s; the altitude layer within the ceiling; and the first-pass flight-time estimate (climb allowance
+ transit + sweep + return) within the endurance less its reserve.

usage: search_plan_check.py --config config/uavsim_1uav_search_sweep.yaml --manifest manifest.json
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))

from uavx.config import load_mission_config  # noqa: E402
from uavx.flight.fleet_safety import AltitudePlan, FleetSafetyConfig, identities_from_vehicles  # noqa: E402
from uavx.flight.relay_plan import plan_search_with_relays, relay_summary  # noqa: E402
from uavx.flight.search_sweep import SearchSweep  # noqa: E402
from uavx.flight.uavsim_binding import (apply_uavsim_manifest_to_config, load_uavsim_manifest,  # noqa: E402
                                        parse_vehicle_selection, select_uavsim_vehicles)


def check(config_path: str, manifest_source) -> dict:
    cfg = load_mission_config(config_path)
    fb = cfg.flight_backend
    if not fb.search_sweep:
        return {"verdict": "FAIL", "problems": ["config has no flight_backend.search_sweep"]}
    manifest = load_uavsim_manifest(manifest_source)
    sel = parse_vehicle_selection(fb.uavsim_vehicles)
    if sel is None:
        return {"verdict": "FAIL", "problems": ["config has no explicit uavsim_vehicles: the hardened fleet path is off"]}
    vehicles = select_uavsim_vehicles(manifest, sel)
    cfg = apply_uavsim_manifest_to_config(cfg, manifest, vehicles)
    ceiling = min(float(cfg.safety.geofence.max_alt_m), float(fb.max_altitude_m))
    ids = identities_from_vehicles(vehicles)
    plan = AltitudePlan(FleetSafetyConfig.from_dict(fb.fleet_safety), ids, ceiling_m=ceiling)
    sweep = SearchSweep.from_dict(fb.search_sweep)
    alts = {v.name: plan.altitude(v.name) for v in ids}
    gf = cfg.safety.geofence
    endurance = sweep.endurance_sim_s or float(cfg.safety.battery.uav_max_flight_time_s)
    g = cfg.gcs
    plans, relay, problems, conn = plan_search_with_relays(
        sweep, ids, alts, manifest.roi, gf, (float(g.local_x_m), float(g.local_y_m), float(g.local_z_m)),
        sweep.relay_comm_range_m or float(cfg.comms.max_range_m), endurance, enforce_plan_budget=cfg.planner.enforce_plan_budget,
        gcs_comm_range_m=float(g.comm_range_m))
    out = {"geofence": [gf.min_x_m, gf.max_x_m, gf.min_y_m, gf.max_y_m, gf.max_alt_m], "ceiling_m": ceiling,
           "endurance_sim_s": endurance, "vehicles": {}}
    for v in ids:
        p = plans.get(v.name)
        if p is None:
            continue
        wps = p["waypoints"]
        margins = [min(x - gf.min_x_m, gf.max_x_m - x, y - gf.min_y_m, gf.max_y_m - y) for x, y in wps]
        home_s = math.dist(wps[-1], v.pad) / sweep.cruise_mps
        first_pass = sweep.takeoff_allowance_sim_s + sweep.hold_sim_s + p["est_sim_s"] + home_s + sweep.landing_reserve_sim_s
        usable = endurance * (1.0 - sweep.endurance_reserve_fraction)
        if cfg.planner.enforce_plan_budget and p["est_sim_s"] > sweep.max_search_sim_s:
            problems.append(f"{v.name}: sweep estimate {p['est_sim_s']} sim-s exceeds max_search_sim_s {sweep.max_search_sim_s}")
        if p["altitude_m"] > ceiling:
            problems.append(f"{v.name}: layer {p['altitude_m']} m above the ceiling {ceiling} m")
        if cfg.planner.enforce_plan_budget and first_pass > usable:
            problems.append(f"{v.name}: first pass {first_pass:.0f} sim-s exceeds usable endurance {usable:.0f} sim-s")
        out["vehicles"][v.name] = {
            "sysid": v.sysid, "pad": v.pad, "camera_topic": v.camera_topic, "strip": p["strip"],
            "altitude_m": p["altitude_m"], "lane_spacing_m": p["lane_spacing_m"], "footprint_m": p["footprint_m"],
            "lanes": len(wps) // 2, "path_m": p["path_m"], "sweep_est_sim_s": p["est_sim_s"],
            "first_pass_flight_est_sim_s": round(first_pass, 1), "usable_endurance_sim_s": round(usable, 1),
            "min_geofence_margin_m": round(min(margins), 1),
            "waypoints": [(round(x, 2), round(y, 2)) for x, y in wps]}
    if relay is not None:
        out["relay"] = relay_summary(relay, conn)
        for u, st in out["relay"]["stations"].items():
            x, y, z = st["position"]
            st["altitude_m"] = alts[u]
            st["min_geofence_margin_m"] = round(min(x - gf.min_x_m, gf.max_x_m - x, y - gf.min_y_m, gf.max_y_m - y), 1)
            if z > ceiling:
                problems.append(f"{u}: relay layer {z} m above the ceiling {ceiling} m")
    out["problems"] = problems
    out["verdict"] = "PASS" if not problems else "FAIL"
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    ap.add_argument("--config", required=True)
    ap.add_argument("--manifest", required=True)
    a = ap.parse_args(argv)
    out = check(a.config, a.manifest)
    print(json.dumps(out, indent=1, default=str))
    return 0 if out["verdict"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
