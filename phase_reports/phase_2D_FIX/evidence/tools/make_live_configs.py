"""Writes the live-test mission configurations from the validation config. Only the listed fields change."""
import copy, sys, yaml
src, out = sys.argv[1], sys.argv[2]
base = yaml.safe_load(open(src))
variants = {
    "nominal": {},
    # Return triggered early (94% = 36 s airborne of 600 s), leaving ample energy: scenario 4 without a 26 min flight.
    "battery_return": {"battery": dict(uav_max_flight_time_s=600.0, warning_percent=96.0, critical_rth_percent=94.0)},
    # 20% is reached 32 s into a 40 s endurance: the pad is out of energy reach. All waypoints are open ground.
    "battery_no_energy": {"battery": dict(uav_max_flight_time_s=40.0, warning_percent=25.0, critical_rth_percent=20.0)},
    "overlay": {"companion_heartbeat_sysid": 250},
}
for name, change in variants.items():
    cfg = copy.deepcopy(base)
    if "battery" in change:
        cfg["safety"]["battery"].update(change["battery"])
    if "companion_heartbeat_sysid" in change:
        cfg["flight_backend"]["companion_heartbeat_sysid"] = change["companion_heartbeat_sysid"]
    yaml.safe_dump(cfg, open(f"{out}/{name}.yaml", "w"), sort_keys=False)
