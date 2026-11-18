import sys
M = {
 "M1_identity_check_off": ("src/uavx/telemetry/fleet_telemetry_log.py", "    if not identity_ok:\n        reasons.append(\"IDENTITY_MISMATCH\")", "    pass"),
 "M2_substitute_missing_backend": ("src/uavx/telemetry/fleet_telemetry_log.py", "            if backend is None:\n                self.missing_backend[name] += 1      # never substitute: no backend, no row\n                continue", "            if backend is None:\n                backend = next(iter(backends.values()))"),
 "M3_ignore_threshold_approval": ("src/uavx/telemetry/fleet_evidence.py", "    if all_true and freshness_threshold_approved:", "    if all_true:"),
 "M4_no_gap_check": ("src/uavx/telemetry/fleet_evidence.py", "        insufficient = len(alts) < 2 or (gaps and max(gaps) > fresh_s)", "        insufficient = len(alts) < 2"),
 "M5_hide_battery_minus_one": ("src/uavx/flight/ardupilot_interface.py", "                self.battery_remaining_raw = int(msg.battery_remaining)    # 2F-1c-A: -1 kept visible as UNKNOWN\n", "                self.battery_remaining_raw = int(msg.battery_remaining) if msg.battery_remaining != -1 else self.battery_remaining_raw\n"),
 "M6_log_not_started": ("src/uavx/swarm_orchestrator.py", "        self._start_fleet_telemetry_log()\n        self._start_detection_reporting()", "        self._start_detection_reporting()"),
 "M7_stale_rows_counted": ("src/uavx/telemetry/fleet_evidence.py", "        if r.get(\"validity\") != \"VALID\" or alt is None or t is None:", "        if alt is None or t is None:"),
}
path, old, new = M[sys.argv[1]]
s = open(path).read(); assert s.count(old) == 1, sys.argv[1]; open(path, "w").write(s.replace(old, new)); print(path)
