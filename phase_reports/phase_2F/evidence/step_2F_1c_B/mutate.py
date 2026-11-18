import sys
P = "src/uavx/swarm_orchestrator.py"
M = {
 "F01_no_stop_check_in_climb": ("            if self._progress_stopped():\n                for u in climbing:", "            if False:\n                for u in climbing:"),
 "F02_no_safety_tick_in_climb": ("            await self._takeoff_safety_tick(tasks)\n            if time.monotonic() - start >= timeout_s:", "            if time.monotonic() - start >= timeout_s:"),
 "F03_no_safety_tick_in_release_wait": ("            await self._takeoff_safety_tick({})      # 2F-1c-B", "            pass  # 2F-1c-B"),
 "F04_commandable_ignored_in_interrupt": ("        if commandable:\n            commandable, why_not = self._commandable(u_id)    # re-check after the worker loop stopped", "        commandable = True\n        if commandable:\n            why_not = ''"),
 "F05_stale_link_not_detected": ("        if not commandable:\n            return (\"IDENTITY_FAULT\" if why_not.startswith(\"identity\") else \"TELEMETRY_STALE\"), why_not, False", "        if False:\n            pass"),
 "F06_no_gps_check": ("            if gps_age is None or gps_age > LINK_FRESH_WALL_S or fix < 3:", "            if False:"),
 "F07_no_battery_check": ("        if bat_state in (BatterySafetyState.RTH_REQUESTED, BatterySafetyState.CRITICAL_BATTERY):\n            return f\"BATTERY_", "        if False:\n            return f\"BATTERY_"),
 "F08_no_hold_on_interrupt": ("            await drone.hold()                                  # replaces the takeoff target", "            pass                                                # replaces the takeoff target"),
 "F09_not_idempotent": ("        if self.climb_status.get(u_id) in self.CLIMB_TERMINAL and self.climb_status[u_id] != \"CLIMBED\":", "        if False:"),
 "F10_hold_overrides_forced_land": ("            if decision is not None and decision.action in (FailsafeAction.FORCED_LAND, FailsafeAction.LAND_IF_OPEN_GROUND):\n                problem = (f\"SUPERVISOR_", "            if False:\n                problem = (f\"SUPERVISOR_"),
 "F11_land_and_isolate_always_lands": ("        commandable, why = self._commandable(u_id)\n        if not commandable:\n            # 2F-1c-B: a LAND", "        commandable, why = True, ''\n        if not commandable:\n            # 2F-1c-B: a LAND"),
 "F12_no_cooperative_abort": ("        if hasattr(iface, \"request_abort\"):\n            iface.request_abort()", "        if False:\n            iface.request_abort()"),
 "F13_recovery_hold_without_link": ("                if not commandable:      # 2F-1c-B: a hold that cannot", "                if False:      # 2F-1c-B: a hold that cannot"),
 "F14_disarm_in_air_ignored": ("        if airborne and not t.armed:\n            return \"UNEXPECTED_DISARM\"", "        if False:\n            return \"UNEXPECTED_DISARM\""),
 "F15_overshoot_ignored": ("        if t.relative_altitude_m > layer_m + cfg.layer_tolerance_m:", "        if False:"),
 "F16_operator_takeover_ignored": ("            if airborne and t.armed and t.flight_mode != \"GUIDED\":", "            if False:"),
}
old, new = M[sys.argv[1]]
s = open(P).read(); assert s.count(old) == 1, sys.argv[1]; open(P, "w").write(s.replace(old, new))
