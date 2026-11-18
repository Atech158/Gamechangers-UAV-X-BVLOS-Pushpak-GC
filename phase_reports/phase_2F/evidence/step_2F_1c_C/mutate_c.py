"""Phase 2F-1c-C fault injection: apply ONE mutation to a source file (restored by the runner afterwards)."""
import sys
O, F = "src/uavx/swarm_orchestrator.py", "src/uavx/flight/fleet_safety.py"
M = {
 "C01_no_battery_priority": (F, "            candidates = sorted(queued, key=lambda n: (tier(n), self.order.index(n)))", "            candidates = list(queued)"),
 "C02_unknown_ranked_as_healthy": (F, "BatteryLevel.UNKNOWN: 1, BatteryLevel.LOW: 2", "BatteryLevel.UNKNOWN: 3, BatteryLevel.LOW: 2"),
 "C03_stale_battery_accepted": (F, "    if not math.isfinite(age) or age < 0 or age > stale_s:", "    if False:"),
 "C04_invalid_percentage_accepted": (F, "    if value is None or not math.isfinite(value) or value < 0.0 or value > 100.0:", "    if value is None:"),
 "C05_minus_one_ignored": (F, "    if num(raw) == -1:", "    if False:"),
 "C06_two_descents_allowed": (F, "        if self.active_descents(positions):\n            return None", "        if False:\n            return None"),
 "C07_link_ignored_at_release": (F, "            if links is not None and not links.get(n, (False, \"no link evidence\"))[0]:", "            if False:"),
 "C08_priority_change_unchecked": (F, "                safe, why = self.priority_change_safe(name, positions, fresh)", "                safe, why = True, \"\""),
 "C09_freshness_ignored": (F, "            if other not in positions or (fresh is not None and not fresh.get(other, False)):", "            if other not in positions:"),
 "C10_corridor_ignored": (F, "            if any(paths_conflict(seg, here, self.cfg) for seg in mine):", "            if False:"),
 "C11_waiting_not_flagged": (F, "                self.require_operator(n, f\"{level}_BATTERY_WAITING_FOR_ACTIVE_DESCENT\")", "                pass"),
 "C12_intervention_reported_as_success": (O, "        elif tl.get(\"operator_interventions\"):", "        elif False:"),
 "C13_recovery_wait_unmonitored": (O, "            batteries = self._battery_assessments(vehicles)\n            if batteries is not None:\n                sched.review_waiting", "            batteries = None\n            if batteries is not None:\n                sched.review_waiting"),
 "C14_stuck_commanded_without_link": (O, "                    if links[stuck][0]:", "                    if True:"),
 "C15_urgent_unreleasable_not_flagged": (F, "                    self.require_operator(name, f\"URGENT_BATTERY_NOT_RELEASABLE ({why})\")", "                    pass"),
 "C16_no_dedupe": (F, "        if self._last_decision.get(name) == key:\n            return", "        if False:\n            return"),
 "C17_refused_change_not_flagged": (F, "                    self.require_operator(name, f\"PRIORITY_CHANGE_REFUSED ({why})\")", "                    pass"),
}
path, old, new = M[sys.argv[1]]
s = open(path).read()
assert s.count(old) == 1, sys.argv[1]
open(path, "w").write(s.replace(old, new))
