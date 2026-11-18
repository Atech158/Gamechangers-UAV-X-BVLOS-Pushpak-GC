"""Phase 2F-1c-D fault injection: disable ONE safeguard (exact text replacement, must match once)."""
import sys
O = "src/uavx/swarm_orchestrator.py"
C = "src/uavx/flight/command_delivery.py"
F = "src/uavx/safety/failsafe_policy.py"
S = "src/uavx/flight/fleet_safety.py"
I = "src/uavx/flight/ardupilot_interface.py"
M = {
 "D01_gate_removed": (O, "            ok, why = self._commandable(u_id, need_position=op not in HEARTBEAT_ONLY)\n        else:", "            ok, why = True, ''\n        else:"),
 "D02_component_unchecked": (O, "        if comp is not None and comp != AUTOPILOT_COMPONENT_ID:", "        if False:"),
 "D03_mode_cmd_needs_position": (O, "            if need_position and (age is None or age > LINK_FRESH_WALL_S):", "            if (age is None or age > LINK_FRESH_WALL_S):"),
 "D04_hold_reported_acknowledged": (C, 'CONFIRMED_BY_VEHICLE = frozenset({"land",', 'CONFIRMED_BY_VEHICLE = frozenset({"hold", "goto_location", "land",'),
 "D05_link_after_ignored": (O, "        after, why_after = self._commandable(u_id, need_position=op not in HEARTBEAT_ONLY)", "        after, why_after = True, ''"),
 "D06_no_emergency_ownership": (C, "        if current == Owner.EMERGENCY and owner != Owner.EMERGENCY:", "        if False:"),
 "D07_cancel_reported_failed": (O, '            ledger.record(u_id, op, owner, Delivery.UNKNOWN, "cancelled while in progress")', '            ledger.record(u_id, op, owner, Delivery.FAILED, "cancelled while in progress")'),
 "D08_sequential_interruption": (O, "        results = await asyncio.gather(*(self._interrupt_climb(*item) for item in unique), return_exceptions=True)", "        results = [await self._interrupt_climb(*item) for item in unique]"),
 "D09_no_duplicate_guard": (O, '        if self.climb_status.get(u_id) == "INTERRUPTING":\n            # 2F-1c-D: interruptions', '        if False:\n            # 2F-1c-D: interruptions'),
 "D10_no_terminal_on_exception": (O, '                self.climb_status[u_id] = "INTERRUPTED_DELIVERY_UNKNOWN"', '                pass'),
 "D11_empty_wait_unguarded": (O, "            if not pending:\n                continue        # 2F-1c-D", "            if False:\n                continue        # 2F-1c-D"),
 "D12_second_clock_instance": (O, "        self.mission_clock = self._build_mission_clock()\n        self.mission_clock.start()\n        self._start_hop_safety()", "        self.mission_clock = self._build_mission_clock()\n        self.mission_clock.start()\n        self._supervisor_clock = None\n        self._start_hop_safety()"),
 "D13_no_clock_guard": (F, "        self._guard_clock(i)\n", ""),
 "D14_emergency_conflict_ignored": (S, "            conflict, why = self.emergency_conflict(n, positions, fresh)       # 2F-1c-D", "            conflict, why = False, ''       # 2F-1c-D"),
 "D15_emergency_freshness_ignored": (S, "            if other not in positions or (fresh is not None and not fresh.get(other, False)):\n                return True, f\"emergency vehicle", "            if other not in positions:\n                return True, f\"emergency vehicle"),
 "D16_timeout_releases": (O, '                sched.mark_blocked(u, "EMERGENCY_CONFLICT_UNRESOLVED", (st.local_x_m, st.local_y_m))', '                sched.emergency_conflict = lambda *a, **k: (False, "")'),
 "D17_in_place_unchecked": (O, "                    if conflict:\n                        self.command_ledger.record(stuck,", "                    if False:\n                        self.command_ledger.record(stuck,"),
 "D18_component_filter_removed": (I, "                if mtype in AUTOPILOT_ONLY_TYPES and comp != AUTOPILOT_COMPONENT_ID:", "                if False:"),
 "D19_descent_conflict_unflagged": (O, "            if conflict:\n                # 2F-1c-D: an emergency began", "            if False:\n                # 2F-1c-D: an emergency began"),
 "D20_no_requeue": (O, "                sched.requeue(u_id, last.detail)     # 2F-1c-D", "                sched.mark_blocked(u_id, 'X')     # 2F-1c-D"),
 "D21_stuck_link_not_rechecked": (O, "                    link_ok, link_why = (links[stuck][0] and self._commandable(stuck)[0],", "                    link_ok, link_why = (links[stuck][0],"),
}
if __name__ == "__main__":
    path, old, new = M[sys.argv[1]]
    s = open(path).read()
    assert s.count(old) == 1, (sys.argv[1], s.count(old))
    open(path, "w").write(s.replace(old, new))
