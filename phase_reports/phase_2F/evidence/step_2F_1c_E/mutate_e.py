"""Phase 2F-1c-E fault injection: disable ONE safeguard (exact text replacement, must match once)."""
import sys
O = "src/uavx/swarm_orchestrator.py"
S = "src/uavx/flight/fleet_safety.py"
R = "src/uavx/flight/recovery_supervisor.py"
M = {
 "E01_stale_evidence_accepted": (R, "            if age is None or not _finite(age) or age > fresh_s:", "            if False:"),
 "E02_nan_altitude_accepted": (R, "    if not _finite(alt):\n        return FinalAssessment(FinalStatus.CONTRADICTORY", "    if alt is None:\n        return FinalAssessment(FinalStatus.CONTRADICTORY"),
 "E03_disarmed_in_air_accepted": (R, "    if armed or alt > AIRBORNE_ALT_M:", "    if armed:"),
 "E04_old_confirmation_rule": (O, "            return [u for u, a in self._final_assessments().items() if not a.confirmed]", "            return [u for u, d in self.drones.items() if d.state.armed or d.state.relative_altitude_m > 0.5]"),
 "E05_exception_reported_completed": (O, "                    watch.finish(WatchStatus.FAULT, repr(exc))", "                    watch.finish(WatchStatus.COMPLETED, repr(exc))"),
 "E06_no_stall_detection": (O, "                if not task.done() and watch.is_stalled():", "                if False:"),
 "E07_fault_not_flagged": (O, "        if not self.recovery_watch.healthy:\n            tl.setdefault", "        if False:\n            tl.setdefault"),
 "E08_illegal_transitions_applied": (S, "        if new not in ALLOWED_TRANSITIONS[old]:", "        if False:"),
 "E09_restart_recommands_landed": (O, "        done_already = [u for u in vehicles if u in finals and finals[u].confirmed]", "        done_already = []"),
 "E10_no_final_liveness": (O, "        write_liveness(self.liveness_path, self._liveness_record(final=True))", "        pass"),
 "E11_stale_never_detected": (R, "    if age > stale_after_s:", "    if False:"),
 "E12_nan_counted_as_down": (R, "                      if isinstance(v, dict) and (v.get(\"armed\") is not False or not _finite(v.get(\"alt_m\"))", "                      if isinstance(v, dict) and (v.get(\"armed\") is not False"),
 "E13_duplicate_shutdown_allowed": (O, "        if self._shutdown_started:\n            logger.critical(\"shutdown() requested again", "        if False:\n            logger.critical(\"shutdown() requested again"),
}
if __name__ == "__main__":
    path, old, new = M[sys.argv[1]]
    s = open(path).read()
    assert s.count(old) == 1, (sys.argv[1], s.count(old))
    open(path, "w").write(s.replace(old, new))
