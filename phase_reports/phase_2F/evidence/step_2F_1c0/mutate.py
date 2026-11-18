import sys
p="src/uavx/swarm_orchestrator.py"; s=open(p).read()
muts={
 "M1_no_stop_or_deadline": ('        self._deadline_check()\n        return self._stop_request is not None', '        return False'),
 "M2_no_hop_safety_loop": ('        if self._hop_safety_task is None:\n            self._hop_safety_stop', '        if False:\n            self._hop_safety_stop'),
 "M3_no_signal_handlers": ('        if self.altitude_plan is None or self._signals_installed:\n            return', '        return'),
 "M4_no_recovery_confirmation": ('        left = airborne()\n        while', '        left = []\n        while'),
 "M5_no_single_shutdown_guard": ('        if self._shutdown_result is not None:\n            return self._shutdown_result\n        if self._shutdown_started:', '        if False:'),
}
old,new=muts[sys.argv[1]]; assert s.count(old)==1, sys.argv[1]; open(p,"w").write(s.replace(old,new,1))
