#!/usr/bin/env python3
"""
Phase 2F-1c-E: READ-ONLY check of a mission's liveness record (<run_dir>/mission_liveness.json).

It never opens a MAVLink connection, never sends a command and never signals a process. It only answers:
is the mission process still updating its record, and which vehicles did it last see armed or airborne?

Exit codes: 0 ALIVE, 0 FINISHED with recovery confirmed, 2 STALE (mission may be dead: vehicles may be hovering with
nobody supervising them), 3 FINISHED but recovery not confirmed, 1 MISSING or CORRUPT.
A STALE verdict is an alert for a human, not a recovery action. Operator procedure: runbook (manual recovery section).
"""

import argparse
import json
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))

from uavx.flight.recovery_supervisor import Liveness, classify_liveness  # noqa: E402


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("path", help="mission_liveness.json")
    ap.add_argument("--stale-after-s", type=float, default=10.0)
    args = ap.parse_args(argv)
    v = classify_liveness(args.path, stale_after_s=args.stale_after_s)
    out = {"liveness": v.state.value, "age_s": None if v.age_s is None else round(v.age_s, 1), "detail": v.detail,
           "last_seen_armed_or_airborne": v.airborne, "mission_phase": v.record.get("mission_phase"),
           "recovery_status": v.record.get("recovery_status"), "pid": v.record.get("pid")}
    print(json.dumps(out, indent=2))
    if v.state == Liveness.ALIVE:
        return 0
    if v.state == Liveness.FINISHED:
        return 0 if v.record.get("recovery_status") == "CONFIRMED_LANDED_DISARMED" else 3
    if v.state == Liveness.STALE:
        print("ALERT: the mission stopped updating its record. Vehicles listed above may be airborne with NO "
              "supervision. Follow the runbook's manual recovery procedure. This tool sends nothing.", file=sys.stderr)
        return 2
    return 1


if __name__ == "__main__":
    sys.exit(main())
