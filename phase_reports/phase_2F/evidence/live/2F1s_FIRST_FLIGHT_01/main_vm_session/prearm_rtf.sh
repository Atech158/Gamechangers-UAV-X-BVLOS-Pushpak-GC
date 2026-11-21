# [WORKER] §6c rule 1, immediately before §9: read 80_rtf_status.json. Read-only; sends nothing.
source ~/gpu_worker/bench/2f1c/env.sh
$PY -I - $RUN/probes/80_rtf_status.json $RUN/probes/80_RTF_GATE_FAIL.json <<'PYEOF' | tee $RUN/probes/81_prearm_rtf.txt
import json, os, sys, datetime
s = json.load(open(sys.argv[1]))
age = (datetime.datetime.now(datetime.timezone.utc) - datetime.datetime.fromisoformat(s["wall_utc"].replace("Z", "+00:00"))).total_seconds()
avg = float(s["rtf_avg_15s"]) if s.get("rtf_avg_15s") not in (None, "") else None
fail_file = os.path.exists(sys.argv[2])
print(json.dumps(s)); print(f"status age {age:.1f}s rtf_avg_15s {avg} gate {s.get('gate')} fail_file {fail_file}")
ok = age <= 5.0 and avg is not None and avg >= 0.50 and s.get("gate") != "FAIL" and not fail_file
print("PREARM_RTF PASS" if ok else "PREARM_RTF FAIL: do not start the mission and do not arm")
sys.exit(0 if ok else 1)
PYEOF
