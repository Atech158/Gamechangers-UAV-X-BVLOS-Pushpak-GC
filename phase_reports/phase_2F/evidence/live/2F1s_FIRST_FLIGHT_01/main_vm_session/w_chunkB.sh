trap "echo CHUNK_B_END" EXIT
echo "=== S5 $(date -u +%T)"
# [WORKER]
source ~/gpu_worker/bench/2f1c/env.sh
for f in $A/official_${NV}uav.yaml $A/gazebo-iris-gimbal.official.parm; do [ -s "$f" ] || echo "STOP: missing $f"; done
docker exec $C mkdir -p /tmp/uavx_phase2e
docker cp $A/official_${NV}uav.yaml $C:$SC                          # 2F-1s: NV=1 stages the official 1-UAV scenario
docker cp $A/gazebo-iris-gimbal.official.parm $C:$PARM
docker exec $C sha256sum $SC $PARM | tee $RUN/00_parm_sha.txt
#   must show 9ff6c3bf… (NV=2) or 198d1dee… (NV=1) for the scenario and 82fca059… for the parm; otherwise STOP
docker exec $C grep -n "count:\|official.parm" $SC | tee -a $RUN/00_parm_sha.txt   # fleet count: 2; parm path = $PARM
if leftover_mission_check > $RUN/05_mission_process_check.txt 2>&1; then      # rev 7 (RV6-3): re-check right before up
date +%s > $RUN/T0; date +%z > $RUN/T0_tz
echo "deadline_epoch=$(( $(cat $RUN/T0) + 720 ))  tz=$(cat $RUN/T0_tz)" | tee $RUN/T0_deadline.txt
timeout 420 docker exec $C bash -lc "source /opt/ros/humble/setup.bash; cd /workspace/uavsim; \
  ./bin/uavsim up $SC --team pushpak_2f1c --seed 1308 2>&1" > $RUN/01_up.txt; echo "up rc=$? at $(el)s" | tee -a $RUN/01_up.txt
docker cp $C:/tmp/uavsim/rescue/manifest.json $RUN/manifest.json && ls -l $RUN/manifest.json
else
  cat $RUN/05_mission_process_check.txt; echo "$(date -u +%FT%TZ) STOP: mission controller check failed before uavsim up (RV6-3); nothing started, nothing signalled" | tee -a $RUN/operator_log.txt
fi
source ~/gpu_worker/bench/2f1c/env.sh; grep -q "^up rc=0 " $RUN/01_up.txt || { echo "STOP: up rc not 0"; exit 1; }
echo "=== S6 $(date -u +%T)"
# [WORKER], after "up rc=0"
source ~/gpu_worker/bench/2f1c/env.sh
GZN=$(pgrep -fc '^gz sim'); GZ=$(pgrep -f '^gz sim' | head -1); echo "gz_count=$GZN gz_pid=$GZ" | tee $RUN/probes/11_gz_pid.txt
#   STOP unless gz_count=1
nohup bash $A/affinity_keeper.sh $RUN/probes/11_affinity.log 2 3-7 5 > /dev/null 2>&1 & echo $! > $RUN/probes/keeper.pid
sleep 12
GZ=$(pgrep -f '^gz sim' | head -1)
{ echo "== gz main thread (TID == PID $GZ)"; taskset -cp $GZ                 # expect: current affinity list: 2
  ps -L -o tid=,psr=,comm= -p $GZ | awk -v g=$GZ '$1==g {print "main thread tid="$1" running on cpu "$2}'   # expect cpu 2
  echo "== other gz threads (expect 3-7 only)"
  for t in $(ps -L -o tid= -p $GZ); do [ "$t" = "$GZ" ] || taskset -cp $t; done | awk -F': ' '{print $2}' | sort | uniq -c
  echo "== arducopter (expect 3-7)"; for p in $(pgrep -x arducopter); do taskset -cp $p; done
  echo "== keeper log"; tail -3 $RUN/probes/11_affinity.log; } | tee $RUN/probes/11_affinity_verify.txt
grep -q "gz_count=1 " $RUN/probes/11_gz_pid.txt || { echo "STOP: gz_count not 1"; exit 1; }
echo "=== S6c $(date -u +%T)"
# [WORKER] start once after §5 "up rc=0"; runs until §13. Read-only: it never sends anything.
source ~/gpu_worker/bench/2f1c/env.sh
nohup bash -c "docker exec $C bash -lc 'gz topic -e -t /stats' | $PY -I $PRJ/scripts/rtf_monitor.py --out $RUN/probes/80_rtf.csv \
  --status $RUN/probes/80_rtf_status.json --fail-file $RUN/probes/80_RTF_GATE_FAIL.json" > $RUN/probes/80_rtf_console.txt 2>&1 &
echo $! >> $RUN/probes/probes.pids; sleep 20; cat $RUN/probes/80_rtf_status.json; echo
echo "=== S6b $(date -u +%T)"
# [WORKER] §6b telemetry initialization (rev 10). Paste as ONE block. Telemetry requests only; no mission is running.
source ~/gpu_worker/bench/2f1c/env.sh; cd $RUN/probes
telemetry_init() {
  local CSV=$RUN/probes/30_record_T0.csv v s since
  case "${NV:-}" in 1|2) ;; *) echo "STOP: NV (fleet size) is '${NV:-}', not 1 or 2 (source env.sh)"; return 1;; esac   # never pass with zero vehicles
  [ -z "$(ss -Hlun 'sport = :14750 or sport = :14751')" ] || { echo "STOP: extra_out ports busy"; return 1; }
  nohup taskset -c 0,1 $PY -I $A/vehicle_probe.py record --manifest $RUN/manifest.json --out $CSV > 30_record_T0_console.txt 2>&1 &
  echo $! > recorder.pid; echo $CSV > recorder.csv_path; sleep 8
  for v in $(seq 0 $((NV - 1))); do                       # 2F-1s: NV vehicles (1 or 2)
    s=$((v + 1))
    send_verified $v tcp:127.0.0.1:57$((6 + v))0 $s "$TELEMETRY_INIT_CMD" $CSV || return 1
    sleep 8
    since=$(date -d "$(grep ' phase=ATTEMPT ' $RUN/manual_commands.log | tail -1 | sed 's/.* utc=//')" +%s)
    $PY -I $A/vehicle_probe.py route --command 511 --fleet $NV --csv $CSV --target $s --since $since --window 15 | tee -a $RUN/probes/T0_telemetry_$s.json
    [ "${PIPESTATUS[0]}" -eq 0 ] || return 1
  done
}
if telemetry_init; then oplog "§6b telemetry init PASS ($NV vehicle(s))"; else blocked "§6b telemetry init FAILED: see probes/T0_telemetry_*.json; do not continue to §7"; fi
# then: §12 "Stopping the recorder" block (it reads recorder.csv_path)
echo "=== S12 stop recorder $(date -u +%T)"
# [WORKER]
source ~/gpu_worker/bench/2f1c/env.sh
R=$(cat $RUN/probes/recorder.pid); kill -TERM $R
for i in $(seq 1 30); do kill -0 $R 2>/dev/null || break; sleep 1; done
if kill -0 $R 2>/dev/null; then
  blocked "recorder pid $R did not exit after SIGTERM; probes cannot take the ports"     # never SIGKILL; escalate
elif ! tail -1 "$(cat $RUN/probes/recorder.csv_path 2>/dev/null || echo $RUN/probes/30_record.csv)" | grep -q "^# vehicle_probe record end .* reason SIGTERM"; then   # rev 10: the CSV this recorder wrote
  blocked "recorder exited without its end marker; recording integrity unknown"
elif [ -n "$(ss -Hlun 'sport = :14750 or sport = :14751')" ] || ! ss -Hlun > /dev/null; then
  blocked "extra_out ports still bound (or ss unavailable) after the recorder exited"
else
  oplog "recorder stopped cleanly; ports 14750/14751 free"
fi
[ -s $RUN/BLOCKED ] && { echo "STOP: BLOCKED file non-empty"; cat $RUN/BLOCKED; exit 1; }
echo "=== S7 $(date -u +%T)"
# [WORKER]
source ~/gpu_worker/bench/2f1c/env.sh
$PY -I - $RUN/manifest.json $A <<'EOF' | tee $RUN/probes/20_manifest_identity.txt
import json, sys
sys.path.insert(0, sys.argv[2]); from vehicle_probe import parse_extra_out   # rev 8: the probe's own parser
m = json.load(open(sys.argv[1]))
v = [(x["name"], x["sysid"], x["endpoints"]["mavlink"], parse_extra_out(x["endpoints"]["extra_out"], x["name"]),
      x["endpoints"].get("sysid", x["sysid"])) for x in m["vehicles"]]
print(v)
import os
nv = int(os.environ["NV"])                                    # 2F-1s: the run's declared fleet size (env.sh)
assert nv in (1, 2) and len(v) == nv, f"manifest has {len(v)} vehicle(s), run declared NV={nv}"
assert [x[0] for x in v] == ["ardupilot_iris_gimbal_0", "ardupilot_iris_gimbal_1"][:nv], "names"
assert [x[1] for x in v] == [1, 2][:nv], "sysids"
assert all(x[4] == x[1] for x in v), "endpoint sysid differs from vehicle sysid"
assert len({x[2] for x in v}) == nv and len({x[3] for x in v}) == nv, "endpoints not unique"   # 2F-1s: per vehicle
print("IDENTITY OK")
EOF
taskset -c 0,1 $PY -I $A/vehicle_probe.py state --manifest $RUN/manifest.json --seconds 15 > $RUN/probes/21_state_pretakeoff.json; echo "probe exit $?"
$PY -I - $RUN/probes/21_state_pretakeoff.json <<'EOF' | tee $RUN/probes/21_pretakeoff_summary.txt
import json, math, sys
r = json.load(open(sys.argv[1])); pads = {"1": (-356.0, -15.0), "2": (-356.0, -9.0)}
for s, v in r["vehicles"].items():
    p = v["position"]
    near = p.get("valid") and math.hypot(p["enu_x"] - pads[s][0], p["enu_y"] - pads[s][1]) <= 2.0
    print(s, v["name"], "landed_and_disarmed", v["landed_and_disarmed"], "| battery", v["battery"]["status"], v["battery"]["pct"],
          "| position valid", p.get("valid"), "within 2 m of pad", bool(near), "| ages", v["ages_s"])
print("foreign", r["foreign_by_sysid_comp_type"], "| verdict", r["verdict"])
EOF
echo "=== PREARM RTF $(date -u +%T) T0+$(el)s"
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
