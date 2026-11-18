#!/usr/bin/env bash
# UAV-X 2F-1c cleanup gate (runbook revision 4). FAIL-CLOSED and READ-ONLY: it changes nothing.
# Exit 0 ONLY when every condition of the chosen path is positively confirmed; anything missing, contradictory,
# stale or UNKNOWN exits 1. §13 runs cleanup commands only inside `if bash $A/cleanup_gate.sh <path>; then ... fi`.
# usage: cleanup_gate.sh normal|never-armed        (RUN, A, PY, PRJ come from env.sh)
set -u
GATE_PATH=${1:-}
LOG=${RUN:-/nonexistent}/13_cleanup_gate.txt
refuse() { echo "CLEANUP_REFUSED [$GATE_PATH]: $*" | tee -a "$LOG" >&2; exit 1; }
ok() { echo "ok [$GATE_PATH]: $*" | tee -a "$LOG"; }

[ -n "${RUN:-}" ] && [ -d "$RUN" ] || { echo "CLEANUP_REFUSED: RUN is not set or not a directory" >&2; exit 1; }
[ -n "${A:-}" ] && [ -n "${PY:-}" ] && [ -n "${PRJ:-}" ] || refuse "A, PY or PRJ not set (source env.sh)"
echo "== cleanup gate $(date -u +%FT%TZ) path=$GATE_PATH" >> "$LOG"
case "$GATE_PATH" in normal|never-armed) ;; *) refuse "unknown path (use normal or never-armed)";; esac

# --- common to both paths ------------------------------------------------------------------------------------
[ ! -s "$RUN/BLOCKED" ] || refuse "unresolved safety condition(s) recorded in \$RUN/BLOCKED"
ok "no unresolved safety condition in \$RUN/BLOCKED"
if pgrep -f -- "--log-dir $RUN/run" > /dev/null; then refuse "mission process still running"; fi
ok "no mission process for this run"
if [ -s "$RUN/probes/recorder.pid" ] && kill -0 "$(cat "$RUN/probes/recorder.pid")" 2> /dev/null; then
  refuse "telemetry recorder still running (it owns the extra_out ports); stop it first (§12)"
fi
ok "telemetry recorder not running"
[ -s "$RUN/manifest.json" ] || refuse "no manifest: the vehicles cannot be checked independently"

# --- path-specific evidence --------------------------------------------------------------------------------
CONSOLE=$RUN/mission_console.txt
if [ "$GATE_PATH" = normal ]; then
  [ -s "$RUN/mission_exit.txt" ] || refuse "no mission_exit.txt: exit status unknown"
  grep -Eq '^exit=0 ' "$RUN/mission_exit.txt" || refuse "mission exit is not 0: $(head -1 "$RUN/mission_exit.txt")"
  ok "mission exit 0"
  [ -s "$CONSOLE" ] || refuse "no mission console"
  ! grep -q "RECOVERY NOT CONFIRMED" "$CONSOLE" || refuse "console reports RECOVERY NOT CONFIRMED"
  grep -q "Recovery confirmed: every vehicle landed and disarmed." "$CONSOLE" || refuse "no 'Recovery confirmed' line"
  ok "console: recovery confirmed, no unconfirmed line"
  SUMMARY=$(sed -n 's/.*Summary JSON Log: *//p' "$CONSOLE" | tail -1)
  [ -n "$SUMMARY" ] || refuse "no 'Summary JSON Log:' line"
  case "$SUMMARY" in /*) ;; *) SUMMARY=$PRJ/$SUMMARY;; esac
  "$PY" -I - "$SUMMARY" <<'EOF' || refuse "summary JSON does not confirm recovery (see message above)"
import json, sys
try:
    s = json.load(open(sys.argv[1]))
    tl = s["fleet_diagnostics"]["safety_timeline"]
except Exception as exc:
    sys.exit(f"summary unreadable or without safety_timeline: {exc!r}")
problems = []
if tl.get("recovery_status") != "CONFIRMED_LANDED_DISARMED":
    problems.append(f"recovery_status={tl.get('recovery_status')!r}")
if tl.get("airborne_after_recovery") != []:
    problems.append(f"airborne_after_recovery={tl.get('airborne_after_recovery')!r}")
if tl.get("recovery_completed_epoch_s") is None:
    problems.append("recovery_completed_epoch_s missing")
if s.get("termination_reason") == "RECOVERY_UNCONFIRMED":
    problems.append("termination_reason=RECOVERY_UNCONFIRMED")
if problems:
    sys.exit("summary: " + "; ".join(problems))
print("summary: recovery_status CONFIRMED_LANDED_DISARMED, nobody airborne, termination", s.get("termination_reason"))
EOF
  ok "summary JSON confirms recovery"
else   # never-armed
  if grep -Eqi 'manual|send-keys' "$RUN/operator_log.txt" 2> /dev/null; then
    refuse "operator log records a manual vehicle action: not a never-armed run"
  fi
  if [ -e "$RUN/mission.pid" ] || [ -e "$CONSOLE" ]; then
    [ -s "$RUN/mission_exit.txt" ] || refuse "mission was started but has no mission_exit.txt"
    [ -s "$CONSOLE" ] || refuse "mission was started but its console is empty: no positive evidence"
    ! grep -q "Speed limit configured" "$CONSOLE" || refuse "a takeoff sequence was entered (Speed limit configured)"
    ! grep -q "takeoff refused" "$CONSOLE" || refuse "a takeoff sequence was entered (takeoff refused): use the normal path"
    grep -Eq "Initialization failed|Fleet preflight FAILED; nothing takes off|Takeoff refused: the fleet connection check has not passed|Mission stopped before takeoff|no further launch wave is started" "$CONSOLE" \
      || refuse "no recognised pre-takeoff stop line: no positive evidence that takeoff was never commanded"
    ok "console: takeoff never entered, pre-takeoff stop line present"
  else
    ok "mission never started (no mission.pid, no console)"
  fi
fi

# --- both paths: independent, fresh confirmation of BOTH vehicles -------------------------------------------
"$PY" -I "$A/vehicle_probe.py" state --manifest "$RUN/manifest.json" --seconds 10 > "$RUN/probes/50_state_gate_$GATE_PATH.json"
rc=$?
[ $rc -eq 0 ] || refuse "independent probe did not confirm both vehicles landed and disarmed (exit $rc; verdict $(sed -n 's/.*"verdict": "\([A-Z_]*\)".*/\1/p' "$RUN/probes/50_state_gate_$GATE_PATH.json" | tail -1))"
"$PY" -I -c 'import json,sys; r=json.load(open(sys.argv[1])); sys.exit(0 if r.get("verdict")=="TRUE" and all(v["landed_and_disarmed"]=="TRUE" for v in r["vehicles"].values()) and len(r["vehicles"])==2 else 1)' \
  "$RUN/probes/50_state_gate_$GATE_PATH.json" || refuse "probe report is not TRUE for both vehicles"
ok "independent probe: both vehicles landed and disarmed, telemetry fresh"
echo "CLEANUP_PERMITTED [$GATE_PATH] $(date -u +%FT%TZ)" | tee -a "$LOG"
exit 0
