#!/usr/bin/env bash
# UAV-X 2F-1c cleanup gate (runbook revision 10: + manual-command records RV6-2, allow-list, TELEMETRY_INIT class). FAIL-CLOSED and READ-ONLY: it changes nothing.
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

# --- manual command records (rev 7, RV6-2), both paths -------------------------------------------------------
# Every manual command must be a well-formed MANUAL_CMD record of THIS run. Only authorized Appendix A commands to
# disarmed vehicles (class APPENDIX_A_DISARMED, with APPENDIX_A_AUTHORIZATION.txt) are acceptable, and only on the
# never-armed path of a run that started no mission. Any other manual mention in operator_log.txt refuses.
"$PY" -I - "$RUN" "${RUN_ID:-}" "$GATE_PATH" <<'EOF' || refuse "manual command records missing, inconsistent or not permitted here (see message above)"
import base64, binascii, os, re, sys
run, run_id, path = sys.argv[1:4]
def fail(msg):
    sys.exit("manual commands: " + msg)
def lines(name):
    p = os.path.join(run, name)
    return open(p, errors="replace").read().splitlines() if os.path.exists(p) else []
if not run_id:
    fail("RUN_ID is not set (source env.sh)")
recs = lines("manual_commands.log")
recset = set(recs)
for l in lines("operator_log.txt"):
    if re.search(r"(?i)manual|send-keys", l) and l not in recset:
        fail("operator_log.txt mentions a manual action that is not a MANUAL_CMD record: " + l[:120])
KEYS = ["v", "run", "id", "phase", "class", "vehicle", "sysid", "pane", "cmd_b64", "reason_b64", "utc"]
by_id = {}
for n, l in enumerate(recs, 1):
    parts = l.split(" ")
    if parts[0] != "MANUAL_CMD" or any("=" not in x for x in parts[1:]):
        fail(f"record {n}: malformed")
    kv = dict(x.split("=", 1) for x in parts[1:])
    if list(kv) != KEYS or len(parts) != len(KEYS) + 1:
        fail(f"record {n}: fields differ from {KEYS}")
    if kv["v"] != "1" or kv["run"] != run_id:
        fail(f"record {n}: version or run id does not match this run")
    if kv["class"] not in ("APPENDIX_A_DISARMED", "TELEMETRY_INIT"):          # rev 10: + §6b telemetry init
        fail(f"record {n}: class {kv['class']!r} is not an authorized disarmed validation command")
    if kv["phase"] not in ("ATTEMPT", "SENT", "NO_SEND", "SEND_FAILED"):
        fail(f"record {n}: unknown phase")
    if (kv["vehicle"], kv["sysid"]) not in (("0", "1"), ("1", "2")):
        fail(f"record {n}: vehicle/sysid inconsistent")
    try:
        cmd = base64.b64decode(kv["cmd_b64"], validate=True).decode()
    except (binascii.Error, ValueError, UnicodeDecodeError):
        fail(f"record {n}: command encoding invalid")
    if cmd not in ({"TELEMETRY_INIT": ("long SET_MESSAGE_INTERVAL 245 1000000",)}.get(kv["class"]) or
                   ("long REQUEST_MESSAGE 148", "long SET_MESSAGE_INTERVAL 245 1000000")):   # rev 8/9/10 allow-list
        fail(f"record {n}: command {cmd!r} is not the allow-listed non-mutating Appendix A command")
    by_id.setdefault(kv["id"], []).append(kv)
for k, rs in by_id.items():
    phases = [r["phase"] for r in rs]
    if len(rs) != 2 or phases[0] != "ATTEMPT" or phases[1] == "ATTEMPT":
        fail(f"id {k}: needs exactly one ATTEMPT followed by one outcome, found {phases}")
    if any(rs[0][f] != rs[1][f] for f in ("class", "vehicle", "sysid", "cmd_b64")):
        fail(f"id {k}: outcome does not match its attempt")
if recs:
    t = "\n".join(lines("APPENDIX_A_AUTHORIZATION.txt"))
    apx_ok = bool(run_id in t and re.search(r"(?i)appendix a", t) and re.search(r"(?i)disarmed", t))
    flt_ok = run_id in "\n".join(lines("FLIGHT_AUTHORIZATION.txt"))
    n_apx = sum(1 for rs in by_id.values() if rs[0]["class"] == "APPENDIX_A_DISARMED")
    n_ti = len(by_id) - n_apx
    if n_apx:
        if path != "never-armed":
            fail(f"{n_apx} manual command(s) recorded: manual commands are prohibited in a mission run")
        if os.path.exists(os.path.join(run, "mission.pid")):
            fail("manual commands recorded in a run that started a mission")
        if not apx_ok:
            fail("no APPENDIX_A_AUTHORIZATION.txt naming this RUN_ID, 'Appendix A' and 'disarmed'")
    if n_ti and not (apx_ok or flt_ok):                    # rev 10: telemetry init needs a run authorization
        fail("telemetry-init records without APPENDIX_A_AUTHORIZATION.txt or FLIGHT_AUTHORIZATION.txt naming this RUN_ID")
    print(f"manual commands: {n_apx} authorized Appendix A disarmed command(s), {n_ti} telemetry-init request(s); "
          f"all records consistent")
else:
    print("manual commands: none recorded and none mentioned")
EOF
ok "manual command records verified"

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
"$PY" -I -c 'import json,sys; r=json.load(open(sys.argv[1])); n=len(json.load(open(sys.argv[2]))["vehicles"]); sys.exit(0 if r.get("verdict")=="TRUE" and all(v["landed_and_disarmed"]=="TRUE" for v in r["vehicles"].values()) and 1 <= n <= 2 and len(r["vehicles"])==n else 1)' \
  "$RUN/probes/50_state_gate_$GATE_PATH.json" "$RUN/manifest.json" || refuse "probe report is not TRUE for every manifest vehicle"
ok "independent probe: both vehicles landed and disarmed, telemetry fresh"
echo "CLEANUP_PERMITTED [$GATE_PATH] $(date -u +%FT%TZ)" | tee -a "$LOG"
exit 0
