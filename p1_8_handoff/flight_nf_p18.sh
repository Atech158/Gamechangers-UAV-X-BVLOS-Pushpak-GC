#!/usr/bin/env bash
# P1.8 two-UAV campaign runtime acceptance on official 6 m pads.
# usage:
#   MODE=flight N_SPAWN=2 FLIGHT_ID=P1.8-2UAV-MULTIHOP-01 WAITN=3600 bash flight_nf_p18.sh
set -euo pipefail
source "$HOME/grokbot_runs/pipeline/env_p18.sh"
MODE=${MODE:-flight}
FLIGHT_ID=${FLIGHT_ID:?set FLIGHT_ID}
N=${N_SPAWN:-2}
CFG=${CFG:-config/p1_8_1km_mission.yaml}
# 3600 polls x 5 s = 5 hours wall time; at 0.25 RTF 3600 sim-s alone takes 4 h, plus overhead.
# This is a watchdog, not proof of completion; lower RTF may exceed it.
WAITN=${WAITN:-3600}
EXTRA_ARGS=${EXTRA_ARGS:-}
R=$EV/$FLIGHT_ID
mkdir -p "$R" "$PUSHPAK_WEBOTS_WORK/runs"
cd "$W"
L=$R/steps.log
step(){ echo "$1=$2 $(date -u +%T) IST=$(TZ=Asia/Kolkata date +%Y-%m-%dT%H:%M:%S)" | tee -a "$L"; }
nf_cleanup() {
  local rc=$?
  if [ -n "${RUN:-}" ] && [ -z "${NF_DID_DOWN:-}" ]; then
    bash "$NF_SCRIPTS/nf_down.sh" "$RUN" >> "$R/down.txt" 2>&1 || true
    echo "CLEANUP_DOWN rc=$rc $(date -u +%T)" >> "$L" || true
  fi
}
trap nf_cleanup EXIT
echo "LABEL=$NF_LABEL FLIGHT_ID=$FLIGHT_ID MODE=$MODE N=$N CFG=$CFG SCENE=${PUSHPAK_TEST_SCENE:-} $(date -u +%FT%TZ)" | tee "$L"

# P1.8 is a two-vehicle (searcher + relay) card. Refuse a 1-UAV spawn.
if ! [[ "$N" =~ ^[0-9]+$ ]] || [ "$N" -ne 2 ]; then
  echo "STOP: P1.8 requires exactly N_SPAWN=2; got N=$N" | tee -a "$L"
  step N_VEHICLES 1
  exit 1
fi

if [ "${P18_CONFIRM_SPAWN_SOURCE:-}" != "official-draw+test-only-spawner" ] || [ "$PUSHPAK_TEST_SCENE" != "$NF_GEN/webots/scene/pushpak_test_scene_p1_8.json" ] || [ ! -f "$PUSHPAK_TEST_SCENE" ]; then
  echo "STOP: labelled official-draw+test-only-spawner setup required" | tee -a "$L"
  exit 1
fi
echo "spawn_source=$P18_CONFIRM_SPAWN_SOURCE LABEL=$NF_LABEL" | tee -a "$L"

nf_hold_slot || { step SLOT 1; exit 1; }
step SLOT 0

# refuse if a sim is already up
busy_docker=$(D ps -q 2>/dev/null || true)
if pgrep -x arducopter >/dev/null || pgrep -x webots-bin >/dev/null || [ -n "$busy_docker" ]; then
  step SPOT_BUSY 1; exit 1
fi

nf_gate > "$R/gate.txt" 2>&1; G=$?; step GATE $G; [ $G = 0 ] || { cat "$R/gate.txt"; exit 1; }

if [ ! -f "$NF_SCRIPTS/start_xorg_nf.sh" ]; then
  step NO_XORG_SCRIPT 1; exit 1
fi
bash "$NF_SCRIPTS/start_xorg_nf.sh" > "$R/xorg.txt" 2>&1; X=$?; step XORG $X; [ $X = 0 ] || { cat "$R/xorg.txt"; exit 1; }

RUN=$PUSHPAK_WEBOTS_WORK/runs/$(date -u +%Y%m%dT%H%M%SZ)_n${N}_$FLIGHT_ID
mkdir -p "$RUN"
# Official 6 m pads come from the 1 km generator / official GCS site template.
# The scene is used only by the world generator and scorer, never by mission runtime.
UP_ARGS=(--pushpak-test-world --late-spawn-schedule-out "$RUN/project/worlds/late_spawn_schedule.json")
"$PYTHON" "$HOME/grokbot_runs/pipeline/nf_up_1km_p18.py" --n "$N" --run-dir "$RUN" "${UP_ARGS[@]}" > "$R/up.txt" 2>&1
step UP $?
[ -f "$R/up.txt" ] && cat "$R/up.txt" >> "$L"

nf_wait_ready "$N" >> "$L" 2>&1; step READY $?
MAN=$RUN/manifest.json
echo "run $RUN scene=${PUSHPAK_TEST_SCENE:-} n=$N" >> "$L"
cp "$RUN/engine.txt" "$RUN/world.sha256" "$RUN/param_overlays.txt" "$RUN/renderer.txt" "$MAN" "$R/" 2>/dev/null || true

if [ ! -x "$PYTHON" ]; then step NO_PYTHON 1; exit 1; fi
"$PYTHON" "$W/webots/scripts/sitl_accel_cal.py" "$RUN" > "$R/accel_cal.json" 2>&1; step ACCEL_CAL $?
sleep 45
"$PYTHON" "$W/webots/scripts/safety_param_probe.py" --manifest "$MAN" --seconds 20 --out "$R/prearm_probe.json" > /dev/null 2>&1; step PREARM_PROBE $?

# Frame-check both vehicles (searcher index 0, relay index 1).
fc=0
"$PYTHON" "$IN/frame_check.py" --repo "$M" --manifest "$MAN" --vehicle ardupilot_iris_gimbal_0 --out "$R/frame_before.json" > "$R/frame_before.txt" 2>&1 || fc=$?
step FRAME $fc
if [ "$fc" -ne 0 ]; then
  echo "FRAME_CHECK failed (see frame_before.txt); tearing down" >> "$L"
  bash "$NF_SCRIPTS/nf_down.sh" "$RUN" > "$R/down.txt" 2>&1; step DOWN_FRAME $?
  exit 4
fi
fc1=0
"$PYTHON" "$IN/frame_check.py" --repo "$M" --manifest "$MAN" --vehicle ardupilot_iris_gimbal_1 --out "$R/frame_before_1.json" > "$R/frame_before_1.txt" 2>&1 || fc1=$?
step FRAME_1 $fc1
if [ "$fc1" -ne 0 ]; then
  echo "FRAME_CHECK_1 failed; tearing down" >> "$L"
  bash "$NF_SCRIPTS/nf_down.sh" "$RUN" > "$R/down.txt" 2>&1; step DOWN_FRAME_1 $?
  exit 4
fi
if [ "$N" -ge 6 ]; then
  fc5=0
  "$PYTHON" "$IN/frame_check.py" --repo "$M" --manifest "$MAN" --vehicle ardupilot_iris_gimbal_5 --out "$R/frame_before_5.json" > "$R/frame_before_5.txt" 2>&1 || fc5=$?
  step FRAME_5 $fc5
  if [ "$fc5" -ne 0 ]; then
    echo "FRAME_CHECK_5 failed; tearing down" >> "$L"
    bash "$NF_SCRIPTS/nf_down.sh" "$RUN" > "$R/down.txt" 2>&1; step DOWN_FRAME_5 $?
    exit 4
  fi
fi

for i in $(seq 1 60); do
  "$PYTHON" -c "import json,sys;r=json.load(open(sys.argv[1]))['ready'];sys.exit(0 if r and all(v is True for v in r.values()) else 1)" "$MAN" && break
  sleep 2
done
"$PYTHON" -c "import json,sys;r=json.load(open(sys.argv[1]))['ready'];print(r);sys.exit(0 if r and all(v is True for v in r.values()) else 1)" "$MAN" >> "$L" 2>&1
RD=$?; step MANIFEST_READY $RD
if [ $RD != 0 ]; then
  bash "$NF_SCRIPTS/nf_down.sh" "$RUN" > "$R/down.txt" 2>&1; step DOWN_NOT_READY $?; exit 4
fi

# Record official pad spacing in the evidence dir (6 m expected between UAV 0 and 1).
"$PYTHON" -c "
import json,math,sys
m=json.load(open(sys.argv[1]))
vs=m['vehicles']
print('n_vehicles', len(vs))
for v in vs:
    e=v['spawn']['enu']
    print(v['name'], v['sysid'], tuple(e[:3]))
if len(vs)>=2:
    a=vs[0]['spawn']['enu']; b=vs[1]['spawn']['enu']
    d=math.hypot(a[0]-b[0], a[1]-b[1])
    print('pad0_to_pad1_m', round(d,3))
    if abs(d-6.0)>0.05 or any(abs(x-y)>0.05 for x,y in zip(a[:2],[-606,-15])) or any(abs(x-y)>0.05 for x,y in zip(b[:2],[-606,-9])):
        print('WARN: official 6 m pad spacing not observed:', d)
        sys.exit(2)
" "$MAN" > "$R/pad_spacing.txt" 2>&1 || PAD=$?
PAD=${PAD:-0}
cat "$R/pad_spacing.txt"; step PAD_SPACING $PAD
if [ $PAD != 0 ]; then
  echo "STOP: official 6 m pad spacing check failed" >> "$L"
  bash "$NF_SCRIPTS/nf_down.sh" "$RUN" > "$R/down.txt" 2>&1; step DOWN_PADS $?
  exit 4
fi

if [ "$MODE" = precheck ]; then
  nf_proc > "$R/proc.txt"
  "$NF_WEBOTS/webots" --version > "$R/webots_version.txt" 2>&1 || true
  "$NF_AP" --help 2>&1 | head -3 > "$R/ap_help.txt" || true
  strings "$NF_AP" | grep -m3 -E "ArduCopter V[0-9]" > "$R/ap_version.txt" || true
  bash "$NF_SCRIPTS/nf_down.sh" "$RUN" > "$R/down.txt" 2>&1; step DOWN $?
  echo "PRECHECK DONE LABEL=$NF_LABEL" >> "$L"
  exit 0
fi

[ -n "$CFG" ] || { step NO_CFG 1; bash "$NF_SCRIPTS/nf_down.sh" "$RUN" > "$R/down.txt" 2>&1; exit 1; }
[ -f "$M/$CFG" ] || { step MISSING_CFG 1; bash "$NF_SCRIPTS/nf_down.sh" "$RUN" > "$R/down.txt" 2>&1; exit 1; }

bash "$HOME/grokbot_runs/pipeline/make_pins_p18.sh" "$MAN" "$R/flight_pins.json" "$CFG" > "$R/pins_console.txt" 2>&1; step PINS $?
nf_proc > "$R/proc_before.txt"
(while sleep 5; do nf_proc; done) > "$R/proc_during.txt" 2>&1 & PM=$!

cd "$M"
tmux new -d -s p18mission "$PYTHON scripts/run_mission_campaign.py --config $CFG --campaign $CAMPAIGN_CFG --uavsim-manifest $MAN --log-root $R/mission > $R/mission_console.txt 2>&1; echo MISSION_EXIT=\$? > $R/exit.txt"
NF_DID_DOWN=1 # Once launched, never automatically tear down on script errors.
step MISSION_STARTED 0
for i in $(seq 1 "$WAITN"); do [ -s "$R/exit.txt" ] && break; sleep 5; done
kill $PM 2>/dev/null || true
cat "$R/exit.txt" >> "$L" 2>/dev/null || echo "NO EXIT after wait - left running" >> "$L"
X=$(sed -n 's/MISSION_EXIT=//p' "$R/exit.txt" 2>/dev/null || true)
"$PYTHON" "$W/webots/scripts/safety_param_probe.py" --manifest "$MAN" --seconds 20 --out "$R/post_probe.json" > /dev/null 2>&1 || true
case "$X" in
  0|1|2|3)
    # Campaign exit alone does not prove both vehicles clean-landed. Operator must verify.
    NF_DID_DOWN=1
    echo "NO TEARDOWN: verify both vehicles landed and disarmed before teardown" >> "$L"
    nf_proc > "$R/proc_after.txt"
    cp -r "$RUN/evidence" "$MAN" "$RUN/param_overlays.txt" "$RUN/engine.txt" "$R/" 2>/dev/null || true
    ;;
  *)
    NF_DID_DOWN=1
    echo "NO TEARDOWN: exit '$X' - vehicle state must be checked (post_probe.json)" >> "$L"
    step LEFT_RUNNING 1
    ;;
esac
echo "FLIGHT DONE LABEL=$NF_LABEL $(date -u +%T)" >> "$L"
