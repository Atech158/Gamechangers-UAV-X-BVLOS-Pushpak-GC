#!/usr/bin/env bash
# make_pins_p18.sh MANIFEST OUT CONFIG
# Uses the already-exported M / NF_* from env_p18.sh. Do not source env_nf.sh
# here: that file hard-sets M to mission-nf and would hash the wrong config.
set -euo pipefail
MAN=$(readlink -f "$1")
OUT=$2
CFG=$3
: "${M:?M must be set to the P1.8 mission checkout}"
: "${PYTHON:?}"
: "${NF_MISSION_COMMIT:?}"
: "${NF_OVL:?}"
: "${NF_AP_SHA:?}"
: "${NF_WB_SHA:?}"
test -f "$M/$CFG" || { echo "STOP: missing $M/$CFG"; exit 1; }
"$PYTHON" -c "import json,sys;m=json.load(open(sys.argv[1]));print('manifest vehicles',[(v['name'],v['sysid']) for v in m['vehicles']])" "$MAN"
MSHA=$(sha256sum < "$MAN" | cut -d' ' -f1)
: "${CAMPAIGN_CFG:?}"
test -f "$M/$CAMPAIGN_CFG"
CAMSHA=$(sha256sum < "$M/$CAMPAIGN_CFG" | cut -d' ' -f1)
CSHA=$(sha256sum < "$M/$CFG" | cut -d' ' -f1)
cat > "$OUT" <<JSON
{"mission_commit": "$NF_MISSION_COMMIT",
 "label": "P1.8 multi-wave campaign official 6m pads",
 "engine": "webots-v1-8d78791",
 "files": {"$CAMPAIGN_CFG": "$CAMSHA", "$CFG": "$CSHA", "config/uavsim_link_failsafe_overlay.parm": "$NF_OVL", "$MAN": "$MSHA"},
 "processes": {"arducopter": "$NF_AP_SHA", "webots-bin": "$NF_WB_SHA"},
 "sitl_last_defaults_sha256": "$NF_OVL", "manifest": "$MAN", "config": "$CFG"}
JSON
cat "$OUT"
