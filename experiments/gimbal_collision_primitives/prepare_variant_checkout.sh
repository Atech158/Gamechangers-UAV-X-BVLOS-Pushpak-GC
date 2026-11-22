#!/bin/bash
# EXPERIMENTAL / UNTESTED. Creates an ISOLATED copy of the organizer workspace with the primitive-collision gimbal.
# It never modifies the official checkout: it clones it into a new directory, checks out the pinned commit, verifies
# the original model.sdf checksum, applies the reviewed patch and verifies the result's checksum.
#
# usage: prepare_variant_checkout.sh <official checkout> <new variant dir> <this experiment dir>
#   e.g. prepare_variant_checkout.sh ~/gpu_worker/meity_grand_challenge ~/gpu_worker/meity_grand_challenge_gimbal_exp \
#        ~/gpu_worker/bench/gimbal_exp
set -euo pipefail
OFFICIAL=$1; VARIANT=$2; EXP=$3
PIN=d42d39e756a55d6828a47d74d311b6ac91f96b39
ORIG_SHA=d1b64a418d36bcd8eb416a22ac6af2bd3328fcc1ca05f073e13e86fbd55989ae      # official gimbal model.sdf at $PIN
VARIANT_SHA=a668acae205fbbfc4efde0bd32f2850222389d5fd156b3c4b4585c5805b03176   # model_variant/gimbal_small_3d/model.sdf
PATCH_SHA=0b288818ad679f2aa4b46f9e38aeffa5b9afb8805e1a572ff666b12222713374
[ -e "$VARIANT" ] && { echo "REFUSE: $VARIANT already exists"; exit 2; }
[ "$(realpath -m "$VARIANT")" = "$(realpath "$OFFICIAL")" ] && { echo "REFUSE: variant dir is the official checkout"; exit 2; }
echo "$PATCH_SHA  $EXP/gimbal_small_3d_primitive_collisions.patch" | sha256sum -c --quiet
git clone -q --no-hardlinks "$OFFICIAL" "$VARIANT"
git -C "$VARIANT" checkout -q "$PIN"
echo "$ORIG_SHA  $VARIANT/uavsim/models/gimbal_small_3d/model.sdf" | sha256sum -c --quiet
git -C "$VARIANT" apply --whitespace=nowarn "$EXP/gimbal_small_3d_primitive_collisions.patch"
echo "$VARIANT_SHA  $VARIANT/uavsim/models/gimbal_small_3d/model.sdf" | sha256sum -c --quiet
git -C "$VARIANT" status --short
echo "VARIANT READY at $VARIANT (EXPERIMENTAL / UNTESTED). Official checkout untouched:"
git -C "$OFFICIAL" status --short -- uavsim/models/gimbal_small_3d || true
