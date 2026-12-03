#!/usr/bin/env bash
# Run on Spot; destination must be outside any checkout.
set -euo pipefail
out=${1:?usage: stage_context.sh /absolute/staging/directory}
case "$out" in /*) ;; *) echo 'absolute destination required' >&2; exit 2;; esac
if [[ -d "$out" ]] && [[ -n $(find "$out" -mindepth 1 -maxdepth 1 -print -quit) ]]; then
  echo "Refusing nonempty staging directory: $out" >&2; exit 2
fi
wb=$HOME/simbench_v1/wb_opt/install-v1
ap=$HOME/pushpak_webots_work/ardupilot_build_patched/arducopter
weights=$HOME/uavx-artifacts/models/m001/best.pt
verify() { echo "$1  $2" | sha256sum -c -; }
verify 3f75a857bf6295fb3bed4590bb9533a5c2bf1b5b6c42ad0127819492cac16f98 "$wb/bin/webots-bin"
verify 202c2a8d9e2ee2f5be33a7fc72cdb9d3d8b44bcceeea3c38c836e319065b2ae7 "$ap"
verify c847a45dec3212c382ca36f8efb15749584d3abb518d7d09f3e955dbf8f80586 "$weights"
verify a6de056b9582688cead09595d16a48ab897707ca5a7fc6d5344fc8b20e83d2b8 /tmp/uavsim_ai06/uavsim_webots_ai02.py
mkdir -p "$out"/{webots,adapter,scene,ardupilot/Tools/autotest,ardupilot/libraries/SITL/examples/Webots_Python,model,uavsim}
rsync -a --exclude=.git --exclude=__pycache__ "$wb/" "$out/webots/"
rsync -a --exclude=__pycache__ "$HOME/webots-v1/repo/webots/" "$out/adapter/"
rsync -a --exclude=__pycache__ "$HOME/webots-v1/p12/webots-1km-gen.fid_a3182b8/pushpak_webots/" "$out/adapter/pushpak_webots/"
rsync -a --exclude=.git --exclude=__pycache__ "$HOME/webots-v1/work-1km/scene_assets/" "$out/scene/"
rsync -a --exclude=.git --exclude=__pycache__ --exclude=build --exclude=logs "$HOME/pushpak_webots_work/ardupilot_src/Tools/autotest/" "$out/ardupilot/Tools/autotest/"
rsync -a --exclude=.git --exclude=__pycache__ "$HOME/pushpak_webots_work/ardupilot_src/libraries/SITL/examples/Webots_Python/" "$out/ardupilot/libraries/SITL/examples/Webots_Python/"
rsync -a --exclude=.git --exclude=__pycache__ "$HOME/pushpak_webots_work/ardupilot_src/ArduCopter/" "$out/ardupilot/ArduCopter/"
mkdir -p "$out/ardupilot/build/sitl/bin"
cp "$ap" "$out/ardupilot/build/sitl/bin/arducopter"
cp "$weights" "$out/model/best.pt"
rsync -a --exclude=.git --exclude=__pycache__ "$HOME/meity_grand_challenge/uavsim/" "$out/uavsim/"
cp /tmp/uavsim_ai06/uavsim_webots_ai02.py "$out/adapter/gz_adapter/uavsim_webots.py"
echo 'Artifact staging complete.'
