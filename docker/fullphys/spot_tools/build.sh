#!/bin/bash
D=~/grokbot_runs/fullphys-docker
cd $D/assets && python3 -m http.server 8765 --bind 127.0.0.1 > $D/logs/http.log 2>&1 &
H=$!
sleep 1
cd $D/src
sudo -n docker build --network host --build-arg ASSET_BASE=http://127.0.0.1:8765 -f docker/fullphys/Dockerfile.release -t pushpak-uavx:fullphys-f797d5b -t pushpak-uavx:latest . > $D/logs/build_f797d5b.log 2>&1
echo "BUILD_RC=$?" >> $D/logs/build_f797d5b.log
kill $H
