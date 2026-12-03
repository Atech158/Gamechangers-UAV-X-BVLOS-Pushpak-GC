#!/bin/bash
# usage: fp_run.sh <image> <name> <mode...>
IMG=$1; NAME=$2; shift 2
D=~/grokbot_runs/fullphys-docker/runs/$NAME
mkdir -p $D
echo "start_utc=$(date -u +%FT%TZ) img=$IMG mode=$*" > $D/meta.txt
sudo -n docker image inspect $IMG --format '{{.Id}}' >> $D/meta.txt
S=$(date +%s)
sudo -n docker run --rm --name fp_$NAME -v $D/out:/output $IMG "$@" > $D/console.log 2>&1
RC=$?
echo "end_utc=$(date -u +%FT%TZ) rc=$RC wall_s=$(( $(date +%s)-S ))" >> $D/meta.txt
