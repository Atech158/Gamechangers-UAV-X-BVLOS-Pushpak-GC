for n in 8 10; do
  bash ~/gpu_worker/bench/fleet_scripts/bench_fleet.sh ~/gpu_worker/bench/fleet/F$n $n affinity > ~/gpu_worker/bench/fleet/F$n.log 2>&1
  R=~/gpu_worker/bench/fleet/F$n
  python3 -c "
import json,sys;d=json.load(open(\"$R/ctrl/summary.json\"));a=(d.get(\"airborne_rtf\") or {}).get(\"mean\");sys.exit(0 if (d[\"result\"]==\"COMPLETED\" and a and a>=0.20) else 3)" || { echo "STOP scaling after F$n" >> ~/gpu_worker/bench/fleet/scaling.log; break; }
  echo "F$n passed" >> ~/gpu_worker/bench/fleet/scaling.log
done
echo SCALING_DONE >> ~/gpu_worker/bench/fleet/scaling.log
