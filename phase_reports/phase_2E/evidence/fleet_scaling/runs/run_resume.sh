# Resume 2026-11-09 after reboot: F1 reference re-run (not gated), then F8b, then F10 only if F8b passes.
F=~/gpu_worker/bench/fleet; S=~/gpu_worker/bench/fleet_scripts
bash $S/bench_fleet.sh $F/F1r 1 affinity > $F/F1r.log 2>&1; echo "F1r done $(date -u +%T)" >> $F/scaling_resume.log
for n in 8b 10; do N=${n%b}
  bash $S/bench_fleet.sh $F/F$n $N affinity > $F/F$n.log 2>&1
  python3 -c "
import json,sys;d=json.load(open(\"$F/F$n/ctrl/summary.json\"));a=(d.get(\"airborne_rtf\") or {}).get(\"mean\");sys.exit(0 if (d[\"result\"]==\"COMPLETED\" and a and a>=0.20) else 3)" || { echo "STOP scaling after F$n $(date -u +%T)" >> $F/scaling_resume.log; break; }
  echo "F$n passed $(date -u +%T)" >> $F/scaling_resume.log
done
echo SCALING_DONE >> $F/scaling_resume.log
