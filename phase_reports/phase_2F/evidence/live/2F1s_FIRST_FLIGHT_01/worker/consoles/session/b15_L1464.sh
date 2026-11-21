# [WORKER]
source ~/gpu_worker/bench/2f1c/env.sh; cd $RUN/probes
ss -Hlun 'sport = :14750 or sport = :14751'                       # must print nothing (the §7 probe has exited)
nohup taskset -c 0,1 $PY -I $A/vehicle_probe.py record --manifest $RUN/manifest.json --out $RUN/probes/30_record.csv \
  > 30_record_console.txt 2>&1 & echo $! > recorder.pid; echo $RUN/probes/30_record.csv > recorder.csv_path   # rev 10
sleep 2; ps -o pid=,comm=,args= -p $(cat recorder.pid) | cut -c1-120; head -2 30_record.csv   # python; header line present
GZ=$(pgrep -f '^gz sim' | head -1)
nohup mpstat -P ALL 5 > 31_mpstat.txt 2>&1 & echo $! >> probes.pids
nohup pidstat -t -u -p $GZ 5 > 32_pidstat_gz_threads.txt 2>&1 & echo $! >> probes.pids
nohup nvidia-smi --query-gpu=timestamp,utilization.gpu,memory.used --format=csv -l 2 > 33_gpu.csv 2>&1 & echo $! >> probes.pids
nohup bash -c 'while true; do echo "$(date +%s) $(free -m | awk "/Mem:/{print \$3, \$7}")"; sleep 5; done' > 34_mem.txt 2>&1 & echo $! >> probes.pids
oplog "recorder started, pid $(cat recorder.pid)"
