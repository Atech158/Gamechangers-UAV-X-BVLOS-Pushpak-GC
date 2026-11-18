cd ~/gpu_worker/bench; R=$HOME/gpu_worker/bench/D1_gpu_profile
UAVX_ROOT=$HOME/gpu_worker/uavx-project PY=$HOME/uavx-env/bin/python ASSETS=$HOME/gpu_worker/bench/assets bash scripts/bench_1uav.sh $R 200 1 > D1_driver.log 2>&1 &
until [ -s $R/02_resources_idle.txt ]; do sleep 2; done
bash scripts/pmp_profile.sh $R/pmp_idle.txt 12 3
until grep -q "Motors successfully ARMED" $R/mission_console.txt 2>/dev/null; do sleep 1; done; sleep 20
bash scripts/pmp_profile.sh $R/pmp_airborne.txt 12 2
wait; echo D1_DONE
