#!/bin/bash
# Closes the 2+1 vehicle session and measures 4 vehicles, first without camera subscribers, then with them. Idle on the pads.
EV=/home/azureuser/uavx-project/phase_reports/phase_2E/evidence; S2=$EV/live/S2; S4=$EV/live/S2_4uav
docker exec meity_uav_challenge bash -lc 'source /opt/ros/humble/setup.bash; cd /workspace/uavsim; ./bin/uavsim down /tmp/uavx_phase2e/official_2uav.yaml 2>&1' > $S2/08_down.txt; echo "down rc=$?" >> $S2/08_down.txt
docker exec meity_uav_challenge bash -lc 'source /opt/ros/humble/setup.bash; cd /workspace/uavsim; ./bin/uavsim up /tmp/uavx_phase2e/official_4uav.yaml --team pushpak_practice_phase2e 2>&1' > $S4/01_up.txt; echo "up rc=$?" >> $S4/01_up.txt
docker cp meity_uav_challenge:/tmp/uavsim/rescue/manifest.json $S4/manifest.json
V="ardupilot_iris_gimbal_0=udpin:127.0.0.1:14750 ardupilot_iris_gimbal_1=udpin:127.0.0.1:14751 ardupilot_iris_gimbal_2=udpin:127.0.0.1:14752 ardupilot_iris_gimbal_3=udpin:127.0.0.1:14753"
sleep 60
$HOME/uavx-env/bin/python -u $EV/tools/cross_vehicle_clocks.py $S4/02_no_subscribers.json 240 15801 $V > /dev/null 2>&1
$EV/tools/resource_sample.sh $S4/03_resources_no_subscribers.txt 15
for i in 0 1 2 3; do docker exec -d meity_uav_challenge bash -lc "source /opt/ros/humble/setup.bash; python3 /tmp/uavx_phase2e/uavsim_camera_bridge.py --topic /ardupilot_iris_gimbal_$i/gimbal_cam/image_raw --uav-id ardupilot_iris_gimbal_$i --port 15800 > /tmp/uavx_phase2e/bridge$i.log 2>&1"; done
$HOME/uavx-env/bin/python -u $EV/tools/cross_vehicle_clocks.py $S4/04_with_subscribers.json 240 15800 $V > /dev/null 2>&1
$EV/tools/resource_sample.sh $S4/05_resources_with_subscribers.txt 15
docker exec meity_uav_challenge bash -lc 'source /opt/ros/humble/setup.bash; cd /workspace/uavsim; ./bin/uavsim down /tmp/uavx_phase2e/official_4uav.yaml 2>&1' > $S4/06_down.txt; echo "down rc=$?" >> $S4/06_down.txt
