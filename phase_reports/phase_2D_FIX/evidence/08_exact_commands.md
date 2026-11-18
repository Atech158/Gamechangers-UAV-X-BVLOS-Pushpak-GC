# Session B: exact commands and values (2026-11-05, simulator only, one vehicle)

Overlay, loaded after the official file (temporary copy in the container's /tmp, removed afterwards):
    MAV_GCS_SYSID 250 / FS_GCS_ENABLE 5 / FS_DR_ENABLE 1
Mission config: evidence/live/configs/overlay.yaml (validation config + flight_backend.companion_heartbeat_sysid: 250)

    docker start meity_uav_challenge      # then WAIT for "=== [postCreate] Setup complete ===" in docker logs
    docker exec meity_uav_challenge mkdir -p /tmp/uavx_phase2dfix
    docker cp <UAVSim>/config/gazebo-iris-gimbal.parm meity_uav_challenge:/tmp/uavx_phase2dfix/gazebo-iris-gimbal.official.parm
    docker cp config/uavsim_link_failsafe_overlay.parm meity_uav_challenge:/tmp/uavx_phase2dfix/
    docker cp evidence/live/forest_rescue_overlay.yaml meity_uav_challenge:/tmp/uavx_phase2dfix/
    # inside the container, from /workspace/uavsim, with ROS 2 Humble sourced:
    ./bin/uavsim up /tmp/uavx_phase2dfix/forest_rescue_overlay.yaml --team pushpak_practice_phase2dfix
    ./bin/uavsim verify /tmp/uavx_phase2dfix/forest_rescue_overlay.yaml --live
    # host:
    docker cp meity_uav_challenge:/tmp/uavsim/rescue/manifest.json evidence/live/sessionB/manifest.json
    ~/uavx-env/bin/python -u evidence/tools/passive_monitor.py udpin:127.0.0.1:14750 evidence/live/sessionB/passive_monitor.txt 3000 &
    evidence/tools/live_run.sh L5_overlay <abs>/evidence/live/configs/overlay.yaml <abs>/evidence/live/sessionB/manifest.json <abs>/evidence/live/sessionB/passive_monitor.txt overlay
    # afterwards; the scenario argument is required:
    ./bin/uavsim down /tmp/uavx_phase2dfix/forest_rescue_overlay.yaml
    docker stop meity_uav_challenge

Operator takeover (documented procedure, built into the driver, not needed in this test):
    docker exec meity_uav_challenge tmux send-keys -t uavsim-rescue:ardupilot_iris_gimbal_0 "mode land" Enter
Driver triggers it on any mode other than GUIDED or LAND, leaving the open-ground zone, or no LAND within 180 s wall.

Attribution, independent of the companion and the driver:
    ~/uavx-env/bin/python evidence/tools/failsafe_attribution.py evidence/live/sessionB/mav.tlog
