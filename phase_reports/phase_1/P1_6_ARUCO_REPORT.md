# P1.6 low-altitude ArUco confirmation — offline, partial

Official objective: high-sight candidates spawn verifier tasks; use ArUco 4x4_50 marker ID evidence, handle association uncertainty, and make collision-safe approaches. Acceptance requires genuine camera evidence supporting a low-altitude confirmed marker before the 10-second reporting clock. Runtime is **NOT_RUN**; that acceptance has not been demonstrated. No simulator, launch, or arm was performed in this session. Base: P1.5 tip `09c5e06bb937e6d326f9f1e30e1af1a5dd85495d` (t166u flags included), `dev/p1.6-1km`. Preflight gates disabled in the P1.6 yaml only (owner t166u); defaults remain ON.

The new one-searcher `config/p1_6_aruco_confirm.yaml` derives from the 1 km P1.4 search configuration. It enables the camera, low-altitude verification and a 15 m verification ceiling, with two confirmation frames and DICT_4X4_50. Search and coverage extents are omitted: search uses the manifest ROI and coverage intersects it with the campaign geofence. GCS x is -615 m, fence x -650..520 m and y -520..520 m, minimum separation 20 m, and plan-budget enforcement remains enabled. This configuration is an offline preparation, not a flight authorization or proof of feasibility for a particular manifest.

Existing code converts high-altitude decoded sightings into verifier candidates, gates low-altitude confirmation on association, and records frame and marker evidence. Ambiguous association does not confirm. Existing approach and airspace reservation checks fail closed for unsafe or stale traffic; the fleet-frame route combination is explicitly refused. These are offline behavior observations, not a guarantee against unforeseen runtime motion. The reporting clock begins at low-altitude confirmation; timely delivery to the GCS remains to be demonstrated. No dataset ground truth or invented marker IDs were used.

Targeted offline command (87 passed, including t166u preflight wait tests):

```sh
PYTHONPATH=/home/azureuser/uavx-wt-p1.6-1km/src:/home/azureuser/uavx-wt-p1.6-1km /home/azureuser/uavx-env/bin/python -m pytest -q -p no:cacheprovider src/uavx/tests/test_p1_6_1km_config.py src/uavx/tests/test_phase1_6_verification.py src/uavx/tests/test_phase1_6_mission_verification.py src/uavx/tests/test_p1_6_nearest_free_searcher.py src/uavx/tests/test_p1_6_airspace_reservation.py src/uavx/tests/test_p1_6_ten_uav_search_verification.py src/uavx/tests/test_phase1_2_perception.py
```

The synthetic OpenCV marker tests exercise decoding, low-altitude confirmation, evidence, wrong dictionary, invalid ID and ambiguity; they are not genuine runtime camera evidence. The tests also cover verifier assignment and safety reservations. Socket tests and live end-to-end reporting were not run. Full flight acceptance, genuine camera evidence, reporting latency, actual manifest and plan feasibility remain open. Overall verdict: **PARTIAL**, offline targeted tests passed.
