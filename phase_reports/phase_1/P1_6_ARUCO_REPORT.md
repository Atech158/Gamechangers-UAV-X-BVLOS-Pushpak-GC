# P1.6 offline verification — PARTIAL

Base: `929bee3f5e3048205fd79984ace5adbce70392ad`, branch `dev/codex-p1x`; changes uncommitted. No flight, simulator, or network run. P1.2 (`7c2ce19`) already supplied low-altitude ceiling, repeated ID sightings, camera projection and candidate tracking. Its current reporting service associates after emitting a detection and does not schedule verifier vehicles.

## Gap list and offline work

- Added a deduplicated priority queue with nearest-free assignment, completion, timeout and abandon, and a coordinator accepting high-altitude marker and object candidates. Scheduling is an API, not connected to the mission loop.
- Added a direct approach proposal using `mission.safety.min_separation_m`, the geofence and altitude ceiling. It conservatively checks the whole horizontal segment against each supplied fresh airborne position and refuses missing/stale data. This is a static check: the caller must provide the complete airborne fleet and revalidate continuously, including other vehicles' planned motion; it does not command a UAV. It is not integrated with flight safety or the mission planner.
- Added an optional camera confirmation gate with distance and time association; multiple matches are flagged ambiguous and do not emit a confirmation. The coordinator emits in-memory evidence containing frame hash/observation reference, pose, frame timestamp, marker ID, association score and confirmation clock timestamp. Evidence persistence and delivery are external. Existing `DetectionReportingService` does not install the coordinator: its previous association-after-detection behavior remains. Therefore this is not an end-to-end mission implementation.
- The coordinator configures a spatial consistency limit across same-ID sightings in the confirmation window; the legacy pipeline remains unchanged unless the coordinator is installed. Dictionary and ID range must be configured by the caller; the coordinator does not enforce them. Verification altitude is opt-in in existing config.

The event's hash identifies frame bytes but is not itself a persisted image. The test camera images are synthetic; no genuine runtime camera image or 10-second GCS receipt was established. Reporting and delivery are P1.7-owned. Dependencies P1.5, authorized runtime, W-DISARM-01 and W-E-D1-01 were not verified. Historical R_COMM conflict in source rules is superseded for this run by the owner's 100 m default instruction; evaluation params remain authoritative. Policy constitution was not found at the card's referenced package location.

## Tests

`timeout 600 ~/uavx-env/bin/python -m pytest -q -p no:cacheprovider src/uavx/tests/test_phase1_6_verification.py src/uavx/tests/test_phase1_2_perception.py src/uavx/perception/verification.py src/uavx/perception/camera_pipeline.py` — **63 passed in 6.97s**. Log: `evidence/P1.6_targeted_tests.txt`. Tests exercise synthetic 4x4_50 ID, wrong dictionary and out-of-range ID, high-altitude candidate, ambiguous association, evidence fields, queue, geofence/floor, stale traffic, and R_SAFE 20 to 30 via `load_evaluation_params` / `apply_evaluation_params`. They do not demonstrate live multi-UAV collision avoidance.

SHA-256:
- `src/uavx/perception/verification.py`: `19c17e9ddfed3b70beb6f823db58083641fec5e25043d96101fbe30fd8120852`
- `src/uavx/perception/camera_pipeline.py`: `88e1b6db4f59292882fa68cec04063fd267ab61936817f47936d2f527573b334`
- `src/uavx/tests/test_phase1_6_verification.py`: `86dcc81697f5fd1bde87c154b92b87c45c5c9a69b6242130835bbc2841835b8b`
- test log: `5d80e04bc9929e75a4fd86315878c9ea3b3147a881c1371d180d872ee91264cd`
