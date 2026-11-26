# P1.6 low-altitude verification — offline repair passed; runtime pending

Base HEAD `348861afbd046e0db99389451f5ce150ceb093db`, branch `dev/codex-p1x`; changes are uncommitted. No flight, simulator, or runtime session was started. P1.5 and runtime dependencies remain unverified.

`perception.low_alt_verification` remains off by default. When enabled, the search sweep tracks each airborne vehicle's committed waypoint segment and explicitly grants the verifier's approach, dwell and return before dispatch. Its nominal time window is computed from the configured maximum speed and verification timeout. The reservation remains in force until replaced or released: swept horizontal segment clearance is checked for the entire lifetime, a conservative superset of time-stepped 3-D clearance, including arbitrary delays and vertical movement. Clearance uses the configured `safety.min_separation_m` plus twice `FleetSafetyConfig.position_error_m`. New search and relay waypoint commands are checked against active verifier routes; stale telemetry or missing reservation coverage denies a grant. The existing per-tick checks and hold/stop behavior remain in place. A denied verifier task is abandoned. Reservation checks can reject routes that would be safe at different times, and depend on mission-controlled waypoint commands and live safety handling for unexpected or externally commanded motion.

The existing perception pipeline requires associated low-altitude marker evidence before the sighting callback and timestamp. Earlier limitations remain: nearest selection across all free searchers is not established; full KinematicFake camera/fleet integration and genuine runtime camera evidence have not been demonstrated. The offline verdict applies to this reservation repair and the listed tests, not flight acceptance. No reporting-owned files were changed.

Targeted command (72 passed, log `phase_reports/phase_1/evidence/P1.6_targeted_tests.txt`):

```
timeout 600 ~/uavx-env/bin/python -m pytest -q -p no:cacheprovider src/uavx/tests/test_p1_6_airspace_reservation.py src/uavx/tests/test_phase1_6_mission_verification.py src/uavx/tests/test_phase1_6_verification.py src/uavx/tests/test_phase1_2_perception.py src/uavx/perception/verification.py src/uavx/perception/camera_pipeline.py src/uavx/flight/airspace_reservation.py
```

Default-off search regression (8 passed, same log):

```
timeout 600 ~/uavx-env/bin/python -m pytest -q -p no:cacheprovider src/uavx/tests/test_p1_4_fleet_search_plan.py src/uavx/tests/test_p1_3_horizontal_executor.py
```

Socket tests written but NOT RUN: sandbox has no sockets. Run outside the sandbox:

```
timeout 600 ~/uavx-env/bin/python -m pytest -q -p no:cacheprovider src/uavx/tests/test_phase1_6_socket_verification.py src/uavx/tests/test_phase2g_3_camera_e2e.py
```

Live acceptance remains pending an authorized runtime and genuine image evidence.

## Claude review (commit f35508f2501530d66fa76426820ca59d100309d0) — PARTIAL

The opt-in low-altitude verification (default off) and the airspace reservation were reviewed: they deny on stale or missing traffic, and per-tick revalidation holds and stops on unsafe. No change was needed. It is now **refused together with search.fleet_frame_routes**, because interrupted returns from verification approaches are not validated against fleet routes. Still open: nearest-free-searcher selection. Targeted set: 781 passed, 1 skipped ([evidence/P1.3-P1.6_targeted_tests_claude.txt](evidence/P1.3-P1.6_targeted_tests_claude.txt)). Runtime: NOT_RUN.
