# P1.4 camera coverage — PARTIAL

HEAD 85a7e87f3c7d30353a840dd79f0379cc4397f162, with uncommitted changes. No simulator or flight was run.

The mission reporting tick now sends received frames to a frame coverage grid using the reporting service's synchronized pose history and clock mapping. Camera identity, router rejection, image decoding, timestamp ordering, pose age, geofence, altitude and gimbal attitude are checked; accepted footprints update cell-centre coverage. The summary's `frame_coverage` includes observed fraction, revisit counts and rejection reasons. Existing lane crediting is unchanged. Grid resolution and HFOV use search and perception configuration; pose age and tilt limits are configurable; revisit interval uses the sweep configuration. Grid extent is the intersection of sweep area and the configured local geofence. Projection assumes flat ground. The clock offset is estimated by the existing reporting clock, so absolute synchronization accuracy remains dependent on that estimator.

A socket-free acquisition test blocks both `open` and `Path.open` while passing synthetic frames and pose telemetry through the tick. It establishes provenance for this path, not a whole-mission file-access audit. Revisit tests verify the configured minimum interval.

The standalone lane planner takes configured geometry and separation as arguments, but is still not connected to the production fleet route; production lane planning and complete transit separation remain outstanding. Existing lane history is still lane-based. Therefore offline acceptance is not complete and status remains PARTIAL. Runtime camera evidence and external socket tests also remain pending.

Sandbox command: `timeout 600 ~/uavx-env/bin/python -m pytest -q -p no:cacheprovider src/uavx/tests/test_p1_4_frame_coverage.py src/uavx/tests/test_phase2e_camera_pipeline.py -k 'not frames_cross_a_real_socket and not receiver_keeps_only and not receiver_survives'` — 68 passed, 3 deselected; log in evidence/P1.4_targeted_tests.txt. Without exclusions, 68 passed and 3 socket tests failed with sandbox `Operation not permitted`.

External targeted command: `timeout 600 ~/uavx-env/bin/python -m pytest -q -p no:cacheprovider src/uavx/tests/test_p1_4_frame_coverage.py src/uavx/tests/test_phase2e_camera_pipeline.py src/uavx/tests/test_phase2g_1_search_sweep.py src/uavx/tests/test_phase2g_3_camera_e2e.py src/uavx/tests/test_phase2h_5_coverage.py`.
