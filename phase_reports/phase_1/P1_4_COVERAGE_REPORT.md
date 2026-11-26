# P1.4 camera coverage — PARTIAL

Source HEAD: 2ef7f7c3d1eaeb4576261ca328fd6a837d382db2, with uncommitted changes. Offline work only; no simulator or flight. Prior P1.2 runtime and P1.3 live prerequisites remain unverified here. Full acceptance requires authorized runtime and actual image evidence.

## Gaps and changes

- `src/uavx/search/frame_coverage.py` adds an independent frame footprint grid. It requires decoded image data, configured camera identity and HFOV, monotonic per-camera timestamps, synchronized pose, in-bounds camera position, altitude and measured gimbal quaternion. It counts rejections and revisits. Flat-ground projection and cell-centre coverage are explicit approximations. Its API reads no files; a test blocks `open` during observation. This narrow guard is not a whole-mission provenance audit.
- The new standalone lane planner uses provided HFOV, altitude, overlap and `min_separation_m`; adjacent vehicle lane centre lines are separated. Its buffers can leave coverage gaps. It does not validate transits, takeoff, landing, actual positions or geofence margins and is not flight-authorized. Config and evaluation params are not yet connected to it.
- The production path remains incomplete: `src/uavx/swarm_orchestrator.py` credits observed whole lanes and `src/uavx/coverage_history.py` persists lane strips; it does not use the new frame grid. `src/uavx/flight/search_sweep.py` uses default footprint geometry and its current fleet plan does not establish horizontal separation for all search tracks. `FleetCameraRouter` checks identity and ordering, but does not establish pose synchronization or ground footprints. `config/uavsim_1uav_search_sweep.yaml` is a single-vehicle profile. No live frame evidence was acquired. Do not interpret existing lane coverage as P1.4 acceptance.
- Required next engineering work: integrate timestamp-matched pose history and frame grid into acquisition and revisit/persistence, use active camera configuration, wire evaluation `mission.safety.min_separation_m` into safe fleet route planning and validate entire paths/transits, handle coverage gaps, and audit all scored runtime provenance. Then run the targeted suite outside the socket-restricted sandbox and investigate both failures.

## Tests

Log: `phase_reports/phase_1/evidence/P1.4_targeted_tests.txt`. New pure tests: 4 passed. Broad targeted command was interrupted after 18 passes and two failures were displayed; failure diagnostics were not obtained. It was run before the final two new tests were added. Rerun the exact command from the log against final files outside the sandbox. No runtime acceptance was run.

SHA256: `src/uavx/search/frame_coverage.py` 07a11694985433042d1f9fb873bd712f41930ad85d3a5969854ab5b1919a99c4; `src/uavx/tests/test_p1_4_frame_coverage.py` 265389f7bd12717a1fd9a06ad4aba26cc84b5ee18a094d218fec5760ad21527c.
