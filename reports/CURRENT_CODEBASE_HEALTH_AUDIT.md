# Current Codebase Health Audit

| | |
|---|---|
| Audit date | 2026-11-18, 09:08–09:25 UTC |
| Environment | Azure VM `techfest-Main` (Central India, Standard_D16as_v5, 16 vCPU, 62 GiB, Ubuntu 26.04.1, kernel 7.0.0-1020-azure). Python 3.14.4 (`~/uavx-env`), pytest 9.1.1 |
| Repository | `/home/azureuser/uavx-project`, branch `run-env`, HEAD `5378402` |
| Mode | Read-only. No simulator, flight, GPU, network or model operation. Only `reports/` was written |

**Status labels:**
- **VERIFIED:** done and inspected in this audit.
- **REPORTED:** stated by earlier reports.
- **BLOCKED.**
- **UNKNOWN.**

## 1. Summary

| Check | Result | Status |
|---|---|---|
| Syntax | 152 Python files compiled in memory, 0 errors | VERIFIED |
| Imports | 92 `uavx` modules: 91 OK, 1 fails (`uavx.dashboard.backend`: `ModuleNotFoundError: lark`, needed by ROS `rclpy`) | VERIFIED |
| Dependency consistency | `pip check`: one unrelated ROS item (`launch-ros` lacks `osrf-pycommon`). Core packages present | VERIFIED |
| Static analysis | No analyser installed (ruff, pyflakes, flake8, mypy, pylint); none installed during the audit | **BLOCKED** |
| Coverage measurement | `coverage` / `pytest-cov` not installed | **BLOCKED**. Approximate import map in §4 |
| Test collection | 1,069 tests in 27 files, collected in 1.18 s | VERIFIED |
| **Full offline suite** | **1068 passed, 1 xfailed, 0 failed, 0 errors, in 492.27 s, rc 0** | **VERIFIED: independently reproduces the historical result** |
| Config validation | 9 mission YAMLs parse and load. Competition profile loads. Official `test/params.yaml` parses (R_SAFE 20, R_COMM 50, T_MAX_BATTERY 1200 s). The short-hop config shows no profile disagreements | VERIFIED |
| Evidence and checksums | Covered in `MISSING_ASSETS_AND_DEPENDENCIES.md` §4: no missing evidence; Step E and rev 5 manifests match | VERIFIED |
| Repository unchanged by audit | Before/after sha256 of all 1,655 files and `git status`: the only difference is the new `reports/` directory | VERIFIED |

**What the passing suite means.** It shows that the control logic behaves as designed against fake vehicles and mocked MAVLink. It does **not** show flight behaviour, search, detection rates, radio compliance or mission success. **A passing suite does not mean the migration is complete** (see `AZURE_MIGRATION_READINESS_AUDIT.md`).

## 2. Safety screening before running tests
- Ran `grep` over `src/uavx/tests/*.py` and `tests/*.py` for `subprocess`, `docker`, `ssh`, `http://`, `urllib`, `requests.` and `socket`.
  - The only network use is loopback `socket.create_connection(("127.0.0.1", receiver.port))` in `test_phase2e_camera_pipeline.py`, against an in-test frame receiver.
  - No subprocess, Docker, SSH or HTTP calls.
- The MCP tests use `tempfile.mkdtemp`.
- `pyproject.toml` disables the ROS launch-testing plugins.
- To prevent writes and verify none happened, the suite ran with `PYTHONDONTWRITEBYTECODE=1` and `-p no:cacheprovider`. JUnit XML was written to the session scratchpad, and before/after hashing confirmed no repository file changed.

## 3. Test execution

**Command** (started 2026-11-18T09:09:54Z, ended 09:18:12Z):
```
cd /home/azureuser/uavx-project
PYTHONDONTWRITEBYTECODE=1 ~/uavx-env/bin/python -m pytest -p no:cacheprovider -q -rxXs --junitxml=<scratchpad>/junit.xml
```
**Result:** `1068 passed, 1 xfailed in 492.27s (0:08:12)`, rc 0. JUnit: tests 1069, failures 0, errors 0, skipped 1 (the xfail).

**Expected failure (pre-existing, not a regression):**
- `src/uavx/tests/test_phase2b_ardupilot_backend.py::test_legacy_mavsdk_sitl_path_still_selected`
- Reason: the legacy MAVSDK SITL path reads `UAVConfig.instance_id`, which the dataclass does not define.

**Slowest tests** (real-time waits in mocked safety loops, about 17 s each):
- `test_phase2f_1c_b_climb::test_one_vehicle_link_loss_sends_it_nothing_others_hold_and_it_ends_unconfirmed[2|4|6]`
- `test_missing_telemetry_is_never_a_pass`
- `test_phase2f_1c_e_recovery_supervisor::test_one_vehicles_identity_fault_never_redirects_commands_to_another[2]`

**Not run (by rule):** any test needing SITL, Gazebo, ROS 2 mission processes, GPU or network. None of the collected tests needs these; all 1,069 ran.

**Historical comparison:** the 2026-11-17 handoff recorded 1068 passed and 1 xfailed in 492.20 s. Today's run on this VM matches it.

## 4. Test inventory by component (by import, not by measured coverage)

| Test file | Tests | Component |
|---|---:|---|
| `test_phase2d_fix_failsafe.py` | 120 | Failsafe policy, battery, guarded return |
| `test_phase2f_1c_c_landing.py` | 100 | Battery-aware landing scheduler |
| `test_phase2d_compliance.py` | 99 | Speed, timebase, reporting compliance |
| `test_phase2f_1c_d_resilience.py` | 85 | Dispatch gate, command ledger, emergencies |
| `test_phase2d_fix_competition.py` | 78 | Official limits and profile |
| `test_phase2f_1b_fleet_safety.py` | 68 | Altitude layers, launch, landing, camera router |
| `test_phase2e_camera_pipeline.py` | 65 | Camera pipeline, ArUco on real frames |
| `test_phase2f_multi_uav.py` | 59 | Multi-vehicle binding and isolation |
| `test_phase2f_1c_e_recovery_supervisor.py` | 50 | Recovery supervisor, liveness |
| `test_phase2e_reporting.py` | 42 | Report link, GCS receiver |
| `test_phase2f_1c_a_evidence.py` | 35 | Telemetry log, two-source check |
| `test_phase2f_1c_b_climb.py` | 34 | Interruptible climb |
| `test_phase2e_watchdog.py` | 30 | Wall watchdog |
| `test_phase2e_targets_and_integration.py` | 29 | Target registry, coverage grid |
| `test_phase2b_ardupilot_backend.py` | 28 | Async ArduPilot backend (includes the xfail) |
| `test_phase2c_guarded_rts.py` | 26 | Guarded return to spawn |
| `test_phase1_swarm_autonomy.py` | 25 | Phase 1 chunk search, mesh, ArUco |
| `test_phase2f_1c0_safety.py` | 24 | Deadline, signals, recovery confirmation |
| `test_phase2f_1b2_short_hop.py` | 12 | Short-hop mission |
| `test_disturbance_injection.py` | 12 | Disturbance framework (legacy) |
| `test_phase3_mule_and_jamming.py` | 10 | Data mule, jamming (legacy) |
| `test_uavsim_integration.py` | 9 | UAVSim adapter |
| `test_phase4_integration.py` | 8 | Stage 1 battery and arbiter (legacy) |
| `test_phase2_dtn_routing.py` | 8 | DTN routing (legacy) |
| `tests/test_workspace_intelligence_mcp.py` | 7 | MCP workspace server (not flight) |
| `test_ardupilot_interface.py` | 4 | ArduPilot interface |
| `test_mission_completion_and_csv_logging.py` | 2 | Logging |

**Subpackages imported by no test file:** `uavx.dashboard`, `uavx.network` (ns-3 client, LOS), `uavx.bridge`, `uavx.fault`, `uavx.reconfig`.

**Thinly tested** (one test file each): `uavx.search`, `uavx.mesh`, `uavx.mule`, `uavx.disturbance`, `uavx.dtn`, `uavx.logging`. All are legacy or unwired on the ArduPilot path.

## 5. Component health

| Component | Source | Implementation | Tests | Known limitations |
|---|---|---|---|---|
| Mission orchestration | `src/uavx/swarm_orchestrator.py` (3,347 lines) | Implemented; legacy and new paths mixed | Extensive (mocked) | Very large single file |
| GCS | `src/uavx/reporting/gcs_receiver.py` | In-process only | 42 + integration | No separate GCS process |
| Search and coverage | `src/uavx/search/`, `planner/target_registry.py` | Constructed but unwired; data structures only | 25 + 29 | No search in the mission loop |
| Navigation and control | `src/uavx/flight/` | Implemented | Many | Multi-UAV mocked only |
| Marker detection | `src/uavx/perception/` | Implemented (ArUco) | 65 | One scored live run (3/5) |
| Rescue-object detection | — | **None** | 0 | AI-01 not integrated |
| Communication and relay | `reporting/link.py`; legacy `relay/`, `mesh/`, `mule/`, `network/` | Modelled radio | Partial | No radio; R_COMM conflict |
| Failure recovery and return | `safety/`, `flight/guarded_rts.py`, `recovery_supervisor.py`, `fleet_safety.py` | Implemented | Extensive | Crashed mission leaves vehicles hovering |

## 6. Non-mutation proof

| Measure | Before | After |
|---|---|---|
| sha256 of every file outside `.git` | 1,655 files | Identical, plus 4 new files under `reports/` at the time of the check |
| `git status --porcelain -z` | 171 entries | 172 (the only new entry is `?? reports/`) |

## 7. Risks

| Risk | Severity |
|---|---|
| No static analysis or coverage tool available, so defects outside the test paths are unmeasured | MEDIUM |
| Legacy subpackages with no tests are still ticked by the orchestrator (`network`, `bridge`) | MEDIUM |
| `dashboard` cannot import on this host | LOW |
| Pre-existing xfail on the legacy MAVSDK path | LOW |

## 8. Recommended next actions
1. In a separate approved step, add `ruff` and `coverage` to a dev environment and record a baseline.
2. Decide whether to retire or isolate the legacy subpackages (`network`, `bridge`, `mule`, `dashboard`, MAVSDK) so that the mission path is smaller.
3. Commit the code with authorisation; 100 of 119 source files are untracked.
