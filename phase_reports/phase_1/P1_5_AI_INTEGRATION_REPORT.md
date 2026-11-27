# P1.5 detector integration — OFFLINE_PASS_RUNTIME_PENDING

Source HEAD: `08cb0bca0423a45524d05f80d6e86cf4384d1cab` (dev/p1.5, base dev/p1.4 tip; uncommitted changes
on top: `config/p1_5_detector_search.yaml`, this report, `evidence/P1.5_RESULT.json`,
`evidence/P1.5_pipeline_targeted_tests.txt`). Offline only; no flight or simulator run.

## What was already implemented on this tip (verified by inspection + test run, not re-written)

Codex/Claude merged most of P1.5 on the dev/p1.4 line before this worktree started (commits `50073d3`
`feat(phase1.5): detector provenance fields, unknown-class filter, bounded queue, vfov projection fix`
and `aef1b8d` `docs(phase1.3-1.6): reports and schema-valid results...`, both ancestors of this tip):

- `src/uavx/perception/objects.py`: five fixed classes (survivor, wreckage, tent, supply_crate,
  signal_fire); `MockObjectDetector`/`SidecarObjectDetector`; `ObjectDetectionWorker` runs the model on
  its own thread/process, bounded pending dict (`max_pending`, drop-oldest, replace-counted), never
  blocks `submit()`; every result carries `inference_ms`, `model_id`, `model_sha256`,
  `unknown_classes`; any exception, timeout, bad checksum, or missing weights file ends the detector
  (`health=FAILED`) with **no fabricated boxes** and marker reporting continues.
- `scripts/object_detector_sidecar.py`: the model runs in a separate low-priority (`os.nice(10)`)
  process, verifies the weights sha256 before importing `ultralytics`, talks JSON lines + raw BGR over
  pipes.
- `src/uavx/perception/camera_pipeline.py` / `mission_reporting.py`: `project_pixel_to_ground` accepts
  an independent `vfov_rad`; `MissionReportingService` (mission-owned, subclasses the unmodified
  P1.7-owned `reporting/service.py`) feeds the configured `hfov_deg`/`vfov_deg` and the vehicle's
  declared manifest `camera_topic` into every `ObjectDetection` event, alongside the frame-time pose
  (`FrameRef`: `observation_id`, `uav_id`, `frame_seq`, `stamp_s`, `pose`, `camera_topic`).
  `test_defaults_are_the_official_camera_everywhere` (`test_phase1_2_perception.py`) is the FOV
  regression test: it pins the default `hfov_deg`/`vfov_deg` to the official 640x480/2.0 rad square-pixel
  camera, the exact bug class the comment in `config.py` describes (a stale 60x45 deg default that
  scaled ground positions by 0.37).
- `src/uavx/config.py` (`PerceptionConfig`): `object_detection_enabled` defaults `False`;
  `object_model_path`/`object_model_sha256`/`object_python` are config fields, no hash or path literal
  in code; `enforce_plan_budget` (`PlannerConfig`) defaults `True` and is untouched by this work.
- `src/uavx/swarm_orchestrator.py` (`_object_worker`, `_start_detection_reporting`): the worker is built
  only if `object_detection_enabled`; any construction failure is caught and logged, flight unaffected;
  geometry (`extent`) comes from the UAVSim manifest ROI intersected with the geofence, never a literal
  500 m/1 km fallback.
- No world/target/ground-truth file or scene topic is imported anywhere in
  `src/uavx/perception/objects.py`, `camera_pipeline.py`, `mission_reporting.py`, or
  `scripts/object_detector_sidecar.py` (checked by grep on this tip).

## Checkpoint provenance (selected this run)

M001 is the backed-up, hash-verified candidate (`/home/azureuser/uavx-artifacts/models/m001/best.pt`).
Re-verified this run: `sha256sum` of the live file is
`c847a45dec3212c382ca36f8efb15749584d3abb518d7d09f3e955dbf8f80586`, matching both the training
`SHA256SUMS` and `~/uavx-dataset-generator/reports/M001_TRAINING_AND_COMPARISON.md`. No M000 artifact
exists on this host (`~/uavx-artifacts/models/` has only `m001/`). The dataset report describes
independent validation on untouched seeds; live performance is not established and is not claimed here.

## Change made in this worktree

- Added `config/p1_5_detector_search.yaml`: a 1-UAV, no-forest-world camera + detector mission config
  (copy of `config/p1_4_camera_coverage_search.yaml`'s geometry-from-manifest pattern) that sets
  `perception.object_detection_enabled: true`, `object_model_path`/`object_model_sha256` to the verified
  M001 checkpoint above, and `object_python` to an explicit placeholder
  (`REPLACE_WITH_ULTRALYTICS_INTERPRETER_PATH`) because no interpreter with `ultralytics` exists on this
  VM (checked `uavx-env` and `uavx-env-ai`; both raise `ModuleNotFoundError`). Loaded and verified with
  `load_mission_config()` on this tip: `object_detection_enabled=True`, hash tuple set,
  `planner.enforce_plan_budget=True`, `flight_backend.uavsim_vehicles="1"`. Until `object_python` is set
  to a real interpreter, the sidecar fails `BACKEND_UNAVAILABLE` at launch and the worker reports
  `FAILED`: no fabricated detections, flight unaffected (this is the designed fail-closed path, exercised
  by `test_bad_hash_disables_worker`/`test_exception_produces_no_boxes`, not a new defect).
- No `src/uavx` code changes were needed: inspection plus the full targeted test run below confirm every
  card requirement already holds on this tip.

## Tests

`timeout 600 ~/uavx-env/bin/python -m pytest -q -p no:cacheprovider src/uavx/tests/test_p1_5_*.py src/uavx/tests/test_phase1_5_detector.py src/uavx/tests/test_phase1_2_perception.py`

64 passed, 1 skipped (the optional real-checkpoint replay, `test_optional_real_checkpoint_replay`, stays
skipped: it requires `P15_REAL_REPLAY_IMAGE`, `P15_MODEL_SHA256`, `P15_MODEL_PYTHON`, none of which are
set because there is no local interpreter with `ultralytics`). Log:
`phase_reports/phase_1/evidence/P1.5_pipeline_targeted_tests.txt`, copied to
`~/grokbot_runs/evidence/pipeline_p15/`.

Covered by the existing stub-model tests, confirmed passing on this tip: async non-blocking submit +
bounded queue with drop-oldest (`test_bounded_queue_nonblocking_and_identity`), hash mismatch disables
the worker (`test_bad_hash_disables_worker`), an exception produces no boxes
(`test_exception_produces_no_boxes`), configured vertical FOV changes ground projection
(`test_vertical_fov_controls_projection`, plus the official-camera FOV regression test above), unknown
sidecar class labels dropped and counted (`test_unknown_class_dropped_and_counted`), and the camera
topic + frame-time pose + configured FOV reach the mission-reporting adapter unchanged at square pixels,
changed when vfov differs (`test_p1_5_mission_reporting.py`, 3 tests).

## Blockers

- No interpreter with `ultralytics` on this VM: the real-checkpoint replay test stays skipped, and
  `config/p1_5_detector_search.yaml`'s `object_python` is a placeholder. Supplying one is the only
  remaining step before the detector can produce a real detection in any run (sim or live).
- Live camera accuracy/latency: NOT_RUN. Prior live prerequisites (P1.2 live acceptance, Webots RC1
  provenance, W-DISARM-01/W-E-D1-01 disarm checks, authorized session) remain pending, unchanged by this
  work.
- `config/p1_5_detector_search.yaml` is written but not flown; the sim wrapper
  (`~/grokbot_runs/pipeline/flight_nf_p15.sh`, `env_p15.sh`,
  `~/grokbot_runs/pipeline/P1.5_READY_FOR_SIM.md`) is prepared, not executed, and its `NF_MISSION_COMMIT`
  is a placeholder pending this worktree's commit.
