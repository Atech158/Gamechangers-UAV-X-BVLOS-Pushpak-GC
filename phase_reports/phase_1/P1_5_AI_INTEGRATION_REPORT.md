# P1.5 detector integration — PARTIAL

Source HEAD: `f0adabfc49434f7af3ef99eeba25a157c6e83a6c` (uncommitted changes). Offline only; no flight or simulator run.

## Checkpoint provenance

M001 is the recommended candidate per the dataset comparison report. Backup `/home/azureuser/uavx-artifacts/models/m001/best.pt` and training copy match the training `SHA256SUMS`: `c847a45dec3212c382ca36f8efb15749584d3abb518d7d09f3e955dbf8f80586`. The existing loader requires the configured `object_model_path`, `object_model_sha256` allowlist and `object_python`, and remains disabled by default. A mismatch or missing file fails the worker without detections. The dataset report describes independent validation and untouched test seeds; live performance is not established.

## Gap list and changes

- Existing sidecar isolates inference, checks weights and model class map, bounds pipe operations, and consumes decoded camera frames in BGR (decoded from real camera RGB when provided). The worker now also bounds pending vehicles, drops the oldest pending frame, measures latency, attaches model identity and counts unknown sidecar labels. Errors have no boxes.
- Frame/result structures now support camera topic, pose and model identity in events, but the existing reporting service does not supply the topic; its modification is explicitly out of scope. Pose is the existing frame-time pose when available.
- Projection now accepts a vertical FOV and has a regression test, but the reporting-owned service and coverage call still use the square-pixel derived vertical FOV instead of configured `vfov_deg`. End-to-end configured FOV remains incomplete.
- No configuration was changed to activate a checkpoint; runtime operator must configure the verified backup and expected hash. No reference masks or ground truth are model inputs.
- Real RGB replay and live camera accuracy/latency remain unverified. Prior live prerequisites (Webots provenance, disarmed checks, authorized session) remain pending. Evaluation parameter behavior was not changed by this perception-only work.

## Tests

`timeout 600 ~/uavx-env/bin/python -m pytest -q -p no:cacheprovider src/uavx/tests/test_phase1_5_detector.py src/uavx/tests/test_phase1_2_perception.py src/uavx/perception/objects.py src/uavx/perception/camera_pipeline.py`

61 passed, 1 skipped; log: `phase_reports/phase_1/evidence/P1.5_targeted_tests.txt`. The optional real checkpoint replay requires `P15_REAL_REPLAY_IMAGE`, `P15_MODEL_SHA256`, and `P15_MODEL_PYTHON`. Stub tests do not establish detector accuracy.

## Blockers

- Reporting-owned service does not pass camera topic into FrameRef or configured vertical FOV into projection and coverage; user prohibits editing reporting modules.
- Real RGB replay not run: no replay frame supplied; live camera accuracy and latency pending.
- M001 model is not enabled or selected in mission configuration; deployment must explicitly configure interpreter, path, and trusted hash.

## Camera topic and configured FOV integration (commit f35508f2501530d66fa76426820ca59d100309d0) — PARTIAL

The orchestrator now builds `MissionReportingService` (src/uavx/perception/mission_reporting.py, mission-owned). It subclasses the P1.7-owned `reporting/service.py`, which is **unchanged**, and overrides only the object-detection submit and drain steps:
- FrameRef.camera_topic is the vehicle's declared manifest topic.
- Boxes are projected with the configured hfov_deg and vfov_deg, which are now also passed to the service; before, the service used its default hfov.
- With the default 640x480 square-pixel camera, ground positions are identical.

Tests: `test_p1_5_mission_reporting.py`, 3 passed. They check that the topic is present in ObjectDetection events, that positions are unchanged at the default FOV, and that a configured 60 deg vfov changes the projection. Targeted set: 781 passed, 1 skipped.

Real RGB replay with M001 was **not run**. The checkpoint is present (`/home/azureuser/uavx-artifacts/models/m001/best.pt`), but this VM has no interpreter with ultralytics; the replay test stays skip-if-absent.
