# AI-Integration-1: Test Results

| | |
|---|---|
| Date | 2026-11-18 |
| Environment | `techfest-Main`, Python 3.14.4, pytest 9.1.1, repository `run-env` @ `5378402` |
| Summary | **No new tests were written or run.** The backup gate failed before Stage 5, so there is no new code to test. No model inference was run |

## 1. Checks executed in this phase (all read-only)

| Check | Command (abridged) | Result | Status |
|---|---|---|---|
| Box copy of reports matches local | `rclone check phase_reports box:PUSHPAK-UAVX/Reports/phase_reports --one-way` (and the same for `reports`) | 0 differences; 1,077 + 5 matching | VERIFIED |
| M000 weights hash | `sha256sum training/runs/m000_baseline/weights/best.pt` | `96f60795…f338`, matches the AI-01 reports | VERIFIED |
| M000 run manifest | Each `SHA256SUMS` entry resolved under `m000_baseline/` or `training/logs/` | 9/9 OK | VERIFIED |
| M001 weights hash | `sha256sum training/runs/m001_targeted/weights/*.pt` | best `c847a45d…0586`, last `082f94f9…ab86`, match `M001_TRAINING_AND_COMPARISON.md` | VERIFIED |
| Class map | `datasets/uavx_yolo/{v002,val_b03_v001}/data.yaml` | 0 survivor, 1 wreckage, 2 tent, 3 supply_crate, 4 signal_fire | VERIFIED (dataset files). Checkpoint `names` not read: needs the model to be loaded |
| Training settings | `training/runs/m000_baseline/args.yaml` | imgsz 640, conf/iou null (library defaults), max_det 300, class-aware NMS, CPU | VERIFIED |
| Val set present | `ls datasets/uavx_yolo/val_b03_v001/images/val` | 39 images | VERIFIED |
| Inference runtime | `.venv-yolo/bin/pip freeze` | torch 2.15.0+cpu, ultralytics 8.4.212, Python 3.14.4 | VERIFIED |
| Mission env lacks AI runtime | `~/uavx-env/bin/pip list` | No torch, ultralytics or onnxruntime | VERIFIED |
| Marker–prop geometry | Computation from official `world.py` constants | Plate centre from prop origin: 3.2 / 5.9 / 5.4 / 3.6 / 5.1 m; separation ≥ 15 m | VERIFIED (source) |

## 2. Existing regression suite
- **Last run:** 2026-11-18 09:09:54–09:18:12 UTC, in the migration audit (`reports/CURRENT_CODEBASE_HEALTH_AUDIT.md`). Result: **1068 passed, 1 xfailed, rc 0**.
- **Not re-run in this phase:** no mission file has changed since then. This is VERIFIED: the repository manifest written at 10:10 UTC (`reports/backup_manifest_20261118/uavx_project_all_files.sha256`) is identical to the audit's post-test snapshot for every file outside `reports/`. The only extra lines are `.git` entries, which the audit snapshot excluded.

## 3. Planned offline tests (written only after the gate passes; all with `MockObjectDetector`, no weights)

| Test | What it proves |
|---|---|
| `test_class_map_five_classes_exact` | ids 0–4 ↔ names; aliases (`crate`, `bonfire`) map to canonical names; any other id is rejected |
| `test_detection_schema_validation` | Boxes finite, inside the frame, x1 < x2, conf ∈ [0, 1]; invalid boxes rejected and counted |
| `test_invalid_frames_not_sent_to_detector` | `decode_frame` rejections (bad stamp, truncated buffer, encoding) never reach the detector |
| `test_empty_detections_are_status_empty` | EMPTY is distinct from ERROR and TIMEOUT |
| `test_duplicate_boxes_merged_within_frame` | M001-style duplicate survivor boxes become one |
| `test_confidence_threshold_filtering` | Boundary at exactly 0.25 and configurable threshold |
| `test_mock_inference_preserves_frame_identity` | `observation_id`, `uav_id`, `stamp_s`, `image_sha256` and topic carried through unchanged |
| `test_late_result_uses_original_stamp_and_pose` | Worker delay does not move the timestamp or pose used for projection |
| `test_worker_never_blocks_event_loop` | With a mock detector that sleeps 2 s, the reporting tick still returns in under 50 ms; frames DROPPED/TIMEOUT counted |
| `test_association_same_frame_geometry_required` | Object and marker in one image but at an implausible relative distance gives `UNASSOCIATED`, not `ASSOCIATED` |
| `test_association_ambiguous_between_two_markers` | Two markers within the gate give `AMBIGUOUS`, with both candidates listed |
| `test_association_class_conflict_reported` | Survivor vs signal_fire on one marker gives `CLASS_CONFLICT` |
| `test_marker_only_and_unassociated_object` | Missing object or missing marker states |
| `test_evidence_package_hash_and_sidecar` | Evidence JPEG sha256, sidecar boxes, model sha256 included |
| `test_detector_failure_degrades_to_aruco_only` | Initialisation failure, checksum mismatch or repeated errors: ArUco reports unchanged; one alert |
| `test_no_model_import_at_module_import` | Importing `uavx.perception.objects` does not import torch or ultralytics |
| `test_disabled_by_default_backward_compatible` | Existing configurations produce byte-identical reporting behaviour; full regression stays at 1068 + 1 xfail |

## 4. Not tested (explicitly)
- Real model inference (any backend).
- Inference latency and memory on this host under mission load.
- Simulator frames through the detector.
- Any flight.
