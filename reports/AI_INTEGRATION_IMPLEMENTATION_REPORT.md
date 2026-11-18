# AI-Integration-1: Implementation Report

| | |
|---|---|
| Date | 2026-11-18, 10:07–10:45 UTC |
| Environment | `techfest-Main` (Central India), Ubuntu 26.04.1, Python 3.14.4 (`~/uavx-env`). Repository `/home/azureuser/uavx-project`, `run-env` @ `5378402` |
| Outcome | **Stopped at Stage 0 (backup gate failed). Stages 1–4 completed as inspection and design. Stages 5–6 (code and tests) NOT started** |

## 1. Stage status

| Stage | Result | Status |
|---|---|---|
| 0. Backup gate | **FAIL.** Off-VM copy verified only for `phase_reports/` and `reports/` (Box, 0 differences). Source, git, AI-01 workspace, labels, Label Studio DB and weights have no verified off-VM copy. Manifest and procedure written | VERIFIED. See `AI_INTEGRATION_BACKUP_GATE.md` |
| 1. AI-01 deliverables | M000 and M001 located; sha256 verified; class map, settings, metrics and runtime documented. **A newer model, M001, exists** (trained today) and is AI-01's recommended candidate | VERIFIED (files and hashes); metrics REPORTED |
| 2. Integration points | Attachment point identified: `DetectionReportingService.process_frame`. **Design-critical finding:** the reporting tick runs on the flight-safety event loop, so inference must run off-loop | VERIFIED (code) |
| 3. Adapter design | Protocol, mock and real backends, worker, configuration, error codes | PLANNED: `AI_INTEGRATION_INTERFACE_CONTRACT.md` §3 |
| 4. Association design | Same-frame geometry versus cross-frame, class offsets from official source, neighbour test, accumulation, conflict states | PLANNED: contract §4 |
| 5. Implementation | **Not started** (gate) | BLOCKED |
| 6. Offline tests | **Not written or run** (no code to test). Test plan in `AI_INTEGRATION_TEST_RESULTS.md` | BLOCKED |
| 7. Reports | This report, the contract, test results, blockers and backup gate | Done |

## 2. Changed files

**Mission code, configuration and tests: none.** Files created (reports only):

| File | Purpose |
|---|---|
| `reports/AI_INTEGRATION_BACKUP_GATE.md` | Gate result, what is and is not backed up, secure procedure |
| `reports/AI_INTEGRATION_INTERFACE_CONTRACT.md` | Model facts, integration points, adapter and association design |
| `reports/AI_INTEGRATION_IMPLEMENTATION_REPORT.md` | This file |
| `reports/AI_INTEGRATION_TEST_RESULTS.md` | Checks performed, test plan |
| `reports/AI_INTEGRATION_BLOCKERS.md` | Blockers and decisions needed |
| `reports/backup_manifest_20261118/` (7 files including `SHA256SUMS`) | sha256 manifests (repository 1,690 files; AI-01 3,017 files excluding the venv and secrets), environment freezes, image digests, official repository state |

**Not touched:**
- The AI-01 workspace and its weights: read and hashed only.
- `meity_grand_challenge`.
- Git state.
- Containers. No model was loaded, nothing was installed and no simulator was started.

## 3. Architecture decisions (proposed; adopting them requires approval)

| # | Decision | Reason |
|---|---|---|
| AD1 | The detector attaches alongside `CameraPipeline` inside `DetectionReportingService`, sharing `CameraObservation` identity | Keeps one frame identity (`observation_id`, stamp, image hash) for marker and object evidence. ArUco untouched |
| AD2 | Inference runs **off the asyncio loop** in a worker with a per-vehicle queue of size 1 (newest frame wins) and a timeout | The reporting tick shares the loop with the 0.5 s flight safety tick |
| AD3 | Explicit `initialize()`, lazy import of torch and ultralytics, sha256 allow-list, class-map check | No model load at import. Fail closed on the wrong weights |
| AD4 | A detector failure degrades to ArUco-only, never stops flight or marker reporting | Same principle as the existing "flight is unaffected" reporting loop and the Phase 1 null model |
| AD5 | Association needs geometric consistency (same-frame relative geometry preferred) and a neighbour margin. One class per site; conflicts are reported, not resolved | Brief rule: no same-image association. Marker error up to about 12 m against a 15 m site separation |
| AD6 | Object assessments are separate `SiteAssessment` reports linked to the marker report. The marker 10 s clock is unchanged | Avoids changing verified marker timing semantics |
| AD7 | Weights are copied into a mission-side artefact directory with a recorded hash, not referenced inside the AI-01 workspace | AI-01 fair-play separation (`CLAUDE.md`). Reproducible deployments |

**Open choice of runtime (user decision):**
- **(a)** install torch-cpu and ultralytics into `~/uavx-env`. Same Python 3.14 as `.venv-yolo`; numpy 2.5.2 vs 2.5.4 needs checking.
- **(b)** a separate inference sidecar process with its own pinned venv, talking over localhost. This isolates crashes and CPU from the mission process.
- **(c)** an ONNX export from AI-01 plus `onnxruntime`.

I recommend (b), or (c) if AI-01 can export. Either needs a dependency review and approval.

## 4. What is and is not true now

| Claim | State |
|---|---|
| Interface implemented | **No.** Designed only (PLANNED) |
| Offline tests passed | **No new tests exist.** The existing regression (1068 passed, 1 xfailed) was verified today at 09:18 UTC, before this phase. No code has changed since, so it still describes the current tree |
| Actual model inference tested | **No.** Not run (needs approval) |
| Simulator integration tested | **No** |
| Flight validation tested | **No** |
| AI integration operational | **No.** It must not be described as operational |

## 5. Approval requests
1. Run the secure backup procedure (`AI_INTEGRATION_BACKUP_GATE.md` §4). That re-opens the gate for Stages 5–6.
2. Choose the model (M000 or M001) and the runtime option (a, b or c).
3. Separately, and later: a bounded offline model test on the 39 val images with the chosen runtime, to confirm the class map, the input convention (BGR), output format, latency and memory on this host. No simulator.
