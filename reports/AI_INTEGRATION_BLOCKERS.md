# AI-Integration-1: Blockers and Open Questions

**Date:** 2026-11-18.

**Labels:**
- VERIFIED
- REPORTED
- PLANNED
- BLOCKED
- UNKNOWN

## 1. Blockers

| ID | Blocker | Severity | Evidence | Unblock by |
|---|---|---|---|---|
| AI-B1 | **Backup gate failed.** No verified off-VM copy of the mission source, git, AI-01 workspace, labels, Label Studio DB or weights. Only `phase_reports/` and `reports/` are on Box (verified) | CRITICAL | `AI_INTEGRATION_BACKUP_GATE.md` §1–2 | Approve and run the encrypted Box procedure (§4 there); pass `cryptcheck` and the restore drill |
| AI-B2 | No inference runtime in the mission environment (`~/uavx-env` has no torch, ultralytics or onnxruntime) | HIGH | pip list | Choose runtime (a), (b) or (c); review dependencies; approve |
| AI-B3 | Model behaviour inside the stack is unverified: checkpoint class names, input colour order, output format, latency and memory are all REPORTED or UNKNOWN | HIGH | Contract §1.3, §1.5 | Approved offline model test on the 39 val images (no simulator) |
| AI-B4 | Inference must not run on the flight-safety event loop. `_reporting_tick` is synchronous on that loop today | HIGH | `swarm_orchestrator.py` `_reporting_loop` and `_reporting_tick` | Worker design AD2 (planned) |
| AI-B5 | Association relies on UAVSim generator geometry (plate offset 3.2–5.9 m, 15 m separation) from the current source. Whether the final run uses the same generator is UNKNOWN | MEDIUM | `world.py` | Confirm with the organisers, or keep the offsets configurable with conservative tolerances |
| AI-B6 | Localisation uncertainty is uncalibrated. Marker absolute error has 3 samples (0.16–11.93 m) | MEDIUM | S3 score | Collect data in approved simulator runs |
| AI-B7 | Model generalisation unknown: same renderer and assets as training; test seeds unrendered; far-field misses; M001 survivor duplicate boxes | MEDIUM | AI-01 reports | AI-01 roadmap (final test-seed evaluation) |
| AI-B8 | Whether object classification is scored or timed is not established by any official source seen | MEDIUM | Handoff §1.2 | Organisers |
| AI-B9 | Secrets present in the AI-01 workspace (`labelstudio/credentials.env`, `labelstudio/data/.env`) must stay out of backups and commits | MEDIUM | File names only | Exclude them; store in the team's password manager |

## 2. Decisions needed from the user
1. Approve the backup procedure, and provide the crypt passphrase interactively.
2. Choose the model: M000 (named in the brief) or **M001** (AI-01's recommended candidate; better on every headline metric; more survivor duplicate boxes).
3. Choose the runtime: in-process, sidecar process, or ONNX.
4. Permit a bounded offline model run on the val images (no simulator) once the integration code exists.
5. Choose the default confidence threshold (AI-01 used 0.25 without tuning) and the association parameters (N frames, margins).

## 3. Stopping point
Stopped before any code change, model execution, simulator test or flight, as required by the gate. Waiting for approval.
