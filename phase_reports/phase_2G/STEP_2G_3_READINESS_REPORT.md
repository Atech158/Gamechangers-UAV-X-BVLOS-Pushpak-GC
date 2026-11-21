# Step 2G-3: First Rescue Mission Readiness (OFFLINE ONLY)

| | |
|---|---|
| Date | 2026-11-21 |
| Base | `main` `f617526` (step 2G-2) |
| Scope | Tests, code and documents. **Nothing launched, armed or flown; the 0.50 pre-arm RTF gate is unchanged; no Azure, organizer or Webots-branch change** |
| Labels | VERIFIED (test or offline run), PLANNED, UNVERIFIED (never live), BLOCKED |

## 1. Camera-to-GCS end to end with real perception (VERIFIED offline)

`src/uavx/tests/test_phase2g_3_camera_e2e.py`, 13 tests.

**Real components:** OpenCV ArUco detection; frame decode; the stamp-to-autopilot clock learning (a 7.3 s offset is learnt, not assumed); pose interpolation; ground projection; confirmation; target registry; evidence store; report link; GCS receiver. Mission-level tests also use the real `SwarmOrchestrator` and the real TCP wire format into the mission's own `FrameReceiver`.

**Synthetic parts:** the frames, rendered through an independent inverse camera (640×480, 2.0 rad, 3 m plates with 2.4 m markers), and the vehicle, a kinematic fake at 5 m/s with RTF 5.

| Requirement | Test and measured result |
|---|---|
| Frames reach the pipeline | Service level: 401 frames, 0 rejected. Mission level: about 725 frames over TCP, 0 rejected |
| ArUco on moving-camera sequences | 5 m/s lanes at 20 m and 25 m, 10 Hz: every marker in the footprint detected |
| Consistent timestamps and geolocation | Detection time is on the world clock, inside the marker's visibility window. **Position error < 1 m** at service level; **0.38–0.77 m** at mission level |
| A new marker gives exactly one report | 3 markers, 3 reports; mission level 2 markers, 2 reports |
| Repeated observations, no duplicates | 6 passes over the same lane: still 3 reports, `duplicate_target_reports` 0 |
| Correct details at the GCS | Received marker id, estimated position and evidence SHA-256 equal the sent ones; UAV and GCS evidence identical |
| Late-appearing targets during a revisit | A marker added after first coverage is reported during the revisit and flagged `area_previously_surveyed` |
| No false positives | A marker 65 m off track is never reported. Non-competition ids (outside 0–9) are rejected; correct behaviour, found by these tests |
| Telemetry gap | A marker in view only more than 1 s after the last pose is never placed or reported; after telemetry resumes, markers are reported |
| Camera transport failures | Corrupt header: the receiver drops the connection, the bridge reconnects, detection continues, `SEARCH_COMPLETE`. **Dead stream mid-flight**: see §2 |

**Limits of the synthetic data** (stated, not hidden):
- no motion blur, rolling shutter, lens distortion, lighting, shadow, tree occlusion or terrain;
- an exactly nadir camera;
- exact stamps.

These tests prove the software path, geometry and bookkeeping, **not live detection rates.** Phase 2E S3 detected 3 of 5 existing markers at hover in a live run.

**Finding: radio range.**
- The search area is 115–235 m from the GCS at (−365, 0). The radio range is 100 m in our config, and 50 m in the official `params.yaml`.
- A lone UAV therefore holds its reports while searching and delivers them over its pad on return. VERIFIED: received with identical evidence, about 30 s, honestly **LATE**.
- Meeting the 10 s requirement needs a relay vehicle (2-UAV work). The runbook and checklist now expect LATE for the first flight.

**Finding: stale pose tolerance.** At 5 m/s, a pose up to `POSE_MAX_AGE_S` (1 s) old can misplace a target by up to 5 m. Confidence is already lowered beyond 0.5 s. This is documented and unchanged.

## 2. Camera-gap handling during SEARCH (new; VERIFIED by mock)

Before this step, a camera stream that died during the search was **silent**: lanes flown blind counted as searched.

**Now** (`swarm_orchestrator.py`):
- From SEARCH start, per-vehicle frame arrival is watched on the mission clock.
- 3 sim-s without a frame logs `CAMERA_STALE`; `CAMERA_RESUMED` and `CAMERA_FIRST_FRAME` are also recorded, in `search.camera_events`.
- **The flight never stops for a camera gap.**
- A lane counts as searched only if a frame arrived within 3 sim-s of its far end and no gap overlaps it. Otherwise it is listed in `lanes_not_imaged` and left unvisited for the revisit planner, which now takes never-imaged lanes first.
- No revisit is started while the camera is stale (`revisit_end=CAMERA_STALE`).
- A pass with blind lanes ends as `SEARCH_INCOMPLETE_IMAGING`, not `SEARCH_COMPLETE`.

**Mutation check:** without the freshness rule, 3 tests fail.

**Two step 2G-1 expectations were corrected**, honestly: camera-on tests that send no frames now end `SEARCH_INCOMPLETE_IMAGING` instead of `SEARCH_COMPLETE`.

## 3. Mission readiness review (VERIFIED offline)

- **Runbook commands:** the runbook's own G3 commands (topic extraction, attribution check, camera checker; a correct FAIL with no bridge) and G4 (plan check, PASS) were executed offline against the real run-01 manifest. All bash blocks parse.
- **Runbook revision 2:**
  - G7: imaging rule and `SEARCH_INCOMPLETE_IMAGING`;
  - G6: camera console patterns, with no operator action on `CAMERA_STALE`;
  - G8: camera events and the radio-range LATE expectation;
  - G10: acceptance updated.
- **Checksums:** `SHA256SUMS_2G_L1` regenerated.
- **Preflight sequence, simulator lock, failure handling and cleanup** were reviewed against 2F revision 11:
  - the lock is taken fail-closed in G1 and released only after cleanup;
  - the bridge is stopped in every cleanup path;
  - BLOCKED cases keep the lock.
- **New:** `FIRST_SEARCH_FLIGHT_ACCEPTANCE_CHECKLIST.md`, with the 8 items and their evidence.

## 4. RTF decision

**Measurements, 1 UAV disarmed on the ground** (all VERIFIED earlier):

| When | Host | Value | Notes |
|---|---|---|---|
| 2026-11-08/09 (Phase 2E) | earlier Spot hosts | 0.466–0.538 | 0.495, 0.518, 0.523, 0.538 with affinity |
| 2026-11-21 07:17 (run 01) | host A | **0.483** 15-s mean (0.469–0.502) | RTF monitor only. Gate FAIL |
| 2026-11-21 08:35–08:56 | host A | 0.461 / 0.451 | Profilers running (pidstat -t, perf) |
| 2026-11-21 09:37 | — | worker unreachable; rebooted 09:42 | **Likely a new host** (Spot); no Gazebo measurement since |

**Airborne** 1 UAV: 0.79–0.87.

**Recommendation: one short disarmed rehearsal on the existing worker first.**
- **Cheapest:** about 20–25 minutes on the running Spot VM, about $0.10, no Azure change.
- **Informative:** the host probably changed after the eviction, and Spot placement alone moved ground RTF by about 9% before (0.466 → 0.538).
- **Doubles as the dress rehearsal:** it runs runbook G1–G5, which live-verifies the never-exercised camera bridge (G3), the plan check on the live manifest (G4) and the telemetry init. Those must work before any flight anyway.
- **Never arms:** the pre-arm reading is taken and the run ends in NEVER-ARMED cleanup.

**If it again measures below 0.50,** the next step is the faster-core VM benchmark (`Standard_NV12ads_A10_v5`; `reports/RTF_INVESTIGATION_REPORT.md`). That needs your Azure approval. The gate stays at 0.50 either way.

**Authorization text needed for the rehearsal** (not given):
> I authorize ONE disarmed rehearsal, run 2G1_REHEARSAL_01, on the existing Azure worker pushpak-spot, of phase_reports/phase_2G/RUNBOOK_2G_LIVE_SEARCH_1UAV.md revision 2 steps G1 to G5 only (Phase 2F runbook revision 11 §1–§7 with NV=1, the camera bridge and G3 frame check, the G4 plan check, the §6b telemetry request SET_MESSAGE_INTERVAL 245 to sysid 1, and the §6c pre-arm RTF reading recorded for at least 120 s), then NEVER-ARMED cleanup through the documented gate. The mission (G6) is not started; no arm, takeoff, mode, LAND or movement command. Simulator lock required; no Azure changes; the 0.50 gate is unchanged.

## 5. Tests

| Suite | Result |
|---|---|
| `test_phase2g_3_camera_e2e.py` (new, 13) | **13 passed** (about 80 s) |
| `test_phase2g_1_search_sweep.py`, `test_phase2g_2_revisit.py` | 59 passed (2 expectations corrected, §2) |
| Full offline suite (main VM) | **1317 passed, 1 xfailed**, rc 0, 800 s (1304 + 13 new). `evidence/pytest_full_after_2G_3.txt`. Both runbooks expect 1317 |

## 6. Flight readiness

- **Software:** ready for an authorized rehearsal and, if the RTF check passes, the first search flight.
- **Live-UNVERIFIED items:**
  - the camera bridge on the hardened path;
  - live detection rate while moving;
  - waypoint arrival tolerance and leg timeouts at live RTF.
- **Remaining blocker:** pre-arm RTF ≥ 0.50, not met as last measured (BLOCKED until re-measured or the worker changes).
