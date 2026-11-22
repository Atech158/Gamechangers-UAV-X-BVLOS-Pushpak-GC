# UAV-X Current Blockers and Roadmap

**Written:** 2026-11-17. Labels have the same meaning as in `PUSHPAK_UAVX_COMPLETE_DEVELOPMENT_HANDOFF.md`. Anything given as a cause without proof is marked **hypothesis**.

## 0. Updates 2026-11-22 (organizer clarifications, user-reported)

The table in §1 is kept as written on 2026-11-17 (history). These entries change its status:

- **K5 RESOLVED:** the radio range is 100 m by organizer clarification. History is kept in §1.
- **K15 UPDATED:** recharge is permitted (never instant); POIs spawn until 30 min; the mission has no fixed end. The rotation planner (step 2H-2) and the multi-wave campaign (step 2H-4) are on branch `dev/2h-relay`, IMPLEMENTED / UNTESTED.
- **K1 CLOSED earlier:** the search sweep is in the live loop (Phase 2G, `main` `21ae30f`).

## 1. Blockers and risks (most severe first)

| ID | Description | Sev. | Component | Reproduction / evidence | Likely cause | Next investigation | Depends on |
|---|---|---|---|---|---|---|---|
| K1 | No search or task allocation in the live mission loop. Only supplied coordinates are flown | CRITICAL | planner / orchestrator | `swarm_orchestrator.py`: search objects are built at about lines 397–440 and never used again. `target_registry.py` docstring says the allocation is "later work" | Effort went to flight safety (2C–2F) | Build a kinematic search harness and implement 2 strategies (see `SEARCH_STRATEGY_COMPARISON.md` §4) | R_COMM decision (K5) |
| K2 | Rescue objects are neither detected nor associated with markers. There is no detector interface | CRITICAL | perception | grep finds no yolo/onnx/torch in `src/`. The host env has no torch | Separate workstream | Agree the interface contract (handoff §12); export to ONNX or run as a sidecar | AI-01 |
| K3 | No multi-UAV mission-stack flight. The first live 2-UAV short hop is gated | CRITICAL | fleet layer | `phase_2F/PAUSE_CHECKPOINT.md`; runbook rev 5 §19 | Process: decisions and review pending | Answer E-D1..E-D5, review rev 5, authorise 2F-1c | User decision |
| K4 | If the mission process crashes, the vehicles hover with nobody supervising them. The overlay is OFF. The liveness checker detects this but cannot act | HIGH | recovery | L3 (live) shows the hover. 2F-1c-E report: "Mission crash still NOT solved" | Design: the companion is the only supervisor | Decide E-D1 (overlay per vehicle? external watchdog?). Live test of the overlay per vehicle | User decision |
| K5 | R_COMM is 50 m in the official `test/params.yaml` and 100 m in the brief. The 29 Oct clarification document is missing | HIGH | comms, search | `competition.py` docstring; `~/meity_grand_challenge/test/params.yaml` | Sources disagree | Ask the organisers. Until answered, make every strategy work at 50 m | Organisers |
| K6 | Throughput. A full mission takes about 1 h of wall time on the worker (single UAV, RTF ≈ 0.8) and about 3.3 h on the main VM. The Spot worker has been evicted at least 3 times | HIGH | infrastructure | `FLEET_SCALING_REPORT.md`, `DART_…` | Gazebo physics is single-threaded | Decide on a higher-clock SKU or non-Spot capacity; use kinematic harnesses for strategy work | User / Azure budget |
| K7 | About all work since 2026-08-31 is uncommitted (167 entries) on one VM | HIGH | repository | `git status` | Commit was never authorised | Commit to a branch, or archive with checksums, once the user authorises | User |
| K8 | The 10 s detection-to-GCS requirement cannot be proven: the radio is a model with an assumed 250 kB/s, and there is no separate GCS process | HIGH | reporting | `reporting/link.py` `ReportLinkConfig` | There is no official bandwidth and UAVSim has no radio | Build a real inter-process GCS over UDP and measure; run sensitivity tests at 25–250 kB/s | Organisers (bandwidth) |
| K9 | D-B3: a descent already under way cannot be paused for an emergency | MEDIUM | LandingScheduler | 2F-1c-D report | Design limit | User decision (runbook §19) | — |
| K10 | Manual LAND path is BLOCKED: provisional 5 s threshold, streams unverified in SITL, probe not wired to the step-A log, shared EKF | MEDIUM | operator procedure | Runbook §11, §16 | — | Verify the streams in a disarmed SITL run | Approval for SITL |
| K11 | Phase 2E is unfinished: S3b unscored, S3c landing not flown, report not written, stale "3.0 s dwell" log text | MEDIUM | 2E | `phase_2E/PAUSE_CHECKPOINT.md`; S3b has no `08_score.txt` | Paused by the user | Score S3b with `evidence/tools/score_s3.py`; finish the report | — |
| K12 | S3 detection quality: 2 of 5 existing markers missed; marker 6 refined error 11.93 m | MEDIUM | camera pipeline | `phase_2E/evidence/live/S3/08_score.txt` | **Hypothesis:** the marker 6 sighting came during a fast turn. The misses were out of the footprint or too few frames | Analyse S3b; run a moving-flight detection test | — |
| K13 | Wrong assumptions in legacy code: the Phase 1 planner assumes HFOV 60° (official ≈ 115°); the `RelayManager` packet path allows 550 m | MEDIUM | search, relay | Phase 1 report; 2E checkpoint | Pre-manual design | Fix before any reuse | — |
| K14 | The workspace parm refuses to arm (B5). Off-pad landing penalties are UNKNOWN (B2). RTL on RC failsafe (B10) | LOW–MED | config, policy | 2D-FIX §4 | Local edit | Retire the workspace parm edit | User |
| K15 | 20 min endurance against a 30 min site schedule. No relaunch or rotation design | MEDIUM | mission design | MANUAL §1, params.yaml | — | Design staggered launches and rotation | K1 |
| K16 | One legacy xfail (MAVSDK `instance_id`) | LOW | legacy backend | `test_*` xfail | Pre-existing | Retire the MAVSDK path or fix it | — |

## 2. Open decisions waiting on the user (from runbook rev 5 §19 and earlier phases)
- **E-D1 to E-D5:** the Step E recovery-supervisor decisions, including what happens after a mission crash. Exact wording is in `phase_reports/phase_2F/RUNBOOK_2F_1C_LIVE_2UAV.md` §19.
- **D-B3:** whether an emergency may interrupt a descent.
- **Manual LAND:** options a/b/c.
- **Exit 4:** the cleanup policy.
- **Thresholds:** 5 s freshness, 120 s stall, 900 s emergency wait.
- **B1:** the overlay policy.
- **B5:** the workspace parm.
- **R_COMM:** 50 m or 100 m.
- **Hardware:** the Spot T4 worker against a higher-clock SKU.
- **DART:** drop it, or approve "2E-DART".

## 3. Roadmap

Each item lists its acceptance criteria and the evidence it must produce. The 2F items require approval step by step, as before. Order follows the dependencies.

| # | Milestone | Tasks | Acceptance criteria (measurable) | Evidence |
|---|---|---|---|---|
| 0 | **Immediate** | Commit or archive the uncommitted work with authorisation. Answer E-D1..E-D5. Independent review of runbook rev 5. Ask the organisers about R_COMM, bandwidth and the 29 Oct document | Clean `git status` on a named branch, or a checksummed archive. §19 answered in writing. Review notes filed | Commit hash; review document |
| 1 | **First live 2-UAV run (2F-1c)** | Fly the short hop per rev 5 on the worker | Both vehicles armed on their own sysid; 0 foreign commands; layers held within the budget (measured altitude-hold error ≤ about 1 m); both landed on their own pads and disarmed; exit 0; liveness FINISHED-confirmed | Per-vehicle CSVs, tlogs, `safety_timeline`, summary |
| 2 | **Phase 2E close-out** | Score S3b; fly S3c to landing; write the 2E report | Score file exists; landing ≤ 1 m from spawn | `S3b/08_score.txt`, S3c logs |
| 3 | **First single-UAV search mission** | Implement 1–2 search strategies against the true camera FOV in a kinematic harness, then fly the better one live with ArUco only, over the forest, for at least 600 sim-s | Harness: markers found per seed over ≥ 20 seeds. Live: every marker present in the footprint is detected; localisation error ≤ 3 m (proposed target); no geofence or speed violations | Harness CSVs; live score via `score_s3.py`-style scorer (post-run only) |
| 4 | **Search strategy comparison** | Run the same seeds and metrics for each candidate at R_COMM 50 m and 100 m, with 1, 2 and 4 UAVs (kinematic) | Table of markers found, time-to-find, coverage over time, revisit latency, energy and reports within 10 s, with confidence intervals | Comparison report |
| 5 | **AI-01 integration** | Detector interface; ONNX or sidecar; per-frame object sightings → `TargetRegistry`; marker–object association rule | Offline: replaying recorded frames reproduces AI-01 val metrics within tolerance. Live: inference keeps up with the frame rate without delaying the 0.5 s safety tick (measured) | Replay test; live timing log |
| 6 | **GCS evidence delivery** | Separate GCS process; real UDP link; acknowledgements; R_COMM from the evaluation file; bandwidth sensitivity | ≥ 95% of reports received with evidence within 10 s sim at the assumed bandwidth; behaviour documented at 25 kB/s | Receiver logs with hashes |
| 7 | **First multi-UAV detection mission (2F-1d)** | 2 UAVs, camera on, shared registry, relay, one communication interruption, one vehicle failure | Both vehicles land; no duplicate target reports; reports from the failed vehicle are stored and later delivered or explicitly marked lost | Stage 1 acceptance in the 2F plan |
| 8 | **4-UAV partitioned search (2F-2)** | Partitioning, reassignment, multi-hop relay | Airborne RTF ≥ 0.20; coverage target met; reassignment within X s of an injected failure (X to be agreed) | Stage 2 acceptance |
| 9 | **Communication-failure recovery** | Partitions, store-and-carry, relay replacement on the live path | Report backlog delivered after reconnection; no lost reports without a record | Fault-injection logs |
| 10 | **Full mission validation** | 30+ min simulated on the official scenario with random layouts and several seeds | All 10 markers, including the one at t = 1800 s, found and reported. All vehicles recovered. No fair-play violations (audit that ground truth was never read) | Run logs packed by `uavsim down`; post-run scorer |
| 11 | **Submission preparation** | Containerise our stack; reproducible launch; final docs | Fresh-VM reproduction from the documentation; checksums | Submission package |
