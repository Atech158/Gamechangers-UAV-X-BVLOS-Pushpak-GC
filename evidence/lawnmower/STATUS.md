# PUSHPAK lawnmower fallback — STATUS (times IST)

## METRICS FROM REAL WEBOTS LOGS (computed 21:25 IST by `run_metrics.py`; coverage = mission FrameCoverage from logged accepted camera frames/footprints, 2 m cells; POIs/reports = logged reporting pipeline; no ground truth used)

### A. P1.10-10UAV-STAGEB-16B @ db50b8965964f2d4b8029561d13861afda9f58a7 (dev/p1.10-1km, repair16) — judged PASS, 1 Dec 10:29–10:47 IST
- Logs: Main `~/grokbot_runs/submission/lawnmower/evidence/P1.10-10UAV-STAGEB-16B/` (copied from Spot `~/grokbot_runs/evidence/p1_10_stageb/P1.10-10UAV-STAGEB-16B/`); judge `~/grokbot_runs/pipeline/P1.10_STAGEB16B_JUDGE.md`; metrics `~/grokbot_runs/submission/lawnmower/metrics_STAGEB-16B.json`
- Termination SEARCH_COMPLETE, exit 0. Wall 618.1 s, sim 1165.1 s, RTF 1.885, 0 stalls.
- **Camera coverage: 100% of the configured search extent (3300/3300 cells = 13,200 m², strip [-560,-340]x[-30,30]) = 1.32% of the 1 km² operational area.** 9,412 accepted frames, 116,565 frames in.
- **POIs / detections: 0 camera detections, 0 reports, completed_pois 0/0** (no POIs inside the strip; detector produced nothing).
- Safety: COMPLIANT, 0 violations, min sep 22.24 m, max alt 39.71 m, max speed 4.88 m/s, 0 geofence, 0 battery RTH, 0 failsafes, min battery 20.9% (UAV5). 10/10 LANDED_DISARMED on assigned pads (0.013–0.096 m error), no land-in-place.
- **Connectivity:** link up 100.0% for all 10 UAVs (telemetry samples with heartbeat age ≤5 s after first heartbeat; max HB age 0.60–0.62 s; companion HB max wall gap 0.31–0.45 s, sim gap 1.83–2.68 s). Link-lost events 0, failsafe events 0. Relays UAV8/UAV9 RELAY→ON_STATION 10:40:02. Planned-path relay connectivity (orchestrator estimate, mission_console 10:39:29): UAV0 28%, UAV1 45%, UAV2 50%, UAV3 26%, UAV4 12%, UAV5/6/7 0% (without relays 0% for all). Packets generated/delivered 0/0 (no detections → no packets), relay reallocations 0, comms downtime 0 s. rf_communications.csv empty (header only).

### B. UAVSIM-AI-06 @ 4c00f9d66a636daa9613192a55082c83833fbb3b (dev/ai-strategy, strategy.name=lawnmower, M001 detector, official forest overlay) — 2 Dec 01:53–02:23 IST
- Logs: Main `~/grokbot_runs/submission/lawnmower/evidence/UAVSIM-AI-06/` (from Spot `~/grokbot_runs/evidence/uavsim/UAVSIM-AI-06/`), mission dir `run_007_20261202_015349_IST/`; metrics `metrics_AI-06.json`; official bag pushpak_20261201T201551Z.tar.gz sha256 cce176b8…
- Termination SEARCH_BUDGET_EXHAUSTED. Wall 1781.0 s, sim 2065.9 s, RTF 1.16, 0 stalls.
- **Camera coverage: 23.82% of 1 km² (59,558/250,000 cells)**, 9,251 accepted frames.
- **Detections/POIs: 58 verified object reports delivered to GCS, all 58 LATE (>10 s; mean 407.9 s, max 761.1 s); completed_pois 0/0 (no POI list in config).**
- Safety COMPLIANT, 0 violations, min sep 30.75 m, max alt 39.74 m, max speed 4.85 m/s; 1 battery RTH at 20% (UAV4, during recovery), no zero-charge; 10/10 LANDED_DISARMED (some on spare/intermediate pads); 10 recovery ESCALATION log lines (UAV2 landing confirmation), recovery confirmed.
- Connectivity: link up 100.0% all 10 UAVs (max HB age ≤1.003 s; companion HB max wall gap ≤1.34 s); 0 link-lost, 0 failsafes; packets 0/0; 0 relay on-station lines (all 10 surveyors).

## Milestones
- 21:20 started. 21:25 evidence copied from Spot (read-only rsync, ~90 MB) to Main; metrics computed.
- 21:27 Base chosen per owner: **db50b89 (STAGEB-16B PASS)**. Worktree `~/uavx-wt-lawnmower-final`, branch `release/lawnmower-final` created at db50b8965964f2d4b8029561d13861afda9f58a7. Flown config `config/p1_10_ten_uav_1km.yaml` sha256 6675d91d… (matches STAGEB-16B flight_pins.json).
- 21:28 Gap check at db50b89: camera pipeline ON (FrameCoverage + ArUco, 116,565 frames in STAGEB-16B), relay comms ON (2 relays, UAV8/9 ON_STATION), GCS reporting ON. **Five-class AI detector (SidecarObjectDetector) and M001 Demo1Evidence code are present but DISABLED in the Stage B config** (object_detection_enabled=false, no model path). → Codex (PID 1349175, log `codex_lmf1.err`) adding new `config/lawnmower_final_10uav.yaml` = flown config + detector keys only (M001 best.pt sha c847a45d…), tests `test_lawnmower_final_config.py` (2 passed so far), regression suite running.
- 21:31 Image **pushpak:lawnmower-final-db50b89** built on Main (FROM cached pushpak/uavx-runtime:wip; app layer only): ID sha256:6d44eae46b54…, 23.16 GB virtual (shares base layers), label revision db50b89…, /opt/pushpak/REVISION, /opt/pushpak/pip-freeze.txt (ultralytics 8.4.212, torch 2.5.1+cpu, pymavlink 2.4.49), M001 best.pt sha c847a45d… verified. Config loads with db50b89 `load_mission_config` (LOAD_OK).
  - NOTE: the image's competition entrypoint (`parameters.py` from dev/docker-submission 0fbc523) overrides search_sweep.extent to the official forest [-500,500]² (flown Stage B extent was the strip [-560,-340]x[-30,30]), comm_range 20→100 m, endurance_sim_s 0→1200. **db50b89 has never flown the full-forest extent** → a Webots validation is needed before claiming runtime behaviour in the image's default mode.
- Recipes: `docker/build_lawnmower.sh`, `docker/Dockerfile.lawnmower`, `docker/build_lchain.sh` (lchain: recipe only, NOT built).
- 21:33 Codex finished. Sandbox run: new config tests 2 passed; regression 195 passed / 1 skipped / 3 failed (the sandbox denied sockets). The same 3 tests plus the config tests rerun outside the sandbox: 5 passed. Sidecar init with the real checkpoint passed (Codex). I committed locally **fe0d75d8809479be664c7d21926bf9816cab6f2d** on release/lawnmower-final (Codex could not write git metadata). Not pushed.
- 21:35 **pushpak:lawnmower-final** (= :lawnmower-final-fe0d75d) built and verified:
  - ID sha256:b07ce1004a4919e6ab5f5e1da34e9151394e0ba4b2465ad4699e74ce351af7fb, 23.16 GB virtual, label revision fe0d75d…
  - config/lawnmower_final_10uav.yaml sha 20ede7ce…; the container-generated config loads with object_detection_enabled=True, the M001 sha pinned and camera_pipeline=True.
  - `--check` gives CHECK_OK. M001 loads with 5 classes. Config tests pass in the image.
  - Rollback: pushpak:lawnmower-final-db50b89 (6d44eae46b54).
- 21:36 Source archives with SHA256SUMS: source_lawnmower-final_fe0d75d.tar.gz (359b6989…) and source_stageb16b_db50b89.tar.gz (6a91fbb3…). Also written: image_pip_freeze.txt, image_REVISION.txt, image_inspect.json, REPRODUCE.md.
- 21:36 Replay done: replay/STAGEB-16B.html + replay/STAGEB-16B.mp4 (309 frames, 10x, recorded telemetry). The AI-06 replay HTML is done and its MP4 is rendering.

## OPEN / NOT DONE
- **The detector-enabled release config (fe0d75d) has NOT been flown.** A Webots validation on Spot is needed: 10 UAVs on the Stage B strip with detection on, about 11 min wall at RTF 1.9 (needs the STAGEB_CFG guard in flight_nf_p110_stageb.sh relaxed). A full-forest run, as in the image's competition mode, is also unvalidated for db50b89. Expect more battery stress: the Stage B strip already ended at 20.9% min.
- STAGEB-16B logs no detections: the strip contains no targets, so its POI count is 0. Real detections on this code line exist only in the AI line (AI-06: 58 reports, all LATE).
- No `docker save` tarball: Main has 9 GB free and the image is 23 GB virtual.
- pushpak:lchain-final: recipe only (docker/build_lchain.sh), not built.

## 21:42 IST update — image default area + validation staging
- **Full-forest override (what it meant):** the container entrypoint (`parameters.py`) forced `search_sweep.extent=[-500,500,-500,500]`, i.e. a 1 km² forest sweep with 10 UAVs. db50b89/fe0d75d has only flown the strip [-560,-340]x[-30,30] (13,200 m², run STAGEB-16B). Long full-area legs with 20-min batteries, relays and fan-in recovery are therefore **unvalidated** on this code line (the Stage B strip run already ended at 20.9% minimum battery). The AI line did fly the forest (AI-06: 23.8% coverage, search budget exhausted, 58 late reports), but that is different code.
- **Fix made:** `docker/parameters_lawnmower.py` makes the forest extent opt-in (`-e PUSHPAK_SEARCH_EXTENT=forest`). The default now keeps the validated strip. Official params (R_SAFE, T_MAX_BATTERY, R_COMM) are still applied. endurance_sim_s 0→1200 is equivalent (0 = use battery uav_max_flight_time_s = 1200). gcs.comm_range_m 20→100 follows the official R_COMM and has not been validated separately.
- **Image rebuilt:** `pushpak:lawnmower-final` (= `:lawnmower-final-fe0d75d`) is now ID `sha256:0ccce6dde40b3f89eb34297b8404093dd15cd08e877839081352647a094e5e4e`. Rollback: `pushpak:lawnmower-final-fe0d75d-forestdefault-rollback` (b07ce1004a49, forest default) and `:lawnmower-final-db50b89` (6d44eae46b54). Verified: default extent [-560,-340,-30,30], forest opt-in gives [-500,500,-500,500], `--check` CHECK_OK.
- **Caveat:** in the container the Webots world is the official forest scene, whereas STAGEB-16B flew a blank 1 km floor. The strip in that world is not validated either.
- **Spot staging (new paths only):** `~/webots-v1/p12/mission-lawnmower-final` @ fe0d75d (clean clone from bundle sha e8288b8c…); `~/grokbot_runs/pipeline/{env_lawnmower_final.sh,flight_nf_lawnmower_final.sh}` (only changes vs the original: env, lock holder name grokbot-lawnmower, tmux session name, CFG check also accepts config/lawnmower_final_10uav.yaml); wrapper `~/uavx-dataset-generator/.venv-yolo/bin/python` → exec Spot's `venv-demo` python (ultralytics 8.4.212), so the config's detector path resolves without config changes. Copies in `docker/` here.
- Waiting for `~/grokbot_runs/pipeline/SPOT_FREE_FOR_LAWNMOWER` (RUN23 still on Spot, 14 arducopter running at 21:37).

## 22:02 IST — LAWNMOWER-FINAL-01 flying
- 21:45 first launch: gate STOP (the shared Spot controllers repo `~/webots-v1/repo` moved to ce43b1c for the L-chain pack; the pinned NF_RC1 is 2e59941). Not touched. Made a clean clone `~/webots-v1/p12/controllers-lawnmower-2e59941` @2e59941 and pointed `env_lawnmower_final.sh` at it (W=...). Stale lock archived to flag_archive/MISSION_NEEDS_SPOT.lawnmower_gate_stop.*. Evidence of that attempt: `evidence/lawnmower_final/LAWNMOWER-FINAL-00_gate_stop`.
- 21:49:56 second launch. At 21:52:48 the wrapper was killed during pre-mission frame checks by my own abort (owner abort order, later reversed). Trap tore the sim down (AP=0 WB=0); no mission, nothing armed or airborne. Evidence: `LAWNMOWER-FINAL-01_aborted_2152_wrapper_killed_pre_mission`.
- 21:53:23 relaunch of LAWNMOWER-FINAL-01; gate OK (engine 8d78791, world sha c4e0be05… same as STAGEB-16B); MISSION_STARTED 22:00:15 IST. Detector via M001 (`--m001-weights`, wrapper python → venv-demo ultralytics 8.4.212).
- RUN24 watcher (`run24_when_free.sh`, pid 1364894) killed at 21:54 per orchestrator; logged in mon_run24.log and SIM_QUEUE. LAWNMOWER_VALIDATION_DONE not yet written.

## 22:13 IST — LAWNMOWER-FINAL-01 ended (owner paused 22:06; not judged, no replay/packaging)
Flight ran to its own end: MISSION_EXIT=0 at 22:11 IST, search complete 8/8 (1.0), serialized own-pad fan-in, 10/10 LANDED_DISARMED. Wall 650 s, sim 1152 s, RTF 1.77. Coverage 100% of strip (1.32% of 1 km²), min sep 22.29 m, max alt 39.71 m, 0 violations, link up 100% all UAVs. Camera detections 0 (blank world, no targets). Teardown verified AP=0 WB=0 ports 0 lock archived symlink fid_a3182b8. Metrics: metrics_LAWNMOWER-FINAL-01_partial.json; evidence evidence/lawnmower_final/LAWNMOWER-FINAL-01.
