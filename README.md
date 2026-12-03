# PUSHPAK UAV-X BVLOS — RC1 (post-submission, Docker-validated fallback release)

> **Status in one paragraph (measured results only).** This is the first Docker-validated *fallback* release of the PUSHPAK ASEE L-chain controller, run in the **lightweight simulator** (offline, mock ArduPilot backend, synthetic camera - *not* physics, *not* YOLO validation). Best lightsim coverage of the base candidate `ckpt-asee-compliant-10773fc`: **35.64 %**; independently measured in fresh containers from clean clones: **35.17-35.64 %** over 5 runs (validated run: **35.20 %**), 7 of 14 UAVs launched, two sorties, 0 battery-deadline overruns, all UAVs back on their own pads, minimum airborne separation 24.83 m (R_SAFE = 20 m), minimum battery 45.1 %, 0 geofence violations, 0 safety stops, `verify_run.py` ACCEPTANCE PASS, 114 unit tests passed in the image. **This does NOT reach the 85-95 % coverage target.** Disturbance integration into the live controller/panel is **PLANNED, not integrated**. Full Webots/ArduPilot SITL physics in Docker is **BLOCKED** (custom Webots binary and patched ArduCopter are not reproducible from a git clone). The original Stage 2 submission (revision `508c182`, tags `stage2-submission` / `original-stage2-submission`, branch `archive/original-submission-569cf84`) is unchanged and remains in this repository's history; its numbers in [SUBMISSION_README.md](SUBMISSION_README.md) are historical and are not the numbers of this release.

## Run it (Docker, lightsim)
```sh
git clone https://github.com/Atech158/Gamechangers-UAV-X-BVLOS-Pushpak-GC.git
cd Gamechangers-UAV-X-BVLOS-Pushpak-GC
docker build -t pushpak-uavx:latest .
docker run --rm -it pushpak-uavx:latest
```
The default command runs the 14-UAV ASEE L-chain lightsim mission (about 30-40 s wall on a laptop-class CPU), then `tools/verify_run.py`, and exits 0 only if the verification passes. Outputs go to `/out` inside the container (mount `-v "$PWD/out:/out"` to keep them). Other commands: `smoke`, `tests`, `panel`, `shell` - see [DOCKER.md](DOCKER.md) and [RELEASE_NOTES.md](RELEASE_NOTES.md). The build needs network access to PyPI (pinned `requirements-docker.txt`; optional mirror build args are documented). 

## Measured results of this release (lightsim, 14-UAV config, 1 km x 1 km, 2 m cells)
| Item | Value | Source |
|---|---|---|
| Coverage, best lightsim run of base candidate | 35.64 % | development harness run, REPORTED |
| Coverage in fresh Docker container, clean clone | 35.20 % in the validated run (87,999 / 250,000 cells); other fresh-container runs of the same code: 35.17 %, 35.18 %, 35.64 % | VERIFIED, see RELEASE_NOTES.md |
| UAVs launched | 7 of 14 | VERIFIED |
| Sorties / simulated time / termination | 2 / 1728 s / COMPLETED | VERIFIED |
| Battery-deadline overruns | 0 | VERIFIED (production formula and independent check) |
| Minimum airborne separation | 24.83 m (R_SAFE 20 m) | VERIFIED (independent telemetry check) |
| Minimum battery | 45.1 % | VERIFIED |
| Geofence violations / safety stops | 0 / 0 | VERIFIED |
| All UAVs on own pad at end | yes | VERIFIED |
| Unit tests in image | 114 passed (subset, see DOCKER.md) | VERIFIED |
| Instant recharge | organiser-confirmed rule, enabled with `--instant-recharge` | - |

## Limitations (read before citing any number)
- Lightsim only: mock ArduPilot backend, synthetic camera (`SYNTHETIC - not YOLO validation`), virtual clock. No Webots/ArduPilot physics evidence exists for this revision.
- Coverage 35.2 % is far below the 85 % minimum and 95 % target; only 7 of 14 UAVs launch under the strict per-aircraft battery-deadline rule.
- Disturbance handling (UAV failure, comms outage, packet loss, emergency tasks) is **not integrated** into this controller; the `panel` command starts a standalone **idle** console that cannot inject disturbances into a mission.
- Run-to-run coverage varies (observed 35.17-35.64 % for identical code; cause not investigated). Only the Python dependency set in `requirements-docker.txt` is pinned; transitive packages and the base image tag are not locked.
- Some historical configs, scripts, tests and evidence files still contain developer-machine paths (e.g. `/home/azureuser/...`); they are not used by the Docker lightsim path.

---

# Legacy development notes (UAV-X-BVLOS-TECHFEST, DEMO1 slice; not part of the RC1 Docker path)

## DEMO1 vertical slice (M001 + ArUco + disturbance console)

One UAV: takeoff -> short search -> real M001 five-class inference and existing ArUco decoding on
real onboard camera frames -> results in a minimal disturbance console -> RTL/land -> evidence.

```
python scripts/run_swarm_mission.py \
    --config config/demo1_1uav_search.yaml --sim-mode sitl \
    --m001-weights models/m001/best.pt \
    --m001-python python \
    --demo-console-port 8765
```

Open `http://127.0.0.1:8765/?token=<contents of logs/.../demo1/console_token>`.

- M001 inference runs in a separate sidecar process (`scripts/object_detector_sidecar.py`); it
  refuses to load unless the weights' sha256 matches the required M001 checksum, and the mission
  runs fine without `--m001-weights` (ArUco keeps working either way).
- Evidence: `<log-dir>/demo1/detections.jsonl`, `aruco.jsonl`, annotated JPEGs, `console_token`,
  `disturbance_events.jsonl`.
- Ten UAVs: `config/demo1_10uav_search.yaml` (conservative, separated assignment; may refuse at
  preflight if the real pad layout cannot keep the configured separation -- expected, not a bug).
