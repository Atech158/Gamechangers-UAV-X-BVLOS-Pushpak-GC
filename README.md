# PUSHPAK UAV-X BVLOS — RC2 (post-submission, Docker-validated replacement release; RC1 kept as fallback)

> **Status in one paragraph (measured results only).** This is the second Docker-validated release of the PUSHPAK ASEE L-chain controller, run in the **lightweight simulator** (offline, mock ArduPilot backend, synthetic camera - *not* physics, *not* YOLO validation). Base candidate: protected tag `ckpt-asee-compliant-f9b0712` (energy-rule recovery predictor + fleet size 8), best lightsim coverage in the development harness **40.46 %**. Independently measured in fresh containers from a clean clone (tested commit `4871f62`): **40.07-40.46 %** over 3 runs (validated run with saved outputs: **40.13 %**), **8 of 14 UAVs** launched, two sorties, 0 per-aircraft battery-deadline overruns, all UAVs back on their own pads, minimum airborne separation 24.86 m (R_SAFE = 20 m), minimum battery 44.5 %, 0 geofence violations, 0 safety stops, `verify_run.py` ACCEPTANCE PASS, 115 unit tests passed in the image. **This does NOT reach the 85-95 % coverage target.** Disturbance integration into the live controller/panel is **PLANNED, not integrated**. Full Webots/ArduPilot SITL physics in Docker is **BLOCKED** (custom Webots binary and patched ArduCopter are not reproducible from a git clone). The previous release (RC1, 35.20 % validated, commit `e5ee3b8` of this repository) remains in history as the fallback. The original Stage 2 submission (revision `508c182`, tags `stage2-submission` / `original-stage2-submission`, branch `archive/original-submission-569cf84`) is unchanged and remains in this repository's history; its numbers in [SUBMISSION_README.md](SUBMISSION_README.md) are historical and are not the numbers of this release.

## Run it (Docker, lightsim)
```sh
git clone https://github.com/Atech158/Gamechangers-UAV-X-BVLOS-Pushpak-GC.git
cd Gamechangers-UAV-X-BVLOS-Pushpak-GC
docker build -t pushpak-uavx:latest .
docker run --rm -it pushpak-uavx:latest
```
The default command runs the 14-UAV ASEE L-chain lightsim mission (about 40-50 s wall on the validation VM), then `tools/verify_run.py`, and exits 0 only if the verification passes. Outputs go to `/out` inside the container (mount `-v "$PWD/out:/out"` to keep them). Other commands: `smoke`, `tests`, `panel`, `shell` - see [DOCKER.md](DOCKER.md) and [RELEASE_NOTES.md](RELEASE_NOTES.md). The build needs network access to PyPI (pinned `requirements-docker.txt`; optional mirror build args are documented).

## Measured results of this release (lightsim, 14-UAV config, 1 km x 1 km, 2 m cells)
| Item | Value | Source |
|---|---|---|
| Coverage, best lightsim run of base candidate | 40.46 % | development harness run, REPORTED |
| Coverage in fresh Docker container, clean clone | 40.13 % in the validated run (100,337 / 250,000 cells); other fresh-container runs of the same image: 40.46 % (documented `docker run --rm -it` command), 40.07 % (`--network none`) | VERIFIED, see RELEASE_NOTES.md |
| UAVs launched | 8 of 14 | VERIFIED |
| Sorties / simulated time / termination | 2 / 1828 s / `deadline_recovery_start` (battery-deadline gate started the final ordered recovery of sortie 2; third sortie refused by the sortie limit; all UAVs landed) | VERIFIED |
| Battery-deadline overruns | 0 | VERIFIED (production formula and independent check) |
| Minimum airborne separation | 24.86 m (R_SAFE 20 m) | VERIFIED (independent telemetry check) |
| Minimum battery | 44.5 % (reserve floor 25 %) | VERIFIED |
| Geofence violations / safety stops | 0 / 0 (closest approach to fence 26 m) | VERIFIED (independent telemetry check) |
| All UAVs on own pad at end | yes | VERIFIED |
| Unit tests in image | 115 passed (subset, see DOCKER.md) | VERIFIED |
| Instant recharge | organiser-confirmed rule, enabled with `--instant-recharge` | - |

## Limitations (read before citing any number)
- Lightsim only: mock ArduPilot backend, synthetic camera (`SYNTHETIC - not YOLO validation`), virtual clock. No Webots/ArduPilot physics evidence exists for this revision.
- Coverage of about 40 % is far below the 85 % minimum and 95 % target; only 8 of 14 UAVs launch under the strict per-aircraft battery-deadline rule (9 UAVs overran the deadline in development and are not shipped; 10 UAVs stayed safe but reached only 13.3 %).
- Disturbance handling (UAV failure, comms outage, packet loss, emergency tasks) is **not integrated** into this controller; the `panel` command starts a standalone **idle** console that cannot inject disturbances into a mission.
- Run-to-run coverage varies (observed 40.07-40.46 % for identical code; cause not investigated). Only the Python dependency set in `requirements-docker.txt` is pinned; transitive packages and the base image tag are not locked.
- Some historical configs, scripts, tests and evidence files still contain developer-machine paths (e.g. `/home/azureuser/...`); they are not used by the Docker lightsim path.

---

# Legacy development notes (UAV-X-BVLOS-TECHFEST, DEMO1 slice; not part of the RC1/RC2 Docker path)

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
