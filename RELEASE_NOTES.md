# RELEASE NOTES - RC3 (Docker-validated replacement release, lightsim; RC1 is the fallback; alternative to RC2)

Tested source: commit `2145786` on `dev/docker-rc3` (techfest) = base candidate `ckpt-asee-compliant-07272e4` merged (normal merge commit) into `dev/docker-rc2` (RC2 Docker branch, `ee55854`, itself RC1 Docker files + `ckpt-asee-compliant-f9b0712`). Image tested: `sha256:29fac01bca713d7276f0453cd06f4e9b9158b199413f0fd1b7da9d06aba6a706` (Main, amd64, python:3.12-slim base). Frozen tag on techfest: `rc3-docker-*` (docs-only head over the tested code).

## What changed vs RC1
Mission code only (from `f874d63`, `f9b0712` and `07272e4`; the intermediate asee58-asee60 experiments were reverted and are not included): `src/uavx/flight/chain_executor.py` - the recovery deadline predictor uses the measured 33 s apron landing slot (instead of an inflated 44.55 s), keeps the 1.35x inflation on the return transit, and checks slack at predicted touchdown against the unchanged 25 % reserve + 60 s + 1.35x rule; ASEE fleet size 8 (was 7); the deadline decision lead is 10 s instead of 33 s (the gate is re-evaluated every tick), which uses part of the touchdown margin to extend the sweep. `src/uavx/tests/test_asee_lchain.py` updated (fixtures pin the fleet size). Plus documentation (README, RELEASE_NOTES, DOCKER.md). No safety gate, separation radius, geofence, reserve or deadline formula was weakened.

## Status of the mandated items (plain)
| Item | Status |
|---|---|
| Clean clone -> `docker build --no-cache` -> documented `docker run --rm -it` + verification | VERIFIED on Main with the pinned wheels from a local wheel directory (`--no-cache`, 28 s); default-PyPI build of this commit failed for network reasons (PyPI timeouts from the validation VM; the identical Dockerfile and pins built from default PyPI for RC2 earlier the same day) |
| Mission result | 44.66 % coverage (validated run), 8/14 UAVs, 2 sorties, 0 overruns, min sep 24.84 m, min battery 42.6 %, ACCEPTANCE PASS |
| Offline run (`--network none`) | VERIFIED, 44.68 %, ACCEPTANCE PASS |
| Tests / smoke in image | VERIFIED, 115 passed / 4 passed |
| Dependency reproducibility on a second machine | VERIFIED for the Python dependency set (fresh clone, Python 3.12, pinned requirements from public PyPI on a separate Linux host: identical resolved versions, 115 tests passed, mission ACCEPTANCE PASS 44.83 %); Docker on a second machine UNKNOWN |
| Coverage target 85 % min / 95 % goal | NOT MET |
| Disturbance integration into live controller and panel | PLANNED (not integrated; `panel` is an idle standalone console) |
| Full Webots/ArduPilot SITL physics in Docker | BLOCKED (custom Webots binary, patched ArduCopter not reproducible from git) |
| YOLO / detector validation | NOT EVALUATED (synthetic camera) |

## Safety
No safety gate was disabled. Per-aircraft battery deadlines are enforced in flight (0 overruns, minimum margin 71.5 s by the independent checker, 68 s by the production formula). Separation >= 20 m was observed independently (24.84 m minimum); `verify_run.py` fails the run on any overrun, geofence violation, safety stop, separation < 20 m, battery < 25 %, altitude > 40 m, or a UAV not on its own pad.

## Known issues
- Termination reason is `deadline_recovery_start`, not `COMPLETED` as in RC1 (same as RC2): the mission ends when the battery-deadline gate recalls sortie 2 and the sortie limit refuses a third sortie; all aircraft land on their own pads and the checker passes. The sweep frontier is not finished.
- Run-to-run coverage variation (44.66-45.10 % observed in Docker, 45.06 % in the development harness; cause UNKNOWN).
- `docker run` as root writes root-owned files to `/out` (use `--user`).
- PyPI was intermittently unreachable from the validation VM; the default-PyPI build failed during this validation for network reasons.
