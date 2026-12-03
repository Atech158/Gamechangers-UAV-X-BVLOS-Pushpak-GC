# RELEASE NOTES - RC2 (Docker-validated replacement release, lightsim; RC1 is the fallback)

Tested source: commit `4871f62` on `dev/docker-rc2` (techfest) = base candidate `ckpt-asee-compliant-f9b0712` merged (normal merge commit) into the RC1 Docker branch `dev/docker-rc` (`afcad59`). Image tested: `sha256:f764231628314e30f89eaa7d65d7b0436b26c93552a2aa169d78173001b86f31` (Main, amd64, python:3.12-slim base). Frozen tag on techfest: `rc2-docker-*` (docs-only head over the tested code).

## What changed vs RC1
Mission code only (from `f874d63` and `f9b0712`): `src/uavx/flight/chain_executor.py` - the recovery deadline predictor uses the measured 33 s apron landing slot (instead of an inflated 44.55 s), keeps the 1.35x inflation on the return transit, and checks slack at predicted touchdown against the unchanged 25 % reserve + 60 s + 1.35x rule; ASEE fleet size 8 (was 7). `src/uavx/tests/test_asee_lchain.py` updated (fixtures pin the fleet size). Plus documentation (README, RELEASE_NOTES, DOCKER.md). No safety gate, separation radius, geofence, reserve or deadline formula was weakened.

## Status of the mandated items (plain)
| Item | Status |
|---|---|
| Clean clone -> `docker build --no-cache` -> documented `docker run --rm -it` + verification | VERIFIED on Main (default PyPI build exit 0, 184 s incl. ~80 s of PyPI retries; tested image built with the same pins from a local wheel directory, 30 s) |
| Mission result | 40.13 % coverage (validated run), 8/14 UAVs, 2 sorties, 0 overruns, min sep 24.86 m, min battery 44.5 %, ACCEPTANCE PASS |
| Offline run (`--network none`) | VERIFIED, 40.07 %, ACCEPTANCE PASS |
| Tests / smoke in image | VERIFIED, 115 passed / 4 passed |
| Dependency reproducibility on a second machine | VERIFIED for the Python dependency set (fresh clone, Python 3.12, pinned requirements from public PyPI on a separate Linux host: identical resolved versions, 115 tests passed, mission ACCEPTANCE PASS 40.19 %); Docker on a second machine UNKNOWN |
| Coverage target 85 % min / 95 % goal | NOT MET |
| Disturbance integration into live controller and panel | PLANNED (not integrated; `panel` is an idle standalone console) |
| Full Webots/ArduPilot SITL physics in Docker | BLOCKED (custom Webots binary, patched ArduCopter not reproducible from git) |
| YOLO / detector validation | NOT EVALUATED (synthetic camera) |

## Safety
No safety gate was disabled. Per-aircraft battery deadlines are enforced in flight (0 overruns, minimum margin 94.5 s by the independent checker). Separation >= 20 m was observed independently (24.86 m minimum); `verify_run.py` fails the run on any overrun, geofence violation, safety stop, separation < 20 m, battery < 25 %, altitude > 40 m, or a UAV not on its own pad.

## Known issues
- Termination reason is `deadline_recovery_start`, not `COMPLETED` as in RC1: the mission ends when the battery-deadline gate recalls sortie 2 and the sortie limit refuses a third sortie; all aircraft land on their own pads and the checker passes. The sweep frontier is not finished.
- Run-to-run coverage variation (40.07-40.46 % observed; cause UNKNOWN).
- `docker run` as root writes root-owned files to `/out` (use `--user`).
- PyPI was intermittently unreachable from the validation VM; the default-PyPI build succeeded after retries.
