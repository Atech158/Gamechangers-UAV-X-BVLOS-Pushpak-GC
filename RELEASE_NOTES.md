# RELEASE NOTES - RC1 (Docker-validated fallback, lightsim)

Tested source: commit `299c928` on `dev/docker-rc` (techfest) = base candidate `ckpt-asee-compliant-10773fc` + Docker files. Image tested: `sha256:703e432589597ce7a50d74a24ed5b3da2d559d112f3669c4f4d0d27bfb5b590a` (Main, amd64, Python 3.12-slim base). Frozen tags on techfest: `rc1-docker-742f267` (docs-only head over the tested code), `rc1b-docker-*` (release tree, see below).

## What this release is
The post-submission ASEE L-chain controller (`src/uavx/flight/chain_executor.py`, `asee_lchain.py`, `apron_supervisor.py`, `pad_reservations.py`, `pad_layout.py`) run by the lightweight simulator (`tools/lightweight_sim`) inside a small Docker image, with an independent acceptance checker (`tools/verify_run.py`).

## Status of the mandated items (plain)
| Item | Status |
|---|---|
| Clean clone -> docker build -> docker run default mission + verification | VERIFIED on Main (see DOCKER_VALIDATION in the evidence archive) |
| Mission result | 35.20 % coverage, 7/14 UAVs, 0 overruns, min sep 24.83 m, min battery 45.1 %, ACCEPTANCE PASS |
| Coverage target 85 % min / 95 % goal | NOT MET |
| Disturbance integration into live controller and panel | PLANNED (not integrated) |
| Full Webots/ArduPilot SITL physics in Docker | BLOCKED (custom Webots binary, patched ArduCopter not reproducible from git) |
| YOLO / detector validation | NOT EVALUATED (synthetic camera) |
| Another machine / architecture | UNKNOWN (only Main amd64) |

## What changed vs the submitted revision 508c182
Added: Dockerfile, .dockerignore, DOCKER.md, requirements-docker.txt, docker/entrypoint.sh, docker/panel.py, config/eval_params_default.yaml (copy of the organiser params file: R_SAFE 20, R_COMM 100, T_MAX_BATTERY 20 min), tools/lightweight_sim, tools/verify_run.py, tools/analyze_safety.py, the ASEE controller modules and their tests. Modified: chain_executor.py, swarm_orchestrator.py, config.py, flight_recorder.py, config/l_chain_14uav.yaml (detector paths made relative), some tests. Nothing from the submission (evidence, videos, weights `models/m001/best.pt`, SUBMISSION_README.md, docker/build_lchain.sh) was removed; `docker/build_lchain.sh` is a legacy host-specific recipe superseded by the root Dockerfile.

## Safety
No safety gate was disabled. Per-aircraft battery deadlines are enforced in flight (0 overruns). Separation >= 20 m was observed independently (24.83 m minimum); `verify_run.py` fails the run on any overrun, geofence violation, safety stop, separation < 20 m, battery < 25 %, altitude > 40 m, or a UAV not on its own pad.

## Scan (release tree)
Secrets regex scan (private keys, GitHub/AWS/Google/Slack tokens, high-entropy key=value): only a test fixture string in `tests/test_workspace_intelligence_mcp.py` (intentional fake). No `.env`, key or credential files. Large files: pre-existing evidence logs/tlogs in `phase_reports/` (inherited from the submission, unchanged). Machine-specific paths remain in historical evidence, some configs/scripts/tests (not on the Docker path).

## Known issues
- Run-to-run coverage variation: identical code gave 35.17 %, 35.18 %, 35.20 % and 35.64 % in fresh Docker containers and 35.64 % in the development harness; cause UNKNOWN. The headline figure for this release is the validated run (35.20 %); the best observed is 35.64 %.
- `docker run` as root writes root-owned files to `/out` (use `--user`).
- Build requires reachable PyPI; during validation PyPI was unreachable from Main for a period and the final tested image was built from a pinned local wheel directory using the optional `PIP_*` build args (same pins). Default-PyPI builds passed earlier on f13741d (see evidence).
