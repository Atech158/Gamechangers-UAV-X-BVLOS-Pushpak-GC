## Run it (Docker, FULL PHYSICS: Webots + ArduPilot SITL) — default

```bash
git clone https://github.com/Atech158/Gamechangers-UAV-X-BVLOS-Pushpak-GC.git
cd Gamechangers-UAV-X-BVLOS-Pushpak-GC
docker build -t pushpak-uavx:latest .
docker run --rm -it pushpak-uavx:latest
```

The default container command starts, in order: Xvfb (headless display), Webots (official forest
world, software OpenGL via Mesa, CPU only - no GPU needed), the organiser `uavsim` stack with the
PUSHPAK Webots adapter, one ArduPilot SITL (ArduCopter) per UAV, GPS/accelerometer readiness
calibration, and then the autonomous PUSHPAK mission controller (ASEE L-chain, YOLO perception,
communication model, battery management, ordered recharge/redeployment, own-pad recovery).
Add `-v "$PWD/out:/output"` to keep the logs and the run summary (`/output/fullphys_summary.json`).

* If Webots, uavsim or SITL fails, the container prints `FULL_PHYSICS_FAILED <reason>`, keeps all
  logs in `/output`, and exits non-zero. It **never** falls back to the lightweight simulator.
* Lightweight (kinematic) simulator, for development only, must be selected explicitly:
  `docker run --rm -e PUSHPAK_SIM=lightsim pushpak-uavx:latest`.
* Other modes: `--check` (dependency/binary check), `--smoke` (one-UAV takeoff/hover/land),
  `--help`. Overrides: `--params-file`, `--fleet-size N` (1..14, default 8), `--endurance-s`,
  `--comm-range-m`, `--r-safe`, `--disturbance-file`.

### Build requirements and provenance
* x86-64 Linux host with Docker BuildKit, ~50 GB free disk, network access to Docker Hub and
  github.com. Apple-silicon Macs run the amd64 image under emulation (very slow; not validated).
* Base image: the organiser image `theamanansari/meity-uav-challenge`, pinned by digest.
* Binary simulator components not stored in git (custom Webots build and its runtime libraries,
  patched ArduCopter SITL binary, Webots adapter and scene assets, organiser `uavsim` package,
  M001 YOLO weights, pinned Python 3.10 wheels) are downloaded from this repository's GitHub
  release `fullphys-runtime-v1` and verified against `docker/fullphys/release_assets.sha256`
  before use; the build also re-checks the Webots, ArduCopter and model SHA-256 values.

### Measured results (report only what was measured)
| Run | Simulator | Fleet | Coverage | Safety / recovery | Status |
|---|---|---|---|---|---|
| Full-physics container mission #1 | Webots + ArduPilot SITL | 8 | NOT YET MEASURED | NOT YET MEASURED | PENDING |
| Full-physics container mission #2 | Webots + ArduPilot SITL | 8 | NOT YET MEASURED | NOT YET MEASURED | PENDING |
| RC3 (previous release, lightsim) | lightweight sim | 8 | 44.66-45.10 % | ACCEPTANCE PASS | historical, lightsim only |

Lightweight-simulator numbers are not full-physics numbers. Previous releases stay in history:
RC3 `ffcdbfe` (lightsim fallback), RC2 `b0fa49e`, RC1 `e5ee3b8`; the original Stage 2 submission
`508c182` (tags `stage2-submission`, `original-stage2-submission`) is unchanged.
