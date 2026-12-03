# Lightweight simulator container

This image runs the offline lightweight simulator. Full Webots/ArduPilot SITL
physics is **PLANNED/BLOCKED**: a git clone does not contain the custom
Webots binary or privately patched ArduCopter needed to reproduce that image.
The lightweight simulator uses a mock ArduPilot backend and a synthetic camera;
it does not validate YOLO, real flight dynamics, or simulator performance.
No GPU or runtime network connection is required.

After cloning the techfest repository, with this branch and its files committed:

```sh
git clone <techfest-repository-url> pushpak-uavx
cd pushpak-uavx
git checkout dev/docker-rc2
docker build -t pushpak-uavx:rc .
mkdir -p out
docker run --rm -v "$PWD/out:/out" pushpak-uavx:rc
```

The image installs its pinned Python dependencies during build, which requires
access to the package index unless its build environment supplies the packages.
For a mirror or a local wheel directory, the Dockerfile accepts the optional build
args `PIP_INDEX_URL`, `PIP_FIND_LINKS`, `PIP_NO_INDEX` and `PIP_TRUSTED_HOST`
(empty = default PyPI), e.g. `--build-arg PIP_FIND_LINKS=http://HOST:8000/
--build-arg PIP_NO_INDEX=1 --build-arg PIP_TRUSTED_HOST=HOST`.
The container runs as root by default so a Docker-created or host-owned bind
mount is writable. To run as your own non-root user, create `out` first and add
`--user "$(id -u):$(id -g)"` to `docker run`.

The default mission uses 14 UAVs, spread pads, `--speedup 20`,
`--max-sim-s 6000`, and the organiser-confirmed `--instant-recharge` option.
The simulator advances virtual time as fast as it can; speedup is recorded,
not enforced. Outputs are in `out/run`, mission output in `out/mission.log`,
and checker output in `out/verify_run.txt`. The entrypoint runs the checker
automatically; to repeat it:

```sh
docker run --rm -v "$PWD/out:/out" pushpak-uavx:rc python3 tools/verify_run.py /out/run
```

An `ACCEPTANCE PASS` is expected, not guaranteed; inspect the logs and exit
status. In validation runs of this branch (base: protected tag
`ckpt-asee-compliant-f9b0712`, tested commit `4871f62`) the lightweight mission
launched 8 of the 14 UAVs, ran two sorties (about 1828 simulated seconds, about
37-51 s wall) and ended with termination reason `deadline_recovery_start`: the
per-aircraft battery-deadline gate started the final ordered recovery of sortie 2
and a third sortie was refused (`sortie_limit`). Search coverage was about 40.1-40.5%
(40.46% in the development harness; it varies by a few tenths of a percent between
runs); 0 deadline overruns, all UAVs on their own pads, minimum separation about
24.9 m, minimum battery 44.5-44.6%. This is far below the 85% target and is not
evidence of full-mission coverage.
The checker evaluates the lightweight artifacts, not full-physics acceptance.
Files written to `out/` by the default (root) container are root-owned.

```sh
docker run --rm pushpak-uavx:rc smoke
docker run --rm pushpak-uavx:rc tests
docker run --rm -it pushpak-uavx:rc shell
```

`smoke` imports the runtime dependencies, loads the evaluation parameters, and
runs `tools/lightweight_sim/tests`. `tests` runs that directory plus
`src/uavx/tests/test_asee_lchain.py` and
`src/uavx/tests/test_p1_9_evaluation_params.py`. In the validated image these
selected tests pass (115 passed). Other tests,
including integration tests requiring simulator or ROS facilities, are not
included. The image includes the checked-in
`phase_reports/staged/measurements/OA-MEAS-BRAKE-03/stop_budget.json` referenced
by the mission configuration; it is evidence for the configured stopping
budget, not a new measurement.

## Idle disturbance panel

The optional panel is a **standalone idle console**, not connected to a mission.
Its state reports `IDLE_NO_MISSION`, with no UAV telemetry. The simulator's
virtual event loop does not support the console's network I/O. Run it with:

```sh
docker run --rm -p 127.0.0.1:8765:8765 -v "$PWD/out:/out" pushpak-uavx:rc panel
```

In another terminal, use the generated token without printing it:

```sh
curl -H "X-Demo-Token: $(cat out/panel/demo1/console_token)" http://127.0.0.1:8765/api/state
```

The token is generated at startup; do not commit or share it. Bind the published
port to localhost as above. The panel cannot inject disturbances into a mission.
The console is off during the default mission.

`MISSION_TIMEOUT_S` sets the mission wall timeout in seconds (default 1800).
`PUSHPAK_EVAL_PARAMS` selects an evaluation YAML file inside the container and
defaults to `/opt/pushpak/app/config/eval_params_default.yaml`; mount any
replacement explicitly. `PANEL_PORT` changes the panel's internal port
(default 8765), and `PANEL_LOG_DIR` changes its token/output directory (default
`/out/panel`). Adjust Docker's port mapping accordingly. The image contains no
preconfigured secrets.
