# Full-physics packaging

Build from the repository root with the existing runtime image available locally:

```sh
docker build -f docker/fullphys/Dockerfile.fullphys-app -t pushpak/fullphys:local .
```

Run the default Webots/ArduPilot mission with persistent output:

```sh
docker run --rm -v "$PWD/output:/output" pushpak/fullphys:local
```

The default fleet has eight vehicles. Pass `--fleet-size N` (1–14), or set `FLEET_SIZE`, to override it. Mount organiser parameters at `/workspace/test/params.yaml`, or set `PARAMS_FILE` to their mounted path. `--check` runs the runtime checks; `--smoke` runs the one-vehicle smoke test. Logs and `fullphys_summary.json` are written to `/output`.

To explicitly select the lightweight simulator, mount `/out` and set `PUSHPAK_SIM=lightsim`:

```sh
docker run --rm -e PUSHPAK_SIM=lightsim -v "$PWD/out:/out" pushpak/fullphys:local
```

Webots is the default and failures do not trigger a lightweight run.
