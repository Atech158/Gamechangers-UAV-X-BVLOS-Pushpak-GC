# PUSHPAK UAV-X BVLOS — Techfest IIT Bombay submission (source snapshot)

Branch `submission/final`, based on `dev/ai-strategy` @ `9fcb36f1f2b0772b32ce754cfec163a5f912c53e`.
Final metrics with evidence classes: [docs/submission/FINAL_METRICS.md](docs/submission/FINAL_METRICS.md).
Reproduction: [REPRODUCE_SUBMISSION.md](REPRODUCE_SUBMISSION.md).

## Honest status
- The 14-UAV L-chain mission code here is the current best chain source. Its strongest full-physics
  (Webots + ArduPilot SITL) evidence is RUN23 at `e478ef5` (2.65 % frame coverage of 1 km², min separation
  30.51 m, 0 collisions, 14/14 back on their pads, terminated `CHAIN_RELAUNCH_FAILED`, safety compliance
  `UNVERIFIED`). `9fcb36f` itself was evaluated only in the lightweight synthetic simulator (2.37 % coverage).
- Strategy-level evaluation in the ASEE research simulator (synthetic perception) reached 95.5 % coverage
  on scenario `GCSEQ:nominal_official:screening:230100`; this is a model result, not a flight result.

## Architecture (src/uavx)
- `swarm_orchestrator` — mission state machine; runs the L-chain executor for the 14-UAV config.
- L-chain executor — serialized safe arming/takeoff from designated pads, L-shaped formation
  (relay chain back to the GCS), sweep advancement, one-at-a-time rotation to own pad for
  instantaneous recharge (organiser rule), fan-in recovery.
- `flight/` — ArduPilot MAVLink async backend and `uavsim_binding` (Webots UAVSim vehicles).
- `safety/` — separation (20 m), geofence, altitude, speed governor (5 m/s), battery monitor
  (RTH 20 %, critical 10 %), failsafe policy and audit; nothing in this snapshot weakens them.
- Comms/DTN — hop-model relay, packet routing, data mule, jamming handling; `disturbance/` —
  disturbance manager and scenario manifest.
- Perception — camera bridge, frame-coverage accounting (2 m cells), detection-to-GCS reporting with
  evidence and 10 s deadline tracking.
- `telemetry/` — mission_metrics.json, per-run flight_summary.json, fleet telemetry CSVs.

## How to run (14-UAV L-chain, SITL)
```sh
python3 -m pip install -r requirements.txt
# UAVSim/Webots world + 14 ArduPilot SITL instances must already be up (see REPRODUCE_SUBMISSION.md)
python3 scripts/run_swarm_mission.py --config config/l_chain_14uav.yaml   # sim_mode SITL, fleet 14
```
Config `config/l_chain_14uav.yaml` sha256 `7b462b23583bebaa650688d38a9086e37f8c7e3fdf120dafa213f82c13faa8db`.

## Docker images (built on the team build host, not published)
| Image | ID / recipe |
|---|---|
| `pushpak:lawnmower-final` (10-UAV lawnmower fallback, rev `fe0d75d`) | `sha256:0ccce6dde40b3f89eb34297b8404093dd15cd08e877839081352647a094e5e4e` |
| `pushpak:lchain-final` (14-UAV L-chain) | recipe `docker/build_lchain.sh <final-sha>`; not built at time of writing |

## Demo video
Replays rendered only from recorded telemetry (nothing synthetic added):
`RUN23_LCHAIN_webots.mp4` (Class C, Webots+SITL) and `LIGHTSIM_run24_9fcb36f.mp4` (Class B, OFFLINE SYNTHETIC),
kept with the submission package (`~/grokbot_runs/submission/final/` on the build host).
