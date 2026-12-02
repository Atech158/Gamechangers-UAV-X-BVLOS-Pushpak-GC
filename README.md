> **Stage 2 submission:** see [SUBMISSION_README.md](SUBMISSION_README.md) (evidence classes, results, videos, weights, adapter, configs) and [REPRODUCE_SUBMISSION.md](REPRODUCE_SUBMISSION.md). Tag `stage2-submission`.

# UAV-X-BVLOS-TECHFEST

## DEMO1 vertical slice (M001 + ArUco + disturbance console)

One UAV: takeoff -> short search -> real M001 five-class inference and existing ArUco decoding on
real onboard camera frames -> results in a minimal disturbance console -> RTL/land -> evidence.

```
~/uavx-env-ai/bin/python scripts/run_swarm_mission.py \
    --config config/demo1_1uav_search.yaml --sim-mode sitl \
    --m001-weights /home/azureuser/uavx-artifacts/models/m001/best.pt \
    --m001-python ~/uavx-env-ai/bin/python \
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
- See `~/grokbot_runs/demo1_claude_status.md` for what is real vs. pending as of this chunk.
