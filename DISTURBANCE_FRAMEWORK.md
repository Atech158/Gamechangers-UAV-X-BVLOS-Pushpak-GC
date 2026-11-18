# UAV-X Disturbance Injection Framework

**Competition:** PUSHPAK Grand Challenge 2026–27, Stage 2  
**Module:** `src/uavx/disturbance/`  
**Status:** Integrated & Validated (Stage 2 Core Disturbance Subsystem)

---

## 1. Architectural Overview

The **UAV-X Disturbance Injection Framework** provides a centralized, deterministic, and safe mechanism for injecting operational faults, communication anomalies, and emergent dynamic tasks into the autonomous UAV swarm during flight missions.

```
                  Operator CLI / Scenario Manifest / Python API
                                      │
                                      ▼
                        ┌───────────────────────────┐
                        │ DisturbanceCommandParser  │
                        └─────────────┬─────────────┘
                                      │ DisturbanceRequest
                                      ▼
                        ┌───────────────────────────┐
                        │    DisturbanceManager     │
                        │ (Validation & Lifecycle)  │
                        └─────────────┬─────────────┘
                                      │
         ┌────────────────────────────┼────────────────────────────┐
         ▼                            ▼                            ▼
┌─────────────────┐          ┌─────────────────┐          ┌─────────────────┐
│  UAV Hardware   │          │ Dynamic Comms   │          │ Priority POI    │
│  Failure Mod.   │          │ Link Overrides  │          │ Queue Preempt   │
└────────┬────────┘          └────────┬────────┘          └────────┬────────┘
         │                            │                            │
         ▼                            ▼                            ▼
SwarmOrchestrator             RelayManager                MissionPlanner
(Catastrophic Kill)           (Dijkstra / Loss / PDR)     (Geofence & Task Alloc)
         │                            │                            │
         └────────────────────────────┼────────────────────────────┘
                                      │
                                      ▼
                        ┌───────────────────────────┐
                        │   Telemetry & Logging     │
                        │ ├─ disturbances.log       │
                        │ ├─ scenario.json          │
                        │ └─ verified_metrics_report│
                        └───────────────────────────┘
```

### Key Subsystems:
1. **[DisturbanceManager](file:///home/azureuser/uavx-project/src/uavx/disturbance/disturbance_manager.py):** Central runtime engine running within the 10 Hz orchestrator loop. Validates requests, tracks event state transitions (`SCHEDULED` $\to$ `ACTIVE` $\to$ `COMPLETED` / `REJECTED` / `FAILED`), enforces link overrides, and flushes structured event logs.
2. **[DisturbanceCommandParser](file:///home/azureuser/uavx-project/src/uavx/disturbance/command_parser.py):** Normalizes human CLI commands, scenario dictionary files, and programmatic requests into validated `DisturbanceRequest` data classes.
3. **[ScenarioManifestBuilder](file:///home/azureuser/uavx-project/src/uavx/disturbance/scenario_manifest.py):** Generates compliant `scenario.json` runs linking initial fleet conditions, disturbance outcomes, log references, and verified mission outcomes without relying on arbitrary random seeds.
4. **Subsystem Integrations:**
   - **[RelayManager](file:///home/azureuser/uavx-project/src/uavx/relay/relay_manager.py):** Implements dynamic `link_overrides` so Dijkstra routing and comms downtime tracking react immediately to communication disturbances.
   - **[SwarmOrchestrator](file:///home/azureuser/uavx-project/src/uavx/swarm_orchestrator.py):** Manages heartbeat failure detection, surveyor/relay role reallocation, and graceful flight termination.
   - **[MissionPlanner](file:///home/azureuser/uavx-project/src/uavx/mission_planner.py):** Ingests geofence-checked emergency POIs into its dynamic priority queue.

---

## 2. Command Interface & Syntax

Disturbances can be injected via:
1. **CLI startup string:** `--disturbances "<command>; <command>"`
2. **Scenario YAML/JSON file:** `--disturbance-file <path>`
3. **Interactive runtime console:** Using `--interactive` mode during mission execution
4. **Python API:** `orchestrator.inject_disturbance(...)`

### Supported Command Syntax:

| Disturbance Type | Command Syntax | Description |
|---|---|---|
| **UAV Failure** | `/UAV-fail-<id> --mode sudden [--at <time>]` | Simulates sudden catastrophic failure of target UAV. Telemetry severs, triggering 3-ping heartbeat loss & task reallocation. |
| **Comms Outage** | `/COMMS-outage --link <src-dst> --duration <time> [--at <time>]` | Completely severs RF link ($loss\_rate=1.0, is\_connected=False$) for specified duration. Restores baseline upon expiration. |
| **Packet Loss** | `/PACKET-loss --link <src-dst> --rate <rate> --duration <time> [--at <time>]` | Enforces packet drop rate ($0.0 \le rate \le 1.0$) across link/node for duration. |
| **Emergency Task** | `/EMERGENCY-task --poi <id> --x <x> --y <y> --priority <p> [--alt <z>] [--dwell <t>] [--packets <n>] [--at <time>]` | Injects emergent high-priority POI. Geofence is verified, and nearest surveyor is dynamically dispatched. |

### Parameters & Formatting Rules:
- **Duration / Time (`--duration`, `--at`):** Accepts seconds (e.g. `30`, `30s`, `1.5m`, `90.0`).
- **Packet Loss Rate (`--rate`):** Accepts fractions or percentages (e.g. `0.25`, `25%`).
- **Links (`--link`):** Formatted as `UAV_1-UAV_2`, `UAV_4-GCS_0`, or single node `UAV_3` (affects all incident links).
- **Target UAVs:** `UAV_1` through `UAV_8` (or shorthand `1` to `8`).
- **Scheduling (`--at <time>`):** Mission-relative timestamp in seconds. If omitted, applies immediately on next 10 Hz tick.

---

## 3. Disturbance Types & Behaviors

### A. UAV Failure (`UAV_FAILURE`)
- **Execution Path:** Calls `SwarmOrchestrator.kill_uav_node(uav_id)`.
- **Effects:**
  - Marks drone disconnected and disarmed in telemetry map.
  - Heartbeat monitor ceases receiving pings; after 3 consecutive missed pings ($1.5\text{s}$), heartbeat alarm triggers.
  - In-progress survey POI is released back to the unassigned queue.
  - If target was a critical relay node, `ReconfigurationOptimizer` triggers relay role reallocation from an idle/distant surveyor.

### B. Communication Outage (`COMMS_OUTAGE`)
- **Execution Path:** Injects override into `RelayManager.link_overrides` with `is_connected=False, loss_rate=1.0`.
- **Effects:**
  - Dynamic Dijkstra algorithm treats link weight as $\infty$ and routes DTN store-and-forward packets through alternative multi-hop relays.
  - Comms downtime tracker logs link unavailability.
  - When elapsed mission time reaches `applied_time + duration_s`, override is automatically cleared and baseline propagation restored.

### C. Packet Loss (`PACKET_LOSS`)
- **Execution Path:** Injects override into `RelayManager.link_overrides` with `loss_rate=rate`.
- **Effects:**
  - Link quality evaluator scales transmission success probabilities.
  - Unacknowledged packets remain in local DTN storage until delivered or rerouted.
  - Override expires automatically after configured duration.

### D. Emergency Task (`EMERGENCY_TASK`)
- **Execution Path:** Validates coordinates against active Geofence boundary ($[-100, 1020] \times [-20, 1020]\text{m}, z \le 100\text{m}$). Constructs `PointOfInterest` and pushes to `MissionPlanner` priority queue.
- **Effects:**
  - Next task allocation cycle evaluates priority (e.g., priority 10 preempts routine survey tasks).
  - Closest available surveyor reroutes to survey the new coordinates.

---

## 4. Lifecycle States & Error Codes

### Event Lifecycle:
1. `SCHEDULED`: Request validated and queued for future mission time $t \ge t_{scheduled}$.
2. `ACTIVE`: Disturbance currently applied to simulator/subsystems (duration-based events).
3. `COMPLETED`: Disturbance successfully applied (instant events) or duration expired and removed.
4. `REJECTED`: Request failed initial safety/parameter validation before execution.
5. `FAILED`: Runtime exception encountered during application or removal.
6. `CANCELLED`: Scheduled event cancelled prior to trigger time.

### Standard Error Codes:
- `ERR_NONE`: No error; event succeeded.
- `ERR_DIST_INVALID_TARGET`: Target UAV or link format does not exist in fleet configuration.
- `ERR_DIST_GEOFENCE_VIOLATION`: Emergency POI coordinates violate operational boundaries.
- `ERR_DIST_INVALID_PARAM`: Parameter out of range (e.g. negative duration, rate $> 1.0$, negative priority).
- `ERR_DIST_DUPLICATE_EVENT`: Event ID already registered in current scenario.
- `ERR_DIST_UNSUPPORTED_MODE`: Unsupported failure mode requested.
- `ERR_DIST_APPLICATION_FAILED`: Exception raised during subsystem hook execution.
- `ERR_DIST_ALREADY_FAILED`: Target UAV has already suffered catastrophic failure.

---

## 5. Logging & Artifact Schemas

All existing mission logs (`battery_power.csv`, `fleet_position.csv`, `flight_summary.json`, `milestones.log`, `telemetry.csv`, etc.) are preserved intact.

### Dedicated Disturbance Log (`disturbances.log`):
Appended as JSON Lines (JSONL) on every lifecycle transition:
```json
{"event_id": "dist_001", "disturbance_type": "UAV_FAILURE", "target": "UAV_3", "requested_params": {"mode": "sudden"}, "scheduled_time_s": 5.0, "applied_time_s": 5.047, "completed_time_s": null, "lifecycle_state": "COMPLETED", "status": "SUCCESS", "error_code": "ERR_NONE", "error_details": "", "detection_time_s": 5.047, "recovery_time_s": null, "previous_state": {"connected": true, "in_air": true, "role": "surveyor"}, "resulting_state": {"connected": false, "in_air": false, "is_failed_node": true}, "run_id": "smoke_013_20261010_154743_IST"}
```

### Scenario Manifest (`scenario.json`):
Structured manifest capturing full scenario reproducibility, initial conditions, all disturbance records, and log references:
```json
{
  "scenario_id": "scenario_smoke_013_20261010_154743_IST",
  "run_id": "smoke_013_20261010_154743_IST",
  "created_at_ist": "2026-10-10 15:48:03 IST",
  "software_version": "Phase 4 / Stage 2 Disturbance Integration v1.0",
  "source_revision": "5378402e1f9294f33978a8462f11589eef6af6ad",
  "seed_policy": "Deterministic explicit scenario parameters. Internal seeds are reserved for stress testing.",
  "initial_conditions": { ... },
  "total_disturbances_count": 4,
  "disturbances_scheduled_count": 4,
  "disturbances_applied_count": 4,
  "disturbances_completed_count": 4,
  "disturbances_rejected_count": 0,
  "disturbances_failed_count": 0,
  "events": [ ... ],
  "log_references": {
    "disturbances_log": "disturbances.log",
    "flight_summary_json": "flight_summary.json",
    "milestones_log": "milestones.log",
    "telemetry_csv": "telemetry.csv",
    "verified_metrics_report_json": "verified_metrics_report.json"
  },
  "mission_outcome": { ... }
}
```

---

## 6. How to Run & Verify

### 1. Run Automated Disturbance Test Suite:
```bash
PYTHONPATH=src /home/azureuser/uavx-env/bin/pytest -p no:launch_testing_ros -p no:launch_testing_ros_pytest_entrypoint src/uavx/tests/test_disturbance_injection.py -v
```

### 2. Run Full System Test Suite (45 Tests):
```bash
PYTHONPATH=.:src /home/azureuser/uavx-env/bin/pytest -p no:launch_testing_ros -p no:launch_testing_ros_pytest_entrypoint -o "addopts=" src/uavx/tests/ tests/test_workspace_intelligence_mcp.py
```

### 3. Run Flight Mission with Injected Disturbances:
```bash
PYTHONPATH=src /home/azureuser/uavx-env/bin/python3 scripts/run_swarm_mission.py \
  --config config/default_mission.yaml \
  --smoke-test \
  --duration 25 \
  --disturbances "/UAV-fail-3 --mode sudden --at 5s; /COMMS-outage --link UAV_4-GCS_0 --duration 6s --at 8s; /PACKET-loss --link UAV_1-UAV_2 --rate 30% --duration 5s --at 10s; /EMERGENCY-task --poi EMG_S1 --x 700 --y 400 --priority 10 --at 12s"
```

### 4. Run with Scenario File:
```bash
PYTHONPATH=src /home/azureuser/uavx-env/bin/python3 scripts/run_swarm_mission.py \
  --config config/default_mission.yaml \
  --disturbance-file config/sample_disturbances.yaml
```

---

## 7. Current Limitations & Scope Boundaries

1. **Failure Modes:** Sudden hardware loss (`mode: sudden`) is fully integrated with PX4/MAVSDK and kinematic simulators. Partial actuator degradation and motor spin-down will be added in subsequent multi-rotor aerodynamic stress stages.
2. **Seed Policy:** Explicit parameter descriptions are utilized exclusively for scenario generation and external competition evaluation. Internal randomized seeds are reserved for offline Monte Carlo stress workers.
3. **VM Automation & External Evaluator:** Automated spot instance recovery, adversarial AI workers, and evaluator test scripts will be introduced in subsequent stages.
