# UAV-X Phase 4 Handoff Document
## Operational Runbook, Reproduction Commands & Next Steps

**Document Version:** 1.0.0  
**Project:** UAV-X Swarm Autonomy (PUSHPAK Grand Challenge, Techfest IIT Bombay)  
**Target Repository:** `Atech158/uavx-swarm` (`/home/azureuser/uavx-project`)  
**Handoff Date:** October 10, 2026  
**Implementation Status:** PHASE 4 COMPLETE & VERIFIED  

---

## 1. Project Implementation Status Summary

The UAV-X multi-UAV autonomous swarm framework has completed all software development and verification milestones for **Phase 4 (Full Mission Integration, Safety RTH & Flight Validation)**:

* **Phase 0 (Setup & Coordinates):** `IMPLEMENTED` & `VERIFIED`
* **Phase 1 (8-UAV Swarm SITL & Flight Envelopes):** `IMPLEMENTED` & `VERIFIED`
* **Phase 2 (Dynamic POI Allocation & DTN Mesh):** `IMPLEMENTED` & `VERIFIED`
* **Phase 3 (Data Mule Protocol & RF Jamming Resilience):** `IMPLEMENTED` & `VERIFIED`
* **Phase 4 (Battery Safety Monitor, Command Arbiter & Metrics Verifier):** `IMPLEMENTED` & `VERIFIED`
* **Shared Workspace Intelligence MCP Server:** `IMPLEMENTED` & `VERIFIED` (10 tools, ChatGPT/Claude plugin)

---

## 2. Exact Commands to Reproduce Verification

### 2.1 Run the Full Pytest Suite (33 Tests)
To run all 33 unit and integration tests across the workspace:
```bash
PYTHONPATH=src:. /home/azureuser/uavx-env/bin/pytest -p no:launch_testing_ros_pytest_entrypoint tests/ src/uavx/tests/ -v
```

### 2.2 Run the Plugin & MCP Tool Validation Harness
```bash
python3 validate_plugin.py
```

### 2.3 Run a 20-Second Autonomous Smoke Test
```bash
PYTHONPATH=src /home/azureuser/uavx-env/bin/python3 scripts/run_swarm_mission.py \
    --config config/default_mission.yaml \
    --smoke-test \
    --duration 20
```

### 2.4 Run an Extended Full-Mission Realtime Simulation (300s)
```bash
PYTHONPATH=src /home/azureuser/uavx-env/bin/python3 scripts/run_swarm_mission.py \
    --config config/default_mission.yaml \
    --mode realtime \
    --duration 300
```

---

## 3. PX4 SITL & Gazebo Multi-Instance Simulation

If launching full PX4 SITL multi-instance simulation with Gazebo:

### Step 1: Launch 8 PX4 SITL Instances
```bash
bash scripts/launch_multi_px4_sitl.sh
```
* Spawns 8 PX4 instances (`px4_instance_0` to `px4_instance_7`) binding MAVLink UDP ports `14540` to `14547` and gRPC ports `50040` to `50047`.

### Step 2: Run the Swarm Mission in SITL Mode
```bash
PYTHONPATH=src /home/azureuser/uavx-env/bin/python3 scripts/run_swarm_mission.py \
    --config config/default_mission.yaml \
    --mode sitl \
    --duration 300
```

### Step 3: Graceful SITL Teardown
```bash
bash scripts/stop_multi_px4_sitl.sh
```

---

## 4. Required Environment & Configuration

* **Python Interpreter:** `/home/azureuser/uavx-env/bin/python3` (Python 3.14.4)
* **Master Mission Configuration:** [`config/default_mission.yaml`](file:///home/azureuser/uavx-project/config/default_mission.yaml)
* **Key Pytest Flag:** Pass `-p no:launch_testing_ros_pytest_entrypoint` if ROS 2 environment is sourced.

---

## 5. Remaining Work Before Physical Flight Validation

1. **Hardware-in-the-Loop (HITL) Mesh Bridging:** Test `physical_network_bridge.py` connected to actual ESP32 NodeMCU + nRF24L01+ hardware transceiver modules over serial UART (`/dev/ttyUSB0`..`/dev/ttyUSB7`).
2. **PX4 Companion Computer MAVLink Bridge:** Verify MAVSDK telemetry rates and heartbeat latencies over physical serial/telemetry radios (e.g. SiK 915 MHz / Holybro telemetry radios).
3. **Physical Outdoor Geofence Verification:** Verify that GPS RTK base station datum coordinates match physical competition field coordinates before arming real vehicles.

---

## 6. Phase 4 Documentation Index

* [`UAV_X_COMPLETE_CODEBASE_ANALYSIS.md`](file:///home/azureuser/uavx-project/UAV_X_COMPLETE_CODEBASE_ANALYSIS.md): Master technical architectural report (778 lines).
* [`PHASE_4_IMPLEMENTATION_REPORT.md`](file:///home/azureuser/uavx-project/PHASE_4_IMPLEMENTATION_REPORT.md): Detailed Phase 4 implementation report.
* [`PHASE_4_TEST_AND_VALIDATION_REPORT.md`](file:///home/azureuser/uavx-project/PHASE_4_TEST_AND_VALIDATION_REPORT.md): Test execution evidence and benchmark report.
* [`PHASE_4_HANDOFF.md`](file:///home/azureuser/uavx-project/PHASE_4_HANDOFF.md): Operational handoff runbook.
