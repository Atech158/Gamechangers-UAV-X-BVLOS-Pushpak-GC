# UAV-X Stage 2 — Phase 1 to Docker Integration Handoff

**Project:** Techfest IIT Bombay — PUSHPAK Grand Challenge, UAV-X BVLOS  
**Stage:** 2 — Autonomous Swarm BVLOS Exploration  
**Document:** Phase 1 Core Autonomy to Phase 2 Docker Integration Handoff  
**Status:** READY FOR PHASE 2 INTEGRATION  
**Date:** October 2026  
**Target Environment:** Official MeitY Grand Challenge Docker / UAVSim Runtime  

---

## 1. Handoff Purpose

This document provides complete technical specifications, integration boundaries, coordinate mappings, and operational procedures to transition the verified Phase 1 autonomy architecture into the official MeitY Grand Challenge Docker runtime (`/home/azureuser/meity_grand_challenge`).

**Phase 1 Core Autonomy status:**
- 81 / 81 tests passing (25 Section 17 Phase 1 tests + 56 baseline regression tests).
- All modules created in `/home/azureuser/uavx-project/src/uavx/`:
  - `search/`: Global chunk map, local scan map, hierarchical selector, directional scoring, coverage planner, GCS validator.
  - `perception/`: ArUco detector (OpenCV `DICT_4X4_50`, IDs 0–9), ray-plane ground projector, `NullAIGuidanceModel` deterministic fallback.
  - `mesh/`: Hard 100m 3D logical mesh, multi-hop Dijkstra router, elastic relay manager, Relay-1 anchor, 10-second isolation recovery state machine, compact mesh protocol.

---

## 2. Integration Boundary Architecture

```
+---------------------------------------------------------------------------------------+
|                 Official MeitY Grand Challenge Docker Container                       |
|                                                                                       |
|  - Gazebo Harmonic Simulator (500m x 500m Forest World, 10 Rescue Sites)              |
|  - ArduPilot SITL Fleet (iris_gimbal instances with unique sysids)                    |
|  - Dynamic Manifest Generator: /tmp/uavsim/rescue/manifest.json                       |
|  - ROS 2 Humble Camera Topics: /<uav_id>/camera/image_raw                             |
|  - Localhost MAVLink UDP Ports: 9002, 9012, 9022, 9032, ...                           |
+---------------------------------------------------------------------------------------+
                                        ▲
                                        │  Shared Volumes & Localhost Network
                                        ▼
+---------------------------------------------------------------------------------------+
|                       UAV-X Host Autonomy Engine (uavx-project)                       |
|                                                                                       |
|  1. Manifest Discovery Engine:                                                        |
|     - Reads /tmp/uavsim/rescue/manifest.json dynamically                              |
|     - Discovers fleet size, vehicle IDs, UDP endpoints, camera topics, spawn points   |
|                                                                                       |
|  2. MAVSDK Flight Control Adapter:                                                    |
|     - Connects to localhost UDP endpoints (udpin://0.0.0.0:9002, etc.)               |
|     - Issues Offboard position/velocity setpoints                                     |
|                                                                                       |
|  3. ROS 2 Image Ingestion Bridge:                                                     |
|     - Subscribes to /<uav_id>/camera/image_raw                                        |
|     - Converts ROS Image messages to OpenCV BGR frames                                |
|     - Streams to uavx.perception.ArUcoDetector                                        |
|                                                                                       |
|  4. Autonomous Swarm Mesh & Mission Orchestrator:                                     |
|     - Independent Logical 100m 3D Euclidean Mesh                                      |
|     - GCS Authoritative Global Chunk Map & GCS Quality Validator                      |
|     - Elastic Relay Chain (Relay-1 Anchor at (-300, 0, 25))                           |
|     - 10-Second Bounded Isolation & Safe Western Apron Return                         |
+---------------------------------------------------------------------------------------+
```

---

## 3. Dynamic Fleet Discovery Protocol

The integration **must never hardcode fleet counts, MAVLink UDP ports, or vehicle IDs**.

When `uavsim` initializes inside the container, it publishes the runtime configuration to:
```
/tmp/uavsim/rescue/manifest.json
```

### 3.1 Expected Manifest Schema
```json
{
  "scenario": "forest_rescue",
  "world": "forest_world",
  "fleet_size": 4,
  "vehicles": [
    {
      "id": "uav_1",
      "sysid": 1,
      "fdm_port": 9002,
      "mavlink_port": 14540,
      "camera_topic": "/uav_1/camera/image_raw",
      "spawn_point": {
        "x": -356.0,
        "y": -15.0,
        "z": 0.0,
        "yaw": 0.0
      }
    },
    {
      "id": "uav_2",
      "sysid": 2,
      "fdm_port": 9012,
      "mavlink_port": 14541,
      "camera_topic": "/uav_2/camera/image_raw",
      "spawn_point": {
        "x": -356.0,
        "y": -5.0,
        "z": 0.0,
        "yaw": 0.0
      }
    }
  ],
  "gcs": {
    "position": [-365.0, 0.0, 1.5]
  }
}
```

### 3.2 Dynamic Config Injection
Phase 2 will use `uavx.flight.uavsim_adapter.UAVSimAdapter` to load this manifest directly into `MissionConfig.fleet`, automatically assigning:
- `mavlink_udp_port` from `v["mavlink_port"]` or `v["fdm_port"]`
- `home_position` from `v["spawn_point"]`
- `id` from `v["id"]`

---

## 4. Logical Mesh vs Localhost MAVLink Isolation

A critical finding from Phase 1: **Localhost MAVLink connectivity is NOT proof of radio range.**

In SITL, all vehicles bind to `127.0.0.1` and can communicate via socket loops regardless of separation. The autonomy engine enforces:
1. `uavx.mesh.LogicalMeshNetwork` maintains a private adjacency matrix evaluating:
   $$\text{dist}_{\text{3D}} = \sqrt{(X_1 - X_2)^2 + (Y_1 - Y_2)^2 + (Z_1 - Z_2)^2} \le 100.0\,\text{m}$$
2. Swarm data (chunk reservations, progress reports, validation broadcasts, discovered markers) is strictly routed across active edges in the logical mesh.
3. If an edge exceeds $100.0\,\text{m}$, logical packets cannot traverse it, even though the MAVLink telemetry port remains open on localhost.
4. If a vehicle experiences $\ge 10\,\text{s}$ of disconnection from GCS in the logical mesh, its `IsolationRecoveryStateMachine` interrupts scanning and initiates corridor recovery.

---

## 5. Forest Rescue Coordinate Reference & Critical Traps

### 5.1 Arena Geometry

| Landmark | Coordinates $(X, Y, Z)$ | Significance |
|---|---|---|
| **GCS Base Station** | $(-365.0, 0.0, 1.5)\,\text{m}$ | Communication origin and ground station command post |
| **Western Apron Spawn Pads** | $X \approx -356.0\,\text{m}, Y \in [-20, +20]\,\text{m}, Z = 0.0\,\text{m}$ | Actual physical launch and recovery pads |
| **Forest Western Boundary** | $X = -250.0\,\text{m}$ | Boundary of 500m × 500m search area |
| **GCS to Forest Direct Distance** | $115.0\,\text{m}$ | **Exceeds the 100m hard radio limit!** |
| **Relay-1 Anchor Candidate** | $(-300.0, 0.0, 25.0)\,\text{m}$ | **Crucial Bridge:** $69.1\,\text{m}$ to GCS, $50.0\,\text{m}$ to Forest Entrance |
| **Forest Search Domain** | $X \in [-250, +250]\,\text{m}, Y \in [-250, +250]\,\text{m}$ | 100 Chunks of $50\,\text{m} \times 50\,\text{m}$ |
| **Target Rescue Markers** | 10 Random locations on ground ($Z = 0$) | ArUco `DICT_4X4_50`, IDs 0 to 9 |

### 5.2 Critical Coordinate Trap: ArduPilot Native RTL
> [!CAUTION]
> In UAVSim SITL, ArduPilot sets its internal `HOME` location to the Gazebo world origin $(0.0, 0.0, 0.0)$ at the center of the dense forest, NOT the vehicle's spawn pad on the western apron $(-356.0, y, 0.0)$!
>
> **Command Restriction:** Never execute ArduPilot native MAVLink Return-to-Launch (`NAV_RTL` or `MAV_CMD_NAV_RETURN_TO_LAUNCH`).
>
> All return and recovery procedures in `IsolationRecoveryStateMachine` and `CommandArbiter` explicitly navigate to the manifest-derived spawn coordinates on the western apron.

---

## 6. Vision Pipeline & Camera Topic Ingestion

In Phase 2, `ArUcoDetector` connects to ROS 2 camera topics via `cv_bridge` or pure NumPy buffer conversion:

```python
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
import numpy as np

class ROS2CameraBridge(Node):
    def __init__(self, uav_id: str, detector: ArUcoDetector, local_planner: LocalCoveragePlanner):
        super().__init__(f"vision_bridge_{uav_id}")
        self.detector = detector
        self.planner = local_planner
        self.sub = self.create_subscription(
            Image,
            f"/{uav_id}/camera/image_raw",
            self.on_frame,
            10,
        )

    def on_frame(self, msg: Image):
        # Convert ROS Image buffer to OpenCV numpy array
        frame = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, 3))
        
        # Ingest into Phase 1 ArUcoDetector
        results = self.detector.process_frame(
            frame=frame,
            uav_pos=self.planner.current_pos,
            camera_yaw_deg=self.planner.current_yaw,
        )
        
        for det in results.confirmed_detections:
            self.planner.scan_map.confirm_marker(
                marker_id=det.marker_id,
                x=det.estimated_world_pos[0],
                y=det.estimated_world_pos[1],
                z=det.estimated_world_pos[2],
            )
```

---

## 7. Phase 2 Verification Checklist

When entering Phase 2:
- [ ] Confirm Docker container is active: `docker ps | grep meity`.
- [ ] Verify manifest generation: `ls -la /tmp/uavsim/rescue/manifest.json`.
- [ ] Verify MAVLink ports are listening: `netstat -uln | grep -E '9002|9012|9022|9032'`.
- [ ] Test dynamic discovery script: `PYTHONPATH=src:. python3 scripts/verify_uavsim_integration.py`.
- [ ] Confirm camera topic publication: `ros2 topic list | grep camera`.
- [ ] Launch swarm mission in dry-run mode using `config/forest_rescue_phase1.yaml`.
- [ ] Verify Relay-1 assumes station at $(-300, 0, 25)$ before surveyors cross $X = -250$.
- [ ] Confirm first ArUco marker detection emitted to GCS.

---

## 8. Summary of Completed Deliverables

1. Source code: `src/uavx/search/`, `src/uavx/perception/`, `src/uavx/mesh/`.
2. Test suite: `src/uavx/tests/test_phase1_swarm_autonomy.py` (25/25 passing).
3. Regression baseline: 56/56 passing (81/81 total passing).
4. Architecture report: `PHASE1_SEARCH_ARCHITECTURE_REPORT.md`.
5. Handoff specification: `PHASE1_TO_DOCKER_INTEGRATION_HANDOFF.md`.
