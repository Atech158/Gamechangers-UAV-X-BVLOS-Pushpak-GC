# UAV-X Phase 4 Implementation Report
## Full Mission Integration, Safety RTH & Flight Validation

**Document Version:** 1.0.0  
**Project:** UAV-X Swarm Autonomy (PUSHPAK Grand Challenge, Techfest IIT Bombay)  
**Target Repository:** `Atech158/uavx-swarm` (`/home/azureuser/uavx-project`)  
**Implementation Date:** October 10, 2026  
**Status:** COMPLETE (Software Implementation & Automated SITL Verification)  

---

## 1. Executive Overview & Baseline Findings

Phase 4 represents the culminating engineering phase of the UAV-X disaster-response autonomous swarm. While Phases 1–3 established the foundational multi-UAV flight envelopes, Delay-Tolerant Network (DTN) mesh routing, and aerial rendezvous Data Mule protocols, Phase 4 delivers the critical flight-safety, battery-management, command-arbitration, and evidence-based post-run metric verification layers required for autonomous mission execution.

### Key Architecture Gaps Identified in Baseline & Resolved in Phase 4:
1. **Ad-Hoc Battery Thresholds $\to$ Centralized Lifecycle State Machine:** Prior baseline implementations relied on instantaneous battery percentage checks without hysteresis, lifecycle latching, or stale-telemetry watchdogs.
2. **Conflicting Navigation vs. RTL Control Paths $\to$ 6-Level Command Arbiter:** Ordinary surveyor POI guidance and intermediate relay loitering previously lacked a centralized arbitration barrier, risking race conditions where low-priority navigation setpoints could interfere with active Return-To-Launch (RTL) flight modes.
3. **Telemetry Asynchrony & Home Fix Freshness $\to$ Unified MAVSDK Telemetry Stream:** MAVSDK telemetry streams were unified with dedicated listeners for PX4 home position, landed state, battery current, and timestamped freshness metrics.
4. **Hardcoded Metrics $\to$ Independent Post-Run Metric Verifier:** Evaluation outputs now derive deterministically from flight telemetry logs (`flight_summary.json` and `milestones.log`) via `MetricsVerifier`.

---

## 2. Implemented Architecture & Source Modules

```mermaid
graph TD
    subgraph SENSING_AND_TELEMETRY ["MAVSDK Telemetry Layer"]
        PX4_SITL["PX4 SITL Autopilot"] -->|MAVLink / gRPC| MAVSDK["MAVSDKInterface<br>(mavsdk_interface.py)"]
        MAVSDK -->|Position, Home, LandedState, Battery| STATE["UAVTelemetryState<br>(Freshness Watchdog)"]
    end

    subgraph SAFETY_AND_ARBITRATION ["Safety & Command Arbitration Layer"]
        STATE -->|10 Hz Telemetry| BAT_MON["BatterySafetyMonitor<br>(battery_safety_monitor.py)"]
        BAT_MON -->|State Transitions| ORCH["SwarmOrchestrator<br>(swarm_orchestrator.py)"]
        ORCH -->|Command Requests| ARBITER["CommandArbiter<br>(command_arbiter.py)"]
        ARBITER -->|Priority 1-6 Arbitration| MAVSDK
    end

    subgraph MISSION_AND_DTN ["Mission Planning & DTN Layer"]
        ORCH -->|Reclaim Tasks on RTH| PLANNER["MissionPlanner<br>(mission_planner.py)"]
        ORCH -->|Reallocate Relay on RTH| RELAY["RelayManager<br>(relay_manager.py)"]
        ORCH -->|Preserve Local Buffers| DTN["SwarmPacket Storage"]
    end

    subgraph OBSERVABILITY ["Observability & Metrics Layer"]
        ORCH -->|Event Milestones| LOGGER["FlightRecorder & FlightRunLogger"]
        LOGGER -->|Flight Logs| VERIFIER["MetricsVerifier<br>(metrics_verifier.py)"]
        VERIFIER --> REPORT["verified_metrics_report.json"]
    end
```

---

## 3. Detailed Component Implementations

### 3.1 Centralized Battery Safety Monitor
* **File:** [`src/uavx/safety/battery_safety_monitor.py`](file:///home/azureuser/uavx-project/src/uavx/safety/battery_safety_monitor.py) (304 lines)
* **Key Classes:** `BatterySafetyState` (Enum), `UAVBatteryRecord`, `BatteryMonitorConfig`, `BatterySafetyMonitor`.
* **State Lifecycle:**
  * `NORMAL`: Battery remaining $> 25.0\%$.
  * `LOW_BATTERY_WARNING`: Battery $\le 25.0\%$ (logged once, alerts GCS).
  * `RTH_REQUESTED`: Battery $\le 20.0\%$ (triggers safety arbitration request).
  * `RTH_IN_PROGRESS`: RTH command accepted by autopilot, homing monitored.
  * `RTH_COMPLETED`: UAV distance to home $\le 3.0\,\text{m}$ and landed state $\in \{\text{ON\_GROUND}, \text{LANDED}\}$.
  * `RTH_FAILED`: Homing transit duration exceeds configurable timeout ($180.0\,\text{s}$).
  * `CRITICAL_BATTERY`: Battery $\le 10.0\%$ (emergency landing policy).
  * `BATTERY_TELEMETRY_STALE`: Telemetry age $> 5.0\,\text{s}$ (watchdog safety trip).
* **Threshold Hierarchy Validation:** Strictly validates $0.0\% \le \text{cutoff}\,(5\%) < \text{critical}\,(10\%) < \text{rth}\,(20\%) < \text{warning}\,(25\%) \le 100.0\%$. Invalid configuration fails immediately with explicit diagnostics.
* **Hysteresis Latching:** Requires $+1.0\%$ charge recovery above warning threshold before returning to `NORMAL` state, preventing rapid oscillation near boundary conditions.

### 3.2 6-Level Flight Command Arbiter
* **File:** [`src/uavx/flight/command_arbiter.py`](file:///home/azureuser/uavx-project/src/uavx/flight/command_arbiter.py) (123 lines)
* **Key Classes:** `CommandPriority` (`IntEnum`), `ActiveCommand`, `CommandArbiter`.
* **Priority Hierarchy:**
  1. `FAILSAFE_EMERGENCY`: Autopilot native failsafe, emergency motor disarm.
  2. `BATTERY_RTH`: Mandatory battery-depletion return-to-home.
  3. `OPERATOR_OVERRIDE`: Explicit GCS manual operator intervention.
  4. `CONNECTIVITY_RECOVERY`: Autonomous Data Mule search climb.
  5. `MISSION_POI_NAV`: Ordinary surveyor POI transit and stationary dwell.
  6. `RELAY_OPTIMIZATION`: Intermediate relay positioning and loiter alignment.
* **Lockout Rule:** Once a UAV enters `RTH_REQUESTED` or `RTH_IN_PROGRESS` (Priority 2), `can_issue_mission_nav(uav_id)` returns `False`. The orchestrator's guidance tick suppresses all lower-priority POI transit and relay loiter commands.

### 3.3 Enhanced MAVSDK Autopilot Interface
* **File:** [`src/uavx/flight/mavsdk_interface.py`](file:///home/azureuser/uavx-project/src/uavx/flight/mavsdk_interface.py) (524 lines)
* **Key Features:**
  * Added `_listen_home()` background stream capturing authoritative PX4 home GPS coordinates and validity flags (`home_is_valid`).
  * Added `_listen_landed_state()` capturing real-time autopilot touch-down states (`ON_GROUND`, `IN_AIR`, `TAKING_OFF`, `LANDING`).
  * Extended `UAVTelemetryState` with timestamped update freshness trackers (`last_battery_update_s`, `last_position_update_s`).
  * Updated `return_to_launch()` to cleanly deactivate active Offboard mode setpoints prior to invoking `action.return_to_launch()`, preventing autopilot command rejection.
  * Enforces `MPC_XY_CRUISE = 4.8 m/s` ($< 5.0\,\text{m/s}$ speed ceiling) and horizontal velocity vector clamping.

### 3.4 Orchestrator Integration, Task Reassignment & Buffer Preservation
* **File:** [`src/uavx/swarm_orchestrator.py`](file:///home/azureuser/uavx-project/src/uavx/swarm_orchestrator.py) (1326 lines)
* **Mission Integration Logic:**
  * **Surveyor RTH Handoff:** Incomplete POI tasks assigned to a returning surveyor are immediately reclaimed, reset (`in_progress = False`, `assigned_uav = None`), and returned to the priority queue.
  * **Relay RTH Replacement:** If an active relay enters RTH, the orchestrator identifies the highest-battery active surveyor, unassigns its current POI, and dynamically promotes it to assume the relay role.
  * **DTN Cache Preservation:** All survey packets buffered locally on a returning or failed UAV remain in memory (`uav_buffers[uav_id]`) and are never discarded until explicit GCS delivery ACKs are received or physical delivery occurs.

### 3.5 Independent Post-Run Metrics Verifier
* **File:** [`src/uavx/telemetry/metrics_verifier.py`](file:///home/azureuser/uavx-project/src/uavx/telemetry/metrics_verifier.py) (161 lines)
* **Key Classes:** `VerifiedMissionReport`, `MetricsVerifier`.
* **Verification Pipeline:** Automatically executed at orchestrator shutdown. Audits `flight_summary.json` and `milestones.log` to compute evidence-backed metrics saved to `verified_metrics_report.json`.

---

## 4. Safety Policy & Threshold Configuration Summary

| Parameter Name | Configuration Location | Default Value | Safety Role |
| :--- | :--- | :--- | :--- |
| `warning_percent` | `config.safety.battery.warning_percent` | $25.0\%$ | Alerts GCS of approaching battery exhaustion. |
| `critical_rth_percent` | `config.safety.battery.critical_rth_percent` | $20.0\%$ | Mandatory trigger for Return-To-Home. |
| `critical_threshold_percent`| `BatteryMonitorConfig.critical_threshold_percent` | $10.0\%$ | Critical emergency landing state. |
| `emergency_cutoff_percent` | `BatteryMonitorConfig.emergency_cutoff_percent` | $5.0\%$ | Absolute minimum reserve threshold. |
| `stale_telemetry_timeout_s` | `BatteryMonitorConfig.stale_telemetry_timeout_s` | $5.0\,\text{s}$ | Watchdog triggers `BATTERY_TELEMETRY_STALE`. |
| `rth_timeout_s` | `BatteryMonitorConfig.rth_timeout_s` | $180.0\,\text{s}$ | Prevents indefinite homing loops; triggers `RTH_FAILED`. |
| `rth_completion_distance_m` | `BatteryMonitorConfig.rth_completion_distance_m` | $3.0\,\text{m}$ | Proximity radius to home waypoint for completion. |
| `min_separation_m` | `config.safety.min_separation_m` | $20.0\,\text{m}$ | Enforced 3D inter-vehicle collision barrier. |
| `max_flight_speed_mps` | `config.safety.max_flight_speed_mps` | $5.0\,\text{m/s}$ | Autopilot velocity limit ($4.8\,\text{m/s}$ cruise target). |

---

## 5. Architectural Constraints & Integration Decisions

1. **Deterministic Single-Threaded 10 Hz Async Loop:** Avoided multi-threaded race conditions by keeping all swarm state transitions inside a single asyncio event loop.
2. **Zero-Violation Altitude Stratification:** Surveyors occupy $14\text{m}-30\text{m}$ strata and relays occupy $52\text{m}-96\text{m}$ strata. The $22.0\,\text{m}$ vertical buffer guarantees zero 3D separation violations throughout all mission phases.
3. **No Phantom Deliveries:** Packets are only marked delivered upon actual GCS reception or physical mule offload.
