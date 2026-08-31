# UAV-X — Software Architecture

## System Overview

A swarm of 10+ simulated UAVs launches from a Ground Control Station (GCS) outside a disaster zone. Each UAV has limited flight time/battery. UAVs must survey assigned Points of Interest (PoIs), generate data packets representing collected imagery/situational data, and relay those packets hop-by-hop through the swarm's mesh network back to the GCS — all while the network is subject to node failures, dynamic relay reassignment, geofencing, and battery-driven return-to-home events.

The system is built across two simulation domains that must stay synchronized every tick:

1. **Physical/flight domain** — PX4 SITL + Gazebo + ROS 2 (where UAVs actually are, how they move, battery state).
2. **Network domain** — ns-3 (whether two UAVs that are physically in range can actually communicate, and how well).

A bridge module keeps these two domains in sync: physical positions flow into ns-3's propagation model each tick, and ns-3's resulting link states flow back into the mission logic.

---

## Module Breakdown

### 1. Mission Planner
- Maintains the list of PoIs and their priority weights.
- Assigns PoIs to UAVs (initial task allocation).
- Re-prioritizes assignments when new high-priority regions emerge mid-mission.
- Tracks mission completion rate and time.

### 2. Flight/Physics Layer (PX4 SITL + Gazebo)
- One PX4 SITL instance per UAV; Gazebo provides physics and the 3D disaster-zone environment.
- Handles takeoff, waypoint navigation, landing, return-to-home.
- Enforces geofence boundaries and reports battery state.

### 3. ROS 2 Orchestration Layer
- Bridges each PX4 SITL instance to the rest of the system via MAVSDK/MAVROS.
- Publishes/subscribes telemetry (position, battery, status) and mission commands across all UAV nodes.
- Central point where per-UAV state becomes swarm-wide state.

### 4. Network/Comms Layer (ns-3)
- Consumes live UAV positions each tick from the ROS2 layer.
- Models wireless propagation (range, interference, packet loss, latency) between all UAV pairs and the GCS.
- Outputs current link/connectivity graph: who can reach whom, at what quality.

### 5. Physical↔Network Bridge
- The integration glue: converts Gazebo/ROS2 position data into ns-3 mobility model updates every tick, and converts ns-3 link-state output back into a form the relay logic can consume.
- This is the most technically nontrivial module and the one most worth getting right early (Phase 2 in `plan.md`).

### 6. Relay Assignment Module
- Given the current connectivity graph, decides which UAVs act as relays vs. surveyors at any given moment.
- Roles are **not fixed** — a UAV may be a surveyor at one point and a relay a moment later, per the challenge requirement ("dynamically assign relay UAVs").
- Routes data packets hop-by-hop from PoI-visiting UAVs back to GCS through the current relay chain.

### 7. Reconfiguration Handler
- Detects degraded connectivity, UAV failure, or a UAV returning home to recharge.
- Triggers relay reassignment and, if needed, mission replanning (e.g., reassigning an orphaned UAV's PoIs to another UAV).
- Tracks recovery time — how long from failure detection to restored end-to-end connectivity.

### 8. Safety Layer
- Geofence enforcement (hard constraint — no UAV may exit the defined area).
- Collision avoidance (minimum inter-UAV separation).
- Battery management (no UAV may run out of charge — triggers return-to-home before critical threshold).

### 9. Telemetry & Logging
- Structured logs capturing every metric named in the evaluation criteria: mission completion rate/time, priority-weighted mission score, packet delivery ratio, latency, connectivity availability, communication downtime, relay reallocations, recovery time, collision count, minimum inter-UAV separation.
- Designed to be reformattable once the organizers' standardized log format is published.

---

## Data Flow (per simulation tick)

```
PX4 SITL (per UAV) --> Gazebo physics --> ROS2 telemetry topics
                                              |
                                              v
                                   Physical<->Network Bridge
                                              |
                                              v
                                         ns-3 (propagation,
                                         link quality, loss)
                                              |
                                              v
                                   Connectivity graph output
                                              |
                          +-------------------+-------------------+
                          v                                       v
                Relay Assignment Module                Reconfiguration Handler
                          |                                       |
                          v                                       v
                Packet routing (PoI -> hops -> GCS)     Role reassignment / replanning
                          |
                          v
                   Telemetry & Logging
```

---

## Key Algorithms (to be detailed further during implementation)

- **Relay assignment:** graph-based selection of a minimal-latency, connectivity-preserving relay chain from each active surveyor UAV back to GCS, recomputed whenever the connectivity graph changes materially.
- **Failure detection:** link/node considered failed after N consecutive ticks of lost telemetry or zero-quality link, avoiding false positives from transient noise.
- **Reconfiguration:** on detected failure, immediately attempt local relay substitution (nearest viable UAV takes over the relay role) before falling back to a full re-plan if no local substitute exists.
- **Prioritization:** PoIs scored by priority weight; Mission Planner re-sorts the active task queue whenever a new high-priority PoI is injected mid-run.

---

## Design Principle: Parameter-Driven, Not Hardcoded

Because the organizers have not yet published the official mission specifications, communication assumptions, benchmark scenarios, or standardized log format, every module above should read its operating parameters (comm range, node count, PoI list, priority weights, log schema) from a config file rather than hardcoding them — so that when official specs are released, the system adapts without architectural rework.
