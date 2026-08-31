# UAV-X — Tool Stack

## AI Tooling — Division of Labor

| Role | Tool | Responsibility |
|---|---|---|
| **Planning & Architecture** | Claude | System design, module breakdown, algorithm design (relay assignment, reconfiguration, prioritization), proposal writing (the 6-8 page document), install-instructions writing, research (comms protocols, swarm papers, evaluation-metric interpretation), end-to-end setup guidance. |
| **Primary Coding** | Antigravity (Gemini 3 agent) | Writing and running the actual implementation — sim setup, ROS2 nodes, PX4/Gazebo integration, ns-3 bridge, relay/reconfig logic in code, test scripts. Operates directly on the repo. |
| **Secondary Error Analysis** | Gemini (chat) | Second opinion on stubborn bugs/errors Antigravity can't resolve in-loop — paste the error + relevant code + context from `architecture.md`/`details.md` and get an independent diagnosis. Useful for cross-checking Antigravity's own fixes rather than trusting a single agent's self-correction. |

**Why this split works:** Antigravity is agentic and best kept in a tight code-run-fix loop inside the repo. Claude is best for reasoning about the *system* (what should happen, why, and how it's judged) and for producing polished written deliverables. Gemini chat as a second pair of eyes avoids the failure mode where one model talks itself into a wrong fix.

---

## Simulation & Robotics Stack

- **PX4 SITL** (Software-In-The-Loop) — flight controller simulation per UAV; gives real autopilot behavior, not a simplified kinematic stand-in.
- **Gazebo** — physics engine and 3D environment; renders the disaster zone, terrain, and UAV physical dynamics; integrates natively with PX4 SITL.
- **ROS 2** — orchestration layer across all UAV nodes; handles inter-node messaging, mission commands, telemetry topics. Chosen specifically because it's built to manage many-node systems cleanly (relevant at 10+ UAVs).
- **ns-3** — network-layer simulation; models real wireless mesh behavior (signal propagation, range, interference, packet loss, latency under load) rather than an abstract connectivity graph. This is what makes Communication Resilience metrics (packet delivery ratio, latency, downtime) *actually measured* rather than approximated.
- **Python 3** — glue code, mission logic, relay-assignment algorithm, PX4↔ns-3 position/link-state bridge, logging.
- **MAVSDK / MAVROS** — Python/ROS2 interface to PX4 SITL instances (commanding UAVs, reading telemetry).

## Development & Collaboration

- **GitHub** — source code repository; doubles as the "source code" Stage 1 deliverable and demonstrates iterative development history (feasibility/reproducibility signal for evaluators).
- **VS Code / Antigravity IDE** — primary coding environment.

## Documentation & Deliverable Production

- **Markdown → PDF/Word** (via Claude/Word tooling) — for the 6-8 page technical proposal.
- **OBS Studio** — screen recording for the demonstration video.
- **Matplotlib 3D / Plotly** — optional supplementary visualization for the demo video (swarm positions, network graph, relay reassignment over time) if raw Gazebo footage alone isn't illustrative enough.

## Not Used (and why)

- **AirSim** — deprioritized; Cosys-AirSim (community fork) is less mature than the PX4+Gazebo path for this use case, and PX4 SITL + Gazebo is the more standard, better-documented combo for exactly this kind of multi-UAV mission simulation.
- **Pure custom Python simulator (no PX4/Gazebo/ns-3)** — considered for speed of iteration, but rejected once accuracy became the stated priority — a hand-rolled kinematic model and NetworkX graph can't produce genuinely measured packet delivery ratio / latency numbers the way ns-3 can.
