# UAV-X — Stage 1 Execution Plan (20 Days)

**Deadline:** Stage 1 submission on or before 27 September 2026 (email to pushpak_gc2026@aero.iitb.ac.in)
**Deliverables required:** 6-8 page technical proposal, software architecture, working PoC simulation, source code, installation instructions, demonstration video.

---

## Phase 0 — Environment Setup (Days 1-2)

- Register the team on techfest.org (Competitions → PUSHPAK Grand Challenge → Register) — **do this before anything else**, it's a separate action from submission.
- Install PX4 SITL, Gazebo, ROS 2, ns-3, MAVSDK/MAVROS, Python environment.
- Set up GitHub repo (this becomes the source-code deliverable).
- Set up Antigravity IDE pointed at the repo.
- Verify: single PX4 SITL instance + Gazebo boots and a single drone can take off/land in sim.
- **Milestone:** one working simulated UAV, end to end, before scaling to swarm size.

## Phase 1 — Core Architecture & Module Stubs (Days 3-6)

- Finalize module breakdown (see `architecture.md`).
- Scaffold each module as a stub: Mission Planner, Relay Assignment, Reconfiguration Handler, Network Bridge (PX4/Gazebo ↔ ns-3), Telemetry/Logging, Safety Layer (geofence + collision + battery).
- Get 3-4 UAVs flying in Gazebo simultaneously via ROS2, no network logic yet — just formation/waypoint following.
- **Milestone:** small-swarm flight works before adding comms complexity.

## Phase 2 — Network Layer Integration (Days 7-12)

- Build the PX4/Gazebo ↔ ns-3 bridge: UAV positions feed ns-3's propagation model each tick; ns-3 link states feed back to relay logic.
- Implement multi-hop relay: data packets generated at PoIs must route hop-by-hop back to GCS.
- Scale up to the full 10+ UAV swarm once the bridge is proven on the smaller group.
- **Milestone:** a packet generated at a PoI is demonstrably delivered to GCS through 2+ hops, with real ns-3-measured latency/loss.

## Phase 3 — Reconfiguration & Fault Handling (Days 13-16)

- Implement failure injection (simulate a UAV dropping out or losing link).
- Implement dynamic relay reassignment when a relay UAV fails or returns home to recharge.
- Implement PoI re-prioritization when new high-priority regions appear mid-mission.
- Implement geofence enforcement and battery-aware return-to-home logic.
- **Milestone:** system recovers connectivity within a measurable time window after an injected failure, without violating geofence/battery constraints.

## Phase 4 — Metrics, Logging, and Validation (Days 17-18)

- Implement structured logging covering: mission completion rate/time, packet delivery ratio, latency, connectivity availability/downtime, relay reallocations, recovery time, collision count, minimum inter-UAV separation.
- Run full end-to-end mission scenarios repeatedly to confirm reproducibility (same inputs → consistent behavior).
- Stress-test with multiple simultaneous failures.
- **Milestone:** logs cleanly capture every metric in the challenge's evaluation criteria.

## Phase 5 — Deliverable Production (Days 19-20)

- Write the 6-8 page technical proposal (architecture, algorithms, evaluation-metric mapping, results from Phase 4 runs).
- Write installation instructions (clean-environment test: can someone else clone the repo and run it from the README alone?).
- Record the demonstration video: normal mission run + a live failure/reconfiguration event, narrated.
- Final repo cleanup, tag a release commit.
- Package and send the Stage 1 email submission.

---

## Deliverable Checklist

- [ ] Team registered on techfest.org
- [ ] 6-8 page technical proposal
- [ ] Software architecture (section within proposal + `architecture.md` as supporting detail)
- [ ] Working PoC simulation (10+ UAVs, PX4/Gazebo/ROS2/ns-3)
- [ ] Source code (GitHub repo)
- [ ] Installation instructions (tested on a clean environment)
- [ ] Demonstration video (mission run + failure/reconfiguration event)
- [ ] Stage 1 email sent to pushpak_gc2026@aero.iitb.ac.in before 27 Sept 2026

## Open Risk Items

- Organizers have not yet published official mission specifications, benchmark scenarios, communication assumptions, or the standardized log format — architecture must stay parameter-driven so these can be plugged in once released, without a rebuild.
- 10+ PX4 SITL instances running simultaneously is resource-heavy — confirm early (Phase 0-1) that available hardware can sustain this before committing fully to the full swarm size.
