# UAV-X — Challenge Details & Design Decisions

## Mission Scenario (as stated in the official problem statement)

A major earthquake or landslide has disrupted terrestrial communication infrastructure. A Ground Control Station (GCS) is established outside the affected area and deploys a fleet of UAVs. The UAVs, having limited flight time, must survey designated Points of Interest (PoIs), collect imagery and situational data, and continuously relay information back to the GCS through a resilient multi-hop aerial communication network.

The swarm must autonomously:
- Survey all assigned disaster locations.
- Maintain end-to-end communication with the GCS.
- Dynamically assign relay UAVs.
- Reconfigure the network when communication degrades, or UAVs fail or return home for recharging.
- Prioritize newly emerging high-priority regions.
- Complete the mission safely and within the allotted time.

## Evaluation Criteria (Stage 1 scoring basis)

| Criterion | Weight |
|---|---|
| Mission Completion | 25% |
| Communication Resilience | 25% |
| Autonomous Relay & Role Management | 20% |
| Fault Recovery & Swarm Reconfiguration | 15% |
| Safety & Collision Avoidance | 10% |
| Innovation & Technical Merit | 5% |

**Design implication:** Mission completion + communication resilience together are 50% of the score. Relay management + fault recovery together are another 35%. Innovation is only 5%. Build priority should follow this order — a working, reliable, well-instrumented system beats a novel-but-fragile one. Stage 1 evaluation also specifically looks for feasibility, novelty, reproducibility, and preliminary communication-aware autonomy.

## Performance Metrics (what the system must actually log/prove)

- **Mission:** completion rate, completion time, priority-weighted mission score.
- **Communication:** packet delivery ratio, latency, connectivity availability, communication downtime.
- **Autonomy:** relay reallocations, recovery time, network reconfiguration efficiency.
- **Robustness:** performance after UAV/link failures.
- **Safety:** collision count, minimum inter-UAV separation.
- **Hard constraints:** no UAV may run out of charge; no UAV may leave the geofenced area.

## Survey / PoI Payload Model — Decision & Rationale

**Decision:** each PoI visit generates a data packet (with size and priority weight) representing collected imagery/situational data. That packet is what must be routed hop-by-hop through the swarm to GCS.

**Rationale:** the evaluation criteria score communication resilience via packet delivery ratio, latency, and connectivity metrics — not image/sensor realism. Modeling actual camera feeds would spend build time on something the rubric doesn't score, and would make the "survey" mechanic disconnected from the "comms resilience" mechanic that the challenge is actually testing. A packet-based model makes both mechanics the same system, which matches what's being evaluated.

## Swarm Size

**Decision:** 10+ UAVs for the Stage 1 PoC.

**Rationale:** better demonstrates the "dynamic relay assignment" and "network reconfiguration" requirements than a minimal 3-4 UAV swarm would — at small scale, relay chains are close to trivial; at 10+, meaningful topology and rerouting behavior emerges, which is what's actually being scored under Autonomous Relay & Role Management (20%) and Fault Recovery & Swarm Reconfiguration (15%).

## Known Unknowns (organizer-provided, not yet published)

The organizers have stated they will provide, but have not yet released as of this writing:
- Official mission specifications
- Benchmark scenarios
- Communication assumptions (range, bandwidth, interference model, etc.)
- Evaluation metrics detail (beyond what's already in the public brief)
- Standardized log format

**Handling:** system built parameter-driven (see `architecture.md`) so these can be plugged in without a rebuild once released. Track the registered team email and official Techfest site for these releases.

## Submission Logistics

- **Registration** (separate from submission): techfest.org → Competitions → PUSHPAK Grand Challenge → Choose your Challenge → Register, at www.techfest.org/competitions.
- **Stage 1 submission**: via email only, to pushpak_gc2026@aero.iitb.ac.in. No submission portal or links accepted as the mechanism — every stage handled entirely through email correspondence. (Likely implies large files such as the repo/video should be linked within the email body rather than raw-attached, though exact size limits aren't specified.)
- **Stage 1 deadline**: on or before 27 September 2026. Results announced 2 October 2026.
- **Stage 1 reward**: INR 1 Lakh per qualifying team (up to ~15 teams qualify).

## Eligibility Note

Project staff, research staff, consultants, interns, or other personnel directly engaged with the PUSHPAK Project, Drone Centre, or organizing/host institutions are not eligible to participate, individually or as part of a team. Verify no team member falls into this category before submitting.
