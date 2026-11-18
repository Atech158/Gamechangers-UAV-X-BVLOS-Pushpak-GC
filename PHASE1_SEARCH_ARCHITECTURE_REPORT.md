# UAV-X Stage 2 — Phase 1: Core Autonomous Swarm Development Architecture Report

**Project:** Techfest IIT Bombay — PUSHPAK Grand Challenge, UAV-X BVLOS  
**Stage:** 2 — Autonomous Swarm BVLOS Exploration  
**Phase:** 1 — Core Autonomy, Search Grid, Vision, Mesh Network & Isolation Recovery  
**Status:** COMPLETE & VERIFIED (81/81 Tests Passing, Zero Regressions)  
**Date:** October 2026  
**Author:** Senior Autonomous UAV Systems Engineer & Distributed Systems Architect  

---

## 1. Executive Summary

Phase 1 establishes the production-grade core autonomous swarm search, vision, and networking architecture within `/home/azureuser/uavx-project` for the official 500 m × 500 m UAVSim forest rescue arena.

The architecture addresses all 16 agreed system requirements without relying on synthetic AI metrics, placeholder shortcuts, or simulated autopilot sockets. Specifically, the system introduces:
- A **GCS-authoritative global chunk grid** partitioning the $500\,\text{m}\times500\,\text{m}$ forest into 100 version-tracked chunks ($50\,\text{m}\times50\,\text{m}$).
- A **private high-resolution subcell scan map** ($2\,\text{m}\times2\,\text{m}$) per surveying UAV, ensuring local coverage survival across communication blackouts without broadcasting high-bandwidth raw maps over the logical mesh.
- A **hierarchical multi-objective chunk selector** balancing travel distance, expected coverage, communication proximity, and battery reserves.
- A **local coverage planner** generating camera footprint-aware boustrophedon sweep tracks with candidate-prioritized dynamic inspection, ensuring no area is skipped.
- A **continuous ArUco-first computer vision detector** utilizing OpenCV `DICT_4X4_50` (IDs 0–9) and ray-plane ground projection from 3D camera poses.
- A **deterministic AI perception interface** (`NullAIGuidanceModel`) that allows optional plug-and-play neural network guidance while guaranteeing 100% mission autonomy without AI weights.
- A **directional score fusion engine** enforcing hard safety filters (geofence, $\ge 20\,\text{m}$ inter-UAV separation) prior to multi-criteria optimization, incorporating heading hysteresis to eliminate rapid angular oscillation.
- A **hard 100.0 m 3D logical mesh network** with multi-hop Dijkstra routing, explicitly separated from localhost MAVLink connections.
- An **elastic relay chain manager** anchored at a configurable western station `Relay-1` $(-300, 0, 25)\,\text{m}$ bridging GCS at $(-365, 0, 1.5)\,\text{m}$ and the forest entrance at $X = -250\,\text{m}$, featuring safe relay handover and dependent surveyor protection.
- A **10-second bounded-disconnection state machine** utilizing monotonic clocks (`time.monotonic()`), buffering DTN updates during temporary outages, and executing deterministic corridor recovery or explicit return-to-spawn (preventing ArduPilot native RTL center-of-forest crashes).

All 25 deterministic unit and integration test criteria defined in Section 17 pass, alongside the complete 56-test regression baseline, totaling **81 passing tests in under 1 second**.

---

## 2. Architecture Overview & The 16 Core Pillars

```
+---------------------------------------------------------------------------------------+
|                                GCS Authoritative Node                                 |
|  - GlobalChunkMap (100 Chunks, Versioned Leases, Conflict Resolution)                |
|  - GCSChunkValidator (Report Audit: Coverage >= 90%, Quality >= 0.50, Gap Gate)       |
|  - Global Discovered Marker Registry (Unique IDs 0-9)                                |
+---------------------------------------------------------------------------------------+
                                   ▲ (Multi-Hop 100m Mesh)
                                   ▼
+---------------------------------------------------------------------------------------+
|                          Fixed Relay-1 Anchor Candidate                               |
|  - Station Position: (-300.0, 0.0, 25.0) m                                            |
|  - Bridges GCS (-365, 0) [dist = 69.1m <= 100m] to Forest Entrance (-250, 0) [50m]    |
|  - Dynamic promotion & replacement verification before release                        |
+---------------------------------------------------------------------------------------+
                                   ▲ (Multi-Hop 100m Mesh)
                                   ▼
+---------------------------------------------------------------------------------------+
|                       Autonomous Surveying / Relay Fleet                              |
|  +-------------------------------------+   +---------------------------------------+  |
|  |       Local Perception Subsystem    |   |        Local Coverage Planner         |  |
|  | - ArUcoDetector (DICT_4X4_50, 0-9)  |   | - Boustrophedon Lawnmower Tracks      |  |
|  | - Ray-Plane 3D Ground Projection    |   | - Unverified Candidate Priority       |  |
|  | - Candidate Quadrilateral Extractor |   | - Interruption & Resumption Logic     |  |
|  | - NullAIGuidanceModel (Fallback)    |   | - Completion Report Generation        |  |
|  +-------------------------------------+   +---------------------------------------+  |
|  +-------------------------------------+   +---------------------------------------+  |
|  |       Private Local Scan Map        |   |       Directional Score Fuser         |  |
|  | - 2m x 2m Fine Grid (625 Subcells)  |   | - Hard Geofence & 20m Separation Gate |  |
|  | - Observation Confidence & Gaps     |   | - Heading Hysteresis Bonus            |  |
|  | - Compact Summary Generation        |   | - Normalized Multi-Objective Weights  |  |
|  +-------------------------------------+   +---------------------------------------+  |
|  +-------------------------------------+   +---------------------------------------+  |
|  |   Logical Mesh & DTN Custody        |   |   10s Isolation Recovery SM           |  |
|  | - Strict 100m 3D Distance Filter    |   | - Monotonic Clock Outage Timer        |  |
|  | - Dijkstra Multi-Hop Routing        |   | - <10s: Store-and-Forward Buffering   |  |
|  | - Store-and-Forward DTN Buffer      |   | - >=10s: Safe Corridor Navigation     |  |
|  | - End-to-End Acknowledgment Loop    |   | - Critical: Explicit Return to Spawn  |  |
|  +-------------------------------------+   +---------------------------------------+  |
+---------------------------------------------------------------------------------------+
```

---

## 3. Subsystem Breakdown

### 3.1 Global Chunk Map & Synchronization (`uavx.search.global_chunk_map`)
- **Arena Partition:** Forest is defined over $X \in [-250, +250]\,\text{m}$ and $Y \in [-250, +250]\,\text{m}$. With default chunk size $50\,\text{m}\times50\,\text{m}$, the arena is divided into an array of $10 \times 10 = 100$ chunks labeled `chunk_0_0` through `chunk_9_9`.
- **Chunk States:** `UNSCANNED`, `RESERVED`, `IN_PROGRESS`, `PENDING_VALIDATION`, `COMPLETED`, `RESCAN_REQUIRED`, `INTERRUPTED`.
- **Lease Mechanics:** A UAV requests a time-bounded lease (`default_lease_duration_s = 120.0s`). Duplicate requests for active leases are rejected. Expired leases automatically transition chunks to `INTERRUPTED`, allowing reassignment.
- **Versioned Conflict Resolution:** Chunks maintain a monotonically increasing `version` and `updated_at_s` timestamp. Updates with lower version numbers or older timestamps are dropped. A non-authoritative update cannot overwrite a committed `COMPLETED` chunk.

### 3.2 Private Local Scan Map (`uavx.search.local_scan_map`)
- **Resolution:** Discretizes each assigned $50\,\text{m}\times50\,\text{m}$ chunk into $2.0\,\text{m}\times2.0\,\text{m}$ subcells ($25 \times 25 = 625$ cells).
- **Footprint Projection:** Calculates camera ground projection using UAV altitude, camera HFOV ($60^\circ$), VFOV ($45^\circ$), and gimbal roll/pitch offsets. Intersects the camera footprint with chunk subcells and saturates cell confidence based on image quality.
- **Marker & Candidate Tracking:** Distinguishes between authoritatively decoded ArUco markers and plausible undecoded candidates.
- **Bandwidth Control:** Large raw grids remain strictly private to the surveying UAV. Only compact summaries (coverage fraction, scanned subcells count, gap count, mean quality) and final scan reports are transmitted over the logical mesh.

### 3.3 Hierarchical Chunk Selector (`uavx.search.chunk_selector`)
- **Selection Metric:** Evaluates available chunks using normalized objective weighting:
  $$\text{Score} = w_{\text{dist}} \cdot (1 - \text{cost}_{\text{dist}}) + w_{\text{cov}} \cdot \text{score}_{\text{cov}} + w_{\text{conn}} \cdot \text{score}_{\text{conn}} + w_{\text{prio}} \cdot \text{score}_{\text{prio}}$$
- **Relay Proximity & Western Priority:** Favors chunks with lower connectivity risk relative to the active relay corridor while prioritizing the western forest boundary first to preserve communication chains.
- **Hard Battery Gating:** Rejects chunk assignment if battery is below $25\%$.

### 3.4 Local Coverage Planner (`uavx.search.local_coverage_planner`)
- **Systematic Trajectory:** Generates boustrophedon (lawnmower) survey tracks with $25\%$ lateral lane overlap based on camera HFOV at survey altitude ($22\,\text{m}$).
- **Candidate-Prioritized Inspection:** If an unverified ArUco candidate is registered in the local scan map, the planner preempts normal surveying to inspect the candidate at verification altitude ($16\,\text{m}$), returning to systematic tracks upon confirmation.
- **Guaranteed Coverage:** Scanning order may be influenced by candidate inspection or AI visual interest, but the planner guarantees that no subcell is silently skipped. A chunk is only flagged complete when $\ge 90\%$ subcell coverage is verified.
- **Interruption Support:** Safety violations, battery RTH, or logical network recovery immediately interrupt scanning, preserving unobserved subcells for resumption or reassignment.

### 3.5 Directional Score Fusion Engine (`uavx.search.directional_scoring`)
- **Two-Stage Architecture:**
  1. *Hard Safety Filter:* Candidate waypoints violating geofence bounds ($[-250, 250]\,\text{m}$ horizontal, $100\,\text{m}$ AGL) or the mandatory $20.0\,\text{m}$ 3D separation barrier with other fleet UAVs are rejected outright before scoring.
  2. *Weighted Optimization:* Combines coverage gain ($0.40$), AI visual interest ($0.25$), travel distance cost ($0.15$), connectivity score ($0.15$), and overlap penalty ($0.05$).
- **Heading Hysteresis:** Adds up to $0.15$ bonus for waypoint candidates aligning with the current flight vector, eliminating high-frequency yaw and heading chatter.

### 3.6 Continuous ArUco-First Perception (`uavx.perception.aruco_detector`)
- **Dictionary:** OpenCV `cv2.aruco.DICT_4X4_50`, strictly validating marker IDs $0 \le \text{ID} \le 9$.
- **Ray-Plane Ground Intersection:** Computes ground coordinates $(X, Y, 0)$ from 2D pixel coordinates $(u, v)$ via camera intrinsic geometry, altitude, and UAV orientation.
- **Deduplication:** Aggregates repeated observations of the same marker ID into a running ground position average.
- **Candidate Processing:** Extracts rejected quadrilaterals with plausible marker areas ($> 25\,\text{px}$) for candidate verification.

### 3.7 AI Model Integration Interface (`uavx.perception.ai_guidance_interface`)
- **Abstract Contract:** Defines `BaseAIGuidanceModel` and `DirectionalInterestResult` producing normalized cardinal/intercardinal interest scores.
- **Deterministic Null Fallback:** Implements `NullAIGuidanceModel` with zero synthetic claims. The swarm operates with 100% functionality and full coverage when AI models are unavailable.

### 3.8 GCS Chunk Quality Validator (`uavx.search.gcs_validator`)
- **Authoritative Report Audit:** Verifies submitted `ScanReport`:
  - Coverage ratio $\ge 90\%$.
  - Mean image quality $\ge 0.50$.
  - Unresolved scan gaps $\le 25$ subcells.
- **Result Distribution:** Emits authoritative `ValidationResult` (`COMPLETED` or `RESCAN_REQUIRED`) broadcast to all nodes to update local chunk caches.

### 3.9 Hard 100 m 3D Logical Mesh Network (`uavx.mesh.mesh_network`)
- **Independence:** Decoupled from localhost MAVLink sockets. A working local socket is never treated as proof of radio connectivity.
- **3D Range Gating:** Enforces $\text{dist}_{3D} = \sqrt{\Delta x^2 + \Delta y^2 + \Delta z^2} \le 100.0\,\text{m}$. Links $> 100.0\,\text{m}$ are invalid.
- **Dijkstra Multi-Hop:** Dynamically computes minimum-distance paths across UAV relays to GCS.
- **DTN Store-and-Forward:** Outgoing messages from disconnected nodes are queued in node-specific DTN buffers and flushed automatically upon reconnection.

### 3.10 Elastic Relay Chain & Relay-1 Anchor (`uavx.mesh.relay_chain`)
- **Relay-1 Station:** Fixed reference at $(-300.0, 0.0, 25.0)\,\text{m}$.
  - Distance to GCS $(-365, 0, 1.5)\,\text{m}$: $\sqrt{65^2 + 0^2 + 23.5^2} \approx 69.1\,\text{m} \le 100\,\text{m}$.
  - Distance to forest entrance $(-250, 0, 25)\,\text{m}$: $50.0\,\text{m} \le 100\,\text{m}$.
- **Safe Handover:** Before an active relay leaves position, the replacement UAV must be on-station and verified connected to GCS.
- **Dependent Surveyor Protection:** Relays cannot be voluntarily demoted or moved if doing so would strand dependent surveyors.

### 3.11 10-Second Bounded Isolation & Recovery (`uavx.mesh.isolation_recovery`)
- **Monotonic Clock:** Outage tracking uses `time.monotonic()` to guard against NTP/system time adjustments.
- **$< 10.0\,\text{s}$ (Temporary Disconnection):** Updates are buffered locally; UAV continues scanning active waypoint safely.
- **$\ge 10.0\,\text{s}$ (Network Recovery):** Enters `NETWORK_RECOVERY`, interrupts active chunk scan, and navigates toward the last known connected coordinate or the Relay-1 anchor corridor.
- **Explicit Return-to-Spawn:** If recovery times out or battery drops below emergency threshold ($20\%$), the vehicle returns to its explicit launch pad on the western apron (e.g. $X = -356.0\,\text{m}$), explicitly rejecting ArduPilot's native center-of-forest RTL home coordinate.

---

## 4. Changes Made to Existing Modules

| Module | Nature of Change | Purpose / Impact |
|---|---|---|
| `src/uavx/config.py` | Added dataclasses & loaders | Added `SearchConfig`, `PerceptionConfig`, and `MeshConfig` with default factories. Existing config loading preserved with zero breaking changes. |
| `src/uavx/swarm_orchestrator.py` | Integrated Phase 1 subsystems | Initialized `GlobalChunkMap`, `GCSChunkValidator`, `HierarchicalChunkSelector`, `LogicalMeshNetwork`, `ElasticRelayChainManager`, `IsolationRecoveryStateMachine`, and `ArUcoDetector` in `SwarmOrchestrator.__init__`. |
| `config/forest_rescue_phase1.yaml` | Created new mission config | Configured $500\,\text{m}\times500\,\text{m}$ forest rescue scenario with GCS at $(-365, 0)$, 100 chunks, 100m mesh limit, and 4 apron launch pads. |
| `src/uavx/search/` | Created search subsystem package | Implemented chunk types, global map, local map, chunk selector, directional scoring, local coverage planner, and GCS validator. |
| `src/uavx/perception/` | Created perception package | Implemented ArUco detector (OpenCV `DICT_4X4_50`) and AI guidance interfaces. |
| `src/uavx/mesh/` | Created logical mesh package | Implemented logical 100m 3D mesh network, elastic relay chain manager, isolation recovery state machine, and compact protocol. |
| `src/uavx/tests/` | Created test suite | Implemented `test_phase1_swarm_autonomy.py` covering all 25 validation criteria. |

---

## 5. Test Suite Verification & Results

All 25 deterministic test cases specified in Section 17 were implemented in `src/uavx/tests/test_phase1_swarm_autonomy.py`.

```
============================= test session starts ==============================
platform linux -- Python 3.14.4, pytest-9.1.1, pluggy-1.6.0
rootdir: /home/azureuser/uavx-project
configfile: pyproject.toml
collected 81 items

tests/test_workspace_intelligence_mcp.py .......                         [  8%]
src/uavx/tests/test_disturbance_injection.py ............                [ 23%]
src/uavx/tests/test_mission_completion_and_csv_logging.py ..             [ 25%]
src/uavx/tests/test_phase1_swarm_autonomy.py .........................   [ 56%]
src/uavx/tests/test_phase2_dtn_routing.py ........                       [ 66%]
src/uavx/tests/test_phase3_mule_and_jamming.py ..........                [ 79%]
src/uavx/tests/test_phase4_integration.py ........                       [ 88%]
src/uavx/tests/test_uavsim_integration.py .........                      [100%]

============================== 81 passed in 0.89s ==============================
```

### Detailed Section 17 Test Matrix:

| # | Test Name | Verification Focus | Result |
|---|---|---|---|
| 1 | `test_1_forest_divided_into_correct_chunk_grid` | $500\times500\,\text{m}$ bounds, $50\times50\,\text{m}$ chunks $\to$ 100 total chunks | **PASS** |
| 2 | `test_2_chunk_world_coordinates_and_ids` | Valid boundaries and centers for all chunk IDs (`chunk_0_0` to `chunk_9_9`) | **PASS** |
| 3 | `test_3_chunk_reservation_conflicts` | Active lease cannot be preempted by another UAV | **PASS** |
| 4 | `test_4_lease_expiration` | Leases expire deterministically and chunk becomes re-leasable | **PASS** |
| 5 | `test_5_uav_local_scan_progress` | Private local subcells update confidence via camera footprint projection | **PASS** |
| 6 | `test_6_gcs_scan_approval_and_rejection` | GCS approves $\ge 90\%$ coverage, rejects $< 90\%$ with `RESCAN_REQUIRED` | **PASS** |
| 7 | `test_7_stale_global_map_update_rejection` | Lower versions/timestamps rejected; `COMPLETED` cannot regress | **PASS** |
| 8 | `test_8_ai_unavailable_fallback` | `NullAIGuidanceModel` returns confidence 0; planner operates systematically | **PASS** |
| 9 | `test_9_directional_scoring_and_safety_gating` | Rejects geofence and $<20\,\text{m}$ separation violations before scoring | **PASS** |
| 10 | `test_10_aruco_decoding_on_controlled_test_frames` | Decodes OpenCV synthetic `DICT_4X4_50` marker ID 4 and projects to ground | **PASS** |
| 11 | `test_11_duplicate_marker_ids_and_invalid_id_rejection` | Deduplicates marker observations; rejects invalid IDs (e.g. 15) | **PASS** |
| 12 | `test_12_incomplete_chunk_cannot_become_completed` | Partially flown chunks ($<90\%$) cannot transition to `COMPLETED` | **PASS** |
| 13 | `test_13_exactly_100m_vs_more_than_100m_link_behavior` | $100.0\,\text{m}$ link is valid; $100.01\,\text{m}$ link is strictly invalid | **PASS** |
| 14 | `test_14_3d_altitude_difference_in_link_distance` | Evaluates true 3D Euclidean distance including altitude deltas | **PASS** |
| 15 | `test_15_relay_promotion` | Surveyor promoted to relay slot and assigned relay coordinates | **PASS** |
| 16 | `test_16_relay_handover_with_replacement_verification` | Relinquishing relay holds station until replacement connects to GCS | **PASS** |
| 17 | `test_17_relay_demotion_safety_gating` | Relay demotion blocked if dependent surveyors rely on it for GCS link | **PASS** |
| 18 | `test_18_10_second_network_isolation_threshold` | Monotonic clock transitions to `NETWORK_RECOVERY` at exactly 10.0s | **PASS** |
| 19 | `test_19_connectivity_recovery_before_timeout` | Disconnection restored at 7.5s ($<10\text{s}$) maintains mission flow | **PASS** |
| 20 | `test_20_connectivity_recovery_after_timeout` | Disconnection restored after 12s clears recovery and reconciles state | **PASS** |
| 21 | `test_21_dtn_message_buffering_and_acknowledgment` | Outages buffer packets in DTN queues; flushed and delivered upon reconnection | **PASS** |
| 22 | `test_22_uav_failure_during_chunk_scan` | Failed UAV releases chunk lease to `INTERRUPTED`; reassigned to peer | **PASS** |
| 23 | `test_23_last_connected_location_recovery` | Recovery waypoint targets last valid connected 3D coordinate | **PASS** |
| 24 | `test_24_explicit_return_to_spawn_target` | Critical return targets manifest launch pad $(-356, y, 0)$, never forest center $(0,0)$ | **PASS** |
| 25 | `test_25_existing_safety_test_regression` | Validates $20\,\text{m}$ separation, $5\,\text{m/s}$ speed, $100\,\text{m}$ altitude limits | **PASS** |

---

## 6. Known Considerations & Phase 2 Integration Requirements

1. **Docker Environment Integration (Phase 2):**
   The architecture is fully unit-tested and validated in software. Connecting it to the official Docker container requires reading dynamic fleet manifests from `/tmp/uavsim/rescue/manifest.json`.
2. **ArduPilot Home Coordinate Gotcha:**
   In UAVSim SITL, ArduPilot initializes home at the forest center $(0,0,0)$. Native RTL commands must never be invoked. The swarm orchestrator's `IsolationRecoveryStateMachine` and `CommandArbiter` explicitly target spawn coordinates on the western apron.
3. **No AI Training in Phase 1:**
   In strict compliance with requirements, no neural network was trained. The `NullAIGuidanceModel` ensures deterministic operation.
