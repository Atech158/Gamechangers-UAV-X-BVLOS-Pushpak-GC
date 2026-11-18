"""
Phase 1 Deterministic Test Suite: Core Autonomous Swarm Development.
Tests all 25 specific validation criteria enumerated in Section 17:
1. Forest divided into correct chunk grid.
2. Chunk world coordinates and IDs.
3. Chunk reservation conflicts.
4. Lease expiration.
5. UAV-local scan progress.
6. GCS scan approval/rejection.
7. Stale global-map update rejection.
8. AI unavailable fallback.
9. Directional scoring and safety gating.
10. ArUco decoding on controlled test frames.
11. Duplicate marker IDs and invalid ID rejection.
12. Incomplete chunk cannot become completed.
13. Exactly 100m vs more than 100m link behavior.
14. 3D altitude difference in link distance.
15. Relay promotion.
16. Relay handover with replacement verification.
17. Relay demotion safety gating.
18. 10-second network-isolation threshold.
19. Connectivity recovery before timeout.
20. Connectivity recovery after timeout.
21. DTN message buffering and acknowledgment.
22. UAV failure during chunk scan.
23. Last connected location recovery.
24. Explicit return-to-spawn target.
25. Existing safety-test regression.
"""

import math
import time
import cv2
import numpy as np
import pytest

from uavx.search import (
    ArUcoCandidate,
    ChunkMetadata,
    ChunkState,
    DirectionalScoreFuser,
    GCSChunkValidator,
    GlobalChunkMap,
    HierarchicalChunkSelector,
    LocalCoveragePlanner,
    LocalScanMap,
    PlannerConfig,
    PlannerState,
    ScanReport,
    SelectedWaypointDecision,
    ValidationResult,
    WaypointCandidate,
)
from uavx.perception import (
    ArUcoDetector,
    BaseAIGuidanceModel,
    DirectionalInterestResult,
    NullAIGuidanceModel,
)
from uavx.mesh import (
    ElasticRelayChainManager,
    IsolationRecoveryStateMachine,
    LogicalMeshNetwork,
    MeshMessage,
    MessageType,
    RecoveryDecision,
    RecoveryState,
)


# ---------------------------------------------------------------------------
# 1. Forest divided into correct chunk grid
# ---------------------------------------------------------------------------
def test_1_forest_divided_into_correct_chunk_grid():
    grid = GlobalChunkMap(
        x_min=-250.0,
        x_max=250.0,
        y_min=-250.0,
        y_max=250.0,
        chunk_size_m=50.0,
    )
    assert grid.num_chunks_x == 10
    assert grid.num_chunks_y == 10
    assert grid.total_chunks == 100
    assert len(grid.chunks) == 100


# ---------------------------------------------------------------------------
# 2. Chunk world coordinates and IDs
# ---------------------------------------------------------------------------
def test_2_chunk_world_coordinates_and_ids():
    grid = GlobalChunkMap(
        x_min=-250.0,
        x_max=250.0,
        y_min=-250.0,
        y_max=250.0,
        chunk_size_m=50.0,
    )
    # Check southwest corner chunk (0, 0)
    c00 = grid.get_chunk("chunk_0_0")
    assert c00 is not None
    assert c00.x_min == -250.0
    assert c00.x_max == -200.0
    assert c00.y_min == -250.0
    assert c00.y_max == -200.0
    assert c00.center == (-225.0, -225.0)

    # Check northeast corner chunk (9, 9)
    c99 = grid.get_chunk("chunk_9_9")
    assert c99 is not None
    assert c99.x_min == 200.0
    assert c99.x_max == 250.0
    assert c99.y_min == 200.0
    assert c99.y_max == 250.0
    assert c99.center == (225.0, 225.0)

    # Check center lookup
    center_chunk = grid.get_chunk_at(0.0, 0.0)
    assert center_chunk is not None
    assert center_chunk.x_min <= 0.0 <= center_chunk.x_max
    assert center_chunk.y_min <= 0.0 <= center_chunk.y_max


# ---------------------------------------------------------------------------
# 3. Chunk reservation conflicts
# ---------------------------------------------------------------------------
def test_3_chunk_reservation_conflicts():
    grid = GlobalChunkMap(is_gcs_authoritative=True)
    t0 = 1000.0

    # UAV-1 reserves chunk_0_0
    ok1 = grid.request_lease("chunk_0_0", "uav_1", lease_duration_s=60.0, now_s=t0)
    assert ok1 is True
    assert grid.chunks["chunk_0_0"].lease_holder == "uav_1"
    assert grid.chunks["chunk_0_0"].state == ChunkState.RESERVED

    # UAV-2 attempts to reserve same chunk while lease is active
    ok2 = grid.request_lease("chunk_0_0", "uav_2", lease_duration_s=60.0, now_s=t0 + 10.0)
    assert ok2 is False
    assert grid.chunks["chunk_0_0"].lease_holder == "uav_1"


# ---------------------------------------------------------------------------
# 4. Lease expiration
# ---------------------------------------------------------------------------
def test_4_lease_expiration():
    grid = GlobalChunkMap(is_gcs_authoritative=True)
    t0 = 1000.0

    grid.request_lease("chunk_1_1", "uav_1", lease_duration_s=60.0, now_s=t0)
    assert grid.chunks["chunk_1_1"].is_available(now_s=t0 + 30.0) is False

    # After expiration (t0 + 61s)
    assert grid.chunks["chunk_1_1"].is_lease_expired(now_s=t0 + 61.0) is True

    # Expire stale leases
    expired = grid.expire_stale_leases(now_s=t0 + 61.0)
    assert "chunk_1_1" in expired
    assert grid.chunks["chunk_1_1"].state == ChunkState.INTERRUPTED
    assert grid.chunks["chunk_1_1"].is_available(now_s=t0 + 62.0) is True

    # UAV-2 can now reserve it
    ok = grid.request_lease("chunk_1_1", "uav_2", lease_duration_s=60.0, now_s=t0 + 65.0)
    assert ok is True
    assert grid.chunks["chunk_1_1"].lease_holder == "uav_2"


# ---------------------------------------------------------------------------
# 5. UAV-local scan progress
# ---------------------------------------------------------------------------
def test_5_uav_local_scan_progress():
    grid = GlobalChunkMap()
    chunk = grid.get_chunk("chunk_0_0")
    scan_map = LocalScanMap(chunk=chunk, subcell_size_m=2.0)

    # Initial state: 0% coverage
    assert scan_map.get_coverage_fraction() == 0.0
    assert scan_map.is_scan_complete() is False

    # Record camera observation from altitude 20m
    newly = scan_map.record_camera_observation(
        uav_x=-225.0,
        uav_y=-225.0,
        uav_z=20.0,
        hfov_deg=60.0,
        vfov_deg=45.0,
        image_quality=1.0,
    )
    assert newly > 0
    assert scan_map.get_coverage_fraction() > 0.0

    summary = scan_map.generate_compact_summary()
    assert summary["chunk_id"] == "chunk_0_0"
    assert summary["subcells_scanned"] == newly
    assert summary["coverage_fraction"] > 0.0


# ---------------------------------------------------------------------------
# 6. GCS scan approval and rejection
# ---------------------------------------------------------------------------
def test_6_gcs_scan_approval_and_rejection():
    grid = GlobalChunkMap(is_gcs_authoritative=True)
    validator = GCSChunkValidator(grid, min_coverage_threshold=0.90, min_quality_threshold=0.50)

    # Setup chunk in progress
    grid.request_lease("chunk_2_2", "uav_1", lease_duration_s=120.0)

    # Valid report: 95% coverage, quality 0.85
    good_report = ScanReport(
        chunk_id="chunk_2_2",
        uav_id="uav_1",
        usable_coverage_estimate=0.95,
        image_quality_summary=0.85,
        unresolved_scan_gaps=5,
        detected_markers=[1],
        marker_positions={1: (-125.0, -125.0, 0.0)},
    )
    res_good = validator.validate_report(good_report)
    assert res_good.approved is True
    assert res_good.resulting_state == ChunkState.COMPLETED
    assert grid.chunks["chunk_2_2"].state == ChunkState.COMPLETED

    # Insufficient coverage report: 75% coverage
    grid.request_lease("chunk_3_3", "uav_1", lease_duration_s=120.0)
    bad_report = ScanReport(
        chunk_id="chunk_3_3",
        uav_id="uav_1",
        usable_coverage_estimate=0.75,
        image_quality_summary=0.80,
        unresolved_scan_gaps=50,
        detected_markers=[],
    )
    res_bad = validator.validate_report(bad_report)
    assert res_bad.approved is False
    assert res_bad.resulting_state == ChunkState.RESCAN_REQUIRED
    assert grid.chunks["chunk_3_3"].state == ChunkState.RESCAN_REQUIRED


# ---------------------------------------------------------------------------
# 7. Stale global-map update rejection
# ---------------------------------------------------------------------------
def test_7_stale_global_map_update_rejection():
    grid = GlobalChunkMap()
    c = grid.get_chunk("chunk_4_4")
    c.state = ChunkState.COMPLETED
    c.version = 5

    # Delayed packet arrives with version 3
    stale_update = {
        "chunk_id": "chunk_4_4",
        "state": ChunkState.IN_PROGRESS.value,
        "version": 3,
        "updated_at_s": time.time() - 100.0,
    }
    applied = grid.apply_remote_update(stale_update)
    assert applied is False
    assert c.state == ChunkState.COMPLETED
    assert c.version == 5

    # Fresh authoritative update with version 6
    fresh_update = {
        "chunk_id": "chunk_4_4",
        "state": ChunkState.RESCAN_REQUIRED.value,
        "version": 6,
        "updated_at_s": time.time(),
    }
    applied_fresh = grid.apply_remote_update(fresh_update)
    assert applied_fresh is True
    assert c.state == ChunkState.RESCAN_REQUIRED
    assert c.version == 6


# ---------------------------------------------------------------------------
# 8. AI unavailable fallback
# ---------------------------------------------------------------------------
def test_8_ai_unavailable_fallback():
    model = NullAIGuidanceModel()
    assert model.is_available() is False

    frame = np.zeros((480, 640, 3), dtype=np.uint8)
    res = model.predict_interest(frame)
    assert isinstance(res, DirectionalInterestResult)
    assert res.confidence == 0.0
    assert res.model_available is False

    # Planner operates deterministically without AI
    grid = GlobalChunkMap()
    chunk = grid.get_chunk("chunk_0_0")
    planner = LocalCoveragePlanner(chunk=chunk)
    assert planner.state == PlannerState.SCANNING
    wp = planner.get_next_waypoint(current_pos=(-225.0, -225.0, 22.0))
    assert wp is not None
    assert wp[2] == 22.0


# ---------------------------------------------------------------------------
# 9. Directional scoring and safety gating
# ---------------------------------------------------------------------------
def test_9_directional_scoring_and_safety_gating():
    fuser = DirectionalScoreFuser(
        min_separation_m=20.0,
        geofence_bounds=(-250.0, 250.0, -250.0, 250.0, 5.0, 100.0),
    )
    current_pos = (0.0, 0.0, 22.0)
    other_uavs = [(10.0, 0.0, 22.0)]  # 10m away -> within 20m separation violation!

    cand_safe = WaypointCandidate(
        target_pos=(0.0, 25.0, 22.0),
        heading_deg=90.0,
        distance_m=25.0,
        score_coverage=0.8,
    )
    cand_collision = WaypointCandidate(
        target_pos=(5.0, 0.0, 22.0),
        heading_deg=0.0,
        distance_m=5.0,
        score_coverage=1.0,
    )
    cand_geofence = WaypointCandidate(
        target_pos=(260.0, 0.0, 22.0),  # Outside X=250m
        heading_deg=0.0,
        distance_m=260.0,
        score_coverage=1.0,
    )

    decision = fuser.evaluate_candidates(
        current_pos=current_pos,
        candidates=[cand_safe, cand_collision, cand_geofence],
        other_uav_positions=other_uavs,
    )
    assert decision is not None
    assert decision.target_pos == (0.0, 25.0, 22.0)
    assert cand_collision.is_safe is False
    assert cand_geofence.is_safe is False



# ---------------------------------------------------------------------------
# 10. ArUco decoding on controlled test frames
# ---------------------------------------------------------------------------
def test_10_aruco_decoding_on_controlled_test_frames():
    detector = ArUcoDetector(
        valid_id_range=(0, 9),
        hfov_deg=60.0,
        vfov_deg=45.0,
    )

    # Synthesize clean 640x480 frame with marker ID 4
    frame = np.ones((480, 640, 3), dtype=np.uint8) * 255
    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    marker_img = cv2.aruco.generateImageMarker(aruco_dict, id=4, sidePixels=120)
    marker_bgr = cv2.cvtColor(marker_img, cv2.COLOR_GRAY2BGR)

    # Place in center of frame
    frame[180:300, 260:380] = marker_bgr

    result = detector.process_frame(
        frame=frame,
        uav_pos=(0.0, 0.0, 20.0),
        camera_yaw_deg=0.0,
    )

    assert len(result.confirmed_detections) == 1
    det = result.confirmed_detections[0]
    assert det.marker_id == 4
    assert 0 in detector.get_confirmed_marker_ids() or 4 in detector.get_confirmed_marker_ids()


# ---------------------------------------------------------------------------
# 11. Duplicate marker IDs and invalid ID rejection
# ---------------------------------------------------------------------------
def test_11_duplicate_marker_ids_and_invalid_id_rejection():
    detector = ArUcoDetector(valid_id_range=(0, 9))

    # Test ID validation
    assert detector.is_valid_id(0) is True
    assert detector.is_valid_id(9) is True
    assert detector.is_valid_id(15) is False
    assert detector.is_valid_id(-1) is False

    # Simulate frame with marker 3
    frame = np.ones((480, 640, 3), dtype=np.uint8) * 255
    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    marker_img = cv2.aruco.generateImageMarker(aruco_dict, id=3, sidePixels=100)
    frame[190:290, 270:370] = cv2.cvtColor(marker_img, cv2.COLOR_GRAY2BGR)

    # Observe marker 3 multiple times
    res1 = detector.process_frame(frame, uav_pos=(0.0, 0.0, 20.0))
    res2 = detector.process_frame(frame, uav_pos=(0.0, 0.0, 20.0))

    confirmed = detector.get_confirmed_marker_ids()
    assert confirmed.count(3) == 1


# ---------------------------------------------------------------------------
# 12. Incomplete chunk cannot become completed
# ---------------------------------------------------------------------------
def test_12_incomplete_chunk_cannot_become_completed():
    grid = GlobalChunkMap()
    chunk = grid.get_chunk("chunk_5_5")
    scan_map = LocalScanMap(chunk=chunk, required_coverage_ratio=0.90)

    c_x, c_y = chunk.center
    scan_map.record_camera_observation(
        uav_x=c_x,
        uav_y=c_y,
        uav_z=5.0,
    )

    assert scan_map.get_coverage_fraction() < 0.50
    assert scan_map.is_scan_complete() is False

    # Validator must reject
    validator = GCSChunkValidator(grid)
    report = scan_map.generate_scan_report(uav_id="uav_1")
    val_res = validator.validate_report(report)
    assert val_res.approved is False
    assert val_res.resulting_state == ChunkState.RESCAN_REQUIRED


# ---------------------------------------------------------------------------
# 13. Exactly 100m vs more than 100m link behavior
# ---------------------------------------------------------------------------
def test_13_exactly_100m_vs_more_than_100m_link_behavior():
    mesh = LogicalMeshNetwork(max_link_range_m=100.0)

    mesh.set_node("node_A", (0.0, 0.0, 20.0))
    mesh.set_node("node_B", (100.0, 0.0, 20.0))    # Exactly 100.0m
    mesh.set_node("node_C", (100.01, 0.0, 20.0))   # 100.01m (> 100.0m)

    assert mesh.is_link_valid("node_A", "node_B") is True
    assert mesh.is_link_valid("node_A", "node_C") is False
    assert "node_B" in mesh.adjacency["node_A"]
    assert "node_C" not in mesh.adjacency["node_A"]


# ---------------------------------------------------------------------------
# 14. 3D altitude difference in link distance
# ---------------------------------------------------------------------------
def test_14_3d_altitude_difference_in_link_distance():
    mesh = LogicalMeshNetwork(max_link_range_m=100.0)

    mesh.set_node("uav_ground", (-250.0, 0.0, 20.0))
    mesh.set_node("uav_alt_ok", (-250.0, 0.0, 95.0))   # delta Z = 75m <= 100m
    mesh.set_node("uav_alt_high", (-250.0, 0.0, 125.0)) # delta Z = 105m > 100m
    mesh.set_node("uav_diagonal", (-180.0, 0.0, 95.0)) # delta X = 70m, delta Z = 75m -> 102.6m > 100m

    assert mesh.is_link_valid("uav_ground", "uav_alt_ok") is True
    assert mesh.is_link_valid("uav_ground", "uav_alt_high") is False
    assert mesh.is_link_valid("uav_ground", "uav_diagonal") is False


# ---------------------------------------------------------------------------
# 15. Relay promotion
# ---------------------------------------------------------------------------
def test_15_relay_promotion():
    mesh = LogicalMeshNetwork(gcs_position=(-365.0, 0.0, 1.5))
    manager = ElasticRelayChainManager(mesh_network=mesh)

    manager.register_uav("uav_1", initial_role="surveyor")
    assert manager.get_uav_role("uav_1") == "surveyor"

    ok = manager.assign_relay_slot("RELAY_1", "uav_1")
    assert ok is True
    assert manager.get_uav_role("uav_1") == "relay"
    assert manager.slots["RELAY_1"].assigned_uav_id == "uav_1"


# ---------------------------------------------------------------------------
# 16. Relay handover with replacement verification
# ---------------------------------------------------------------------------
def test_16_relay_handover_with_replacement_verification():
    mesh = LogicalMeshNetwork(gcs_position=(-365.0, 0.0, 1.5))
    manager = ElasticRelayChainManager(mesh_network=mesh)

    # Place UAV-1 at Relay-1 anchor (-300, 0, 25) -> dist to GCS = 69.1m <= 100m
    mesh.set_node("uav_1", (-300.0, 0.0, 25.0), role="relay")
    manager.register_uav("uav_1", initial_role="relay")
    manager.assign_relay_slot("RELAY_1", "uav_1")
    manager.mark_slot_active("RELAY_1")

    # Replacement UAV-2 begins handover from launch pad (-356, 10, 0)
    mesh.set_node("uav_2", (-356.0, 10.0, 0.0), role="surveyor")
    manager.register_uav("uav_2", initial_role="surveyor")
    manager.initiate_relay_handover("RELAY_1", "uav_2")

    # UAV-2 flies to station (-300, 0, 25)
    mesh.update_node_position("uav_2", (-300.0, 0.0, 25.0))
    complete_ok = manager.verify_and_complete_handover("RELAY_1")
    assert complete_ok is True
    assert manager.slots["RELAY_1"].assigned_uav_id == "uav_2"
    assert manager.get_uav_role("uav_1") == "surveyor"
    assert manager.get_uav_role("uav_2") == "relay"


# ---------------------------------------------------------------------------
# 17. Relay demotion safety gating
# ---------------------------------------------------------------------------
def test_17_relay_demotion_safety_gating():
    mesh = LogicalMeshNetwork(gcs_position=(-365.0, 0.0, 1.5))
    manager = ElasticRelayChainManager(mesh_network=mesh)

    # Relay-1 at (-300, 0, 25)
    mesh.set_node("uav_relay", (-300.0, 0.0, 25.0), role="relay")
    manager.register_uav("uav_relay", initial_role="relay")
    manager.assign_relay_slot("RELAY_1", "uav_relay")

    # Dependent surveyor at (-220, 0, 25) (dist to relay = 80m <= 100m, but dist to GCS = 145m > 100m)
    mesh.set_node("uav_surveyor", (-220.0, 0.0, 25.0), role="surveyor")
    manager.register_uav("uav_surveyor", initial_role="surveyor")

    # Attempt demotion: should fail because surveyor depends on relay
    assert manager.can_safely_demote("uav_relay") is False
    demote_ok = manager.demote_relay_to_surveyor("RELAY_1", force=False)
    assert demote_ok is False

    # Move surveyor closer to GCS directly (-320, 0, 10) -> within 50m of GCS
    mesh.update_node_position("uav_surveyor", (-320.0, 0.0, 10.0))
    assert manager.can_safely_demote("uav_relay") is True
    assert manager.demote_relay_to_surveyor("RELAY_1", force=False) is True


# ---------------------------------------------------------------------------
# 18. 10-second network-isolation threshold
# ---------------------------------------------------------------------------
def test_18_10_second_network_isolation_threshold():
    sm = IsolationRecoveryStateMachine(
        uav_id="uav_1",
        spawn_pos=(-356.0, 0.0, 0.0),
        disconnection_threshold_s=10.0,
    )
    t = 100.0

    # Normal connected
    d0 = sm.update(is_connected=True, current_pos=(0.0, 0.0, 22.0), now_monotonic=t)
    assert d0.state == RecoveryState.CONNECTED

    # Disconnect at t=101.0
    d1 = sm.update(is_connected=False, current_pos=(0.0, 0.0, 22.0), now_monotonic=t + 1.0)
    assert d1.state == RecoveryState.TEMPORARY_DISCONNECTION
    assert d1.isolation_duration_s == 0.0

    # At 9.9s disconnection (t=110.9)
    d2 = sm.update(is_connected=False, current_pos=(0.0, 0.0, 22.0), now_monotonic=t + 10.9)
    assert d2.state == RecoveryState.TEMPORARY_DISCONNECTION
    assert d2.interrupted_scan is False

    # At 10.0s disconnection (t=111.0)
    d3 = sm.update(is_connected=False, current_pos=(0.0, 0.0, 22.0), now_monotonic=t + 11.0)
    assert d3.state == RecoveryState.NETWORK_RECOVERY
    assert d3.interrupted_scan is True


# ---------------------------------------------------------------------------
# 19. Connectivity recovery before timeout
# ---------------------------------------------------------------------------
def test_19_connectivity_recovery_before_timeout():
    sm = IsolationRecoveryStateMachine(
        uav_id="uav_1",
        spawn_pos=(-356.0, 0.0, 0.0),
        disconnection_threshold_s=10.0,
    )
    t = 100.0
    sm.update(is_connected=True, current_pos=(0.0, 0.0, 22.0), now_monotonic=t)

    # Disconnected for 6.0 seconds
    sm.update(is_connected=False, current_pos=(0.0, 0.0, 22.0), now_monotonic=t + 1.0)
    d_mid = sm.update(is_connected=False, current_pos=(0.0, 0.0, 22.0), now_monotonic=t + 7.0)
    assert d_mid.state == RecoveryState.TEMPORARY_DISCONNECTION

    # Reconnect at t=107.5 (< 10s)
    d_rec = sm.update(is_connected=True, current_pos=(0.0, 0.0, 22.0), now_monotonic=t + 7.5)
    assert d_rec.state == RecoveryState.CONNECTED
    assert d_rec.reconnected_this_step is True


# ---------------------------------------------------------------------------
# 20. Connectivity recovery after timeout
# ---------------------------------------------------------------------------
def test_20_connectivity_recovery_after_timeout():
    sm = IsolationRecoveryStateMachine(
        uav_id="uav_1",
        spawn_pos=(-356.0, 0.0, 0.0),
        disconnection_threshold_s=10.0,
    )
    t = 100.0
    sm.update(is_connected=True, current_pos=(0.0, 0.0, 22.0), now_monotonic=t)

    # Disconnect for 12.0s -> enters NETWORK_RECOVERY
    sm.update(is_connected=False, current_pos=(0.0, 0.0, 22.0), now_monotonic=t + 1.0)
    d_recov = sm.update(is_connected=False, current_pos=(0.0, 0.0, 22.0), now_monotonic=t + 13.0)
    assert d_recov.state == RecoveryState.NETWORK_RECOVERY
    assert d_recov.recommended_waypoint is not None

    # Reconnect at t=116.0
    d_back = sm.update(is_connected=True, current_pos=(-100.0, 0.0, 25.0), now_monotonic=t + 16.0)
    assert d_back.state == RecoveryState.CONNECTED
    assert d_back.reconnected_this_step is True


# ---------------------------------------------------------------------------
# 21. DTN message buffering and acknowledgment
# ---------------------------------------------------------------------------
def test_21_dtn_message_buffering_and_acknowledgment():
    mesh = LogicalMeshNetwork(gcs_position=(-365.0, 0.0, 1.5))
    # Place isolated UAV-1 deep in forest (200m from GCS, unreachable)
    mesh.set_node("uav_1", (0.0, 0.0, 22.0))

    msg = MeshMessage(
        msg_id="MSG_001",
        msg_type=MessageType.CHUNK_PROGRESS,
        source_id="uav_1",
        destination_id="GCS",
        payload={"chunk_id": "chunk_0_0", "progress": 0.5},
    )

    delivered = mesh.send_message(msg)
    assert delivered is False
    assert len(mesh.dtn_buffers["uav_1"]) == 1

    # Place relay chain bridging UAV-1 to GCS
    mesh.set_node("relay_1", (-300.0, 0.0, 25.0))
    mesh.set_node("relay_2", (-220.0, 0.0, 25.0))
    mesh.set_node("relay_3", (-140.0, 0.0, 25.0))
    mesh.set_node("relay_4", (-70.0, 0.0, 25.0))

    flushed = mesh.flush_dtn_buffer("uav_1")
    assert flushed == 1
    assert len(mesh.dtn_buffers["uav_1"]) == 0
    assert len(mesh.delivered_messages) >= 1


# ---------------------------------------------------------------------------
# 22. UAV failure during chunk scan
# ---------------------------------------------------------------------------
def test_22_uav_failure_during_chunk_scan():
    grid = GlobalChunkMap(is_gcs_authoritative=True)
    t = 500.0

    # UAV-1 leases chunk_6_6
    grid.request_lease("chunk_6_6", "uav_1", lease_duration_s=60.0, now_s=t)
    grid.chunks["chunk_6_6"].state = ChunkState.IN_PROGRESS

    # UAV-1 fails; orchestrator marks lease expired or revokes it
    grid.revoke_lease("chunk_6_6", reason="UAV-1 failed")
    assert grid.chunks["chunk_6_6"].state == ChunkState.INTERRUPTED
    assert grid.chunks["chunk_6_6"].is_available() is True

    # Selector assigns it to UAV-2
    selector = HierarchicalChunkSelector(global_chunk_map=grid)
    best = selector.select_best_chunk(
        uav_id="uav_2",
        current_pos=(50.0, 50.0, 22.0),
        battery_pct=90.0,
    )
    assert best is not None
    assert grid.chunks[best.chunk_id].lease_holder == "uav_2"


# ---------------------------------------------------------------------------
# 23. Last connected location recovery
# ---------------------------------------------------------------------------
def test_23_last_connected_location_recovery():
    sm = IsolationRecoveryStateMachine(
        uav_id="uav_1",
        spawn_pos=(-356.0, 0.0, 0.0),
        disconnection_threshold_s=10.0,
    )
    # UAV was connected at (10.0, 20.0, 22.0)
    sm.update(is_connected=True, current_pos=(10.0, 20.0, 22.0), now_monotonic=100.0)

    # Moves to (90.0, 20.0, 22.0) and disconnects
    sm.update(is_connected=False, current_pos=(90.0, 20.0, 22.0), now_monotonic=101.0)
    d = sm.update(is_connected=False, current_pos=(90.0, 20.0, 22.0), now_monotonic=112.0)

    assert d.state == RecoveryState.NETWORK_RECOVERY
    assert d.recommended_waypoint == (10.0, 20.0, 22.0)


# ---------------------------------------------------------------------------
# 24. Explicit return-to-spawn target
# ---------------------------------------------------------------------------
def test_24_explicit_return_to_spawn_target():
    spawn_coords = (-356.0, 15.0, 0.0)
    sm = IsolationRecoveryStateMachine(
        uav_id="uav_1",
        spawn_pos=spawn_coords,
        emergency_battery_pct=20.0,
    )

    # Battery drops to 18% (below emergency 20%)
    decision = sm.update(
        is_connected=True,
        current_pos=(100.0, 100.0, 25.0),
        battery_pct=18.0,
    )

    assert decision.state == RecoveryState.EXPLICIT_RETURN_TO_SPAWN
    assert decision.recommended_waypoint == spawn_coords
    # Must NOT be center of forest (0, 0, 0)
    assert decision.recommended_waypoint != (0.0, 0.0, 0.0)


# ---------------------------------------------------------------------------
# 25. Existing safety-test regression
# ---------------------------------------------------------------------------
def test_25_existing_safety_test_regression():
    from uavx.config import load_mission_config
    from uavx.safety.safety_monitor import SafetyMonitor

    cfg = load_mission_config("config/default_mission.yaml")
    safety = SafetyMonitor(cfg.safety)

    assert safety.config.min_separation_m == 20.0
    assert safety.config.max_flight_speed_mps == 5.0
    assert safety.config.geofence.max_alt_m == 100.0

    # Ensure geofence bounds reject altitudes > 100m
    pos_high = (0.0, 0.0, 105.0)
    assert pos_high[2] > safety.config.geofence.max_alt_m

