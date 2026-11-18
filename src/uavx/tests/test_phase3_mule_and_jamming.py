"""
Unit and Integration Test Suite for Phase 3 Data Mule Protocol & RF Jamming Resilience.
"""

import math
import pytest
import time
import zlib
from pathlib import Path

from uavx.mule.mule_protocol import (
    GPSCoordinate,
    DataMuleChunk,
    MuleTransferSession,
    DataMuleProtocol,
    detect_mule_proximity,
    initiate_mule_transfer_session,
    calculate_velocity_compensation,
    split_packet_into_chunks,
    send_chunk_window,
    resume_mule_transfer_session,
    finalize_mule_transfer,
)
from uavx.mule.rf_resilience import (
    JammingEvent,
    RFResilienceManager,
    monitor_packet_error_rate,
    detect_clear_channel,
    execute_channel_hop,
)
from uavx.mule.isolation_mode import (
    IsolationModeState,
    IsolationModeController,
    enter_isolation_mode,
    exit_isolation_mode,
    check_isolation_timeout,
)
from uavx.mule.orchestrator_mule_integration import Phase3OrchestratorIntegration
from uavx.relay.relay_manager import SwarmPacket


# ==============================================================================
# 1. PROXIMITY DETECTION & DOCKING TESTS
# ==============================================================================

def test_proximity_detection_hybrid_gates():
    """Verify both GPS (<= 20m) AND RSSI (>= -50 dBm) gates are required."""
    proto = DataMuleProtocol(node_id="UAV_1")
    now = 1000.0

    pos_self = GPSCoordinate(latitude=0.0, longitude=0.0, altitude_m=20.0, timestamp_s=now, accuracy_m=5.0, hdop=1.0)
    pos_near = GPSCoordinate(latitude=5.0, longitude=5.0, altitude_m=20.0, timestamp_s=now, accuracy_m=5.0, hdop=1.0)
    pos_far = GPSCoordinate(latitude=50.0, longitude=50.0, altitude_m=20.0, timestamp_s=now, accuracy_m=5.0, hdop=1.0)

    # 1. Both gates pass: dist ~ 7.07m (<= 20m) and RSSI = -45 dBm (>= -50 dBm)
    assert proto.detect_mule_proximity(pos_self, -45.0, "UAV_2", pos_near, now_s=now) is True

    # 2. GPS passes, but RSSI too weak (-55 dBm)
    proto_2 = DataMuleProtocol(node_id="UAV_1")
    assert proto_2.detect_mule_proximity(pos_self, -55.0, "UAV_2", pos_near, now_s=now) is False

    # 3. RSSI strong (-40 dBm), but GPS too far (~70.7m > 20m)
    proto_3 = DataMuleProtocol(node_id="UAV_1")
    assert proto_3.detect_mule_proximity(pos_self, -40.0, "UAV_2", pos_far, now_s=now) is False


def test_proximity_hysteresis():
    """Test docking hysteresis: requires RSSI < -55 dBm to undock once docked."""
    proto = DataMuleProtocol(node_id="UAV_1")
    now = 1000.0
    pos_self = GPSCoordinate(0.0, 0.0, 20.0, now, 5.0, 1.0)
    pos_target = GPSCoordinate(5.0, 5.0, 20.0, now, 5.0, 1.0)

    # Initial docking: RSSI = -48 dBm
    assert proto.detect_mule_proximity(pos_self, -48.0, "UAV_2", pos_target, now_s=now) is True
    assert "UAV_2" in proto.docked_neighbors

    # Slight degradation to -52 dBm: stays docked due to hysteresis (threshold drops to -55 dBm)
    assert proto.detect_mule_proximity(pos_self, -52.0, "UAV_2", pos_target, now_s=now) is True

    # Severe degradation to -58 dBm: undocks
    assert proto.detect_mule_proximity(pos_self, -58.0, "UAV_2", pos_target, now_s=now) is False
    assert "UAV_2" not in proto.docked_neighbors


def test_stale_data_rejection():
    """Verify stale GPS data (> 1.0s) is rejected immediately."""
    proto = DataMuleProtocol(node_id="UAV_1")
    now = 1000.0
    stale_pos = GPSCoordinate(0.0, 0.0, 20.0, timestamp_s=995.0, accuracy_m=5.0, hdop=1.0)
    fresh_pos = GPSCoordinate(2.0, 2.0, 20.0, timestamp_s=now, accuracy_m=5.0, hdop=1.0)

    assert proto.detect_mule_proximity(stale_pos, -40.0, "UAV_2", fresh_pos, now_s=now) is False


def test_velocity_compensation():
    """Test dynamic trigger radius adjustment based on closing velocity."""
    proto = DataMuleProtocol()
    t0 = 100.0
    t1 = 101.0
    pos_0 = GPSCoordinate(0.0, 0.0, 20.0, t0, 5.0, 1.0)
    pos_1 = GPSCoordinate(4.0, 0.0, 20.0, t1, 5.0, 1.0)  # 4 m/s closing velocity

    radius = proto.calculate_velocity_compensation(pos_0, pos_1, t0, t1)
    # baseline 10.0 + 4.0 * 1.5 = 16.0m
    assert radius == pytest.approx(16.0, abs=0.5)


# ==============================================================================
# 2. CHUNKED TRANSFER & RESUMPTION TESTS
# ==============================================================================

def test_split_packet_and_crc32():
    """Verify SwarmPacket split into 32-byte chunks with accurate CRC32."""
    proto = DataMuleProtocol(node_id="UAV_1")
    pkt = SwarmPacket(
        packet_id="PKT_POI_1_001",
        source_uav="UAV_1",
        poi_id="POI_1",
        priority=8,
        size_bytes=1024,
        created_at_s=100.0,
        poi_detection_epoch=98.0,
        sequence_num=1,
        hops=["UAV_1"]
    )

    chunks = proto.split_packet_into_chunks(pkt, chunk_size_bytes=32)
    assert len(chunks) > 0
    for idx, chunk in enumerate(chunks):
        assert chunk.packet_id == "PKT_POI_1_001"
        assert chunk.sequence_num == idx
        assert len(chunk.data) <= 32
        assert chunk.checksum_crc32 == (zlib.crc32(chunk.data) & 0xFFFFFFFF)


def test_sliding_window_transfer_and_pause_resume():
    """Test sliding window chunk transmission, pause on dropout, and checkpoint resumption."""
    proto = DataMuleProtocol(node_id="UAV_1")
    now = 1000.0
    pkt = SwarmPacket(
        packet_id="PKT_POI_2_001",
        source_uav="UAV_1",
        poi_id="POI_2",
        priority=9,
        size_bytes=256,
        created_at_s=now,
        sequence_num=1
    )

    session = proto.initiate_mule_transfer_session("UAV_1", "UAV_2", [pkt], now_s=now)
    assert session.transfer_status == "active"
    assert session.total_chunks > 0

    # Send window 1 (5 chunks)
    sent, acked = proto.send_chunk_window(session, window_size=5, now_s=now + 0.1)
    assert sent == min(5, session.total_chunks)
    assert session.last_ack_chunk_seq == sent - 1

    # Simulate RSSI dropout -> Pause session
    session.transfer_status = "paused"

    # Attempt send while paused -> 0 sent
    sent_paused, _ = proto.send_chunk_window(session, window_size=5, now_s=now + 0.5)
    assert sent_paused == 0

    # Resume session with matching mule
    resumed = proto.resume_mule_transfer_session(session.session_id, "UAV_2", now_s=now + 1.0)
    assert resumed is True
    assert session.transfer_status == "active"

    # Send remaining chunks until complete
    while session.chunks_transferred < session.total_chunks:
        proto.send_chunk_window(session, window_size=5, now_s=now + 1.5)

    assert session.chunks_transferred == session.total_chunks

    # Finalize
    finalized = proto.finalize_mule_transfer(session.session_id, now_s=now + 2.0)
    assert finalized is True
    assert session.session_id not in proto.active_mule_sessions
    assert len(proto.mule_transfer_history) == 1
    assert proto.mule_packets_transferred_count == 1


# ==============================================================================
# 3. RF JAMMING & CHANNEL HOPPING TESTS
# ==============================================================================

def test_per_monitoring_and_jamming_detection():
    """Test packet error rate calculation with EMA smoothing and severity classification."""
    rf = RFResilienceManager(node_id="UAV_1", default_channel=76, per_threshold_percent=30.0)

    # 1. Normal traffic: 10 sent, 10 received -> 0% PER
    per_0 = rf.monitor_packet_error_rate(10, 10, 76, now_s=100.0)
    assert per_0 == 0.0
    assert len(rf.jamming_events) == 0

    # 2. Medium loss: 10 sent, 5 received (50% instant loss) -> EMA = 0.7*0 + 0.3*50 = 15% (under 30%)
    per_1 = rf.monitor_packet_error_rate(10, 5, 76, now_s=101.0)
    assert per_1 == 15.0
    assert len(rf.jamming_events) == 0

    # 3. Sustained severe loss: 10 sent, 0 received (100% loss) -> EMA = 0.7*15 + 0.3*100 = 40.5% (> 30%)
    per_2 = rf.monitor_packet_error_rate(10, 0, 76, now_s=102.0)
    assert per_2 > 30.0
    assert len(rf.jamming_events) == 1
    assert rf.jamming_events[0].severity == "low"  # 30-50% is low


def test_clear_channel_scan_and_hop():
    """Test RF spectrum scanning and atomic channel hopping."""
    rf = RFResilienceManager(node_id="UAV_1", default_channel=76)
    rf.per_per_channel[76] = 60.0  # Jammed channel

    # Scan spectrum
    clear_channel = rf.detect_clear_channel()
    assert clear_channel != 76
    assert 0 <= clear_channel <= 83

    # Execute hop
    hop_success = rf.execute_channel_hop(clear_channel, reason="jamming", now_s=200.0)
    assert hop_success is True
    assert rf.current_rf_channel == clear_channel
    assert rf.channel_hop_count == 1
    assert clear_channel in rf.channels_used


# ==============================================================================
# 4. ISOLATION MODE TESTS
# ==============================================================================

def test_isolation_mode_timeout_and_entry_exit():
    """Test 30s timeout trigger, buffer locking, and clean recovery."""
    ctrl = IsolationModeController(node_id="UAV_3", heartbeat_timeout_s=30.0)
    ctrl.update_heartbeat_received(100.0)

    # At 29.0s (age = 29.0s <= 30.0s) -> should NOT isolate
    assert ctrl.check_isolation_timeout(129.0, heartbeat_timeout_s=30.0) is False

    # At 30.5s (age = 30.5s > 30.0s) -> should isolate
    assert ctrl.check_isolation_timeout(130.5, heartbeat_timeout_s=30.0) is True

    # Enter isolation
    ctrl.enter_isolation_mode(130.5)
    assert ctrl.isolation_state.is_isolated is True
    assert ctrl.isolation_state.buffer_locked is True
    assert ctrl.isolation_mode_enter_count == 1

    # Exit isolation on mule detection
    duration = ctrl.exit_isolation_mode(150.5, reason="mule_detected")
    assert duration == pytest.approx(20.0, abs=0.1)
    assert ctrl.isolation_state.is_isolated is False
    assert ctrl.isolation_state.buffer_locked is False
    assert ctrl.isolation_exit_reason_distribution.get("mule_detected") == 1


# ==============================================================================
# 5. PHASE 3 INTEGRATION TEST
# ==============================================================================

def test_phase3_orchestrator_tick_integration():
    """Verify Phase 3 integration tick executes all subroutines cleanly in sequence."""
    integ = Phase3OrchestratorIntegration(node_id="GCS")
    now = 1000.0

    # Register positions and RSSI
    integ.update_gps("GCS", 0.0, 0.0, 2.0, now)
    integ.update_gps("UAV_1", 2.0, 2.0, 15.0, now)
    integ.update_rssi("GCS", "UAV_1", -45.0)

    active_sessions, pkts_transferred, jamming_events = integ.execute_phase3_mule_and_jamming_tick(now)
    assert active_sessions >= 0
    assert pkts_transferred >= 0
    assert jamming_events >= 0
    assert integ.phase3_ticks_executed == 1
