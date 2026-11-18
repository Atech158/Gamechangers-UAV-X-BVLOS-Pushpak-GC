"""
Orchestrator Mule Integration Module (Phase 3 in PUSHPAK Grand Challenge Stage 2).
Integrates Data Mule aerial rendezvous, RF jamming resilience, and Solo Mode into the main loop.
"""

from __future__ import annotations
import logging
import time
from typing import Dict, List, Optional, Tuple, Any

from uavx.mule.mule_protocol import (
    DataMuleProtocol,
    GPSCoordinate,
    MuleTransferSession,
    DataMuleChunk
)
from uavx.mule.rf_resilience import RFResilienceManager, JammingEvent
from uavx.mule.isolation_mode import IsolationModeController


logger = logging.getLogger(__name__)


class Phase3OrchestratorIntegration:
    """
    Coordinator executing Phase 3 main loop ticks across all swarm nodes.
    """

    def __init__(
        self,
        node_id: str = "GCS",
        default_channel: int = 76,
        heartbeat_timeout_s: float = 30.0,
        per_threshold_percent: float = 30.0
    ):
        self.node_id = node_id
        self.mule_protocol = DataMuleProtocol(node_id=node_id)
        self.rf_resilience = RFResilienceManager(
            node_id=node_id,
            default_channel=default_channel,
            per_threshold_percent=per_threshold_percent
        )
        self.isolation_controller = IsolationModeController(
            node_id=node_id,
            heartbeat_timeout_s=heartbeat_timeout_s
        )

        # Node GPS & RSSI state registry
        self.node_gps: Dict[str, GPSCoordinate] = {}
        self.node_rssi: Dict[str, Dict[str, float]] = {}  # {node_a: {node_b: rssi_dbm}}
        self.node_sent_pkts: Dict[int, int] = {ch: 0 for ch in range(0, 84)}
        self.node_recv_pkts: Dict[int, int] = {ch: 0 for ch in range(0, 84)}

        # Metrics
        self.mule_sessions_active_count: int = 0
        self.mule_packets_transferred_total: int = 0
        self.jamming_events_detected_total: int = 0
        self.phase3_ticks_executed: int = 0

    def update_gps(self, node_id: str, lat: float, lon: float, alt_m: float, now_s: Optional[float] = None) -> None:
        """Record latest GPS coordinate for a node."""
        if now_s is None:
            now_s = time.time()
        self.node_gps[node_id] = GPSCoordinate(
            latitude=lat,
            longitude=lon,
            altitude_m=alt_m,
            timestamp_s=now_s,
            accuracy_m=5.0,
            hdop=1.2
        )

    def update_rssi(self, node_a: str, node_b: str, rssi_dbm: float) -> None:
        """Record latest inter-node RSSI reading."""
        if node_a not in self.node_rssi:
            self.node_rssi[node_a] = {}
        self.node_rssi[node_a][node_b] = rssi_dbm

    def execute_phase3_mule_and_jamming_tick(
        self,
        now_s: float
    ) -> Tuple[int, int, int]:
        """
        Execute one Phase 3 tick: mule rendezvous, jamming detection, isolation checks.
        """
        self.phase3_ticks_executed += 1

        # 1. CHECK ISOLATION TIMEOUT (HIGH PRIORITY)
        if self.isolation_controller.check_isolation_timeout(now_s):
            self.isolation_controller.enter_isolation_mode(now_s)

        is_isolated = self.isolation_controller.isolation_state.is_isolated

        # 2. IF ISOLATED:
        if is_isolated:
            self.isolation_controller.beacon_transmissions_during_isolation += 1
            # Scan for incoming data mule
            local_gps = self.node_gps.get(self.node_id)
            if local_gps:
                for neighbor_id, rssi in self.node_rssi.get(self.node_id, {}).items():
                    neighbor_gps = self.node_gps.get(neighbor_id)
                    if self.mule_protocol.detect_mule_proximity(local_gps, rssi, neighbor_id, neighbor_gps, now_s):
                        self.isolation_controller.isolation_state.incoming_mule_detected_at_s = now_s
                        self.isolation_controller.exit_isolation_mode(now_s, reason="mule_detected")
                        break

        # 3. IF NOT ISOLATED:
        else:
            local_gps = self.node_gps.get(self.node_id)
            if local_gps:
                # Check proximity with all neighbors
                for neighbor_id, rssi in self.node_rssi.get(self.node_id, {}).items():
                    neighbor_gps = self.node_gps.get(neighbor_id)
                    is_prox = self.mule_protocol.detect_mule_proximity(local_gps, rssi, neighbor_id, neighbor_gps, now_s)
                    
                    # Handle paused sessions for returning mules
                    for s_id, session in list(self.mule_protocol.active_mule_sessions.items()):
                        if session.mule_node_id == neighbor_id and session.transfer_status == "paused" and is_prox:
                            self.mule_protocol.resume_mule_transfer_session(s_id, neighbor_id, now_s)

            # Stream active sessions
            for s_id, session in list(self.mule_protocol.active_mule_sessions.items()):
                if session.transfer_status == "active":
                    # Check if RSSI still valid
                    neighbor_rssi = self.node_rssi.get(self.node_id, {}).get(session.mule_node_id, -60.0)
                    if neighbor_rssi < -55.0:
                        session.transfer_status = "paused"
                        logger.info("[MULE] Session %s paused: RSSI dropped to %.1fdBm", s_id, neighbor_rssi)
                    else:
                        self.mule_protocol.send_chunk_window(session, window_size=5, now_s=now_s)

        # 4. JAMMING DETECTION & RECOVERY
        cur_ch = self.rf_resilience.current_rf_channel
        sent = self.node_sent_pkts.get(cur_ch, 10)
        recv = self.node_recv_pkts.get(cur_ch, 10)
        per = self.rf_resilience.monitor_packet_error_rate(sent, recv, cur_ch, now_s)

        if per > self.rf_resilience.per_threshold_percent:
            clear_ch = self.rf_resilience.detect_clear_channel()
            self.rf_resilience.execute_channel_hop(clear_ch, reason="jamming", now_s=now_s)

        # 5. MULE TRANSFER FINALIZATION
        for s_id, session in list(self.mule_protocol.active_mule_sessions.items()):
            if session.transfer_status == "active" and session.chunks_transferred >= session.total_chunks:
                self.mule_protocol.finalize_mule_transfer(s_id, now_s=now_s)

        self.mule_sessions_active_count = len(self.mule_protocol.active_mule_sessions)
        self.mule_packets_transferred_total = self.mule_protocol.mule_packets_transferred_count
        self.jamming_events_detected_total = len(self.rf_resilience.jamming_events)

        logger.debug("[PHASE 3] Tick complete: active_sessions=%d, pkts_transferred=%d, jamming_events=%d",
                     self.mule_sessions_active_count, self.mule_packets_transferred_total, self.jamming_events_detected_total)

        return (
            self.mule_sessions_active_count,
            self.mule_packets_transferred_total,
            self.jamming_events_detected_total
        )


# Global default coordinator
_default_orchestrator_integration = Phase3OrchestratorIntegration()

def execute_phase3_mule_and_jamming_tick(now_s: float) -> Tuple[int, int, int]:
    return _default_orchestrator_integration.execute_phase3_mule_and_jamming_tick(now_s)
