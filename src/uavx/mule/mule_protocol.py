"""
Data Mule Protocol Module (Phase 3 in PUSHPAK Grand Challenge Stage 2).
Implements physical packet transfer via aerial rendezvous, chunking, and checkpoint recovery.
"""

from __future__ import annotations
import json
import logging
import math
import time
import zlib
from dataclasses import dataclass, field, asdict
from typing import Dict, List, Optional, Tuple, Any, Set

from uavx.relay.relay_manager import SwarmPacket


logger = logging.getLogger(__name__)


@dataclass
class GPSCoordinate:
    """
    3D GPS position from NEO-6M. All values in meters (locally projected).
    
    CAUTION: NEO-6M multi-path error ±2-3m. Use in conjunction with nRF24L01+ RSSI
    for true proximity confirmation (≥ -50 dBm = within 5m micro-docking range).
    """
    latitude: float
    """Latitude in degrees (WGS84) or locally projected north-offset in meters."""
    
    longitude: float
    """Longitude in degrees (WGS84) or locally projected east-offset in meters."""
    
    altitude_m: float
    """Altitude above sea level or ground (meters)."""
    
    timestamp_s: float
    """Absolute timestamp when GPS fix acquired (time.time())."""
    
    accuracy_m: float
    """Estimated horizontal accuracy (95% CEP, meters). Typically 5-10m."""
    
    hdop: float
    """Horizontal Dilution of Precision. Lower = better. Used to filter poor fixes."""
    
    def distance_to(self, other: 'GPSCoordinate') -> float:
        """
        Euclidean 3D distance to another GPS point (meters).
        Uses simple Euclidean approximation (valid for short ranges << 1 km).
        """
        return float(math.sqrt(
            (self.latitude - other.latitude)**2 +
            (self.longitude - other.longitude)**2 +
            (self.altitude_m - other.altitude_m)**2
        ))


@dataclass
class DataMuleChunk:
    """
    32-byte chunk of a data mule transfer. Enables resumable synchronization.
    
    LIFECYCLE:
    1. Source node: Splits SwarmPacket into 32-byte chunks
    2. Mule node: Receives chunks, acknowledges each, stores to local buffer
    3. Docking: If connection drops, next mule rendezvous resumes from last ACK
    4. Delivery: After all chunks received, reconstructs packet
    """
    chunk_id: str
    """Unique chunk identifier. Format: f'CHUNK_{packet_id}_{seq:05d}'."""
    
    packet_id: str
    """Parent SwarmPacket ID (for reconstruction)."""
    
    sequence_num: int
    """Chunk sequence within packet (0, 1, 2, ...)."""
    
    data: bytes
    """32-byte payload (or < 32 for final chunk)."""
    
    checksum_crc32: int
    """CRC32 checksum of data (for integrity verification)."""
    
    source_node_id: str
    """Originating node ID (surveyor)."""
    
    mule_node_id: str
    """Data mule that transported this chunk."""
    
    created_at_s: float
    """Timestamp when chunk created."""
    
    transferred_at_s: Optional[float] = None
    """Timestamp when successfully transferred to mule."""


@dataclass
class MuleTransferSession:
    """
    Active data mule transfer session between two nodes (source <-> mule).
    
    LIFECYCLE:
    1. Initiator: Detects mule proximity (RSSI ≥ -50 dBm, distance ≤ 10m/20m)
    2. Handshake: Negotiate packet list, chunk count, estimated transfer time
    3. Streaming: Send chunks in sliding-window fashion with ACKs
    4. Checkpoint: Track last acknowledged chunk offset for resume capability
    5. Completion: Mule commits chunks to buffer, closes session
    """
    session_id: str
    """Unique session ID. Format: f'MULE_{initiator}_{mule}_{timestamp}'."""
    
    initiator_node_id: str
    """Node initiating mule transfer (typically source with buffered packets)."""
    
    mule_node_id: str
    """Data mule node receiving the transfer."""
    
    packets_to_transfer: List[str]
    """List of packet_ids queued for this mule session."""
    
    total_chunks: int
    """Total number of 32-byte chunks across all packets."""
    
    chunks_transferred: int = 0
    """Number of chunks successfully transferred and ACK'd."""
    
    last_ack_chunk_seq: int = -1
    """Sequence number of last acknowledged chunk (for resume)."""
    
    mule_proximity_history: List[Tuple[float, float, float]] = field(default_factory=list)
    """(timestamp_s, rssi_dbm, distance_m) tuples during session."""
    
    session_start_s: float = 0.0
    """Timestamp when proximity first detected."""
    
    session_end_s: Optional[float] = None
    """Timestamp when session closed (None if active)."""
    
    transfer_status: str = "active"
    """'active', 'paused', 'completed', 'failed'."""
    
    estimated_completion_s: float = 0.0
    """ETA based on current chunk transfer rate."""


class DataMuleProtocol:
    """
    Core engine managing Data Mule proximity detection, chunked sliding-window transfers,
    and checkpoint-resumable state machines.
    """

    def __init__(self, node_id: str = "GCS"):
        self.node_id = node_id
        self.active_mule_sessions: Dict[str, MuleTransferSession] = {}
        self.mule_transfer_history: List[MuleTransferSession] = []
        self.mule_buffer: List[DataMuleChunk] = []
        self.session_chunks: Dict[str, List[DataMuleChunk]] = {}
        self.session_packets_raw: Dict[str, List[SwarmPacket]] = {}
        self.docked_neighbors: Set[str] = set()

        # Metrics
        self.mule_sessions_initiated: int = 0
        self.mule_sessions_completed: int = 0
        self.mule_sessions_failed: int = 0
        self.mule_packets_transferred_count: int = 0
        self.mule_transfer_duration_s: float = 0.0
        self.mule_transfer_duration_max_s: float = 0.0
        self.mule_resume_count: int = 0

    def detect_mule_proximity(
        self,
        local_gps: GPSCoordinate,
        rssi_to_neighbor: float,
        neighbor_node_id: str,
        neighbor_gps: Optional[GPSCoordinate] = None,
        now_s: Optional[float] = None
    ) -> bool:
        """
        Detect if a neighbor node is in proximity range for data mule transfer.
        
        HYBRID PROXIMITY GATE:
        - Coarse gate (GPS): distance ≤ 20m
        - Micro-docking gate (RSSI): ≥ -50 dBm (typical 5m range)
        - Return True ONLY if BOTH gates satisfied (belt-and-suspenders)
        """
        if now_s is None:
            now_s = time.time()

        # Stale data check (> 1.0s)
        if abs(now_s - local_gps.timestamp_s) > 1.0:
            logger.warning("[MULE] Stale local GPS fix (age=%.2fs > 1.0s). Proximity rejected.", now_s - local_gps.timestamp_s)
            return False

        if neighbor_gps is not None and abs(now_s - neighbor_gps.timestamp_s) > 1.0:
            logger.warning("[MULE] Stale neighbor GPS fix (age=%.2fs > 1.0s). Proximity rejected.", now_s - neighbor_gps.timestamp_s)
            return False

        # Calculate distance
        if neighbor_gps is not None:
            dist_m = local_gps.distance_to(neighbor_gps)
        else:
            dist_m = 0.0

        # Hysteresis thresholds
        is_currently_docked = neighbor_node_id in self.docked_neighbors
        rssi_threshold = -55.0 if is_currently_docked else -50.0
        gps_threshold = 25.0 if is_currently_docked else 20.0

        gps_pass = (neighbor_gps is None) or (dist_m <= gps_threshold)
        rssi_pass = (rssi_to_neighbor >= rssi_threshold)

        if gps_pass and rssi_pass:
            self.docked_neighbors.add(neighbor_node_id)
            logger.info("[MULE] Proximity confirmed with %s (RSSI=%.1fdBm, Dist=%.1fm)", neighbor_node_id, rssi_to_neighbor, dist_m)
            return True
        else:
            if is_currently_docked:
                self.docked_neighbors.discard(neighbor_node_id)
            logger.debug("[MULE] Proximity gate failed for %s (GPS pass=%s, RSSI pass=%s, Dist=%.1fm, RSSI=%.1fdBm)",
                         neighbor_node_id, gps_pass, rssi_pass, dist_m, rssi_to_neighbor)
            return False

    def initiate_mule_transfer_session(
        self,
        local_node_id: str,
        mule_node_id: str,
        packets_to_transfer: List[SwarmPacket],
        now_s: Optional[float] = None
    ) -> MuleTransferSession:
        """
        Initiate a data mule transfer session between source and mule.
        """
        if now_s is None:
            now_s = time.time()

        session_id = f"MULE_{local_node_id}_{mule_node_id}_{int(now_s * 1000) % 100000}"

        all_chunks: List[DataMuleChunk] = []
        packet_ids: List[str] = []
        for pkt in packets_to_transfer:
            packet_ids.append(pkt.packet_id)
            chunks = self.split_packet_into_chunks(pkt)
            for c in chunks:
                c.mule_node_id = mule_node_id
            all_chunks.extend(chunks)

        total_chunks = len(all_chunks)
        # 50 kbps practical throughput = 6250 bytes/s
        transfer_bytes = total_chunks * 32
        est_duration_s = (transfer_bytes / 6250.0) + (total_chunks * 0.005) + 0.5
        est_completion_s = now_s + est_duration_s

        session = MuleTransferSession(
            session_id=session_id,
            initiator_node_id=local_node_id,
            mule_node_id=mule_node_id,
            packets_to_transfer=packet_ids,
            total_chunks=total_chunks,
            chunks_transferred=0,
            last_ack_chunk_seq=-1,
            mule_proximity_history=[],
            session_start_s=now_s,
            session_end_s=None,
            transfer_status="active",
            estimated_completion_s=est_completion_s
        )

        self.active_mule_sessions[session_id] = session
        self.session_chunks[session_id] = all_chunks
        self.session_packets_raw[session_id] = list(packets_to_transfer)
        self.mule_sessions_initiated += 1

        logger.info("[MULE] Session %s initiated (%s -> %s, pkts=%d, chunks=%d, ETA=%.2fs)",
                    session_id, local_node_id, mule_node_id, len(packet_ids), total_chunks, est_duration_s)
        return session

    def calculate_velocity_compensation(
        self,
        prev_gps: GPSCoordinate,
        curr_gps: GPSCoordinate,
        prev_timestamp_s: float,
        curr_timestamp_s: float
    ) -> float:
        """
        Calculate closing velocity and adjust proximity trigger radius.
        """
        dt = max(curr_timestamp_s - prev_timestamp_s, 1e-4)
        dist_moved = prev_gps.distance_to(curr_gps)
        closing_velocity = dist_moved / dt

        baseline_radius = 10.0
        safety_factor = 1.5
        adjusted_radius = baseline_radius + max(0.0, closing_velocity * safety_factor)
        clamped_radius = max(5.0, min(30.0, adjusted_radius))

        logger.debug("[MULE] Velocity compensation: vel=%.2fm/s -> radius=%.2fm", closing_velocity, clamped_radius)
        return clamped_radius

    def split_packet_into_chunks(
        self,
        packet: SwarmPacket,
        chunk_size_bytes: int = 32
    ) -> List[DataMuleChunk]:
        """
        Split a SwarmPacket into fixed-size chunks for reliable transfer.
        """
        payload_dict = {
            "packet_id": packet.packet_id,
            "source_uav": packet.source_uav,
            "poi_id": packet.poi_id,
            "priority": packet.priority,
            "size_bytes": packet.size_bytes,
            "created_at_s": packet.created_at_s,
            "poi_detection_epoch": packet.poi_detection_epoch,
            "sequence_num": packet.sequence_num,
            "hops": packet.hops,
        }
        raw_bytes = json.dumps(payload_dict).encode("utf-8")
        total_len = len(raw_bytes)
        
        chunks: List[DataMuleChunk] = []
        seq = 0
        offset = 0
        while offset < total_len:
            slice_data = raw_bytes[offset:offset + chunk_size_bytes]
            crc = zlib.crc32(slice_data) & 0xFFFFFFFF
            chunk = DataMuleChunk(
                chunk_id=f"CHUNK_{packet.packet_id}_{seq:05d}",
                packet_id=packet.packet_id,
                sequence_num=seq,
                data=slice_data,
                checksum_crc32=crc,
                source_node_id=packet.source_uav,
                mule_node_id="",
                created_at_s=time.time(),
                transferred_at_s=None
            )
            chunks.append(chunk)
            offset += chunk_size_bytes
            seq += 1

        logger.debug("[MULE] Split packet %s (%d bytes) into %d chunks", packet.packet_id, total_len, len(chunks))
        return chunks

    def send_chunk_window(
        self,
        session: MuleTransferSession,
        window_size: int = 5,
        now_s: Optional[float] = None
    ) -> Tuple[int, int]:
        """
        Send a sliding-window of chunks in current mule transfer session.
        """
        if now_s is None:
            now_s = time.time()

        if session.transfer_status != "active":
            return (0, session.chunks_transferred)

        chunks = self.session_chunks.get(session.session_id, [])
        start_idx = session.last_ack_chunk_seq + 1
        if start_idx >= len(chunks):
            return (0, session.chunks_transferred)

        end_idx = min(start_idx + window_size, len(chunks))
        chunks_sent = 0
        for i in range(start_idx, end_idx):
            chunk = chunks[i]
            chunk.transferred_at_s = now_s
            self.mule_buffer.append(chunk)
            chunks_sent += 1
            session.last_ack_chunk_seq = i
            session.chunks_transferred += 1

        logger.debug("[MULE] Transmitted window of %d chunks for session %s (progress: %d/%d)",
                     chunks_sent, session.session_id, session.chunks_transferred, session.total_chunks)
        return (chunks_sent, session.chunks_transferred)

    def resume_mule_transfer_session(
        self,
        session_id: str,
        mule_node_id: str,
        now_s: Optional[float] = None
    ) -> bool:
        """
        Resume a paused mule transfer session when data mule returns to proximity.
        """
        if now_s is None:
            now_s = time.time()

        session = self.active_mule_sessions.get(session_id)
        if session is None:
            logger.warning("[MULE] Cannot resume session %s: not found", session_id)
            return False

        if session.transfer_status != "paused":
            logger.warning("[MULE] Session %s not in paused state (status=%s)", session_id, session.transfer_status)
            return False

        if session.mule_node_id != mule_node_id:
            logger.warning("[MULE] Mule node mismatch for session %s (expected %s, got %s)",
                           session_id, session.mule_node_id, mule_node_id)
            return False

        session.transfer_status = "active"
        self.mule_resume_count += 1
        logger.info("[MULE] Session %s resumed with mule %s from chunk seq %d",
                    session_id, mule_node_id, session.last_ack_chunk_seq)
        return True

    def finalize_mule_transfer(
        self,
        session_id: str,
        now_s: Optional[float] = None
    ) -> bool:
        """
        Finalize a completed data mule transfer session with strict CRC32 validation.
        """
        if now_s is None:
            now_s = time.time()

        session = self.active_mule_sessions.get(session_id)
        if session is None:
            logger.error("[MULE] Cannot finalize session %s: not found", session_id)
            return False

        chunks = self.session_chunks.get(session_id, [])
        if session.chunks_transferred < session.total_chunks or len(chunks) != session.total_chunks:
            logger.error("[MULE] Finalize failed: chunk count mismatch (%d transferred of %d total)",
                         session.chunks_transferred, session.total_chunks)
            session.transfer_status = "failed"
            self.mule_sessions_failed += 1
            return False

        # Validate CRC32 for every chunk
        for c in chunks:
            expected_crc = zlib.crc32(c.data) & 0xFFFFFFFF
            if c.checksum_crc32 != expected_crc:
                logger.error("[MULE] Chunk %s CRC32 mismatch (expected %d, got %d)", c.chunk_id, expected_crc, c.checksum_crc32)
                session.transfer_status = "failed"
                self.mule_sessions_failed += 1
                return False

        duration = max(0.0, now_s - session.session_start_s)
        session.session_end_s = now_s
        session.transfer_status = "completed"

        # Record metrics
        pkts_recovered = len(session.packets_to_transfer)
        self.mule_packets_transferred_count += pkts_recovered
        self.mule_transfer_duration_s += duration
        self.mule_transfer_duration_max_s = max(self.mule_transfer_duration_max_s, duration)
        self.mule_sessions_completed += 1

        # Move to history
        self.mule_transfer_history.append(session)
        del self.active_mule_sessions[session_id]

        logger.info("[MULE] Session %s successfully completed (%d pkts recovered in %.2fs)",
                    session_id, pkts_recovered, duration)
        return True


# Global default instance for convenience
_default_protocol = DataMuleProtocol()

def detect_mule_proximity(
    local_gps: GPSCoordinate,
    rssi_to_neighbor: float,
    neighbor_node_id: str,
    neighbor_gps: Optional[GPSCoordinate] = None,
    now_s: Optional[float] = None
) -> bool:
    return _default_protocol.detect_mule_proximity(local_gps, rssi_to_neighbor, neighbor_node_id, neighbor_gps, now_s)

def initiate_mule_transfer_session(
    local_node_id: str,
    mule_node_id: str,
    packets_to_transfer: List[SwarmPacket],
    now_s: Optional[float] = None
) -> MuleTransferSession:
    return _default_protocol.initiate_mule_transfer_session(local_node_id, mule_node_id, packets_to_transfer, now_s)

def calculate_velocity_compensation(
    prev_gps: GPSCoordinate,
    curr_gps: GPSCoordinate,
    prev_timestamp_s: float,
    curr_timestamp_s: float
) -> float:
    return _default_protocol.calculate_velocity_compensation(prev_gps, curr_gps, prev_timestamp_s, curr_timestamp_s)

def split_packet_into_chunks(
    packet: SwarmPacket,
    chunk_size_bytes: int = 32
) -> List[DataMuleChunk]:
    return _default_protocol.split_packet_into_chunks(packet, chunk_size_bytes)

def send_chunk_window(
    session: MuleTransferSession,
    window_size: int = 5,
    now_s: Optional[float] = None
) -> Tuple[int, int]:
    return _default_protocol.send_chunk_window(session, window_size, now_s)

def resume_mule_transfer_session(
    session_id: str,
    mule_node_id: str,
    now_s: Optional[float] = None
) -> bool:
    return _default_protocol.resume_mule_transfer_session(session_id, mule_node_id, now_s)

def finalize_mule_transfer(
    session_id: str,
    now_s: Optional[float] = None
) -> bool:
    return _default_protocol.finalize_mule_transfer(session_id, now_s)
