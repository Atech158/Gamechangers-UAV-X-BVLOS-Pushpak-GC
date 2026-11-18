"""
Node State Data Structures (Phase 3 Extensions).
Tracks per-node Data Mule buffers, RF jamming history, GPS fixes, and Isolation Mode state.
"""

from __future__ import annotations
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Set, Tuple

from uavx.mule.mule_protocol import DataMuleChunk, MuleTransferSession, GPSCoordinate
from uavx.mule.rf_resilience import JammingEvent
from uavx.mule.isolation_mode import IsolationModeState


@dataclass
class MuleNodeState:
    """
    Complete state representation of an autonomous mesh node supporting Phase 3 operations.
    """
    node_id: str = "UAV_1"
    
    # Data Mule Protocol
    mule_buffer: List[DataMuleChunk] = field(default_factory=list)
    """Local buffer of chunks received from data mules."""

    active_mule_sessions: Dict[str, MuleTransferSession] = field(default_factory=dict)
    """Active transfer sessions. Key: session_id, Value: MuleTransferSession."""

    mule_transfer_history: List[MuleTransferSession] = field(default_factory=list)
    """Completed/failed mule sessions (for post-mission analysis)."""

    last_gps_position: Optional[GPSCoordinate] = None
    """Most recent valid GPS fix (None if never locked)."""

    gps_lock_status: bool = False
    """True if current GPS fix is valid (HDOP < 5.0, accuracy < 10m)."""

    last_gps_update_s: float = 0.0
    """Timestamp of most recent GPS update attempt."""

    # RF Jamming Detection
    per_per_channel: Dict[int, float] = field(default_factory=lambda: {ch: 0.0 for ch in range(0, 84)})
    """Packet Error Rate per RF channel (0-83 channels in 2.4 GHz band)."""

    current_rf_channel: int = 76
    """Current operating channel (default 2.476 GHz = channel 76)."""

    jamming_events: List[JammingEvent] = field(default_factory=list)
    """History of detected jamming events."""

    channel_hop_count: int = 0
    """Total number of channel hops executed during mission."""

    rssi_per_neighbor: Dict[str, float] = field(default_factory=dict)
    """RSSI (dBm) to each neighbor. Updated every heartbeat."""

    # Isolation Mode
    isolation_state: IsolationModeState = field(default_factory=lambda: IsolationModeState(
        is_isolated=False,
        isolation_started_s=0.0,
        last_heartbeat_received_s=0.0,
        heartbeat_timeout_s=30.0,
        beacon_interval_hz=10,
        buffer_locked=False,
        solo_mode_packets_generated=0,
        incoming_mule_detected_at_s=None,
        isolation_duration_s=0.0
    ))
    """Current isolation mode state."""
