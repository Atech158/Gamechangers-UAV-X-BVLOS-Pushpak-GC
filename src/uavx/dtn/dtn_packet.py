"""
DTN Packet and Acknowledgement Data Structures for UAVX Swarm.
Stage 2 Delay-Tolerant Networking (DTN) Architecture.
"""

from __future__ import annotations
from dataclasses import dataclass, field
from typing import Dict, Any, Optional


@dataclass
class DTNPacket:
    """
    Store-and-forward packet stored in local UAV buffers during RF isolation.
    """
    packet_id: str
    """Unique packet identifier (e.g., 'PKT_UAV1_12345')."""

    source_uav_id: str
    """UAV that originally captured the telemetry/sensor data."""

    destination_id: str = "GCS"
    """Target recipient ID (typically 'GCS')."""

    payload_type: str = "TELEMETRY"
    """Type of payload: 'TELEMETRY', 'POI_IMAGE', 'LOG_CHUNK'."""

    payload_data: dict = field(default_factory=dict)
    """Serialized payload contents."""

    created_at_s: float = 0.0
    """Absolute timestamp when packet was generated (time.time())."""

    hop_count: int = 0
    """Number of relay hops traversed so far (starts at 0)."""

    ttl_s: float = 300.0
    """Time-to-live in seconds. Packets older than TTL are dropped."""


@dataclass
class DTNAcknowledgement:
    """
    End-to-end acknowledgement packet confirming delivery to GCS.
    """
    ack_id: str
    """Unique ACK identifier."""

    packet_id: str
    """The packet_id being acknowledged."""

    acknowledged_by: str = "GCS"
    """Node ID that processed and accepted the packet (GCS or active Relay)."""

    timestamp_s: float = 0.0
    """Absolute timestamp of acknowledgement emission."""
