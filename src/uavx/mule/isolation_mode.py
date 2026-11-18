"""
Isolation Mode & Solo Operation Module (Phase 3 in PUSHPAK Grand Challenge Stage 2).
Manages autonomous Solo Mode, local buffer locking, 10 Hz beaconing, and recovery.
"""

from __future__ import annotations
import logging
import time
from dataclasses import dataclass, field
from typing import Dict, Optional


logger = logging.getLogger(__name__)


@dataclass
class IsolationModeState:
    """
    Autonomous state for isolated nodes (no heartbeat, no GPS locks, no neighbors).
    
    LIFECYCLE:
    1. Trigger: No neighbor heartbeats + no valid GPS + no relay links for 30s
    2. Entry: Transition to Solo Mode, lock buffer, enable beaconing
    3. Solo: Beacon periodically (10Hz), scan for data mules, store-only operation
    4. Exit: Detect incoming data mule (RSSI ≥ -50 dBm) or mesh restored
    """
    is_isolated: bool = False
    """True if node is in Solo Mode."""
    
    isolation_started_s: float = 0.0
    """Timestamp when isolation mode activated."""
    
    last_heartbeat_received_s: float = 0.0
    """Timestamp of last valid neighbor heartbeat."""
    
    heartbeat_timeout_s: float = 30.0
    """Timeout threshold (30.0 seconds) before isolation declared."""
    
    beacon_interval_hz: int = 10
    """Beacon transmission frequency in Solo Mode (10 Hz = 0.1s interval)."""
    
    buffer_locked: bool = False
    """True = buffer not accepting new packets, write-protecting against loss."""
    
    solo_mode_packets_generated: int = 0
    """Packets created while isolated (typically 0, but may occur)."""
    
    incoming_mule_detected_at_s: Optional[float] = None
    """Timestamp when data mule proximity first detected during isolation."""
    
    isolation_duration_s: float = 0.0
    """Total isolation duration (current time - started, or recovery time - started)."""


class IsolationModeController:
    """
    State machine controller for autonomous isolation and Solo Mode operations.
    """

    def __init__(self, node_id: str = "UAV_1", heartbeat_timeout_s: float = 30.0):
        self.node_id = node_id
        self.isolation_state = IsolationModeState(
            is_isolated=False,
            isolation_started_s=0.0,
            last_heartbeat_received_s=0.0,
            heartbeat_timeout_s=heartbeat_timeout_s,
            beacon_interval_hz=10,
            buffer_locked=False,
            solo_mode_packets_generated=0,
            incoming_mule_detected_at_s=None,
            isolation_duration_s=0.0
        )

        # Metrics
        self.isolation_mode_enter_count: int = 0
        self.isolation_mode_exit_count: int = 0
        self.total_isolation_duration_s: float = 0.0
        self.max_isolation_duration_s: float = 0.0
        self.isolation_exit_reason_distribution: Dict[str, int] = {}
        self.beacon_transmissions_during_isolation: int = 0
        self._warned_timeout: bool = False

    def enter_isolation_mode(self, now_s: float) -> None:
        """
        Transition node to Solo Mode: autonomous, buffer-locked, beaconing.
        """
        self.isolation_state.is_isolated = True
        self.isolation_state.isolation_started_s = now_s
        self.isolation_state.buffer_locked = True
        self.isolation_mode_enter_count += 1
        self._warned_timeout = False

        logger.info("[ISOLATION] %s entered Solo Mode at T=%.2fs (buffer locked, 10 Hz beaconing started)",
                    self.node_id, now_s)
        logger.warning("[ISOLATION] Beacon transmissions active (10 Hz broadcast advertisement)")

    def exit_isolation_mode(self, now_s: float, reason: str = "mesh_restored") -> float:
        """
        Exit Solo Mode and resume normal mesh operations.
        """
        duration = max(0.0, now_s - self.isolation_state.isolation_started_s)
        self.isolation_state.buffer_locked = False
        self.isolation_state.is_isolated = False
        self.isolation_state.isolation_duration_s = duration

        self.isolation_mode_exit_count += 1
        self.total_isolation_duration_s += duration
        self.max_isolation_duration_s = max(self.max_isolation_duration_s, duration)
        self.isolation_exit_reason_distribution[reason] = (
            self.isolation_exit_reason_distribution.get(reason, 0) + 1
        )
        self._warned_timeout = False

        logger.info("[ISOLATION] %s exited Solo Mode (Reason: %s, Duration: %.2fs)",
                    self.node_id, reason, duration)
        logger.debug("[ISOLATION] Buffer unlocked, Phase 1 & 2 operations resumed")
        return duration

    def check_isolation_timeout(self, now_s: float, heartbeat_timeout_s: float = 30.0) -> bool:
        """
        Check if isolation timeout threshold has been exceeded.
        """
        if self.isolation_state.is_isolated:
            return False

        age_s = now_s - self.isolation_state.last_heartbeat_received_s
        if age_s > heartbeat_timeout_s:
            return True

        if age_s > (heartbeat_timeout_s - 5.0) and not self._warned_timeout:
            logger.warning("[ISOLATION] Heartbeat timeout imminent for %s (age=%.2fs, remaining=%.2fs)",
                           self.node_id, age_s, heartbeat_timeout_s - age_s)
            self._warned_timeout = True

        return False

    def update_heartbeat_received(self, now_s: float) -> None:
        """Update timestamp of last received heartbeat and clear warning flag."""
        self.isolation_state.last_heartbeat_received_s = now_s
        self._warned_timeout = False


# Global default instance for convenience
_default_isolation_controller = IsolationModeController()

def enter_isolation_mode(now_s: float) -> None:
    _default_isolation_controller.enter_isolation_mode(now_s)

def exit_isolation_mode(now_s: float, reason: str = "mesh_restored") -> float:
    return _default_isolation_controller.exit_isolation_mode(now_s, reason)

def check_isolation_timeout(now_s: float, heartbeat_timeout_s: float = 30.0) -> bool:
    return _default_isolation_controller.check_isolation_timeout(now_s, heartbeat_timeout_s)
