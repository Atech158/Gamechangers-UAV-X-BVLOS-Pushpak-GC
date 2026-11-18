"""
10-Second Bounded Network Isolation & Autonomous Recovery State Machine.
Enforces the 10-second disconnection threshold using monotonic clocks,
preserves last-connected coordinates, recovers toward the relay corridor or Relay-1,
and executes explicit return-to-spawn (never native center-of-forest RTL).
"""

from __future__ import annotations

import enum
import logging
import math
import time
from dataclasses import dataclass
from typing import Optional, Tuple

logger = logging.getLogger(__name__)


class RecoveryState(enum.Enum):
    CONNECTED = "CONNECTED"
    TEMPORARY_DISCONNECTION = "TEMPORARY_DISCONNECTION"
    NETWORK_RECOVERY = "NETWORK_RECOVERY"
    EXPLICIT_RETURN_TO_SPAWN = "EXPLICIT_RETURN_TO_SPAWN"


@dataclass
class RecoveryDecision:
    state: RecoveryState
    isolation_duration_s: float
    recommended_waypoint: Optional[Tuple[float, float, float]]
    reason: str
    reconnected_this_step: bool = False
    interrupted_scan: bool = False


class IsolationRecoveryStateMachine:
    """
    Manages bounded network disconnection and deterministic recovery behavior.
    """

    def __init__(
        self,
        uav_id: str,
        spawn_pos: Tuple[float, float, float],
        relay_1_anchor_pos: Tuple[float, float, float] = (-300.0, 0.0, 25.0),
        disconnection_threshold_s: float = 10.0,
        recovery_search_timeout_s: float = 60.0,
        emergency_battery_pct: float = 20.0,
    ):
        self.uav_id = uav_id
        self.spawn_pos = spawn_pos
        self.relay_1_anchor_pos = relay_1_anchor_pos
        self.disconnection_threshold_s = disconnection_threshold_s
        self.recovery_search_timeout_s = recovery_search_timeout_s
        self.emergency_battery_pct = emergency_battery_pct

        self.state = RecoveryState.CONNECTED
        self.last_connected_pos: Tuple[float, float, float] = spawn_pos
        self.last_connected_monotonic: float = time.monotonic()
        self.disconnection_start_monotonic: Optional[float] = None
        self.recovery_start_monotonic: Optional[float] = None

    def update(
        self,
        is_connected: bool,
        current_pos: Tuple[float, float, float],
        battery_pct: float = 100.0,
        now_monotonic: Optional[float] = None,
    ) -> RecoveryDecision:
        """
        Evaluate network isolation status and produce recovery guidance.
        Uses time.monotonic() or injected clock for deterministic unit testing.
        """
        now = now_monotonic if now_monotonic is not None else time.monotonic()

        # Emergency battery check overrides all
        if battery_pct <= self.emergency_battery_pct:
            self.state = RecoveryState.EXPLICIT_RETURN_TO_SPAWN
            return RecoveryDecision(
                state=self.state,
                isolation_duration_s=0.0,
                recommended_waypoint=self.spawn_pos,
                reason=f"Emergency battery {battery_pct:.1f}% <= {self.emergency_battery_pct:.1f}%. Safe return to spawn.",
            )

        # 1. Connected state
        if is_connected:
            reconnected = self.state in (
                RecoveryState.TEMPORARY_DISCONNECTION,
                RecoveryState.NETWORK_RECOVERY,
            )
            self.last_connected_pos = current_pos
            self.last_connected_monotonic = now
            self.disconnection_start_monotonic = None
            self.recovery_start_monotonic = None
            self.state = RecoveryState.CONNECTED

            return RecoveryDecision(
                state=self.state,
                isolation_duration_s=0.0,
                recommended_waypoint=None,
                reason="Mesh connection to GCS is healthy",
                reconnected_this_step=reconnected,
            )

        # 2. Disconnected state
        if self.disconnection_start_monotonic is None:
            self.disconnection_start_monotonic = now

        isolation_duration = now - self.disconnection_start_monotonic

        # Case A: Disconnected < 10.0 seconds (Temporary Disconnection)
        if isolation_duration < self.disconnection_threshold_s:
            self.state = RecoveryState.TEMPORARY_DISCONNECTION
            return RecoveryDecision(
                state=self.state,
                isolation_duration_s=isolation_duration,
                recommended_waypoint=None,
                reason=f"Temporary isolation ({isolation_duration:.1f}s < {self.disconnection_threshold_s:.1f}s). Buffering updates.",
            )

        # Case B: Disconnected >= 10.0 seconds (Network Recovery triggered)
        if self.state != RecoveryState.NETWORK_RECOVERY and self.state != RecoveryState.EXPLICIT_RETURN_TO_SPAWN:
            logger.warning(
                "[IsolationRecovery] UAV %s reached %0.1fs isolation threshold! Entering NETWORK_RECOVERY.",
                self.uav_id, isolation_duration
            )
            self.state = RecoveryState.NETWORK_RECOVERY
            self.recovery_start_monotonic = now

        recovery_duration = now - (self.recovery_start_monotonic or now)

        # If network recovery exceeds timeout, abort to spawn pad
        if recovery_duration >= self.recovery_search_timeout_s:
            self.state = RecoveryState.EXPLICIT_RETURN_TO_SPAWN
            logger.error(
                "[IsolationRecovery] UAV %s recovery timed out after %0.1fs! Returning to spawn pad %s",
                self.uav_id, recovery_duration, self.spawn_pos
            )
            return RecoveryDecision(
                state=self.state,
                isolation_duration_s=isolation_duration,
                recommended_waypoint=self.spawn_pos,
                reason=f"Recovery timed out after {recovery_duration:.1f}s. Explicit return to spawn.",
            )

        # Determine best recovery waypoint
        dist_to_last = math.dist(current_pos, self.last_connected_pos)
        if dist_to_last > 5.0:
            # First, return to the last known position where connectivity was active
            target = self.last_connected_pos
            reason = f"Moving to last connected position ({target[0]:.1f}, {target[1]:.1f}, {target[2]:.1f})"
        else:
            # Already near last connected point but still isolated: fallback to Relay-1 corridor
            target = self.relay_1_anchor_pos
            reason = f"Fallback to Relay-1 anchor corridor ({target[0]:.1f}, {target[1]:.1f}, {target[2]:.1f})"

        return RecoveryDecision(
            state=self.state,
            isolation_duration_s=isolation_duration,
            recommended_waypoint=target,
            reason=reason,
            interrupted_scan=True,
        )
