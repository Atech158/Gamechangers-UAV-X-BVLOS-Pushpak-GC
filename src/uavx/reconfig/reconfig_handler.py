"""
Reconfiguration & Fault Handler Module (Module 7 in architecture.md).
Monitors link/node failures (N=5 consecutive tick threshold), executes local relay substitution,
manages surveyor task return to pending queue, battery RTH handoffs, and measures recovery time.
"""

from __future__ import annotations
import logging
import time
from dataclasses import dataclass
from typing import Dict, List, Optional

from uavx.config import MissionConfig
from uavx.flight.mavsdk_interface import UAVTelemetryState
from uavx.relay.relay_manager import RelayManager, LinkQuality
from uavx.planner.mission_planner import MissionPlanner


logger = logging.getLogger(__name__)


@dataclass
class FailureEvent:
    event_id: str
    target_uav_id: str
    event_type: str        # "NODE_DROP", "LINK_DEGRADED", "BATTERY_RTH"
    detected_at_s: float
    recovered_at_s: Optional[float] = None
    substitute_uav_id: Optional[str] = None
    recovery_time_s: Optional[float] = None
    orphaned_poi_id: Optional[str] = None


class ReconfigurationHandler:
    """
    Detects degraded connectivity / UAV failure and triggers autonomous network reconfiguration.
    """

    def __init__(
        self,
        config: MissionConfig,
        relay_manager: RelayManager,
        mission_planner: Optional[MissionPlanner] = None,
    ):
        self.config = config
        self.relay_manager = relay_manager
        self.mission_planner = mission_planner
        self.failure_threshold_ticks: int = config.comms.failure_consecutive_ticks
        
        # Track consecutive missing/degraded ticks per node
        self.missed_telemetry_ticks: Dict[str, int] = {}
        self.active_failures: Dict[str, FailureEvent] = {}
        self.resolved_failures: List[FailureEvent] = []

    def process_tick(
        self,
        telemetry_map: Dict[str, UAVTelemetryState],
        connectivity_graph: Dict[str, Dict[str, LinkQuality]],
        now_s: float,
    ) -> List[FailureEvent]:
        """
        Evaluate health across all swarm nodes and trigger reconfiguration upon N consecutive failures.
        """
        new_failures: List[FailureEvent] = []
        all_uav_ids = [u.id for u in self.config.fleet]

        for uav_id in all_uav_ids:
            telem = telemetry_map.get(uav_id)
            has_telem = telem is not None and telem.connected

            # Check if telemetry is missing or link completely broken
            if not has_telem:
                self.missed_telemetry_ticks[uav_id] = self.missed_telemetry_ticks.get(uav_id, 0) + 1
            else:
                self.missed_telemetry_ticks[uav_id] = 0

            # Trigger failure on N consecutive missed ticks
            if self.missed_telemetry_ticks[uav_id] >= self.failure_threshold_ticks:
                if uav_id not in self.active_failures:
                    event = FailureEvent(
                        event_id=f"FAIL_{uav_id}_{int(now_s)}",
                        target_uav_id=uav_id,
                        event_type="NODE_DROP",
                        detected_at_s=now_s,
                    )
                    self.active_failures[uav_id] = event
                    new_failures.append(event)
                    logger.critical(
                        "[Reconfig] NODE FAILURE DETECTED on %s after %d consecutive ticks!",
                        uav_id, self.failure_threshold_ticks,
                    )
                    self._handle_failure_reconfiguration(uav_id, event, now_s)

        return new_failures

    def handle_battery_rth(self, uav_id: str, now_s: float) -> Optional[FailureEvent]:
        """Handle a UAV leaving its post to Return-To-Home due to low battery."""
        if uav_id in self.active_failures:
            return None

        event = FailureEvent(
            event_id=f"RTH_{uav_id}_{int(now_s)}",
            target_uav_id=uav_id,
            event_type="BATTERY_RTH",
            detected_at_s=now_s,
        )
        self.active_failures[uav_id] = event
        logger.warning("[Reconfig] UAV %s triggered BATTERY RTH. Initiating role handoff.", uav_id)
        self._handle_failure_reconfiguration(uav_id, event, now_s)
        return event

    def _handle_failure_reconfiguration(self, failed_uav_id: str, event: FailureEvent, now_s: float) -> None:
        """
        Reconfiguration algorithm:
        1. If failed UAV was a relay, attempt local substitution (reserve promoted to relay).
        2. If failed UAV was a surveyor, rescue its assigned PoI back to pending queue so another UAV can survey it.
        3. Mark failed UAV as inactive.
        """
        role = self.relay_manager.roles.get(failed_uav_id, "unknown")
        self.relay_manager.set_uav_role(failed_uav_id, "failed")

        # 1. Relay Failure Handling: Local Substitution
        if role == "relay":
            reserve_uavs = [
                u_id for u_id, r in self.relay_manager.roles.items()
                if r == "reserve" and u_id not in self.active_failures
            ]
            if reserve_uavs:
                substitute = reserve_uavs[0]
                self.relay_manager.set_uav_role(substitute, "relay")
                event.substitute_uav_id = substitute
                event.recovered_at_s = now_s
                event.recovery_time_s = now_s - event.detected_at_s
                logger.info(
                    "[Reconfig] LOCAL RELAY SUBSTITUTION SUCCESS: %s promoted to relay for %s (Recovery time: %.2fs)",
                    substitute, failed_uav_id, event.recovery_time_s,
                )
                self.resolved_failures.append(event)
                del self.active_failures[failed_uav_id]
            else:
                logger.warning(
                    "[Reconfig] No reserve UAV available to replace relay %s. Network degradation possible.",
                    failed_uav_id,
                )

        # 2. Surveyor Failure Handling: Orphaned Task Return to Pending Queue
        if self.mission_planner:
            for task in self.mission_planner.tasks.values():
                if task.assigned_uav == failed_uav_id and not task.completed:
                    event.orphaned_poi_id = task.poi.id
                    logger.warning(
                        "[Reconfig] SURVEYOR FAILURE on %s: Orphaned task %s returned to pending queue.",
                        failed_uav_id, task.poi.id,
                    )
                    # Reset task so it is immediately picked up by an available surveyor
                    task.in_progress = False
                    task.assigned_uav = None
                    task.time_started_s = None

                    # If a reserve UAV is available, promote it to surveyor to replace the lost surveyor
                    reserve_uavs = [
                        u_id for u_id, r in self.relay_manager.roles.items()
                        if r == "reserve" and u_id not in self.active_failures
                    ]
                    if reserve_uavs:
                        substitute = reserve_uavs[0]
                        self.relay_manager.set_uav_role(substitute, "surveyor")
                        if substitute not in self.mission_planner.surveyors:
                            self.mission_planner.surveyors.append(substitute)
                        task.in_progress = True
                        task.assigned_uav = substitute
                        task.time_started_s = now_s
                        event.substitute_uav_id = substitute
                        event.recovered_at_s = now_s
                        event.recovery_time_s = now_s - event.detected_at_s
                        logger.info(
                            "[Reconfig] SURVEYOR REPLACEMENT: %s promoted to surveyor and assigned %s (Recovery time: %.2fs)",
                            substitute, task.poi.id, event.recovery_time_s,
                        )
                        self.resolved_failures.append(event)
                        del self.active_failures[failed_uav_id]
                    break
