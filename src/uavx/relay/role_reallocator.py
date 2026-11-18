"""
Autonomous Role Reallocation Engine (Phase 3).
Monitors swarm health, detects relay dropouts, and dynamically promotes the optimal
surveyor to restore the RF communication bridge while replanning the PoI priority queue.
"""

from __future__ import annotations
import logging
import math
import time
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple, Any

from uavx.flight.mavsdk_interface import UAVTelemetryState
from uavx.relay.relay_manager import RelayManager
from uavx.planner.mission_planner import MissionPlanner
from uavx.reconfig.reconfig_handler import FailureEvent

logger = logging.getLogger(__name__)


@dataclass
class ReallocationResult:
    failed_relay_id: str
    promoted_uav_id: str
    surviving_surveyor_id: Optional[str]
    orphaned_poi_id: Optional[str]
    detected_at_s: float
    recovered_at_s: float
    recovery_time_s: float


class RoleReallocator:
    """
    Monitors relay health and executes autonomous failover when a relay is lost.
    """

    def __init__(
        self,
        relay_manager: RelayManager,
        mission_planner: MissionPlanner,
        disconnect_threshold_s: float = 3.0,
    ):
        self.relay_manager = relay_manager
        self.planner = mission_planner
        self.disconnect_threshold_s = disconnect_threshold_s

        # Node disconnect tracking: uav_id -> timestamp when disconnection was first detected
        self._disconnect_start: Dict[str, float] = {}
        self.reallocations_history: List[ReallocationResult] = []
        self._promoted_relays: set[str] = set()

    def process_health_and_reallocate(
        self,
        telemetry_map: Dict[str, UAVTelemetryState],
        now_s: float,
        orchestrator: Any,
    ) -> Optional[ReallocationResult]:
        """
        Evaluate health of active relays. If a relay is dead/disconnected for > threshold,
        trigger autonomous surveyor promotion and queue replanning.
        """
        active_relays = [
            u_id for u_id, r in self.relay_manager.roles.items()
            if r == "relay" and u_id not in self._promoted_relays
        ]

        for relay_id in active_relays:
            telem = telemetry_map.get(relay_id)
            is_alive = telem is not None and telem.connected

            if not is_alive:
                if relay_id not in self._disconnect_start:
                    self._disconnect_start[relay_id] = now_s
                    logger.warning("[RoleReallocator] Relay %s lost connection. Commencing timer...", relay_id)

                elapsed_disconnect = now_s - self._disconnect_start[relay_id]
                if elapsed_disconnect >= self.disconnect_threshold_s:
                    # Trigger Autonomous Role Reallocation
                    logger.critical(
                        "[RoleReallocator] 🚨 RELAY %s CONFIRMED LOST (down for %.2fs >= %.1fs threshold)!",
                        relay_id, elapsed_disconnect, self.disconnect_threshold_s,
                    )
                    return self._execute_relay_failover(relay_id, now_s, orchestrator)
            else:
                # Reset disconnection timer if connection is restored
                if relay_id in self._disconnect_start:
                    del self._disconnect_start[relay_id]

        return None

    def _execute_relay_failover(
        self,
        failed_relay_id: str,
        now_s: float,
        orchestrator: Any,
    ) -> ReallocationResult:
        """Execute autonomous relay substitution and surveyor replanning."""
        detected_at = self._disconnect_start.get(failed_relay_id, now_s)
        del self._disconnect_start[failed_relay_id]

        # 1. Voice Announcement: Emergency relay loss
        if hasattr(orchestrator, "voice"):
            orchestrator.voice.announce(
                f"Emergency: Relay {failed_relay_id.replace('_', ' ')} lost. Initiating autonomous role reallocation."
            )

        # 2. Mark failed relay
        self.relay_manager.set_uav_role(failed_relay_id, "failed")

        # 3. Find surviving active surveyors
        surviving_surveyors = [
            u_id for u_id, r in self.relay_manager.roles.items()
            if r == "surveyor" and orchestrator.telemetry_map.get(u_id) and orchestrator.telemetry_map[u_id].connected
        ]

        if not surviving_surveyors:
            logger.error("[RoleReallocator] No surviving surveyors available for relay promotion!")
            recovery_time = now_s - detected_at
            res = ReallocationResult(
                failed_relay_id=failed_relay_id,
                promoted_uav_id="",
                surviving_surveyor_id=None,
                orphaned_poi_id=None,
                detected_at_s=detected_at,
                recovered_at_s=now_s,
                recovery_time_s=recovery_time,
            )
            self.reallocations_history.append(res)
            return res

        # 4. Score surveyors for optimal relay suitability:
        # Score = 0.50 * Battery + 0.30 * ProximityToRelayBridge + 0.20 * CurrentAltitude
        best_candidate = None
        best_score = -float("inf")

        for s_id in surviving_surveyors:
            telem = orchestrator.telemetry_map[s_id]
            bat_score = (telem.battery_percentage or 100.0) / 100.0
            alt_score = min(1.0, telem.relative_altitude_m / 28.0)
            # Distance to GCS (0, 0): closer to GCS is advantageous for bridge leg
            dist_gcs = math.sqrt(telem.relative_altitude_m**2 + 50.0**2)
            prox_score = max(0.0, 1.0 - (dist_gcs / 500.0))

            # UAV_3 is typically higher (22m) than UAV_1 (15m)
            composite_score = 0.50 * bat_score + 0.30 * prox_score + 0.20 * alt_score
            logger.info(
                "[RoleReallocator] Candidate %s score: %.3f (bat=%.1f%%, alt=%.1fm)",
                s_id, composite_score, telem.battery_percentage, telem.relative_altitude_m,
            )
            if composite_score > best_score:
                best_score = composite_score
                best_candidate = s_id

        promoted_uav = best_candidate or surviving_surveyors[0]
        self._promoted_relays.add(promoted_uav)

        # 5. Execute promotion
        self.relay_manager.set_uav_role(promoted_uav, "relay")
        if promoted_uav in self.planner.surveyors:
            self.planner.surveyors.remove(promoted_uav)

        # 6. Orphaned PoI Rescue & Priority Queue Replanning
        orphaned_poi = None
        for task in self.planner.tasks.values():
            if task.assigned_uav == promoted_uav and not task.completed:
                orphaned_poi = task.poi.id
                task.in_progress = False
                task.assigned_uav = None
                task.time_started_s = None
                logger.info(
                    "[RoleReallocator] PoI %s returned to active priority queue from promoted %s.",
                    orphaned_poi, promoted_uav,
                )

        # Identify remaining surveyor(s)
        remaining_surveyors = [s for s in surviving_surveyors if s != promoted_uav]
        primary_surveyor = remaining_surveyors[0] if remaining_surveyors else None

        # Re-assign remaining tasks by priority to primary surveyor
        if primary_surveyor:
            active_task = next(
                (t for t in self.planner.tasks.values() if t.assigned_uav == primary_surveyor and t.in_progress),
                None,
            )
            if not active_task:
                next_task_id = self.planner.assign_next_task(primary_surveyor)
                logger.info(
                    "[RoleReallocator] Idle surveyor %s assigned next priority target %s.",
                    primary_surveyor, next_task_id,
                )
            else:
                logger.info(
                    "[RoleReallocator] Surviving surveyor %s currently busy on %s; orphaned %s queued as next priority target.",
                    primary_surveyor, active_task.poi.id, orphaned_poi,
                )

        # 7. Voice Announcements
        if hasattr(orchestrator, "voice"):
            orchestrator.voice.announce(f"{promoted_uav.replace('_', ' ')} promoted to active mesh relay.")
            if primary_surveyor:
                orchestrator.voice.announce(f"{primary_surveyor.replace('_', ' ')} re-assigned all remaining points of interest.")
            orchestrator.voice.announce("Fault recovery complete. Mesh restored.")

        recovery_time = now_s - detected_at
        logger.info(
            "[RoleReallocator] ✦ RECOVERY COMPLETE: %s promoted to relay (Recovery time: %.2fs)",
            promoted_uav, recovery_time,
        )

        # 8. Record in Metrics & FailureEvent
        if hasattr(orchestrator, "reconfig"):
            event = FailureEvent(
                event_id=f"FAIL_{failed_relay_id}_{int(now_s)}",
                target_uav_id=failed_relay_id,
                event_type="NODE_DROP",
                detected_at_s=detected_at,
                recovered_at_s=now_s,
                substitute_uav_id=promoted_uav,
                recovery_time_s=recovery_time,
                orphaned_poi_id=orphaned_poi,
            )
            orchestrator.reconfig.resolved_failures.append(event)

        if hasattr(orchestrator, "flight_logger"):
            orchestrator.flight_logger.record_action(
                uav_id=promoted_uav,
                role="relay",
                action_type="PROMOTED_TO_RELAY",
                target_alt=26.0,
                details=f"Promoted to relay following failure of {failed_relay_id} (Recovery time: {recovery_time:.2f}s)",
            )

        result = ReallocationResult(
            failed_relay_id=failed_relay_id,
            promoted_uav_id=promoted_uav,
            surviving_surveyor_id=primary_surveyor,
            orphaned_poi_id=orphaned_poi,
            detected_at_s=detected_at,
            recovered_at_s=now_s,
            recovery_time_s=recovery_time,
        )
        self.reallocations_history.append(result)
        return result
