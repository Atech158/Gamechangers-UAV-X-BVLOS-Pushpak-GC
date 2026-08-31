"""
Mission Planner Module (Module 1 in architecture.md).
Maintains PoIs, priority queues, surveyor task assignments, and completion scoring.
"""

from __future__ import annotations
import logging
import time
from dataclasses import dataclass
from typing import List, Dict, Optional, Any

from uavx.config import MissionConfig, PointOfInterest


logger = logging.getLogger(__name__)


@dataclass
class PoITaskState:
    poi: PointOfInterest
    completed: bool = False
    in_progress: bool = False
    assigned_uav: Optional[str] = None
    packets_collected: int = 0
    time_started_s: Optional[float] = None
    time_completed_s: Optional[float] = None


class MissionPlanner:
    """
    Manages survey task allocation, priority queues, dynamic preemption, and mission score tracking.
    """

    def __init__(self, config: MissionConfig):
        self.config = config
        self.tasks: Dict[str, PoITaskState] = {
            poi.id: PoITaskState(poi=poi) for poi in config.points_of_interest
        }
        self.surveyors: List[str] = [
            u.id for u in config.fleet if u.initial_role == "surveyor"
        ]
        self.start_time_s: float = time.time()

    def get_pending_pois_by_priority(self) -> List[PoITaskState]:
        """Return all incomplete, unassigned PoIs sorted by descending priority weight."""
        pending = [
            task for task in self.tasks.values()
            if not task.completed and not task.in_progress
        ]
        return sorted(pending, key=lambda t: t.poi.priority, reverse=True)

    def assign_initial_tasks(self) -> Dict[str, Optional[str]]:
        """Assign highest-priority PoIs to available surveyor UAVs."""
        pending = self.get_pending_pois_by_priority()
        assignments: Dict[str, Optional[str]] = {}

        for uav_id in self.surveyors:
            if pending:
                task = pending.pop(0)
                task.in_progress = True
                task.assigned_uav = uav_id
                task.time_started_s = time.time()
                assignments[uav_id] = task.poi.id
                logger.info(
                    "[Planner] Assigned %s (Priority %d) to surveyor %s",
                    task.poi.id, task.poi.priority, uav_id,
                )
            else:
                assignments[uav_id] = None

        return assignments

    def inject_high_priority_poi(self, poi: PointOfInterest) -> Optional[Dict[str, Any]]:
        """
        Inject a newly discovered high-priority disaster site mid-mission and trigger
        immediate priority-based preemption/reassignment if warranted.
        """
        logger.warning(
            "[Planner] NEW HIGH-PRIORITY POI INJECTED: %s (Priority: %d)",
            poi.id, poi.priority,
        )
        self.tasks[poi.id] = PoITaskState(poi=poi)
        return self.reassign_for_priority_injection(poi.id)

    def reassign_for_priority_injection(self, new_poi_id: str) -> Optional[Dict[str, Any]]:
        """
        Evaluate if newly injected PoI should preempt an active lower-priority task.
        If priority > lowest in-progress task priority, preempts that task and assigns the new one.
        """
        new_task = self.tasks.get(new_poi_id)
        if not new_task or new_task.completed or new_task.in_progress:
            return None

        # 1. Check if an idle surveyor is available first
        active_uavs = {t.assigned_uav for t in self.tasks.values() if t.in_progress and t.assigned_uav}
        idle_surveyors = [u for u in self.surveyors if u not in active_uavs]

        if idle_surveyors:
            uav_id = idle_surveyors[0]
            new_task.in_progress = True
            new_task.assigned_uav = uav_id
            new_task.time_started_s = time.time()
            logger.info(
                "[Planner] High-priority POI %s assigned to idle surveyor %s",
                new_poi_id, uav_id,
            )
            return {
                "uav_id": uav_id,
                "preempted_poi_id": None,
                "new_poi_id": new_poi_id,
                "reason": "idle_surveyor_assigned",
            }

        # 2. Find currently active task with the lowest priority
        in_progress_tasks = [t for t in self.tasks.values() if t.in_progress and t.assigned_uav]
        if not in_progress_tasks:
            return None

        lowest_active = min(in_progress_tasks, key=lambda t: t.poi.priority)

        # 3. Preempt if new task priority is strictly higher
        if new_task.poi.priority > lowest_active.poi.priority:
            uav_id = lowest_active.assigned_uav
            preempted_poi_id = lowest_active.poi.id

            # Preempt old task and return it to pending pool
            lowest_active.in_progress = False
            lowest_active.assigned_uav = None
            lowest_active.time_started_s = None

            # Assign new high-priority task to the UAV
            new_task.in_progress = True
            new_task.assigned_uav = uav_id
            new_task.time_started_s = time.time()

            logger.warning(
                "[Planner] PREEMPTION TRIGGERED: %s preempted from %s (P%d) -> reassigned to %s (P%d)",
                uav_id,
                preempted_poi_id,
                lowest_active.poi.priority,
                new_poi_id,
                new_task.poi.priority,
            )

            return {
                "uav_id": uav_id,
                "preempted_poi_id": preempted_poi_id,
                "new_poi_id": new_poi_id,
                "reason": "priority_preemption",
            }

        logger.info(
            "[Planner] Injected POI %s (P%d) queued (active lowest is P%d).",
            new_poi_id, new_task.poi.priority, lowest_active.poi.priority,
        )
        return None

    def mark_poi_completed(self, poi_id: str, packets_delivered: int) -> None:
        """Mark a PoI survey as completed and record delivery."""
        if poi_id in self.tasks:
            task = self.tasks[poi_id]
            task.completed = True
            task.in_progress = False
            task.packets_collected = packets_delivered
            task.time_completed_s = time.time()
            logger.info(
                "[Planner] POI %s survey COMPLETE (%d packets delivered).",
                poi_id, packets_delivered,
            )

    def calculate_mission_metrics(self) -> Dict[str, float]:
        """Compute mission completion rate and priority-weighted mission score."""
        total_pois = len(self.tasks)
        if total_pois == 0:
            return {"completion_rate": 1.0, "priority_weighted_score": 100.0}

        completed_tasks = [t for t in self.tasks.values() if t.completed]
        completion_rate = len(completed_tasks) / total_pois

        total_weight = sum(t.poi.priority for t in self.tasks.values())
        completed_weight = sum(t.poi.priority for t in completed_tasks)
        priority_score = (completed_weight / total_weight * 100.0) if total_weight > 0 else 0.0

        return {
            "total_pois": float(total_pois),
            "completed_pois": float(len(completed_tasks)),
            "completion_rate_percent": completion_rate * 100.0,
            "priority_weighted_score": priority_score,
            "elapsed_time_s": time.time() - self.start_time_s,
        }
