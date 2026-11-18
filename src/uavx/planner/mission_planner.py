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
from uavx.coordinates import gps_to_local_xy, calc_distance_3d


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
        # Initial tasks include only POIs available at T=0 (spawn_time_s == 0.0)
        self.tasks: Dict[str, PoITaskState] = {
            poi.id: PoITaskState(poi=poi) for poi in config.points_of_interest
            if getattr(poi, "spawn_time_s", 0.0) == 0.0
        }
        self.unspawned_dynamic_pois: List[PointOfInterest] = [
            poi for poi in config.points_of_interest
            if getattr(poi, "spawn_time_s", 0.0) > 0.0
        ]
        self.dynamic_pois_spawned_count: int = 0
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

    def assign_initial_tasks(self, surveyor_coords: Optional[Dict[str, Tuple[float, float]]] = None) -> Dict[str, Optional[str]]:
        """Assign PoIs across active surveyors using priority matching with non-intersecting Y-ordered corridor routing."""
        pending = self.get_pending_pois_by_priority()
        assignments: Dict[str, Optional[str]] = {u: None for u in self.surveyors}

        # Build coordinate lookup for surveyors (in local Cartesian meters East, North)
        coords: Dict[str, Tuple[float, float]] = {}
        if surveyor_coords:
            for u_id, c in surveyor_coords.items():
                if c[0] > 30.0:  # Latitude degrees provided instead of meters
                    coords[u_id] = gps_to_local_xy(c[0], c[1])
                else:
                    coords[u_id] = (c[0], c[1])

        for u in self.config.fleet:
            if u.id in self.surveyors and u.id not in coords:
                coords[u.id] = (u.home_position.x, u.home_position.y)

        available_surveyors = sorted(list(self.surveyors), key=lambda u: coords.get(u, (0.0, 0.0))[1])
        top_tasks = pending[:len(available_surveyors)]

        def get_task_y(task: PoITaskState) -> float:
            py = getattr(task.poi, "local_y_m", None)
            if py is None:
                _, py = gps_to_local_xy(task.poi.latitude_deg, task.poi.longitude_deg)
            return py

        # Sort top tasks by Y coordinate to match Y-sorted surveyors and eliminate trajectory intersection
        top_tasks_sorted = sorted(top_tasks, key=get_task_y)

        for surveyor_id, task in zip(available_surveyors, top_tasks_sorted):
            task.in_progress = True
            task.assigned_uav = surveyor_id
            task.time_started_s = time.time()
            assignments[surveyor_id] = task.poi.id
            logger.info(
                "[Planner] Assigned %s (Priority %d, Y=%.1fm) to surveyor %s (Y=%.1fm) (non-intersecting corridor matching)",
                task.poi.id, task.poi.priority, get_task_y(task), surveyor_id, coords.get(surveyor_id, (0.0, 0.0))[1],
            )

        return assignments

    def assign_next_task(self, uav_id: str) -> Optional[str]:
        """Assign the next highest priority pending PoI to an idle surveyor."""
        pending = self.get_pending_pois_by_priority()
        if pending:
            task = pending[0]
            task.in_progress = True
            task.assigned_uav = uav_id
            task.time_started_s = time.time()
            logger.info(
                "[Planner] Next task assigned: %s (Priority %d) to surveyor %s",
                task.poi.id, task.poi.priority, uav_id,
            )
            return task.poi.id
        return None

    def inject_dynamic_poi(
        self,
        poi_data: PointOfInterest | Dict[str, Any],
        surveyor_coords: Optional[Dict[str, Tuple[float, float]]] = None,
    ) -> Optional[Dict[str, Any]]:
        """
        Inject an emergent dynamic POI during flight and trigger immediate priority evaluation/preemption.
        """
        if isinstance(poi_data, dict):
            from uavx.coordinates import local_xy_to_gps
            gcs_lat = getattr(self.config.gcs, "latitude_deg", 47.397742)
            gcs_lon = getattr(self.config.gcs, "longitude_deg", 8.545594)
            gcs_alt = getattr(self.config.gcs, "altitude_m", 488.0)
            lx = float(poi_data.get("local_x_m", 0.0))
            ly = float(poi_data.get("local_y_m", 0.0))
            rel_alt = float(poi_data.get("relative_altitude_m", 20.0))
            lat, lon = local_xy_to_gps(lx, ly, gcs_lat, gcs_lon)
            poi = PointOfInterest(
                id=poi_data["id"],
                name=poi_data.get("name", poi_data["id"]),
                latitude_deg=float(poi_data.get("latitude_deg", lat)),
                longitude_deg=float(poi_data.get("longitude_deg", lon)),
                altitude_m=float(poi_data.get("altitude_m", gcs_alt + rel_alt)),
                priority=int(poi_data.get("priority", 5)),
                dwell_time_s=float(poi_data.get("dwell_time_s", 3.0)),
                payload_packets=int(poi_data.get("payload_packets", 30)),
                local_x_m=lx,
                local_y_m=ly,
                relative_altitude_m=rel_alt,
                spawn_time_s=float(poi_data.get("spawn_time_s", 0.0)),
            )
        else:
            poi = poi_data

        logger.warning(
            "[Planner] NEW DYNAMIC POI INJECTED: %s (Priority: %d, Location: (%.1fm, %.1fm))",
            poi.id, poi.priority, poi.local_x_m, poi.local_y_m,
        )
        self.tasks[poi.id] = PoITaskState(poi=poi)
        self.dynamic_pois_spawned_count += 1
        if poi in self.unspawned_dynamic_pois:
            self.unspawned_dynamic_pois.remove(poi)

        return self.reassign_for_priority_injection(poi.id, surveyor_coords)

    def inject_high_priority_poi(self, poi: PointOfInterest) -> Optional[Dict[str, Any]]:
        """Backward-compatible alias for inject_dynamic_poi."""
        return self.inject_dynamic_poi(poi)

    def reassign_for_priority_injection(
        self,
        new_poi_id: str,
        surveyor_coords: Optional[Dict[str, Tuple[float, float]]] = None,
    ) -> Optional[Dict[str, Any]]:
        """
        Evaluate if newly injected PoI should preempt an active lower-priority task.
        If priority > lowest in-progress task priority (or nearby high-priority >= 9), preempts and reassigns.
        """
        new_task = self.tasks.get(new_poi_id)
        if not new_task or new_task.completed or new_task.in_progress:
            return None

        # 1. Check if an idle surveyor is available first
        active_uavs = {t.assigned_uav for t in self.tasks.values() if t.in_progress and t.assigned_uav}
        idle_surveyors = [u for u in self.surveyors if u not in active_uavs]

        if idle_surveyors:
            if surveyor_coords:
                uav_id = min(
                    idle_surveyors,
                    key=lambda u: (
                        (surveyor_coords.get(u, (0.0, 0.0))[0] - new_task.poi.local_x_m) ** 2 +
                        (surveyor_coords.get(u, (0.0, 0.0))[1] - new_task.poi.local_y_m) ** 2
                    )
                )
            else:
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

        # 2. Find currently active tasks with lower priority
        in_progress_tasks = [t for t in self.tasks.values() if t.in_progress and t.assigned_uav]
        if not in_progress_tasks:
            return None

        candidates = [t for t in in_progress_tasks if t.poi.priority < new_task.poi.priority]
        if candidates:
            # If high-priority emergent (Priority >= 9) and coordinates available, pick closest lower-priority surveyor
            if new_task.poi.priority >= 9 and surveyor_coords:
                best_candidate = min(
                    candidates,
                    key=lambda t: (
                        (surveyor_coords.get(t.assigned_uav, (0.0, 0.0))[0] - new_task.poi.local_x_m) ** 2 +
                        (surveyor_coords.get(t.assigned_uav, (0.0, 0.0))[1] - new_task.poi.local_y_m) ** 2
                    )
                )
            else:
                # Preempt lowest priority
                best_candidate = min(candidates, key=lambda t: t.poi.priority)

            uav_id = best_candidate.assigned_uav
            preempted_poi_id = best_candidate.poi.id

            # Preempt old task and return it to pending pool
            best_candidate.in_progress = False
            best_candidate.assigned_uav = None
            best_candidate.time_started_s = None

            # Assign new high-priority task to the UAV
            new_task.in_progress = True
            new_task.assigned_uav = uav_id
            new_task.time_started_s = time.time()

            logger.warning(
                "[Planner] PREEMPTION TRIGGERED: %s preempted from %s (P%d) -> reassigned to %s (P%d)",
                uav_id,
                preempted_poi_id,
                best_candidate.poi.priority,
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
            "[Planner] Injected POI %s (P%d) queued in priority pending pool.",
            new_poi_id, new_task.poi.priority,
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
        """Compute mission completion rate and priority-weighted mission score across all configured POIs."""
        total_pois = len(self.config.points_of_interest) if (self.config and self.config.points_of_interest) else len(self.tasks)
        if total_pois == 0:
            return {"total_pois": 0.0, "completed_pois": 0.0, "completion_rate_percent": 100.0, "priority_weighted_score": 100.0, "elapsed_time_s": 0.0}

        completed_tasks = [t for t in self.tasks.values() if t.completed]
        completion_rate = len(completed_tasks) / total_pois

        total_weight = sum(p.priority for p in self.config.points_of_interest) if (self.config and self.config.points_of_interest) else sum(t.poi.priority for t in self.tasks.values())
        completed_weight = sum(t.poi.priority for t in completed_tasks)
        priority_score = (completed_weight / total_weight * 100.0) if total_weight > 0 else 0.0

        return {
            "total_pois": float(total_pois),
            "completed_pois": float(len(completed_tasks)),
            "completion_rate_percent": completion_rate * 100.0,
            "priority_weighted_score": priority_score,
            "elapsed_time_s": time.time() - self.start_time_s,
        }
