"""Offline verifier building blocks. No vehicle commands are issued here.

An approach is only a static proposal; the caller must maintain live separation and
revalidate before and during movement. Missing or stale traffic is unsafe.
"""
from dataclasses import dataclass
import math
import logging
from typing import Mapping, Optional, Tuple

from uavx.perception.camera_pipeline import NADIR_TOLERANCE_DEG, camera_off_nadir_deg
from uavx.perception.candidates import CandidateTracker

logger = logging.getLogger(__name__)

# A formal confirm has to be taken from a pose near the marker (about the
# short-side half-footprint at 15 m, ~17.5 m, plus a little margin). A
# 30-40 m slant from another marker's divert pose is not a visit.
CONFIRM_MAX_HORIZONTAL_M = 20.0


@dataclass
class Task:
    candidate_id: str
    priority: float
    created_s: float
    status: str = "QUEUED"
    uav_id: Optional[str] = None
    assigned_s: Optional[float] = None
    refusal_count: int = 0
    refused_until_s: float = 0.0
    timeout_s: Optional[float] = None


class VerifierQueue:
    def __init__(self, timeout_s: float):
        if not math.isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError("timeout must be positive")
        self.timeout_s = timeout_s
        self.tasks = {}

    def enqueue(self, candidate, now_s: float, priority: float = 0.0):
        if not all(math.isfinite(x) for x in (now_s, priority)):
            raise ValueError("invalid task time or priority")
        if candidate.state == "VERIFIED":
            return None
        task = self.tasks.get(candidate.candidate_id)
        if task is None:
            task = Task(candidate.candidate_id, priority, now_s)
            self.tasks[candidate.candidate_id] = task
        return task

    def expire(self, now_s: float):
        for task in self.tasks.values():
            if task.status == "ASSIGNED" and now_s - task.assigned_s >= (task.timeout_s or self.timeout_s):
                task.status = "ABANDONED"
                logger.info("Verification %s EXPIRED; ABANDONED reason=timeout elapsed=%.1f remaining=unknown", task.candidate_id, now_s - task.assigned_s)

    def assign(self, candidates, free_positions: Mapping[str, Tuple[float, float, float]], now_s: float,
               is_safe=None):
        """Nearest free searcher wins; busy ones are excluded outright. An optional ``is_safe(uav_id,
        candidate) -> bool`` demotes (never drops) unsafe searchers behind safe ones at any distance, so a
        nearer unsafe or a nearer busy searcher is skipped in favour of a farther safe, free one."""
        self.expire(now_s)
        busy = {t.uav_id for t in self.tasks.values() if t.status == "ASSIGNED"}
        by_id = {c.candidate_id: c for c in candidates}
        assigned = []
        for task in sorted(self.tasks.values(), key=lambda t: (-t.priority, t.created_s, t.candidate_id)):
            c = by_id.get(task.candidate_id)
            if task.status != "QUEUED" or now_s < task.refused_until_s or c is None or c.state == "VERIFIED":
                continue
            choices = [(0 if is_safe is None or is_safe(uid, c) else 1, math.dist(p[:2], c.enu), uid)
                       for uid, p in free_positions.items()
                       if uid not in busy and len(p) == 3 and all(math.isfinite(x) for x in p)]
            if choices:
                _, _, task.uav_id = min(choices)
                task.status, task.assigned_s, task.timeout_s = "ASSIGNED", now_s, None
                busy.add(task.uav_id)
                logger.info("Verification %s ASSIGNED uav=%s", task.candidate_id, task.uav_id)
                assigned.append(task)
        return assigned

    def abandon(self, candidate_id: str):
        self.tasks[candidate_id].status = "ABANDONED"


@dataclass(frozen=True)
class TrafficPosition:
    position: Tuple[float, float, float]
    stamp_s: float


def plan_approach(start, target_xy, altitude_m, safety, verify_max_alt_m, traffic, now_s, max_age_s):
    """Return a direct 3-D segment, or None. traffic must cover every other airborne UAV.

    Conservative horizontal segment clearance protects against arbitrary altitude
    changes, but cannot predict moving traffic; the caller must revalidate.
    """
    try:
        gf = safety.geofence
        end = (float(target_xy[0]), float(target_xy[1]), float(altitude_m))
        start = tuple(float(v) for v in start)
        values = (*start, *end, verify_max_alt_m, safety.min_separation_m, now_s, max_age_s,
                  gf.min_x_m, gf.max_x_m, gf.min_y_m, gf.max_y_m, gf.min_alt_m, gf.max_alt_m)
        if len(start) != 3 or not all(math.isfinite(v) for v in values) or safety.min_separation_m <= 0 or max_age_s < 0:
            return None
        if not gf.min_alt_m <= altitude_m <= min(gf.max_alt_m, verify_max_alt_m):
            return None
        if not all(gf.min_x_m <= p[0] <= gf.max_x_m and gf.min_y_m <= p[1] <= gf.max_y_m
                   and gf.min_alt_m <= p[2] <= gf.max_alt_m for p in (start, end)):
            return None
        if traffic is None:
            return None
        dx, dy = end[0] - start[0], end[1] - start[1]
        length2 = dx * dx + dy * dy
        for other in traffic.values():
            p = other.position
            if len(p) != 3 or not all(math.isfinite(v) for v in (*p, other.stamp_s)) or not 0 <= now_s - other.stamp_s <= max_age_s:
                return None
            t = max(0.0, min(1.0, ((p[0] - start[0]) * dx + (p[1] - start[1]) * dy) / length2)) if length2 else 0.0
            if math.hypot(p[0] - start[0] - t * dx, p[1] - start[1] - t * dy) < safety.min_separation_m:
                return None
        return (start, end)
    except (AttributeError, TypeError, ValueError, IndexError):
        return None


class AssociationGate:
    """Gate the camera pipeline's confirmation on one spatially and temporally eligible candidate."""
    def __init__(self, tracker: CandidateTracker, distance_m: float, max_age_s: float):
        if not all(math.isfinite(v) and v > 0 for v in (distance_m, max_age_s)):
            raise ValueError("association gates must be positive")
        self.tracker, self.distance_m, self.max_age_s = tracker, distance_m, max_age_s
        self.events = []
        self.last_status = None

    def matches(self, detection, task_windows=None):
        stamp = detection.details["frame_stamp_s"]
        eligible = [c for c in self.tracker.items if c.state != "VERIFIED"
                   and 0 <= stamp - c.last_s <= max(self.max_age_s, (task_windows or {}).get(c.candidate_id, 0))
                   and math.dist(c.enu, detection.estimated_enu) <= self.distance_m]
        identified = [c for c in eligible if detection.marker_id in c.marker_ids]
        if any(detection.marker_id in c.marker_ids for c in self.tracker.items):
            return identified
        return [c for c in eligible if not c.marker_ids]

    def __call__(self, detection, observation, pose):
        stamp = detection.details["frame_stamp_s"]
        matches = self.matches(detection, getattr(self, "task_windows", None))
        if len(matches) != 1:
            self.last_status = "AMBIGUOUS" if len(matches) > 1 else "UNMATCHED"
            for c in matches:
                c.state = "AMBIGUOUS"
            return False
        c = matches[0]
        distance = math.dist(c.enu, detection.estimated_enu)
        score = max(0.0, 1.0 - distance / self.distance_m)
        c.state, c.verified_by = "VERIFIED", detection.detection_id
        detection.details.update(candidate_id=c.candidate_id, association_score=score,
                                 image_sha256=observation.image_sha256)
        self.events.append({"detection_id": detection.detection_id, "candidate_id": c.candidate_id,
                            "marker_id": detection.marker_id, "image_ref": observation.image_sha256,
                            "observation_id": observation.observation_id, "frame_stamp_s": stamp,
                            "pose": {"x": pose.x, "y": pose.y, "z": pose.z, "yaw_deg": pose.yaw_deg,
                                     "gimbal_q": pose.gimbal_q, "autopilot_s": pose.autopilot_s},
                            "association_score": score, "confirmed_at_s": detection.detected_at.seconds})
        self.last_status = "CONFIRMED"
        return True


class VerificationCoordinator:
    """Connect candidate inputs and the confirmation gate to an explicitly configured pipeline.

    The mission owns scheduling, traffic snapshots, evidence persistence and execution.
    """
    def __init__(self, pipeline, tracker, *, distance_m, max_age_s, timeout_s):
        if pipeline.verify_max_alt_m is None:
            raise ValueError("verification altitude ceiling must be configured")
        if pipeline.on_candidate is not None or pipeline.confirmation_gate is not None:
            raise ValueError("pipeline already has verification callbacks")
        self.pipeline, self.tracker = pipeline, tracker
        self.queue = VerifierQueue(timeout_s)
        self.gate = AssociationGate(tracker, distance_m, max_age_s)
        pipeline.confirm_position_tolerance_m = distance_m
        self.in_place_candidates = set()
        self._diverting_uavs = set()
        pipeline.on_candidate = self.marker_candidate
        pipeline.on_legal_candidate = self.legal_marker_candidate
        pipeline.confirmation_gate = self.confirmation

    def add_candidate(self, enu, stamp_s, uav_id, *, marker_id=None, class_name=None, confidence=0.0, priority=0.0):
        candidate = self.tracker.add(enu, stamp_s, uav_id, class_name, confidence, marker_id)
        if candidate is not None:
            self.queue.enqueue(candidate, stamp_s, priority)
        return candidate

    def marker_candidate(self, marker_id, uav_id, enu, stamp_s):
        return self.add_candidate(enu, stamp_s, uav_id, marker_id=marker_id)

    def set_uav_diverting(self, uav_id, active: bool) -> None:
        """A vehicle on a verification divert (outbound, hold, or climb-back)
        must not in-place-formalize other markers from that pose."""
        if active:
            self._diverting_uavs.add(uav_id)
        else:
            self._diverting_uavs.discard(uav_id)

    def uav_is_diverting(self, uav_id) -> bool:
        return uav_id in self._diverting_uavs

    def _confirmation_geometry_ok(self, detection, pose) -> bool:
        details = detection.details or {}
        off = details.get("off_nadir_deg")
        if off is None and pose is not None:
            off = camera_off_nadir_deg(getattr(pose, "gimbal_q", None))
        if off is not None and off > NADIR_TOLERANCE_DEG:
            return False
        if details.get("position_steady") is False:
            return False
        estimate = getattr(detection, "estimated_enu", None)
        if pose is not None and estimate is not None:
            horiz = math.hypot(pose.x - estimate[0], pose.y - estimate[1])
            if horiz > CONFIRM_MAX_HORIZONTAL_M:
                return False
        return True

    def legal_marker_candidate(self, marker_id, uav_id, enu, stamp_s):
        # A pre-existing candidate must retain its assigned-verification requirement.
        nearby = [c for c in self.tracker.items if marker_id in c.marker_ids and c.state != "VERIFIED"]
        if nearby:
            self.add_candidate(enu, stamp_s, uav_id, marker_id=marker_id)
        if not nearby:
            previous_ids = {c.candidate_id for c in self.tracker.items}
            candidate = self.add_candidate(enu, stamp_s, uav_id, marker_id=marker_id)
            if candidate is not None and candidate.candidate_id not in previous_ids:
                # In-place is only for a vehicle already at a legal confirmation
                # altitude on its own search (P1.6). A 20 m searcher that has
                # dropped to 15 m for someone else's divert must queue this
                # candidate for its own near-marker visit.
                if not self.uav_is_diverting(uav_id):
                    self.in_place_candidates.add((candidate.candidate_id, uav_id, marker_id))

    def assigned_or_in_place_confirmation(self, detection, observation, pose):
        self.gate.task_windows = {t.candidate_id: t.timeout_s for t in self.queue.tasks.values()
                                  if t.status == "ASSIGNED" and t.timeout_s is not None
                                  and any(c.candidate_id == t.candidate_id and c.last_s >= t.assigned_s
                                          for c in self.tracker.items)
                                  and t.assigned_s <= detection.details["frame_stamp_s"] < t.assigned_s + t.timeout_s}
        eligible = self.gate.matches(detection, self.gate.task_windows)
        if len(eligible) != 1:
            if len(eligible) > 1:
                self.gate(detection, observation, pose)
            return False
        candidate = eligible[0]
        task = self.queue.tasks.get(candidate.candidate_id)
        assigned = task is not None and task.status == "ASSIGNED" and task.uav_id == detection.uav_id
        in_place = (candidate.candidate_id, detection.uav_id, detection.marker_id) in self.in_place_candidates
        if self.uav_is_diverting(detection.uav_id) and not assigned:
            return False
        if not (assigned or in_place):
            return False
        if not self._confirmation_geometry_ok(detection, pose):
            return False
        return self.confirmation(detection, observation, pose)

    def confirmation(self, detection, observation, pose):
        if not self.gate(detection, observation, pose):
            return False
        task = self.queue.tasks.get(detection.details['candidate_id'])
        if task is not None:
            task.status = 'COMPLETED'
            logger.info("Verification %s COMPLETED", task.candidate_id)
        return True
