"""
High-altitude candidates and their low-altitude verification. Pure bookkeeping: no vehicle command, no report, no clock.

A detector box or a high-altitude marker sighting only ever creates a CANDIDATE. A candidate becomes VERIFIED either by a
TargetDetection (a marker confirmed below the verification ceiling) or, independently, by `object_verification_ready`
finding enough consistent class-confidence evidence (P1.5: object candidates are no longer stuck behind a marker;
reporting/service.py starts the 10 s clock at whichever detection verifies it). Two candidates equally able to explain
one marker stay AMBIGUOUS; they are not resolved by guessing.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Tuple

XY = Tuple[float, float]


@dataclass
class Candidate:
    candidate_id: str
    enu: XY
    first_s: float
    last_s: float
    observations: int = 0
    classes: Dict[str, float] = field(default_factory=dict)     # class -> summed confidence
    class_obs: Dict[str, int] = field(default_factory=dict)     # class -> distinct-frame observation count
    marker_ids: List[int] = field(default_factory=list)         # seen from too high to confirm
    uavs: List[str] = field(default_factory=list)
    state: str = "CANDIDATE"                                    # CANDIDATE | VERIFIED | AMBIGUOUS
    verified_by: Optional[str] = None                           # detection_id

    def as_dict(self) -> Dict[str, Any]:
        return {**self.__dict__, "classes": {k: round(v, 3) for k, v in self.classes.items()}}


class CandidateTracker:
    MAX = 500

    def __init__(self, merge_radius_m: float = 7.5, min_observations: int = 2):
        # 7.5 m = half the official 15 m minimum site separation
        self.radius, self.min_obs = float(merge_radius_m), max(1, int(min_observations))
        self.items: List[Candidate] = []
        self.refused = 0
        self._next_id = 1

    def _near(self, p: XY) -> List[Candidate]:
        return sorted((c for c in self.items if math.dist(c.enu, p) <= self.radius), key=lambda c: math.dist(c.enu, p))

    def add(self, enu: Optional[XY], stamp_s: float, uav_id: str, class_name: Optional[str] = None, confidence: float = 0.0,
            marker_id: Optional[int] = None) -> Optional[Candidate]:
        if enu is None or not all(math.isfinite(v) for v in (*enu, stamp_s)):
            self.refused += 1
            return None
        # A decoded ID is an identity, even when projection error puts two
        # plates inside the spatial merge radius.
        near = ([c for c in self.items if marker_id in c.marker_ids] if marker_id is not None
                else self._near(enu))
        if near:
            c = near[0]
        elif len(self.items) >= self.MAX:
            self.refused += 1
            return None
        else:
            c = Candidate(f"CAND_{self._next_id:04d}", (float(enu[0]), float(enu[1])), stamp_s, stamp_s)
            self._next_id += 1
            self.items.append(c)
        c.observations += 1
        n = min(c.observations, 20)
        c.enu = (c.enu[0] + (enu[0] - c.enu[0]) / n, c.enu[1] + (enu[1] - c.enu[1]) / n)
        c.first_s, c.last_s = min(c.first_s, stamp_s), max(c.last_s, stamp_s)
        if class_name is not None:
            c.classes[class_name] = c.classes.get(class_name, 0.0) + float(confidence)
            c.class_obs[class_name] = c.class_obs.get(class_name, 0) + 1
        if marker_id is not None and marker_id not in c.marker_ids:
            c.marker_ids.append(marker_id)
        if marker_id is not None and c.state == "AMBIGUOUS":
            c.state = "CANDIDATE"
        if uav_id not in c.uavs:
            c.uavs.append(uav_id)
        return c

    def verify(self, enu: XY, detection_id: str, marker_id: Optional[int] = None) -> Optional[Candidate]:
        """A marker was confirmed from low altitude. Links it to the ONE candidate it can belong to.

        A candidate already VERIFIED (by object-class evidence: see `verify_object`) is not re-verified or
        reported a second time; the marker is additive, so its id is attached to that candidate instead.
        """
        near = self._near(enu)
        open_ = [c for c in near if c.state != "VERIFIED"]
        if len(open_) == 1:
            open_[0].state, open_[0].verified_by = "VERIFIED", detection_id
            if marker_id is not None and marker_id not in open_[0].marker_ids:
                open_[0].marker_ids.append(marker_id)
            return open_[0]
        if not open_:
            verified = [c for c in near if c.state == "VERIFIED"]
            if len(verified) == 1 and marker_id is not None and marker_id not in verified[0].marker_ids:
                verified[0].marker_ids.append(marker_id)
            return None
        for c in open_:
            c.state = "AMBIGUOUS"
        return None

    def object_verification_ready(self, candidate: Candidate, min_observations: int, min_class_share: float,
                                  min_mean_confidence: float) -> Optional[Tuple[str, float]]:
        """Independent of any marker: ready once the confidence-weighted majority class has at least
        `min_observations` distinct frames, holds at least `min_class_share` of the site's total confidence-weighted
        votes, and that class's own mean confidence is at least `min_mean_confidence`. Positional spread is already
        bounded: every contributing observation was folded into this candidate because it fell within the merge
        radius. Returns (class_name, mean_confidence) once ready, else None; never mutates state."""
        if not candidate.classes:
            return None
        majority = max(candidate.classes, key=candidate.classes.get)
        obs = candidate.class_obs.get(majority, 0)
        if obs < max(1, int(min_observations)):
            return None
        total = sum(candidate.classes.values())
        if total <= 0:
            return None
        share = candidate.classes[majority] / total
        mean_confidence = candidate.classes[majority] / obs
        if share < min_class_share or mean_confidence < min_mean_confidence:
            return None
        return majority, mean_confidence

    def verify_object(self, candidate: Candidate, detection_id: str) -> None:
        """Marks a candidate VERIFIED from object-class evidence alone, with no ArUco marker involved."""
        candidate.state, candidate.verified_by = "VERIFIED", detection_id

    def merge_same_class(self, radius_factor: float = 2.0) -> int:
        """Fold a candidate into an earlier one of the same majority class within `radius_factor` times the merge
        radius (default: twice it, i.e. the official 15 m minimum site separation that `radius` is half of): two
        real sites are never this close, so a second candidate this near with the same majority class is the same
        site, its sightings just drifted into a separate tracker entry. A VERIFIED candidate is always kept as the
        surviving record and is never re-merged into another VERIFIED one (each already has its own report sent).
        Returns how many merges were performed."""
        radius = self.radius * radius_factor
        merged = 0
        i = 0
        while i < len(self.items):
            a = self.items[i]
            if not a.classes:
                i += 1
                continue
            a_majority = max(a.classes, key=a.classes.get)
            j = i + 1
            while j < len(self.items):
                b = self.items[j]
                if (b.state == "VERIFIED" and a.state == "VERIFIED") or not b.classes:
                    j += 1
                    continue
                if max(b.classes, key=b.classes.get) != a_majority or math.dist(a.enu, b.enu) > radius:
                    j += 1
                    continue
                keep, drop = (b, a) if b.state == "VERIFIED" and a.state != "VERIFIED" else (a, b)
                for cls, conf in drop.classes.items():
                    keep.classes[cls] = keep.classes.get(cls, 0.0) + conf
                for cls, n in drop.class_obs.items():
                    keep.class_obs[cls] = keep.class_obs.get(cls, 0) + n
                for mid in drop.marker_ids:
                    if mid not in keep.marker_ids:
                        keep.marker_ids.append(mid)
                for uid in drop.uavs:
                    if uid not in keep.uavs:
                        keep.uavs.append(uid)
                keep.observations += drop.observations
                keep.first_s, keep.last_s = min(keep.first_s, drop.first_s), max(keep.last_s, drop.last_s)
                if keep is b:
                    self.items[i] = b
                    a = b
                    a_majority = max(a.classes, key=a.classes.get)
                del self.items[j]
                merged += 1
            i += 1
        return merged

    def pending(self) -> List[Candidate]:
        """Worth a low-altitude look, oldest first. Consumed by a future planner; nothing flies on it yet."""
        return sorted((c for c in self.items if c.state != "VERIFIED" and c.observations >= self.min_obs),
                      key=lambda c: (c.first_s, c.candidate_id))

    def summary(self) -> Dict[str, Any]:
        return {"total": len(self.items), "pending": len(self.pending()), "refused": self.refused,
                "verified": sum(c.state == "VERIFIED" for c in self.items),
                "ambiguous": sum(c.state == "AMBIGUOUS" for c in self.items), "items": [c.as_dict() for c in self.items]}


def object_marker_id(candidate_id: str) -> int:
    """A negative, ArUco-disjoint synthetic id for an object-only verified candidate's registry/report slot.
    ArUco ids are 0-49 (DICT_4X4_50), always non-negative, so a negative id never collides with a real marker.
    Deterministic from the candidate id (e.g. "CAND_0005" -> -5)."""
    return -int(candidate_id.rsplit("_", 1)[1])


def search_observation_allowed(phase, pose, point, extent, *, recovering=False, min_altitude_m=5.0):
    """Require a search-time pose and projected target inside the permitted search rectangle.

    The caller must provide a point projected using a known camera attitude.
    """
    if phase != "SEARCH" or recovering or pose is None:
        return False
    try:
        xmin, xmax, ymin, ymax = extent
        values = (pose.x, pose.y, pose.z, *point, *extent)
        if getattr(pose, "gimbal_q", None) is not None:
            values = values + tuple(pose.gimbal_q)
        return (all(math.isfinite(v) for v in values) and pose.z >= min_altitude_m
                and all(xmin <= p[0] <= xmax and ymin <= p[1] <= ymax
                        for p in ((pose.x, pose.y), point)))
    except (TypeError, ValueError, AttributeError):
        return False
