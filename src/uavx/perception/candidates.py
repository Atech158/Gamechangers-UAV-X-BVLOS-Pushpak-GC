"""
High-altitude candidates and their low-altitude verification. Pure bookkeeping: no vehicle command, no report, no clock.

A detector box or a high-altitude marker sighting only ever creates a CANDIDATE. A candidate becomes VERIFIED only by a
TargetDetection, i.e. a marker confirmed below the verification ceiling: that detection, and nothing here, starts the
10 s reporting clock. Two candidates equally able to explain one marker stay AMBIGUOUS; they are not resolved by guessing.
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
                else [c for c in self._near(enu) if not c.marker_ids])
        if near:
            c = near[0]
        elif len(self.items) >= self.MAX:
            self.refused += 1
            return None
        else:
            c = Candidate(f"CAND_{len(self.items) + 1:04d}", (float(enu[0]), float(enu[1])), stamp_s, stamp_s)
            self.items.append(c)
        c.observations += 1
        n = min(c.observations, 20)
        c.enu = (c.enu[0] + (enu[0] - c.enu[0]) / n, c.enu[1] + (enu[1] - c.enu[1]) / n)
        c.first_s, c.last_s = min(c.first_s, stamp_s), max(c.last_s, stamp_s)
        if class_name is not None:
            c.classes[class_name] = c.classes.get(class_name, 0.0) + float(confidence)
        if marker_id is not None and marker_id not in c.marker_ids:
            c.marker_ids.append(marker_id)
        if marker_id is not None and c.state == "AMBIGUOUS":
            c.state = "CANDIDATE"
        if uav_id not in c.uavs:
            c.uavs.append(uav_id)
        return c

    def verify(self, enu: XY, detection_id: str) -> Optional[Candidate]:
        """A marker was confirmed from low altitude. Links it to the ONE candidate it can belong to."""
        near = self._near(enu)
        open_ = [c for c in near if c.state != "VERIFIED"]
        if len(open_) == 1:
            open_[0].state, open_[0].verified_by = "VERIFIED", detection_id
            return open_[0]
        for c in open_:
            c.state = "AMBIGUOUS"
        return None

    def pending(self) -> List[Candidate]:
        """Worth a low-altitude look, oldest first. Consumed by a future planner; nothing flies on it yet."""
        return sorted((c for c in self.items if c.state != "VERIFIED" and c.observations >= self.min_obs),
                      key=lambda c: (c.first_s, c.candidate_id))

    def summary(self) -> Dict[str, Any]:
        return {"total": len(self.items), "pending": len(self.pending()), "refused": self.refused,
                "verified": sum(c.state == "VERIFIED" for c in self.items),
                "ambiguous": sum(c.state == "AMBIGUOUS" for c in self.items), "items": [c.as_dict() for c in self.items]}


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
