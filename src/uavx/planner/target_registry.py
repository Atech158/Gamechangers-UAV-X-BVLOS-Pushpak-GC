"""
Mission state for targets found by the camera, and for what the search has already looked at (Phase 2E).

Discovered targets are separate from MissionPlanner's tasks on purpose. A planner task holds coordinates someone supplied
(a test waypoint or an injected task), so it must never be the competition's discovery path. A discovered target exists
only because a camera saw it. Adding one here commands nothing, so existing single-UAV missions are unaffected.

This holds data and offers queries. The adaptive search and the allocation algorithm are later work.
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field
from enum import Enum
from typing import Any, Dict, List, Optional, Tuple


class ReportingState(str, Enum):
    DETECTED = "DETECTED"                  # confirmed by the camera; no report yet
    REPORT_SENT = "REPORT_SENT"            # in the network
    GCS_PARTIAL = "GCS_PARTIAL"            # the GCS has the report but not verified evidence
    GCS_CONFIRMED = "GCS_CONFIRMED"        # the GCS holds the report and verified evidence
    LATE = "LATE"                          # confirmed by the GCS, after the deadline


_STATE_ORDER = [ReportingState.DETECTED, ReportingState.REPORT_SENT, ReportingState.GCS_PARTIAL,
                ReportingState.LATE, ReportingState.GCS_CONFIRMED]


@dataclass
class DiscoveredTarget:
    marker_id: int
    detection_id: str
    source: str                            # always "CAMERA": what makes this different from a planner task
    first_uav: str
    detected_at_s: float                   # simulated seconds
    estimated_enu: Tuple[float, float]
    confidence: float
    reporting_state: ReportingState = ReportingState.DETECTED
    observers: List[str] = field(default_factory=list)
    sightings: int = 0
    last_seen_s: float = 0.0
    position_conflicts: int = 0
    position_steady: bool = True           # False: estimated during a manoeuvre, to be replaced by a steady sighting
    area_previously_surveyed: bool = False     # the area was seen without this target: it appeared later
    assigned_uav: Optional[str] = None
    revisit_due_s: Optional[float] = None
    _sum_x: float = 0.0
    _sum_y: float = 0.0
    _count: int = 0

    def as_dict(self) -> Dict[str, Any]:
        out = {k: v for k, v in asdict(self).items() if not k.startswith("_")}
        out["reporting_state"] = self.reporting_state.value
        return out


@dataclass(frozen=True)
class TaskCandidate:
    """What a later allocator receives. It carries an estimate from the camera and nothing else about the target."""
    marker_id: int
    estimated_enu: Tuple[float, float]
    confidence: float
    reporting_state: str
    detected_at_s: float
    assigned_uav: Optional[str]


class TargetRegistry:
    """One record per marker id, however many observations or vehicles saw it."""

    def __init__(self, conflict_gate_m: float = 15.0):
        self.conflict_gate_m = float(conflict_gate_m)    # official sites are at least 15 m apart
        self.targets: Dict[int, DiscoveredTarget] = {}
        self.duplicate_observations = 0

    def add_detection(self, marker_id: int, detection_id: str, uav_id: str, detected_at_s: float,
                      estimated_enu: Tuple[float, float], confidence: float,
                      coverage: Optional["CoverageGrid"] = None, position_steady: bool = True) -> Tuple[DiscoveredTarget, bool]:
        """Returns the record and whether this marker is new. A repeat updates the record and creates no second target."""
        existing = self.targets.get(marker_id)
        if existing is not None:
            self.duplicate_observations += 1
            self.observe(marker_id, uav_id, estimated_enu, detected_at_s)
            return existing, False
        target = DiscoveredTarget(marker_id, detection_id, "CAMERA", uav_id, detected_at_s, tuple(estimated_enu),
                                  float(confidence), observers=[uav_id], last_seen_s=detected_at_s,
                                  position_steady=position_steady)
        target.area_previously_surveyed = bool(coverage and coverage.was_surveyed_before(estimated_enu, detected_at_s))
        self.targets[marker_id] = target
        return target, True

    def observe(self, marker_id: int, uav_id: str, estimated_enu: Tuple[float, float], seen_at_s: float,
                steady: bool = True) -> None:
        """
        A further sighting refines the position. One far from the estimate is counted and left out of it. An unsteady
        sighting never moves the estimate, and the first steady one replaces an estimate made during a manoeuvre.
        """
        target = self.targets.get(marker_id)
        if target is None:
            return
        target.sightings += 1
        target.last_seen_s = max(target.last_seen_s, seen_at_s)
        if uav_id not in target.observers:
            target.observers.append(uav_id)
        if not steady:
            return
        if not target.position_steady:
            target.position_steady = True
            target._sum_x, target._sum_y, target._count = 0.0, 0.0, 0
            target.estimated_enu = (round(estimated_enu[0], 2), round(estimated_enu[1], 2))
        if math.hypot(estimated_enu[0] - target.estimated_enu[0],
                      estimated_enu[1] - target.estimated_enu[1]) > self.conflict_gate_m:
            target.position_conflicts += 1
            return
        target._sum_x += estimated_enu[0]
        target._sum_y += estimated_enu[1]
        target._count += 1
        target.estimated_enu = (round(target._sum_x / target._count, 2), round(target._sum_y / target._count, 2))

    def update_reporting_state(self, marker_id: int, state: ReportingState) -> None:
        """Moves forward only: a duplicate or late packet cannot undo a confirmed report."""
        target = self.targets.get(marker_id)
        if target is not None and _STATE_ORDER.index(state) > _STATE_ORDER.index(target.reporting_state):
            target.reporting_state = state

    def schedule_revisit(self, marker_id: int, due_s: float) -> None:
        if marker_id in self.targets:
            self.targets[marker_id].revisit_due_s = float(due_s)

    def assign(self, marker_id: int, uav_id: Optional[str]) -> None:
        if marker_id in self.targets:
            self.targets[marker_id].assigned_uav = uav_id

    def task_candidates(self) -> List[TaskCandidate]:
        """Interface for later multi-UAV allocation, oldest first. Reads state only."""
        return [TaskCandidate(t.marker_id, t.estimated_enu, t.confidence, t.reporting_state.value, t.detected_at_s,
                              t.assigned_uav)
                for t in sorted(self.targets.values(), key=lambda t: t.detected_at_s)]

    def summary(self) -> Dict[str, Any]:
        return {"targets_discovered": len(self.targets), "duplicate_observations": self.duplicate_observations,
                "appeared_in_surveyed_area": sum(t.area_previously_surveyed for t in self.targets.values()),
                "targets": [t.as_dict() for t in sorted(self.targets.values(), key=lambda t: t.detected_at_s)]}


class CoverageGrid:
    """
    When each cell of the search area was last in a camera footprint. Sites appear over 30 simulated minutes, so being
    seen once does not make a cell finished: the useful question is how long ago it was seen, and revisit queries answer
    that. Times are simulated seconds.
    """

    def __init__(self, extent: Tuple[float, float, float, float], cell_m: float = 25.0):
        self.xmin, self.xmax, self.ymin, self.ymax = (float(v) for v in extent)
        self.cell_m = float(cell_m)
        self.nx = max(1, int(math.ceil((self.xmax - self.xmin) / self.cell_m)))
        self.ny = max(1, int(math.ceil((self.ymax - self.ymin) / self.cell_m)))
        self._last: Dict[Tuple[int, int], float] = {}
        self._first: Dict[Tuple[int, int], float] = {}
        self._views: Dict[Tuple[int, int], int] = {}

    def _cell(self, x: float, y: float) -> Optional[Tuple[int, int]]:
        if not (self.xmin <= x <= self.xmax and self.ymin <= y <= self.ymax):
            return None
        return (min(self.nx - 1, int((x - self.xmin) / self.cell_m)), min(self.ny - 1, int((y - self.ymin) / self.cell_m)))

    def center(self, cell: Tuple[int, int]) -> Tuple[float, float]:
        return (self.xmin + (cell[0] + 0.5) * self.cell_m, self.ymin + (cell[1] + 0.5) * self.cell_m)

    def mark_footprint(self, x: float, y: float, half_width_m: float, half_height_m: float, now_s: float) -> int:
        """Mark cells whose centre lies inside an axis-aligned footprint. Returns how many were marked."""
        marked = 0
        i0 = max(0, int((x - half_width_m - self.xmin) / self.cell_m))
        i1 = min(self.nx - 1, int((x + half_width_m - self.xmin) / self.cell_m))
        j0 = max(0, int((y - half_height_m - self.ymin) / self.cell_m))
        j1 = min(self.ny - 1, int((y + half_height_m - self.ymin) / self.cell_m))
        for i in range(i0, i1 + 1):
            for j in range(j0, j1 + 1):
                cx, cy = self.center((i, j))
                if abs(cx - x) <= half_width_m and abs(cy - y) <= half_height_m:
                    cell = (i, j)
                    self._first.setdefault(cell, now_s)
                    self._last[cell] = max(self._last.get(cell, now_s), now_s)
                    self._views[cell] = self._views.get(cell, 0) + 1
                    marked += 1
        return marked

    def was_surveyed_before(self, position: Tuple[float, float], before_s: float, guard_s: float = 5.0) -> bool:
        """Had this cell been seen at least `guard_s` before? The guard skips the same pass that made the detection."""
        cell = self._cell(position[0], position[1])
        return cell is not None and self._first.get(cell, math.inf) <= before_s - guard_s

    def last_seen(self, position: Tuple[float, float]) -> Optional[float]:
        cell = self._cell(position[0], position[1])
        return None if cell is None else self._last.get(cell)

    def cells_due_for_revisit(self, now_s: float, max_age_s: float, limit: Optional[int] = None) -> List[Tuple[float, float]]:
        """Centres of never-seen cells, then of cells unseen for `max_age_s`, stalest first. A query, not a route."""
        due: List[Tuple[float, Tuple[int, int]]] = []
        for i in range(self.nx):
            for j in range(self.ny):
                last = self._last.get((i, j), -math.inf)
                if now_s - last >= max_age_s:
                    due.append((last, (i, j)))
        due.sort(key=lambda entry: entry[0])
        cells = [self.center(cell) for _, cell in due]
        return cells if limit is None else cells[:limit]

    def fraction_seen(self) -> float:
        return len(self._last) / float(self.nx * self.ny)

    def summary(self, now_s: Optional[float] = None) -> Dict[str, Any]:
        out: Dict[str, Any] = {"cell_m": self.cell_m, "cells_total": self.nx * self.ny, "cells_seen": len(self._last),
                               "fraction_seen": round(self.fraction_seen(), 4)}
        if now_s is not None and self._last:
            out["oldest_seen_age_s"] = round(now_s - min(self._last.values()), 1)
        return out


def footprint_half_extents(height_m: float, hfov_rad: float, width: int = 640, image_height: int = 480) -> Tuple[float, float]:
    """Half the ground footprint of a nadir camera. Conservative for coverage: uses the shorter side for both axes."""
    half_w = max(height_m, 0.0) * math.tan(hfov_rad / 2.0)
    half_h = half_w * image_height / float(width)
    return half_h, half_h
