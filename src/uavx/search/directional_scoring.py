"""
Directional Score Fusion Engine for Short-Horizon Waypoint Selection.
Fuses visual interest, unscanned coverage gain, movement cost, overlap penalty,
and connectivity risk. Applies hard safety filters before weighted optimization.
"""

from __future__ import annotations

import logging
import math
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Tuple

logger = logging.getLogger(__name__)


@dataclass
class WaypointCandidate:
    """A candidate 3D position evaluated for short-horizon movement."""
    target_pos: Tuple[float, float, float]
    heading_deg: float
    distance_m: float
    score_coverage: float = 0.0
    score_ai_interest: float = 0.0
    score_distance_cost: float = 0.0
    score_overlap_penalty: float = 0.0
    score_connectivity: float = 1.0
    total_score: float = 0.0
    is_safe: bool = True
    safety_violation_reason: Optional[str] = None


@dataclass
class SelectedWaypointDecision:
    """The outcome of directional score fusion."""
    target_pos: Tuple[float, float, float]
    heading_deg: float
    total_score: float
    selection_reason: str
    candidates_evaluated: int
    scores_breakdown: Dict[str, float]


class DirectionalScoreFuser:
    """
    Fuses multiple exploration and tactical objectives to select optimal local waypoints.
    Enforces hard safety gates before scoring and uses heading hysteresis to avoid jitter.
    """

    def __init__(
        self,
        w_coverage: float = 0.40,
        w_ai_interest: float = 0.25,
        w_distance: float = 0.15,
        w_connectivity: float = 0.15,
        w_overlap: float = 0.05,
        hysteresis_bonus: float = 0.15,
        min_separation_m: float = 20.0,
        geofence_bounds: Tuple[float, float, float, float, float, float] = (-250.0, 250.0, -250.0, 250.0, 5.0, 100.0),
    ):
        self.w_coverage = w_coverage
        self.w_ai_interest = w_ai_interest
        self.w_distance = w_distance
        self.w_connectivity = w_connectivity
        self.w_overlap = w_overlap
        self.hysteresis_bonus = hysteresis_bonus
        self.min_separation_m = min_separation_m
        self.geofence_bounds = geofence_bounds  # (xmin, xmax, ymin, ymax, zmin, zmax)

        self._previous_selected_heading: Optional[float] = None
        self._current_committed_waypoint: Optional[Tuple[float, float, float]] = None

    def evaluate_candidates(
        self,
        current_pos: Tuple[float, float, float],
        candidates: List[WaypointCandidate],
        other_uav_positions: Optional[List[Tuple[float, float, float]]] = None,
        battery_pct: float = 100.0,
    ) -> Optional[SelectedWaypointDecision]:
        """
        Evaluate and score waypoint candidates.
        Applies hard safety filter first, then weights valid candidates.
        """
        if not candidates:
            return None

        xmin, xmax, ymin, ymax, zmin, zmax = self.geofence_bounds
        other_positions = other_uav_positions or []

        # 1. Hard Safety Gate
        valid_candidates: List[WaypointCandidate] = []
        for cand in candidates:
            tx, ty, tz = cand.target_pos

            # Geofence check
            if not (xmin <= tx <= xmax and ymin <= ty <= ymax and zmin <= tz <= zmax):
                cand.is_safe = False
                cand.safety_violation_reason = f"Geofence violation ({tx:.1f}, {ty:.1f}, {tz:.1f})"
                continue

            # Minimum 20m separation barrier against other fleet UAVs
            collision = False
            for ox, oy, oz in other_positions:
                dist_3d = math.sqrt((tx - ox) ** 2 + (ty - oy) ** 2 + (tz - oz) ** 2)
                if dist_3d < self.min_separation_m:
                    cand.is_safe = False
                    cand.safety_violation_reason = f"Collision risk with UAV at ({ox:.1f}, {oy:.1f}) dist={dist_3d:.1f}m < {self.min_separation_m}m"
                    collision = True
                    break
            if collision:
                continue

            cand.is_safe = True
            valid_candidates.append(cand)

        if not valid_candidates:
            logger.warning("[ScoreFuser] All %d waypoint candidates rejected by safety filters!", len(candidates))
            return None

        # 2. Weighted Optimization with Hysteresis
        for cand in valid_candidates:
            # Base weighted score
            score = (
                self.w_coverage * cand.score_coverage +
                self.w_ai_interest * cand.score_ai_interest +
                self.w_distance * (1.0 - cand.score_distance_cost) +
                self.w_connectivity * cand.score_connectivity -
                self.w_overlap * cand.score_overlap_penalty
            )

            # Heading hysteresis: penalize rapid oscillation by rewarding alignment with previous heading
            if self._previous_selected_heading is not None:
                heading_diff = abs(cand.heading_deg - self._previous_selected_heading)
                if heading_diff > 180.0:
                    heading_diff = 360.0 - heading_diff
                alignment = max(0.0, 1.0 - (heading_diff / 180.0))
                score += self.hysteresis_bonus * alignment

            cand.total_score = max(0.0, score)

        # 3. Select best candidate
        valid_candidates.sort(key=lambda c: c.total_score, reverse=True)
        best = valid_candidates[0]

        self._previous_selected_heading = best.heading_deg
        self._current_committed_waypoint = best.target_pos

        reason = (
            f"cov={best.score_coverage:.2f}, ai={best.score_ai_interest:.2f}, "
            f"dist_cost={best.score_distance_cost:.2f}, conn={best.score_connectivity:.2f}"
        )

        return SelectedWaypointDecision(
            target_pos=best.target_pos,
            heading_deg=best.heading_deg,
            total_score=best.total_score,
            selection_reason=reason,
            candidates_evaluated=len(candidates),
            scores_breakdown={
                "coverage": best.score_coverage,
                "ai_interest": best.score_ai_interest,
                "distance_cost": best.score_distance_cost,
                "connectivity": best.score_connectivity,
                "overlap_penalty": best.score_overlap_penalty,
                "total": best.total_score,
            },
        )
