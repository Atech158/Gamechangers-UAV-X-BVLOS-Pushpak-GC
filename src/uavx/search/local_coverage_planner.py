"""
Local Coverage Planner for Systematic and Adaptive Chunk Scanning.
Generates systematic coverage tracks (boustrophedon lawnmower patterns) based on
camera footprint, integrates DirectionalScoreFuser for adaptive re-ordering,
prioritizes ArUco candidate inspection, and guarantees complete chunk coverage.
"""

from __future__ import annotations

import enum
import logging
import math
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Tuple

from uavx.search.chunk_types import ChunkMetadata, ScanReport
from uavx.search.directional_scoring import DirectionalScoreFuser, WaypointCandidate
from uavx.search.local_scan_map import LocalScanMap

logger = logging.getLogger(__name__)


class PlannerState(enum.Enum):
    IDLE = "IDLE"
    SCANNING = "SCANNING"
    VERIFYING_CANDIDATE = "VERIFYING_CANDIDATE"
    COMPLETED = "COMPLETED"
    INTERRUPTED = "INTERRUPTED"


@dataclass
class PlannerConfig:
    survey_altitude_m: float = 22.0
    verification_altitude_m: float = 16.0
    lane_overlap_ratio: float = 0.25  # 25% lateral overlap between swaths
    hfov_deg: float = 60.0
    vfov_deg: float = 45.0
    waypoint_acceptance_radius_m: float = 2.5
    min_coverage_ratio: float = 0.90
    max_horizontal_speed_mps: float = 4.0


class LocalCoveragePlanner:
    """
    Local trajectory and waypoint generator for scanning a single chunk.
    Ensures complete coverage without silently skipping areas.
    """

    def __init__(
        self,
        chunk: ChunkMetadata,
        scan_map: Optional[LocalScanMap] = None,
        config: Optional[PlannerConfig] = None,
        score_fuser: Optional[DirectionalScoreFuser] = None,
    ):
        self.chunk = chunk
        self.config = config or PlannerConfig()
        self.scan_map = scan_map or LocalScanMap(
            chunk=chunk,
            subcell_size_m=2.0,
            required_coverage_ratio=self.config.min_coverage_ratio,
        )
        self.score_fuser = score_fuser or DirectionalScoreFuser()

        self.state = PlannerState.IDLE
        self.systematic_waypoints: List[Tuple[float, float, float]] = []
        self.current_wp_index: int = 0
        self.active_waypoint: Optional[Tuple[float, float, float]] = None
        self.current_candidate_target: Optional[str] = None

        self._generate_systematic_tracks()

    def _calculate_swath_width(self, altitude_m: float) -> float:
        """Ground swath width based on horizontal FOV and overlap."""
        raw_width = 2.0 * altitude_m * math.tan(math.radians(self.config.hfov_deg / 2.0))
        effective_width = raw_width * (1.0 - self.config.lane_overlap_ratio)
        return max(4.0, effective_width)

    def _generate_systematic_tracks(self) -> None:
        """
        Generate boustrophedon (lawnmower) survey waypoints covering the chunk.
        """
        swath_width = self._calculate_swath_width(self.config.survey_altitude_m)
        margin = swath_width / 2.0

        x_start = self.chunk.x_min + min(margin, (self.chunk.x_max - self.chunk.x_min) / 4.0)
        x_end = self.chunk.x_max - min(margin, (self.chunk.x_max - self.chunk.x_min) / 4.0)

        y_min = self.chunk.y_min + margin
        y_max = self.chunk.y_max - margin

        if y_max <= y_min or x_end <= x_start:
            # Fallback for very small chunks
            cx, cy = self.chunk.center
            self.systematic_waypoints = [(cx, cy, self.config.survey_altitude_m)]
            return

        waypoints: List[Tuple[float, float, float]] = []
        num_lanes = max(1, int(math.ceil((x_end - x_start) / swath_width)) + 1)
        actual_step = (x_end - x_start) / max(1, (num_lanes - 1)) if num_lanes > 1 else 0.0

        for i in range(num_lanes):
            x = x_start + i * actual_step
            # Alternate sweep direction: Up on even lanes, Down on odd lanes
            if i % 2 == 0:
                waypoints.append((x, y_min, self.config.survey_altitude_m))
                waypoints.append((x, y_max, self.config.survey_altitude_m))
            else:
                waypoints.append((x, y_max, self.config.survey_altitude_m))
                waypoints.append((x, y_min, self.config.survey_altitude_m))

        self.systematic_waypoints = waypoints
        self.current_wp_index = 0
        if self.systematic_waypoints:
            self.active_waypoint = self.systematic_waypoints[0]
            self.state = PlannerState.SCANNING

    def update_uav_pose(
        self,
        current_pos: Tuple[float, float, float],
        roll_deg: float = 0.0,
        pitch_deg: float = 0.0,
        yaw_deg: float = 0.0,
        image_quality: float = 1.0,
    ) -> None:
        """
        Incorporate current UAV observation into the private local map.
        Check if current active waypoint has been reached.
        """
        cx, cy, cz = current_pos
        self.scan_map.record_camera_observation(
            uav_x=cx,
            uav_y=cy,
            uav_z=cz,
            roll_deg=roll_deg,
            pitch_deg=pitch_deg,
            yaw_deg=yaw_deg,
            hfov_deg=self.config.hfov_deg,
            vfov_deg=self.config.vfov_deg,
            image_quality=image_quality,
        )

        # Check waypoint completion
        if self.active_waypoint is not None:
            dist = math.hypot(cx - self.active_waypoint[0], cy - self.active_waypoint[1])
            if dist <= self.config.waypoint_acceptance_radius_m:
                logger.debug(
                    "[CoveragePlanner] Waypoint (%0.1f, %0.1f) reached (dist=%0.2fm)",
                    self.active_waypoint[0], self.active_waypoint[1], dist
                )
                self._advance_waypoint(current_pos)

        # Check chunk completion criteria
        if self.scan_map.is_scan_complete() and len(self.scan_map.candidates) == 0:
            self.state = PlannerState.COMPLETED

    def _advance_waypoint(self, current_pos: Tuple[float, float, float]) -> None:
        """Move to the next waypoint or complete the scan."""
        if self.state == PlannerState.VERIFYING_CANDIDATE:
            # Done verifying candidate, return to systematic scanning
            self.current_candidate_target = None
            self.state = PlannerState.SCANNING

        self.current_wp_index += 1
        if self.current_wp_index < len(self.systematic_waypoints):
            self.active_waypoint = self.systematic_waypoints[self.current_wp_index]
        else:
            # Systematic tracks finished: check if remaining gaps exist
            if not self.scan_map.is_scan_complete():
                unseen = self.scan_map.get_unobserved_subcells()
                if unseen:
                    # Target the centroid or closest unseen subcell
                    unseen.sort(key=lambda p: math.hypot(p[0] - current_pos[0], p[1] - current_pos[1]))
                    target_x, target_y = unseen[0]
                    self.active_waypoint = (target_x, target_y, self.config.survey_altitude_m)
                    logger.info("[CoveragePlanner] Targeting remaining gap subcell at (%0.1f, %0.1f)", target_x, target_y)
                    return

            self.active_waypoint = None
            if self.scan_map.is_scan_complete():
                self.state = PlannerState.COMPLETED
            else:
                self.state = PlannerState.INTERRUPTED

    def get_next_waypoint(
        self,
        current_pos: Tuple[float, float, float],
        other_uav_positions: Optional[List[Tuple[float, float, float]]] = None,
        ai_guidance_direction: Optional[Tuple[float, float]] = None,
        battery_pct: float = 100.0,
    ) -> Optional[Tuple[float, float, float]]:
        """
        Compute the next short-horizon waypoint.
        Prioritizes candidate verification if present, then checks for directional fusion,
        and defaults to systematic tracks.
        """
        if self.state in (PlannerState.COMPLETED, PlannerState.INTERRUPTED):
            return None

        # 1. Candidate verification priority
        if self.scan_map.candidates and self.state != PlannerState.VERIFYING_CANDIDATE:
            # Pick highest confidence unverified candidate
            candidates_list = sorted(
                self.scan_map.candidates.values(),
                key=lambda c: c.confidence,
                reverse=True,
            )
            top_cand = candidates_list[0]
            self.current_candidate_target = top_cand.candidate_id
            self.state = PlannerState.VERIFYING_CANDIDATE
            self.active_waypoint = (
                top_cand.estimated_x,
                top_cand.estimated_y,
                self.config.verification_altitude_m,
            )
            logger.info(
                "[CoveragePlanner] Prioritizing candidate %s at (%0.1f, %0.1f, %0.1f)",
                top_cand.candidate_id, top_cand.estimated_x, top_cand.estimated_y, self.config.verification_altitude_m
            )
            return self.active_waypoint

        # 2. If actively verifying candidate, maintain that waypoint
        if self.state == PlannerState.VERIFYING_CANDIDATE and self.active_waypoint is not None:
            return self.active_waypoint

        # 3. Directional score fusion when AI guidance is present
        if ai_guidance_direction is not None and self.active_waypoint is not None:
            # Form candidate deviations around current target
            step = 5.0
            dx, dy = ai_guidance_direction
            cand_list: List[WaypointCandidate] = []

            # Option A: Systematic track waypoint
            wp_a = self.active_waypoint
            dist_a = math.hypot(wp_a[0] - current_pos[0], wp_a[1] - current_pos[1])
            heading_a = math.degrees(math.atan2(wp_a[1] - current_pos[1], wp_a[0] - current_pos[0])) % 360.0
            cand_list.append(WaypointCandidate(
                target_pos=wp_a,
                heading_deg=heading_a,
                distance_m=dist_a,
                score_coverage=0.8,
                score_ai_interest=0.2,
                score_distance_cost=min(1.0, dist_a / 50.0),
            ))

            # Option B: AI guided offset
            ai_target = (
                min(max(self.chunk.x_min + 2.0, current_pos[0] + dx * step), self.chunk.x_max - 2.0),
                min(max(self.chunk.y_min + 2.0, current_pos[1] + dy * step), self.chunk.y_max - 2.0),
                self.config.survey_altitude_m,
            )
            dist_b = math.hypot(ai_target[0] - current_pos[0], ai_target[1] - current_pos[1])
            heading_b = math.degrees(math.atan2(ai_target[1] - current_pos[1], ai_target[0] - current_pos[0])) % 360.0
            cand_list.append(WaypointCandidate(
                target_pos=ai_target,
                heading_deg=heading_b,
                distance_m=dist_b,
                score_coverage=0.5,
                score_ai_interest=0.9,
                score_distance_cost=min(1.0, dist_b / 50.0),
            ))

            decision = self.score_fuser.evaluate_candidates(
                current_pos=current_pos,
                candidates=cand_list,
                other_uav_positions=other_uav_positions,
                battery_pct=battery_pct,
            )
            if decision:
                return decision.target_pos

        # 4. Standard systematic track waypoint
        return self.active_waypoint

    def interrupt_scan(self, reason: str = "Safety or network recovery") -> None:
        """Interrupt active scanning, leaving chunk incomplete."""
        logger.warning("[CoveragePlanner] Scan interrupted for chunk %s: %s", self.chunk.chunk_id, reason)
        self.state = PlannerState.INTERRUPTED
        self.active_waypoint = None

    def resume_scan(self) -> None:
        """Resume an interrupted scan from remaining gaps or systematic index."""
        if self.state == PlannerState.COMPLETED:
            return
        self.state = PlannerState.SCANNING
        if self.current_wp_index < len(self.systematic_waypoints):
            self.active_waypoint = self.systematic_waypoints[self.current_wp_index]
        else:
            unseen = self.scan_map.get_unobserved_subcells()
            if unseen:
                self.active_waypoint = (unseen[0][0], unseen[0][1], self.config.survey_altitude_m)
            else:
                self.state = PlannerState.COMPLETED

    def get_scan_report(self, uav_id: str) -> ScanReport:
        """Generate final scan report for GCS validation."""
        return self.scan_map.generate_scan_report(uav_id)
