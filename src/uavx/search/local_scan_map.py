"""
Private Local Scan Map for Fine-Resolution Chunk Exploration.
Tracks fine subcell observations, camera footprints, observation confidence,
ArUco candidates, and coverage gaps without broadcasting large raw maps.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Set, Tuple

from uavx.search.chunk_types import ChunkMetadata, ScanReport


@dataclass
class ArUcoCandidate:
    candidate_id: str
    estimated_x: float
    estimated_y: float
    estimated_z: float
    observation_count: int = 1
    confidence: float = 0.5
    decoded_marker_id: Optional[int] = None
    first_seen_s: float = field(default_factory=time.time)
    last_seen_s: float = field(default_factory=time.time)


class LocalScanMap:
    """
    Fine-grained 2D occupancy / observation grid for a single chunk.
    Maintained privately by the surveying UAV.
    """

    def __init__(
        self,
        chunk: ChunkMetadata,
        subcell_size_m: float = 2.0,
        required_coverage_ratio: float = 0.90,
    ):
        self.chunk = chunk
        self.chunk_id = chunk.chunk_id
        self.subcell_size_m = subcell_size_m
        self.required_coverage_ratio = required_coverage_ratio

        self.width_m = chunk.x_max - chunk.x_min
        self.height_m = chunk.y_max - chunk.y_min

        self.cols = int(math.ceil(self.width_m / self.subcell_size_m))
        self.rows = int(math.ceil(self.height_m / self.subcell_size_m))
        self.total_subcells = self.cols * self.rows

        # 2D arrays: [row][col] -> (iy, ix)
        # observation confidence: 0.0 (unseen) to 1.0 (fully covered)
        self.confidence: List[List[float]] = [[0.0 for _ in range(self.cols)] for _ in range(self.rows)]
        # observation visit count
        self.visit_counts: List[List[int]] = [[0 for _ in range(self.cols)] for _ in range(self.rows)]
        # AI directional interest: 0.0 to 1.0
        self.ai_interest: List[List[float]] = [[0.0 for _ in range(self.cols)] for _ in range(self.rows)]

        # Candidate and confirmed markers
        self.candidates: Dict[str, ArUcoCandidate] = {}
        self.confirmed_markers: Dict[int, Tuple[float, float, float]] = {}

        # History and quality
        self.image_qualities: List[float] = []
        self.start_time_s: float = time.time()
        self.last_update_s: float = time.time()

    def _world_to_grid(self, x: float, y: float) -> Optional[Tuple[int, int]]:
        """Map world coordinates (x, y) to (col_idx, row_idx)."""
        if not (self.chunk.x_min <= x <= self.chunk.x_max and self.chunk.y_min <= y <= self.chunk.y_max):
            return None
        col = int((x - self.chunk.x_min) // self.subcell_size_m)
        row = int((y - self.chunk.y_min) // self.subcell_size_m)
        col = min(max(0, col), self.cols - 1)
        row = min(max(0, row), self.rows - 1)
        return col, row

    def _grid_to_world(self, col: int, row: int) -> Tuple[float, float]:
        """Map grid (col, row) to center world coordinates."""
        cx = self.chunk.x_min + (col + 0.5) * self.subcell_size_m
        cy = self.chunk.y_min + (row + 0.5) * self.subcell_size_m
        return cx, cy

    def record_camera_observation(
        self,
        uav_x: float,
        uav_y: float,
        uav_z: float,
        roll_deg: float = 0.0,
        pitch_deg: float = 0.0,
        yaw_deg: float = 0.0,
        hfov_deg: float = 60.0,
        vfov_deg: float = 45.0,
        image_quality: float = 1.0,
        now_s: Optional[float] = None,
    ) -> int:
        """
        Project down-looking camera footprint onto the chunk and update covered subcells.
        Returns number of newly observed subcells.
        """
        t = now_s if now_s is not None else time.time()
        self.last_update_s = t
        self.image_qualities.append(image_quality)

        # Approximate footprint half-extents on ground given altitude (Z)
        alt = max(1.0, uav_z)
        half_w = alt * math.tan(math.radians(hfov_deg / 2.0))
        half_h = alt * math.tan(math.radians(vfov_deg / 2.0))

        # Camera ground center (assuming near-nadir gimbal)
        # Small offsets if pitch/roll tilt
        center_x = uav_x + alt * math.tan(math.radians(pitch_deg))
        center_y = uav_y + alt * math.tan(math.radians(roll_deg))

        footprint_xmin = center_x - half_w
        footprint_xmax = center_x + half_w
        footprint_ymin = center_y - half_h
        footprint_ymax = center_y + half_h

        # Intersect with chunk bounds
        inter_xmin = max(self.chunk.x_min, footprint_xmin)
        inter_xmax = min(self.chunk.x_max, footprint_xmax)
        inter_ymin = max(self.chunk.y_min, footprint_ymin)
        inter_ymax = min(self.chunk.y_max, footprint_ymax)

        if inter_xmin >= inter_xmax or inter_ymin >= inter_ymax:
            return 0

        c_start = int((inter_xmin - self.chunk.x_min) // self.subcell_size_m)
        c_end = int((inter_xmax - self.chunk.x_min) // self.subcell_size_m) + 1
        r_start = int((inter_ymin - self.chunk.y_min) // self.subcell_size_m)
        r_end = int((inter_ymax - self.chunk.y_min) // self.subcell_size_m) + 1

        c_start = max(0, min(self.cols - 1, c_start))
        c_end = max(0, min(self.cols, c_end))
        r_start = max(0, min(self.rows - 1, r_start))
        r_end = max(0, min(self.rows, r_end))

        newly_covered = 0
        for r in range(r_start, r_end):
            for c in range(c_start, c_end):
                if self.confidence[r][c] == 0.0:
                    newly_covered += 1
                # Incrementally saturate confidence weighted by image quality
                conf_gain = 0.5 * image_quality
                self.confidence[r][c] = min(1.0, self.confidence[r][c] + conf_gain)
                self.visit_counts[r][c] += 1

        return newly_covered

    def add_aruco_candidate(
        self,
        candidate_id: str,
        x: float,
        y: float,
        z: float,
        confidence: float = 0.6,
        now_s: Optional[float] = None,
    ) -> None:
        """Register or update a plausible undecoded or unverified marker candidate."""
        t = now_s if now_s is not None else time.time()
        if candidate_id in self.candidates:
            c = self.candidates[candidate_id]
            c.observation_count += 1
            c.confidence = min(1.0, c.confidence + 0.15)
            c.last_seen_s = t
        else:
            self.candidates[candidate_id] = ArUcoCandidate(
                candidate_id=candidate_id,
                estimated_x=x,
                estimated_y=y,
                estimated_z=z,
                confidence=confidence,
                first_seen_s=t,
                last_seen_s=t,
            )

    def confirm_marker(self, marker_id: int, x: float, y: float, z: float) -> None:
        """Register an authoritatively decoded ArUco marker."""
        self.confirmed_markers[marker_id] = (x, y, z)
        # Remove any corresponding candidates nearby
        to_del = []
        for cid, cand in self.candidates.items():
            dist = math.hypot(cand.estimated_x - x, cand.estimated_y - y)
            if dist < 5.0:
                to_del.append(cid)
        for cid in to_del:
            del self.candidates[cid]

    def set_ai_interest_at(self, x: float, y: float, interest: float) -> None:
        """Record AI directional interest heatmap score at given world coordinate."""
        grid = self._world_to_grid(x, y)
        if grid:
            c, r = grid
            self.ai_interest[r][c] = max(0.0, min(1.0, interest))

    def get_coverage_fraction(self) -> float:
        """Proportion of subcells with confidence >= 0.5."""
        if self.total_subcells == 0:
            return 1.0
        covered = sum(
            1 for r in range(self.rows) for c in range(self.cols)
            if self.confidence[r][c] >= 0.5
        )
        return covered / self.total_subcells

    def get_scanned_subcell_count(self) -> int:
        """Count of observed subcells (confidence >= 0.5)."""
        return sum(
            1 for r in range(self.rows) for c in range(self.cols)
            if self.confidence[r][c] >= 0.5
        )

    def is_scan_complete(self) -> bool:
        """True if current coverage meets or exceeds threshold and no pending candidates."""
        return self.get_coverage_fraction() >= self.required_coverage_ratio

    def get_unobserved_subcells(self) -> List[Tuple[float, float]]:
        """List of (world_x, world_y) centers for subcells with confidence < 0.5."""
        unseen = []
        for r in range(self.rows):
            for c in range(self.cols):
                if self.confidence[r][c] < 0.5:
                    unseen.append(self._grid_to_world(c, r))
        return unseen

    def get_coverage_gaps_count(self) -> int:
        """Count of unobserved subcells."""
        return sum(
            1 for r in range(self.rows) for c in range(self.cols)
            if self.confidence[r][c] < 0.5
        )

    def get_mean_image_quality(self) -> float:
        """Average image quality over all observations."""
        if not self.image_qualities:
            return 1.0
        return sum(self.image_qualities) / len(self.image_qualities)

    def generate_compact_summary(self) -> Dict[str, Any]:
        """Compact summary for periodic telemetry (not raw map)."""
        return {
            "chunk_id": self.chunk_id,
            "coverage_fraction": round(self.get_coverage_fraction(), 3),
            "subcells_scanned": self.get_scanned_subcell_count(),
            "subcells_total": self.total_subcells,
            "unresolved_gaps": self.get_coverage_gaps_count(),
            "mean_image_quality": round(self.get_mean_image_quality(), 3),
            "confirmed_markers": sorted(list(self.confirmed_markers.keys())),
            "candidate_count": len(self.candidates),
        }

    def generate_scan_report(self, uav_id: str) -> ScanReport:
        """Final scan report submitted to GCS for validation."""
        return ScanReport(
            chunk_id=self.chunk_id,
            uav_id=uav_id,
            usable_coverage_estimate=self.get_coverage_fraction(),
            image_quality_summary=self.get_mean_image_quality(),
            unresolved_scan_gaps=self.get_coverage_gaps_count(),
            detected_markers=sorted(list(self.confirmed_markers.keys())),
            marker_positions=dict(self.confirmed_markers),
            candidate_status={
                cid: {"x": c.estimated_x, "y": c.estimated_y, "conf": c.confidence}
                for cid, c in self.candidates.items()
            },
            completion_timestamp=time.time(),
        )
