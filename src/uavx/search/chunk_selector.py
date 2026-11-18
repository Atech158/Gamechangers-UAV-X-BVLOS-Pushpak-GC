"""
Hierarchical Global Chunk Selector for Fleet Allocation.
Selects optimal chunks based on distance, coverage gain, relay proximity,
battery reserve, and lease availability while preventing duplicate assignments.
"""

from __future__ import annotations

import logging
import math
import time
from typing import Any, Dict, List, Optional, Tuple

from uavx.search.chunk_types import ChunkMetadata, ChunkState
from uavx.search.global_chunk_map import GlobalChunkMap

logger = logging.getLogger(__name__)


class HierarchicalChunkSelector:
    """
    Evaluates global chunk candidates and assigns optimal chunks to surveying UAVs.
    """

    def __init__(
        self,
        global_chunk_map: GlobalChunkMap,
        w_distance: float = 0.40,
        w_coverage: float = 0.30,
        w_connectivity: float = 0.20,
        w_priority: float = 0.10,
        min_battery_to_assign_pct: float = 25.0,
    ):
        self.global_map = global_chunk_map
        self.w_distance = w_distance
        self.w_coverage = w_coverage
        self.w_connectivity = w_connectivity
        self.w_priority = w_priority
        self.min_battery_to_assign_pct = min_battery_to_assign_pct

    def select_best_chunk(
        self,
        uav_id: str,
        current_pos: Tuple[float, float, float],
        battery_pct: float,
        relay_positions: Optional[List[Tuple[float, float, float]]] = None,
        gcs_pos: Tuple[float, float, float] = (-365.0, 0.0, 1.5),
        now_s: Optional[float] = None,
    ) -> Optional[ChunkMetadata]:
        """
        Rank all available chunks and lease the best candidate for the calling UAV.
        """
        t = now_s if now_s is not None else time.time()

        # Hard battery check
        if battery_pct < self.min_battery_to_assign_pct:
            logger.warning("[ChunkSelector] UAV %s battery %.1f%% below threshold %.1f%%; cannot take new chunk",
                           uav_id, battery_pct, self.min_battery_to_assign_pct)
            return None

        # Check if UAV already holds a valid active chunk
        existing_chunks = self.global_map.get_chunks_assigned_to(uav_id)
        active = [c for c in existing_chunks if c.state in (ChunkState.RESERVED, ChunkState.IN_PROGRESS)]
        if active:
            logger.debug("[ChunkSelector] UAV %s already has active chunk %s", uav_id, active[0].chunk_id)
            return active[0]

        # Get available chunks
        candidates = self.global_map.get_available_chunks(t)
        if not candidates:
            logger.info("[ChunkSelector] No available chunks remaining for UAV %s", uav_id)
            return None

        scored: List[Tuple[float, ChunkMetadata, str]] = []
        uav_x, uav_y, _ = current_pos

        for chunk in candidates:
            # Distance cost to chunk center
            dist = math.hypot(chunk.center_x - uav_x, chunk.center_y - uav_y)
            # Max possible arena diagonal ~700m
            score_dist = max(0.0, 1.0 - (dist / 700.0))

            # Expected new coverage score (rescan or unscanned)
            if chunk.state == ChunkState.UNSCANNED:
                score_cov = 1.0
            elif chunk.state in (ChunkState.RESCAN_REQUIRED, ChunkState.INTERRUPTED):
                score_cov = max(0.2, 1.0 - chunk.progress_fraction)
            else:
                score_cov = 0.5

            # Connectivity proximity: distance from chunk center to nearest relay or GCS
            ref_points = [gcs_pos] + (relay_positions or [])
            min_link_dist = min(math.hypot(chunk.center_x - p[0], chunk.center_y - p[1]) for p in ref_points)
            # Shorter link to nearest communication point gives higher score
            score_conn = max(0.0, 1.0 - (min_link_dist / 600.0))

            # Spatial priority: western edge chunks (near X=-250 forest entrance) prioritized first
            # X ranges from -250 to +250
            score_prio = 1.0 - ((chunk.center_x - self.global_map.x_min) / max(1.0, self.global_map.x_max - self.global_map.x_min))
            score_prio = max(0.0, min(1.0, score_prio))

            total_score = (
                self.w_distance * score_dist +
                self.w_coverage * score_cov +
                self.w_connectivity * score_conn +
                self.w_priority * score_prio
            )
            reason = f"dist_score={score_dist:.2f}, cov={score_cov:.2f}, conn={score_conn:.2f}, prio={score_prio:.2f}"
            scored.append((total_score, chunk, reason))

        # Sort descending by score
        scored.sort(key=lambda item: item[0], reverse=True)

        # Attempt reservation on highest scoring chunk
        for total_score, best_chunk, reason in scored:
            if self.global_map.reserve_chunk(best_chunk.chunk_id, uav_id, now_s=t):
                logger.info("[ChunkSelector] Assigned %s to UAV %s (score %.3f: %s)",
                            best_chunk.chunk_id, uav_id, total_score, reason)
                return best_chunk

        return None
