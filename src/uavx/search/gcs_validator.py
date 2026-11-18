"""
GCS Chunk Validator for Authoritative Quality Assessment.
Validates surveyor scan reports against completion and quality thresholds,
commits final states to the global map, and broadcasts authoritative decisions.
"""

from __future__ import annotations

import logging
import time
from typing import Dict, List, Optional, Set, Tuple

from uavx.search.chunk_types import ChunkState, ScanReport, ValidationResult
from uavx.search.global_chunk_map import GlobalChunkMap

logger = logging.getLogger(__name__)


class GCSChunkValidator:
    """
    Authoritative GCS validation engine for completed or reported search chunks.
    """

    def __init__(
        self,
        global_chunk_map: GlobalChunkMap,
        min_coverage_threshold: float = 0.90,
        min_quality_threshold: float = 0.50,
        max_allowed_gaps: int = 25,
    ):
        self.global_map = global_chunk_map
        self.min_coverage_threshold = min_coverage_threshold
        self.min_quality_threshold = min_quality_threshold
        self.max_allowed_gaps = max_allowed_gaps

        # Global discovered rescue markers across all validated chunks: marker_id -> (x, y, z)
        self.confirmed_rescue_targets: Dict[int, Tuple[float, float, float]] = {}
        self.validation_history: List[ValidationResult] = []

    def validate_report(
        self,
        report: ScanReport,
        now_s: Optional[float] = None,
    ) -> ValidationResult:
        """
        Evaluate a submitted ScanReport and produce an authoritative GCS determination.
        """
        t = now_s if now_s is not None else time.time()
        chunk = self.global_map.get_chunk(report.chunk_id)
        if not chunk:
            result = ValidationResult(
                chunk_id=report.chunk_id,
                approved=False,
                resulting_state=ChunkState.RESCAN_REQUIRED,
                reason=f"Unknown chunk {report.chunk_id}",
                validation_timestamp=t,
                version=1,
            )
            self.validation_history.append(result)
            return result

        rejection_reasons = []

        if report.usable_coverage_estimate < self.min_coverage_threshold:
            rejection_reasons.append(
                f"Coverage {report.usable_coverage_estimate:.1%} < required {self.min_coverage_threshold:.1%}"
            )

        if report.image_quality_summary < self.min_quality_threshold:
            rejection_reasons.append(
                f"Image quality {report.image_quality_summary:.2f} < threshold {self.min_quality_threshold:.2f}"
            )

        if report.unresolved_scan_gaps > self.max_allowed_gaps:
            rejection_reasons.append(
                f"Unresolved gaps {report.unresolved_scan_gaps} > max allowed {self.max_allowed_gaps}"
            )

        if rejection_reasons:
            # RESCAN REQUIRED
            reason_str = "; ".join(rejection_reasons)
            logger.warning("[GCS Validator] Chunk %s REJECTED: %s", report.chunk_id, reason_str)

            chunk.state = ChunkState.RESCAN_REQUIRED
            chunk.rescan_reason = reason_str
            chunk.lease_holder = None
            chunk.lease_expires_at_s = None
            chunk.assigned_uav = None
            chunk.progress_fraction = report.usable_coverage_estimate
            chunk.scan_quality = report.image_quality_summary
            chunk.version += 1
            chunk.updated_at_s = t

            # Record any confirmed markers even if chunk needs more coverage
            for mid, pos in report.marker_positions.items():
                self.confirmed_rescue_targets[mid] = pos
                if mid not in chunk.discovered_marker_ids:
                    chunk.discovered_marker_ids.append(mid)

            result = ValidationResult(
                chunk_id=report.chunk_id,
                approved=False,
                resulting_state=ChunkState.RESCAN_REQUIRED,
                reason=reason_str,
                validation_timestamp=t,
                version=chunk.version,
                discovered_markers=sorted(list(chunk.discovered_marker_ids)),
            )
        else:
            # COMPLETED
            logger.info("[GCS Validator] Chunk %s APPROVED as COMPLETED (coverage %.1f%%, %d markers)",
                        report.chunk_id, report.usable_coverage_estimate * 100, len(report.detected_markers))

            chunk.state = ChunkState.COMPLETED
            chunk.rescan_reason = None
            chunk.lease_holder = None
            chunk.lease_expires_at_s = None
            chunk.assigned_uav = None
            chunk.progress_fraction = max(chunk.progress_fraction, report.usable_coverage_estimate)
            chunk.scan_quality = report.image_quality_summary
            chunk.version += 1
            chunk.updated_at_s = t

            for mid, pos in report.marker_positions.items():
                self.confirmed_rescue_targets[mid] = pos
                if mid not in chunk.discovered_marker_ids:
                    chunk.discovered_marker_ids.append(mid)

            result = ValidationResult(
                chunk_id=report.chunk_id,
                approved=True,
                resulting_state=ChunkState.COMPLETED,
                reason="Coverage and quality criteria satisfied",
                validation_timestamp=t,
                version=chunk.version,
                discovered_markers=sorted(list(chunk.discovered_marker_ids)),
            )

        self.validation_history.append(result)
        return result
