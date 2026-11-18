"""
Optional AI Directional Guidance Model Interface.
Provides modular visual-interest scoring from camera frames.
Falls back safely and deterministically to null guidance when no model is installed.
"""

from __future__ import annotations

import logging
import time
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from typing import Any, Dict, Optional, Tuple

import numpy as np

logger = logging.getLogger(__name__)


@dataclass
class DirectionalInterestResult:
    """
    Directional visual interest output produced by perception models.
    Cardinal/intercardinal directional scores normalized in [0.0, 1.0].
    """
    directional_scores: Dict[str, float] = field(default_factory=lambda: {
        "N": 0.0, "NE": 0.0, "E": 0.0, "SE": 0.0,
        "S": 0.0, "SW": 0.0, "W": 0.0, "NW": 0.0
    })
    heatmap: Optional[np.ndarray] = None
    confidence: float = 0.0
    timestamp_s: float = field(default_factory=time.time)
    is_available: bool = False
    model_name: str = "none"

    @property
    def model_available(self) -> bool:
        return self.is_available

    def get_score_for_heading(self, heading_deg: float) -> float:

        """
        Interpolate directional score for a specific azimuth angle [0..360) deg.
        0 deg = North (+Y), 90 deg = East (+X), 180 deg = South (-Y), 270 deg = West (-X).
        """
        if not self.is_available:
            return 0.0

        # Define bin centers
        bins = [
            ("N", 0.0), ("NE", 45.0), ("E", 90.0), ("SE", 135.0),
            ("S", 180.0), ("SW", 225.0), ("W", 270.0), ("NW", 315.0)
        ]
        norm_heading = heading_deg % 360.0

        # Find closest direction
        best_dir, best_diff = "N", 360.0
        for name, angle in bins:
            diff = abs(norm_heading - angle)
            if diff > 180.0:
                diff = 360.0 - diff
            if diff < best_diff:
                best_diff = diff
                best_dir = name

        return self.directional_scores.get(best_dir, 0.0)


class BaseAIGuidanceModel(ABC):
    """Abstract interface for optional AI visual interest models."""

    @abstractmethod
    def predict(
        self,
        frame: Optional[np.ndarray],
        uav_pose: Optional[Tuple[float, float, float]] = None,
        uav_yaw_deg: float = 0.0,
        now_s: Optional[float] = None,
    ) -> DirectionalInterestResult:
        """Predict visual interest directions from frame."""
        pass

    def predict_interest(
        self,
        frame: Optional[np.ndarray],
        uav_pose: Optional[Tuple[float, float, float]] = None,
        uav_yaw_deg: float = 0.0,
        now_s: Optional[float] = None,
    ) -> DirectionalInterestResult:
        """Alias for predict."""
        return self.predict(frame, uav_pose=uav_pose, uav_yaw_deg=uav_yaw_deg, now_s=now_s)

    @abstractmethod
    def is_available(self) -> bool:
        """True if model weights are loaded and ready for inference."""
        pass


class NullAIGuidanceModel(BaseAIGuidanceModel):
    """
    Deterministic non-AI fallback model used when no neural network is installed.
    Ensures complete autonomy without AI dependencies.
    """

    def __init__(self):
        self._available = False

    def is_available(self) -> bool:
        return False

    def predict(
        self,
        frame: Optional[np.ndarray],
        uav_pose: Optional[Tuple[float, float, float]] = None,
        uav_yaw_deg: float = 0.0,
        now_s: Optional[float] = None,
    ) -> DirectionalInterestResult:
        t = now_s if now_s is not None else time.time()
        return DirectionalInterestResult(
            directional_scores={
                "N": 0.0, "NE": 0.0, "E": 0.0, "SE": 0.0,
                "S": 0.0, "SW": 0.0, "W": 0.0, "NW": 0.0
            },
            heatmap=None,
            confidence=0.0,
            timestamp_s=t,
            is_available=False,
            model_name="NullAIGuidanceModel",
        )

    def predict_interest(
        self,
        frame: Optional[np.ndarray],
        uav_pose: Optional[Tuple[float, float, float]] = None,
        uav_yaw_deg: float = 0.0,
        now_s: Optional[float] = None,
    ) -> DirectionalInterestResult:
        return self.predict(frame, uav_pose=uav_pose, uav_yaw_deg=uav_yaw_deg, now_s=now_s)

