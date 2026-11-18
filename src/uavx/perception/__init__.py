"""
Perception Package for UAV-X Swarm.
Includes ArUco detection and optional AI guidance interface.
"""

from uavx.perception.aruco_detector import ArUcoDetector, DetectedMarker, UnverifiedCandidate
from uavx.perception.ai_guidance_interface import (
    BaseAIGuidanceModel,
    DirectionalInterestResult,
    NullAIGuidanceModel,
)

__all__ = [
    "ArUcoDetector",
    "DetectedMarker",
    "UnverifiedCandidate",
    "BaseAIGuidanceModel",
    "DirectionalInterestResult",
    "NullAIGuidanceModel",
]
