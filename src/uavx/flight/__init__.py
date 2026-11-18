"""
Flight and Autopilot Layer for UAV-X Swarm.
"""

try:
    from .mavsdk_interface import MAVSDKInterface, UAVTelemetryState
except ImportError:
    MAVSDKInterface = None  # type: ignore
    UAVTelemetryState = None  # type: ignore

from .ardupilot_interface import ArduPilotFlightInterface
from .uavsim_adapter import (
    UAVSimEnvironmentAdapter,
    UAVSimVehicle,
    UAVSimManifest,
    HeartbeatCheckResult,
)

__all__ = [
    "MAVSDKInterface",
    "UAVTelemetryState",
    "ArduPilotFlightInterface",
    "UAVSimEnvironmentAdapter",
    "UAVSimVehicle",
    "UAVSimManifest",
    "HeartbeatCheckResult",
]
