"""
Flight backend interface (Phase 2B).

The smallest interface that lets SwarmOrchestrator drive either flight stack. It is
exactly the method/attribute surface the orchestrator already uses on MAVSDKInterface,
so the legacy PX4 class satisfies it unchanged.

    mavsdk    -> uavx.flight.mavsdk_interface.MAVSDKInterface  (Stage 1, PX4, legacy default)
    ardupilot -> uavx.flight.ardupilot_async_backend.AsyncArduPilotBackend (Stage 2, UAVSim)
"""

from __future__ import annotations

from typing import Any, Protocol, runtime_checkable

from uavx.flight.mavsdk_interface import UAVTelemetryState

FLIGHT_BACKEND_MAVSDK = "mavsdk"
FLIGHT_BACKEND_ARDUPILOT = "ardupilot"
SUPPORTED_FLIGHT_BACKENDS = (FLIGHT_BACKEND_MAVSDK, FLIGHT_BACKEND_ARDUPILOT)


def normalize_flight_backend(name: str | None) -> str:
    """Validate and normalise a backend name. None/empty -> legacy MAVSDK."""
    value = (name or FLIGHT_BACKEND_MAVSDK).strip().lower()
    if value not in SUPPORTED_FLIGHT_BACKENDS:
        raise ValueError(
            f"Unsupported flight backend {name!r}; expected one of {SUPPORTED_FLIGHT_BACKENDS}"
        )
    return value


@runtime_checkable
class FlightBackend(Protocol):
    """Async flight-control surface used by SwarmOrchestrator."""

    uav_id: str
    state: UAVTelemetryState

    async def connect(self, timeout_s: float = 30.0) -> bool: ...

    async def takeoff(self, altitude_m: float = 15.0) -> Any: ...

    async def goto_location(
        self, latitude_deg: float, longitude_deg: float, altitude_m: float, yaw_deg: float = 0.0
    ) -> Any: ...

    async def hold(self) -> Any: ...

    async def return_to_launch(self) -> Any:
        """
        Backend-specific "go home". MAVSDK: native PX4 RTL. ArduPilot/UAVSim: explicit
        return-to-spawn (native RTL is unsafe because UAVSim home is the forest centre).
        """
        ...

    async def land(self) -> Any: ...

    async def disconnect(self) -> Any: ...
