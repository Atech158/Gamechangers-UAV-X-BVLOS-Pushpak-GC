"""
MAVSDK Interface Module for UAV-X Swarm.
Provides an asynchronous flight controller and telemetry interface to PX4 SITL instances.
"""

from __future__ import annotations
import asyncio
import logging
from dataclasses import dataclass
from typing import Optional, Callable

from mavsdk import System


logger = logging.getLogger(__name__)


@dataclass
class UAVTelemetryState:
    """Current snapshot of a single UAV's telemetry state."""
    uav_id: str
    connected: bool = False
    armed: bool = False
    in_air: bool = False
    flight_mode: str = "UNKNOWN"
    landed_state: str = "UNKNOWN"
    latitude_deg: float = 0.0
    longitude_deg: float = 0.0
    absolute_altitude_m: float = 0.0
    relative_altitude_m: float = 0.0
    battery_percentage: float = 100.0
    battery_voltage_v: float = 0.0
    gps_num_satellites: int = 0
    gps_fix_type: str = "NONE"


class MAVSDKInterface:
    """
    Asynchronous MAVSDK interface to command and monitor a PX4 autopilot instance.
    """

    def __init__(
        self,
        uav_id: str,
        grpc_port: int = 50040,
        mavlink_address: Optional[str] = None,
        mavlink_udp_port: Optional[int] = None,
    ):
        self.uav_id = uav_id
        self.grpc_port = grpc_port
        
        # Determine MAVLink system address (e.g. "udpin://0.0.0.0:14540")
        if mavlink_address:
            self.mavlink_address = mavlink_address
        elif mavlink_udp_port:
            self.mavlink_address = f"udpin://0.0.0.0:{mavlink_udp_port}"
        else:
            self.mavlink_address = None

        self.drone: System = System(port=grpc_port)
        self.state = UAVTelemetryState(uav_id=uav_id)
        self._telemetry_tasks: list[asyncio.Task] = []
        self._running = False
        self._on_state_update_callbacks: list[Callable[[UAVTelemetryState], None]] = []

    def register_state_callback(self, callback: Callable[[UAVTelemetryState], None]) -> None:
        """Register a callback invoked when telemetry updates."""
        self._on_state_update_callbacks.append(callback)

    def _notify_state_update(self) -> None:
        for cb in self._on_state_update_callbacks:
            try:
                cb(self.state)
            except Exception as e:
                logger.error("[%s] Telemetry callback error: %s", self.uav_id, e)

    async def connect(self, timeout_s: float = 30.0) -> bool:
        """Connect to the PX4 SITL instance via MAVSDK."""
        logger.info(
            "[%s] Connecting MAVSDK (grpc_port=%d, mavlink_address=%s)...",
            self.uav_id,
            self.grpc_port,
            self.mavlink_address or "default",
        )
        if self.mavlink_address:
            await self.drone.connect(system_address=self.mavlink_address)
        else:
            await self.drone.connect()

        try:
            async with asyncio.timeout(timeout_s):
                async for state in self.drone.core.connection_state():
                    if state.is_connected:
                        self.state.connected = True
                        logger.info("[%s] Successfully connected to PX4 autopilot.", self.uav_id)
                        break
        except asyncio.TimeoutError:
            logger.error("[%s] Connection timed out after %s seconds.", self.uav_id, timeout_s)
            return False

        self._running = True
        self._start_telemetry_listeners()
        return True

    def _start_telemetry_listeners(self) -> None:
        """Spawn background tasks to listen to MAVSDK telemetry streams."""
        self._telemetry_tasks = [
            asyncio.create_task(self._listen_position()),
            asyncio.create_task(self._listen_battery()),
            asyncio.create_task(self._listen_armed()),
            asyncio.create_task(self._listen_flight_mode()),
            asyncio.create_task(self._listen_in_air()),
            asyncio.create_task(self._listen_gps_info()),
        ]

    async def _listen_position(self) -> None:
        try:
            async for pos in self.drone.telemetry.position():
                if not self._running:
                    break
                self.state.latitude_deg = pos.latitude_deg
                self.state.longitude_deg = pos.longitude_deg
                self.state.absolute_altitude_m = pos.absolute_altitude_m
                self.state.relative_altitude_m = pos.relative_altitude_m
                self._notify_state_update()
        except asyncio.CancelledError:
            pass
        except Exception as e:
            logger.warning("[%s] Position telemetry error: %s", self.uav_id, e)

    async def _listen_battery(self) -> None:
        try:
            async for bat in self.drone.telemetry.battery():
                if not self._running:
                    break
                rem = bat.remaining_percent
                self.state.battery_percentage = rem * 100.0 if rem <= 1.0 else rem
                self.state.battery_voltage_v = bat.voltage_v
                self._notify_state_update()
        except asyncio.CancelledError:
            pass
        except Exception as e:
            logger.warning("[%s] Battery telemetry error: %s", self.uav_id, e)

    async def _listen_armed(self) -> None:
        try:
            async for armed in self.drone.telemetry.armed():
                if not self._running:
                    break
                self.state.armed = armed
                self._notify_state_update()
        except asyncio.CancelledError:
            pass
        except Exception as e:
            logger.warning("[%s] Armed telemetry error: %s", self.uav_id, e)

    async def _listen_flight_mode(self) -> None:
        try:
            async for mode in self.drone.telemetry.flight_mode():
                if not self._running:
                    break
                self.state.flight_mode = str(mode)
                self._notify_state_update()
        except asyncio.CancelledError:
            pass
        except Exception as e:
            logger.warning("[%s] Flight mode telemetry error: %s", self.uav_id, e)

    async def _listen_in_air(self) -> None:
        try:
            async for in_air in self.drone.telemetry.in_air():
                if not self._running:
                    break
                self.state.in_air = in_air
                self._notify_state_update()
        except asyncio.CancelledError:
            pass
        except Exception as e:
            logger.warning("[%s] In-air telemetry error: %s", self.uav_id, e)

    async def _listen_gps_info(self) -> None:
        try:
            async for gps in self.drone.telemetry.gps_info():
                if not self._running:
                    break
                self.state.gps_num_satellites = gps.num_satellites
                self.state.gps_fix_type = str(gps.fix_type)
                self._notify_state_update()
        except asyncio.CancelledError:
            pass
        except Exception as e:
            logger.warning("[%s] GPS telemetry error: %s", self.uav_id, e)

    # --- Flight Control Actions ---

    async def arm(self) -> None:
        """Arm the UAV motors."""
        logger.info("[%s] Arming motors...", self.uav_id)
        await self.drone.action.arm()

    async def disarm(self) -> None:
        """Disarm the UAV motors."""
        logger.info("[%s] Disarming motors...", self.uav_id)
        await self.drone.action.disarm()

    async def set_takeoff_altitude(self, altitude_m: float) -> None:
        """Set target takeoff altitude above ground."""
        await self.drone.action.set_takeoff_altitude(altitude_m)

    async def takeoff(self, altitude_m: float = 10.0) -> None:
        """Arm and take off to specified relative altitude."""
        logger.info("[%s] Preparing takeoff to %.1f m...", self.uav_id, altitude_m)
        await self.set_takeoff_altitude(altitude_m)
        await self.arm()
        await self.drone.action.takeoff()

    async def goto_location(self, latitude_deg: float, longitude_deg: float,
                            altitude_m: float, yaw_deg: float = 0.0) -> None:
        """Fly to a global GPS coordinate."""
        logger.info("[%s] Going to (lat=%.6f, lon=%.6f, alt=%.1f, yaw=%.1f)...",
                    self.uav_id, latitude_deg, longitude_deg, altitude_m, yaw_deg)
        await self.drone.action.goto_location(latitude_deg, longitude_deg, altitude_m, yaw_deg)

    async def return_to_launch(self) -> None:
        """Command Return-To-Launch (RTL)."""
        logger.info("[%s] Triggering Return to Launch...", self.uav_id)
        await self.drone.action.return_to_launch()

    async def land(self) -> None:
        """Command immediate landing at current location."""
        logger.info("[%s] Landing...", self.uav_id)
        await self.drone.action.land()

    async def hold(self) -> None:
        """Hold position in place."""
        logger.info("[%s] Holding position...", self.uav_id)
        await self.drone.action.hold()

    async def disconnect(self) -> None:
        """Stop telemetry tasks and disconnect cleanly."""
        self._running = False
        for task in self._telemetry_tasks:
            task.cancel()
        await asyncio.gather(*self._telemetry_tasks, return_exceptions=True)
        self.state.connected = False
        logger.info("[%s] Disconnected from PX4.", self.uav_id)
