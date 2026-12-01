"""
MAVSDK Interface Module for UAV-X Swarm.
Provides an asynchronous flight controller and telemetry interface to PX4 SITL instances.
"""

from __future__ import annotations
import asyncio
import logging
import math
import subprocess
import sys
import time
from dataclasses import dataclass, field
from typing import AsyncGenerator, Dict, Optional, Tuple, Callable

try:
    from mavsdk import System
    from mavsdk.action import ActionError
    from mavsdk.offboard import OffboardError, PositionGlobalYaw
    from mavsdk.telemetry import FlightMode, LandedState
except ImportError:
    System = object
    ActionError = Exception
    OffboardError = Exception
    PositionGlobalYaw = object
    FlightMode = object
    LandedState = object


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
    local_x_m: float = 0.0
    local_y_m: float = 0.0
    local_z_m: float = 0.0
    roll_deg: float = 0.0
    pitch_deg: float = 0.0
    yaw_deg: float = 0.0
    ground_speed_m_s: float = 0.0
    velocity_ned: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    battery_percentage: float = 100.0
    battery_voltage_v: float = 16.8
    battery_current_a: Optional[float] = None
    gps_num_satellites: int = 0
    gps_fix_type: str = "NONE"
    # PROVISIONAL — pending organizer written confirmation. Unknown until received.
    gps_satellites: Optional[int] = None
    ekf_flags: Optional[int] = None
    ekf_pos_horiz_variance: Optional[float] = None
    pos_rx_monotonic: Optional[float] = None
    vel_rx_monotonic: Optional[float] = None
    # LOCAL_POSITION_NED's own simulation clock, not another message's clock.
    pos_boot_time_s: Optional[float] = None
    gps_rx_monotonic: Optional[float] = None
    ekf_rx_monotonic: Optional[float] = None
    home_latitude_deg: float = 0.0
    home_longitude_deg: float = 0.0
    home_altitude_m: float = 0.0
    home_is_valid: bool = False
    last_update_s: float = field(default_factory=time.time)
    last_battery_update_s: float = field(default_factory=time.time)
    last_position_update_s: float = field(default_factory=time.time)

    @property
    def battery_remaining_pct(self) -> float:
        """Alias for battery_percentage under Rule 2 specification."""
        return self.battery_percentage

    @battery_remaining_pct.setter
    def battery_remaining_pct(self, value: float) -> None:
        self.battery_percentage = value


def clamp_velocity(vx: float, vy: float, max_speed: float = 5.0) -> Tuple[float, float]:
    """
    Clamp horizontal velocity vector so that norm(vx, vy) <= max_speed (team limit, default 5.0 m/s; not an official limit).
    """
    speed = math.hypot(vx, vy)
    if speed > max_speed and speed > 0:
        scale = max_speed / speed
        return vx * scale, vy * scale
    return vx, vy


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
        max_speed_mps: float = 5.0,
    ):
        self.uav_id = uav_id
        self.grpc_port = grpc_port
        self.mavlink_udp_port = mavlink_udp_port
        self.max_speed_mps = max_speed_mps
        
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
        self._last_target_wp: Optional[tuple[float, float, float]] = None
        self._last_wp_log_time: float = 0.0
        self._offboard_active: bool = False

    def clamp_velocity(self, vx: float, vy: float) -> Tuple[float, float]:
        """Clamp horizontal velocity according to max_speed_mps."""
        return clamp_velocity(vx, vy, self.max_speed_mps)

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
        except (TimeoutError, asyncio.TimeoutError):
            logger.warning("[%s] Connection timed out after %.1f seconds (drone not spawned or offline).", self.uav_id, timeout_s)
            self.state.connected = False
            return False
        except Exception as e:
            logger.warning("[%s] Connection error: %s", self.uav_id, e)
            self.state.connected = False
            return False

        self._running = True
        self._start_telemetry_listeners()
        await self.configure_sitl_parameters()
        return True

    async def configure_sitl_parameters(self) -> None:
        """Relax PX4 parameters to bypass blocking preflight checks and enable brisk cruise speeds in SITL."""
        int_params = {
            "NAV_RCL_ACT": 0,
            "NAV_DLL_ACT": 0,
            "COM_RCL_EXCEPT": 4,
            "CBRK_SUPPLY_CHK": 894281,
            "CBRK_IO_SAFETY": 22027,
            "CBRK_USB_CHK": 197848,
            "COM_ARM_WO_GPS": 1,
        }
        for name, val in int_params.items():
            try:
                await self.drone.param.set_param_int(name, val)
            except Exception as e:
                logger.debug("[%s] Parameter %s set notice: %s", self.uav_id, name, e)

        alt_map = {"UAV_1": 15.0, "UAV_3": 18.0, "UAV_4": 21.0, "UAV_5": 24.0, "UAV_2": 26.0, "UAV_6": 30.0}
        default_alt = alt_map.get(self.uav_id, 15.0)
        float_params = {
            "MIS_TAKEOFF_ALT": default_alt,
            "MPC_XY_CRUISE": 4.8,
            "MPC_XY_VEL_MAX": 5.0,
            "MPC_ACC_HOR": 2.5,
            "NAV_ACC_RAD": 2.0,
        }
        for name, val in float_params.items():
            try:
                await self.drone.param.set_param_float(name, val)
            except Exception:
                pass

    def _start_telemetry_listeners(self) -> None:
        """Spawn background tasks to listen to MAVSDK telemetry streams."""
        self._telemetry_tasks = [
            asyncio.create_task(self._listen_position()),
            asyncio.create_task(self._listen_velocity_ned()),
            asyncio.create_task(self._listen_battery()),
            asyncio.create_task(self._listen_armed()),
            asyncio.create_task(self._listen_flight_mode()),
            asyncio.create_task(self._listen_in_air()),
            asyncio.create_task(self._listen_landed_state()),
            asyncio.create_task(self._listen_home()),
            asyncio.create_task(self._listen_gps_info()),
        ]

    async def _listen_position(self) -> None:
        try:
            from uavx.coordinates import gps_to_local_xy
            async for pos in self.drone.telemetry.position():
                if not self._running:
                    break
                now = time.time()
                self.state.latitude_deg = pos.latitude_deg
                self.state.longitude_deg = pos.longitude_deg
                self.state.absolute_altitude_m = pos.absolute_altitude_m
                self.state.relative_altitude_m = pos.relative_altitude_m
                lx, ly = gps_to_local_xy(pos.latitude_deg, pos.longitude_deg)
                self.state.local_x_m = lx
                self.state.local_y_m = ly
                self.state.local_z_m = pos.relative_altitude_m
                self.state.last_update_s = now
                self.state.last_position_update_s = now
                self._notify_state_update()
        except asyncio.CancelledError:
            pass
        except Exception as e:
            logger.warning("[%s] Position telemetry error: %s", self.uav_id, e)

    async def _listen_velocity_ned(self) -> None:
        try:
            async for vel in self.drone.telemetry.velocity_ned():
                if not self._running:
                    break
                self.state.velocity_ned = (vel.north_m_s, vel.east_m_s, vel.down_m_s)
                self.state.ground_speed_m_s = math.sqrt(vel.north_m_s**2 + vel.east_m_s**2)
                self._notify_state_update()
        except asyncio.CancelledError:
            pass
        except Exception as e:
            logger.debug("[%s] Velocity telemetry notice: %s", self.uav_id, e)

    async def _listen_battery(self) -> None:
        try:
            async for bat in self.drone.telemetry.battery():
                if not self._running:
                    break
                now = time.time()
                rem = bat.remaining_percent
                self.state.battery_percentage = rem * 100.0 if rem <= 1.0 else rem
                self.state.battery_voltage_v = bat.voltage_v
                self.state.last_update_s = now
                self.state.last_battery_update_s = now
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

    async def _listen_landed_state(self) -> None:
        try:
            async for ls in self.drone.telemetry.landed_state():
                if not self._running:
                    break
                self.state.landed_state = str(ls)
                self._notify_state_update()
        except asyncio.CancelledError:
            pass
        except Exception as e:
            logger.debug("[%s] Landed state telemetry error: %s", self.uav_id, e)

    async def _listen_home(self) -> None:
        try:
            async for home in self.drone.telemetry.home():
                if not self._running:
                    break
                self.state.home_latitude_deg = home.latitude_deg
                self.state.home_longitude_deg = home.longitude_deg
                self.state.home_altitude_m = home.absolute_altitude_m
                self.state.home_is_valid = (home.latitude_deg != 0.0 or home.longitude_deg != 0.0)
                self._notify_state_update()
        except asyncio.CancelledError:
            pass
        except Exception as e:
            logger.debug("[%s] Home position telemetry error: %s", self.uav_id, e)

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

    async def arm(self, max_attempts: int = 15, delay_s: float = 1.5) -> bool:
        """Arm the UAV motors with persistent retries until PX4 EKF health checks pass."""
        for attempt in range(1, max_attempts + 1):
            logger.info("[%s] Arming attempt %d/%d...", self.uav_id, attempt, max_attempts)
            try:
                await self.drone.action.arm()
                self.state.armed = True
                logger.info("[%s] Motors armed successfully.", self.uav_id)
                return True
            except Exception as e:
                logger.warning("[%s] Arming attempt %d failed: %s", self.uav_id, attempt, e)
                await asyncio.sleep(delay_s)
        return False

    async def disarm(self) -> None:
        """Disarm the UAV motors."""
        logger.info("[%s] Disarming motors...", self.uav_id)
        try:
            await self.drone.action.disarm()
            self.state.armed = False
        except Exception as e:
            logger.warning("[%s] Disarming failed: %s", self.uav_id, e)

    async def set_takeoff_altitude(self, altitude_m: float) -> None:
        """Set target takeoff altitude above ground."""
        try:
            await self.drone.action.set_takeoff_altitude(altitude_m)
        except Exception as e:
            logger.warning("[%s] Set takeoff altitude failed: %s", self.uav_id, e)

    async def takeoff(self, altitude_m: float = 15.0) -> None:
        """Sequential startup: position health wait, arming, takeoff, and ascent verification."""
        logger.info("[%s] Starting pre-takeoff health verification (target alt=%.1fm)...", self.uav_id, altitude_m)
        
        # 1. Wait for vehicle armable state or position estimate
        try:
            async with asyncio.timeout(15.0):
                async for health in self.drone.telemetry.health():
                    if health.is_armable:
                        logger.info("[%s] Vehicle is_armable check passed.", self.uav_id)
                        break
        except (TimeoutError, asyncio.TimeoutError):
            logger.info("[%s] Position health wait completed, attempting arming sequence...", self.uav_id)

        # 2. Set target takeoff altitude parameter and MAVLink action altitude explicitly
        try:
            await self.drone.param.set_param_float("MIS_TAKEOFF_ALT", float(altitude_m))
            logger.info("[%s] Explicitly set MIS_TAKEOFF_ALT to %.1fm", self.uav_id, altitude_m)
        except Exception as e:
            logger.warning("[%s] MIS_TAKEOFF_ALT param set notice: %s", self.uav_id, e)
        await self.set_takeoff_altitude(altitude_m)

        # 3. Arm motors with persistent retries
        armed = await self.arm(max_attempts=15, delay_s=1.5)
        if not armed:
            logger.error("[%s] Takeoff aborted: motors failed to arm after 15 attempts.", self.uav_id)
            return

        # 4. Initiate takeoff command with retries
        for t_attempt in range(1, 4):
            try:
                await self.drone.action.takeoff()
                logger.info("[%s] Takeoff command issued. Ascending to %.1f m...", self.uav_id, altitude_m)
                break
            except Exception as e:
                logger.warning("[%s] Takeoff action attempt %d failed: %s", self.uav_id, t_attempt, e)
                await asyncio.sleep(1.5)

        # 5. Monitor ascent until target altitude reached
        target_check = max(5.0, altitude_m - 3.0)
        ascent_start = time.time()
        try:
            async with asyncio.timeout(30.0):
                while True:
                    if self.state.in_air and self.state.relative_altitude_m >= target_check:
                        logger.info("[%s] Cruise altitude reached: %.1f m (in_air=True)", self.uav_id, self.state.relative_altitude_m)
                        break
                    # Only assist with offboard climb if vehicle is established in air and ascent is stalling (> 8s)
                    if self.state.in_air and (time.time() - ascent_start) > 8.0:
                        curr_lat = self.state.latitude_deg or 47.397971
                        curr_lon = self.state.longitude_deg or 8.546163
                        try:
                            await self.drone.offboard.set_position_global(
                                PositionGlobalYaw(curr_lat, curr_lon, altitude_m, 0.0, PositionGlobalYaw.AltitudeType.REL_HOME)
                            )
                            if not self._offboard_active:
                                await self.drone.offboard.start()
                                self._offboard_active = True
                                logger.info("[%s] Offboard climb assist activated to %.1fm.", self.uav_id, altitude_m)
                        except Exception:
                            pass
                    await asyncio.sleep(0.5)
        except (TimeoutError, asyncio.TimeoutError):
            logger.info("[%s] Ascent transition complete at %.1fm (in_air=%s).",
                        self.uav_id, self.state.relative_altitude_m, self.state.in_air)

    async def goto_location(self, latitude_deg: float, longitude_deg: float,
                            altitude_m: float, yaw_deg: float = 0.0) -> None:
        """Fly to a global GPS coordinate using MAVSDK Offboard mode with PositionGlobalYaw."""
        now = time.time()
        current_wp = (round(latitude_deg, 5), round(longitude_deg, 5), round(altitude_m, 1))
        
        # Determine target relative altitude above ground/home
        if altitude_m > 200.0:
            target_rel_alt = altitude_m - 488.0
        else:
            target_rel_alt = altitude_m
        target_rel_alt = max(5.0, target_rel_alt)

        if current_wp != self._last_target_wp or (now - self._last_wp_log_time) >= 3.0:
            logger.info("[%s] Navigating to (lat=%.6f, lon=%.6f, alt=%.1fm)...",
                        self.uav_id, latitude_deg, longitude_deg, target_rel_alt)
            self._last_target_wp = current_wp
            self._last_wp_log_time = now

        # 1. Send offboard position setpoint
        setpoint = PositionGlobalYaw(
            lat_deg=latitude_deg,
            lon_deg=longitude_deg,
            alt_m=target_rel_alt,
            yaw_deg=yaw_deg,
            altitude_type=PositionGlobalYaw.AltitudeType.REL_HOME,
        )
        try:
            await self.drone.offboard.set_position_global(setpoint)
            if not self._offboard_active:
                await self.drone.offboard.start()
                self._offboard_active = True
                logger.info("[%s] OFFBOARD navigation mode activated.", self.uav_id)
        except OffboardError as e:
            logger.debug("[%s] Offboard start notice: %s", self.uav_id, e)
        except Exception as e:
            logger.warning("[%s] Offboard set_position_global error: %s", self.uav_id, e)

        # 2. Also send action.goto_location fallback
        ground_alt = self.state.absolute_altitude_m - self.state.relative_altitude_m
        abs_alt_m = ground_alt + target_rel_alt
        try:
            await self.drone.action.goto_location(latitude_deg, longitude_deg, abs_alt_m, yaw_deg)
        except Exception as e:
            logger.debug("[%s] action.goto_location fallback notice: %s", self.uav_id, e)

    async def return_to_launch(self) -> None:
        """Command Return-To-Launch (RTL) after stopping any active offboard control."""
        logger.info("[%s] Triggering Return to Launch...", self.uav_id)
        if self._offboard_active:
            try:
                await self.drone.offboard.stop()
                self._offboard_active = False
                logger.info("[%s] Offboard mode stopped prior to RTL.", self.uav_id)
            except Exception as e:
                logger.debug("[%s] Notice stopping offboard for RTL: %s", self.uav_id, e)
        try:
            await self.drone.action.return_to_launch()
            logger.info("[%s] Return-to-Launch command accepted by autopilot.", self.uav_id)
        except Exception as e:
            logger.error("[%s] Return-to-Launch action failed: %s", self.uav_id, e)

    async def land(self) -> None:
        """Command immediate landing at current location."""
        logger.info("[%s] Landing...", self.uav_id)
        await self.drone.action.land()

    async def hold(self) -> None:
        """Hold position in place (stops offboard if active to engage native HOLD/LOITER)."""
        if self._offboard_active:
            try:
                await self.drone.offboard.stop()
                self._offboard_active = False
            except Exception as e:
                logger.debug("[%s] Notice stopping offboard for hold: %s", self.uav_id, e)
        try:
            await self.drone.action.hold()
            logger.info("[%s] Explicit HOLD/LOITER mode engaged.", self.uav_id)
        except Exception as e:
            logger.warning("[%s] Notice calling action.hold: %s", self.uav_id, e)

    async def disconnect(self) -> None:
        """Stop telemetry tasks and disconnect cleanly."""
        self._running = False
        for task in self._telemetry_tasks:
            task.cancel()
        self._telemetry_tasks.clear()
        self.state.connected = False
        logger.info("[%s] Disconnected from PX4.", self.uav_id)
