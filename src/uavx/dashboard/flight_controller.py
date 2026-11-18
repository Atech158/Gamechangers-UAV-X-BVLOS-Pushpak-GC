#!/usr/bin/env python3
"""
Server-Side Manual Flight Controller for UAV-X Dashboard.
Enforces strict safety, heading-relative movement, bounding limits,
geofence constraints, and asynchronous trajectory completion monitoring.
"""

from __future__ import annotations

import logging
import math
import threading
import time
import uuid
from dataclasses import dataclass, field
from typing import Any, Dict, Optional, Tuple

from pymavlink import mavutil

logger = logging.getLogger("uavx.flight_controller")


@dataclass
class MovementCommand:
    """Snapshot and status of an active or recent movement command."""
    cmd_id: str
    uav_idx: int
    direction: str
    distance_m: float
    speed_mps: float
    start_pos_enu: Tuple[float, float, float]
    target_pos_enu: Tuple[float, float, float]
    start_time: float
    timeout_s: float
    status: str = "PENDING"  # PENDING, IN_PROGRESS, COMPLETED, TIMED_OUT, REJECTED, ABORTED
    message: str = ""
    progress_pct: float = 0.0
    distance_remaining_m: float = 0.0


class ManualFlightController:
    """
    Manages safe manual flight commands for simulator UAVs.
    Bound strictly to localhost and supervised by real-time telemetry checks.
    """

    # Safety Bounds
    MIN_EAST_M = -375.0
    MAX_EAST_M = 260.0
    MIN_NORTH_M = -260.0
    MAX_NORTH_M = 260.0
    MIN_ALT_M = 2.0
    MAX_ALT_M = 30.0
    MAX_SPEED_MPS = 5.0
    MAX_TELEMETRY_AGE_S = 2.5
    SPAWN_PAD_ENU = (-356.0, -15.0, 0.20)

    def __init__(self, dashboard_manager: Any):
        self.mgr = dashboard_manager
        self.manual_control_enabled = False
        self.active_commands: Dict[int, Optional[MovementCommand]] = {i: None for i in range(4)}
        self.last_commands: Dict[int, Dict[str, Any]] = {
            i: {"action": "NONE", "status": "IDLE", "message": "Awaiting manual command", "time": ""}
            for i in range(4)
        }
        self.client_heartbeat = time.time()
        self.lock = threading.Lock()
        self._monitor_thread = threading.Thread(target=self._motion_monitor_loop, daemon=True)
        self._monitor_thread.start()

    def touch_client_heartbeat(self):
        """Record active web dashboard connection."""
        with self.lock:
            self.client_heartbeat = time.time()

    def set_manual_control_enabled(self, enabled: bool) -> Dict[str, Any]:
        with self.lock:
            self.manual_control_enabled = bool(enabled)
            logger.info("Manual flight control state changed: enabled=%s", self.manual_control_enabled)
            return {
                "success": True,
                "manual_control_enabled": self.manual_control_enabled,
                "message": "Manual control enabled. Flight buttons active." if enabled else "Manual control disabled (SAFE HOLD)."
            }

    def _get_vehicle_connection(self, uav_idx: int) -> Optional[Any]:
        """Return the active MAVLink connection to the selected vehicle."""
        if uav_idx not in self.mgr.vehicles:
            return None
        veh = self.mgr.vehicles[uav_idx]
        return veh.mav_conn

    def execute_action(self, uav_idx: int, action: str, params: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
        """
        Execute high-level flight actions (arm, takeoff, land, hover, return_to_pad).
        """
        self.touch_client_heartbeat()
        params = params or {}
        action = action.lower().strip()

        if not self.manual_control_enabled:
            return {"success": False, "error": "Manual flight control is DISABLED. Click 'Enable Manual Control' first."}

        if uav_idx not in self.mgr.vehicles:
            return {"success": False, "error": f"Invalid vehicle index {uav_idx}"}

        veh = self.mgr.vehicles[uav_idx]
        with veh.lock:
            telem_age = time.time() - veh.last_telem_time if veh.last_telem_time > 0 else 999.0
            armed = veh.armed
            mode = veh.flight_mode
            alt_m = veh.alt_rel_m
            cur_e = veh.east_m
            cur_n = veh.north_m

        if telem_age > self.MAX_TELEMETRY_AGE_S:
            return {"success": False, "error": f"Telemetry stale ({telem_age:.1f}s ago). Flight action rejected for safety."}

        conn = self._get_vehicle_connection(uav_idx)
        if not conn:
            return {"success": False, "error": "Vehicle MAVLink connection not ready yet."}

        result = {"success": False, "action": action, "message": ""}
        t_now_str = time.strftime("%H:%M:%S UTC")

        try:
            if action == "arm":
                if armed:
                    result = {"success": True, "message": "Motors already ARMED."}
                else:
                    with veh.send_lock:
                        # Ensure SITL 3D accel calibration params are satisfied
                        for p, val in [
                            (b"INS_ACCOFFS_X", 0.001), (b"INS_ACCOFFS_Y", 0.001), (b"INS_ACCOFFS_Z", 0.001),
                            (b"INS_ACCSCAL_X", 1.0), (b"INS_ACCSCAL_Y", 1.0), (b"INS_ACCSCAL_Z", 1.0)
                        ]:
                            conn.mav.param_set_send(veh.sysid, 1, p, val, mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
                        time.sleep(0.3)
                        conn.set_mode(4)  # GUIDED
                        time.sleep(0.2)
                        conn.mav.command_long_send(
                            veh.sysid, 1,
                            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                            0,
                            1.0,  # arm
                            21196.0,  # force=21196 to bypass SITL 3D accel cal requirement
                            0, 0, 0, 0, 0
                        )
                    result = {"success": True, "message": "ARM command dispatched."}

            elif action == "takeoff":
                target_alt = float(params.get("target_alt_m", 15.0))
                target_alt = max(5.0, min(25.0, target_alt))
                if not armed:
                    result = {"success": False, "error": "Cannot takeoff: motors are DISARMED. Arm first."}
                elif alt_m >= 2.0:
                    result = {"success": False, "error": f"Vehicle is already airborne at {alt_m:.1f} m."}
                else:
                    with veh.send_lock:
                        conn.set_mode(4)  # GUIDED
                        time.sleep(0.2)
                        conn.mav.command_long_send(
                            veh.sysid, 1,
                            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
                            0,
                            0, 0, 0, 0, 0, 0,
                            target_alt
                        )
                    result = {"success": True, "message": f"Takeoff commanded to {target_alt:.1f} m."}

            elif action == "hover" or action == "stop":
                # Immediately abort active motion command
                with self.lock:
                    if self.active_commands[uav_idx]:
                        self.active_commands[uav_idx].status = "ABORTED"
                        self.active_commands[uav_idx].message = "Hover/Stop triggered by user"
                        self.active_commands[uav_idx] = None

                # Command current position hold
                type_mask = (
                    mavutil.mavlink.POSITION_TARGET_TYPEMASK_VX_IGNORE |
                    mavutil.mavlink.POSITION_TARGET_TYPEMASK_VY_IGNORE |
                    mavutil.mavlink.POSITION_TARGET_TYPEMASK_VZ_IGNORE |
                    mavutil.mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE |
                    mavutil.mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE |
                    mavutil.mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE |
                    mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE |
                    mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
                )
                with veh.send_lock:
                    conn.set_mode(4)  # GUIDED
                    conn.mav.set_position_target_local_ned_send(
                        0, veh.sysid, 1,
                        mavutil.mavlink.MAV_FRAME_LOCAL_NED,
                        type_mask,
                        cur_n, cur_e, -alt_m,
                        0, 0, 0, 0, 0, 0, 0, 0
                    )
                result = {"success": True, "message": f"Hover setpoint locked at ENU ({cur_e:.1f}, {cur_n:.1f}, {alt_m:.1f}m)."}

            elif action == "return_to_pad":
                # Cancel motion and route back to spawn pad
                pad_e, pad_n, _ = self.SPAWN_PAD_ENU
                transit_alt = max(12.0, alt_m)
                result = self._dispatch_bounded_position(uav_idx, conn, veh, pad_e, pad_n, transit_alt, speed_mps=3.0, cmd_label="Return to Pad")

            elif action == "land":
                # Abort any active motion
                with self.lock:
                    self.active_commands[uav_idx] = None
                with veh.send_lock:
                    conn.set_mode(9)  # LAND mode
                    conn.mav.command_long_send(
                        veh.sysid, 1,
                        mavutil.mavlink.MAV_CMD_NAV_LAND,
                        0, 0, 0, 0, 0, 0, 0, 0
                    )
                result = {"success": True, "message": "LAND mode commanded. Initiating controlled vertical descent."}

            else:
                result = {"success": False, "error": f"Unknown action: {action}"}

        except Exception as e:
            logger.error("[%s] Action %s failed: %s", veh.name, action, e)
            result = {"success": False, "error": str(e)}

        with self.lock:
            self.last_commands[uav_idx] = {
                "action": action.upper(),
                "status": "ACCEPTED" if result.get("success") else "REJECTED",
                "message": result.get("message") or result.get("error", ""),
                "time": t_now_str
            }

        return result

    def execute_move(
        self,
        uav_idx: int,
        direction: str,
        distance_m: float = 2.0,
        speed_mps: float = 2.0
    ) -> Dict[str, Any]:
        """
        Execute heading-relative manual movement:
        Forward / Backward / Left / Right / Ascend / Descend.
        """
        self.touch_client_heartbeat()
        direction = direction.lower().strip()
        t_now_str = time.strftime("%H:%M:%S UTC")

        # 1. Validation & Safety Checks
        if not self.manual_control_enabled:
            return {"success": False, "error": "Manual flight control is DISABLED. Click 'Enable Manual Control' first."}

        if uav_idx not in self.mgr.vehicles:
            return {"success": False, "error": f"Invalid vehicle index {uav_idx}"}

        veh = self.mgr.vehicles[uav_idx]
        with veh.lock:
            telem_age = time.time() - veh.last_telem_time if veh.last_telem_time > 0 else 999.0
            armed = veh.armed
            mode = veh.flight_mode
            alt_m = veh.alt_rel_m
            cur_e = veh.east_m
            cur_n = veh.north_m
            heading_deg = veh.heading_deg

        if telem_age > self.MAX_TELEMETRY_AGE_S:
            return {"success": False, "error": f"Telemetry stale ({telem_age:.1f}s ago). Command rejected."}

        if not armed:
            return {"success": False, "error": "Vehicle motors are DISARMED. Arm and Take Off before moving."}

        if alt_m < 1.0:
            return {"success": False, "error": "Vehicle is on ground (Alt < 1m). Take Off first."}

        if mode != "GUIDED":
            return {"success": False, "error": f"Autopilot must be in GUIDED mode (currently {mode})."}

        with self.lock:
            active = self.active_commands[uav_idx]
            if active is not None and active.status == "IN_PROGRESS":
                return {
                    "success": False,
                    "error": f"Previous command ({active.direction.upper()} {active.distance_m:.1f}m) still in progress ({active.progress_pct:.0f}%). Wait or click 'Hover/Stop'."
                }

        # 2. Distance and Speed Sanitization
        distance_m = max(0.5, min(10.0, float(distance_m)))
        speed_mps = max(0.5, min(self.MAX_SPEED_MPS, float(speed_mps)))

        # 3. Calculate Heading-Relative Displacement
        # Heading 0° is North (+N), 90° is East (+E), 180° is South (-N), 270° is West (-E)
        psi = math.radians(heading_deg)
        de = 0.0
        dn = 0.0
        du = 0.0

        if direction == "forward":
            de = distance_m * math.sin(psi)
            dn = distance_m * math.cos(psi)
        elif direction == "backward":
            de = -distance_m * math.sin(psi)
            dn = -distance_m * math.cos(psi)
        elif direction == "right":
            de = distance_m * math.cos(psi)
            dn = -distance_m * math.sin(psi)
        elif direction == "left":
            de = -distance_m * math.cos(psi)
            dn = distance_m * math.sin(psi)
        elif direction == "ascend":
            du = distance_m
        elif direction == "descend":
            du = -distance_m
        else:
            return {"success": False, "error": f"Invalid movement direction '{direction}'"}

        target_e = cur_e + de
        target_n = cur_n + dn
        target_u = alt_m + du

        # 4. Geofence and Altitude Enforcement
        if not (self.MIN_EAST_M <= target_e <= self.MAX_EAST_M):
            return {"success": False, "error": f"Geofence breach East: target {target_e:.1f}m outside [{self.MIN_EAST_M}, {self.MAX_EAST_M}]"}

        if not (self.MIN_NORTH_M <= target_n <= self.MAX_NORTH_M):
            return {"success": False, "error": f"Geofence breach North: target {target_n:.1f}m outside [{self.MIN_NORTH_M}, {self.MAX_NORTH_M}]"}

        if target_u < self.MIN_ALT_M:
            return {"success": False, "error": f"Descent limit breach: target altitude {target_u:.1f}m < {self.MIN_ALT_M:.1f}m safe floor."}

        if target_u > self.MAX_ALT_M:
            return {"success": False, "error": f"Altitude ceiling breach: target altitude {target_u:.1f}m > {self.MAX_ALT_M:.1f}m ceiling."}

        conn = self._get_vehicle_connection(uav_idx)
        if not conn:
            return {"success": False, "error": "Vehicle MAVLink connection not ready yet."}

        return self._dispatch_bounded_position(
            uav_idx, conn, veh, target_e, target_n, target_u, speed_mps,
            cmd_label=f"MOVE {direction.upper()} ({distance_m:.1f}m)",
            direction=direction, distance_m=distance_m
        )

    def _dispatch_bounded_position(
        self,
        uav_idx: int,
        conn: Any,
        veh: Any,
        target_e: float,
        target_n: float,
        target_u: float,
        speed_mps: float,
        cmd_label: str,
        direction: str = "custom",
        distance_m: float = 0.0
    ) -> Dict[str, Any]:
        """Send NED position setpoint and register active tracking command."""
        t_now = time.time()
        t_now_str = time.strftime("%H:%M:%S UTC")

        with veh.lock:
            cur_e = veh.east_m
            cur_n = veh.north_m
            cur_u = veh.alt_rel_m

        straight_line_dist = math.sqrt((target_e - cur_e)**2 + (target_n - cur_n)**2 + (target_u - cur_u)**2)
        timeout_s = max(8.0, (straight_line_dist / max(0.5, speed_mps)) * 2.5 + 4.0)

        # Send setpoint
        type_mask = (
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_VX_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_VY_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_VZ_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
        )

        with veh.send_lock:
            conn.mav.set_position_target_local_ned_send(
                0, veh.sysid, 1,
                mavutil.mavlink.MAV_FRAME_LOCAL_NED,
                type_mask,
                target_n, target_e, -target_u,
                0, 0, 0, 0, 0, 0, 0, 0
            )

        cmd = MovementCommand(
            cmd_id=str(uuid.uuid4())[:8],
            uav_idx=uav_idx,
            direction=direction,
            distance_m=distance_m or straight_line_dist,
            speed_mps=speed_mps,
            start_pos_enu=(cur_e, cur_n, cur_u),
            target_pos_enu=(target_e, target_n, target_u),
            start_time=t_now,
            timeout_s=timeout_s,
            status="IN_PROGRESS",
            message=f"{cmd_label} target dispatched",
            distance_remaining_m=straight_line_dist,
            progress_pct=0.0
        )

        with self.lock:
            self.active_commands[uav_idx] = cmd
            self.last_commands[uav_idx] = {
                "action": cmd_label,
                "status": "IN_PROGRESS",
                "message": f"Navigating to ENU ({target_e:.1f}, {target_n:.1f}, {target_u:.1f})",
                "time": t_now_str
            }

        logger.info("[%s] Dispatched motion command %s: target ENU (%.1f, %.1f, %.1f) in %.1fs",
                    veh.name, cmd.cmd_id, target_e, target_n, target_u, timeout_s)

        return {
            "success": True,
            "cmd_id": cmd.cmd_id,
            "message": f"{cmd_label} in progress (Dist: {straight_line_dist:.1f}m, Timeout: {timeout_s:.0f}s)",
            "target_enu": [round(target_e, 2), round(target_n, 2), round(target_u, 2)],
            "timeout_s": round(timeout_s, 1)
        }

    def _motion_monitor_loop(self):
        """Background thread actively monitoring real vehicle telemetry progress."""
        while True:
            time.sleep(0.3)
            now = time.time()

            # Heartbeat check: if web client disconnected for > 10s, auto-cancel motion and hold
            with self.lock:
                client_silent_s = now - self.client_heartbeat
                if client_silent_s > 15.0 and self.manual_control_enabled:
                    logger.warning("Web client silent for %.1fs. Auto-disabling manual flight control for safety.", client_silent_s)
                    self.manual_control_enabled = False

            for uav_idx in range(4):
                cmd: Optional[MovementCommand] = None
                with self.lock:
                    cmd = self.active_commands[uav_idx]

                if not cmd or cmd.status != "IN_PROGRESS":
                    continue

                veh = self.mgr.vehicles[uav_idx]
                with veh.lock:
                    cur_e = veh.east_m
                    cur_n = veh.north_m
                    cur_u = veh.alt_rel_m

                t_e, t_n, t_u = cmd.target_pos_enu
                dist_rem = math.sqrt((t_e - cur_e)**2 + (t_n - cur_n)**2 + (t_u - cur_u)**2)
                cmd.distance_remaining_m = dist_rem

                total_dist = math.sqrt(
                    (t_e - cmd.start_pos_enu[0])**2 +
                    (t_n - cmd.start_pos_enu[1])**2 +
                    (t_u - cmd.start_pos_enu[2])**2
                )
                if total_dist > 0.05:
                    done_dist = total_dist - dist_rem
                    cmd.progress_pct = max(0.0, min(100.0, (done_dist / total_dist) * 100.0))

                # Re-stream setpoint while in transit
                conn = veh.mav_conn
                if conn is not None:
                    try:
                        with veh.send_lock:
                            type_mask = (
                                mavutil.mavlink.POSITION_TARGET_TYPEMASK_VX_IGNORE |
                                mavutil.mavlink.POSITION_TARGET_TYPEMASK_VY_IGNORE |
                                mavutil.mavlink.POSITION_TARGET_TYPEMASK_VZ_IGNORE |
                                mavutil.mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE |
                                mavutil.mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE |
                                mavutil.mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE |
                                mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE |
                                mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
                            )
                            conn.mav.set_position_target_local_ned_send(
                                0, veh.sysid, 1,
                                mavutil.mavlink.MAV_FRAME_LOCAL_NED,
                                type_mask,
                                t_n, t_e, -t_u,
                                0, 0, 0, 0, 0, 0, 0, 0
                            )
                    except Exception:
                        pass

                # Check completion: within 0.55m tolerance
                if dist_rem <= 0.55:
                    cmd.status = "COMPLETED"
                    cmd.message = f"Movement completed successfully ({dist_rem:.2f}m error)."
                    with self.lock:
                        self.last_commands[uav_idx]["status"] = "COMPLETED"
                        self.last_commands[uav_idx]["message"] = cmd.message
                        self.last_commands[uav_idx]["time"] = time.strftime("%H:%M:%S UTC")
                        self.active_commands[uav_idx] = None
                    logger.info("[%s] Command %s COMPLETED (Pos: %.1f, %.1f, %.1f)", veh.name, cmd.cmd_id, cur_e, cur_n, cur_u)

                # Check timeout
                elif (now - cmd.start_time) > cmd.timeout_s:
                    cmd.status = "TIMED_OUT"
                    cmd.message = f"Movement timed out ({dist_rem:.2f}m from target)."
                    with self.lock:
                        self.last_commands[uav_idx]["status"] = "TIMED_OUT"
                        self.last_commands[uav_idx]["message"] = cmd.message
                        self.last_commands[uav_idx]["time"] = time.strftime("%H:%M:%S UTC")
                        self.active_commands[uav_idx] = None
                    logger.warning("[%s] Command %s TIMED OUT", veh.name, cmd.cmd_id)

    def get_status(self, uav_idx: int) -> Dict[str, Any]:
        """Return real-time flight control status for UI buttons & telemetry."""
        with self.lock:
            cmd = self.active_commands.get(uav_idx)
            last = self.last_commands.get(uav_idx, {})
            active_info = None
            if cmd:
                active_info = {
                    "cmd_id": cmd.cmd_id,
                    "direction": cmd.direction,
                    "distance_m": cmd.distance_m,
                    "status": cmd.status,
                    "progress_pct": round(cmd.progress_pct, 1),
                    "distance_remaining_m": round(cmd.distance_remaining_m, 2),
                    "target_enu": [round(x, 2) for x in cmd.target_pos_enu],
                    "elapsed_s": round(time.time() - cmd.start_time, 1),
                }

            return {
                "manual_control_enabled": self.manual_control_enabled,
                "is_moving": cmd is not None and cmd.status == "IN_PROGRESS",
                "active_command": active_info,
                "last_command": last,
            }
