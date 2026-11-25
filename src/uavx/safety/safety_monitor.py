"""
Safety Layer Module (Module 8 in architecture.md).
Enforces geofence constraints, minimum inter-UAV separation, and battery thresholds.
"""

from __future__ import annotations
import logging
import math
from dataclasses import dataclass
from typing import TYPE_CHECKING, Callable, Dict, List, Optional

from uavx.config import (
    SafetyConfig,
    MIN_SEPARATION_M,
    MAX_OPERATIONAL_HEIGHT_M,
    MAX_FLIGHT_SPEED_MPS,
    MAX_POI_REPORTING_LATENCY_S,
)
from uavx.flight.mavsdk_interface import UAVTelemetryState

if TYPE_CHECKING:
    from uavx.safety.speed_compliance import SpeedReport


logger = logging.getLogger(__name__)


@dataclass
class SafetyViolation:
    violation_type: str  # "GEOFENCE", "COLLISION_RISK", "BATTERY_WARNING", "BATTERY_CRITICAL", "MAX_SPEED"
    uav_id: str
    message: str
    timestamp_s: float
    secondary_uav_id: Optional[str] = None
    distance_m: Optional[float] = None


class SafetyMonitor:
    """
    Continuous real-time safety constraint evaluator enforcing:
    - Rule 5: Minimum 20.0m inter-vehicle 3D Euclidean separation
    - Rule 5: Maximum 100.0m operational altitude ceiling
    - Team speed limit from config, 5.0 m/s by default (official guidance is a recommended 10 m/s)
    - Geofence & Battery RTL thresholds
    """

    def __init__(self, safety_config: Optional[SafetyConfig] = None):
        self.config = safety_config or SafetyConfig()
        self.violations: List[SafetyViolation] = []
        self._battery_critical_recorded: set[str] = set()
        self._battery_warning_recorded: set[str] = set()
        self.min_separation_recorded_m: float = 999.0
        self.closest_pair: str = "N/A"
        self.max_height_recorded_m: float = 0.0
        self.max_speed_recorded_mps: float = 0.0
        self.total_safety_violations: int = 0
        self.collision_risks: int = 0
        self.geofence_violations: int = 0
        self.speed_violation_count: int = 0
        # Phase 2D. Defaults keep legacy results identical: tolerance 0 means "> limit is a violation".
        self.max_vertical_speed_recorded_mps: float = 0.0
        self.speed_violation_episodes: int = 0
        self.speed_over_limit_samples: int = 0
        self.speed_samples_evaluated: int = 0
        self.speed_evidence_required: bool = False
        self._in_speed_episode: Dict[str, bool] = {}

    def check_geofence(self, telemetry: UAVTelemetryState, now_s: float = 0.0) -> Optional[SafetyViolation]:
        """
        Ensure UAV is within prescribed 3D arena boundaries [min_x, max_x, min_y, max_y, min_z, max_z]
        and GPS geofence (Rule 7).
        """
        gf = self.config.geofence
        lat, lon, alt = telemetry.latitude_deg, telemetry.longitude_deg, telemetry.relative_altitude_m
        lx, ly = telemetry.local_x_m, telemetry.local_y_m

        # Track maximum observed altitude
        if alt > self.max_height_recorded_m:
            self.max_height_recorded_m = alt

        # 1. Check local Cartesian arena boundaries if available
        if lx != 0.0 or ly != 0.0:
            if not (gf.min_x_m <= lx <= gf.max_x_m and gf.min_y_m <= ly <= gf.max_y_m):
                self.geofence_violations += 1
                self.total_safety_violations += 1
                v = SafetyViolation(
                    violation_type="GEOFENCE",
                    uav_id=telemetry.uav_id,
                    message=f"Local coordinates out of arena bounds (x={lx:.1f}m in [{gf.min_x_m}, {gf.max_x_m}], y={ly:.1f}m in [{gf.min_y_m}, {gf.max_y_m}])",
                    timestamp_s=now_s,
                )
                self.violations.append(v)
                logger.error("[GEOFENCE VIOLATION] %s breached arena boundary: %s", telemetry.uav_id, v.message)
                return v

        # 2. Check GPS coordinates if available
        if lat != 0.0 or lon != 0.0:
            if not (gf.min_lat <= lat <= gf.max_lat and gf.min_lon <= lon <= gf.max_lon):
                self.geofence_violations += 1
                self.total_safety_violations += 1
                v = SafetyViolation(
                    violation_type="GEOFENCE",
                    uav_id=telemetry.uav_id,
                    message=f"Latitude/Longitude out of bounds (lat={lat:.6f}, lon={lon:.6f})",
                    timestamp_s=now_s,
                )
                self.violations.append(v)
                logger.error("[GEOFENCE VIOLATION] %s breached arena boundary: %s", telemetry.uav_id, v.message)
                return v

        # 3. Check altitude limits if in air
        if telemetry.in_air and not (gf.min_alt_m <= alt <= gf.max_alt_m):
            self.geofence_violations += 1
            self.total_safety_violations += 1
            v = SafetyViolation(
                violation_type="GEOFENCE",
                uav_id=telemetry.uav_id,
                message=f"Altitude out of bounds (alt={alt:.1f}m, bounds=[{gf.min_alt_m}, {gf.max_alt_m}])",
                timestamp_s=now_s,
            )
            self.violations.append(v)
            logger.error("[SAFETY VIOLATION] %s altitude ceiling breached: %.2fm > %.1fm", telemetry.uav_id, alt, gf.max_alt_m)
            return v

        return None

    def check_battery(self, telemetry: UAVTelemetryState, now_s: float = 0.0) -> Optional[SafetyViolation]:
        """Check for battery warning and critical RTL thresholds."""
        bat = self.config.battery
        pct = telemetry.battery_percentage

        if pct <= bat.critical_rth_percent:
            if telemetry.uav_id not in self._battery_critical_recorded:
                self._battery_critical_recorded.add(telemetry.uav_id)
                v = SafetyViolation(
                    violation_type="BATTERY_CRITICAL",
                    uav_id=telemetry.uav_id,
                    message=f"Battery critical ({pct:.1f}% <= {bat.critical_rth_percent}%). Mandatory RTL required.",
                    timestamp_s=now_s,
                )
                self.violations.append(v)
                self.total_safety_violations += 1
                logger.critical("[Safety] %s CRITICAL BATTERY: %s", telemetry.uav_id, v.message)
                return v

        elif pct <= bat.warning_percent:
            if telemetry.uav_id not in self._battery_warning_recorded:
                self._battery_warning_recorded.add(telemetry.uav_id)
                v = SafetyViolation(
                    violation_type="BATTERY_WARNING",
                    uav_id=telemetry.uav_id,
                    message=f"Battery low warning ({pct:.1f}% <= {bat.warning_percent}%).",
                    timestamp_s=now_s,
                )
                self.violations.append(v)
                logger.warning("[Safety] %s BATTERY WARNING: %s", telemetry.uav_id, v.message)
                return v

        return None

    def check_speed(self, telemetry: UAVTelemetryState, now_s: float = 0.0) -> Optional[SafetyViolation]:
        """Check if UAV exceeds maximum flight speed constraint (team limit from config: 5.0 m/s by default, not an official limit)."""
        speed = telemetry.ground_speed_m_s
        if speed == 0.0 and telemetry.velocity_ned != (0.0, 0.0, 0.0):
            speed = math.hypot(telemetry.velocity_ned[0], telemetry.velocity_ned[1])

        if speed > self.max_speed_recorded_mps:
            self.max_speed_recorded_mps = speed
        self.max_vertical_speed_recorded_mps = max(self.max_vertical_speed_recorded_mps, abs(telemetry.velocity_ned[2]))

        max_speed = getattr(self.config, "max_flight_speed_mps", MAX_FLIGHT_SPEED_MPS)
        tolerance = getattr(self.config, "speed_noise_tolerance_mps", 0.0)
        if telemetry.in_air:
            self.speed_samples_evaluated += 1
            if speed > max_speed:
                self.speed_over_limit_samples += 1
        over = speed > max_speed + tolerance and telemetry.in_air
        if over and not self._in_speed_episode.get(telemetry.uav_id, False):
            self.speed_violation_episodes += 1
        self._in_speed_episode[telemetry.uav_id] = over
        if over:
            self.speed_violation_count += 1
            self.total_safety_violations += 1
            v = SafetyViolation(
                violation_type="MAX_SPEED",
                uav_id=telemetry.uav_id,
                message=f"Speed {speed:.2f}m/s exceeds max limit {max_speed:.2f}m/s",
                timestamp_s=now_s,
            )
            self.violations.append(v)
            logger.warning("[SAFETY VIOLATION] %s exceeded max speed: %.2fm/s > %.1fm/s", telemetry.uav_id, speed, max_speed)
            return v

        return None

    def apply_speed_report(self, uav_id: str, report: "SpeedReport", now_s: float = 0.0) -> None:
        """
        Replace the loop-sampled speed result with the adapter's report, which covers every autopilot
        velocity message over the whole flight, including takeoff and the return leg. One violation
        entry is recorded per overspeed episode, so a flight with any overspeed can never total zero.
        """
        self.violations = [v for v in self.violations if v.violation_type != "MAX_SPEED"]
        self.total_safety_violations = (self.total_safety_violations - self.speed_violation_count)
        self.speed_violation_count = report.violation_samples
        self.speed_violation_episodes = report.violation_episodes
        self.speed_over_limit_samples = report.over_limit_samples
        self.speed_samples_evaluated = report.samples
        self.max_speed_recorded_mps = report.max_horizontal_mps
        self.max_vertical_speed_recorded_mps = max(report.max_climb_mps, report.max_descent_mps)
        self.speed_evidence_required = True
        self.total_safety_violations += report.violation_samples
        for episode in range(report.violation_episodes):
            self.violations.append(SafetyViolation(
                violation_type="MAX_SPEED",
                uav_id=uav_id,
                message=(f"Overspeed episode {episode + 1}/{report.violation_episodes}: peak "
                         f"{report.max_horizontal_mps:.2f} m/s, limit {report.limit_mps:.2f} + tolerance "
                         f"{report.tolerance_mps:.2f} m/s; {report.violation_samples} samples in total"),
                timestamp_s=now_s,
            ))

    def compliance_status(self) -> str:
        """
        COMPLIANT only when no violation was recorded AND speed evidence exists. A flight whose speed
        was never measured is UNVERIFIED, never compliant.
        """
        if self.violations or self.total_safety_violations or self.speed_violation_count:
            return "VIOLATIONS_RECORDED"
        if self.speed_evidence_required and self.speed_samples_evaluated == 0:
            return "UNVERIFIED"
        return "COMPLIANT"

    def check_swarm_separation(
        self,
        telemetry_map: Dict[str, UAVTelemetryState] | List[UAVTelemetryState],
        now_s: float = 0.0,
        airborne: Optional[Callable[[UAVTelemetryState], bool]] = None,
    ) -> List[SafetyViolation]:
        """
        `airborne` decides which UAVs count (default: their in_air flag).
        Check all UAV pairs for minimum inter-UAV separation violations (Rule 5: >= 20.0m barrier).
        Calculates 3D Euclidean distance: sqrt((x_i - x_j)**2 + (y_i - y_j)**2 + (z_i - z_j)**2).
        """
        violations: List[SafetyViolation] = []
        if isinstance(telemetry_map, dict):
            telemetry_list = list(telemetry_map.values())
        else:
            telemetry_list = list(telemetry_map)

        for i in range(len(telemetry_list)):
            for j in range(i + 1, len(telemetry_list)):
                u1 = telemetry_list[i]
                u2 = telemetry_list[j]

                # Only evaluate separation when both UAVs are airborne
                counts = airborne or (lambda t: t.in_air)
                if not (counts(u1) and counts(u2)):
                    continue

                # Calculate 3D Euclidean distance in local Cartesian or converted GPS coordinates
                if u1.local_x_m != 0.0 or u1.local_y_m != 0.0 or u2.local_x_m != 0.0 or u2.local_y_m != 0.0:
                    dx = u1.local_x_m - u2.local_x_m
                    dy = u1.local_y_m - u2.local_y_m
                    dz = u1.relative_altitude_m - u2.relative_altitude_m
                else:
                    d_lat = math.radians(u2.latitude_deg - u1.latitude_deg) * 6371000.0
                    mean_lat = math.radians((u1.latitude_deg + u2.latitude_deg) / 2.0)
                    d_lon = math.radians(u2.longitude_deg - u1.longitude_deg) * 6371000.0 * math.cos(mean_lat)
                    dz = u2.relative_altitude_m - u1.relative_altitude_m
                    dx = d_lon
                    dy = d_lat

                dist_3d = math.sqrt(dx**2 + dy**2 + dz**2)

                # Record global minimum separation observed
                if dist_3d < self.min_separation_recorded_m:
                    self.min_separation_recorded_m = dist_3d
                    self.closest_pair = f"{u1.uav_id}-{u2.uav_id}"

                # Flag safety breach if distance is below minimum separation barrier
                if dist_3d < self.config.min_separation_m or (airborne is not None and not math.isfinite(dist_3d)):
                    self.collision_risks += 1
                    self.total_safety_violations += 1
                    v = SafetyViolation(
                        violation_type="COLLISION_RISK",
                        uav_id=u1.uav_id,
                        secondary_uav_id=u2.uav_id,
                        distance_m=dist_3d,
                        message=f"Separation {dist_3d:.2f}m < threshold {self.config.min_separation_m:.2f}m",
                        timestamp_s=now_s,
                    )
                    violations.append(v)
                    self.violations.append(v)
                    logger.warning(
                        "[SAFETY VIOLATION] %s and %s separation breached: %.2fm < %.1fm",
                        u1.uav_id, u2.uav_id, dist_3d, self.config.min_separation_m,
                    )

        return violations

    def check_safety(
        self,
        fleet_telemetry: Dict[str, UAVTelemetryState] | List[UAVTelemetryState],
        now_s: float = 0.0,
    ) -> List[SafetyViolation]:
        """
        Unified safety check evaluating geofence, altitude limits, speed ceiling, battery, and 3D separation.
        """
        violations: List[SafetyViolation] = []
        if isinstance(fleet_telemetry, dict):
            telemetry_list = list(fleet_telemetry.values())
        else:
            telemetry_list = list(fleet_telemetry)

        for telem in telemetry_list:
            gv = self.check_geofence(telem, now_s)
            if gv:
                violations.append(gv)
            bv = self.check_battery(telem, now_s)
            if bv:
                violations.append(bv)
            sv = self.check_speed(telem, now_s)
            if sv:
                violations.append(sv)

        sep_v = self.check_swarm_separation(fleet_telemetry, now_s)
        violations.extend(sep_v)
        return violations
