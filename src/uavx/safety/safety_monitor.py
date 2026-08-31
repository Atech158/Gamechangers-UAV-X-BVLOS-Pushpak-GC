"""
Safety Layer Module (Module 8 in architecture.md).
Enforces geofence constraints, minimum inter-UAV separation, and battery thresholds.
"""

from __future__ import annotations
import logging
import math
from dataclasses import dataclass
from typing import Dict, List, Optional

from uavx.config import SafetyConfig
from uavx.flight.mavsdk_interface import UAVTelemetryState


logger = logging.getLogger(__name__)


@dataclass
class SafetyViolation:
    violation_type: str  # "GEOFENCE", "COLLISION_RISK", "BATTERY_WARNING", "BATTERY_CRITICAL"
    uav_id: str
    message: str
    timestamp_s: float
    secondary_uav_id: Optional[str] = None
    distance_m: Optional[float] = None


class SafetyMonitor:
    """
    Continuous real-time safety constraint evaluator.
    """

    def __init__(self, safety_config: SafetyConfig):
        self.config = safety_config
        self.violations: List[SafetyViolation] = []

    def check_geofence(self, telemetry: UAVTelemetryState, now_s: float) -> Optional[SafetyViolation]:
        """Ensure UAV is within prescribed latitude, longitude, and altitude boundaries."""
        gf = self.config.geofence
        lat, lon, alt = telemetry.latitude_deg, telemetry.longitude_deg, telemetry.relative_altitude_m

        # Skip check if telemetry has not acquired valid GPS position yet
        if lat == 0.0 and lon == 0.0:
            return None

        if not (gf.min_lat <= lat <= gf.max_lat and gf.min_lon <= lon <= gf.max_lon):
            v = SafetyViolation(
                violation_type="GEOFENCE",
                uav_id=telemetry.uav_id,
                message=f"Latitude/Longitude out of bounds (lat={lat:.6f}, lon={lon:.6f})",
                timestamp_s=now_s,
            )
            self.violations.append(v)
            logger.error("[Safety] %s GEOFENCE BREACH: %s", telemetry.uav_id, v.message)
            return v

        if not (gf.min_alt_m <= alt <= gf.max_alt_m) and telemetry.in_air:
            v = SafetyViolation(
                violation_type="GEOFENCE",
                uav_id=telemetry.uav_id,
                message=f"Altitude out of bounds (alt={alt:.1f}m, bounds=[{gf.min_alt_m}, {gf.max_alt_m}])",
                timestamp_s=now_s,
            )
            self.violations.append(v)
            logger.error("[Safety] %s GEOFENCE ALTITUDE BREACH: %s", telemetry.uav_id, v.message)
            return v

        return None

    def check_battery(self, telemetry: UAVTelemetryState, now_s: float) -> Optional[SafetyViolation]:
        """Check for battery warning and critical RTL thresholds."""
        bat = self.config.battery
        pct = telemetry.battery_percentage

        if pct <= bat.critical_rth_percent:
            v = SafetyViolation(
                violation_type="BATTERY_CRITICAL",
                uav_id=telemetry.uav_id,
                message=f"Battery critical ({pct:.1f}% <= {bat.critical_rth_percent}%). Mandatory RTL required.",
                timestamp_s=now_s,
            )
            self.violations.append(v)
            logger.critical("[Safety] %s CRITICAL BATTERY: %s", telemetry.uav_id, v.message)
            return v

        if pct <= bat.warning_percent:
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

    def check_swarm_separation(
        self,
        telemetry_map: Dict[str, UAVTelemetryState],
        now_s: float,
    ) -> List[SafetyViolation]:
        """Check all UAV pairs for minimum inter-UAV separation violations."""
        violations: List[SafetyViolation] = []
        uav_ids = list(telemetry_map.keys())

        for i in range(len(uav_ids)):
            for j in range(i + 1, len(uav_ids)):
                u1 = telemetry_map[uav_ids[i]]
                u2 = telemetry_map[uav_ids[j]]

                if not (u1.in_air and u2.in_air):
                    continue

                # Approximate distance in meters using Equirectangular approximation
                d_lat = math.radians(u2.latitude_deg - u1.latitude_deg) * 6371000.0
                mean_lat = math.radians((u1.latitude_deg + u2.latitude_deg) / 2.0)
                d_lon = math.radians(u2.longitude_deg - u1.longitude_deg) * 6371000.0 * math.cos(mean_lat)
                d_alt = u2.relative_altitude_m - u1.relative_altitude_m
                dist_m = math.sqrt(d_lat**2 + d_lon**2 + d_alt**2)

                if dist_m < self.config.min_separation_m:
                    v = SafetyViolation(
                        violation_type="COLLISION_RISK",
                        uav_id=u1.uav_id,
                        secondary_uav_id=u2.uav_id,
                        distance_m=dist_m,
                        message=f"Separation {dist_m:.2f}m < threshold {self.config.min_separation_m:.2f}m",
                        timestamp_s=now_s,
                    )
                    violations.append(v)
                    self.violations.append(v)
                    logger.warning("[Safety] COLLISION RISK between %s and %s: %.2fm", u1.uav_id, u2.uav_id, dist_m)

        return violations
