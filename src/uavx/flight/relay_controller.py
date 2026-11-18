"""
Dynamic Link-Optimized Relay Positioning Controller.
Computes optimal 3D waypoints for aerial relay UAVs by evaluating Line-of-Sight
clearance over obstacles and balancing RF link margins between GCS and surveyors.
"""

from __future__ import annotations
import logging
import math
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

from uavx.network.los_calculator import ObstacleBBox, is_los_clear


logger = logging.getLogger(__name__)


@dataclass
class RelayEvaluationResult:
    position: Tuple[float, float, float]
    los_gcs: bool
    los_surveyors: Dict[str, bool]
    rssi_gcs_dbm: float
    rssi_surveyors_dbm: Dict[str, float]
    score: float


class RelayController:
    """
    Computes active, link-optimized 3D spatial setpoints for aerial relay UAVs.
    """

    def __init__(
        self,
        gcs_position: Tuple[float, float, float] = (0.0, 0.0, 1.5),
        obstacles: Optional[List[ObstacleBBox]] = None,
        carrier_freq_ghz: float = 2.4,
        tx_power_dbm: float = 20.0,
        path_loss_exponent: float = 2.8,
        min_altitude_m: float = 50.0,
        max_altitude_m: float = 60.0,
        obstacle_clearance_m: float = 3.0,
        smoothing_factor: float = 0.35,
        max_comm_range_m: float = 100.0,
        safety_margin_ratio: float = 0.90,
    ):
        self.gcs_pos = gcs_position
        self.obstacles = obstacles or []
        self.carrier_freq_ghz = carrier_freq_ghz
        self.tx_power_dbm = tx_power_dbm
        self.path_loss_exponent = path_loss_exponent
        self.min_alt_m = min_altitude_m
        self.max_alt_m = max_altitude_m
        self.clearance_m = obstacle_clearance_m
        self.smoothing_factor = smoothing_factor
        self.max_comm_range_m = max_comm_range_m
        self.max_safe_range_m = max_comm_range_m * safety_margin_ratio  # 90.0m default

        # Free space reference loss at d0 = 1.0m
        c = 3e8
        wavelength = c / (self.carrier_freq_ghz * 1e9)
        self.ref_loss_db = 20.0 * math.log10((4.0 * math.pi * 1.0) / wavelength)

        # Pre-compute expanded obstacle bounding boxes for clearance checking
        self._expanded_obstacles = self._build_expanded_obstacles()

        # Previous smoothed setpoint: (x, y, z)
        self._last_setpoint: Optional[Tuple[float, float, float]] = None

    def set_obstacles(self, obstacles: List[ObstacleBBox]) -> None:
        """Update active obstacle set and re-expand bounding boxes."""
        self.obstacles = obstacles
        self._expanded_obstacles = self._build_expanded_obstacles()

    def _build_expanded_obstacles(self) -> List[ObstacleBBox]:
        """Expand obstacle bounding boxes by clearance_m on all sides."""
        expanded = []
        for o in self.obstacles:
            expanded.append(ObstacleBBox(
                x_min=o.x_min - self.clearance_m,
                x_max=o.x_max + self.clearance_m,
                y_min=o.y_min - self.clearance_m,
                y_max=o.y_max + self.clearance_m,
                z_min=max(0.0, o.z_min),
                z_max=o.z_max + self.clearance_m,
                name=f"{o.name}_clearance",
            ))
        return expanded

    def _calc_path_loss_db(self, dist_m: float) -> float:
        """Log-distance path loss."""
        d = max(1.0, dist_m)
        return self.ref_loss_db + 10.0 * self.path_loss_exponent * math.log10(d)

    def _calc_rssi_dbm(self, pos_a: Tuple[float, float, float], pos_b: Tuple[float, float, float]) -> float:
        """Compute estimated line-of-sight RSSI in dBm between two points."""
        dx = pos_b[0] - pos_a[0]
        dy = pos_b[1] - pos_a[1]
        dz = pos_b[2] - pos_a[2]
        dist = math.sqrt(dx * dx + dy * dy + dz * dz)
        return self.tx_power_dbm - self._calc_path_loss_db(dist)

    def compute_optimal_position(
        self,
        surveyor_positions: Dict[str, Tuple[float, float, float]],
    ) -> Tuple[float, float, float]:
        """
        Compute optimal 3D Cartesian waypoint (x, y, z) in meters for Relay UAV.

        Args:
            surveyor_positions: Map of uav_id -> (x, y, z) in local Cartesian meters.

        Returns:
            Optimal smoothed setpoint (x, y, z) in local Cartesian meters.
        """
        if not surveyor_positions:
            # Default fallback when no surveyors active
            fallback = (20.0, 0.0, (self.min_alt_m + self.max_alt_m) / 2.0)
            self._last_setpoint = fallback
            return fallback

        # 1. Asymmetric surveyor weighting:
        # Distance-weight surveyors relative to GCS so the disadvantaged/farther surveyor gets closer relay support
        weights = {}
        total_w = 0.0
        for u_id, pos in surveyor_positions.items():
            d_to_gcs = math.sqrt(
                (pos[0] - self.gcs_pos[0]) ** 2 +
                (pos[1] - self.gcs_pos[1]) ** 2 +
                (pos[2] - self.gcs_pos[2]) ** 2
            )
            w = max(1.0, d_to_gcs ** 1.5)
            weights[u_id] = w
            total_w += w

        weighted_sx = sum(pos[0] * (weights[u_id] / total_w) for u_id, pos in surveyor_positions.items())
        weighted_sy = sum(pos[1] * (weights[u_id] / total_w) for u_id, pos in surveyor_positions.items())
        weighted_sz = sum(pos[2] * (weights[u_id] / total_w) for u_id, pos in surveyor_positions.items())

        # Base geometric candidate point: midpoint between GCS and weighted surveyor centroid
        base_x = self.gcs_pos[0] + 0.50 * (weighted_sx - self.gcs_pos[0])
        base_y = self.gcs_pos[1] + 0.50 * (weighted_sy - self.gcs_pos[1])
        nominal_z = max(self.min_alt_m, min(self.max_alt_m, 26.0))

        # 2. Heuristic search grid around base candidate:
        # Evaluate spatial offsets: lateral grid x altitudes
        dx_candidates = [-60.0, -40.0, -20.0, 0.0, 20.0, 40.0, 60.0, 80.0]
        dy_candidates = [-40.0, -20.0, 0.0, 20.0, 40.0]
        z_candidates = [self.min_alt_m, (self.min_alt_m + self.max_alt_m) / 2.0, self.max_alt_m]

        best_score = -float("inf")
        best_pos = (base_x, base_y, nominal_z)

        for dz in z_candidates:
            for dx in dx_candidates:
                for dy in dy_candidates:
                    candidate = (base_x + dx, base_y + dy, dz)

                    # A. Check LoS to GCS with obstacle clearance
                    los_gcs_clear, _ = is_los_clear(candidate, self.gcs_pos, self._expanded_obstacles)

                    # B. Check LoS to all active surveyors with obstacle clearance
                    los_surveyors_clear = True
                    surveyor_rssis = []
                    for s_id, s_pos in surveyor_positions.items():
                        s_clear, _ = is_los_clear(candidate, s_pos, self._expanded_obstacles)
                        if not s_clear:
                            los_surveyors_clear = False
                        s_rssi = self._calc_rssi_dbm(candidate, s_pos)
                        surveyor_rssis.append(s_rssi)

                    rssi_gcs = self._calc_rssi_dbm(candidate, self.gcs_pos)
                    min_surveyor_rssi = min(surveyor_rssis) if surveyor_rssis else -100.0
                    mean_surveyor_rssi = sum(surveyor_rssis) / len(surveyor_rssis) if surveyor_rssis else -100.0

                    # Worst-link bottleneck
                    bottleneck_rssi = min(rssi_gcs, min_surveyor_rssi)
                    # Link balance penalty
                    balance_imbalance = abs(rssi_gcs - mean_surveyor_rssi)

                    # Range safety margin penalty (Rule 3: keep inter-node distances <= 90m whenever possible)
                    dist_gcs = math.sqrt(
                        (candidate[0] - self.gcs_pos[0]) ** 2 +
                        (candidate[1] - self.gcs_pos[1]) ** 2 +
                        (candidate[2] - self.gcs_pos[2]) ** 2
                    )
                    range_margin_penalty = 0.0
                    if dist_gcs > self.max_safe_range_m:
                        range_margin_penalty += (dist_gcs - self.max_safe_range_m) * 2.0
                    if dist_gcs > self.max_comm_range_m:
                        range_margin_penalty += 100.0

                    for s_pos in surveyor_positions.values():
                        dist_s = math.sqrt(
                            (candidate[0] - s_pos[0]) ** 2 +
                            (candidate[1] - s_pos[1]) ** 2 +
                            (candidate[2] - s_pos[2]) ** 2
                        )
                        if dist_s > self.max_safe_range_m:
                            range_margin_penalty += (dist_s - self.max_safe_range_m) * 2.0
                        if dist_s > self.max_comm_range_m:
                            range_margin_penalty += 100.0

                    # Penalty score:
                    # - Heavy penalty if LoS is blocked (forces clearance)
                    # - High reward for keeping bottleneck RSSI >= -80 dBm
                    # - Reward balanced links
                    # - Slight penalty for higher altitude to conserve energy
                    # - Range margin penalty for > 90m / > 100m hops
                    score = bottleneck_rssi - 0.40 * balance_imbalance - 0.15 * (dz - self.min_alt_m) - range_margin_penalty
                    if not los_gcs_clear:
                        score -= 50.0
                    if not los_surveyors_clear:
                        score -= 50.0

                    if score > best_score:
                        best_score = score
                        best_pos = candidate

        # 3. Trajectory smoothing (exponential low-pass filter)
        if self._last_setpoint is not None:
            sx = self.smoothing_factor * best_pos[0] + (1.0 - self.smoothing_factor) * self._last_setpoint[0]
            sy = self.smoothing_factor * best_pos[1] + (1.0 - self.smoothing_factor) * self._last_setpoint[1]
            sz = self.smoothing_factor * best_pos[2] + (1.0 - self.smoothing_factor) * self._last_setpoint[2]
            smoothed = (round(sx, 2), round(sy, 2), round(sz, 2))
        else:
            smoothed = (round(best_pos[0], 2), round(best_pos[1], 2), round(best_pos[2], 2))

        self._last_setpoint = smoothed
        return smoothed

    def compute_relay_chain(
        self,
        surveyor_positions: Dict[str, Tuple[float, float, float]],
        surveyor_weights: Optional[Dict[str, float]] = None,
    ) -> Dict[str, Tuple[float, float, float]]:
        """
        Compute dynamic 3D waypoints for Dynamic Opportunistic Multi-Hop Mesh (1 to 3 hops):
        - UAV_6 (Backbone Gateway, 85m AGL): Anchors near arena boundary (X ~ 10m to 30m, Y ~ 500m), within 90m of GCS (-75, 500, 1.5).
        - UAV_8 (Intermediate Relay, 70m AGL): Intermediate cluster midpoint (X ~ 180m to 250m).
        - UAV_2 (Forward Relay, 55m AGL): Forward apex tracking active surveyor centroid (X ~ 350m to 450m).
        """
        if surveyor_positions:
            weights = surveyor_weights or {s: 1.0 for s in surveyor_positions}
            total_w = sum(weights.get(s, 1.0) for s in surveyor_positions) or 1.0
            tgt_x = sum(surveyor_positions[s][0] * (weights.get(s, 1.0) / total_w) for s in surveyor_positions)
            tgt_y = sum(surveyor_positions[s][1] * (weights.get(s, 1.0) / total_w) for s in surveyor_positions)
        else:
            tgt_x, tgt_y = 400.0, 500.0

        # 1. UAV_6 Backbone Gateway (85m AGL):
        # Anchored near boundary (X ~ 10m to 30m, Y ~ 500m), within 90m of GCS (-75, 500, 1.5)
        dy6 = max(-25.0, min(25.0, (tgt_y - 500.0) * 0.15))
        uav6_x = 20.0
        uav6_y = 500.0 + dy6
        uav6_z = 85.0

        # 2. UAV_8 Intermediate Relay (70m AGL):
        # Positioned at intermediate cluster midpoint (X ~ 180m to 250m)
        dy8 = max(-60.0, min(60.0, (tgt_y - 500.0) * 0.45))
        uav8_x = 210.0
        uav8_y = 500.0 + dy8
        uav8_z = 70.0

        # 3. UAV_2 Forward Relay (55m AGL):
        # Tracks active surveyor centroid, advancing forward up to X ~ 350m-450m
        dy2 = max(-120.0, min(120.0, (tgt_y - 500.0) * 0.75))
        uav2_x = min(450.0, max(350.0, tgt_x - 30.0))
        uav2_y = 500.0 + dy2
        uav2_z = 55.0

        return {
            "UAV_6": (round(uav6_x, 2), round(uav6_y, 2), round(uav6_z, 2)),
            "UAV_8": (round(uav8_x, 2), round(uav8_y, 2), round(uav8_z, 2)),
            "UAV_2": (round(uav2_x, 2), round(uav2_y, 2), round(uav2_z, 2)),
        }

    @staticmethod
    def clamp_velocity(vx: float, vy: float, max_speed: float = 5.0) -> Tuple[float, float]:
        """Clamp horizontal velocity vector so norm(vx, vy) <= max_speed (team limit, default 5.0 m/s; not an official limit)."""
        speed = math.hypot(vx, vy)
        if speed > max_speed and speed > 0:
            scale = max_speed / speed
            return vx * scale, vy * scale
        return vx, vy


def clamp_velocity(vx: float, vy: float, max_speed: float = 5.0) -> Tuple[float, float]:
    """Clamp horizontal velocity vector so norm(vx, vy) <= max_speed."""
    return RelayController.clamp_velocity(vx, vy, max_speed)
