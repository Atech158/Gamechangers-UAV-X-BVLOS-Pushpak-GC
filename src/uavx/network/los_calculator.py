"""
Line-of-Sight (LoS) Obstacle Intersection Engine.
Lightweight 3D ray-AABB (Axis-Aligned Bounding Box) intersection using the
slab method (Kay-Kajiya algorithm) for computing whether direct line-of-sight
between two nodes is blocked by world obstacles.
"""

from __future__ import annotations
import logging
import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from typing import List, Optional, Tuple

logger = logging.getLogger(__name__)


@dataclass
class ObstacleBBox:
    """Axis-aligned bounding box representing a world obstacle."""
    x_min: float
    x_max: float
    y_min: float
    y_max: float
    z_min: float
    z_max: float
    name: str = ""

    @property
    def center(self) -> Tuple[float, float, float]:
        return (
            (self.x_min + self.x_max) / 2.0,
            (self.y_min + self.y_max) / 2.0,
            (self.z_min + self.z_max) / 2.0,
        )

    @property
    def size(self) -> Tuple[float, float, float]:
        return (
            self.x_max - self.x_min,
            self.y_max - self.y_min,
            self.z_max - self.z_min,
        )


def _ray_aabb_intersect(
    origin: Tuple[float, float, float],
    direction: Tuple[float, float, float],
    ray_length: float,
    bbox: ObstacleBBox,
) -> Optional[Tuple[float, float]]:
    """
    Slab intersection test (Kay-Kajiya algorithm).
    Returns (t_enter, t_exit) as fractions of ray_length if ray intersects the AABB,
    or None if no intersection.

    The ray is parameterized as: P(t) = origin + t * direction, where t ∈ [0, ray_length].
    """
    t_min = 0.0
    t_max = ray_length

    for i in range(3):
        o = origin[i]
        d = direction[i]
        lo = [bbox.x_min, bbox.y_min, bbox.z_min][i]
        hi = [bbox.x_max, bbox.y_max, bbox.z_max][i]

        if abs(d) < 1e-12:
            # Ray is parallel to this slab
            if o < lo or o > hi:
                return None  # Ray is outside the slab, no intersection
            continue

        inv_d = 1.0 / d
        t1 = (lo - o) * inv_d
        t2 = (hi - o) * inv_d

        if t1 > t2:
            t1, t2 = t2, t1

        t_min = max(t_min, t1)
        t_max = min(t_max, t2)

        if t_min > t_max:
            return None  # No intersection

    return (t_min, t_max)


def is_los_clear(
    pos_a: Tuple[float, float, float],
    pos_b: Tuple[float, float, float],
    obstacles: List[ObstacleBBox],
) -> Tuple[bool, float]:
    """
    Check whether direct line-of-sight between pos_a and pos_b is clear.

    Args:
        pos_a: (x, y, z) position of node A in local Cartesian meters.
        pos_b: (x, y, z) position of node B in local Cartesian meters.
        obstacles: List of world obstacle bounding boxes.

    Returns:
        (is_clear, penetration_distance_m):
            is_clear: True if no obstacles block the direct ray.
            penetration_distance_m: Total distance the ray travels through
                                    obstacles (0.0 if clear).
    """
    if not obstacles:
        return (True, 0.0)

    # Compute ray direction and length
    dx = pos_b[0] - pos_a[0]
    dy = pos_b[1] - pos_a[1]
    dz = pos_b[2] - pos_a[2]
    ray_length = math.sqrt(dx * dx + dy * dy + dz * dz)

    if ray_length < 1e-6:
        return (True, 0.0)

    # Normalize direction
    direction = (dx / ray_length, dy / ray_length, dz / ray_length)

    total_penetration = 0.0
    is_blocked = False

    for bbox in obstacles:
        result = _ray_aabb_intersect(pos_a, direction, ray_length, bbox)
        if result is not None:
            t_enter, t_exit = result
            penetration = t_exit - t_enter
            if penetration > 0.01:  # Minimum 1cm to count
                total_penetration += penetration
                is_blocked = True

    return (not is_blocked, total_penetration)


def check_los_with_details(
    pos_a: Tuple[float, float, float],
    pos_b: Tuple[float, float, float],
    obstacles: List[ObstacleBBox],
) -> dict:
    """
    Extended LoS check returning detailed intersection info.

    Returns dict with:
        is_clear: bool
        penetration_m: float
        blocking_obstacles: List[str]  (names of blocking obstacles)
        distance_m: float  (total distance between A and B)
    """
    if not obstacles:
        dx = pos_b[0] - pos_a[0]
        dy = pos_b[1] - pos_a[1]
        dz = pos_b[2] - pos_a[2]
        return {
            "is_clear": True,
            "penetration_m": 0.0,
            "blocking_obstacles": [],
            "distance_m": math.sqrt(dx * dx + dy * dy + dz * dz),
        }

    dx = pos_b[0] - pos_a[0]
    dy = pos_b[1] - pos_a[1]
    dz = pos_b[2] - pos_a[2]
    ray_length = math.sqrt(dx * dx + dy * dy + dz * dz)

    if ray_length < 1e-6:
        return {
            "is_clear": True,
            "penetration_m": 0.0,
            "blocking_obstacles": [],
            "distance_m": 0.0,
        }

    direction = (dx / ray_length, dy / ray_length, dz / ray_length)

    total_penetration = 0.0
    blockers: List[str] = []

    for bbox in obstacles:
        result = _ray_aabb_intersect(pos_a, direction, ray_length, bbox)
        if result is not None:
            t_enter, t_exit = result
            penetration = t_exit - t_enter
            if penetration > 0.01:
                total_penetration += penetration
                blockers.append(bbox.name or "unnamed")

    return {
        "is_clear": len(blockers) == 0,
        "penetration_m": total_penetration,
        "blocking_obstacles": blockers,
        "distance_m": ray_length,
    }


def load_obstacles_from_sdf(sdf_path: str) -> List[ObstacleBBox]:
    """
    Parse Gazebo SDF world file and extract all static box model geometries
    as axis-aligned bounding boxes.

    Expects SDF models with <static>true</static> and <box><size>...</size></box>
    geometries, positioned via <pose>x y z rx ry rz</pose>.

    Args:
        sdf_path: Path to the .sdf world file.

    Returns:
        List of ObstacleBBox instances (excludes the ground_plane model).
    """
    obstacles: List[ObstacleBBox] = []

    try:
        tree = ET.parse(sdf_path)
        root = tree.getroot()
    except (ET.ParseError, FileNotFoundError, OSError) as e:
        logger.warning("[LoS] Could not parse SDF file '%s': %s", sdf_path, e)
        return obstacles

    # Find all <model> elements
    for model in root.iter("model"):
        model_name = model.get("name", "")

        # Skip ground plane
        if "ground" in model_name.lower():
            continue

        # Check if static
        static_elem = model.find("static")
        if static_elem is None or static_elem.text.strip().lower() != "true":
            continue

        # Get model pose (position of the center)
        pose_elem = model.find("pose")
        mx, my, mz = 0.0, 0.0, 0.0
        if pose_elem is not None and pose_elem.text:
            parts = pose_elem.text.strip().split()
            if len(parts) >= 3:
                mx, my, mz = float(parts[0]), float(parts[1]), float(parts[2])

        # Find box geometries in any link
        for link in model.iter("link"):
            # Link-level pose offset (usually 0,0,0 for our generated worlds)
            link_pose = link.find("pose")
            lx, ly, lz = 0.0, 0.0, 0.0
            if link_pose is not None and link_pose.text:
                lp = link_pose.text.strip().split()
                if len(lp) >= 3:
                    lx, ly, lz = float(lp[0]), float(lp[1]), float(lp[2])

            for collision in link.iter("collision"):
                box = collision.find(".//box/size")
                if box is not None and box.text:
                    dims = box.text.strip().split()
                    if len(dims) >= 3:
                        sx, sy, sz = float(dims[0]), float(dims[1]), float(dims[2])

                        # Center position = model pose + link pose
                        cx = mx + lx
                        cy = my + ly
                        cz = mz + lz

                        obstacles.append(ObstacleBBox(
                            x_min=cx - sx / 2.0,
                            x_max=cx + sx / 2.0,
                            y_min=cy - sy / 2.0,
                            y_max=cy + sy / 2.0,
                            z_min=cz - sz / 2.0,
                            z_max=cz + sz / 2.0,
                            name=model_name,
                        ))
                        break  # One box per model is sufficient
            break  # First link only

    logger.info("[LoS] Loaded %d obstacle bounding boxes from '%s'", len(obstacles), sdf_path)
    return obstacles
