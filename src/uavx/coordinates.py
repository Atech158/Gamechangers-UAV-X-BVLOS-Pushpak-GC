"""
Unified Coordinate Transformations & 3D Euclidean Geodesy for UAV-X Swarm.
Bridges WGS84 Geodetic GPS coordinates (lat, lon, alt) with Gazebo Local Cartesian ENU frame (X=East, Y=North, Z=Up).
Origin: GCS Base Station (lat0=47.397742, lon0=8.545594, alt0=488.0)
"""

from __future__ import annotations
import math
from typing import Tuple

GCS_ORIGIN_LAT = 47.397742
GCS_ORIGIN_LON = 8.545594
GCS_ORIGIN_ALT = 488.0

# Exact WGS84 ellipsoidal arc-lengths at lat0 = 47.397742 deg
_LAT_RAD = math.radians(GCS_ORIGIN_LAT)
METERS_PER_DEG_LAT = 111132.954 - 559.822 * math.cos(2 * _LAT_RAD) + 1.175 * math.cos(4 * _LAT_RAD)
METERS_PER_DEG_LON = 111412.84 * math.cos(_LAT_RAD) - 93.5 * math.cos(3 * _LAT_RAD)


def gps_to_local_xy(lat: float, lon: float, lat0: float = GCS_ORIGIN_LAT, lon0: float = GCS_ORIGIN_LON) -> Tuple[float, float]:
    """
    Convert GPS (lat, lon) to local Cartesian (X=East, Y=North) in meters relative to GCS origin.
    Matches Gazebo Sim spherical_coordinates ENU projection exactly.
    """
    x = (lon - lon0) * METERS_PER_DEG_LON
    y = (lat - lat0) * METERS_PER_DEG_LAT
    return x, y


def local_xy_to_gps(x: float, y: float, lat0: float = GCS_ORIGIN_LAT, lon0: float = GCS_ORIGIN_LON) -> Tuple[float, float]:
    """
    Convert local Cartesian (X=East, Y=North) in meters to GPS (lat, lon).
    Inverse of gps_to_local_xy.
    """
    lat = lat0 + y / METERS_PER_DEG_LAT
    lon = lon0 + x / METERS_PER_DEG_LON
    return lat, lon


def calc_distance_3d(x1: float, y1: float, z1: float, x2: float, y2: float, z2: float) -> Tuple[float, float, float]:
    """
    Calculate Euclidean separation in local Cartesian space.
    Returns: (dist_xy, dist_z, dist_3d) in meters.
    """
    dist_xy = math.sqrt((x1 - x2) ** 2 + (y1 - y2) ** 2)
    dist_z = abs(z1 - z2)
    dist_3d = math.sqrt(dist_xy ** 2 + dist_z ** 2)
    return dist_xy, dist_z, dist_3d
