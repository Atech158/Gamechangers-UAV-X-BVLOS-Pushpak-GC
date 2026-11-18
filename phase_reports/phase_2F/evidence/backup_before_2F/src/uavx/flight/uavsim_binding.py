"""
UAVSim manifest -> mission configuration binding (Phase 2B, single UAV).

Uses the existing UAVSimEnvironmentAdapter to select one vehicle from the official
manifest and rewrites the parts of a MissionConfig that describe *where things are*:
fleet identity / sysid / endpoint / spawn, GCS position and the arena geofence.

Nothing about vehicles is hardcoded: identity, sysid, MAVLink endpoint, spawn ENU and
camera topic all come from the manifest. Only public manifest fields are read
(vehicles, gcs, roi); hidden rescue-site locations are not in the manifest and are
never used.

Frame convention: the orchestrator works in a fixed "virtual" WGS84 frame anchored at
uavx.coordinates.GCS_ORIGIN_*. Local ENU in that frame is made identical to UAVSim's
world ENU (origin = forest centre, which is also ArduPilot's LOCAL_POSITION_NED origin).
"""

from __future__ import annotations

import copy
import logging
import math
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple, Union

from uavx.config import HomePosition, MissionConfig, UAVConfig
from uavx.coordinates import GCS_ORIGIN_ALT, local_xy_to_gps
from uavx.flight.uavsim_adapter import UAVSimEnvironmentAdapter, UAVSimManifest, UAVSimVehicle

logger = logging.getLogger(__name__)

GEOFENCE_MARGIN_M = 20.0


def load_uavsim_manifest(source: Union[str, Path, Dict[str, Any], UAVSimManifest]) -> UAVSimManifest:
    """Load a manifest from a path or dict (or pass through an already-parsed one)."""
    if isinstance(source, UAVSimManifest):
        return source
    return UAVSimEnvironmentAdapter().load_manifest(source)


def select_uavsim_vehicle(manifest: UAVSimManifest, selector: Optional[Union[str, int]] = None) -> UAVSimVehicle:
    """
    Pick ONE vehicle. selector = manifest name, or sysid (int or digit string).
    None -> the vehicle with the lowest manifest index (logged when several exist).
    """
    vehicles = list(manifest.vehicles)
    if not vehicles:
        raise ValueError("UAVSim manifest contains no vehicles")

    if selector is None or str(selector).strip() == "":
        chosen = min(vehicles, key=lambda v: v.index)
        if len(vehicles) > 1:
            logger.warning(
                "Manifest lists %d vehicles; single-UAV mode selected lowest index '%s' (sysid %d). "
                "Pass an explicit vehicle name or sysid to choose another.",
                len(vehicles), chosen.name, chosen.sysid,
            )
    else:
        sel = str(selector).strip()
        by_name = [v for v in vehicles if v.name == sel]
        by_sysid = [v for v in vehicles if sel.isdigit() and v.sysid == int(sel)]
        matches = by_name or by_sysid
        if not matches:
            names = ", ".join(f"{v.name}(sysid {v.sysid})" for v in vehicles)
            raise ValueError(f"UAVSim vehicle {sel!r} not found in manifest; available: {names}")
        if len(matches) > 1:
            raise ValueError(f"UAVSim vehicle selector {sel!r} is ambiguous ({len(matches)} matches)")
        chosen = matches[0]

    validate_uavsim_vehicle(chosen)
    return chosen


def validate_uavsim_vehicle(vehicle: UAVSimVehicle) -> None:
    """Reject manifest entries that would be unsafe to command."""
    if not vehicle.mavlink_endpoint:
        raise ValueError(f"Vehicle {vehicle.name!r} has no MAVLink endpoint in the manifest")
    if not (1 <= int(vehicle.sysid) <= 255):
        raise ValueError(f"Vehicle {vehicle.name!r} has invalid sysid {vehicle.sysid}")
    if not all(math.isfinite(c) for c in vehicle.spawn_enu):
        raise ValueError(f"Vehicle {vehicle.name!r} has a non-finite spawn position {vehicle.spawn_enu}")
    if vehicle.backend not in ("ardupilot", "unknown"):
        logger.warning("Vehicle %s declares backend %r, not 'ardupilot'", vehicle.name, vehicle.backend)


def _endpoint_port(endpoint: str) -> int:
    try:
        return int(endpoint.rsplit(":", 1)[-1])
    except ValueError:
        return 0


def _gcs_enu(manifest: UAVSimManifest) -> Optional[Tuple[float, float]]:
    pose = (manifest.gcs or {}).get("pose_enu")
    if isinstance(pose, (list, tuple)) and len(pose) >= 2:
        return float(pose[0]), float(pose[1])
    return None


def apply_uavsim_manifest_to_config(
    config: MissionConfig,
    manifest: UAVSimManifest,
    vehicle: UAVSimVehicle,
    initial_role: str = "surveyor",
) -> MissionConfig:
    """
    Return a deep copy of `config` bound to one manifest vehicle:
      * fleet  -> exactly [vehicle] (id = manifest name, sysid, endpoint, home = spawn ENU)
      * gcs    -> manifest gcs.pose_enu (if present), lat/lon in the orchestrator frame
      * geofence x/y -> manifest ROI extent expanded to include GCS + spawn (+ margin)
    POIs are left untouched; use validate_pois_in_geofence() to check them.
    """
    cfg = copy.deepcopy(config)
    sx, sy, sz = (float(c) for c in vehicle.spawn_enu[:3])

    cfg.fleet = [
        UAVConfig(
            id=vehicle.name,
            mavlink_sysid=int(vehicle.sysid),
            mavlink_udp_port=_endpoint_port(vehicle.mavlink_endpoint),
            mavlink_address=vehicle.mavlink_endpoint,
            grpc_port=0,  # unused by the ArduPilot backend
            initial_role=initial_role,
            home_position=HomePosition(x=sx, y=sy, z=sz),
        )
    ]

    gcs_xy = _gcs_enu(manifest)
    if gcs_xy is not None:
        gx, gy = gcs_xy
        cfg.gcs.local_x_m, cfg.gcs.local_y_m = gx, gy
        cfg.gcs.latitude_deg, cfg.gcs.longitude_deg = local_xy_to_gps(gx, gy)
        cfg.gcs.altitude_m = GCS_ORIGIN_ALT + cfg.gcs.local_z_m
        cfg.mesh.gcs_pos = (gx, gy, cfg.mesh.gcs_pos[2])
    else:
        logger.warning("Manifest has no gcs.pose_enu; keeping configured GCS position")

    xs: List[float] = [sx]
    ys: List[float] = [sy]
    if gcs_xy is not None:
        xs.append(gcs_xy[0])
        ys.append(gcs_xy[1])
    extent = (manifest.roi or {}).get("mission_extent_enu")
    if isinstance(extent, (list, tuple)) and len(extent) == 4:
        xs += [float(extent[0]), float(extent[1])]
        ys += [float(extent[2]), float(extent[3])]
    else:
        logger.warning("Manifest has no roi.mission_extent_enu; geofence covers only GCS and spawn")

    gf = cfg.safety.geofence
    gf.min_x_m, gf.max_x_m = min(xs) - GEOFENCE_MARGIN_M, max(xs) + GEOFENCE_MARGIN_M
    gf.min_y_m, gf.max_y_m = min(ys) - GEOFENCE_MARGIN_M, max(ys) + GEOFENCE_MARGIN_M
    gf.min_lat, gf.min_lon = local_xy_to_gps(gf.min_x_m, gf.min_y_m)
    gf.max_lat, gf.max_lon = local_xy_to_gps(gf.max_x_m, gf.max_y_m)
    gf.max_alt_m = min(gf.max_alt_m, cfg.flight_backend.max_altitude_m)

    logger.info(
        "UAVSim binding: vehicle=%s sysid=%d endpoint=%s spawn_enu=(%.1f, %.1f, %.2f) gcs=%s "
        "geofence x[%.0f, %.0f] y[%.0f, %.0f]",
        vehicle.name, vehicle.sysid, vehicle.mavlink_endpoint, sx, sy, sz, gcs_xy,
        gf.min_x_m, gf.max_x_m, gf.min_y_m, gf.max_y_m,
    )
    return cfg


def validate_pois_in_geofence(config: MissionConfig) -> List[str]:
    """Return human-readable warnings for POIs outside the configured x/y geofence."""
    gf = config.safety.geofence
    warnings = []
    for p in config.points_of_interest:
        if not (gf.min_x_m <= p.local_x_m <= gf.max_x_m and gf.min_y_m <= p.local_y_m <= gf.max_y_m):
            warnings.append(
                f"POI {p.id} at ({p.local_x_m:.1f}, {p.local_y_m:.1f}) is outside geofence "
                f"x[{gf.min_x_m:.0f}, {gf.max_x_m:.0f}] y[{gf.min_y_m:.0f}, {gf.max_y_m:.0f}]"
            )
    return warnings
