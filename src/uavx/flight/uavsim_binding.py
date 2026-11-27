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
world ENU (origin = forest centre). ArduPilot's LOCAL_POSITION_NED origin is the same point ONLY with
AHRS_EKF_TYPE 10; with EKF3 it is the first GPS fix (see flight_backend.local_frame).
"""

from __future__ import annotations

import copy
import logging
import math
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple, Union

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
    _reject_shared_identity([chosen], vehicles)
    return chosen


def _reject_shared_identity(chosen: Sequence[UAVSimVehicle], everyone: Sequence[UAVSimVehicle]) -> None:
    """Phase 1.1: a vehicle that is only PARKED must not share a chosen vehicle's name, sysid or endpoint either: it
    would hear that vehicle's commands."""
    for c in chosen:
        for o in everyone:
            if o is not c:
                validate_fleet_identity([c, o])


MAX_FLEET_VEHICLES = 10  # Binding limit; flight planning and all safety gates still apply.


def world_origin_from_manifest(manifest: UAVSimManifest) -> Tuple[float, float]:
    """The world ENU origin the manifest STATES (the parser's 0,0 default is never used)."""
    raw = (((manifest.raw_manifest or {}).get("world") or {}).get("origin") or {})
    try:
        lat, lon = float(raw["latitude_deg"]), float(raw["longitude_deg"])
    except (KeyError, TypeError, ValueError):
        raise ValueError("local_frame manifest_origin: the manifest states no world origin")
    if not (math.isfinite(lat) and math.isfinite(lon)) or (lat, lon) == (0.0, 0.0):
        raise ValueError(f"local_frame manifest_origin: unusable world origin ({lat}, {lon})")
    return lat, lon


def spawn_frame_problems(manifest: UAVSimManifest, vehicle: UAVSimVehicle, limit_m: float = 1.0) -> List[str]:
    """The manifest's ENU pad and its geographic pad must be the same place."""
    if vehicle.spawn_geo is None:
        return [f"{vehicle.name}: no geographic spawn position to check the pad against"]
    lat0, lon0 = world_origin_from_manifest(manifest)
    lat, lon = vehicle.spawn_geo
    north = (lat - lat0) * 111318.84502145034
    east = (lon - lon0) * 111318.84502145034 * math.cos(math.radians((lat + lat0) / 2.0))
    d = math.hypot(east - vehicle.spawn_enu[0], north - vehicle.spawn_enu[1])
    return [] if d <= limit_m else [f"{vehicle.name}: manifest pad and geographic pad differ by {d:.1f} m"]


def parse_vehicle_selection(selection: Optional[Union[str, int, Sequence[Union[str, int]]]]
                            ) -> Optional[Union[int, List[str]]]:
    """'3' or 3 -> count 3; 'a,b' or ['a', 'b'] -> explicit selectors; None/'' -> None (single-UAV mode)."""
    if selection is None:
        return None
    if isinstance(selection, int):
        return selection
    if isinstance(selection, str):
        text = selection.strip()
        if not text:
            return None
        if text.isdigit() and "," not in text:
            return int(text)
        return [part.strip() for part in text.split(",") if part.strip()]
    return [str(part).strip() for part in selection]


def select_uavsim_vehicles(manifest: UAVSimManifest,
                           selection: Union[int, str, Sequence[Union[str, int]]],
                           max_vehicles: int = MAX_FLEET_VEHICLES) -> List[UAVSimVehicle]:
    """
    Pick SEVERAL vehicles for a multi-UAV mission.
      * int N (or "N")      -> the N lowest manifest indices
      * names / sysids list -> exactly those, in the given order
    Rejects more than `max_vehicles`, unknown or repeated selectors, and any duplicate name, sysid or MAVLink
    endpoint among the chosen vehicles: two vehicles sharing an id or a port would receive each other's commands.
    """
    parsed = parse_vehicle_selection(selection)
    vehicles = sorted(manifest.vehicles, key=lambda v: v.index)
    if not vehicles:
        raise ValueError("UAVSim manifest contains no vehicles")
    if parsed is None:
        raise ValueError("No vehicle selection given for a multi-UAV binding")
    if isinstance(parsed, int):
        if parsed < 1:
            raise ValueError(f"Vehicle count must be at least 1, got {parsed}")
        if parsed > max_vehicles:
            raise ValueError(f"{parsed} vehicles requested; this phase allows at most {max_vehicles}")
        if parsed > len(vehicles):
            raise ValueError(f"{parsed} vehicles requested but the manifest lists only {len(vehicles)}")
        chosen = vehicles[:parsed]
    else:
        if len(parsed) > max_vehicles:
            raise ValueError(f"{len(parsed)} vehicles requested; this phase allows at most {max_vehicles}")
        if len(set(parsed)) != len(parsed):
            raise ValueError(f"Vehicle selection repeats an entry: {parsed}")
        chosen = [select_uavsim_vehicle(manifest, sel) for sel in parsed]
    for v in chosen:
        validate_uavsim_vehicle(v)
    validate_fleet_identity(chosen)
    _reject_shared_identity(chosen, vehicles)
    return chosen


def validate_fleet_identity(vehicles: Sequence[UAVSimVehicle]) -> None:
    """Every vehicle must have its own name, sysid and MAVLink endpoint port."""
    for label, key in (("name", lambda v: v.name), ("sysid", lambda v: int(v.sysid)),
                       ("MAVLink endpoint", lambda v: _endpoint_port(v.mavlink_endpoint) or v.mavlink_endpoint)):
        seen: Dict[Any, str] = {}
        for v in vehicles:
            k = key(v)
            if k in seen:
                raise ValueError(f"Duplicate {label} {k!r}: vehicles {seen[k]!r} and {v.name!r}")
            seen[k] = v.name


def validate_uavsim_vehicle(vehicle: UAVSimVehicle) -> None:
    """Reject manifest entries that would be unsafe to command."""
    issues = getattr(vehicle, "identity_issues", None)
    if issues:
        raise ValueError(f"Vehicle {vehicle.name!r} has an unusable identity: {'; '.join(issues)}")
    if not vehicle.mavlink_endpoint:
        raise ValueError(f"Vehicle {vehicle.name!r} has no MAVLink endpoint in the manifest")
    if not (1 <= int(vehicle.sysid) <= 255):
        raise ValueError(f"Vehicle {vehicle.name!r} has invalid sysid {vehicle.sysid}")
    if not 1 <= _endpoint_port(vehicle.mavlink_endpoint) <= 65535:
        raise ValueError(f"Vehicle {vehicle.name!r} has no usable port in its endpoint {vehicle.mavlink_endpoint!r}")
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
    vehicle: Union[UAVSimVehicle, Sequence[UAVSimVehicle]],
    initial_role: str = "surveyor",
) -> MissionConfig:
    """
    Return a deep copy of `config` bound to one manifest vehicle:
      * fleet  -> exactly the given vehicle(s) (id = manifest name, sysid, endpoint, home = spawn ENU)
      * gcs    -> manifest gcs.pose_enu (if present), lat/lon in the orchestrator frame
      * geofence x/y -> manifest ROI extent expanded to include GCS + spawn (+ margin)
    Manifest-relative test POIs are bound here; other POIs are left untouched.
    Use validate_pois_in_geofence() to check them.
    """
    cfg = copy.deepcopy(config)
    vehicles = [vehicle] if isinstance(vehicle, UAVSimVehicle) else list(vehicle)
    if not vehicles:
        raise ValueError("No vehicles to bind")
    if len(vehicles) > 1:
        validate_fleet_identity(vehicles)

    cfg.fleet = [
        UAVConfig(
            id=v.name,
            mavlink_sysid=int(v.sysid),
            mavlink_udp_port=_endpoint_port(v.mavlink_endpoint),
            mavlink_address=v.mavlink_endpoint,
            grpc_port=0,  # unused by the ArduPilot backend
            initial_role=initial_role,
            home_position=HomePosition(x=float(v.spawn_enu[0]), y=float(v.spawn_enu[1]), z=float(v.spawn_enu[2])),
        )
        for v in vehicles
    ]
    sx, sy, sz = (float(c) for c in vehicles[0].spawn_enu[:3])

    gcs_xy = _gcs_enu(manifest)
    if gcs_xy is not None:
        gx, gy = gcs_xy
        cfg.gcs.local_x_m, cfg.gcs.local_y_m = gx, gy
        cfg.gcs.latitude_deg, cfg.gcs.longitude_deg = local_xy_to_gps(gx, gy)
        cfg.gcs.altitude_m = GCS_ORIGIN_ALT + cfg.gcs.local_z_m
        cfg.mesh.gcs_pos = (gx, gy, cfg.mesh.gcs_pos[2])
    else:
        logger.warning("Manifest has no gcs.pose_enu; keeping configured GCS position")

    xs: List[float] = [float(v.spawn_enu[0]) for v in vehicles]
    ys: List[float] = [float(v.spawn_enu[1]) for v in vehicles]
    if gcs_xy is not None:
        xs.append(gcs_xy[0])
        ys.append(gcs_xy[1])
    extent = (manifest.roi or {}).get("mission_extent_enu")
    if isinstance(extent, (list, tuple)) and len(extent) == 4:
        xs += [float(extent[0]), float(extent[1])]
        ys += [float(extent[2]), float(extent[3])]
    else:
        logger.warning("Manifest has no roi.mission_extent_enu; geofence covers only GCS and spawn")

    for poi in cfg.points_of_interest:
        if poi.manifest_west_edge_midpoint:
            if (gcs_xy is None or not isinstance(extent, (list, tuple)) or len(extent) != 4
                    or not all(math.isfinite(float(x)) for x in (*gcs_xy, *extent))
                    or float(extent[0]) >= float(extent[1]) or float(extent[2]) >= float(extent[3])):
                raise ValueError("manifest-relative POI requires finite gcs.pose_enu and roi.mission_extent_enu")
            poi.local_x_m = (gcs_xy[0] + float(extent[0])) / 2.0
            poi.local_y_m = gcs_xy[1]
            poi.latitude_deg, poi.longitude_deg = local_xy_to_gps(poi.local_x_m, poi.local_y_m)
            poi.manifest_position_bound = True

    gf = cfg.safety.geofence
    gf.min_x_m, gf.max_x_m = min(xs) - GEOFENCE_MARGIN_M, max(xs) + GEOFENCE_MARGIN_M
    gf.min_y_m, gf.max_y_m = min(ys) - GEOFENCE_MARGIN_M, max(ys) + GEOFENCE_MARGIN_M
    gf.min_lat, gf.min_lon = local_xy_to_gps(gf.min_x_m, gf.min_y_m)
    gf.max_lat, gf.max_lon = local_xy_to_gps(gf.max_x_m, gf.max_y_m)
    gf.max_alt_m = min(gf.max_alt_m, cfg.flight_backend.max_altitude_m)

    logger.info(
        "UAVSim binding: %d vehicle(s) %s first spawn_enu=(%.1f, %.1f, %.2f) gcs=%s "
        "geofence x[%.0f, %.0f] y[%.0f, %.0f]",
        len(vehicles), [(v.name, int(v.sysid), v.mavlink_endpoint) for v in vehicles], sx, sy, sz, gcs_xy,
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
