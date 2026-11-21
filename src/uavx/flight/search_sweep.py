"""
Phase 2G-1: autonomous ROI search profile for the hardened fleet path (single UAV first, fleet-ready).

Pure geometry and configuration; no simulator, MAVLink or asyncio here, so it is unit-testable and simulator-independent.
The orchestrator (`SwarmOrchestrator._run_search_sweep`) flies the plan through the existing command gate, in-flight
safety tick, wall deadline and staggered recovery, exactly like the 2F short hop.

Plan:
  * Search area = `extent` from the profile, else the manifest's public `roi.mission_extent_enu` (xmin, xmax, ymin, ymax).
    Hidden rescue-site positions are never an input.
  * With N vehicles the area is split into N equal east-west strips (fleet order = sorted by pad x, then sysid), one per
    vehicle. Each vehicle sweeps only its own strip at its own altitude layer, so vertical layer separation (validated by
    AltitudePlan) still holds when transits cross another strip.
  * Lanes run north-south. Lane spacing comes from the camera ground footprint at the vehicle's layer altitude:
    the SHORTER footprint side (orientation-independent, because the nadir camera's image axes relative to the heading
    are not assumed) times (1 - overlap). Camera model: UAVSim gimbal camera, 640 x 480, 2.0 rad horizontal FOV
    (perception/camera_pipeline.py, manual section 5.2).
  * The sweep starts at the strip's corner nearest to the vehicle's pad and alternates direction (boustrophedon).
  * Every waypoint must lie inside the geofence (x/y) with `geofence_margin_m`, otherwise the plan is rejected before
    any movement.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Dict, List, Mapping, Optional, Sequence, Tuple

XY = Tuple[float, float]
CAMERA_HFOV_RAD = 2.0
CAMERA_ASPECT = 480.0 / 640.0          # height / width


def footprint_m(altitude_m: float, hfov_rad: float = CAMERA_HFOV_RAD, aspect: float = CAMERA_ASPECT) -> Tuple[float, float]:
    """Ground footprint (width, height) in metres of a nadir pinhole camera at `altitude_m` above flat ground."""
    if altitude_m <= 0:
        raise ValueError("altitude must be positive")
    half_w = math.tan(hfov_rad / 2.0)
    return 2.0 * altitude_m * half_w, 2.0 * altitude_m * half_w * aspect


@dataclass
class SearchSweep:
    """Configuration of the sweep profile. Times are SIMULATED seconds unless the name says wall."""
    overlap: float = 0.2                    # fraction of the footprint shared by neighbouring lanes
    cruise_mps: float = 5.0                 # planning speed only (the autopilot speed limit is set at takeoff)
    max_search_sim_s: float = 900.0         # sweep budget; recovery follows when it is used up
    hold_sim_s: float = 5.0                 # settle at the layer before the first transit
    arrive_tolerance_m: float = 3.0
    min_leg_timeout_wall_s: float = 60.0
    leg_timeout_rtf_floor: float = 0.25     # a leg may take dist / (cruise * this) wall seconds before LEG_TIMEOUT
    wait_timeout_wall_s: float = 300.0
    geofence_margin_m: float = 10.0
    max_lanes: float = 40.0
    extent: Optional[Tuple[float, float, float, float]] = None   # xmin, xmax, ymin, ymax; None -> manifest ROI
    # Shared with ShortHop (same meaning, used by the same orchestrator machinery):
    deadline_wall_s: float = 2400.0
    safety_tick_wall_s: float = 0.5
    recovery_confirm_wall_s: float = 120.0

    @classmethod
    def from_dict(cls, raw: Optional[Mapping[str, Any]]) -> "SearchSweep":
        s = cls()
        for key, value in (raw or {}).items():
            if not hasattr(s, key):
                raise ValueError(f"Unknown search_sweep setting {key!r}")
            if key == "extent":
                if value is not None:
                    ext = tuple(float(v) for v in value)
                    if len(ext) != 4 or not (ext[0] < ext[1] and ext[2] < ext[3]):
                        raise ValueError(f"search_sweep extent must be [xmin, xmax, ymin, ymax], got {value!r}")
                    s.extent = ext
                continue
            setattr(s, key, float(value))
        if not 0.0 <= s.overlap < 0.9:
            raise ValueError("search_sweep overlap must be in [0, 0.9)")
        if min(s.cruise_mps, s.max_search_sim_s, s.arrive_tolerance_m, s.min_leg_timeout_wall_s,
               s.leg_timeout_rtf_floor, s.wait_timeout_wall_s, s.deadline_wall_s, s.safety_tick_wall_s, s.max_lanes) <= 0:
            raise ValueError("search_sweep speeds, budgets, tolerances, timeouts and max_lanes must be positive")
        if s.hold_sim_s < 0 or s.recovery_confirm_wall_s < 0 or s.geofence_margin_m < 0:
            raise ValueError("search_sweep hold, recovery confirmation and geofence margin must be non-negative")
        return s

    # ------------------------------------------------------------------ geometry
    def area(self, manifest_roi: Optional[Mapping[str, Any]]) -> Tuple[float, float, float, float]:
        if self.extent is not None:
            return self.extent
        ext = (manifest_roi or {}).get("mission_extent_enu")
        if not ext or len(ext) != 4:
            raise ValueError("no search area: set search_sweep.extent or provide manifest roi.mission_extent_enu")
        xmin, xmax, ymin, ymax = (float(v) for v in ext)
        if not (xmin < xmax and ymin < ymax):
            raise ValueError(f"manifest roi.mission_extent_enu is degenerate: {ext!r}")
        return xmin, xmax, ymin, ymax

    def lane_spacing_m(self, altitude_m: float) -> float:
        return min(footprint_m(altitude_m)) * (1.0 - self.overlap)

    @staticmethod
    def strips(area: Tuple[float, float, float, float], n: int) -> List[Tuple[float, float, float, float]]:
        xmin, xmax, ymin, ymax = area
        w = (xmax - xmin) / n
        return [(xmin + i * w, xmin + (i + 1) * w, ymin, ymax) for i in range(n)]

    def lanes(self, strip: Tuple[float, float, float, float], altitude_m: float, pad: XY) -> List[XY]:
        """Boustrophedon waypoints over one strip, starting at the corner nearest the pad."""
        xmin, xmax, ymin, ymax = strip
        spacing = self.lane_spacing_m(altitude_m)
        width = xmax - xmin
        n = max(1, math.ceil(width / spacing))
        if n > self.max_lanes:
            raise ValueError(f"{n} lanes needed (spacing {spacing:.1f} m over {width:.1f} m) exceeds max_lanes "
                             f"{self.max_lanes:.0f}: raise the layer altitude or narrow the area")
        step = width / n                     # n lanes evenly spread; step <= spacing, so coverage is complete
        xs = [xmin + step * (k + 0.5) for k in range(n)]
        if abs(pad[0] - xmax) < abs(pad[0] - xmin):
            xs.reverse()                     # start on the side nearest the pad
        y_first, y_last = (ymin, ymax) if abs(pad[1] - ymin) <= abs(pad[1] - ymax) else (ymax, ymin)
        pts: List[XY] = []
        for k, x in enumerate(xs):
            a, b = (y_first, y_last) if k % 2 == 0 else (y_last, y_first)
            pts += [(x, a), (x, b)]
        return pts

    def plan(self, fleet: Sequence[Any], altitude_of: Mapping[str, float], manifest_roi: Optional[Mapping[str, Any]],
             geofence: Any) -> Tuple[Dict[str, Dict[str, Any]], List[str]]:
        """
        Per vehicle: strip, altitude, lane spacing, waypoints, path length and estimated sweep time.
        Returns (plans, problems). Any problem means the sweep must not start.
        """
        problems: List[str] = []
        plans: Dict[str, Dict[str, Any]] = {}
        if not fleet:
            return plans, ["no vehicle to search with"]
        try:
            area = self.area(manifest_roi)
        except ValueError as exc:
            return plans, [str(exc)]
        order = sorted(fleet, key=lambda v: (float(v.pad[0]), int(v.sysid)))
        for v, strip in zip(order, self.strips(area, len(order))):
            alt = float(altitude_of[v.name])
            try:
                wps = self.lanes(strip, alt, (float(v.pad[0]), float(v.pad[1])))
            except ValueError as exc:
                problems.append(f"{v.name}: {exc}")
                continue
            length = 0.0
            prev = (float(v.pad[0]), float(v.pad[1]))
            for p in wps:
                length += math.dist(prev, p)
                prev = p
            m = self.geofence_margin_m
            for (x, y) in wps:
                if not (geofence.min_x_m + m <= x <= geofence.max_x_m - m and geofence.min_y_m + m <= y <= geofence.max_y_m - m):
                    problems.append(f"{v.name}: waypoint ({x:.1f}, {y:.1f}) is outside the geofence less {m:.0f} m")
                    break
            plans[v.name] = {"strip": strip, "altitude_m": alt, "lane_spacing_m": round(self.lane_spacing_m(alt), 2),
                             "footprint_m": tuple(round(f, 2) for f in footprint_m(alt)), "waypoints": wps,
                             "path_m": round(length, 1), "est_sim_s": round(length / self.cruise_mps, 1)}
        return plans, problems

    def leg_timeout_wall_s(self, distance_m: float) -> float:
        return max(self.min_leg_timeout_wall_s, distance_m / (self.cruise_mps * self.leg_timeout_rtf_floor))

    @staticmethod
    def coverage_fraction(waypoints: Sequence[XY], reached: int) -> float:
        """Fraction of LANE length flown, counting a lane only when both of its ends were reached."""
        lanes = len(waypoints) // 2
        if lanes == 0:
            return 0.0
        return min(lanes, reached // 2) / lanes
