"""Offline frame-observation coverage. Inputs are camera and autopilot data only.

This module does not read files or issue flight commands. Coordinates are ENU and
pose timestamps must use the same clock as image timestamps.
"""
import math
from collections import Counter

import numpy as np

from uavx.perception.camera_pipeline import validate_frame, FrameRejected, camera_off_nadir_deg, project_pixel_to_ground


def sweep_coverage_extent(area, geofence):
    """Frame-coverage grid = the area the sweep flies, clipped only by the campaign fence.

    Do not also intersect the official manifest ROI. An explicit hop-reachable
    search_sweep.extent (P1.7) can sit entirely west of the 1 km west edge; that
    extra intersection is an empty interval and FrameCoverage would refuse to start.
    """
    xmin, xmax, ymin, ymax = (float(v) for v in area)
    return (max(xmin, float(geofence.min_x_m)), min(xmax, float(geofence.max_x_m)),
            max(ymin, float(geofence.min_y_m)), min(ymax, float(geofence.max_y_m)))


class FrameCoverage:
    def __init__(self, extent, cell_m, topics, hfov_rad, max_pose_age_s, max_tilt_deg, min_altitude_m, max_altitude_m, min_revisit_interval_s=0):
        self.extent = tuple(map(float, extent))
        self.cell_m = float(cell_m)
        self.topics = dict(topics)
        self.hfov = float(hfov_rad)
        self.max_age = float(max_pose_age_s)
        self.max_tilt = float(max_tilt_deg)
        self.min_alt = float(min_altitude_m)
        self.max_alt = float(max_altitude_m)
        self.min_revisit_interval = float(min_revisit_interval_s)
        self.revisits = Counter()
        x0, x1, y0, y1 = self.extent
        if (not all(map(math.isfinite, (*self.extent, self.cell_m, self.hfov, self.max_age, self.max_tilt, self.min_alt, self.max_alt, self.min_revisit_interval)))
                or x0 >= x1 or y0 >= y1 or self.cell_m <= 0 or not 0 < self.hfov < math.pi
                or self.max_age < 0 or self.min_revisit_interval < 0 or not 0 <= self.max_tilt < 90 or not 0 <= self.min_alt < self.max_alt
                or not self.topics or any(not k or not v for k, v in self.topics.items()) or len(set(self.topics.values())) != len(self.topics)):
            raise ValueError('invalid frame coverage configuration')
        self.nx = math.ceil((x1-x0)/self.cell_m)
        self.ny = math.ceil((y1-y0)/self.cell_m)
        self.last = {}
        self.count = Counter()
        self.rejected = Counter()
        self.accepted = 0
        self._last_frame = {}

    def observe(self, frame, pose, pose_age_s=None):
        def reject(reason):
            self.rejected[reason] += 1
            return False
        if self.topics.get(frame.uav_id) != frame.topic:
            return reject('camera_identity')
        try:
            validate_frame(frame)
        except (FrameRejected, ValueError):
            return reject('invalid_image')
        if not math.isfinite(frame.stamp_s) or frame.stamp_s <= self._last_frame.get(frame.uav_id, -math.inf):
            return reject('timestamp_order')
        if pose is None:
            return reject('pose_sync')
        values = (pose.autopilot_s, pose.x, pose.y, pose.z, pose.yaw_deg)
        if not all(math.isfinite(v) for v in values) or (abs(frame.stamp_s-pose.autopilot_s) if pose_age_s is None else pose_age_s) > self.max_age:
            return reject('pose_sync')
        x0, x1, y0, y1 = self.extent
        if not (x0 <= pose.x <= x1 and y0 <= pose.y <= y1):
            return reject('geofence')
        if not self.min_alt <= pose.z <= self.max_alt or pose.z <= 0:
            return reject('altitude')
        q = pose.gimbal_q
        if q is None or len(q) != 4 or not all(math.isfinite(v) for v in q) or abs(sum(v*v for v in q)-1) > 0.01:
            return reject('attitude')
        if camera_off_nadir_deg(q) > self.max_tilt:
            return reject('attitude')
        try:
            polygon = [project_pixel_to_ground(u, v, frame.width, frame.height, pose, self.hfov)
                       for u, v in ((0, 0), (frame.width, 0), (frame.width, frame.height), (0, frame.height))]
        except ValueError:
            return reject('footprint')
        # Count cell centres inside the convex footprint and the configured geofence.
        imin = min(self.nx, max(0, math.floor((min(p[0] for p in polygon) - x0) / self.cell_m)))
        imax = max(0, min(self.nx, math.ceil((max(p[0] for p in polygon) - x0) / self.cell_m)))
        jmin = min(self.ny, max(0, math.floor((min(p[1] for p in polygon) - y0) / self.cell_m)))
        jmax = max(0, min(self.ny, math.ceil((max(p[1] for p in polygon) - y0) / self.cell_m)))
        # Allocate only the footprint's bounding box, never the whole coverage grid.
        x = x0 + (np.arange(imin, imax)[:, None] + .5) * self.cell_m
        y = y0 + (np.arange(jmin, jmax)[None, :] + .5) * self.cell_m
        positive = np.ones((imax - imin, jmax - jmin), dtype=bool)
        negative = positive.copy()
        for k in range(4):
            a, b = polygon[k], polygon[(k + 1) % 4]
            cross = (b[0] - a[0]) * (y - a[1]) - (b[1] - a[1]) * (x - a[0])
            positive &= cross >= -1e-9
            negative &= cross <= 1e-9
        rows, cols = np.nonzero((positive | negative) & (x <= x1) & (y <= y1))
        for row, col in zip(rows.tolist(), cols.tolist()):
            key = (imin + row, jmin + col)
            if key in self.last and frame.stamp_s - self.last[key] >= self.min_revisit_interval:
                self.revisits[key] += 1
                self.last[key] = frame.stamp_s
            elif key not in self.last:
                self.last[key] = frame.stamp_s
            self.count[key] += 1
        self._last_frame[frame.uav_id] = frame.stamp_s
        self.accepted += 1
        return True

    def stats(self):
        total = sum(1 for i in range(self.nx) for j in range(self.ny)
                    if self.extent[0] + (i+.5)*self.cell_m <= self.extent[1]
                    and self.extent[2] + (j+.5)*self.cell_m <= self.extent[3])
        return {'cells_total': total, 'cells_observed': len(self.last),
                'fraction_observed': len(self.last)/total if total else 0.0,
                'cells_revisited': len(self.revisits), 'revisit_count': sum(self.revisits.values()),
                'accepted_frames': self.accepted, 'rejected_frames': dict(self.rejected)}

    def uncovered_cells(self):
        """Return centres of geofenced cells with no accepted image observation."""
        x0, x1, y0, y1 = self.extent
        return [(x0 + (i + .5)*self.cell_m, y0 + (j + .5)*self.cell_m)
                for i in range(self.nx) for j in range(self.ny)
                if x0 + (i + .5)*self.cell_m <= x1
                and y0 + (j + .5)*self.cell_m <= y1
                and (i, j) not in self.last]


def plan_lanes(extent, fleet, altitude_m, hfov_rad, aspect, overlap, min_separation_m):
    """Plan disjoint parallel search lanes; transit and live separation need separate gates.

    Each vehicle receives a contiguous strip. Adjacent strips have a separation
    buffer; callers must validate the resulting coverage gaps and all transits.
    """
    x0, x1, y0, y1 = map(float, extent)
    vals = (x0, x1, y0, y1, altitude_m, hfov_rad, aspect, overlap, min_separation_m)
    if (not all(math.isfinite(v) for v in vals) or x0 >= x1 or y0 >= y1 or not fleet
            or len(set(fleet)) != len(fleet) or altitude_m <= 0 or not 0 < hfov_rad < math.pi
            or aspect <= 0 or not 0 <= overlap < 1 or min_separation_m <= 0):
        raise ValueError('invalid lane parameters')
    spacing = 2 * altitude_m * math.tan(hfov_rad / 2) * min(1, aspect) * (1-overlap)
    width = (x1-x0) / len(fleet)
    # Each strip's lane centres stay half a safety distance from shared borders.
    if len(fleet) > 1 and width < min_separation_m:
        raise ValueError('area too narrow for separated strips')
    result = {}
    for k, name in enumerate(fleet):
        lo = x0 + k*width + (min_separation_m/2 if k else 0)
        hi = x0 + (k+1)*width - (min_separation_m/2 if k < len(fleet)-1 else 0)
        if hi < lo:
            raise ValueError('no room for search lanes')
        n = max(1, math.ceil((hi-lo)/spacing))
        step = (hi-lo)/n
        result[name] = [((lo+(i+.5)*step, y0), (lo+(i+.5)*step, y1)) for i in range(n)]
    return result
