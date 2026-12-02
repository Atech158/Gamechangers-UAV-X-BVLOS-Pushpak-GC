"""
Camera observation pipeline (Phase 2E): one simulator image in, a validated CameraObservation out and, once a marker has
been confirmed, a TargetDetection with image evidence.

Fair play (UAVSim manual section 8). The inputs are only the drone's own camera image and its own autopilot telemetry.
Target positions are estimated from those. Nothing here reads world, pose or scene topics, ground truth, the site
schedule or the world file.

Camera model (manual section 5.2): 640x480, 2.0 rad horizontal field of view, square pixels. Vertical field of view
follows from the aspect ratio; a separately configured value would be inconsistent with the pinhole model.
"""

from __future__ import annotations

import hashlib
import logging
import math
from dataclasses import dataclass, field
from typing import Any, Callable, Dict, Iterable, List, Optional, Tuple

import cv2
import numpy as np

from uavx.reporting_contract import CameraObservation, ClockSource, SimStamp, TargetDetection

logger = logging.getLogger(__name__)

CAMERA_HFOV_RAD = 2.0             # manual section 5.2
SUPPORTED_ENCODINGS = {"rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4, "mono8": 1}
NADIR_TOLERANCE_DEG = 3.0         # beyond this a position estimate is unsteady: still produced, but marked and scored lower
MAX_STEADY_YAW_RATE_DEG_S = 10.0  # a fast turn makes the image and the telemetry disagree (live: 18 degrees, about 8 m at 20 m)
POSE_MAX_AGE_S = 1.0              # simulated seconds: an older pose cannot place a target
MIN_LOCATE_HEIGHT_M = 3.0         # below this, on the pad or in the climb, the ground geometry cannot place a target


class FrameRejected(ValueError):
    """The frame could not be used. Carries a short reason code for the rejection counters."""

    def __init__(self, reason: str, detail: str = ""):
        super().__init__(f"{reason}: {detail}" if detail else reason)
        self.reason = reason


@dataclass(frozen=True)
class RawCameraFrame:
    uav_id: str
    topic: str
    seq: int
    stamp_s: float                # image header stamp, in simulated seconds
    width: int
    height: int
    encoding: str
    step: int
    data: bytes
    frame_id: str = ""


def validate_frame(raw: RawCameraFrame) -> Tuple[int, int, int]:
    """Validate image metadata and buffer without converting pixels."""
    channels = SUPPORTED_ENCODINGS.get(raw.encoding)
    if channels is None:
        raise FrameRejected("UNSUPPORTED_ENCODING", raw.encoding)
    if raw.width <= 0 or raw.height <= 0:
        raise FrameRejected("BAD_DIMENSIONS", f"{raw.width}x{raw.height}")
    if not math.isfinite(raw.stamp_s) or raw.stamp_s <= 0.0:
        raise FrameRejected("BAD_STAMP", str(raw.stamp_s))
    row = raw.width * channels
    step = raw.step or row
    if step < row or len(raw.data) < step * raw.height:
        raise FrameRejected("TRUNCATED_BUFFER", f"{len(raw.data)} bytes for {raw.width}x{raw.height} step {step}")
    return channels, row, step


def decode_frame(raw: RawCameraFrame) -> np.ndarray:
    """Validate the buffer and return a BGR (or single-channel) image. Raises FrameRejected."""
    channels, row, step = validate_frame(raw)
    buffer = np.frombuffer(raw.data, dtype=np.uint8, count=step * raw.height).reshape(raw.height, step)
    image = buffer[:, :row].reshape(raw.height, raw.width, channels) if channels > 1 else buffer[:, :row]
    if raw.encoding == "rgb8":
        return cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
    if raw.encoding == "rgba8":
        return cv2.cvtColor(image, cv2.COLOR_RGBA2BGR)
    if raw.encoding == "bgra8":
        return cv2.cvtColor(image, cv2.COLOR_BGRA2BGR)
    return image


@dataclass(frozen=True)
class PoseSample:
    """Vehicle state from its own autopilot. ENU metres, yaw in compass degrees (0 north, clockwise)."""
    autopilot_s: float
    x: float
    y: float
    z: float                               # height above the ground
    yaw_deg: float
    gimbal_q: Optional[Tuple[float, float, float, float]] = None   # w,x,y,z, FRD. yaw relative to the vehicle


class PoseHistory:
    """Recent poses per vehicle, for placing a frame at the moment it was captured rather than when it arrived."""

    def __init__(self, maxlen: int = 400):
        self.maxlen = maxlen
        self._samples: Dict[str, List[PoseSample]] = {}

    def add(self, uav_id: str, sample: PoseSample) -> None:
        samples = self._samples.setdefault(uav_id, [])
        if samples and sample.autopilot_s <= samples[-1].autopilot_s:
            if sample.autopilot_s < samples[-1].autopilot_s - 1.0:
                samples.clear()     # autopilot restarted
            else:
                return
        samples.append(sample)
        if len(samples) > self.maxlen:
            del samples[: len(samples) - self.maxlen]

    def latest(self, uav_id: str) -> Optional[PoseSample]:
        samples = self._samples.get(uav_id)
        return samples[-1] if samples else None

    def at(self, uav_id: str, autopilot_s: float) -> Optional[Tuple[PoseSample, float]]:
        """The pose at a time, interpolated, and its distance in time from the nearest sample."""
        samples = self._samples.get(uav_id)
        if not samples:
            return None
        if autopilot_s <= samples[0].autopilot_s:
            return samples[0], samples[0].autopilot_s - autopilot_s
        if autopilot_s >= samples[-1].autopilot_s:
            return samples[-1], autopilot_s - samples[-1].autopilot_s
        lo, hi = 0, len(samples) - 1
        while hi - lo > 1:
            mid = (lo + hi) // 2
            if samples[mid].autopilot_s <= autopilot_s:
                lo = mid
            else:
                hi = mid
        a, b = samples[lo], samples[hi]
        t = (autopilot_s - a.autopilot_s) / (b.autopilot_s - a.autopilot_s)
        d_yaw = ((b.yaw_deg - a.yaw_deg + 180.0) % 360.0) - 180.0
        pose = PoseSample(autopilot_s, a.x + t * (b.x - a.x), a.y + t * (b.y - a.y), a.z + t * (b.z - a.z),
                          (a.yaw_deg + t * d_yaw) % 360.0, b.gimbal_q or a.gimbal_q)
        return pose, min(autopilot_s - a.autopilot_s, b.autopilot_s - autopilot_s)


def is_steady(history: PoseHistory, uav_id: str, pose: PoseSample, window_s: float = 0.5) -> bool:
    """Is this pose fit to place a target precisely? The camera must be at nadir and the vehicle not turning quickly."""
    off_nadir = camera_off_nadir_deg(pose.gimbal_q)
    if off_nadir is not None and off_nadir > NADIR_TOLERANCE_DEG:
        return False
    before = history.at(uav_id, pose.autopilot_s - window_s)
    after = history.at(uav_id, pose.autopilot_s + window_s)
    if before is None or after is None or after[0].autopilot_s <= before[0].autopilot_s:
        return True
    turn = abs(((after[0].yaw_deg - before[0].yaw_deg + 180.0) % 360.0) - 180.0)
    return turn / (after[0].autopilot_s - before[0].autopilot_s) <= MAX_STEADY_YAW_RATE_DEG_S


class SimClockTracker:
    """
    The simulation's world clock as seen by the stack: the latest image stamp from any drone, advanced between frames
    by that vehicle's autopilot clock. Image stamps share one clock across the fleet, autopilot clocks do not.

    Each vehicle's autopilot-to-world offset is the median of recent samples, where a sample is taken only if that
    autopilot clock has advanced since the last one. Telemetry can stop for many simulated seconds while frames keep
    arriving (seen live), and a sample from that gap would describe the gap and not the offset.
    """

    OFFSET_WINDOW = 101

    def __init__(self) -> None:
        self.latest_stamp_s: Optional[float] = None
        self._offsets: Dict[str, List[float]] = {}      # autopilot time minus image stamp
        self._sampled_autopilot: Dict[str, float] = {}
        self._autopilot: Dict[str, float] = {}
        self._now: Optional[float] = None

    def observe_frame(self, uav_id: str, stamp_s: float, autopilot_s: Optional[float]) -> None:
        self.latest_stamp_s = stamp_s if self.latest_stamp_s is None else max(self.latest_stamp_s, stamp_s)
        if autopilot_s is None or autopilot_s <= self._sampled_autopilot.get(uav_id, -math.inf):
            return
        self._sampled_autopilot[uav_id] = autopilot_s
        samples = self._offsets.setdefault(uav_id, [])
        samples.append(autopilot_s - stamp_s)
        if len(samples) > self.OFFSET_WINDOW:
            del samples[0]

    def observe_autopilot(self, uav_id: str, autopilot_s: Optional[float]) -> None:
        if autopilot_s is not None:
            self._autopilot[uav_id] = autopilot_s

    def offset_for(self, uav_id: str) -> Optional[float]:
        samples = self._offsets.get(uav_id)
        return float(np.median(samples)) if samples else None

    def autopilot_time_for(self, uav_id: str, stamp_s: float) -> Optional[float]:
        offset = self.offset_for(uav_id)
        return None if offset is None else stamp_s + offset

    def now(self) -> Optional[float]:
        """Current world simulation time, or None until a frame has arrived. Never runs backwards."""
        best = self.latest_stamp_s
        for uav_id, autopilot in self._autopilot.items():
            offset = self.offset_for(uav_id)
            if offset is not None:
                best = autopilot - offset if best is None else max(best, autopilot - offset)
        if best is not None:
            self._now = best if self._now is None else max(self._now, best)
        return self._now


def _quat_to_matrix(q: Tuple[float, float, float, float]) -> np.ndarray:
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


NADIR_Q = (math.sqrt(0.5), 0.0, -math.sqrt(0.5), 0.0)       # pitch -90 degrees, FRD


def mount_rpy_deg_to_gimbal_q(roll_deg: float, pitch_deg: float, yaw_deg: float) -> Tuple[float, float, float, float]:
    """Convert MAVLink MOUNT_ORIENTATION Euler angles (deg) to the gimbal quaternion FrameCoverage uses.

    Official UAVSim manual §5.2: DO_MOUNT_CONTROL pitch -90° is nadir. That attitude is NADIR_Q.
    """
    r, p, y = (math.radians(float(roll_deg)), math.radians(float(pitch_deg)), math.radians(float(yaw_deg)))
    cr, sr = math.cos(r / 2.0), math.sin(r / 2.0)
    cp, sp = math.cos(p / 2.0), math.sin(p / 2.0)
    cy, sy = math.cos(y / 2.0), math.sin(y / 2.0)
    return (cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy)


def camera_off_nadir_deg(gimbal_q: Optional[Tuple[float, float, float, float]]) -> Optional[float]:
    """Angle between the optical axis and straight down. None if the gimbal has not reported an attitude."""
    if gimbal_q is None or any(not math.isfinite(c) for c in gimbal_q):
        return None
    axis = _quat_to_matrix(gimbal_q)[:, 0]        # camera forward; roll and pitch are earth-referenced, down is +z
    return math.degrees(math.acos(max(-1.0, min(1.0, float(axis[2])))))


def project_pixel_to_ground(u: float, v: float, width: int, height: int, pose: PoseSample,
                            hfov_rad: float = CAMERA_HFOV_RAD, ground_z: float = 0.0,
                            vfov_rad: Optional[float] = None) -> Tuple[float, float]:
    """
    Ground position of a pixel in world ENU, by a pinhole ray from the camera. Image top is the camera's up axis, which
    is the vehicle's forward direction when pitched straight down. A known camera attitude is required.
    """
    fx = (width / 2.0) / math.tan(hfov_rad / 2.0)
    fy = fx if vfov_rad is None else (height / 2.0) / math.tan(vfov_rad / 2.0)
    yaw = math.radians(pose.yaw_deg)
    earth_from_vehicle_yaw = np.array([[math.cos(yaw), -math.sin(yaw), 0.0],
                                       [math.sin(yaw), math.cos(yaw), 0.0],
                                       [0.0, 0.0, 1.0]])
    q = pose.gimbal_q
    if q is None or len(q) != 4 or not all(math.isfinite(c) for c in q) or sum(c * c for c in q) < 1e-12:
        raise ValueError("camera attitude is missing or invalid")
    # NED from camera axes: x along the optical axis, y to image right, z to image bottom.
    rot = earth_from_vehicle_yaw @ _quat_to_matrix(q)
    ray = rot @ np.array([1.0, (u - width / 2.0) / fx, (v - height / 2.0) / fy])
    if ray[2] <= 1e-6:
        raise ValueError("pixel ray does not meet the ground")
    scale = max(pose.z - ground_z, 0.5) / float(ray[2])
    north, east = float(ray[0]) * scale, float(ray[1]) * scale
    return pose.x + east, pose.y + north


def marker_side_px(corners: np.ndarray) -> float:
    return float(np.mean([np.linalg.norm(corners[i] - corners[(i + 1) % 4]) for i in range(4)]))


def detection_confidence(side_px: float, sightings: int, off_nadir_deg: Optional[float], pose_age_s: float) -> float:
    """
    A heuristic in [0, 1], not a calibrated probability. It grows with the marker's size in the image (manual section 6:
    reliable near 25 px and above) and the number of sightings, and falls when the geometry behind the position
    estimate is doubtful. ArUco's checksum already makes a decoded id strong evidence.
    """
    size = min(1.0, max(0.0, (side_px - 8.0) / 22.0))
    repeat = 1.0 - 0.5 ** max(1, sightings)
    score = 0.35 + 0.35 * size + 0.3 * repeat
    if off_nadir_deg is not None and off_nadir_deg > NADIR_TOLERANCE_DEG:
        score *= 0.7
    if pose_age_s > 0.5:
        score *= 0.8
    return round(min(1.0, score), 3)


@dataclass
class _Sighting:
    uav_id: str
    first_stamp_s: float
    last_stamp_s: float
    count: int
    xs: List[float] = field(default_factory=list)
    ys: List[float] = field(default_factory=list)


@dataclass
class PipelineResult:
    observation: Optional[CameraObservation] = None
    detections: List[TargetDetection] = field(default_factory=list)
    frame_bgr: Optional[np.ndarray] = None
    rejected: Optional[str] = None
    markers_seen: List[int] = field(default_factory=list)
    footprint_pose: Optional[PoseSample] = None
    pose_age_s: Optional[float] = None


class CameraPipeline:
    """
    Frames to observations to detections. A marker becomes a detection after `confirm_frames` sightings on one vehicle
    within `confirm_window_s` simulated seconds, and the same marker id is never detected twice: later sightings refine
    the estimate through `on_sighting`. The reporting clock therefore starts at confirmation.
    """

    def __init__(self, detector: Any, poses: PoseHistory, clock: SimClockTracker,
                 hfov_rad: float = CAMERA_HFOV_RAD, confirm_frames: int = 2, confirm_window_s: float = 3.0,
                 on_sighting: Optional[Callable[[int, str, Tuple[float, float], float, bool], None]] = None,
                 known_reported_marker_ids: Iterable[int] = (), verify_max_alt_m: Optional[float] = None,
                 on_candidate: Optional[Callable[[int, str, Tuple[float, float], float], None]] = None,
                 confirmation_gate: Optional[Callable[[TargetDetection, CameraObservation, PoseSample], bool]] = None,
                 observation_gate: Optional[Callable[[str, PoseSample, Tuple[float, float]], bool]] = None,
                 min_marker_side_px: float = 0.0, pose_max_age_s: float = POSE_MAX_AGE_S):
        if verify_max_alt_m is not None and not (math.isfinite(verify_max_alt_m) and verify_max_alt_m > MIN_LOCATE_HEIGHT_M):
            raise ValueError(f"verification altitude is not usable: {verify_max_alt_m}")
        if not (math.isfinite(pose_max_age_s) and pose_max_age_s > 0.0):
            raise ValueError(f"pose_max_age_s is not usable: {pose_max_age_s}")
        self.pose_max_age_s = pose_max_age_s
        # None = every altitude confirms (unchanged). Otherwise a marker seen from higher is a candidate only: it neither
        # counts towards confirmation nor starts the reporting clock.
        self.verify_max_alt_m, self.on_candidate, self.high_altitude_sightings = verify_max_alt_m, on_candidate, 0
        self.confirmation_gate = confirmation_gate
        self.on_legal_candidate = None
        self.observation_gate = observation_gate
        self.min_marker_side_px = min_marker_side_px
        self.confirm_position_tolerance_m = None
        self.detector = detector
        self.poses = poses
        self.clock = clock
        self.hfov_rad = hfov_rad
        self.confirm_frames = max(1, int(confirm_frames))
        self.confirm_window_s = float(confirm_window_s)
        self.on_sighting = on_sighting
        self.reference = ClockSource.WORLD_SIM
        self._sightings: Dict[Tuple[str, int], _Sighting] = {}
        self._detected: Dict[int, TargetDetection] = {}
        # Phase 2H-4 (campaign): markers whose report a PREVIOUS wave already delivered to the GCS with verified evidence.
        # They are never detected or reported again (no duplicate target report across waves); sightings are still
        # passed to on_sighting, so the registry keeps refining their position.
        self.known_reported: frozenset = frozenset(int(m) for m in known_reported_marker_ids)
        self.suppressed_known_sightings = 0
        self._last_stamp: Dict[str, float] = {}
        self.frames_in = 0
        self.frames_rejected: Dict[str, int] = {}
        self.observations = 0
        self.rejected_marker_ids = 0
        self.unlocated_sightings = 0
        self.unlocated_reasons: Dict[str, int] = {}

    def _reject(self, reason: str) -> PipelineResult:
        self.frames_rejected[reason] = self.frames_rejected.get(reason, 0) + 1
        return PipelineResult(rejected=reason)

    def process(self, raw: RawCameraFrame) -> PipelineResult:
        self.frames_in += 1
        try:
            image = decode_frame(raw)
        except FrameRejected as exc:
            logger.debug("Frame rejected from %s: %s", raw.uav_id, exc)
            return self._reject(exc.reason)
        previous = self._last_stamp.get(raw.uav_id)
        if previous is not None and raw.stamp_s <= previous:
            return self._reject("STALE_OR_REPEATED_STAMP")
        self._last_stamp[raw.uav_id] = raw.stamp_s

        latest = self.poses.latest(raw.uav_id)
        self.clock.observe_frame(raw.uav_id, raw.stamp_s, latest.autopilot_s if latest else None)
        stamp = SimStamp(raw.stamp_s, self.reference, raw.uav_id)
        observation = CameraObservation(
            observation_id=f"OBS_{raw.uav_id}_{raw.seq:07d}", uav_id=raw.uav_id, camera_topic=raw.topic,
            observed_at=stamp, image_sha256=hashlib.sha256(raw.data).hexdigest(), frame_seq=raw.seq)
        self.observations += 1

        pose, pose_age = None, math.inf
        mapped = self.clock.autopilot_time_for(raw.uav_id, raw.stamp_s)
        found = self.poses.at(raw.uav_id, mapped) if mapped is not None else None
        if found:
            pose, pose_age = found
        result = PipelineResult(observation=observation, frame_bgr=image,
                                footprint_pose=pose if pose_age <= self.pose_max_age_s else None,
                                pose_age_s=pose_age if math.isfinite(pose_age) else None)

        gray = image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        corners, ids = self.detector.detect_markers(gray)
        if ids is None or len(ids) == 0:
            return result
        for corner, raw_id in zip(corners, np.asarray(ids).flatten()):
            marker_id = int(raw_id)
            if not self.detector.is_valid_id(marker_id):
                self.rejected_marker_ids += 1
                continue
            result.markers_seen.append(marker_id)
            detection = self._on_marker(marker_id, corner.reshape(4, 2), raw, observation, pose, pose_age)
            if detection is not None:
                result.detections.append(detection)
        return result

    def _on_marker(self, marker_id: int, corners: np.ndarray, raw: RawCameraFrame, observation: CameraObservation,
                   pose: Optional[PoseSample], pose_age: float) -> Optional[TargetDetection]:
        reason = ("missing_pose" if pose is None else "stale_pose" if pose_age > self.pose_max_age_s
                  else "too_low_altitude" if pose.z < MIN_LOCATE_HEIGHT_M else None)
        if reason is not None:
            self._unlocated(reason)
            return None
        if marker_side_px(corners) < self.min_marker_side_px:
            return None
        center = corners.mean(axis=0)
        try:
            x, y = project_pixel_to_ground(float(center[0]), float(center[1]), raw.width, raw.height, pose, self.hfov_rad)
        except ValueError as exc:
            self._unlocated("missing_or_invalid_attitude" if str(exc) == "camera attitude is missing or invalid"
                            else "ray_miss" if str(exc) == "pixel ray does not meet the ground"
                            else "projection_error")
            return None
        if self.observation_gate is not None and not self.observation_gate(raw.uav_id, pose, (x, y)):
            self._sightings.pop((raw.uav_id, marker_id), None)
            return None
        steady = is_steady(self.poses, raw.uav_id, pose)
        if self.on_sighting is not None and self.confirmation_gate is None:
            self.on_sighting(marker_id, raw.uav_id, (x, y), raw.stamp_s, steady)
        if marker_id in self._detected:
            return None
        if self.verify_max_alt_m is not None and not pose.z <= self.verify_max_alt_m:
            self.high_altitude_sightings += 1
            self._sightings.pop((raw.uav_id, marker_id), None)     # a confirmation window never spans both altitudes
            if marker_id not in self.known_reported and self.on_candidate is not None:
                self.on_candidate(marker_id, raw.uav_id, (x, y), raw.stamp_s)
            return None
        if marker_id in self.known_reported:
            self.suppressed_known_sightings += 1
            return None

        if self.on_legal_candidate is not None:
            self.on_legal_candidate(marker_id, raw.uav_id, (x, y), raw.stamp_s)

        key = (raw.uav_id, marker_id)
        sighting = self._sightings.get(key)
        if sighting is None or raw.stamp_s - sighting.first_stamp_s > self.confirm_window_s:
            sighting = _Sighting(raw.uav_id, raw.stamp_s, raw.stamp_s, 0)
            self._sightings[key] = sighting
        elif self.confirm_position_tolerance_m is not None and any(
                math.hypot(x - sx, y - sy) > self.confirm_position_tolerance_m
                for sx, sy in zip(sighting.xs, sighting.ys)):
            sighting = _Sighting(raw.uav_id, raw.stamp_s, raw.stamp_s, 0)
            self._sightings[key] = sighting
        sighting.count += 1
        sighting.last_stamp_s = raw.stamp_s
        sighting.xs.append(x)
        sighting.ys.append(y)
        if sighting.count < self.confirm_frames:
            return None

        side = marker_side_px(corners)
        off_nadir = camera_off_nadir_deg(pose.gimbal_q)
        decided_at = self.clock.now()
        decided_at = raw.stamp_s if decided_at is None else max(decided_at, raw.stamp_s)
        detection = TargetDetection(
            detection_id=f"DET_M{marker_id}_{raw.uav_id}_{raw.seq:07d}", observation_id=observation.observation_id,
            uav_id=raw.uav_id, marker_id=marker_id, detected_at=SimStamp(decided_at, self.reference, raw.uav_id),
            estimated_enu=(round(float(np.mean(sighting.xs)), 2), round(float(np.mean(sighting.ys)), 2)),
            confidence=round(detection_confidence(side, sighting.count, off_nadir, pose_age) * (1.0 if steady else 0.8), 3),
            details={"frame_seq": raw.seq, "frame_stamp_s": raw.stamp_s, "marker_side_px": round(side, 1),
                     "sightings": sighting.count, "first_sighting_stamp_s": sighting.first_stamp_s,
                     "pixel_center": [round(float(center[0]), 1), round(float(center[1]), 1)],
                     "uav_enu": [round(pose.x, 2), round(pose.y, 2), round(pose.z, 2)],
                     "uav_yaw_deg": round(pose.yaw_deg, 1), "pose_age_s": round(pose_age, 3),
                     "off_nadir_deg": None if off_nadir is None else round(off_nadir, 1), "position_steady": steady})
        if self.confirmation_gate is not None and not self.confirmation_gate(detection, observation, pose):
            return None
        if self.confirmation_gate is not None and self.on_sighting is not None:
            self.on_sighting(marker_id, raw.uav_id, detection.estimated_enu, detection.detected_at.seconds, steady)
        self._detected[marker_id] = detection
        return detection

    def _unlocated(self, reason: str) -> None:
        self.unlocated_sightings += 1
        self.unlocated_reasons[reason] = self.unlocated_reasons.get(reason, 0) + 1

    def stats(self) -> Dict[str, Any]:
        return {"frames_in": self.frames_in, "observations": self.observations,
                "frames_rejected": dict(self.frames_rejected), "detections": len(self._detected),
                "rejected_marker_ids": self.rejected_marker_ids, "unlocated_sightings": self.unlocated_sightings, "unlocated_reasons": dict(self.unlocated_reasons),
                "pose_max_age_s": self.pose_max_age_s,
                **({} if self.verify_max_alt_m is None else {"verify_max_alt_m": self.verify_max_alt_m,
                                                             "high_altitude_sightings": self.high_altitude_sightings}),
                "known_reported_marker_ids": sorted(self.known_reported),
                "suppressed_known_sightings": self.suppressed_known_sightings}
