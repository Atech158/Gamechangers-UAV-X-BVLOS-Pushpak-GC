"""
ArUco Marker Perception and Ground Localization Module.
Uses OpenCV ArUco with DICT_4X4_50, validates marker geometry and IDs 0-9,
projects image pixel observations to world ENU coordinates, and manages candidates.
"""

from __future__ import annotations

import logging
import math
import time
from dataclasses import dataclass, field
from typing import Any, Callable, Dict, List, Optional, Tuple

import cv2
import numpy as np

logger = logging.getLogger(__name__)

# UAVSim gimbal camera: 640 x 480, horizontal FOV 2.0 rad (manual 5.2), square pixels. A test ties this to camera_pipeline.
CAMERA_HFOV_DEG = math.degrees(2.0)
CAMERA_VFOV_DEG = math.degrees(2.0 * math.atan(math.tan(1.0) * 480.0 / 640.0))


@dataclass
class DetectedMarker:
    """Confirmed, validated ArUco detection."""
    marker_id: int
    corners_pixel: np.ndarray  # shape (4, 2)
    center_pixel: Tuple[float, float]
    estimated_world_pos: Tuple[float, float, float]  # ENU (x, y, z)
    uav_pos_at_detection: Tuple[float, float, float]
    confidence: float
    timestamp_s: float = field(default_factory=time.time)
    area_px: float = 0.0


@dataclass
class UnverifiedCandidate:
    """A plausible marker contour that could not be decoded at current distance/resolution."""
    candidate_id: str
    bounding_box: Tuple[int, int, int, int]  # x, y, w, h
    center_pixel: Tuple[float, float]
    estimated_world_pos: Tuple[float, float, float]
    confidence: float
    timestamp_s: float = field(default_factory=time.time)


@dataclass
class ArUcoFrameResult:
    confirmed_detections: List[DetectedMarker]
    candidates: List[UnverifiedCandidate]

    def __iter__(self):
        return iter((self.confirmed_detections, self.candidates))

    def __getitem__(self, index):
        return (self.confirmed_detections, self.candidates)[index]


class ArUcoDetector:
    """
    Continuous ArUco-first vision processor.
    Operates on actual image frames with dictionary DICT_4X4_50.
    """

    def __init__(
        self,
        dictionary_id: int = cv2.aruco.DICT_4X4_50,
        valid_id_range: Tuple[int, int] = (0, 9),
        hfov_deg: float = CAMERA_HFOV_DEG,
        vfov_deg: float = CAMERA_VFOV_DEG,
        min_marker_area_px: float = 25.0,
        candidate_verification_enabled: bool = True,
        tuned_for_small_markers: bool = False,
    ):
        self.valid_id_range = valid_id_range
        self.hfov_deg = hfov_deg
        self.vfov_deg = vfov_deg
        self.min_marker_area_px = min_marker_area_px
        self.candidate_verification_enabled = candidate_verification_enabled

        # Initialize dictionary & detector
        self.dictionary = cv2.aruco.getPredefinedDictionary(dictionary_id)
        if hasattr(cv2.aruco, "ArucoDetector"):
            self.detector_params = cv2.aruco.DetectorParameters()
            if tuned_for_small_markers:
                self._tune_for_small_markers(self.detector_params)
            self._detector = cv2.aruco.ArucoDetector(self.dictionary, self.detector_params)
        else:
            self.detector_params = cv2.aruco.DetectorParameters_create()
            if tuned_for_small_markers:
                self._tune_for_small_markers(self.detector_params)
            self._detector = None

        # Confirmed unique markers: marker_id -> DetectedMarker
        self.confirmed_markers: Dict[int, DetectedMarker] = {}
        # Observation counts: marker_id -> count
        self.marker_observations: Dict[int, int] = {}
        # Active unverified candidates: candidate_id -> UnverifiedCandidate
        self.unverified_candidates: Dict[str, UnverifiedCandidate] = {}
        # Event callbacks
        self._on_marker_callbacks: List[Callable[[DetectedMarker], None]] = []

    @staticmethod
    def _tune_for_small_markers(params: Any) -> None:
        """A 3 m plate spans about 18-41 px from search altitude (UAVSim manual section 6)."""
        params.minMarkerPerimeterRate = 0.02
        params.adaptiveThreshWinSizeMin = 3
        params.adaptiveThreshWinSizeMax = 33
        params.adaptiveThreshWinSizeStep = 6
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX

    def detect_markers(self, gray: np.ndarray) -> Tuple[Any, Any]:
        """Raw detection: (corners, ids). No state, projection or id filtering; for callers that do their own."""
        if self._detector is not None:
            corners, ids, _ = self._detector.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(gray, self.dictionary, parameters=self.detector_params)
        return corners, ids

    def is_valid_id(self, marker_id: int) -> bool:
        """Check if marker_id is within allowed search range [0, 9]."""
        return self.valid_id_range[0] <= marker_id <= self.valid_id_range[1]

    def get_confirmed_marker_ids(self) -> List[int]:
        """Return list of confirmed unique marker IDs."""
        return self.get_confirmed_ids()

    def register_callback(self, callback: Callable[[DetectedMarker], None]) -> None:
        """Register a subscriber callback for confirmed marker detection events."""
        self._on_marker_callbacks.append(callback)

    def process_frame(
        self,
        frame: np.ndarray,
        uav_pos: Tuple[float, float, float],
        uav_yaw_deg: float = 0.0,
        camera_pitch_deg: float = 0.0,
        camera_roll_deg: float = 0.0,
        camera_yaw_deg: Optional[float] = None,
        now_s: Optional[float] = None,
    ) -> ArUcoFrameResult:
        """
        Detect ArUco markers in frame, filter IDs 0-9, and project to ground coordinates.
        Returns: ArUcoFrameResult (iterable as (newly_confirmed, candidates))
        """
        effective_yaw = camera_yaw_deg if camera_yaw_deg is not None else uav_yaw_deg
        t = now_s if now_s is not None else time.time()
        if frame is None or frame.size == 0:
            return ArUcoFrameResult([], [])

        h, w = frame.shape[:2]
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if len(frame.shape) == 3 else frame

        # Detect markers
        if self._detector is not None:
            corners, ids, rejected = self._detector.detectMarkers(gray)
        else:
            corners, ids, rejected = cv2.aruco.detectMarkers(gray, self.dictionary, parameters=self.detector_params)


        newly_confirmed: List[DetectedMarker] = []

        if ids is not None and len(ids) > 0:
            for i, raw_id in enumerate(ids.flatten()):
                marker_id = int(raw_id)
                # Filter valid ID range [0, 9]
                if not (self.valid_id_range[0] <= marker_id <= self.valid_id_range[1]):
                    logger.debug("[ArUco] Rejected out-of-range marker ID %d", marker_id)
                    continue

                pts = corners[i].reshape((4, 2))
                area = cv2.contourArea(pts)
                if area < self.min_marker_area_px:
                    logger.debug("[ArUco] Rejected marker %d: area %.1f < %.1f", marker_id, area, self.min_marker_area_px)
                    continue

                cx = float(np.mean(pts[:, 0]))
                cy = float(np.mean(pts[:, 1]))

                # Project to ground coordinates
                world_pos = self._project_pixel_to_ground(
                    u=cx, v=cy, img_w=w, img_h=h,
                    uav_pos=uav_pos, uav_yaw_deg=uav_yaw_deg,
                    pitch_deg=camera_pitch_deg, roll_deg=camera_roll_deg
                )

                det = DetectedMarker(
                    marker_id=marker_id,
                    corners_pixel=pts,
                    center_pixel=(cx, cy),
                    estimated_world_pos=world_pos,
                    uav_pos_at_detection=uav_pos,
                    confidence=min(1.0, 0.7 + 0.3 * (area / max(100.0, area))),
                    timestamp_s=t,
                    area_px=area,
                )

                self.marker_observations[marker_id] = self.marker_observations.get(marker_id, 0) + 1

                if marker_id not in self.confirmed_markers:
                    self.confirmed_markers[marker_id] = det
                    newly_confirmed.append(det)
                    logger.info("[ArUco] 🎯 NEW MARKER CONFIRMED: ID %d at world (%.1f, %.1f, %.1f)",
                                marker_id, world_pos[0], world_pos[1], world_pos[2])
                    for cb in self._on_marker_callbacks:
                        try:
                            cb(det)
                        except Exception as e:
                            logger.error("[ArUco] Callback error on marker %d: %s", marker_id, e)
                else:
                    # Update running position average for higher accuracy
                    old = self.confirmed_markers[marker_id]
                    cnt = self.marker_observations[marker_id]
                    avg_x = (old.estimated_world_pos[0] * (cnt - 1) + world_pos[0]) / cnt
                    avg_y = (old.estimated_world_pos[1] * (cnt - 1) + world_pos[1]) / cnt
                    old.estimated_world_pos = (avg_x, avg_y, 0.0)
                    old.timestamp_s = t

        # Candidate detection for plausible undecoded shapes
        candidates: List[UnverifiedCandidate] = []
        if self.candidate_verification_enabled and rejected is not None and len(rejected) > 0:
            candidates = self._process_rejected_candidates(
                rejected, w, h, uav_pos, effective_yaw, camera_pitch_deg, camera_roll_deg, t
            )

        return ArUcoFrameResult(newly_confirmed, candidates)


    def _project_pixel_to_ground(
        self,
        u: float,
        v: float,
        img_w: int,
        img_h: int,
        uav_pos: Tuple[float, float, float],
        uav_yaw_deg: float,
        pitch_deg: float,
        roll_deg: float,
        ground_z: float = 0.0,
    ) -> Tuple[float, float, float]:
        """
        Ray-plane intersection from camera frame through pixel (u, v) to ground_z.
        Local ENU: X=East, Y=North, Z=Up.
        """
        uav_x, uav_y, uav_z = uav_pos
        height = max(0.5, uav_z - ground_z)

        # Normalized camera coordinates relative to center
        # u: [0..img_w], v: [0..img_h]
        norm_x = (u - img_w / 2.0) / (img_w / 2.0)
        norm_y = (v - img_h / 2.0) / (img_h / 2.0)

        # Angular offsets in camera body
        tan_h = math.tan(math.radians(self.hfov_deg / 2.0))
        tan_v = math.tan(math.radians(self.vfov_deg / 2.0))

        # Optical axis is pointing down (-Z in ENU when pitch=0, roll=0)
        # With roll/pitch/yaw rotation:
        yaw_rad = math.radians(uav_yaw_deg)
        pitch_rad = math.radians(pitch_deg)
        roll_rad = math.radians(roll_deg)

        # Camera ray vector in body frame:
        # dx_cam (right/East in nadir), dy_cam (forward/North in nadir), dz_cam (down)
        dx_cam = norm_x * tan_h * height
        dy_cam = -norm_y * tan_v * height  # image top is forward

        # Rotate by UAV yaw
        cos_y = math.cos(yaw_rad)
        sin_y = math.sin(yaw_rad)
        dx_world = dx_cam * cos_y - dy_cam * sin_y
        dy_world = dx_cam * sin_y + dy_cam * cos_y

        world_x = uav_x + dx_world
        world_y = uav_y + dy_world
        return (world_x, world_y, ground_z)

    def _process_rejected_candidates(
        self,
        rejected: List[np.ndarray],
        img_w: int,
        img_h: int,
        uav_pos: Tuple[float, float, float],
        yaw_deg: float,
        pitch_deg: float,
        roll_deg: float,
        now_s: float,
    ) -> List[UnverifiedCandidate]:
        """Filter rejected quadrilaterals for plausible candidates."""
        candidates = []
        for i, rej in enumerate(rejected[:5]):  # limit to top 5 per frame
            pts = rej.reshape((4, 2))
            area = cv2.contourArea(pts)
            if area < self.min_marker_area_px or area > (img_w * img_h * 0.4):
                continue

            cx = float(np.mean(pts[:, 0]))
            cy = float(np.mean(pts[:, 1]))

            # Check if already within 4m of a confirmed marker
            w_pos = self._project_pixel_to_ground(
                cx, cy, img_w, img_h, uav_pos, yaw_deg, pitch_deg, roll_deg
            )
            near_confirmed = any(
                math.hypot(w_pos[0] - cm.estimated_world_pos[0], w_pos[1] - cm.estimated_world_pos[1]) < 4.0
                for cm in self.confirmed_markers.values()
            )
            if near_confirmed:
                continue

            cid = f"cand_{int(w_pos[0])}_{int(w_pos[1])}"
            rect = cv2.boundingRect(pts)
            cand = UnverifiedCandidate(
                candidate_id=cid,
                bounding_box=rect,
                center_pixel=(cx, cy),
                estimated_world_pos=w_pos,
                confidence=0.4,
                timestamp_s=now_s,
            )
            self.unverified_candidates[cid] = cand
            candidates.append(cand)

        return candidates

    def get_confirmed_ids(self) -> List[int]:
        """List of confirmed unique marker IDs."""
        return sorted(list(self.confirmed_markers.keys()))

    def get_marker_positions(self) -> Dict[int, Tuple[float, float, float]]:
        """Map of marker_id -> (world_x, world_y, world_z)."""
        return {mid: m.estimated_world_pos for mid, m in self.confirmed_markers.items()}
