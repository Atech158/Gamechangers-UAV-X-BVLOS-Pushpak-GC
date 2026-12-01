"""P1.5 DETECTOR-04 diagnosis: per-frame raw-frame + raw-proposal + gate-state logging.

Diagnostic only, OFF by default (perception.diag_frame_log.enabled). With it off, nothing here runs: no file is
opened, no frame is saved, no extra inference pass happens, and the detection OUTPUT used by the mission is
byte-for-byte what it is today. With it on, the detection output is still unchanged; this only records, next to it,
what the gate decided for every processed frame and what the model saw (below today's confidence floor) for a
sampled subset. Everything is written under <mission log dir>/perception_diag/, never outside it.
"""
from __future__ import annotations

import json
import threading
import time
from collections import OrderedDict
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, Optional

import numpy as np


@dataclass(frozen=True)
class FrameDiagConfig:
    enabled: bool = False
    every_n: int = 1
    max_frames: int = 8000
    max_bytes: int = 1_500_000_000
    low_conf: float = 0.001
    imgsz: int = 640


def _pose_dict(pose: Any) -> Optional[Dict[str, Any]]:
    if pose is None:
        return None
    return {
        "autopilot_s": getattr(pose, "autopilot_s", None),
        "x": getattr(pose, "x", None),
        "y": getattr(pose, "y", None),
        "z": getattr(pose, "z", None),
        "yaw_deg": getattr(pose, "yaw_deg", None),
        "gimbal_q": getattr(pose, "gimbal_q", None),
    }


class FrameDiagLogger:
    """One JSONL record per sampled frame, joining the submission-time gate state with the (later, async)
    detection result. Bounded by `every_n`, `max_frames` and `max_bytes`; never grows past them. All public
    methods are no-ops when `cfg.enabled` is False, so constructing one unconditionally is harmless."""

    DIR_NAME = "perception_diag"
    _PENDING_CAP = 64

    def __init__(self, output_dir: Any, cfg: FrameDiagConfig):
        self.cfg = cfg
        self.root = Path(output_dir) / self.DIR_NAME
        self.frames_dir = self.root / "frames"
        self._fh = None
        self._lock = threading.Lock()
        self._processed = 0
        self._allowed_offered = 0
        self._logged = 0
        self._frame_bytes_written = 0
        self._frames_saved = 0
        self._frames_cap_hit = False
        self._bytes_cap_hit = False
        self._pending: "OrderedDict[str, Dict[str, Any]]" = OrderedDict()
        self._t0 = time.monotonic()
        self._last_summary_s = self._t0
        self._worker_stats: Dict[str, Any] = {}

    # ------------------------------------------------------------------ plumbing
    def _ensure_open(self) -> None:
        if self._fh is None:
            self.root.mkdir(parents=True, exist_ok=True)
            self.frames_dir.mkdir(parents=True, exist_ok=True)
            self._fh = (self.root / "diag.jsonl").open("a", encoding="utf-8")

    def _write(self, record: Dict[str, Any]) -> None:
        self._ensure_open()
        self._logged += 1
        self._fh.write(json.dumps(record, default=str) + "\n")
        self._fh.flush()
        self._maybe_periodic_summary()

    def _frames_at_cap(self) -> bool:
        if self._frames_saved >= self.cfg.max_frames:
            if not self._frames_cap_hit:
                self._frames_cap_hit = True
                self._write({"event": "DIAG_CAP_HIT", "reason": "max_frames", "logged": self._logged,
                             "wall_unix_s": round(time.time(), 3)})
            return True
        return False

    def _sample_for_detail(self) -> bool:
        """Every Nth ALLOWED (submitted) frame: there is no inference, hence no raw frame or raw proposal, for a
        frame the gate rejected, so `every_n` only thins the (far more expensive) image + raw-proposal detail."""
        with self._lock:
            self._allowed_offered += 1
            return (self._allowed_offered - 1) % max(1, int(self.cfg.every_n)) == 0

    # ------------------------------------------------------------------ submission-time gate record
    def log_gate(self, observation_id: str, uav_id: str, frame_seq: Any, stamp_s: Any, width: Any, height: Any,
                 pose: Any, allowed: bool, reasons: Optional[Dict[str, Any]] = None,
                 pose_age_s: Optional[float] = None) -> bool:
        """Called for EVERY frame considered for submission, whether the gate allowed it or not: one JSONL line
        results for each, up to the frame cap (never thinned by `every_n`, which only governs image/raw-proposal
        detail below). Returns whether this frame was ALSO sampled for that full detail."""
        if not self.cfg.enabled:
            return False
        with self._lock:
            self._processed += 1
        at_cap = self._frames_at_cap()
        scale = min(self.cfg.imgsz / height, self.cfg.imgsz / width)
        resized_w, resized_h = round(width * scale), round(height * scale)
        network_w = ((resized_w + 31) // 32) * 32
        network_h = ((resized_h + 31) // 32) * 32
        record = {
            "frame_id": observation_id,
            "uav_id": uav_id,
            "frame_seq": frame_seq,
            "stamp_s": stamp_s,
            "width": width,
            "height": height,
            "wall_unix_s": round(time.time(), 3),
            "pose": _pose_dict(pose),
            "pose_age_s": pose_age_s,
            "network_imgsz": self.cfg.imgsz,
            "letterbox_estimate": {"scale": scale, "new_unpad": [resized_w, resized_h],
                                   "network_shape": [network_h, network_w],
                                   "pad": [(network_w - resized_w) / 2, (network_h - resized_h) / 2]},
            "worker_counters": dict(self._worker_stats),
            "gate": {"allowed": bool(allowed), **(reasons or {})},
        }
        sample = allowed and not at_cap and self._sample_for_detail()
        if allowed:
            with self._lock:
                self._pending[observation_id] = record
                while len(self._pending) > self._PENDING_CAP:
                    _, evicted = self._pending.popitem(last=False)
                    evicted["detection"] = {"status": "NOT_COMPLETED_OR_DROPPED"}
                    self._write(evicted)
            return sample
        self._write(record)
        return False

    def save_frame(self, observation_id: str, image: Optional[np.ndarray]) -> Optional[str]:
        """The exact pixels handed to inference (BGR, OpenCV channel order), as a lossless PNG."""
        if not self.cfg.enabled or image is None:
            return None
        with self._lock:
            if self._frame_bytes_written >= self.cfg.max_bytes:
                if not self._bytes_cap_hit:
                    self._bytes_cap_hit = True
                    self._write({"event": "DIAG_CAP_HIT", "reason": "max_bytes",
                                 "bytes_written": self._frame_bytes_written, "wall_unix_s": round(time.time(), 3)})
                return None
        self._ensure_open()
        try:
            import cv2
        except Exception:  # noqa: BLE001  diagnostics never break the mission
            return None
        path = self.frames_dir / f"{observation_id}.png"
        ok, encoded = cv2.imencode(".png", image)
        if not ok:
            return None
        size = len(encoded)
        with self._lock:
            if self._frame_bytes_written + size > self.cfg.max_bytes:
                if not self._bytes_cap_hit:
                    self._bytes_cap_hit = True
                    self._write({"event": "DIAG_CAP_HIT", "reason": "max_bytes",
                                 "bytes_written": self._frame_bytes_written})
                return None
            path.write_bytes(encoded.tobytes())
            self._frame_bytes_written += size
            self._frames_saved += 1
        return str(path.relative_to(self.root))

    def complete(self, observation_id: str, detection: Dict[str, Any]) -> None:
        """Join the async detection result (raw proposals, post-filter boxes, latency) onto its gate record."""
        if not self.cfg.enabled:
            return
        with self._lock:
            record = self._pending.pop(observation_id, None)
        if record is None:
            return
        record["detection"] = detection
        self._write(record)

    def note_worker_stats(self, stats: Dict[str, Any]) -> None:
        self._worker_stats = dict(stats)

    def close(self) -> None:
        if not self.cfg.enabled:
            return
        for record in self._pending.values():
            record["detection"] = {"status": "NOT_COMPLETED_OR_DROPPED"}
            self._write(record)
        self._pending.clear()
        self._write_summary(final=True)
        if self._fh is not None:
            self._fh.close()
            self._fh = None

    def _maybe_periodic_summary(self, period_s: float = 30.0) -> None:
        now = time.monotonic()
        if now - self._last_summary_s >= period_s:
            self._last_summary_s = now
            self._write_summary(final=False)

    def _write_summary(self, final: bool) -> None:
        elapsed = max(1e-6, time.monotonic() - self._t0)
        summary = {
            "event": "DIAG_SUMMARY_FINAL" if final else "DIAG_SUMMARY",
            "elapsed_s": round(elapsed, 1),
            "frames_offered": self._processed,
            "frames_allowed": self._allowed_offered,
            "frames_logged": self._logged,
            "frame_bytes_written": self._frame_bytes_written,
            "frames_cap_hit": self._frames_cap_hit,
            "bytes_cap_hit": self._bytes_cap_hit,
            "pending": len(self._pending),
            "offered_fps": round(self._processed / elapsed, 2),
            "logged_fps": round(self._logged / elapsed, 2),
            "worker": self._worker_stats,
            "wall_unix_s": round(time.time(), 3),
        }
        self._ensure_open()   # direct write: bypasses _write()'s own periodic-summary recursion
        self._fh.write(json.dumps(summary, default=str) + "\n")
        self._fh.flush()
