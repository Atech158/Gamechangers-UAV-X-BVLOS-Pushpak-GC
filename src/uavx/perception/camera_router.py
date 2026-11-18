"""
Phase 2F-1b: fleet-aware camera routing between FrameReceiver and the detection pipeline.

FrameReceiver keeps one queue per *declared* `uav_id`, and the declaration comes from whichever bridge sent the
frame. This router accepts a frame only when the declared vehicle is an active fleet member AND the declared topic
is exactly that vehicle's manifest camera topic. A bridge started with a swapped `--uav-id`/`--topic`, a stray
bridge for a deselected vehicle, out-of-order or stale frames and frames from isolated vehicles are rejected and
counted, never re-attributed. Each accepted frame gets an observation id `<uav_id>:<seq>`. Health is per vehicle.

Mocked-only so far: no frame from a real multi-vehicle UAVSim session has passed through this router (2F-1c).
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field
from typing import Callable, Dict, Iterable, List, Mapping, Optional


@dataclass
class CameraHealth:
    expected_topic: str
    frames_accepted: int = 0
    rejected: Dict[str, int] = field(default_factory=dict)
    last_seq: Optional[int] = None
    last_stamp_s: Optional[float] = None
    last_rx_wall_s: Optional[float] = None
    isolated: bool = False

    def reject(self, reason: str) -> None:
        self.rejected[reason] = self.rejected.get(reason, 0) + 1


class FleetCameraRouter:
    def __init__(self, expected_topics: Mapping[str, str], stale_after_sim_s: float = 2.0,
                 no_stream_after_wall_s: float = 30.0, wall: Callable[[], float] = time.monotonic):
        topics = list(expected_topics.values())
        if any(not t for t in topics):
            raise ValueError(f"Every vehicle needs a camera topic: {dict(expected_topics)}")
        if len(set(topics)) != len(topics):
            raise ValueError(f"Two vehicles share a camera topic: {dict(expected_topics)}")
        self.health: Dict[str, CameraHealth] = {u: CameraHealth(t) for u, t in expected_topics.items()}
        self._owner_of_topic = {t: u for u, t in expected_topics.items()}
        self.stale_after_sim_s = float(stale_after_sim_s)
        self.no_stream_after_wall_s = float(no_stream_after_wall_s)
        self._wall = wall
        self._started = wall()
        self.unknown_vehicle_frames = 0
        self.newest_stamp_s: Optional[float] = None  # newest accepted stamp across the fleet (shared world clock)

    def isolate(self, uav_id: str) -> None:
        if uav_id in self.health:
            self.health[uav_id].isolated = True

    def route(self, frames: Iterable[object]) -> List[object]:
        """Return accepted frames (each tagged with `observation_id`), oldest first per vehicle."""
        accepted: List[object] = []
        now = self._wall()
        for frame in sorted(frames, key=lambda fr: float(getattr(fr, "stamp_s", 0.0))):
            uav_id, topic = str(getattr(frame, "uav_id", "")), str(getattr(frame, "topic", ""))
            h = self.health.get(uav_id)
            if h is None:
                self.unknown_vehicle_frames += 1
                owner = self._owner_of_topic.get(topic)
                if owner is not None:
                    self.health[owner].reject("CLAIMED_BY_OTHER_ID")
                continue
            if h.isolated:
                h.reject("VEHICLE_ISOLATED")
                continue
            if topic != h.expected_topic:
                h.reject("TOPIC_MISMATCH")  # swapped or misconfigured bridge: never re-attributed
                owner = self._owner_of_topic.get(topic)
                if owner is not None and owner != uav_id:
                    self.health[owner].reject("CLAIMED_BY_OTHER_ID")
                continue
            seq, stamp = int(getattr(frame, "seq", -1)), float(getattr(frame, "stamp_s", float("nan")))
            if stamp != stamp:
                h.reject("NO_TIMESTAMP")
                continue
            if h.last_seq is not None and seq <= h.last_seq:
                h.reject("DUPLICATE_OR_REPLAYED")
                continue
            if h.last_stamp_s is not None and stamp <= h.last_stamp_s:
                h.reject("OUT_OF_ORDER")
                continue
            if self.newest_stamp_s is not None and stamp < self.newest_stamp_s - self.stale_after_sim_s:
                h.reject("STALE")
                continue
            h.last_seq, h.last_stamp_s, h.last_rx_wall_s = seq, stamp, now
            h.frames_accepted += 1
            self.newest_stamp_s = stamp if self.newest_stamp_s is None else max(self.newest_stamp_s, stamp)
            object.__setattr__(frame, "observation_id", f"{uav_id}:{seq}")  # RawCameraFrame is a frozen dataclass
            accepted.append(frame)
        return accepted

    def status(self, uav_id: str) -> str:
        h = self.health[uav_id]
        if h.isolated:
            return "ISOLATED"
        now = self._wall()
        if h.last_rx_wall_s is None:
            return "NO_STREAM" if now - self._started >= self.no_stream_after_wall_s else "WAITING"
        if now - h.last_rx_wall_s >= self.no_stream_after_wall_s:
            return "STREAM_LOST"
        if h.rejected.get("TOPIC_MISMATCH") or h.rejected.get("CLAIMED_BY_OTHER_ID"):
            return "IDENTITY_FAULT"
        return "OK"

    def summary(self) -> Dict[str, Dict[str, object]]:
        return {u: {"status": self.status(u), "topic": h.expected_topic, "accepted": h.frames_accepted,
                    "rejected": dict(h.rejected), "last_seq": h.last_seq} for u, h in self.health.items()} | {
            "_unknown_vehicle_frames": {"count": self.unknown_vehicle_frames}}
