"""
Five-class rescue-object detection, OFF by default and never on the flight-safety event loop.

The model runs in a SEPARATE process (its own interpreter and dependencies, low priority). One worker thread feeds it; a
frame waiting for a vehicle is replaced by a newer one. Every failure ends in "no object detections": marker reporting and
flight are untouched. Contract: reports/AI_INTEGRATION_INTERFACE_CONTRACT.md. Object-to-marker association is NOT done here.
"""
from __future__ import annotations

import hashlib
import json
import logging
import os
import select
import subprocess
import threading
import time
from collections import deque
from dataclasses import dataclass, field, replace, asdict, is_dataclass
from pathlib import Path
from typing import Any, Callable, Deque, Dict, List, Optional, Sequence, Tuple

import numpy as np

logger = logging.getLogger(__name__)

CLASS_NAMES = {0: "survivor", 1: "wreckage", 2: "tent", 3: "supply_crate", 4: "signal_fire"}
SIDECAR = Path(__file__).resolve().parents[3] / "scripts" / "object_detector_sidecar.py"


class ObjectDetectorError(Exception):
    def __init__(self, code: str, detail: str = ""):
        super().__init__(f"{code}: {detail}")
        self.code = code


@dataclass(frozen=True)
class FrameRef:
    observation_id: str
    uav_id: str
    frame_seq: int
    stamp_s: float
    width: int
    height: int
    pose: Any = None               # PoseSample at the frame, or None: then no ground position is claimed
    camera_topic: Optional[str] = None
    # P1.5 DETECTOR-04 diagnosis (perception/diag.py): ask the detector to also return its raw, pre-filter
    # proposals for THIS frame. False (the default) is the production path: identical cost, identical output.
    diag_requested: bool = False


@dataclass(frozen=True)
class ObjectBox:
    class_id: int
    class_name: str
    confidence: float
    xyxy_px: Tuple[float, float, float, float]
    ground_enu: Optional[Tuple[float, float]] = None


@dataclass(frozen=True)
class ObjectDetectionResult:
    frame: FrameRef
    status: str                    # OK | EMPTY | TIMEOUT | ERROR | REJECTED_FRAME
    boxes: Tuple[ObjectBox, ...] = ()
    inference_ms: Optional[float] = None
    error: Optional[str] = None
    model_id: Optional[str] = None
    model_sha256: Optional[str] = None
    unknown_classes: int = 0
    # P1.5 DETECTOR-04 diagnosis: raw (low-floor, pre-production-filter) proposals and sidecar timing/geometry,
    # present only when FrameRef.diag_requested was True and the sidecar was started with a diag floor. Never
    # read by anything that affects a detection decision.
    diag_raw: Optional[Dict[str, Any]] = None

    def event(self) -> Dict[str, Any]:
        f = self.frame
        return {"observation_id": f.observation_id, "uav_id": f.uav_id, "frame_seq": f.frame_seq, "stamp_s": f.stamp_s,
                "camera_topic": f.camera_topic, "pose": asdict(f.pose) if is_dataclass(f.pose) else f.pose,
                "model_id": self.model_id, "model_sha256": self.model_sha256,
                "status": self.status, "inference_ms": self.inference_ms, "error": self.error,
                "boxes": [{"class": b.class_name, "confidence": round(b.confidence, 3),
                           "xyxy_px": [round(v, 1) for v in b.xyxy_px], "ground_enu": b.ground_enu} for b in self.boxes]}


def parse_boxes(raw: Any, width: int, height: int) -> Tuple[ObjectBox, ...]:
    """Validate what the other process returned. Anything malformed raises ValueError."""
    out = []
    for item in raw:
        c, conf, box = item
        if isinstance(c, bool) or int(c) != c or int(c) not in CLASS_NAMES:
            raise ValueError(f"class {c!r}")
        conf, box = float(conf), tuple(float(v) for v in box)
        if len(box) != 4 or not all(np.isfinite(box)) or not 0.0 <= conf <= 1.0:
            raise ValueError(f"box {item!r}")
        if not (-1 <= box[0] < box[2] <= width + 1 and -1 <= box[1] < box[3] <= height + 1):
            raise ValueError(f"box outside the frame {box}")
        out.append(ObjectBox(int(c), CLASS_NAMES[int(c)], conf, box))
    return tuple(out)


_DIAG_RAW_BOX_CAP = 200   # diagnostic only: bounds a malformed or very noisy low-floor pass, never affects flight


def _sanitize_diag_raw(raw: Any) -> Optional[Dict[str, Any]]:
    """Best-effort, size-bounded copy of the sidecar's diag payload. Never raises: a malformed diag block is
    dropped (None), not a detection failure."""
    if not isinstance(raw, dict):
        return None
    try:
        out: Dict[str, Any] = {}
        for key in ("nms_on", "nms_off"):
            boxes = raw.get(key)
            if isinstance(boxes, list):
                out[key] = boxes[:_DIAG_RAW_BOX_CAP]
        for key in ("low_conf", "imgsz", "orig_shape", "letterbox", "latency_ms"):
            if key in raw:
                out[key] = raw[key]
        return out
    except Exception:  # noqa: BLE001
        return None


class MockObjectDetector:
    """Scripted results, for tests and dry runs."""

    def __init__(self, boxes: Optional[Dict[int, Sequence[Any]]] = None, delay_s: float = 0.0, fail: bool = False):
        self.boxes, self.delay_s, self.fail, self.calls, self.closed = boxes or {}, delay_s, fail, [], False

    def initialize(self) -> Dict[str, Any]:
        return {"backend": "mock", "names": dict(CLASS_NAMES)}

    def detect(self, image: np.ndarray, frame: FrameRef) -> ObjectDetectionResult:
        self.calls.append((frame.uav_id, frame.frame_seq))
        time.sleep(self.delay_s)
        if self.fail:
            raise RuntimeError("injected")
        b = parse_boxes(self.boxes.get(frame.frame_seq, ()), frame.width, frame.height)
        return ObjectDetectionResult(frame, "OK" if b else "EMPTY", b, 0.0)

    def shutdown(self) -> None:
        self.closed = True


class SidecarObjectDetector:
    """The model in its own process: JSON lines and raw BGR over pipes, every read and write bounded in time."""

    def __init__(self, python: str, weights: str, sha256_allowlist: Sequence[str], conf: float = 0.25, iou: float = 0.7,
                 threads: int = 2, timeout_s: float = 1.0, start_timeout_s: float = 90.0, script: str = str(SIDECAR),
                 survivor_conf: Optional[float] = None, diag_low_conf: Optional[float] = None, imgsz: int = 640,
                 diag_output: Optional[str] = None, device: str = "cpu"):
        if not isinstance(device, str) or device.lower() not in {"cpu", "cuda"}:
            raise ValueError("object device must be cpu or cuda")
        self.device = device.lower()
        if not 0 < conf <= 1 or (survivor_conf is not None and not 0 < survivor_conf <= conf):
            raise ValueError("invalid object confidence threshold")
        if diag_low_conf is not None and not 0 < diag_low_conf <= conf:
            raise ValueError("invalid diagnostic confidence floor")
        if isinstance(imgsz, bool) or not isinstance(imgsz, int) or imgsz < 32 or imgsz % 32:
            raise ValueError("object image size must be a positive multiple of 32")
        self.imgsz = imgsz
        self.python, self.weights, self.allow = python, weights, tuple(sha256_allowlist)
        self.conf, self.iou, self.threads, self.timeout_s = conf, iou, threads, timeout_s
        self.survivor_conf = survivor_conf
        # P1.5 DETECTOR-04 diagnosis: None (default) starts the sidecar exactly as before, with no diag code
        # path reachable even if a caller sets FrameRef.diag_requested. Not None adds one sidecar CLI flag.
        self.diag_low_conf = diag_low_conf
        self.diag_output = diag_output
        self.start_timeout_s, self.script = start_timeout_s, script
        self._proc: Optional[subprocess.Popen] = None
        self._buf = b""

    def initialize(self) -> Dict[str, Any]:
        if not os.path.isfile(self.weights):
            raise ObjectDetectorError("MODEL_NOT_FOUND", self.weights)
        h = hashlib.sha256(Path(self.weights).read_bytes()).hexdigest()
        if h not in self.allow:
            raise ObjectDetectorError("CHECKSUM_MISMATCH", h)
        try:
            args = [self.python, "-I", self.script, "--weights", self.weights, "--sha256", h, "--conf", str(self.conf),
                    "--iou", str(self.iou), "--threads", str(self.threads), "--device", self.device, "--survivor-conf",
                    str(self.survivor_conf if self.survivor_conf is not None else self.conf)]
            if self.imgsz != 640:
                args += ["--imgsz", str(self.imgsz)]
            if self.diag_low_conf is not None:
                args += ["--diag-low-conf", str(self.diag_low_conf)]
                if self.diag_output:
                    args += ["--diag-output", self.diag_output]
            self._proc = subprocess.Popen(
                args, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, start_new_session=True)
        except OSError as exc:
            raise ObjectDetectorError("BACKEND_UNAVAILABLE", str(exc))
        for pipe in (self._proc.stdin, self._proc.stdout):
            os.set_blocking(pipe.fileno(), False)
        try:
            hello = json.loads(self._readline(self.start_timeout_s))
            names = {int(k): v for k, v in hello["names"].items()}
        except Exception as exc:  # noqa: BLE001
            self.shutdown()
            raise ObjectDetectorError("BACKEND_UNAVAILABLE", repr(exc))
        if names != CLASS_NAMES:
            self.shutdown()
            raise ObjectDetectorError("CLASS_MAP_MISMATCH", str(names))
        return {"backend": "sidecar", "model_id": Path(self.weights).parent.name, "weights_sha256": h, "names": names}

    def _readline(self, limit_s: float) -> bytes:
        end, fd = time.monotonic() + limit_s, self._proc.stdout.fileno()
        while b"\n" not in self._buf:
            if not select.select([fd], [], [], max(0.0, end - time.monotonic()))[0]:
                raise TimeoutError("no answer")
            chunk = os.read(fd, 65536)
            if not chunk:
                raise EOFError("the detector process ended")
            self._buf += chunk
            if len(self._buf) > 1 << 20:
                raise ValueError("answer too long")
        line, self._buf = self._buf.split(b"\n", 1)
        return line

    def _write(self, data: bytes, limit_s: float) -> None:
        end, fd, view = time.monotonic() + limit_s, self._proc.stdin.fileno(), memoryview(data)
        while view:
            if not select.select([], [fd], [], max(0.0, end - time.monotonic()))[1]:
                raise TimeoutError("the detector does not read")
            view = view[os.write(fd, view[:65536]):]

    def detect(self, image: np.ndarray, frame: FrameRef) -> ObjectDetectionResult:
        if self._proc is None or self._proc.poll() is not None:
            raise ObjectDetectorError("BACKEND_UNAVAILABLE", "detector process is not running")
        # Diagnostic work is queued separately and does not extend the production timeout.
        diag = bool(frame.diag_requested) and self.diag_low_conf is not None
        limit_s = self.timeout_s
        t0 = time.monotonic()
        head_obj = {"id": frame.observation_id, "w": frame.width, "h": frame.height}
        if diag:
            head_obj["diag"] = True
        head = json.dumps(head_obj).encode() + b"\n"
        try:
            self._write(head + image.tobytes(), limit_s)
            ans = json.loads(self._readline(max(0.01, limit_s - (time.monotonic() - t0))))
            if ans.get("id") != frame.observation_id:
                raise ValueError("answer for another frame")
            if ans.get("error"):
                return ObjectDetectionResult(frame, "ERROR", error=str(ans["error"])[:200])
            known = []
            unknown = 0
            for item in ans["boxes"]:
                c = item[0]
                if isinstance(c, bool) or not isinstance(c, (int, float)) or not np.isfinite(c) or int(c) != c or int(c) not in CLASS_NAMES:
                    unknown += 1
                else:
                    known.append(item)
            boxes = parse_boxes(known, frame.width, frame.height)
            diag_raw = {"queue": ans.get("diag_queue")} if diag else None
        except Exception as exc:  # noqa: BLE001   the stream may be out of step: end this process, never guess
            self.shutdown()
            status = "TIMEOUT" if isinstance(exc, TimeoutError) else "ERROR"
            return ObjectDetectionResult(frame, status, error=repr(exc)[:200])
        return ObjectDetectionResult(frame, "OK" if boxes else "EMPTY", boxes, round((time.monotonic() - t0) * 1e3, 1),
                                     unknown_classes=unknown, diag_raw=diag_raw)

    def interrupt(self) -> None:
        """From any thread: end the process. Never closes a pipe: the worker may hold its descriptor, and a reused
        number could be the flight link's socket."""
        p = self._proc
        if p is not None and p.poll() is None:
            p.terminate()

    def shutdown(self) -> None:
        """Owner (worker) thread only."""
        p, self._proc = self._proc, None
        if p is None:
            return
        if p.poll() is None:
            p.terminate()
        for pipe in (p.stdin, p.stdout):
            try:
                pipe.close()
            except OSError:
                pass
        threading.Thread(target=p.wait, daemon=True).start()      # reaped without blocking


@dataclass
class WorkerStats:
    submitted: int = 0
    replaced: int = 0
    refused: int = 0
    results: Dict[str, int] = field(default_factory=dict)
    discarded_results: int = 0
    unknown_classes: int = 0


class ObjectDetectionWorker:
    """Non-blocking for the caller. health: STARTING, READY, FAILED (ArUco-only from then on), STOPPED."""

    MAX_RESULTS = 200

    def __init__(self, detector: Any, max_consecutive_errors: int = 3, frame_stride: int = 1, max_pending: int = 32):
        self.detector, self.max_errors, self.stride = detector, max(1, max_consecutive_errors), max(1, int(frame_stride))
        self.max_pending = max(1, int(max_pending))
        self.stats, self.health, self.failure, self.identity = WorkerStats(), "STARTING", None, None
        self._pending: Dict[str, Tuple[np.ndarray, FrameRef]] = {}
        self._order: Deque[str] = deque()
        self._results: Deque[ObjectDetectionResult] = deque(maxlen=self.MAX_RESULTS)
        self._cv = threading.Condition()
        self._stop = False
        self._seen: Dict[str, int] = {}
        self._thread = threading.Thread(target=self._run, name="object-detector", daemon=True)
        self._thread.start()

    def submit(self, image: Any, frame: FrameRef) -> bool:
        n = self._seen[frame.uav_id] = self._seen.get(frame.uav_id, 0) + 1
        if (n - 1) % self.stride:
            return False
        ok = isinstance(image, np.ndarray) and image.dtype == np.uint8 and image.shape == (frame.height, frame.width, 3)
        with self._cv:
            if self.health in ("FAILED", "STOPPED") or not ok:
                self.stats.refused += 1
                return False
            self.stats.submitted += 1
            if frame.uav_id in self._pending:
                self.stats.replaced += 1
            else:
                if len(self._order) >= self.max_pending:
                    del self._pending[self._order.popleft()]
                    self.stats.replaced += 1
                self._order.append(frame.uav_id)
            self._pending[frame.uav_id] = (image, frame)
            self._cv.notify()
        return True

    def drain(self) -> List[ObjectDetectionResult]:
        with self._cv:
            out = list(self._results)
            self._results.clear()
        return out

    def _fail(self, why: str) -> None:
        with self._cv:
            if self.health != "STOPPED":
                self.health, self.failure = "FAILED", why
            self._pending.clear()
            self._order.clear()
        logger.error("Object detection FAILED (%s). Marker reporting continues without it.", why)
        self._close_detector()

    def _close_detector(self) -> None:
        try:
            self.detector.shutdown()
        except Exception:  # noqa: BLE001
            logger.exception("Object detector shutdown")

    def _run(self) -> None:
        try:
            self.identity = self.detector.initialize()
        except Exception as exc:  # noqa: BLE001
            return self._fail(repr(exc))
        with self._cv:
            if self._stop:
                return self._close_detector()
            self.health = "READY"
        errors = 0
        while True:
            with self._cv:
                while not self._order and not self._stop:
                    self._cv.wait()
                if self._stop:
                    break
                image, frame = self._pending.pop(self._order.popleft())
            started = time.monotonic()
            try:
                r = self.detector.detect(image, frame)
            except Exception as exc:  # noqa: BLE001
                r = ObjectDetectionResult(frame, "ERROR", error=repr(exc)[:200])
            identity = self.identity or {}
            r = replace(r, frame=frame, inference_ms=(time.monotonic() - started) * 1000,
                        model_id=identity.get("model_id", identity.get("backend")),
                        model_sha256=identity.get("weights_sha256"),
                        boxes=r.boxes if r.status in ("OK", "EMPTY") else ())
            errors = 0 if r.status in ("OK", "EMPTY") else errors + 1
            with self._cv:
                self.stats.unknown_classes += r.unknown_classes
                self.stats.results[r.status] = self.stats.results.get(r.status, 0) + 1
                if len(self._results) == self.MAX_RESULTS:
                    self.stats.discarded_results += 1
                self._results.append(r)
            if errors >= self.max_errors:
                return self._fail(f"{errors} consecutive errors, last: {r.status} {r.error}")
        self._close_detector()

    def shutdown(self) -> None:
        """Returns at once. The worker thread closes the detector; a detector stuck in a call is cut off."""
        with self._cv:
            self._stop, self.health = True, "STOPPED"
            self._cv.notify()
        try:
            getattr(self.detector, "interrupt", lambda: None)()
        except Exception:  # noqa: BLE001
            logger.exception("Object detector interrupt")

    def summary(self) -> Dict[str, Any]:
        s = self.stats
        return {"health": self.health, "failure": self.failure, "identity": self.identity, "submitted": s.submitted,
                "replaced": s.replaced, "refused": s.refused, "results": dict(s.results),
                "discarded_results": s.discarded_results, "unknown_classes": s.unknown_classes}


def with_ground(result: ObjectDetectionResult, project: Callable[..., Tuple[float, float]]) -> ObjectDetectionResult:
    """Box centres on flat ground, from the pose recorded with the frame. No pose or no intersection: no position."""
    f, boxes = result.frame, []
    for b in result.boxes:
        pos = None
        if f.pose is not None:
            try:
                x, y = project((b.xyxy_px[0] + b.xyxy_px[2]) / 2, (b.xyxy_px[1] + b.xyxy_px[3]) / 2, f.width, f.height, f.pose)
                pos = (round(x, 2), round(y, 2))
            except ValueError:
                pos = None
        boxes.append(ObjectBox(b.class_id, b.class_name, b.confidence, b.xyxy_px, pos))
    return replace(result, boxes=tuple(boxes))
