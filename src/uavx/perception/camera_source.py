"""
Receives camera frames from scripts/uavsim_camera_bridge.py, which runs inside the UAVSim container. A background thread
reads the socket and keeps only the newest frames per vehicle, so a slow mission loop cannot back up the simulator.
"""

from __future__ import annotations

import json
import logging
import socket
import struct
import threading
from collections import deque
from typing import Deque, Dict, List, Optional

from uavx.perception.camera_pipeline import RawCameraFrame

logger = logging.getLogger(__name__)

MAX_HEADER_BYTES = 64 * 1024
MAX_FRAME_BYTES = 32 * 1024 * 1024


def encode_frame(frame: RawCameraFrame) -> bytes:
    """The bridge's wire format. Lives here too, for tests and replay of recorded frames."""
    header = json.dumps({"uav_id": frame.uav_id, "topic": frame.topic, "seq": frame.seq, "stamp_s": frame.stamp_s,
                         "frame_id": frame.frame_id, "width": frame.width, "height": frame.height,
                         "encoding": frame.encoding, "step": frame.step, "size": len(frame.data)}).encode()
    return struct.pack(">I", len(header)) + header + frame.data


class FrameReceiver:
    def __init__(self, host: str = "127.0.0.1", port: int = 15800, queue_per_uav: int = 8):
        self.host, self.port = host, int(port)
        self.queue_per_uav = int(queue_per_uav)
        if self.queue_per_uav < 1:
            raise ValueError("queue_per_uav must be positive")
        self._queues: Dict[str, Deque[RawCameraFrame]] = {}
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._server: Optional[socket.socket] = None
        self._threads: List[threading.Thread] = []
        self.frames_received = 0
        self.frames_dropped = 0
        self.protocol_errors = 0

    def start(self) -> None:
        self._server = socket.socket()
        self._server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._server.bind((self.host, self.port))
        self.port = self._server.getsockname()[1]
        self._server.listen(32)
        self._server.settimeout(0.5)
        thread = threading.Thread(target=self._accept_loop, name="camera-accept", daemon=True)
        thread.start()
        self._threads.append(thread)
        logger.info("Camera frame receiver listening on %s:%d", self.host, self.port)

    def stop(self) -> None:
        self._stop.set()
        if self._server is not None:
            self._server.close()
        for thread in self._threads:
            thread.join(timeout=2.0)

    def drain(self) -> List[RawCameraFrame]:
        """Every queued frame, oldest first per vehicle."""
        with self._lock:
            frames = [frame for queue in self._queues.values() for frame in queue]
            for queue in self._queues.values():
                queue.clear()
        return frames

    def _accept_loop(self) -> None:
        while not self._stop.is_set():
            try:
                conn, _ = self._server.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            conn.settimeout(1.0)
            # Reconnecting bridges must not leave one retained Thread per connection.
            self._threads = [thread for thread in self._threads if thread.is_alive()]
            thread = threading.Thread(target=self._read_loop, args=(conn,), name="camera-read", daemon=True)
            thread.start()
            self._threads.append(thread)

    def _recv_exact(self, conn: socket.socket, size: int) -> bytes:
        buffer = bytearray()
        while len(buffer) < size:
            if self._stop.is_set():
                raise ConnectionError("stopping")
            try:
                chunk = conn.recv(min(1 << 20, size - len(buffer)))
            except socket.timeout:
                continue
            if not chunk:
                raise ConnectionError("peer closed")
            buffer += chunk
        return bytes(buffer)

    def _read_loop(self, conn: socket.socket) -> None:
        with conn:
            while not self._stop.is_set():
                try:
                    header_len = struct.unpack(">I", self._recv_exact(conn, 4))[0]
                    if header_len > MAX_HEADER_BYTES:
                        raise ValueError(f"header of {header_len} bytes")
                    header = json.loads(self._recv_exact(conn, header_len))
                    size = int(header["size"])
                    if size > MAX_FRAME_BYTES:
                        raise ValueError(f"frame of {size} bytes")
                    data = self._recv_exact(conn, size)
                    frame = RawCameraFrame(str(header["uav_id"]), str(header["topic"]), int(header["seq"]),
                                           float(header["stamp_s"]), int(header["width"]), int(header["height"]),
                                           str(header["encoding"]), int(header["step"]), data,
                                           str(header.get("frame_id", "")))
                except ConnectionError:
                    return
                except (ValueError, KeyError, TypeError, struct.error) as exc:
                    # The stream cannot be resynchronised after a bad header: the bridge reconnects.
                    self.protocol_errors += 1
                    logger.warning("Camera bridge protocol error, dropping connection: %s", exc)
                    return
                with self._lock:
                    queue = self._queues.setdefault(frame.uav_id, deque(maxlen=self.queue_per_uav))
                    if len(queue) == queue.maxlen:
                        self.frames_dropped += 1
                    queue.append(frame)
                    self.frames_received += 1
