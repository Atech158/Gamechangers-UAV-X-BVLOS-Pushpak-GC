#!/usr/bin/env python3
"""Offline camera timing and deterministic queue simulation; no simulator or network."""
import math
import time
import cv2
import numpy as np
from uavx.perception.aruco_detector import ArUcoDetector
from uavx.perception.camera_pipeline import (CAMERA_HFOV_RAD, CameraPipeline, PoseHistory,
                                               RawCameraFrame, SimClockTracker)

rng = np.random.default_rng(42)
base = np.clip(rng.normal(95, 24, (480, 640, 3)), 0, 255).astype(np.uint8)
base[:, :, 1] = np.clip(base[:, :, 1].astype(int) + 30, 0, 255)
detector = ArUcoDetector(hfov_deg=math.degrees(CAMERA_HFOV_RAD), tuned_for_small_markers=True,
                         candidate_verification_enabled=False)
pipe = CameraPipeline(detector, PoseHistory(), SimClockTracker(), CAMERA_HFOV_RAD)
measurements = []
for channels, side in [(3, 0), (4, 0), (3, 18), (4, 41)]:
    image = base.copy()
    if side:
        image[210:210+side, 300:300+side] = 255
        marker = cv2.aruco.generateImageMarker(detector.dictionary, 0, side)
        image[210:210+side, 300:300+side] = marker[:, :, None]
    if channels == 4:
        image = cv2.cvtColor(image, cv2.COLOR_BGR2BGRA)
    data = image.tobytes()
    start = time.perf_counter()
    for i in range(10):
        frame = RawCameraFrame('uav', '/camera', i, float(i+1), 640, 480,
                               'bgra8' if channels == 4 else 'bgr8', 640*channels, data)
        pipe.process(frame)
    ms = (time.perf_counter()-start)*100
    measurements.append(ms)
    print(f'{channels} channels marker={side}px: {ms:.2f} ms/frame')
    pipe._last_stamp.clear()

# Discrete-event model: 14 simultaneous frames each 100 ms, one serial worker.
# Before: unbounded FIFO drained each tick. After: newest per UAV, 50 ms
# budget checked between frames, receiver cap 8, 50 ms inter-tick sleep.
def simulate(cost, bounded, duration=10.0):
    arrival = 0.0
    now = 0.0
    queues = [[] for _ in range(14)]
    processed = max_backlog = 0
    max_tick = 0.0
    while now < duration:
        while arrival <= now:
            for q in queues:
                q.append(arrival)
                if bounded and len(q) > 8:
                    q.pop(0)
            arrival += .1
        max_backlog = max(max_backlog, sum(map(len, queues)))
        if bounded:
            work = [q[-1] for q in queues if q]
        else:
            work = [x for q in queues for x in q]
        for q in queues:
            q.clear()
        count = min(len(work), math.ceil(.05 / cost)) if bounded else len(work)
        tick = count * cost
        processed += count
        max_tick = max(max_tick, tick)
        now += tick + .05
    return processed / duration, max_backlog, max_tick * 1000
cost = sum(measurements) / len(measurements) / 1000
for bounded in (False, True):
    rate, backlog, tick = simulate(cost, bounded)
    print(f'{"after" if bounded else "before"}: {rate:.1f} events/s, max backlog {backlog}, max tick {tick:.1f} ms (model)')
