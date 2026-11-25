#!/usr/bin/env python3
"""
Runs the five-class model for uavx.perception.objects.SidecarObjectDetector, in an interpreter that has ultralytics.
stdin: {"id","w","h"} line then w*h*3 raw BGR bytes. stdout: one JSON line per frame. Ends when stdin closes.
"""
import argparse
import hashlib
import json
import os
import sys


def main():
    ap = argparse.ArgumentParser()
    for a, t in (("weights", str), ("sha256", str), ("conf", float), ("iou", float), ("threads", int)):
        ap.add_argument("--" + a, type=t, required=True)
    a = ap.parse_args()
    reply = os.fdopen(os.dup(1), "w", buffering=1)
    os.dup2(2, 1)                                 # library prints must never mix with answers
    os.nice(10)
    with open(a.weights, "rb") as fh:
        if hashlib.sha256(fh.read()).hexdigest() != a.sha256:
            return 3
    os.environ["YOLO_OFFLINE"] = "true"
    import numpy as np
    import torch
    torch.set_num_threads(a.threads)
    from ultralytics import YOLO
    model = YOLO(a.weights, task="detect")
    model.predict(np.zeros((480, 640, 3), np.uint8), imgsz=640, conf=a.conf, iou=a.iou, device="cpu", verbose=False)
    reply.write(json.dumps({"names": {str(k): v for k, v in model.names.items()}}) + "\n")
    stdin = sys.stdin.buffer
    while True:
        line = stdin.readline()
        if not line:
            return 0
        h = json.loads(line)
        data = stdin.read(h["w"] * h["h"] * 3)
        if len(data) != h["w"] * h["h"] * 3:
            return 0
        try:
            img = np.frombuffer(data, np.uint8).reshape(h["h"], h["w"], 3)
            b = model.predict(img, imgsz=640, conf=a.conf, iou=a.iou, device="cpu", verbose=False)[0].boxes
            ans = {"id": h["id"], "boxes": [[int(c), float(s), [float(v) for v in x]]
                                            for c, s, x in zip(b.cls.tolist(), b.conf.tolist(), b.xyxy.tolist())]}
        except Exception as exc:  # noqa: BLE001
            ans = {"id": h["id"], "error": repr(exc)}
        reply.write(json.dumps(ans) + "\n")


if __name__ == "__main__":
    sys.exit(main())
