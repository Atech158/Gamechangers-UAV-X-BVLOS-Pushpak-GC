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
import time


def retain_boxes(boxes, conf, survivor_conf):
    """Keep the model's score; apply the lower floor only to survivor predictions."""
    return [box for box in boxes if box[1] >= (survivor_conf if box[0] == 0 else conf)]


def letterbox_geometry(h, w, imgsz):
    """Ultralytics' own letterbox convention (scale-then-centre-pad to a square imgsz), computed independently so a
    diagnostic frame can be mapped back to the original pixels without touching ultralytics internals. Pure
    arithmetic: no model, no I/O; safe to unit test."""
    scale = min(imgsz / h, imgsz / w)
    new_w, new_h = round(w * scale), round(h * scale)
    pad_w, pad_h = (imgsz - new_w) / 2.0, (imgsz - new_h) / 2.0
    return {"scale": scale, "new_unpad": [new_w, new_h], "pad": [pad_w, pad_h]}


def _boxes_with_scores(result):
    """[class, conf, xyxy] for every box in an ultralytics Results, whatever the confidence floor used to get it."""
    b = result.boxes
    return [[int(c), float(s), [float(v) for v in x]] for c, s, x in zip(b.cls.tolist(), b.conf.tolist(), b.xyxy.tolist())]


def diag_raw_proposals(model, img, diag_low_conf, iou, imgsz=640):
    """P1.5 DETECTOR-04 diagnosis: all proposals at a very low floor, before the production class filter, with
    class-agnostic NMS both off (today's per-class NMS) and on. Two extra forward passes -- ultralytics has no
    public hook to reuse the production pass's raw logits -- gated entirely behind --diag-low-conf, so a run
    without it never pays this cost."""
    t0 = time.monotonic()
    nms_off = model.predict(img, imgsz=imgsz, conf=diag_low_conf, iou=iou, agnostic_nms=False, device="cpu",
                            verbose=False)[0]
    nms_on = model.predict(img, imgsz=imgsz, conf=diag_low_conf, iou=iou, agnostic_nms=True, device="cpu",
                           verbose=False)[0]
    h, w = img.shape[:2]
    return {
        "low_conf": diag_low_conf,
        "imgsz": imgsz,
        "orig_shape": [h, w],
        "letterbox": letterbox_geometry(h, w, imgsz),
        "latency_ms": round((time.monotonic() - t0) * 1e3, 1),
        "nms_off": _boxes_with_scores(nms_off),
        "nms_on": _boxes_with_scores(nms_on),
    }


def main():
    ap = argparse.ArgumentParser()
    for a, t in (("weights", str), ("sha256", str), ("conf", float), ("iou", float), ("threads", int)):
        ap.add_argument("--" + a, type=t, required=True)
    ap.add_argument("--survivor-conf", type=float, default=None)
    ap.add_argument("--imgsz", type=int, default=640)
    # P1.5 DETECTOR-04 diagnosis only (perception/diag.py); None (default) never runs the extra passes below,
    # even if a request line asks for them.
    ap.add_argument("--diag-low-conf", type=float, default=None)
    a = ap.parse_args()
    if a.survivor_conf is None:
        a.survivor_conf = a.conf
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
    model.predict(np.zeros((480, 640, 3), np.uint8), imgsz=a.imgsz, conf=a.survivor_conf, iou=a.iou, device="cpu", verbose=False)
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
            result = model.predict(img, imgsz=a.imgsz, conf=a.survivor_conf, iou=a.iou, device="cpu", verbose=False)[0]
            boxes = _boxes_with_scores(result)
            ans = {"id": h["id"], "boxes": retain_boxes(boxes, a.conf, a.survivor_conf)}
            # Diagnostic only, and only when both this process was started with a floor AND this specific frame
            # asked for it; the production "boxes" above are computed identically either way.
            if h.get("diag") and a.diag_low_conf is not None:
                ans["diag"] = diag_raw_proposals(model, img, a.diag_low_conf, a.iou, imgsz=a.imgsz)
        except Exception as exc:  # noqa: BLE001
            ans = {"id": h["id"], "error": repr(exc)}
        reply.write(json.dumps(ans) + "\n")


if __name__ == "__main__":
    sys.exit(main())
