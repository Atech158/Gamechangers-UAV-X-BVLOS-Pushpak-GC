#!/usr/bin/env python3
"""
Runs the five-class model for uavx.perception.objects.SidecarObjectDetector, in an interpreter that has ultralytics.
stdin: {"id","w","h"} line then w*h*3 raw BGR bytes. stdout: one JSON line per frame. Ends when stdin closes.
"""
import argparse
import ctypes
import hashlib
import json
import multiprocessing
import os
import queue
import signal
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


def diag_raw_proposals(model, img, diag_low_conf, iou, imgsz=640, device="cpu"):
    """Read the five-class model head before NMS in the diagnostic process."""
    t0 = time.monotonic()
    import torch
    model.predict(img, imgsz=imgsz, conf=diag_low_conf, iou=iou, device=device, verbose=False)
    predictor = model.predictor
    tensor = predictor.preprocess([img])
    with torch.inference_mode():
        output = predictor.model(tensor)
    raw = output[0] if isinstance(output, (list, tuple)) else output
    raw = raw[0].detach().cpu().numpy()
    if raw.ndim != 2 or raw.shape[0] != 9:
        raise ValueError(f"unexpected five-class model output: {raw.shape}")
    proposals = raw[:, raw[4:9].max(axis=0) >= diag_low_conf].T
    h, w = img.shape[:2]
    network_h, network_w = tensor.shape[-2:]
    scale = min(network_h / h, network_w / w)
    new_w, new_h = round(w * scale), round(h * scale)
    return {
        "low_conf": diag_low_conf,
        "imgsz": imgsz,
        "orig_shape": [h, w],
        "letterbox": {"scale": scale, "new_unpad": [new_w, new_h],
                      "pad": [(network_w - new_w) / 2, (network_h - new_h) / 2]},
        "latency_ms": round((time.monotonic() - t0) * 1e3, 1),
        "network_shape": list(tensor.shape[-2:]),
        "box_format": "xywh_network_pixels",
        "proposals": proposals.tolist(),
    }


def _diag_worker(q, path, weights, floor, iou, imgsz, device):
    # The detector owner terminates the sidecar on shutdown. Do not leave an
    # orphaned inference process competing with subsequent flights.
    parent = os.getppid()
    ctypes.CDLL(None, use_errno=True).prctl(1, signal.SIGTERM)
    if os.getppid() != parent:
        return
    import numpy as np
    import torch
    from ultralytics import YOLO
    os.nice(10)
    torch.set_num_threads(1)
    model = YOLO(weights, task="detect")
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "a", encoding="utf-8") as out:
        while True:
            item = q.get()
            if item is None:
                return
            frame_id, w, h, data = item
            try:
                img = np.frombuffer(data, np.uint8).reshape(h, w, 3)
                record = {"frame_id": frame_id, "raw": diag_raw_proposals(model, img, floor, iou, imgsz, device)}
            except Exception as exc:
                record = {"frame_id": frame_id, "error": repr(exc)}
            out.write(json.dumps(record) + "\n")
            out.flush()


def offer_diag(q, item, dropped):
    try:
        q.put_nowait(item)
        return dropped
    except Exception:  # diagnostics must not fail a production detection
        return dropped + 1


def process_frame(model, img, header, data, conf, survivor_conf, iou, imgsz, diag_queue, dropped, device="cpu"):
    result = model.predict(img, imgsz=imgsz, conf=survivor_conf, iou=iou, device=device, verbose=False)[0]
    ans = {"id": header["id"], "boxes": retain_boxes(_boxes_with_scores(result), conf, survivor_conf)}
    if header.get("diag"):
        before = dropped
        dropped = (offer_diag(diag_queue, (header["id"], header["w"], header["h"], data), dropped)
                   if diag_queue is not None else dropped + 1)
        ans["diag_queue"] = {"dropped_total": dropped, "dropped": dropped != before}
    return ans, dropped


def retain_boxes(boxes, conf, survivor_conf):
    """Keep the model's score; apply the lower floor only to survivor predictions."""
    return [box for box in boxes if box[1] >= (survivor_conf if box[0] == 0 else conf)]


def main():
    ap = argparse.ArgumentParser()
    for a, t in (("weights", str), ("sha256", str), ("conf", float), ("iou", float), ("threads", int)):
        ap.add_argument("--" + a, type=t, required=True)
    ap.add_argument("--survivor-conf", type=float, default=None)
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--device", type=str.lower, choices=("cpu", "cuda"), default="cpu")
    # P1.5 DETECTOR-04 diagnosis only (perception/diag.py); None (default) never runs the extra passes below,
    # even if a request line asks for them.
    ap.add_argument("--diag-low-conf", type=float, default=None)
    ap.add_argument("--diag-output", default=None)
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
    model.predict(np.zeros((480, 640, 3), np.uint8), imgsz=a.imgsz, conf=a.survivor_conf, iou=a.iou, device=a.device, verbose=False)
    reply.write(json.dumps({"names": {str(k): v for k, v in model.names.items()}}) + "\n")
    diag_queue = None
    dropped = 0
    if a.diag_low_conf is not None and a.diag_output:
        try:
            ctx = multiprocessing.get_context("spawn")
            diag_queue = ctx.Queue(maxsize=2)
            worker = ctx.Process(target=_diag_worker, args=(diag_queue, a.diag_output, a.weights,
                                 a.diag_low_conf, a.iou, a.imgsz, a.device), daemon=True)
            worker.start()
        except Exception as exc:  # diagnostics must not prevent production startup
            print(f"diagnostic worker unavailable: {exc!r}", file=sys.stderr)
            diag_queue = None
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
            ans, dropped = process_frame(model, img, h, data, a.conf, a.survivor_conf,
                                         a.iou, a.imgsz, diag_queue, dropped, a.device)
        except Exception as exc:  # noqa: BLE001
            ans = {"id": h["id"], "error": repr(exc)}
        reply.write(json.dumps(ans) + "\n")


if __name__ == "__main__":
    sys.exit(main())
