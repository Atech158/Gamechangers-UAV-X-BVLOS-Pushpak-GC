#!/usr/bin/env python3
"""Offline dataset-only evaluation; never import into mission runtime.

Outputs per-image predictions and ground truth so that matching and calibration are auditable.
"""
import argparse
import json
import os
from pathlib import Path

os.environ.setdefault('YOLO_OFFLINE', 'true')
os.environ.setdefault('YOLO_CONFIG_DIR', '/tmp/yolo-p15')

import cv2
import torch
from ultralytics import YOLO


def iou(a, b):
    intersection = max(0, min(a[2], b[2])-max(a[0], b[0])) * max(0, min(a[3], b[3])-max(a[1], b[1]))
    union = (a[2]-a[0])*(a[3]-a[1])+(b[2]-b[0])*(b[3]-b[1])-intersection
    return intersection / union if union > 0 else 0


def evaluate(predictions, truths, threshold):
    """Greedy confidence-ordered one-to-one matching, independently for each class."""
    used = set()
    tp = fp = 0
    for cls, score, box in sorted(predictions, key=lambda p: -p[1]):
        if score < threshold:
            continue
        choices = [(iou(box, gt[1]), i) for i, gt in enumerate(truths) if gt[0] == cls and i not in used]
        overlap, index = max(choices, default=(0, -1))
        if overlap >= .3:
            used.add(index)
            tp += 1
        else:
            fp += 1
    return tp, fp, len(truths)-len(used)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dataset', type=Path, default=Path('/home/azureuser/uavx-dataset-generator/datasets'))
    ap.add_argument('--weights', default='/home/azureuser/uavx-artifacts/models/m001/best.pt')
    ap.add_argument('--output', type=Path, required=True)
    ap.add_argument('--threads', type=int, default=3)
    a = ap.parse_args()
    torch.set_num_threads(a.threads)
    model = YOLO(a.weights, task='detect')
    cameras = {}
    for manifest in sorted(a.dataset.glob('batch_*/manifest.json')):
        for item in json.loads(manifest.read_text())['images']:
            cameras[Path(item['file']).name] = item.get('camera', {})
    root = a.dataset / 'uavx_yolo'
    records = []
    for splitdir in sorted(root.glob('*/images/*')):
        split = splitdir.name
        for image_path in sorted(splitdir.glob('*.png')):
            label_path = image_path.parent.parent.parent / 'labels' / split / (image_path.stem + '.txt')
            image = cv2.imread(str(image_path))
            if image is None:
                raise RuntimeError(f'Unreadable image {image_path}')
            h, w = image.shape[:2]
            truths = []
            if label_path.exists():
                for line in label_path.read_text().splitlines():
                    c, x, y, bw, bh = map(float, line.split())
                    x, y, bw, bh = x*w, y*h, bw*w, bh*h
                    truths.append([int(c), [x-bw/2, y-bh/2, x+bw/2, y+bh/2]])
            if split != 'val' and not any(c in (1, 2) for c, _ in truths):
                continue
            for size in (640, 960, 1280):
                for tiled in (False, True):
                    tiles = [(image, 0, 0)] if not tiled else [(image[y0:y1, x0:x1], x0, y0) for y0, y1 in ((0,h//2),(h//2,h)) for x0,x1 in ((0,w//2),(w//2,w))]
                    preds = []
                    for tile, x0, y0 in tiles:
                        result = model.predict(tile, imgsz=size, conf=.001, iou=.7, device='cpu', verbose=False)[0]
                        for cls, score, box in zip(result.boxes.cls.tolist(), result.boxes.conf.tolist(), result.boxes.xyxy.tolist()):
                            preds.append([int(cls), float(score), [box[0]+x0, box[1]+y0, box[2]+x0, box[3]+y0]])
                    records.append(dict(image=str(image_path), split=split, camera=cameras.get(image_path.name), size=size, tiled=tiled, truths=truths, predictions=preds))
            print(image_path, flush=True)
    a.output.parent.mkdir(parents=True, exist_ok=True)
    a.output.write_text(json.dumps(records))
    print(f'Wrote {len(records)} evaluations to {a.output}', flush=True)


if __name__ == '__main__':
    main()
