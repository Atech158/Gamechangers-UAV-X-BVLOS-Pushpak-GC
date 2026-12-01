#!/usr/bin/env python3
"""Offline M001 replay. Archived marker JPEGs are not raw mission frames."""
import argparse
import csv
import json
from pathlib import Path


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('frames', type=Path)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--jsonl', type=Path, help='Join diagnostic metadata by frame ID')
    p.add_argument('--weights', default='/home/azureuser/uavx-artifacts/models/m001/best.pt')
    args = p.parse_args()
    try:
        import cv2
        from ultralytics import YOLO
    except ImportError as e:
        p.error(f'Use a Python interpreter with ultralytics and OpenCV: {e}')
    if args.frames.is_dir() and (args.frames / 'frames').is_dir():
        if args.jsonl is None and (args.frames / 'diag.jsonl').is_file():
            args.jsonl = args.frames / 'diag.jsonl'
        args.frames = args.frames / 'frames'
    metadata = {}
    if args.jsonl:
        with args.jsonl.open() as source:
            for line in source:
                record = json.loads(line)
                if record.get('frame_id') is not None:
                    metadata[str(record['frame_id'])] = record
    paths = sorted(x for x in args.frames.rglob('*') if x.suffix.lower() in ('.jpg', '.jpeg', '.png'))
    if not paths:
        p.error('No images found')
    args.out.mkdir(parents=True, exist_ok=True)
    model = YOLO(args.weights, task='detect')
    rows, thumbnails = [], []
    for path in paths:
        img = cv2.imread(str(path))
        if img is None:
            raise ValueError(f'Cannot read {path}')
        h, w = img.shape[:2]
        for size in (640, 960, 1280, 'tiles'):
            pieces = [(img, 0, 0)]
            if size == 'tiles':
                tw, th = int(w * .6), int(h * .6)
                pieces = [(img[y:y+th, x:x+tw], x, y) for y in (0, h-th) for x in (0, w-tw)]
            for conf in (.01, .05, .10, .25):
                boxes = []
                for piece, ox, oy in pieces:
                    result = model.predict(piece, imgsz=640 if size == 'tiles' else size, conf=conf, iou=.7, device='cpu', verbose=False)[0]
                    for b in result.boxes:
                        x1, y1, x2, y2 = b.xyxy[0].tolist()
                        boxes.append((int(b.cls[0]), float(b.conf[0]), [x1+ox, y1+oy, x2+ox, y2+oy]))
                # Tile overlap can produce duplicate boxes; counts are raw per-tile counts.
                for c, name in model.names.items():
                    scores = [b[1] for b in boxes if b[0] == c]
                    rows.append(dict(frame=str(path), mode=size, conf=conf, class_name=name,
                                     count=len(scores), max_score=max(scores, default=0),
                                     diag_metadata=json.dumps(metadata.get(path.stem)) if metadata else ""))
                if size == 640 and conf == .01:
                    annotated = img.copy()
                    for c, score, xyxy in boxes:
                        x1,y1,x2,y2 = map(int, xyxy)
                        cv2.rectangle(annotated, (x1,y1), (x2,y2), (0,255,0), 1)
                        cv2.putText(annotated, f'{model.names[c]} {score:.2f}', (x1,max(12,y1)), cv2.FONT_HERSHEY_SIMPLEX,.4,(0,255,0),1)
                    cv2.putText(annotated, path.name[:45], (4, h-5), cv2.FONT_HERSHEY_SIMPLEX,.35,(255,255,255),1)
                    thumbnails.append(cv2.resize(annotated, (320,240)))
    with (args.out/'summary.csv').open('w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=rows[0].keys()); writer.writeheader(); writer.writerows(rows)
    (args.out/'summary.json').write_text(json.dumps(rows, indent=2))
    import numpy as np
    blank = np.zeros_like(thumbnails[0])
    lines = [np.hstack((thumbnails[i], thumbnails[i+1] if i+1 < len(thumbnails) else blank)) for i in range(0,len(thumbnails),2)]
    cv2.imwrite(str(args.out/'contact_sheet.jpg'), np.vstack(lines))
    print(f'{len(paths)} frames, {len(rows)} rows -> {args.out}')


if __name__ == '__main__':
    main()
