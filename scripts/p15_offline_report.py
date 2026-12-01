#!/usr/bin/env python3
"""Summarize the offline prediction archive without rerunning inference."""
import argparse
import json
import statistics
from pathlib import Path
from p15_offline_model_check import evaluate, iou

NAMES = ['survivor', 'wreckage', 'tent', 'supply_crate', 'signal_fire']
THRESHOLDS = (.25, .10, .05, .01)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('archive', type=Path)
    ap.add_argument('report', type=Path)
    args = ap.parse_args()
    rows = json.loads(args.archive.read_text())
    out = ['# P1.5 offline model check', '', 'Dataset only; IoU ≥ 0.3, confidence-ordered one-to-one matching within each image and class. Tiled predictions are combined without cross-tile NMS; duplicate tile detections count as false positives. Training exports may overlap; train counts are export-image counts, not independent samples.', '']
    for size in (640, 960, 1280):
        for tiled in (False, True):
            out += [f'## {size}, {"2×2 tiles" if tiled else "full frame"}', '', '| Split | Class | Ground truth | Threshold | TP | FP | Recall | Precision |', '|---|---|---:|---:|---:|---:|---:|---:|']
            for split in ('val', 'train'):
                selected = [r for r in rows if r['size']==size and r['tiled']==tiled and r['split']==split]
                for c, name in enumerate(NAMES):
                    for t in THRESHOLDS:
                        totals = [0, 0, 0]
                        for r in selected:
                            v = evaluate([p for p in r['predictions'] if p[0]==c], [g for g in r['truths'] if g[0]==c], t)
                            totals = [a+b for a,b in zip(totals,v)]
                        tp, fp, fn = totals
                        if tp+fn:
                            out.append(f'| {split} | {name} | {tp+fn} | {t:.2f} | {tp} | {fp} | {tp/(tp+fn):.3f} | {tp/(tp+fp):.3f} |' if tp+fp else f'| {split} | {name} | {tp+fn} | {t:.2f} | 0 | 0 | 0.000 | n/a |')
            out += ['', 'Matched ground-truth score distributions (best same-class IoU ≥ 0.3, 0 if none):', '', '| Split | Class | Group | n | Min | Median | Max |', '|---|---|---|---:|---:|---:|---:|']
            groups = {}
            for r in (x for x in rows if x['size']==size and x['tiled']==tiled):
                camera = r['camera'] or {}
                pitch = camera.get('pitch_below_horizon_deg')
                alt = camera.get('altitude_m')
                for cls, box in r['truths']:
                    score = max((p[1] for p in r['predictions'] if p[0]==cls and iou(p[2],box)>=.3), default=0)
                    span = max(box[2]-box[0],box[3]-box[1])
                    tags = ['all', ('nadir' if pitch>=85 else 'oblique') if pitch is not None else 'pitch unknown', next((f'{lo}–{hi} m' for lo,hi in ((15,20),(20,25),(25,35)) if lo <= alt < hi), 'altitude other/unknown') if alt is not None else 'altitude other/unknown', '<20 px' if span<20 else '20–50 px' if span<50 else '≥50 px']
                    for tag in tags:
                        groups.setdefault((r['split'],cls,tag),[]).append(score)
            for (split,c,tag), values in sorted(groups.items()):
                out.append(f'| {split} | {NAMES[c]} | {tag} | {len(values)} | {min(values):.3f} | {statistics.median(values):.3f} | {max(values):.3f} |')
            out.append('')
    out += ['## Outstanding', '', 'Downscale/crop experiment, saved Webots frame analysis and validation-only threshold selection are not included in this report. These results alone do not establish the cause of the Webots miss or authorize a flight configuration.', '']
    args.report.parent.mkdir(parents=True,exist_ok=True)
    args.report.write_text('\n'.join(out))

if __name__ == '__main__':
    main()
