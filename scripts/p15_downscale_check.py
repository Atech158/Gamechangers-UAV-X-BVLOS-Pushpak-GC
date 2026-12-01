#!/usr/bin/env python3
"""Offline validation nadir crop/background experiment; no mission or scene data."""
import ast, json, math, os, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
os.environ.setdefault('YOLO_OFFLINE', 'true')
os.environ.setdefault('YOLO_CONFIG_DIR', '/tmp/yolo-p15')
import cv2
import numpy as np
import torch
from ultralytics import YOLO
# Read the P1.5 runtime default without importing the mission's PyYAML dependency.
def runtime_hfov():
    tree = ast.parse((Path(__file__).resolve().parents[1] / 'src/uavx/config.py').read_text())
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'PerceptionConfig')
    value = next(n.value for n in cls.body if isinstance(n, ast.AnnAssign) and isinstance(n.target, ast.Name) and n.target.id == 'hfov_deg')
    return math.radians(ast.literal_eval(value))

CAMERA_HFOV_RAD = runtime_hfov()

ARCHIVE = Path('/home/azureuser/grokbot_runs/pipeline/p15_offline_full.json')
OUT = Path('/home/azureuser/grokbot_runs/pipeline/p15_downscale_results.json')

def main():
    torch.set_num_threads(3)
    model = YOLO('/home/azureuser/uavx-artifacts/models/m001/best.pt')
    rows = []
    records = json.loads(ARCHIVE.read_text())
    for r in records:
        cam = r.get('camera') or {}
        if r['split'] != 'val' or r['size'] != 640 or r['tiled'] or cam.get('pitch_below_horizon_deg', 0) < 85:
            continue
        img = cv2.imread(r['image'])
        for cls, box in r['truths']:
            if cls not in (1, 2): continue
            x1,y1,x2,y2 = (round(x) for x in box)
            crop = img[y1:y2, x1:x2].copy()
            if min(crop.shape[:2]) < 4: continue
            # GrabCut is approximate: crop-edge ground, shadows, and thin pieces may be misclassified.
            mask = np.zeros(crop.shape[:2], np.uint8)
            cv2.grabCut(crop, mask, (1, 1, crop.shape[1]-2, crop.shape[0]-2), None, None, 5, cv2.GC_INIT_WITH_RECT)
            alpha = np.isin(mask, [cv2.GC_FGD, cv2.GC_PR_FGD]).astype(np.uint8)
            # Remove original target from the textured background before pasting at frame center.
            removal = np.zeros(img.shape[:2], np.uint8); removal[y1:y2, x1:x2] = 255
            clean = cv2.inpaint(img, removal, 5, cv2.INPAINT_TELEA)
            for alt in (15,20,25):
                # P1.5 defaults: 640x480, HFOV 2 radians; dataset manifests give its per-image camera.
                scale = cam['altitude_m']/alt * math.tan(cam['hfov_rad']/2)/math.tan(CAMERA_HFOV_RAD/2) * 640/img.shape[1]
                w,h = max(1,round(crop.shape[1]*scale)),max(1,round(crop.shape[0]*scale))
                patch=cv2.resize(crop,(w,h),interpolation=cv2.INTER_AREA if scale<1 else cv2.INTER_LINEAR)
                a=cv2.resize(alpha,(w,h),interpolation=cv2.INTER_NEAREST).astype(bool)
                for background in ('original','green'):
                    canvas = clean.copy() if background == 'original' else np.full((480,640,3), (85,111,88), np.uint8)
                    xx,yy=(640-w)//2,(480-h)//2
                    roi=canvas[yy:yy+h,xx:xx+w]; roi[a]=patch[a]
                    for size in (640,960):
                        pred=model.predict(canvas,imgsz=size,conf=.001,iou=.7,device='cpu',verbose=False)[0]
                        def overlap(b):
                            inter=max(0,min(b[2],xx+w)-max(b[0],xx))*max(0,min(b[3],yy+h)-max(b[1],yy))
                            union=max(0,b[2]-b[0])*max(0,b[3]-b[1])+w*h-inter
                            return inter/union if union else 0
                        scores=[float(s) for c,s,b in zip(pred.boxes.cls.tolist(),pred.boxes.conf.tolist(),pred.boxes.xyxy.tolist()) if int(c)==cls and overlap(b)>=.3]
                        rows.append(dict(image=r['image'],cls=cls,alt=alt,background=background,imgsz=size,box_px=[w,h],score=max(scores,default=0)))
    OUT.write_text(json.dumps(rows,indent=2))
    for cls in (1,2):
      for alt in (15,20,25):
       for size in (640,960):
        print(cls,alt,size,[(bg,round(max((x['score'] for x in rows if x['cls']==cls and x['alt']==alt and x['imgsz']==size and x['background']==bg),default=0),4)) for bg in ('original','green')],flush=True)
    print('evaluations',len(rows), 'saved', OUT)
if __name__=='__main__': main()
