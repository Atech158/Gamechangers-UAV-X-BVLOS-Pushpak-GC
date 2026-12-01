import json, sys
from collections import defaultdict
sys.path.insert(0,'scripts')
from p15_offline_model_check import iou
rows=json.load(open('/home/azureuser/grokbot_runs/pipeline/p15_offline_full.json'))
names=['survivor','wreckage','tent','supply_crate','signal_fire']
out=['\n## Subgroup recall (matched-score estimate)','', 'Recall is the fraction of ground-truth boxes whose best same-class prediction has IoU ≥ 0.3 and confidence at least the threshold. Unlike the tables above, this subgroup estimate does not enforce one-to-one matching. Altitude bands are half-open, in metres; box size is the longest side in source pixels.','', '| Size / mode | Split | Class | Subgroup | n | Recall 0.25 | Recall 0.10 | Recall 0.05 | Recall 0.01 |','|---|---|---|---|---:|---:|---:|---:|---:|']
for size in (640,960,1280):
 for tiled in (False, True):
  groups=defaultdict(list)
  for r in rows:
   if r['size']!=size or r['tiled']!=tiled: continue
   camera=r['camera'] or {}; pitch=camera.get('pitch_below_horizon_deg'); alt=camera.get('altitude_m')
   for cls,box in r['truths']:
    span=max(box[2]-box[0],box[3]-box[1]); score=max((p[1] for p in r['predictions'] if p[0]==cls and iou(p[2],box)>=.3),default=0)
    tags=[('nadir' if pitch>=85 else 'oblique') if pitch is not None else 'pitch unknown',next((f'{lo}–{hi} m' for lo,hi in ((15,20),(20,25),(25,35)) if alt is not None and lo<=alt<hi),'altitude other/unknown'),'<20 px' if span<20 else '20–50 px' if span<50 else '≥50 px']
    for tag in tags: groups[(r['split'],cls,tag)].append(score)
  for (split,cls,tag),scores in sorted(groups.items()):
   vals=' | '.join(f'{sum(s>=t for s in scores)/len(scores):.3f}' for t in (.25,.1,.05,.01))
   out.append(f'| {size} / {"tiles" if tiled else "full"} | {split} | {names[cls]} | {tag} | {len(scores)} | {vals} |')
with open('docs/P15_OFFLINE_MODEL_CHECK.md','a') as f: f.write('\n'.join(out)+'\n')
