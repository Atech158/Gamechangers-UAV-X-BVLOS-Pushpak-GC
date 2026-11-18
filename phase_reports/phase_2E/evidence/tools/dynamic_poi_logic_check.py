import json, random, sys
sys.path.insert(0,'/workspace/uavsim')
from uavsim.world import TargetSpec, place_rois, ROI_AT_START, ROI_APPEAR_WINDOW_S, marker_offset_m, DEFAULT_ROI_TYPES
from uavsim import manifest as M
import inspect
roi={'mission_extent':[-250,250,-250,250],'trees':[]}
N=2000; at_start={1:0,2:0,3:0}; last=[]; lo=1e9; hi=0; repro=True
# throwaway seeds, used by no run: this checks the official logic and reveals nothing about any layout
for seed in range(10_000_000,10_000_000+N):
    spec=TargetSpec(roi_count=10,roi_seed=seed,roi_staggered=True)
    r=place_rois(roi,spec); a=sorted(x.appear_s for x in r)
    r2=place_rois(roi,TargetSpec(roi_count=10,roi_seed=seed,roi_staggered=True))
    repro=repro and [x.appear_s for x in r]==[x.appear_s for x in r2]
    n=sum(v==0 for v in a); at_start[n]+=1; last.append(a[-1]); late=[v for v in a if v>0]; lo=min(lo,min(late)); hi=max(hi,max(late))
print(json.dumps({'seeds_checked':N,'sites_at_start_counts':at_start,'all_last_site_at_1800':all(v==1800.0 for v in last),'earliest_late_s':lo,'latest_s':hi,'reproducible_from_seed':repro,'window':ROI_APPEAR_WINDOW_S,'at_start_range':ROI_AT_START}))
print('manifest.build source mentions appear_s:', 'appear_s' in inspect.getsource(M.build), '; ground_truth._roi mentions it:', 'appear_s' in inspect.getsource(M._roi))
print('_roi called only from:', [n for n,f in inspect.getmembers(M,inspect.isfunction) if '_roi(' in inspect.getsource(f) and n!='_roi'])
# Test-only scenario: seed 1308 with explicit open-ground positions. Expected plates, for scoring AFTER the run.
pos=[(-318,-18),(-318,-6),(-318,6),(-318,18),(-304,-18),(-304,-6),(-304,6),(-304,18),(-290,-6),(-290,6)]
r=place_rois({'mission_extent':[-250,250,-250,250],'trees':[]},TargetSpec(roi_count=10,roi_seed=1308,roi_positions=[[x,y,0.0] for x,y in pos],roi_staggered=True))
print(json.dumps([{'marker':x.aruco_id,'type':x.type,'plate_enu':[round(x.marker_x,2),round(x.marker_y,2)],'appear_s':x.appear_s} for x in r]))
