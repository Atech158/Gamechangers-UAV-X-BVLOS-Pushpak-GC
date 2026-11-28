#!/usr/bin/env python3
"""OFFLINE SCORER ANALYSIS ONLY: reads seeded scene coordinates; never use in flight."""
import csv
import json
import math
from pathlib import Path

SCENE = Path('/home/azureuser/uavx-wt-1km-webots/webots/scene/pushpak_test_scene.json')
BASE = Path('/home/azureuser/grokbot_runs/pipeline/logs')
FILES = {'03': BASE/'p15_detector_03/evidence/mission/fleet_telemetry/telemetry_ardupilot_iris_gimbal_0.csv',
         '04': BASE/'p15_detector_04/evidence_flight/mission/fleet_telemetry/telemetry_ardupilot_iris_gimbal_0.csv'}
# Approximate ground extents; not detector bounding boxes.
SITES = [('survivor', .8), ('wreckage', 3.2), ('tent', 2.5), ('crate', 2.5), ('signal_fire', 1.9)]

def main():
    scene = json.loads(SCENE.read_text())
    models = {m['name']: m for m in scene['models']}
    lines = ['# P1.5 offline footprint analysis', '', 'Scorer-only seeded coordinates; never used by runtime. Assumes flat ground, level nadir camera, HFOV 114°, square pixels, 640×480, and uses reported relative altitude as AGL. The telemetry CSV has no heading or gimbal attitude, and is not a camera-frame log. Image orientation and exact frame counts cannot be recovered. The table gives orientation-independent guaranteed/possible sample counts; possible counts are upper bounds, not observed visibility. Interpolation is linear at 1 s within SEARCH samples, only across gaps ≤ 5 s; samples are not frames. Sizes are estimated ground-plane diameters; raised parts and projection/occlusion change apparent sizes.', '', '| Run | Prop | SEARCH samples (interpolated) | centre guaranteed / possible | full extent guaranteed / possible | closest (m) | edge margin at closest, bounds (px) | diameter at closest (px) | off-nadir at closest (°) |', '|---|---|---:|---:|---:|---:|---:|---:|---:|']
    fx = 320 / math.tan(math.radians(57))
    for run, path in FILES.items():
        with path.open() as f:
            rows = [r for r in csv.DictReader(f) if r['fleet_phase'] == 'SEARCH' and r['enu_x_m'] and r['enu_y_m'] and r['rel_alt_m'] and float(r['rel_alt_m']) > 0]
        points = []
        for a,b in zip(rows,rows[1:]):
            ta,tb=float(a['mono_s']),float(b['mono_s'])
            if not 0 < tb-ta <= 5: continue
            for t in range(math.ceil(ta), math.ceil(tb)):
                k=(t-ta)/(tb-ta)
                points.append(tuple(float(a[key])*(1-k)+float(b[key])*k for key in ('enu_x_m','enu_y_m','rel_alt_m')))
        for i,(name,radius) in enumerate(SITES):
            sx,sy=models[f'site_{i}']['pose'][:2]
            vals=[]
            for x,y,z in points:
                d=math.hypot(x-sx,y-sy); rho=fx*d/z; rp=fx*radius/z
                # For unknown rotation, min edge margin ranges from 240-rho to
                # min(320, 240) at centre, with max calculated over orientations.
                upper=min(320-rho/math.sqrt(2),240-rho/math.sqrt(2), 240) if rho else 240
                # exact maximum min(320-rho*cos(t),240-rho*sin(t)) over first quadrant
                upper=max(min(320-rho*math.cos(t*math.pi/1800),240-rho*math.sin(t*math.pi/1800)) for t in range(901))
                vals.append((d,240-rho,upper,rp,math.degrees(math.atan2(d,z)),z))
            if not vals: continue
            closest=min(vals,key=lambda v:v[0]); d,lo,hi,rp,angle,z=closest
            cg=sum(v[1]>=0 for v in vals); cp=sum(v[2]>=0 for v in vals)
            fg=sum(v[1]>=v[3] for v in vals); fp=sum(v[2]>=v[3] for v in vals)
            lines.append(f'| {run} | {name} | {len(vals)} | {cg} / {cp} | {fg} / {fp} | {d:.1f} | {lo:.1f} to {hi:.1f} | {2*rp:.1f} | {angle:.1f} |')
    lines += ['', 'At 20 m, a 2 m ground-plane object spans about %.1f pixels; this supports the small-object concern, but does not establish model failure. The bounds identify whether clipping is geometrically unavoidable or impossible at sampled/interpolated positions; they cannot establish actual clipping without heading, gimbal and frame timestamps. Visible centre/full extent also does not prove the object was rendered, unobscured, sampled, or processed.' % (fx*2/20), '']
    Path('/tmp/p15_footprint_analysis.md').write_text('\n'.join(lines))

if __name__ == '__main__': main()
