"""Static geometry check of the EXPERIMENTAL variant against the original meshes (no simulator).
usage: python3 verify_envelopes.py <original gimbal_small_3d dir> <variant model.sdf>
Reports per link: vertex coverage by the box union (must be 100%), box-union volume vs mesh AABB volume,
largest overshoot of the boxes beyond the mesh (max distance from sampled box-surface points to the nearest mesh vertex),
and the worst-case lowest point in the Iris frame over the commanded joint ranges (mesh vs boxes; leg tips at -0.195 m)."""
import math, re, sys, json
import xml.etree.ElementTree as ET
import numpy as np
ORIG, VAR = sys.argv[1], sys.argv[2]
def verts(f):
    s = open(f).read(); geo = re.search(r'<geometry id="([^"]+)".*?</geometry>', s, re.S).group(0)
    v = re.search(r'<float_array id="[^"]*positions-array" count="\d+">([^<]*)</float_array>', geo).group(1)
    return np.array([float(x) for x in v.split()]).reshape(-1, 3)
model = ET.parse(VAR).getroot().find('model')
boxes = {}
for l in model.findall('link'):
    for c in l.findall('collision'):
        b = c.find('geometry/box')
        if b is not None and c.get('name').split('_')[0] in ('yaw', 'roll', 'pitch'):
            p = [float(x) for x in c.findtext('pose').split()][:3]; s = [float(x) for x in b.findtext('size').split()]
            boxes.setdefault(c.get('name').split('_')[0], []).append((np.array(p), np.array(s)))
mesh = {'yaw': 'yaw_arm.dae', 'roll': 'roll_arm.dae', 'pitch': 'camera_enclosure.dae'}
def rot(axis, a):
    axis = np.asarray(axis, float); axis /= np.linalg.norm(axis); x, y, z = axis; c, s = math.cos(a), math.sin(a); C = 1 - c
    return np.array([[c+x*x*C, x*y*C-z*s, x*z*C+y*s], [y*x*C+z*s, c+y*y*C, y*z*C-x*s], [z*x*C-y*s, z*y*C+x*s, c+z*z*C]])
Rm = rot([0, 0, 1], math.radians(90)) @ rot([1, 0, 0], math.radians(90)); Tm = np.array([0, -0.01, -0.124923])
J = {'yaw': ([0, 1, 0], np.array([0.0105, 0.065, -0.002])), 'roll': ([0, 0, 1], np.array([0.0099, 0.002, -0.05])),
     'pitch': ([1, 0, 0], np.array([0.045, 0.0021, 0.0199]))}
def place(link, P, y, r, p):
    for j, a in (('pitch', p), ('roll', r), ('yaw', y)):
        if (j == 'pitch' and link == 'pitch') or (j == 'roll' and link in ('pitch', 'roll')) or j == 'yaw':
            R = rot(J[j][0], a); P = (P - J[j][1]) @ R.T + J[j][1]
    return P @ Rm.T + Tm
def corners(c, s): return np.array([c + np.array([a, b, d]) * s / 2 for a in (-1, 1) for b in (-1, 1) for d in (-1, 1)])
def surface_samples(c, s, n=12):
    g = np.linspace(-0.5, 0.5, n); pts = []
    for ax in range(3):
        for sign in (-0.5, 0.5):
            for u in g:
                for v in g:
                    q = np.zeros(3); q[ax] = sign; o = [i for i in range(3) if i != ax]; q[o[0]] = u; q[o[1]] = v
                    pts.append(c + q * s)
    return np.array(pts)
res = {}
Y = np.radians(np.linspace(-160, 160, 33)); Rr = np.radians(np.linspace(-30, 30, 7)); Pp = np.radians(np.linspace(-135, 45, 19))
for k, f in mesh.items():
    V = verts(f"{ORIG}/meshes/{f}")
    inside = np.zeros(len(V), bool)
    for c, s in boxes[k]:
        inside |= np.all(np.abs(V - c) <= s / 2 + 1e-9, axis=1)
    S = np.vstack([surface_samples(c, s) for c, s in boxes[k]])
    # overshoot: distance from box surface samples to nearest mesh vertex (chunked)
    d = np.min(np.stack([np.linalg.norm(S - v, axis=1) for v in V[::3]], 1), 1)
    aabb = V.max(0) - V.min(0)
    C = np.vstack([corners(c, s) for c, s in boxes[k]]); Vs = V[::7]
    lo_mesh = lo_box = 9.0
    for y in Y:
        for r in Rr:
            for p in Pp:
                lo_mesh = min(lo_mesh, place(k, Vs, y, r, p)[:, 2].min()); lo_box = min(lo_box, place(k, C, y, r, p)[:, 2].min())
    res[k] = {"vertices": int(len(V)), "vertex_coverage_pct": round(100 * inside.mean(), 3),
              "boxes": len(boxes[k]), "box_union_volume_cm3_upper_bound": round(sum(float(np.prod(s)) for _, s in boxes[k]) * 1e6, 1),
              "mesh_aabb_volume_cm3": round(float(np.prod(aabb)) * 1e6, 1),
              "max_box_overshoot_beyond_mesh_mm": round(float(d.max()) * 1000, 1),
              "median_box_overshoot_mm": round(float(np.median(d)) * 1000, 1),
              "lowest_point_iris_frame_mesh_m": round(float(lo_mesh), 4), "lowest_point_iris_frame_boxes_m": round(float(lo_box), 4),
              "ground_clearance_boxes_mm": round((lo_box + 0.195) * 1000, 1)}
print(json.dumps(res, indent=1))
