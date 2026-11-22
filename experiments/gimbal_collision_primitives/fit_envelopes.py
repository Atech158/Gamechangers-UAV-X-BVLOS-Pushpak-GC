"""Fit primitive envelopes to gimbal_small_3d collision meshes (read-only analysis of asset files)."""
import re, json, sys, math
import numpy as np
M = sys.argv[1]
def verts(f):
    s = open(f).read()
    geo = re.search(r'<geometry id="([^"]+)".*?</geometry>', s, re.S).group(0)
    v = re.search(r'<float_array id="[^"]*positions-array" count="\d+">([^<]*)</float_array>', geo).group(1)
    return np.array([float(x) for x in v.split()]).reshape(-1, 3)
def aabb(P):
    mn, mx = P.min(0), P.max(0); return (mx + mn) / 2, mx - mn
def kmeans2(P, axis_split=None, it=50):
    # split along the principal axis, then refine with 2-means
    c = P.mean(0); w, V = np.linalg.eigh(np.cov((P - c).T)); a = V[:, -1]
    t = (P - c) @ a; lab = (t > np.median(t)).astype(int)
    for _ in range(it):
        cs = [P[lab == k].mean(0) for k in (0, 1)]
        new = np.argmin(np.stack([((P - ck) ** 2).sum(1) for ck in cs], 1), 1)
        if (new == lab).all(): break
        lab = new
    return [P[lab == k] for k in (0, 1)]
# rotation for mount pose rpy (deg) 90 0 90, SDF extrinsic XYZ (R = Rz*Ry*Rx)
def rpy(r, p, y):
    r, p, y = map(math.radians, (r, p, y))
    Rx = np.array([[1,0,0],[0,math.cos(r),-math.sin(r)],[0,math.sin(r),math.cos(r)]])
    Ry = np.array([[math.cos(p),0,math.sin(p)],[0,1,0],[-math.sin(p),0,math.cos(p)]])
    Rz = np.array([[math.cos(y),-math.sin(y),0],[math.sin(y),math.cos(y),0],[0,0,1]])
    return Rz @ Ry @ Rx
R = rpy(90, 0, 90); T = np.array([0, -0.01, -0.124923])
def to_iris(P): return P @ R.T + T
out = {}
for name, f in [("yaw", "yaw_arm.dae"), ("roll", "roll_arm.dae"), ("pitch", "camera_enclosure.dae"), ("base", "base_plate.dae")]:
    P = verts(f"{M}/{f}")
    c, s = aabb(P)
    parts = []
    for Q in kmeans2(P):
        cc, ss = aabb(Q); parts.append({"center": cc.round(4).tolist(), "size": ss.round(4).tolist(), "n": int(len(Q))})
    two_vol = sum(np.prod(p["size"]) for p in parts)
    Pi = to_iris(P)
    out[name] = {"verts": int(len(P)), "aabb_center": c.round(4).tolist(), "aabb_size": s.round(4).tolist(),
                 "aabb_vol_cm3": round(float(np.prod(s)) * 1e6, 1), "two_box": parts, "two_box_vol_cm3": round(two_vol * 1e6, 1),
                 "min_z_in_iris_frame_at_zero_joints": round(float(Pi[:, 2].min()), 4)}
# corners of single boxes in iris frame (zero joint angles)
for k, d in out.items():
    c, s = np.array(d["aabb_center"]), np.array(d["aabb_size"])
    corners = np.array([[c[0]+sx*s[0]/2, c[1]+sy*s[1]/2, c[2]+sz*s[2]/2] for sx in (-1,1) for sy in (-1,1) for sz in (-1,1)])
    d["box_min_z_in_iris_frame_at_zero_joints"] = round(float(to_iris(corners)[:, 2].min()), 4)
print(json.dumps(out, indent=1))
