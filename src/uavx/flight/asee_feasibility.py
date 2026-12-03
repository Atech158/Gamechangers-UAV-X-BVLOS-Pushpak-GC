#!/usr/bin/env python3
"""Offline ASEE deployment + first-rotation feasibility calculator (no sim).

Calibrated (RECORDED, lightsim 69ebdc1/efe138d telemetry):
  takeoff: launch_started -> armed +30 s, >=24 m at +40 s; cruise 5.0 m/s; descent 1.5 m/s.
Production gates modelled:
  - min 15 s between takeoffs (asee lock); fanout pad clearance 25 m (3D) during the climb window;
  - vertex conflict regions r=22 m around every lane/route vertex (3D, incl. climb columns):
    a UAV may enter a region only >=15 s after the previous user exited it (FIFO), predecessor >=32 m past;
  - individual deadline (production recovery_deadline + resource schedule): age + hover_wait + 1.35*est + 60 <= 900 s,
    est = return distance/5 + 60 (as logged in return_slack_detail), hover_wait = serial landing queue wait;
  - land gate: no armed/airborne UAV within 26 m (horizontal) of the landing pad; relaunch (instant recharge)
    blocks landings within 26 m while armed: [land+30, land+47] s and needs no peer within 25 m of its pad.
ASEE geometry: slots l_slots(-475) polyline GCS(-615,0)->(-470,0)->(-470,-475)->(470,-475), d_i=91.65+95 i;
launch route i=0: (-585,pad_y)->slot; i>=1: (-585,pad_y)->(-575,31)->(-435,31)->[(-435,y_i) | (-435,-440)->(x_i,-440)]->slot.
"""
import math

V = 5.0; TO_ARM = 30.0; TO_UP = 40.0; GAP = 15.0; PAD_R = 25.0; VR = 22.0; VGAP = 15.0; ALT = 25.0
LAND_SVC = 7.5 + 10.0 / 1.5 + 1.5   # mouth->pad approach + descent from 10 m + disarm confirm
RELAUNCH_EXIT = 7.0; LAND_R = 26.0
ENDUR_USABLE = 0.75 * 1200; OVERHEAD = 60.0; INFL = 1.35
EDGE_Y = 475.0

def polyline(y):
    return [(-615.0, 0.0), (-470.0, 0.0), (-470.0, y), (470.0, y), (470.0, 475.0)]

def at_arc(pts, d):
    for a, b in zip(pts, pts[1:]):
        L = math.dist(a, b)
        if d <= L:
            return (a[0] + (b[0]-a[0]) * d / L, a[1] + (b[1]-a[1]) * d / L)
        d -= L
    return pts[-1]

def slot(i):
    return at_arc(polyline(-EDGE_Y), 91.65 + 95.0 * i)

def route(i, pad):
    s = slot(i)
    if i == 0:
        return [pad, (-585.0, pad[1]), s]
    r = [pad, (-585.0, pad[1]), (-575.0, 31.0), (-435.0, 31.0)]
    if i <= 5:
        r += [(-435.0, s[1])]
    else:
        r += [(-435.0, -440.0)]
        if s[0] > -420:
            r += [(s[0], -440.0)]
    return r + [s]

def path_len(r):
    return sum(math.dist(a, b) for a, b in zip(r, r[1:]))

def ball_intervals(r, t0, P):
    """Times [enter, exit] while horizontal path r (from t0, speed V) is within VR of P. Returns list."""
    out = []; t = t0; inside = False; enter = None
    for a, b in zip(r, r[1:]):
        L = math.dist(a, b); n = max(1, int(L / 1.0))
        for k in range(n + 1):
            p = (a[0] + (b[0]-a[0]) * k / n, a[1] + (b[1]-a[1]) * k / n)
            tt = t + L * k / n / V
            ins = math.dist(p, P) < VR
            if ins and not inside: enter = tt; inside = True
            if not ins and inside: out.append((enter, tt)); inside = False
        t += L / V
    if inside: out.append((enter, t))
    return out

def deploy(order, pads):
    """order: launch sequence of aircraft indices; pads[i]: pad of aircraft i. Returns per-aircraft start, in-slot time."""
    vertices = set()
    for i in range(14):
        for p in route(i, pads[i])[1:-1]:
            vertices.add(p)
    vertices = sorted(vertices)
    used = {P: [] for P in vertices}   # list of (enter, exit)
    start = {}; arrive = {}; last_start = -1e9; climbs = []
    for i in order:
        pad = pads[i]
        s = max(0.0, last_start + GAP)
        for (j, sj) in climbs:
            if math.dist(pad, pads[j]) < PAD_R:
                s = max(s, sj + TO_UP)
        r = route(i, pad)
        holds = [0.0] * len(r)   # hold before leaving waypoint k
        for _ in range(60):
            changed = False
            # climb column: vertical at pad during [s+TO_ARM, s+TO_UP]; 3D distance to vertex at ALT
            for P in vertices:
                if math.dist(pad, P) < VR:
                    lo = s + TO_ARM
                    for (e, x) in used[P]:
                        if lo < x + VGAP and s + TO_UP > e - 1e-9:
                            s = x + VGAP - TO_ARM; changed = True
            t = s + TO_UP
            for k in range(len(r) - 1):
                t += holds[k]
                seg = [r[k], r[k+1]]
                delay = 0.0
                for P in vertices:
                    if math.dist(r[k], P) < VR:
                        continue   # already inside (entered earlier / climb column)
                    for (e, x) in ball_intervals(seg, t, P):
                        need = max([xx + VGAP for (ee, xx) in used[P]], default=-1e9)
                        delay = max(delay, need - e)
                if delay > 1e-6:
                    holds[k] += delay; changed = True
                    break
                t += math.dist(*seg) / V
            if not changed:
                break
        # commit intervals
        t = s + TO_UP
        for P in vertices:
            if math.dist(pad, P) < VR:
                used[P].append((s + TO_ARM, s + TO_UP))
        full = []
        for k in range(len(r) - 1):
            t += holds[k]
            for P in vertices:
                for (e, x) in ball_intervals([r[k], r[k+1]], t, P):
                    used[P].append((e, x))
            t += math.dist(r[k], r[k+1]) / V
        start[i] = s; arrive[i] = t; last_start = s
        climbs.append((i, s))
    # merge per-vertex intervals of the same aircraft are fine; FIFO approximation
    return start, arrive

def rotation(start, pads, R, distances=None):
    """First ASEE ordered rotation 0..13 starting at R; returns per-aircraft (land_done, energy_ok_margin)."""
    land_done = {}; prev_done = -1e9; occ = []   # (pad, until)
    margins = {}
    for i in range(14):
        travel = (91.65 + 95.0 * i) + 36.0
        if distances is not None:
            travel = max(travel, distances[i])
        arrive = R + travel / V
        ls = max(arrive, prev_done)
        for _ in range(20):
            moved = False
            for (p, a0, a1) in occ:   # relaunch armed+climbing window blocks landings within 26 m
                if math.dist(p, pads[i]) < LAND_R and ls < a1 and ls + LAND_SVC > a0:
                    ls = a1; moved = True
            if not moved:
                break
        done = ls + LAND_SVC
        land_done[i] = done; prev_done = done
        # relaunch clearance waits for this landing; pre-arm (30 s) does not block; armed climb + exit does
        # Policy: conflicting relaunches wait until queued landings have cleared.
        age = R - start[i]
        est = travel / V + 60.0                       # production estimate_s = distance/speed + 60
        hover_wait = max(0.0, ls - arrive)            # production queue term (entry_slack = margin - wait)
        margins[i] = ENDUR_USABLE - OVERHEAD - INFL * est - age - hover_wait
    return land_done, margins

def evaluate(order, pads):
    start, arrive = deploy(order, pads)
    T = max(arrive.values())
    lo, hi = T, T + 1200
    _, m = rotation(start, pads, lo)
    if min(m.values()) < 0:
        return dict(T=T, R_max=None, search_window=None, start=start, arrive=arrive, margins_at_T=m)
    while hi - lo > 0.5:
        mid = (lo + hi) / 2
        _, m2 = rotation(start, pads, mid)
        if min(m2.values()) >= 0: lo = mid
        else: hi = mid
    _, mT = rotation(start, pads, T)
    return dict(T=T, R_max=lo, search_window=lo - T, start=start, arrive=arrive, margins_at_T=mT)
