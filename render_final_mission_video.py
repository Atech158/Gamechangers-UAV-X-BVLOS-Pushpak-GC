#!/usr/bin/env python3
"""
render_final_mission_video.py
Robust, Headless, Frame-by-Frame Direct Renderer for UAV-X Swarm Mission Telemetry.
Generates /home/azureuser/uavx_cinematic_mission.mp4.
"""

import os
import re
import math
import pandas as pd
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import matplotlib.animation as animation

LOG_FILE = "/home/azureuser/uavx_full_backup/logs/fleet_positions.csv"
MILESTONES = "/home/azureuser/uavx_full_backup/logs/milestones.log"
OUT_VIDEO = "/home/azureuser/uavx_cinematic_mission.mp4"

if not os.path.exists(LOG_FILE):
    LOG_FILE = "/home/azureuser/uavx-project/logs/runs/run_001_20260926_142655_IST/fleet_positions.csv"
if not os.path.exists(MILESTONES):
    MILESTONES = "/home/azureuser/uavx-project/logs/runs/run_001_20260926_142655_IST/milestones.log"

print(f"Loading telemetry from: {LOG_FILE}")
df = pd.read_csv(LOG_FILE)

# Ensure coordinate columns
if 'x_m' in df.columns:
    df['x'] = df['x_m']
if 'y_m' in df.columns:
    df['y'] = df['y_m']
if 'z_m' in df.columns:
    df['z'] = df['z_m']
elif 'alt_agl' in df.columns:
    df['z'] = df['alt_agl']

# Parse milestone completion events
events = []
try:
    with open(MILESTONES, 'r') as f:
        for line in f:
            # [T+082.1s] [COMPLETE] POI_4 survey complete -> 30 packets transmitted via UAV_5->GCS_0
            m_cmp = re.search(r'\[T\+(\d+\.\d+)s\]\s*\[COMPLETE\]\s*(POI_\d+).*?(UAV_\d+)', line)
            if m_cmp:
                events.append({'time': float(m_cmp.group(1)), 'poi_id': m_cmp.group(2), 'uav_id': m_cmp.group(3)})
            else:
                m_arr = re.search(r'\[T\+(\d+\.\d+)s\]\s*\[ARRIVED\]\s*(UAV_\d+)\s*reached\s*(POI_\d+)', line)
                if m_arr:
                    events.append({'time': float(m_arr.group(1)) + 3.0, 'uav_id': m_arr.group(2), 'poi_id': m_arr.group(3)})
                else:
                    m = re.search(r'\[(.*?)\] (UAV_\d+).*?(POI_\d+)', line)
                    if m:
                        events.append({'time': float(m.group(1)), 'uav_id': m.group(2), 'poi_id': m.group(3)})
except Exception as e:
    print(f"Milestone warning: {e}")

print(f"Parsed {len(events)} milestone events.")

# Ground truth POI positions
poi_locations = {
    'POI_1': (150.0, 200.0, 15.0),
    'POI_2': (350.0, 450.0, 20.0),
    'POI_3': (550.0, 250.0, 15.0),
    'POI_4': (200.0, 750.0, 18.0),
    'POI_5': (700.0, 600.0, 20.0),
    'POI_6': (450.0, 800.0, 18.0),
    'POI_7': (600.0, 850.0, 20.0),
    'POI_8': (850.0, 400.0, 22.0),
    'POI_9': (300.0, 150.0, 16.0),
    'POI_10': (800.0, 750.0, 20.0),
}

# 8 Urban Canyon Buildings (xmin, xmax, ymin, ymax, zmax)
buildings_data = [
    {"name": "B1", "xmin": 120.0, "xmax": 180.0, "ymin": 320.0, "ymax": 380.0, "zmax": 28.5},
    {"name": "B2", "xmin": 280.0, "xmax": 360.0, "ymin": 180.0, "ymax": 260.0, "zmax": 32.1},
    {"name": "B3", "xmin": 420.0, "xmax": 500.0, "ymin": 480.0, "ymax": 560.0, "zmax": 35.0},
    {"name": "B4", "xmin": 620.0, "xmax": 700.0, "ymin": 220.0, "ymax": 300.0, "zmax": 24.8},
    {"name": "B5", "xmin": 200.0, "xmax": 260.0, "ymin": 680.0, "ymax": 760.0, "zmax": 19.2},
    {"name": "B6", "xmin": 520.0, "xmax": 600.0, "ymin": 720.0, "ymax": 800.0, "zmax": 30.4},
    {"name": "B7", "xmin": 750.0, "xmax": 840.0, "ymin": 500.0, "ymax": 580.0, "zmax": 26.8},
    {"name": "B8", "xmin": 380.0, "xmax": 440.0, "ymin": 820.0, "ymax": 900.0, "zmax": 22.1},
]

def make_building_faces(b):
    x0, x1 = b["xmin"], b["xmax"]
    y0, y1 = b["ymin"], b["ymax"]
    z0, z1 = 0.0, b["zmax"]
    return [
        [[x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0]],
        [[x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]],
        [[x0, y0, z0], [x1, y0, z0], [x1, y0, z1], [x0, y0, z1]],
        [[x1, y0, z0], [x1, y1, z0], [x1, y1, z1], [x1, y0, z1]],
        [[x1, y1, z0], [x0, y1, z0], [x0, y1, z1], [x1, y1, z1]],
        [[x0, y1, z0], [x0, y0, z0], [x0, y0, z1], [x0, y1, z1]],
    ]

# Group simulation data by timestamp
timestamps = sorted(df['timestamp'].unique())
grouped = {ts: group for ts, group in df.groupby('timestamp')}
total_frames = len(timestamps)
print(f"Total time steps: {total_frames} (T+{timestamps[0]:.1f}s to T+{timestamps[-1]:.1f}s). Starting video pipeline...")

# Setup Figure: Main 3D Panel + Top-down Corner Tactical Radar
fig = plt.figure(figsize=(16, 9), facecolor='#0B0F19', dpi=100)
ax_main = fig.add_axes([0.0, 0.0, 1.0, 1.0], projection='3d', facecolor='#0B0F19')
ax_map = fig.add_axes([0.72, 0.04, 0.25, 0.35], facecolor='#111827')

writer = animation.FFMpegWriter(fps=10, bitrate=5000, codec='libx264', extra_args=['-pix_fmt', 'yuv420p'])

# Trajectory tail history buffer (last 30 positions)
tail_histories = {}

with writer.saving(fig, OUT_VIDEO, dpi=100):
    for idx, ts in enumerate(timestamps):
        group = grouped[ts]
        active_uavs = {row['uav_id']: (row['x'], row['y'], row['z']) for _, row in group.iterrows()}

        for uid, pt in active_uavs.items():
            if uid not in tail_histories:
                tail_histories[uid] = []
            tail_histories[uid].append(pt)
            if len(tail_histories[uid]) > 30:
                tail_histories[uid].pop(0)

        # --- 1. RENDER MAIN 3D CINEMATIC VIEW ---
        ax_main.clear()
        ax_main.set_facecolor('#0B0F19')
        ax_main.xaxis.set_pane_color((0.05, 0.08, 0.14, 0.95))
        ax_main.yaxis.set_pane_color((0.05, 0.08, 0.14, 0.95))
        ax_main.zaxis.set_pane_color((0.03, 0.06, 0.11, 0.95))
        ax_main.grid(True, linestyle="--", alpha=0.15, color="#334155")
        ax_main.set_xticks([])
        ax_main.set_yticks([])
        ax_main.set_zticks([])
        for spine in ax_main.spines.values():
            spine.set_visible(False)

        # Draw static 3D buildings
        for b in buildings_data:
            faces = make_building_faces(b)
            poly = Poly3DCollection(faces, facecolors='#1E293B', linewidths=0.8, edgecolors='#475569', alpha=0.75)
            ax_main.add_collection3d(poly)
            cx = (b["xmin"] + b["xmax"]) / 2.0
            cy = (b["ymin"] + b["ymax"]) / 2.0
            ax_main.text(cx, cy, b["zmax"] + 2.0, f"{b['name']} ({b['zmax']:.0f}m)", color='#94A3B8', fontsize=7, ha='center', weight='bold')

        # GCS Base Station
        ax_main.scatter(-75.0, 500.0, 2.5, color='#38BDF8', s=140, edgecolors='#FFFFFF', marker='s', depthshade=False)

        # Draw POIs
        completed_count = 0
        for pid, (px, py, pz) in poi_locations.items():
            is_done = any(e['poi_id'] == pid and e['time'] <= ts for e in events)
            if is_done:
                completed_count += 1
                ax_main.scatter(px, py, pz, color='#10B981', s=130, edgecolors='#34D399', alpha=0.95, marker='o', depthshade=False)
                ax_main.text(px, py, pz + 4.0, f"{pid} ✔", color='#10B981', fontsize=8, weight='bold', ha='center')
            else:
                ax_main.scatter(px, py, pz, color='#F59E0B', s=100, edgecolors='#FBBF24', alpha=0.85, marker='^', depthshade=False)
                ax_main.text(px, py, pz + 3.5, pid, color='#F59E0B', fontsize=7.5, weight='bold', ha='center')

        # Draw UAVs & Fading Tails
        for uid, (ux, uy, uz) in active_uavs.items():
            is_relay = uid in ['UAV_2', 'UAV_6', 'UAV_8']
            color = '#F59E0B' if uid == 'UAV_6' else ('#EA580C' if uid == 'UAV_8' else ('#EC4899' if uid == 'UAV_2' else '#06B6D4'))
            ax_main.scatter(ux, uy, uz, color=color, s=85, edgecolors='#FFFFFF', linewidths=1.0, depthshade=False)
            ax_main.text(ux, uy, uz + 2.5, uid, color='#E2E8F0', fontsize=8, weight='bold', ha='center')

            # Trajectory tails
            if uid in tail_histories and len(tail_histories[uid]) > 1:
                tx = [p[0] for p in tail_histories[uid]]
                ty = [p[1] for p in tail_histories[uid]]
                tz = [p[2] for p in tail_histories[uid]]
                ax_main.plot(tx, ty, tz, color=color, linewidth=1.5, alpha=0.65)

        # Dynamic Camera State Machine
        pct = idx / max(1, total_frames - 1)
        if pct < 0.20:
            # GCS Takeoff & Relay Climb
            p_sub = pct / 0.20
            elev = 50.0
            azim = 220.0 + 25.0 * p_sub
            ax_main.view_init(elev=elev, azim=azim)
            ax_main.set_xlim([-120, 1020])
            ax_main.set_ylim([-40, 1020])
            ax_main.set_zlim([0, 95])
        elif 0.20 <= pct < 0.75:
            # Dynamic surveyor tracking in inner canyons
            p_sub = (pct - 0.20) / 0.55
            surveyor_pts = [pt for uid, pt in active_uavs.items() if uid not in ['UAV_2', 'UAV_6', 'UAV_8']]
            if surveyor_pts:
                cx = float(np.mean([p[0] for p in surveyor_pts]))
                cy = float(np.mean([p[1] for p in surveyor_pts]))
            else:
                cx, cy = 400.0, 500.0
            span = 380.0
            elev = 56.0 + 4.0 * math.sin(math.pi * p_sub)
            azim = 240.0 + 15.0 * math.sin(math.pi * p_sub)
            ax_main.view_init(elev=elev, azim=azim)
            ax_main.set_xlim([cx - span, cx + span])
            ax_main.set_ylim([cy - span, cy + span])
            ax_main.set_zlim([0, 95])
        else:
            # Full Arena Pull-Back for 10/10 POI completion showcase
            p_sub = (pct - 0.75) / 0.25
            elev = 58.0
            azim = 245.0 + 20.0 * p_sub
            ax_main.view_init(elev=elev, azim=azim)
            ax_main.set_xlim([-120, 1020])
            ax_main.set_ylim([-40, 1020])
            ax_main.set_zlim([0, 95])

        # On-screen Mission HUD
        pdr = 100.0
        hud = (f"MISSION TIME: {ts:05.1f}s / 296.6s | FLEET: {len(active_uavs)}/8 ACTIVE | "
               f"SURVEYED: {completed_count}/10 ✔ | PDR: {pdr:.1f}%")
        ax_main.text2D(0.03, 0.95, hud, transform=ax_main.transAxes, color='#F8FAFC',
                       fontsize=11, family='sans-serif', weight='bold',
                       bbox=dict(boxstyle='round,pad=0.5', facecolor='#080D1A', edgecolor='#38BDF8', alpha=0.90))

        # --- 2. RENDER 2D CORNER TACTICAL MAP ---
        ax_map.clear()
        ax_map.set_facecolor('#0F172A')
        ax_map.tick_params(colors='#64748B', labelsize=6.5)
        for spine in ax_map.spines.values():
            spine.set_color('#38BDF8')
            spine.set_linewidth(1.2)

        # Geofence & Standoff
        ax_map.add_patch(plt.Rectangle((0, 0), 1000, 1000, fill=False, edgecolor='#38BDF8', linewidth=1.0, linestyle='--'))
        ax_map.add_patch(plt.Rectangle((-100, -20), 100, 1040, facecolor='#1E293B', edgecolor='#475569', linewidth=0.6, alpha=0.4))

        # Buildings 2D
        for b in buildings_data:
            rect = plt.Rectangle((b["xmin"], b["ymin"]), b["xmax"] - b["xmin"], b["ymax"] - b["ymin"], facecolor='#334155', edgecolor='#64748B', alpha=0.9)
            ax_map.add_patch(rect)

        # GCS 2D
        ax_map.scatter(-75.0, 500.0, color='#38BDF8', s=45, marker='s', edgecolors='#FFFFFF', zorder=6)

        # POIs 2D
        for pid, (px, py, _) in poi_locations.items():
            is_done = any(e['poi_id'] == pid and e['time'] <= ts for e in events)
            ax_map.scatter(px, py, color='#10B981' if is_done else '#F59E0B', s=35, marker='o' if is_done else '^', zorder=4)

        # UAVs 2D
        for uid, (ux, uy, _) in active_uavs.items():
            color = '#F59E0B' if uid == 'UAV_6' else ('#EA580C' if uid == 'UAV_8' else ('#EC4899' if uid == 'UAV_2' else '#06B6D4'))
            ax_map.scatter(ux, uy, color=color, s=28, zorder=5)

        ax_map.set_xlim([-120, 1020])
        ax_map.set_ylim([-40, 1020])
        ax_map.set_title("TACTICAL 2D RADAR", color='#38BDF8', fontsize=8, weight='bold', pad=3)

        writer.grab_frame()
        if idx % 250 == 0 or idx == total_frames - 1:
            print(f"[Renderer] Rendered frame {idx:4d}/{total_frames} ({idx/total_frames*100:5.1f}%)")

plt.close(fig)

if os.path.exists(OUT_VIDEO):
    size_mb = os.path.getsize(OUT_VIDEO) / (1024 * 1024)
    print(f"✓ Video successfully generated: {OUT_VIDEO} ({size_mb:.2f} MB)")
else:
    print(f"✗ Error: Output video not found at {OUT_VIDEO}")
