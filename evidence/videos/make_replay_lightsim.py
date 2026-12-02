#!/usr/bin/env python3
"""Build an HTML mission replay and an MP4 from RECORDED fleet telemetry (no synthetic data).
Usage: make_replay.py <mission_dir> <out_prefix> <title> [extent xmin,xmax,ymin,ymax]"""
import csv, glob, json, os, sys, subprocess, shutil
md, outp, title = sys.argv[1], sys.argv[2], sys.argv[3]
extent = [float(v) for v in sys.argv[4].split(",")] if len(sys.argv) > 4 else None
tracks = {}
t0 = None
for f in sorted(glob.glob(os.path.join(md, "fleet_telemetry", "telemetry_*.csv"))):
    rows = []
    last = -1e9
    for r in csv.DictReader(open(f)):
        try:
            t = float(r["wall_epoch_s"]); x = float(r["enu_x_m"]); y = float(r["enu_y_m"])
        except (ValueError, KeyError):
            continue
        if "NO_POSITION" in (r.get("validity") or ""):
            continue
        if x == 0.0 and y == 0.0:
            continue  # pre-fix placeholder origin rows (not a real position)
        if t - last < 1.0:
            continue
        last = t
        rows.append([round(t, 2), round(x, 2), round(y, 2), round(float(r["rel_alt_m"] or 0), 1),
                     r.get("vehicle_phase", ""), float(r.get("battery_effective_pct") or 0)])
    if rows:
        v = os.path.basename(f)[len("telemetry_"):-4]
        tracks[v.replace("ardupilot_iris_gimbal_", "UAV")] = rows
        t0 = rows[0][0] if t0 is None else min(t0, rows[0][0])
for v in tracks:
    for r in tracks[v]:
        r[0] = round(r[0] - t0, 2)
tmax = max(r[0] for v in tracks for r in tracks[v])
data = {"title": title, "source": os.path.abspath(md), "extent": extent, "tracks": tracks, "tmax": tmax, "t0_epoch": t0}
html = """<!doctype html><html><head><meta charset="utf-8"><title>%TITLE%</title>
<style>body{font-family:sans-serif;background:#111;color:#eee;margin:10px}canvas{background:#1d2a1d;border:1px solid #444}
#info{font-size:13px;white-space:pre}</style></head><body><h3>%TITLE%</h3>
<div>Replay of recorded fleet telemetry (wall clock, 1 Hz samples). Source: <code>%SRC%</code></div>
<canvas id="c" width="1100" height="700"></canvas><br>
<button id="p">Play/Pause</button> speed <select id="s"><option>1</option><option>5</option><option selected>10</option><option>30</option></select>
<input id="r" type="range" min="0" max="1000" value="0" style="width:600px"> <span id="t"></span>
<div id="info"></div>
<script>const D=%DATA%;
const c=document.getElementById('c'),g=c.getContext('2d');let xs=[],ys=[];
for(const v in D.tracks)for(const r of D.tracks[v]){xs.push(r[1]);ys.push(r[2]);}
if(D.extent){xs.push(D.extent[0],D.extent[1]);ys.push(D.extent[2],D.extent[3]);}
let x0=Math.min(...xs)-20,x1=Math.max(...xs)+20,y0=Math.min(...ys)-20,y1=Math.max(...ys)+20;
const sc=Math.min(c.width/(x1-x0),c.height/(y1-y0));const X=x=>(x-x0)*sc,Y=y=>c.height-(y-y0)*sc;
const col=i=>`hsl(${i*36},80%,60%)`;let t=0,play=false;
function at(rows,t){let lo=0,hi=rows.length-1;if(t<=rows[0][0])return rows[0];while(lo<hi){const m=(lo+hi+1)>>1;if(rows[m][0]<=t)lo=m;else hi=m-1;}return rows[lo];}
function draw(){g.clearRect(0,0,c.width,c.height);
 if(D.extent){g.strokeStyle='#ff0';g.setLineDash([6,4]);g.strokeRect(X(D.extent[0]),Y(D.extent[3]),(D.extent[1]-D.extent[0])*sc,(D.extent[3]-D.extent[2])*sc);g.setLineDash([]);}
 let i=0,info='';for(const v in D.tracks){const rows=D.tracks[v];g.strokeStyle=col(i);g.globalAlpha=0.5;g.beginPath();let first=true;
  for(const r of rows){if(r[0]>t)break;if(first){g.moveTo(X(r[1]),Y(r[2]));first=false}else g.lineTo(X(r[1]),Y(r[2]));}g.stroke();g.globalAlpha=1;
  const r=at(rows,t);g.fillStyle=col(i);g.beginPath();g.arc(X(r[1]),Y(r[2]),5,0,7);g.fill();g.fillText(v,X(r[1])+6,Y(r[2])-6);
  info+=`${v.padEnd(6)} x=${r[1].toFixed(1).padStart(8)} y=${r[2].toFixed(1).padStart(8)} alt=${r[3].toFixed(1).padStart(5)} m  batt=${r[5].toFixed(1).padStart(5)}%  ${r[4]}\\n`;i++;}
 document.getElementById('t').textContent=`t=${t.toFixed(0)} s / ${D.tmax.toFixed(0)} s`;document.getElementById('info').textContent=info;
 document.getElementById('r').value=Math.round(1000*t/D.tmax);}
document.getElementById('p').onclick=()=>play=!play;document.getElementById('r').oninput=e=>{t=D.tmax*e.target.value/1000;draw();};
let last=performance.now();function loop(n){const dt=(n-last)/1000;last=n;if(play){t=Math.min(D.tmax,t+dt*+document.getElementById('s').value);}draw();requestAnimationFrame(loop);}requestAnimationFrame(loop);
</script></body></html>"""
html = html.replace("%TITLE%", title).replace("%SRC%", data["source"]).replace("%DATA%", json.dumps(data, separators=(",", ":")))
open(outp + ".html", "w").write(html)
print("HTML", outp + ".html", "tracks", len(tracks), "tmax", tmax)
# video: matplotlib frames -> ffmpeg (10x speed, 2 s of mission per frame at 5 fps)
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
fr = outp + "_frames"; shutil.rmtree(fr, ignore_errors=True); os.makedirs(fr)
allx = [r[1] for v in tracks for r in tracks[v]] + ([extent[0], extent[1]] if extent else [])
ally = [r[2] for v in tracks for r in tracks[v]] + ([extent[2], extent[3]] if extent else [])
def at(rows, t):
    best = rows[0]
    for r in rows:
        if r[0] > t: break
        best = r
    return best
step = 2.0; n = int(tmax / step) + 1
for k in range(n):
    t = k * step
    fig, ax = plt.subplots(figsize=(12.8, 7.2), dpi=100)
    ax.set_facecolor("#1d2a1d"); fig.patch.set_facecolor("#111")
    if extent:
        ax.add_patch(plt.Rectangle((extent[0], extent[2]), extent[1]-extent[0], extent[3]-extent[2], fill=False, ec="yellow", ls="--"))
    for i, (v, rows) in enumerate(tracks.items()):
        past = [r for r in rows if r[0] <= t] or rows[:1]
        c = plt.cm.tab10(i % 10)
        ax.plot([r[1] for r in past], [r[2] for r in past], color=c, alpha=0.5, lw=1)
        r = at(rows, t)
        ax.plot(r[1], r[2], "o", color=c); ax.text(r[1]+3, r[2]+3, f"{v} {r[3]:.0f}m {r[5]:.0f}%", color=c, fontsize=7)
    ax.set_xlim(min(allx)-20, max(allx)+20); ax.set_ylim(min(ally)-20, max(ally)+20); ax.set_aspect("equal")
    ax.tick_params(colors="#ccc"); ax.set_xlabel("ENU x (m)", color="#ccc"); ax.set_ylabel("ENU y (m)", color="#ccc")
    ax.set_title(title.replace(" | ", "\n", 2) + f"\nt={t:.0f}s / {tmax:.0f}s simulated s (OFFLINE SYNTHETIC lightsim telemetry)", color="#eee", fontsize=9)
    fig.savefig(f"{fr}/f{k:05d}.png", facecolor=fig.get_facecolor()); plt.close(fig)
subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", "5", "-i", f"{fr}/f%05d.png", "-c:v", "libx264", "-pix_fmt", "yuv420p",
                "-vf", "scale=1280:720", outp + ".mp4"], check=True)
shutil.rmtree(fr)
print("MP4", outp + ".mp4", "frames", n)
