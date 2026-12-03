"""Offline evaluation from sampled observations; never changes mission decisions."""
import html
import json
import math
from itertools import combinations


def evaluate(ticks, events, vehicles, cfg, termination, error):
    names = [v['name'] for v in vehicles]
    launched = set(); mins = {n: None for n in names}; battery = 100.; alt = 0.
    closest = None; violations = []; starts = {}; deadline_overruns = set()
    pads={v['name']:v['spawn']['enu'] for v in vehicles}; flying=set()
    for tick in ticks:
        t = tick['t']; states = tick['uavs']; airborne = []
        for s in states:
            n = s['id']; battery = min(battery, s['battery']); alt = max(alt, s['z'])
            if s['armed'] or s['in_air'] or s['z'] > .5:
                launched.add(n); airborne.append(s)
                if n not in flying: starts[n]=t; flying.add(n)
                fence = cfg.safety.geofence
                if not (fence.min_x_m <= s['x'] <= fence.max_x_m and fence.min_y_m <= s['y'] <= fence.max_y_m and fence.min_alt_m <= s['z'] <= fence.max_alt_m):
                    violations.append({'t':t,'vehicle':n})
                p=pads[n]; recovery=math.dist((s['x'],s['y'],s['z']),(p[0],p[1],0.))/min(5.,cfg.l_chain.max_speed_mps)+60.
                margin=cfg.safety.battery.uav_max_flight_time_s*(1-max(.25,cfg.safety.battery.critical_rth_percent/100))-60-cfg.l_chain.recovery_inflation*recovery-(t-starts[n])
                mins[n]=margin if mins[n] is None else min(mins[n], margin)
                if margin < 0: deadline_overruns.add(n)
            else: flying.discard(n)
        for a,b in combinations(airborne,2):
            d=math.dist((a['x'],a['y'],a['z']), (b['x'],b['y'],b['z']))
            if closest is None or d < closest['distance_m']:
                closest={'distance_m':d,'t':t,'pair':[a['id'],b['id']]}
    last = {s['id']: s for s in ticks[-1]['uavs']} if ticks else {}
    rotations = {n: 0 for n in names}
    landed_charge = {}
    was_flying = set()
    charged = set()
    for tick in ticks:
        for s in tick['uavs']:
            n = s['id']; p = pads[n]
            airborne = s['armed'] or s['in_air'] or s['z'] > .5
            if airborne:
                if n not in was_flying and n in charged:
                    rotations[n] += 1
                    charged.discard(n); landed_charge.pop(n, None)
                was_flying.add(n)
            else:
                if n in was_flying and math.hypot(s['x']-p[0], s['y']-p[1]) <= 2.:
                    landed_charge[n] = s['battery']
                was_flying.discard(n)
                if n in landed_charge and s['battery'] > landed_charge[n] + .01:
                    charged.add(n)
    recovery = {}
    for v in vehicles:
        n=v['name']; s=last.get(n); pad=v['spawn']['enu']
        recovery[n]=bool(s and not s['armed'] and not s['in_air'] and s['z'] <= .5 and math.hypot(s['x']-pad[0],s['y']-pad[1]) <= 3.)
    stalls=[]; waiting={}
    for e in events:
        if e['event']=='leg_wait':
            key=(e.get('vehicle'),e.get('peer')); t=e['sim_s']; prev=waiting.get(key)
            if prev and t-prev[1] <= 2: waiting[key]=(prev[0],t)
            else:
                if prev and prev[1]-prev[0]>60: stalls.append({'vehicle':key[0],'peer':key[1],'start':prev[0],'duration_s':prev[1]-prev[0]})
                waiting[key]=(t,t)
    for key,(start,end) in waiting.items():
        if end-start>60: stalls.append({'vehicle':key[0],'peer':key[1],'start':start,'duration_s':end-start})
    return {'label':'OFFLINE lightweight-sim; SYNTHETIC - not YOLO validation', 'termination_reason':termination, 'error':error, 'launched_n':len(launched),'fleet_n':len(names),'never_launched':sorted(set(names)-launched), 'rotation_cycles_by_vehicle':rotations, 'rotation_cycles':sum(rotations.values()), 'min_pairwise_airborne_3d':closest, 'max_altitude_m':alt,'geofence_violations':violations,'all_landed_own_pad':all(recovery.values()),'recovery_by_vehicle':recovery, 'min_battery_percent':battery,'min_individual_deadline_margin_s':mins,'deadline_overruns':sorted(deadline_overruns), 'events': [e for e in events if e['event'] in ('rotation','launch_deferred','leg_refused','termination')], 'leg_wait_stalls_over_60_s':stalls,'pois_reported':'not evaluated', 'battery_rth_events':'not evaluated', 'cascade':'not evaluated'}


def report(out, ticks, summary):
    payload=json.dumps({'ticks':ticks,'summary':summary}).replace('</','<\\/')
    page='''<!doctype html><meta charset="utf-8"><title>Lightweight simulator</title><h1>OFFLINE lightweight simulator</h1><p>SYNTHETIC - not YOLO validation. Sampled positions; airborne pair separation excludes parked vehicles.</p><input type="range" id="slider" min="0" value="0"><span id="time"></span><p><canvas id="map" width="800" height="600" style="border:1px solid"></canvas></p><p><canvas id="battery" width="800" height="200" style="border:1px solid"></canvas></p><pre id="state"></pre><pre id="summary"></pre><script>const data=DATA;const ticks=data.ticks;const slider=document.querySelector('#slider');slider.max=Math.max(0,ticks.length-1);document.querySelector('#summary').textContent=JSON.stringify(data.summary,null,2);function draw(){if(!ticks.length)return;const t=ticks[+slider.value], c=document.querySelector('#map'),x=c.getContext('2d');x.clearRect(0,0,c.width,c.height);const point=s=>[(s.x+660)*.65,(550-s.y)*.5];x.strokeStyle='#94a3b8';for(const u of t.uavs){x.beginPath();let first=true;for(let j=0;j<=+slider.value;j+=5){const p=point(ticks[j].uavs.find(v=>v.id===u.id));if(first){x.moveTo(...p);first=false}else x.lineTo(...p)}x.stroke()}x.strokeStyle='#cbd5e1';for(const link of t.links){const a=t.uavs.find(u=>u.id===link[0])||{x:-615,y:0},b=t.uavs.find(u=>u.id===link[1])||{x:-615,y:0};x.beginPath();x.moveTo(...point(a));x.lineTo(...point(b));x.stroke()}for(const s of t.uavs){x.beginPath();x.fillStyle=s.armed?'#dc2626':'#64748b';x.arc(...point(s),4,0,7);x.fill();x.fillText(s.id.split('_').pop(),...point(s))}document.querySelector('#time').textContent=' t='+t.t.toFixed(1)+' s';document.querySelector('#state').textContent=JSON.stringify(t.uavs,null,2)}const bc=document.querySelector('#battery').getContext('2d');if(ticks.length){for(let k=0;k<ticks[0].uavs.length;k++){bc.strokeStyle=`hsl(${k*360/ticks[0].uavs.length} 75% 40%)`;bc.beginPath();for(let j=0;j<ticks.length;j++){const px=800*j/Math.max(1,ticks.length-1),py=200-2*ticks[j].uavs[k].battery;if(j===0)bc.moveTo(px,py);else bc.lineTo(px,py)}bc.stroke()}}slider.oninput=draw;draw()</script>'''.replace('DATA',payload)
    (out/'report.html').write_text(page)
