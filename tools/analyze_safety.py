"""Independent safety-log analysis of a lightsim run directory (from fleet_telemetry CSVs + l_chain_events)."""
import csv, glob, json, math, sys, collections, os
run=sys.argv[1]
T={}
for f in glob.glob(os.path.join(run,'fleet_telemetry','telemetry_*.csv')):
    for r in csv.DictReader(open(f)):
        n=r['vehicle']; t=round(float(r['wall_epoch_s'])-1700000000,1)
        try: T.setdefault(n,{})[t]=(float(r['enu_x_m']),float(r['enu_y_m']),float(r['rel_alt_m']),int(r['armed']),r['vehicle_phase'],int(r['landed_state_raw']))
        except: pass
names=sorted(T); times=sorted(set.intersection(*[set(T[n]) for n in names])) if names else []
mins=(1e9,None,None); events=[]; cur=None
for t in times:
    best=(1e9,None)
    for i,a in enumerate(names):
        pa=T[a][t]
        if not (pa[3] or pa[2]>0.3): continue
        for b in names[i+1:]:
            pb=T[b][t]
            if not (pb[3] or pb[2]>0.3): continue
            d=math.dist(pa[:3],pb[:3])
            if d<best[0]: best=(d,(a,b))
    if best[0]<mins[0]: mins=(best[0],best[1],t)
    if best[0]<20.0:
        if cur is None or t-cur['t1']>5: cur={'t0':t,'t1':t,'min':best[0],'pair':best[1]}; events.append(cur)
        cur['t1']=t
        if best[0]<cur['min']: cur['min']=best[0]; cur['pair']=best[1]
ev=[json.loads(l) for l in open(os.path.join(run,'l_chain_events.jsonl'))]
c=collections.Counter(e['event'] for e in ev)
s=json.load(open(os.path.join(run,'summary.json')))
fs=json.load(open(os.path.join(run,'flight_summary.json')))
par=[e.get('parallel_landings') for e in ev if e.get('parallel_landings') is not None]
out={'run':os.path.basename(run.rstrip('/')),'termination':s.get('termination_reason'),'sim_s':[e for e in ev if e['event']=='termination'][-1:] ,
 'min_sep_telemetry_m':round(mins[0],2) if mins[1] else None,'min_sep_pair':mins[1],'min_sep_t':mins[2],
 'sep_events_lt20m':[{**e,'min':round(e['min'],2)} for e in events],
 'flight_summary_min_sep':fs.get('min_inter_uav_separation_m'),'flight_summary_safety_violations':fs.get('total_safety_violations'),
 'battery_critical_events':fs.get('battery_critical_events'),'failsafe_events':len(fs.get('failsafe_events') or []),
 'launched_n':s.get('launched_n'),'rotation_cycles':s.get('rotation_cycles'),'all_landed_own_pad':s.get('all_landed_own_pad'),
 'geofence_violations':len(s.get('geofence_violations') or []),'min_battery_pct':s.get('min_battery_percent'),
 'coverage':s.get('search_coverage'),'event_counts':{k:c[k] for k in c if k!='leg_wait'},
 'relaunch_failures':sum(1 for e in ev if e['event']=='launch' and not e.get('success')) ,
 'termination_event':[e for e in ev if e['event']=='termination'],
 'max_parallel_landings':max(par) if par else None,'instant_recharge':s.get('instant_recharge'),'pad_set':s.get('pad_set','rows'),
 'max_active':s.get('max_active_surveyors') or s.get('max_active')}
print(json.dumps(out,indent=1,default=str))
