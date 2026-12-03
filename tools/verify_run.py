import csv,json,math,sys,glob,collections
d=sys.argv[1]; END=1200.
s=json.load(open(d+'/summary.json'))
tel={}
for f in glob.glob(d+'/fleet_telemetry/telemetry_*.csv'):
    rows=list(csv.DictReader(open(f)))
    if rows: tel[rows[0]['vehicle']]=rows
bytime=collections.defaultdict(dict)
res={}
for v,rows in tel.items():
    pad=(float(rows[0]['enu_x_m']),float(rows[0]['enu_y_m']))
    t0=None;minb=101;minm=1e9;flew=False
    for r in rows:
        t=round(float(r['mono_s']),1);alt=float(r['rel_alt_m'] or 0);x=float(r['enu_x_m']);y=float(r['enu_y_m'])
        bytime[t][v]=(x,y,alt)
        if alt<=0.5 and t0 is not None and float(r['ground_speed_mps'] or 0)<0.2:
            t0=None   # landed: next sortie restarts the airborne clock (rotation with instant recharge)
        if alt>0.5:
            flew=True
            if t0 is None:t0=t
            minb=min(minb,float(r['battery_effective_pct']))
            m=END*0.75-60-1.35*(math.dist((x,y),pad)/5+60)-(t-t0)
            minm=min(minm,m)
    last=rows[-1]
    res[v]=dict(flew=flew,minb=minb if flew else None,margin=round(minm,1) if flew else None,
      end_dist_pad=round(math.dist((float(last['enu_x_m']),float(last['enu_y_m'])),pad),2),end_alt=float(last['rel_alt_m'] or 0),armed=last['armed'])
minsep=1e9;pair=None;maxalt=0
for t,m in bytime.items():
    a=[(k,p) for k,p in m.items() if p[2]>0.5]
    for i in range(len(a)):
        maxalt=max(maxalt,a[i][1][2])
        for j in range(i+1,len(a)):
            dd=math.dist(a[i][1],a[j][1])
            if dd<minsep:minsep,pair=dd,(t,a[i][0][-2:],a[j][0][-2:])
fl={k:v for k,v in res.items() if v['flew']}
over=[k for k,v in fl.items() if v['margin']<0]
minb=min(v['minb'] for v in fl.values())
ownpad=all(v['end_dist_pad']<1.0 and v['end_alt']<0.5 for v in res.values())
print('flew',len(fl),'indep_min_sep',round(minsep,2),pair,'max_alt',round(maxalt,1))
print('indep_min_batt',round(minb,2),'indep_overruns',over,'min_margin',min(v['margin'] for v in fl.values()),'all_own_pad_grounded',ownpad)
print('summary: term',s['termination_reason'],'launched',s['launched_n'],'own_pad',s['all_landed_own_pad'],'overruns',s['deadline_overruns'],'geofence',s['geofence_violations'],'safety_stops',s['safety_stops'],'cov',json.dumps(s['search_coverage'])[:200])
ok=not over and not s['deadline_overruns'] and minb>=25 and ownpad and s['all_landed_own_pad'] and minsep>=20 and not s['geofence_violations'] and maxalt<=40
print('ACCEPTANCE','PASS' if ok else 'FAIL')
sys.exit(0 if ok else 3)
