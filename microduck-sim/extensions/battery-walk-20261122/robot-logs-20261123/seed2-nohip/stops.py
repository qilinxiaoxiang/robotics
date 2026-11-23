import json,sys,os,time
HERE=os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0,os.path.join(os.path.dirname(HERE),'fall-anatomy-20261123'))
import fall_anatomy as fa
LOG=sys.argv[1]
A=[json.loads(l) for l in open('s1_trial_rows.jsonl')]
rows=[]
for l in open(LOG,'rb'):
    try:r=json.loads(l)
    except: continue
    d={x:r.get(x) for x in fa.FIELDS}; d['touch']=r.get('touch'); rows.append(d)
hms=lambda t: time.strftime('%H:%M:%S',time.localtime(t))+'.%02d'%int((t%1)*100)
out=[]
for a in A:
    t0=a['t0_epoch']; S=[r for r in rows if t0-3<=r['t']<=t0+a['dur']+3]
    stop=next((r['t'] for r in S if r['t']>t0 and r['mode']=='stand'),None)
    pressed=[r['t'] for r in S if r['t']>=t0 and r['mode']=='walk' and fa.ra.nz(r['cmd'])]
    rel=pressed[-1] if pressed else None
    zc=[r for r in S if rel and rel<r['t']<(stop or 1e18) and r['mode']=='walk']
    amax=max((max(abs(x) for x in r['action']) for r in zc if r.get('action')),default=None)
    # first tick with |action|>3 on any joint in zero-cmd period
    big=next((r['t'] for r in zc if r.get('action') and max(abs(x) for x in r['action'])>3),None)
    m=fa.window_metrics(S,stop,True) if stop else {}
    end=(stop or t0+a['dur'])
    H=[r.get('hold') or {} for r in S if end-2<=r['t']<=t0+a['dur']+0.5]
    hs=min((h.get('s',1) for h in H),default=None); he=max((h.get('e',0) or 0 for h in H),default=None)
    rec=dict(idx=a['idx'],stop=hms(stop) if stop else None,release=hms(rel) if rel else None,
      release_to_stop=round(stop-rel,2) if stop and rel else None,zero_cmd_amax=round(amax,2) if amax else None,
      first_action_gt3_after_release=round(big-rel,2) if big else None,
      stop_to_fall=round(t0+a['dur']-stop,2) if stop else None,
      s1_pre_stop=dict(jumps=m.get('jumps_s'),jumps_lead=m.get('jumps_s_lead'),leg=m.get('leg_rms'),pitch_sd=fa.g(m,'pitch','sd'),roll_sd=fa.g(m,'roll','sd'),pitch_trend=fa.g(m,'pitch','trend'),imu_age=m.get('max_imu_age'),V=m.get('supply_v')),
      hold_min_s_end=hs,hold_max_e_end=he)
    print(json.dumps(rec)); out.append(rec)
json.dump(out,open('s1_trial_stops.json','w'),indent=1)
# hold timeline summary across log: where hold s<1 or e
prev=None
for r in rows:
    h=r.get('hold') or {}; f=(h.get('s',1)<1 or bool(h.get('e',0)))
    if f!=prev: print('hold',hms(r['t']),f,h.get('s'),h.get('e'),r['mode']); prev=f
