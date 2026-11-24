"""Turn stutter, step rate and backward stepping per policy, robot logs. Mac mini. Usage: python feel.py"""
import os, sys, numpy as np
EM=os.path.expanduser("~/code/flight-train-mirror/robotics/microduck-sim/extensions/battery-walk-20261122")
sys.path.insert(0,os.path.join(EM,"straight-stability-20261123")); import straight_stability as ss
RL=os.path.join(EM,"robot-logs-20261123")
G={"walk61_good":ss.GROUPS["w61_good_1117_1121"],"s1_seed2":ss.GROUPS["s2_morning"]+ss.GROUPS["s2_evening"],
   "b2":[os.path.join(RL,"s2-b2","log_trim.jsonl")],"a1":[os.path.join(RL,"s2-a1","log_trim.jsonl")],"a2":[os.path.join(RL,"s2-a2","log_trim.jsonl")],"b1":[os.path.join(RL,"s2-b1","log_trim.jsonl")]}
def presses(rows):
    runs,cur=[],None
    for r in rows:
        c=r.get("cmd") or {}
        if ss.ra.nz(c):
            k=(round(float(c.get("vx") or 0),3),round(float(c.get("vy") or 0),3),round(float(c.get("vtheta") or 0),3))
            if cur and r["t"]-cur[1]<=0.1 and k==cur[2]: cur[1]=r["t"]
            else:
                if cur: runs.append(cur)
                cur=[r["t"],r["t"],k]
    if cur: runs.append(cur)
    return runs
def steps(W):
    x=np.array([r["q"][6]-r["q"][1] for r in W],float); x-=x.mean(); d=W[-1]["t"]-W[0]["t"]
    return (np.sign(x[1:])!=np.sign(x[:-1])).sum()/2/d, float(np.std(x))
for g,paths in G.items():
    T,S,B=[],[],[]
    for p in paths:
        if not os.path.exists(p): continue
        rows=ss.load(p)
        if not rows: continue
        t=np.array([r["t"] for r in rows]); y=np.array(ss.robot_yaw(rows),float)
        for a,b,k in presses(rows):
            m=(t>=a+0.5)&(t<=b); W=[r for r,q in zip(rows,m) if q]
            if len(W)<50 or b-a<2.5: continue
            vx,vy,vt=k
            if vx==0 and abs(abs(vt)-0.5)<0.01:
                yr=np.degrees(np.abs(ss.rate(t[m],np.radians(y[m]),half=0.1)))  # deg/s, 0.2 s windows
                yr=yr[np.isfinite(yr)]; mean=yr.mean()
                T.append((mean, float(np.mean(yr<0.25*mean)), float(yr.std()/mean)))
            elif vx==0.25 and vy==0 and vt==0:
                S.append(steps(W))
            elif vx<0 and vy==0 and vt==0:
                B.append(steps(W))
    def md(L,i): return round(float(np.median([l[i] for l in L])),2) if L else None
    print(f"{g:12s} turns n={len(T)} mean|yaw rate| {md(T,0)} deg/s (cmd 28.6), share of time paused (<25% of mean) {md(T,1)}, rate cv {md(T,2)} | "
          f"straight n={len(S)} step Hz {md(S,0)} knee-diff amp {md(S,1)} | back n={len(B)} step Hz {md(B,0)} amp {md(B,1)}")
