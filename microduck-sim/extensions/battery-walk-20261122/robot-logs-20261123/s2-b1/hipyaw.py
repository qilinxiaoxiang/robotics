"""Hip yaw (toe angle) during straight presses and stands per policy. Mac mini."""
import os, sys, numpy as np
EM=os.path.expanduser("~/code/flight-train-mirror/robotics/microduck-sim/extensions/battery-walk-20261122")
sys.path.insert(0,os.path.join(EM,"straight-stability-20261123")); import straight_stability as ss
RL=os.path.join(EM,"robot-logs-20261123")
G={"walk61_good":ss.GROUPS["w61_good_1117_1121"],"walk61_bad1122":ss.GROUPS["w61_bad_1122"],"s1_seed2":ss.GROUPS["s2_morning"]+ss.GROUPS["s2_evening"],
   "b2":[os.path.join(RL,"s2-b2","log_trim.jsonl")],"a1":[os.path.join(RL,"s2-a1","log_trim.jsonl")],"a2":[os.path.join(RL,"s2-a2","log_trim.jsonl")],"b1":[os.path.join(RL,"s2-b1","log_trim.jsonl")]}
for g,paths in G.items():
    W,S=[],[]
    for p in paths:
        if not os.path.exists(p): continue
        for r in ss.load(p):
            c=r.get("cmd") or {}; q=r.get("q")
            if not q: continue
            vx=float(c.get("vx") or 0); vt=float(c.get("vtheta") or 0)
            if abs(vx-0.25)<0.005 and vt==0: W.append((q[0],q[9]))
            elif not ss.ra.nz(c): S.append((q[0],q[9]))
    W=np.degrees(np.array(W)); S=np.degrees(np.array(S))
    f=lambda A: f"L {A[:,0].mean():+.1f} R {A[:,1].mean():+.1f} L-R {A[:,0].mean()-A[:,1].mean():+.1f} deg (n {len(A)})" if len(A) else "n0"
    print(f"{g:15s} straight: {f(W)} | zero cmd: {f(S)}")
