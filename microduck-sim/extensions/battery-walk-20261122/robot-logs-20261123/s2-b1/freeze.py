"""What the robot did around a press that produced no motion. Usage: python freeze.py LOG T_FROM T_TO (s after first walk row)"""
import os, sys, json, numpy as np
EM=os.path.expanduser("~/code/flight-train-mirror/robotics/microduck-sim/extensions/battery-walk-20261122")
sys.path.insert(0,os.path.join(EM,"straight-stability-20261123")); import straight_stability as ss
LOG,a,b=sys.argv[1],float(sys.argv[2]),float(sys.argv[3])
allrows=list(ss.C.robot_rows(LOG)); W=ss.load(LOG); t0=W[0]["t"]
prev=None
for r in allrows:
    t=r["t"]-t0
    if t<a or t>b: continue
    q=np.array(r.get("q") or [0]*14); act=r.get("action")
    leg=np.abs(q[[0,1,2,3,4,9,10,11,12,13]]-(prev if prev is not None else q[[0,1,2,3,4,9,10,11,12,13]])).max()
    prev=q[[0,1,2,3,4,9,10,11,12,13]]
    if int(t*5)!=int((t-0.02)*5):
        print(f"{t:6.2f} mode {r.get('mode')} slot {r.get('policy')} cmd {r.get('cmd')} turn {r.get('turn')} legdq {leg:.3f} act_max {np.abs(act).max() if act else None} torque {r.get('torque')} hold {r.get('hold_on')}")
