import json,sys,os,numpy as np
EM=os.path.expanduser("~/code/flight-train-mirror/robotics/microduck-sim/extensions/battery-walk-20261122")
sys.path.insert(0,os.path.join(EM,"straight-stability-20261123")); import straight_stability as ss
LOG=sys.argv[1]; R=json.load(open(sys.argv[2])); rows=ss.load(LOG); t=np.array([r["t"] for r in rows]); y=np.array(ss.robot_yaw(rows),float)
t0=rows[0]["t"]
for p in R["presses_by_command"]:
    if p["vx"]==0.25 and p["vtheta"]==0: continue
    a=t0+p["t"]; b=a+p["dur"]; m=(t>=a)&(t<b)
    if m.sum()<5: continue
    W=[r for r,k in zip(rows,m) if k]; j=ss.fa.jumps_per_s(W)
    print(p, "yaw change deg", round(float(y[m][-1]-y[m][0]),1), "jumps/s", j)
