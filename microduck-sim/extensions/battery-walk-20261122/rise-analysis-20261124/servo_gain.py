"""Static servo stiffness from a log: ticks where all leg velocities are ~0 and torque on, per servo, the
error goal-pos (ticks) against Present Current (mA). A servo whose current stays low while its error is large
is not pushing (gain, limit or fault); one with high current and error is blocked."""
import json, sys
import numpy as np
p=sys.argv[1]; a=float(sys.argv[2]) if len(sys.argv)>2 else 0; b=float(sys.argv[3]) if len(sys.argv)>3 else 1e9
E={j:[] for j in range(14)}; C={j:[] for j in range(14)}
t0=None
with open(p) as f:
    for l in f:
        try: r=json.loads(l)
        except ValueError: continue
        t0=t0 or r["t"]; t=r["t"]-t0
        if t<a or t>b or not r.get("torque") or not r.get("goal_tick") or r.get("kp")!=200: continue
        if max(abs(v) for v in r["vel_tick"][:10])>2: continue
        for j in range(14):
            E[j].append(r["goal_tick"][str(j+1)]-r["pos_tick"][j]); C[j].append(r["cur_ma"][j])
names="r_ank r_knee r_hipP r_hipR r_hipY l_ank l_knee l_hipP l_hipR l_hipY headP neckP headY headR".split()
for j in range(10):
    e=np.array(E[j]); c=np.array(C[j])
    for lo,hi in ((40,100),(100,250),(250,600)):
        m=(np.abs(e)>=lo)&(np.abs(e)<hi)
        if m.sum()<5: continue
        k=np.median(np.abs(c[m])/np.abs(e[m]))
        print(f"{names[j]:7s} |err| {lo}-{hi} ticks n={m.sum():5d}  median |mA|/tick {k:5.2f}  median |err| {np.median(np.abs(e[m])):4.0f} median |mA| {np.median(np.abs(c[m])):5.0f}")
