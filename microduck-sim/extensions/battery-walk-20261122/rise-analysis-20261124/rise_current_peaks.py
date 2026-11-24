"""Peak |Present Current| per servo inside time windows (s from first row), and servo voltage."""
import json, sys
p=sys.argv[1]; wins=[(float(a),float(b)) for a,b in zip(sys.argv[2::2],sys.argv[3::2])]
names="r_ank r_knee r_hipP r_hipR r_hipY l_ank l_knee l_hipP l_hipR l_hipY headP neckP headY headR".split()
t0=None; pk={w:[0]*14 for w in wins}; v={w:set() for w in wins}
with open(p) as f:
    for l in f:
        r=json.loads(l); t0=t0 or r["t"]; t=r["t"]-t0
        for w in wins:
            if w[0]<=t<=w[1]:
                pk[w]=[max(a,abs(c)) for a,c in zip(pk[w],r["cur_ma"])]; v[w].add(str(r.get("servo_v"))); 
for w in wins: print(w, " ".join(f"{n}:{c}" for n,c in zip(names,pk[w])), "servo_v", sorted(v[w])[:4], "battery_dv seen")
