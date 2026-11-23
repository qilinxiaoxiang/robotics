"""Sole profile of the 918 g model at the stand pose, in predict_tip.py's sole frame (x from the heel, z up), per foot
and combined: lower envelope z(x) in 0.5 mm x bins, plus the points' y span."""
import json, sys
import numpy as np
exec(open("fk_rows.py").read().split("def state(")[0])
out = {}
for g in foot_geoms:
    name = m.geom(g).name; fr = frames[name]
    pts = np.vstack([to_sole(p, fr) for p in mesh_world(g)]) * 1e3; pts[:, 0] -= heel * 1e3
    bins = {}
    for x, y, z in pts:
        k = round(x * 2) / 2
        bins[k] = min(bins.get(k, 1e9), z)
    out[name] = sorted(bins.items())
    print(name, "x range %.1f..%.1f" % (pts[:, 0].min(), pts[:, 0].max()), "zmin %.2f" % pts[:, 2].min(),
          "lowest x", pts[pts[:, 2].argmin(), 0])
json.dump(out, open("profile.json", "w"))
for name, prof in out.items():
    print(name, " ".join(f"{x:.1f}:{z:.2f}" for x, z in prof if x <= 12 or x % 5 == 0))
