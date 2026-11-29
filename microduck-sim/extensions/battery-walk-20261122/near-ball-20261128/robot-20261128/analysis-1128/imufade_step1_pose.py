import json, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import imufade_step1_compare as s
sets = {"leanonly": s.rows_gz(os.path.join(s.Q0R, "brain_slice_leanonly_deploy1128-150008.jsonl.gz")),
        "leanimu": s.rows_gz(os.path.join(s.Q0R, "brain_slice_leanimu_deploy1128-151031.jsonl.gz"))}
holds = {"leanonly": [1, 2, 4], "leanimu": [1, 2, 3]}
res = {}
for name, rows in sets.items():
    rows = sorted([r for r in rows if "q" in r and isinstance(r.get("t"), (int, float))], key=lambda r: r["t"])
    ps = s.picks_from_rows(rows)
    Q = []
    for k in holds[name]:
        ta, tb = ps[k - 1]
        Q += [r["q"] for r in rows if ta <= r["t"] <= tb and r.get("mode") == "seepick" and 0.70 <= (r.get("sp_phase") or 0) < 0.90]
    res[name] = np.mean(Q, axis=0)
d = res["leanonly"] - res["leanimu"]
out = {n: round(float(v), 3) for n, v in zip(s.NAMES, d)}
print("quiet-stretch joint q, lean-only holds minus lean+IMU holds (rad):", out)
json.dump(dict(names=s.NAMES, leanonly=res["leanonly"].round(4).tolist(), leanimu=res["leanimu"].round(4).tolist(), diff=out),
          open(os.path.join(s.AN, "imufade_step1_pose.json"), "w"), indent=1)
