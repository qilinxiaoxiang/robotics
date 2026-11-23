import json, sys
slice_path, res_path, out_path = sys.argv[1:4]
res = [json.loads(l) for l in open(res_path) if l.strip()]
wins = []
for i, s in enumerate(res):
    end = s["onset"]["row_t"] + 1.0 if s.get("onset") else s["t0"] + len(s["steps"]) * s["period"] + 1
    wins.append((i + 1, s["t0"] - 3.0, end))
out = {w[0]: [] for w in wins}
for l in open(slice_path):
    try:
        r = json.loads(l)
    except ValueError:
        continue
    t = r.get("t")
    if t is None or not r.get("q") or not r.get("gb"):
        continue
    for ln, a, b in wins:
        if a <= t <= b:
            out[ln].append({k: r.get(k) for k in ("t", "q", "gb", "mode", "cmd", "imu_age", "goal_tick", "pos_tick")})
for k in out:
    out[k].sort(key=lambda r: r["t"])
json.dump(out, open(out_path, "w"))
print({k: len(v) for k, v in out.items()})
