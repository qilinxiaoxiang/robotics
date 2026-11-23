"""Windows of logged rows per results.jsonl line (t0-3 s to onset+1 s or sweep end+1 s), taken from several log slices.
Each line's rows come from the first slice that covers its whole window. Usage: extract2.py results.jsonl out.json slice..."""
import json, sys
res_path, out_path, *slices = sys.argv[1:]
res = [json.loads(l) for l in open(res_path) if l.strip()]
wins = []
for i, s in enumerate(res):
    end = s["onset"]["row_t"] + 1.0 if s.get("onset") else s["t0"] + len(s["steps"]) * s["period"] + 1
    wins.append((i + 1, s["t0"] - 3.0, end))
out = {}
for sp in slices:
    got = {w[0]: [] for w in wins}; tmin = tmax = None
    for l in open(sp):
        try:
            r = json.loads(l)
        except ValueError:
            continue
        t = r.get("t")
        if t is None or not r.get("q") or not r.get("gb"):
            continue
        tmin = t if tmin is None else min(tmin, t); tmax = t if tmax is None else max(tmax, t)
        for ln, a, b in wins:
            if a <= t <= b:
                got[ln].append({k: r.get(k) for k in ("t", "q", "gb", "mode", "cmd", "imu_age", "goal_tick", "pos_tick")})
    for ln, a, b in wins:
        if ln not in out and tmin is not None and tmin <= a and tmax >= b and got[ln]:
            out[ln] = sorted(got[ln], key=lambda r: r["t"])
json.dump(out, open(out_path, "w"))
print({k: len(v) for k, v in sorted(out.items())})
