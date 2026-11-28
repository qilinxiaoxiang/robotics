"""Find every seepick episode in brain-log slices and dump compact per-tick rows (pickle) for bite_skew.py.
usage: episodes.py OUT.pkl LOG [LOG ...]   (.jsonl or .jsonl.gz)"""
import gzip, json, pickle, sys

KEEP = ("t", "q", "dq", "gb", "gyro_body", "quat", "action", "sp_phase", "sp_body", "jaw_deg", "jaw_cur_ma", "jaw_goal",
        "jaw_holding", "pos_tick", "goal_tick", "cur_ma", "mode", "policy", "sp_yaw_off", "cmd", "sp_jaw")
eps, seen = [], set()
for fn in sys.argv[2:]:
    op = gzip.open if fn.endswith(".gz") else open
    cur, tail = None, 0
    with op(fn, "rt") as f:
        for line in f:
            if '"seepick"' not in line and cur is None:
                continue
            try:
                r = json.loads(line)
            except Exception:
                continue
            row = {k: r.get(k) for k in KEEP}
            if r.get("mode") == "seepick":
                if cur is None:
                    cur = {"file": fn, "rows": []}
                cur["rows"].append(row)
                tail = 0
            elif cur is not None:
                cur["rows"].append(row)
                tail += 1
                if tail >= 150:  # 3 s after the pick for the hold readback
                    eps.append(cur); cur, tail = None, 0
    if cur is not None:
        eps.append(cur)
out = []
for e in eps:
    t0 = e["rows"][0]["t"]
    key = round(t0, 1)
    if key in seen:
        continue
    seen.add(key)
    out.append(e)
    n = sum(1 for r in e["rows"] if r["mode"] == "seepick")
    print(f"{t0:.2f} {e['file'][-40:]} seepick ticks {n}")
pickle.dump(out, open(sys.argv[1], "wb"))
