"""Compact table from out_*.txt (one JSON line each). Usage: python table.py out_*.txt > TABLE.txt"""
import json
import sys

for fn in sys.argv[1:]:
    for line in open(fn):
        line = line.strip()
        if not line.startswith("{"):
            print(fn, line[:200])
            continue
        r = json.loads(line)
        s = r["stand"]
        print(f"== {r['label']}  {r['date']}-{r['end']}  rows {r['rows']}  slots {r['walk_policy_slots']}  yaw {r['yaw_source']}  missing {r['missing_fields']}")
        if s.get("n"):
            print(f"  stand n {s['n']} ({s['dur_total']} s)  roll {s['roll']}  pitch {s['pitch']}")
            for key, nm in (("q", "q deg"), ("gmp", "goal-pos deg"), ("cur", "cur mA")):
                if s.get(key):
                    print(f"   {nm:12s} " + "  ".join(f"{j} L {v[0]:+.1f} R {v[1]:+.1f}" for j, v in s[key].items()))
        else:
            print("  stand n 0")
        for side in ("left", "right"):
            tsum = r["turn_summary"][side]
            print(f"  turn {side:5s} {tsum}")
        for side in ("left", "right"):
            print(f"   presses {side}: " + " ".join(f"[{p['t']}s {p['dur']}s y3 {p['yaw3']} r {p['rate']} tilt {p['tilt_after']} turn {p['turn_med']}]" for p in r["presses"][side]))
