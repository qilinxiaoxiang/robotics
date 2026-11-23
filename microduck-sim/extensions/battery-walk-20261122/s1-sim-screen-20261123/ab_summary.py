"""Ablation rows: metrics.py output (kind abX) -> kind fitted_cell_ablation_record_only + set X; one line per policy/set.
Usage: python ab_summary.py ROWS.jsonl OUT.jsonl"""
import json, statistics as st, sys
rows = [json.loads(l) for l in open(sys.argv[1])]
with open(sys.argv[2], "w") as o:
    for r in rows:
        r["set"] = r["kind"][2:]; r["kind"] = "fitted_cell_ablation_record_only"
        o.write(json.dumps(r) + "\n")
for key in sorted({(r["policy"], r["set"]) for r in rows}, key=lambda k: (k[1], k[0])):
    g = [r for r in rows if (r["policy"], r["set"]) == key]
    ft = [r["fall_time_s"] for r in g if r["fell"]]
    sp = [r["speed_mps"] for r in g if r["speed_mps"] is not None]
    print(f"{key[1]} {key[0]}: falls {len(ft)}/10, median fall {st.median(ft) if ft else 'none'} s, speed med "
          f"{round(st.median(sp), 3)} m/s, jumps med {round(st.median([r['action_jumps_per_s'] for r in g]), 1)}/s, "
          f"fall times {sorted(ft)}")
