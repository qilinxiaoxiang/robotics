"""Pitch the policy sees (atan2(gb_x, -gb_z), forward positive, the convention of fc_scan.py): sim tick logs against
robot turn segments. Read-only. Usage: pitchcmp.py <y2 ticks dir> <fc segmetrics.jsonl>"""
import glob
import json
import math
import os
import statistics as st
import sys

ticks, segf = sys.argv[1], sys.argv[2]


def pitch(g):
    return math.degrees(math.atan2(g[0], -g[2]))


def med(v):
    v = [x for x in v if x is not None]
    return (round(st.median(v), 2), len(v)) if v else (None, 0)


print("SIM (charger-20261121 mass list): median over seeds of the per-run median pitch")
for cell in ("none", "bow_rubber_ei0.004_len1_d0.45_b135", "nb_ei0.004_b160", "bow_rubber_ei0.004_len1_d0.45_b180"):
    for d, t1 in (("R", 11.0), ("L", 10.0)):
        pre, mid, pol_pre, pol_in = [], [], set(), set()
        for f in sorted(glob.glob(os.path.join(ticks, f"{cell}_{d}_s*.jsonl"))):
            a, b = [], []
            for ln in open(f):
                try:
                    r = json.loads(ln)
                except ValueError:
                    continue
                if "gb" not in r or "t" not in r:
                    continue
                if 2.0 <= r["t"] < 3.9:
                    a.append(pitch(r["gb"]))
                    pol_pre.add(r.get("policy"))
                elif 5.0 <= r["t"] < t1:
                    b.append(pitch(r["gb"]))
                    pol_in.add(r.get("policy"))
            if a:
                pre.append(st.median(a))
            if b:
                mid.append(st.median(b))
        print(f"  {cell} {d}: before the turn {med(pre)} policy {sorted(map(str, pol_pre))} | during {med(mid)} policy {sorted(map(str, pol_in))}")

rows = [json.loads(x) for x in open(segf) if x.strip()]
print("\nROBOT segment keys:", sorted(rows[0].keys()))
kinds = {}
for r in rows:
    kinds.setdefault(str(r.get("kind")), 0)
    kinds[str(r.get("kind"))] += 1
print("kinds:", kinds)
