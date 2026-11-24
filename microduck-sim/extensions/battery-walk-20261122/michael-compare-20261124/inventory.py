"""Inventory of a brain log: mode segments, command runs (presses), tilt, falls. MacBook, read-only.
Usage: ~/.venvs/microduck-dyn/bin/python inventory.py LOG.jsonl"""
import json
import sys

import numpy as np

rows = []
with open(sys.argv[1]) as f:
    for line in f:
        try:
            r = json.loads(line)
        except ValueError:
            continue
        if "t" in r and "mode" in r:
            rows.append(r)
rows.sort(key=lambda r: r["t"])
t0 = rows[0]["t"]
print("rows", len(rows), "span", round(rows[-1]["t"] - t0, 1), "s")
# mode segments
seg = []
for r in rows:
    m = r.get("mode")
    if not seg or seg[-1][0] != m:
        seg.append([m, r["t"], r["t"]])
    else:
        seg[-1][2] = r["t"]
print("MODE SEGMENTS")
for m, a, b in seg:
    if b - a >= 0.2:
        print(f"  {m:12s} {a - t0:7.1f} .. {b - t0:7.1f}  ({b - a:5.1f} s)")
# command runs in walk mode
print("WALK-MODE COMMAND RUNS (cmd vx, vy, vtheta; consecutive rows <= 0.1 s, same cmd)")
cur = None
runs = []
for r in rows:
    c = r.get("cmd") or {}
    if r.get("mode") != "walk":
        if cur: runs.append(cur); cur = None
        continue
    k = (round(float(c.get("vx") or 0), 3), round(float(c.get("vy") or 0), 3), round(float(c.get("vtheta") or 0), 3))
    if cur and r["t"] - cur[2] <= 0.1 and cur[0] == k:
        cur[2] = r["t"]
    else:
        if cur: runs.append(cur)
        cur = [k, r["t"], r["t"]]
if cur: runs.append(cur)
for k, a, b in runs:
    print(f"  {a - t0:7.1f} dur {b - a + 0.02:5.2f} cmd {k}")
from collections import defaultdict
agg = defaultdict(lambda: [0, 0.0])
for k, a, b in runs:
    agg[k][0] += 1; agg[k][1] += b - a + 0.02
print("BY COMMAND:", {str(k): (n, round(s, 1)) for k, (n, s) in agg.items()})
gb = np.array([r["gb"] for r in rows if r.get("gb") and r.get("imu_valid", True) is not False], float)
tl = np.degrees(np.arccos(np.clip(-gb[:, 2] / np.linalg.norm(gb, axis=1), -1, 1)))
print("tilt max (imu_valid rows)", round(float(tl.max()), 1))
# cmd keys seen
keys = set()
for r in rows:
    keys |= set((r.get("cmd") or {}).keys())
print("cmd keys", sorted(keys))
print("other keys of a walk row", sorted(next((r for r in rows if r.get("mode") == "walk"), {}).keys()))
