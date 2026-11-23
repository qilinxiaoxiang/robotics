"""Open-loop stand (mode stand) rows of the nohip log that are upright (tilt < 10 deg) and hand-free (hold s == 1,
e == 0): contiguous runs >= 1 s, duration, mean trunk pitch/roll (gb) and mean joint angles (deg, q order of the log).
Usage (Mac mini): python stand_upright.py LOG.jsonl"""
import json
import math
import sys
import time

import numpy as np

hms = lambda t: time.strftime("%H:%M:%S", time.localtime(t)) + ".%02d" % int((t % 1) * 100)  # noqa: E731
runs, cur = [], []
for line in open(sys.argv[1], "rb"):
    try:
        r = json.loads(line)
    except ValueError:
        continue
    ok = False
    if r.get("mode") == "stand" and r.get("torque") and r.get("q") and r.get("gb"):
        gb = r["gb"]
        p, ro = math.degrees(math.atan2(gb[0], -gb[2])), math.degrees(math.atan2(gb[1], -gb[2]))
        h = r.get("hold") or {}
        ok = math.hypot(p, ro) < 10 and h.get("s", 1.0) >= 1.0 and not h.get("e", 0)
    if ok and cur and r["t"] - cur[-1]["t"] > 0.2:
        runs.append(cur); cur = []
    if ok:
        cur.append(r)
    elif cur:
        runs.append(cur); cur = []
if cur:
    runs.append(cur)
for S in runs:
    d = S[-1]["t"] - S[0]["t"] + 0.02
    if d < 1.0:
        continue
    gb = np.array([r["gb"] for r in S], float)
    p = np.degrees(np.arctan2(gb[:, 0], -gb[:, 2])); ro = np.degrees(np.arctan2(gb[:, 1], -gb[:, 2]))
    q = np.degrees(np.array([r["q"] for r in S], float))
    bv = [r["battery_dv"] for r in S if r.get("battery_dv")]
    print(json.dumps(dict(t0=hms(S[0]["t"]), t1=hms(S[-1]["t"]), dur=round(d, 1), pitch=round(float(p.mean()), 2),
                          pitch_sd=round(float(p.std()), 2), roll=round(float(ro.mean()), 2),
                          V=round(float(np.median(bv)) / 10, 2) if bv else None,
                          q_mean_deg=[round(float(x), 1) for x in q.mean(0)], q_sd_deg=[round(float(x), 1) for x in q.std(0)])))
