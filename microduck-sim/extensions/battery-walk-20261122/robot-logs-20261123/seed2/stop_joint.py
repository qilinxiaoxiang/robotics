"""Seed 2 trial: which action index went over 3 rad before the 15:20:41.85 stop, and the body tilt then.

Usage (Mac mini): python stop_joint.py log_trim.jsonl
Index 9 is right_hip_yaw in the seed 1 cause check (robot-logs-20261123/s1_zero_cmd_cause.txt).
"""
import datetime
import json
import math
import sys

rows = []
for line in open(sys.argv[1], "rb"):
    try:
        d = json.loads(line)
    except ValueError:
        continue
    a = d.get("action")
    if a is None or "t" not in d:
        continue
    hms = datetime.datetime.fromtimestamp(d["t"]).strftime("%H:%M:%S.%f")[:-4]
    if not ("15:20:39.8" <= hms <= "15:20:42.0"):
        continue
    q = d.get("quat")
    tilt = None
    if q:
        w, x, y, z = q
        tilt = round(math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (x * x + y * y))))), 1)
    m = max(range(len(a)), key=lambda i: abs(a[i]))
    rows.append((hms, m, round(a[m], 2), tilt, d.get("mode"), d.get("cmd")))
over = [r for r in rows if abs(r[2]) > 3.0]
print("ticks", len(rows), "over 3 rad", len(over))
for r in rows[::6]:
    print(r)
print("over:", over[:8])
