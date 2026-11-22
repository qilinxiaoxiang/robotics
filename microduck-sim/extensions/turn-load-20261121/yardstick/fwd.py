"""fwd.py O2JSON: per-second trunk-frame travel, odometry yaw change and step count from odo2.py output."""
import json
import math
import sys
import time

o = json.load(open(sys.argv[1]))
print("row keys:", sorted(o[0].keys()))
t0 = o[0]["t"]
acc = {}
for k in range(1, len(o)):
    a, b = o[k - 1], o[k]
    dx, dy = b["x"] - a["x"], b["y"] - a["y"]
    c, s = math.cos(a["yaw"]), math.sin(a["yaw"])
    e = acc.setdefault(int(b["t"] - t0), dict(f=0.0, l=0.0, yaw=0.0, steps=0, vth=[], mode=set(), t=b["t"]))
    e["f"] += c * dx + s * dy
    e["l"] += -s * dx + c * dy
    e["yaw"] += math.degrees(b["yaw"] - a["yaw"])
    e["steps"] += 1 if b["st"] != a["st"] else 0
    e["vth"].append(b["vth"] or 0.0)
    e["mode"].add(b["mode"])
F = L = Y = 0.0
for i in sorted(acc):
    e = acc[i]
    v = sum(e["vth"]) / len(e["vth"])
    if abs(v) > 0.02:
        F += e["f"]; L += e["l"]; Y += e["yaw"]
    print(f"{time.strftime('%H:%M:%S', time.localtime(e['t']))} {'/'.join(sorted(map(str, e['mode']))):8s} vth {v:+.2f}  fwd {e['f'] * 100:+5.1f} cm  left {e['l'] * 100:+5.1f} cm  "
          f"foot-odometry yaw {e['yaw']:+5.1f} deg  steps {e['steps']}")
print(f"while a turn was commanded: forward {F * 100:+.1f} cm, left {L * 100:+.1f} cm, foot-odometry yaw {Y:+.0f} deg")
