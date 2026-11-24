"""One line per turn slice: stance before the turn and what happened. Usage: python3 turn_start_table.py SLICE.jsonl ...
Before = mean over the 0.3 s before the brain's turn input leaves zero. first_step = first time after that the trunk
roll leaves a 2 deg band around its value at the turn's start (a weight shift), in s; yaw = integrated body yaw rate."""
import json, math, sys
def ang(g): return math.degrees(math.atan2(g[0], -g[2])), math.degrees(math.atan2(g[1], -g[2]))
for path in sys.argv[1:]:
    rows = []
    for l in open(path):
        try: r = json.loads(l)
        except Exception: continue
        if r.get("action") and r.get("gb"): rows.append(r)
    i0 = next((i for i, r in enumerate(rows) if abs(r.get("turn", 0)) > 0.05), None)
    name = "/".join(path.split("/")[-2:])
    if i0 is None or i0 < 5:
        print(f"{name}: no turn start in slice"); continue
    pre = rows[max(0, i0 - 15):i0]
    p0 = sum(ang(r["gb"])[0] for r in pre) / len(pre); r0 = sum(ang(r["gb"])[1] for r in pre) / len(pre)
    q0 = pre[-1]["q"]
    t0 = rows[i0]["t"]; yaw = 0.0; first = None; peak = 0.0; smax = 0.0
    for a, b in zip(rows[i0:], rows[i0 + 1:]):
        if b.get("turn", 0) == 0 and b["t"] - t0 > 1.0: break
        yaw += math.degrees(b.get("gyro_body", [0, 0, 0])[2]) * (b["t"] - a["t"])
        smax = max(smax, abs(b.get("turn", 0)))
        roll = ang(b["gb"])[1]
        if first is None and abs(roll - r0) > 2.0: first = b["t"] - t0
    side = "right" if rows[i0]["turn"] < 0 else "left"
    print(f"{name}: {side} input_max {smax:.2f} before pitch {p0:+.1f} roll {r0:+.2f} "
          f"hipyaw R {math.degrees(q0[4]):+.1f} L {math.degrees(q0[9]):+.1f} hiproll R {math.degrees(q0[3]):+.1f} L {math.degrees(q0[8]):+.1f} | "
          f"yaw {yaw:+.0f} deg, weight shift at {'never' if first is None else f'{first:.2f} s'}")
