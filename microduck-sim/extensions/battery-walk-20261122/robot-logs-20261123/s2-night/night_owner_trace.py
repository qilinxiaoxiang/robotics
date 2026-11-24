#!/usr/bin/env python3
"""Dense 0.1 s trace of the owner phone session (00:22:48 to 00:34:40) from log 1, plus full segment list."""
import json, math, os
from datetime import datetime
from zoneinfo import ZoneInfo
import night_owner as no

D = os.path.dirname(os.path.abspath(__file__))
rows, _ = no.load(no.L1, t0=no.epoch("00:22:48"), t1=no.epoch("00:34:40"))
TK = no.TICK
out = ["time mode slot act? | cmd | tilt pitch roll yawrate | knee R/L hip_p R/L | head_p neck_p (goal head_p neck_p) | act neck headp | turn | legs goal-pos max"]
nxt = rows[0]["t"]
for r in rows:
    if r["t"] < nxt:
        continue
    nxt += 0.1
    q = r["q"]
    g, p = no.ticks(r.get("goal_tick")), no.ticks(r.get("pos_tick"))
    gh = f"{(g[10] - 2048) * TK:+.0f} {(g[11] - 2048) * TK:+.0f}" if g and g[10] is not None else "none"
    gp = max(abs((a - b) * TK) for a, b in zip(g[:10], p[:10]) if a is not None and b is not None) if g and p else float("nan")
    a = r.get("action")
    an = f"{a[5]:+.2f} {a[6]:+.2f}" if a else "null"
    gy = (r.get("gyro_body") or [0, 0, 0])[2]
    out.append(f"{no.lt(r['t'])} {r['mode']} {r['policy']} | {no.cshort(r.get('cmd'))} | {no.tilt(r):3.0f} {no.pitch(r):+4.0f} {no.roll(r):+4.0f} {math.degrees(gy):+5.0f} | "
               f"{no.deg(q[1]):+4.0f}/{no.deg(q[6]):+4.0f} {no.deg(q[2]):+4.0f}/{no.deg(q[7]):+4.0f} | {no.deg(q[10]):+4.0f} {no.deg(q[11]):+4.0f} ({gh}) | {an} | {r.get('turn')} | {gp:.1f} | bat {r['battery_dv']} tq {int(bool(r['torque']))}")
with open(os.path.join(D, "owner_trace_0p1s.txt"), "w") as f:
    f.write("\n".join(out) + "\n")
print(len(out))
