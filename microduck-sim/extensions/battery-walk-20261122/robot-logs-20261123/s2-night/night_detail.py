#!/usr/bin/env python3
"""Dense windows: stand onsets of the three restarts, the left-turn fall, walk goal-pos per joint,
and whether b1 stepped on forward commands in the scripted tests before 00:22:48."""
import math, os
import night_owner as no

D = os.path.dirname(os.path.abspath(__file__))
TK = no.TICK
O = []


def signs(rows):
    """per-joint sign between pos_tick and q (q_deg ~ s*(tick)*TK + c)."""
    s = []
    for j in range(14):
        xs = [(no.ticks(r["pos_tick"])[j], math.degrees(r["q"][j])) for r in rows if r.get("pos_tick")]
        a, b = min(xs), max(xs)
        s.append(1 if (b[1] - a[1]) * (b[0] - a[0]) >= 0 else -1)
    return s


def dense(rows, t0, t1, title, step=0.04):
    O.append(title)
    O.append("  time mode tq tilt pitch roll gyroY(deg/s) | goal-pos leg deg R_ank R_kne R_hpi R_hro R_hya L_ank L_kne L_hpi L_hro L_hya | cur_ma legs | head_p neck_p q | bat")
    nxt = t0
    for r in rows:
        if r["t"] < t0 or r["t"] < nxt:
            continue
        if r["t"] > t1:
            break
        nxt += step
        g, p = no.ticks(r.get("goal_tick")), no.ticks(r.get("pos_tick"))
        gp = " ".join(f"{(a - b) * TK:+5.1f}" for a, b in zip(g[:10], p[:10])) if g and p else "goal none"
        gy = math.degrees((r.get("gyro_body") or [0, 0, 0])[1])
        O.append(f"  {no.lt(r['t'])} {r['mode']} {int(bool(r['torque']))} {no.tilt(r):4.0f} {no.pitch(r):+4.0f} {no.roll(r):+4.0f} {gy:+5.0f} | {gp} | "
                 + " ".join(str(x) for x in (r.get("cur_ma") or [])[:10]) + f" | {math.degrees(r['q'][10]):.1f} {math.degrees(r['q'][11]):.1f} | {r['battery_dv']} imu_valid {r.get('imu_valid')}")
    O.append("")


def stand_onset(rows, name):
    i = next(k for k, r in enumerate(rows) if r.get("mode") == "stand" and no.ticks(r.get("goal_tick")))
    s = rows[i]
    fin = next((r for r in rows[i:] if r["t"] >= s["t"] + 3.0 and r.get("mode") == "stand"), None)
    if fin is None:
        fin = [r for r in rows[i:] if r.get("mode") == "stand"][-1]
    st = no.ticks(s["pos_tick"])
    fg = no.ticks(fin["goal_tick"])
    O.append(f"{name}: stand at {no.lt(s['t'])}; final goal read at {no.lt(fin['t'])}; bat {s['battery_dv']}; tilt {no.tilt(s):.1f} pitch {no.pitch(s):+.1f}")
    O.append("  final stand goal (raw tick deg): " + " ".join(f"{n} {(x - 2048) * TK:+.1f}" for n, x in zip(no.NAMES, fg)))
    O.append("  final goal minus start pos (deg): " + " ".join(f"{n} {(a - b) * TK:+.1f}" for n, a, b in zip(no.NAMES, fg, st)))
    return s["t"], fg


rows0, _ = no.load(no.L0, t1=no.epoch("23:56:00", "2026-11-23"))
rows1, _ = no.load(no.L1)
rows2, _ = no.load(no.L2)
O.append("pos_tick to q sign per joint (log1): " + " ".join(f"{n}{'+' if s > 0 else '-'}" for n, s in zip(no.NAMES, signs(rows1[:20000]))))
O.append("")
res = {}
for name, rows in (("log0 1123-235419", rows0), ("log1 1124-000156 start", rows1), ("log2 1124-003535", rows2)):
    t, fg = stand_onset(rows, name)
    res[name] = fg
    dense(rows, t - 0.3, t + 2.0, f"  dense {name} stand -0.3 s to +2.0 s")
k = list(res)
for a in k[:2]:
    O.append(f"final stand goal {a} minus log2 (deg): " + " ".join(f"{n} {(x - y) * TK:+.1f}" for n, x, y in zip(no.NAMES, res[a], res[k[2]])))
O.append("")
# monitor-period pose and current before stand in each (robot held or free?)
for name, rows in (("log0", rows0), ("log1", rows1), ("log2", rows2)):
    i = next(k2 for k2, r in enumerate(rows) if r.get("mode") == "stand")
    pre = [r for r in rows[:i] if r["t"] >= rows[i]["t"] - 2.0]
    if pre:
        g = [math.degrees((r.get("gyro_body") or [0, 0, 0])[1]) for r in pre]
        tl = [no.tilt(r) for r in pre]
        O.append(f"{name} 2 s before stand (monitor): tilt {min(tl):.1f}..{max(tl):.1f}, pitch-rate {min(g):+.1f}..{max(g):+.1f} deg/s, imu_valid {pre[-1].get('imu_valid')}, imu_age {pre[-1].get('imu_age')}")
O.append("")

# left-turn fall at 00:29:4x, dense
dense(rows1, no.epoch("00:29:44.8"), no.epoch("00:29:50.5"), "Left turn with head raised and the fall after it (0.1 s)", step=0.1)
# head/neck goal vs pos and cmd around that time
O.append("cmd and head goals 00:29:46.5 to 00:29:50.0 every 0.1 s: mode | cmd | head_p/neck_p q | goal raw head_p neck_p")
nxt = no.epoch("00:29:46.5")
for r in rows1:
    if r["t"] < nxt:
        continue
    if r["t"] > no.epoch("00:29:50.0"):
        break
    nxt += 0.1
    g = no.ticks(r.get("goal_tick"))
    O.append(f"  {no.lt(r['t'])} {r['mode']} slot={r['policy']} | {no.cshort(r.get('cmd'))} | {math.degrees(r['q'][10]):+.0f} {math.degrees(r['q'][11]):+.0f} | "
             + (f"{(g[10] - 2048) * TK:+.0f} {(g[11] - 2048) * TK:+.0f}" if g else "none") + f" | pitch {no.pitch(r):+.0f}")
O.append("")

# per-joint goal-pos snapshots in walk
O.append("Per-joint goal-pos (deg) snapshots, servo order R_ank R_kne R_hpi R_hro R_hya L_ank L_kne L_hpi L_hro L_hya")
for lbl, hms in (("walk idle default head", "00:25:00"), ("forward vx=0.25 head up", "00:29:10"), ("right turn head up", "00:30:11"),
                 ("walk idle head -0.25", "00:32:00"), ("fixed stand", "00:26:45")):
    t = no.epoch(hms)
    r = next(x for x in rows1 if x["t"] >= t)
    g, p = no.ticks(r.get("goal_tick")), no.ticks(r.get("pos_tick"))
    O.append(f"  {lbl} {no.lt(r['t'])} {r['mode']}: " + " ".join(f"{(a - b) * TK:+.1f}" for a, b in zip(g[:10], p[:10])) + " | cur " + " ".join(str(x) for x in r["cur_ma"][:10]))
O.append("")

# scripted tests before 00:22:48: forward and turn commands, did legs step?
O.append("Scripted motion commands before 00:22:48 (log1): did the legs step?")
pre = [r for r in rows1 if r["t"] < no.epoch("00:22:48")]
for s in no.segments(pre, lambda r: no.ckey(r.get("cmd"))):
    c = s[0].get("cmd") or {}
    if not any(abs(c.get(x, 0) or 0) > 0.01 for x in ("vx", "vy", "vtheta")):
        continue
    dur = s[-1]["t"] - s[0]["t"]
    if dur < 0.5:
        continue
    yaw, lkr, rkr, steps, mx, fall = no.seg_stats(s)
    O.append(f"  {no.lt(s[0]['t'])} {dur:4.1f}s [{no.cshort(c)}] mode={s[0]['mode']} steps~{steps} knees L{lkr:.0f}/R{rkr:.0f} yaw {yaw:+.0f} maxtilt {mx:.0f}" + (f" FALL +{fall[0]:.1f}s" if fall else ""))

with open(os.path.join(D, "detail_windows.txt"), "w") as f:
    f.write("\n".join(O) + "\n")
print(len(O))
