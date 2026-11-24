#!/usr/bin/env python3
"""Read-only analysis of the 2026-11-24 night logs: owner phone session, head episodes,
bend/sit, fixed-stand fall after the b2 restart, and the two safe restarts."""
import json, math, sys, os
from datetime import datetime
from zoneinfo import ZoneInfo

TZ = ZoneInfo("America/New_York")
D = os.path.dirname(os.path.abspath(__file__))
L1 = os.path.join(D, "duck_wired_log_deploy1124-000156.jsonl")
L2 = os.path.join(D, "duck_wired_log_deploy1124-003535.jsonl")
L0 = os.path.join(D, "duck_wired_log_deploy1123-235419.jsonl")
TICK = 0.0879
NAMES = ["R_ank", "R_kne", "R_hpi", "R_hro", "R_hya", "L_ank", "L_kne", "L_hpi", "L_hro", "L_hya",
         "head_p", "neck_p", "head_y", "head_r"]
KEEP = ("t", "mode", "policy", "cmd", "q", "gb", "gyro_body", "action", "turn", "battery_dv",
        "torque", "goal_tick", "pos_tick", "cur_ma", "hw_faults", "imu_valid", "imu_age", "loop_ms")


def lt(t):
    return datetime.fromtimestamp(t, TZ).strftime("%H:%M:%S.%f")[:-4]


def epoch(hms, day="2026-11-24"):
    return datetime.fromisoformat(f"{day}T{hms}").replace(tzinfo=TZ).timestamp()


def load(path, t0=None, t1=None):
    rows, bad = [], 0
    with open(path) as f:
        for line in f:
            try:
                r = json.loads(line)
            except Exception:
                bad += 1
                continue
            t = r.get("t")
            if t is None:
                continue
            if t0 is not None and t < t0:
                continue
            if t1 is not None and t > t1:
                break
            rows.append({k: r.get(k) for k in KEEP})
    return rows, bad


def tilt(r):
    gb = r.get("gb")
    if not gb:
        return float("nan")
    z = max(-1.0, min(1.0, -gb[2]))
    return math.degrees(math.acos(z))


def pitch(r):
    gb = r["gb"]
    return math.degrees(math.atan2(gb[0], -gb[2]))


def roll(r):
    gb = r["gb"]
    return math.degrees(math.atan2(gb[1], -gb[2]))


def deg(x):
    return math.degrees(x)


def ticks(v):
    if v is None:
        return None
    if isinstance(v, dict):
        return [v.get(str(i + 1)) for i in range(14)]
    return list(v)


def cshort(c):
    if not c:
        return "{}"
    parts = [str(c.get("mode"))]
    for k in ("vx", "vy", "vtheta"):
        if k in c and c[k] not in (0, 0.0, None):
            parts.append(f"{k}={c[k]:.2f}" if isinstance(c[k], (int, float)) else f"{k}={c[k]}")
    if "head" in c and c["head"]:
        h = c["head"]
        parts.append("head{" + ",".join(f"{k}={v:.2f}" if isinstance(v, (int, float)) else f"{k}={v}"
                                       for k, v in sorted(h.items())) + "}")
    for k in sorted(c):
        if k not in ("mode", "vx", "vy", "vtheta", "head"):
            parts.append(f"{k}={c[k]}")
    return " ".join(parts)


def ckey(c):
    if not c:
        return "{}"
    d = {}
    for k, v in c.items():
        if isinstance(v, float):
            d[k] = round(v / 0.05) * 0.05
        elif isinstance(v, dict):
            d[k] = {a: (round(b / 0.05) * 0.05 if isinstance(b, float) else b) for a, b in v.items()}
        else:
            d[k] = v
    return json.dumps(d, sort_keys=True)


def head_nondefault(c):
    h = (c or {}).get("head")
    if not h:
        return False
    for k, v in h.items():
        dflt = 0.349 if k in ("neck_pitch", "head_pitch") else 0.0
        if isinstance(v, (int, float)) and abs(v - dflt) > 0.02:
            return True
    return False


def seg_stats(rows):
    """yaw turned deg, knee ranges, step count, max tilt, fall."""
    yaw = 0.0
    for a, b in zip(rows, rows[1:]):
        g = a.get("gyro_body")
        if g:
            yaw += math.degrees(g[2]) * (b["t"] - a["t"])
    lk = [deg(r["q"][6]) for r in rows if r.get("q")]
    rk = [deg(r["q"][1]) for r in rows if r.get("q")]
    # step count: sign changes of (L_hip_pitch - R_hip_pitch) about its mean, with hysteresis
    d = [deg(r["q"][7]) + deg(r["q"][2]) for r in rows if r.get("q")]  # hip pitches are mirrored
    steps = 0
    if d:
        m = sum(d) / len(d)
        s = 0
        for x in d:
            if x - m > 1.5 and s <= 0:
                steps += 1 if s < 0 else 0
                s = 1
            elif x - m < -1.5 and s >= 0:
                steps += 1 if s > 0 else 0
                s = -1
    tl = [tilt(r) for r in rows]
    mx = max(tl) if tl else float("nan")
    fall = None
    for r in rows:
        if tilt(r) > 45:
            fall = (r["t"] - rows[0]["t"], pitch(r), roll(r))
            break
    return yaw, (max(lk) - min(lk) if lk else 0), (max(rk) - min(rk) if rk else 0), steps, mx, fall


def fdir(p, rl):
    if abs(p) >= abs(rl):
        return "forward" if p > 0 else "backward"
    return "right" if rl > 0 else "left"


def segments(rows, keyf):
    segs, cur = [], []
    for r in rows:
        if cur and keyf(r) != keyf(cur[0]):
            segs.append(cur)
            cur = []
        cur.append(r)
    if cur:
        segs.append(cur)
    return segs


def main():
    out = {}
    # ---------- log 1 full load ----------
    rows1, bad1 = load(L1)
    t_split = epoch("00:22:48")
    t_end = epoch("00:34:10")
    chk = []
    prev = 0
    for r in rows1:
        if r["t"] >= t_split:
            break
        tt = tilt(r)
        if tt > 45 and prev <= 45:
            chk.append(f"{lt(r['t'])} tilt {tt:.0f} pitch {pitch(r):+.0f} roll {roll(r):+.0f} mode {r['mode']}")
        prev = tt
    own = [r for r in rows1 if t_split < r["t"] <= t_end + 30]

    # ---------- item 1 timeline ----------
    L = [f"Log 1 rows {len(rows1)} (unparsable {bad1}); {lt(rows1[0]['t'])} to {lt(rows1[-1]['t'])}",
         "Parse check, tilt>45 crossings before 00:22:48: " + ("; ".join(chk) if chk else "NONE"),
         f"Owner session rows {len(own)} ({lt(own[0]['t'])} to {lt(own[-1]['t'])})", ""]
    segs = segments(own, lambda r: (ckey(r.get("cmd")), r.get("mode"), r.get("policy")))
    # merge segments shorter than 0.3 s into the previous one for the listing
    merged = []
    for s in segs:
        if merged and (s[-1]["t"] - s[0]["t"] < 0.3) and ckey(s[0].get("cmd")) == ckey(merged[-1][0].get("cmd")):
            merged[-1].extend(s)
        else:
            merged.append(s)
    lines = []
    for s in merged:
        yaw, lkr, rkr, steps, mx, fall = seg_stats(s)
        dur = s[-1]["t"] - s[0]["t"]
        fl = f" FALL {fdir(fall[1], fall[2])} at +{fall[0]:.1f}s" if fall else ""
        lines.append(f"{lt(s[0]['t'])} {dur:5.1f}s mode={s[0]['mode']} slot={s[0]['policy']} cmd[{cshort(s[0].get('cmd'))}] "
                     f"yaw {yaw:+.0f}deg knees L{lkr:.0f}/R{rkr:.0f}deg steps~{steps} maxtilt {mx:.0f}{fl}")
    L.append(f"Segments (cmd/mode/slot changes): {len(lines)}")
    if len(lines) > 60:
        # keep lines with motion, head, falls, mode changes; drop idle repeats
        keep = [x for x in lines if ("vx=" in x or "vtheta=" in x or "vy=" in x or "head{" in x or "FALL" in x
                                     or "mode=walk" not in x)]
        L.append(f"(listing {min(60, len(keep))} of {len(lines)}: motion, head, fall or non-walk segments)")
        lines = keep[:60]
    L += lines
    out["owner_timeline.txt"] = L

    # ---------- item 2 head episodes ----------
    H = ["Head episodes (cmd head dict non-default) in owner session", ""]
    hsegs = segments(own, lambda r: head_nondefault(r.get("cmd")))
    for i, s in enumerate(hsegs):
        if not head_nondefault(s[0].get("cmd")):
            continue
        t0, t1 = s[0]["t"], s[-1]["t"]
        before = [r for r in own if t0 - 3 <= r["t"] < t0 and r.get("gb")]
        after_idle = [r for r in s if not any(abs((r.get("cmd") or {}).get(k, 0) or 0) > 0.01 for k in ("vx", "vy", "vtheta"))]
        H.append(f"EPISODE {lt(t0)} to {lt(t1)} ({t1 - t0:.1f}s)")
        heads = sorted({json.dumps((r.get("cmd") or {}).get("head"), sort_keys=True) for r in s})
        H.append(f"  head cmds seen ({len(heads)}): " + " | ".join(heads[:6]) + (" ..." if len(heads) > 6 else ""))
        if before:
            H.append(f"  before: trunk pitch {sum(pitch(r) for r in before) / len(before):+.1f} head_p {deg(before[-1]['q'][10]):.1f} neck_p {deg(before[-1]['q'][11]):.1f} mode {before[-1]['mode']}")
        if after_idle:
            a = after_idle[-20:]
            H.append(f"  idle with head cmd (last 0.4s of idle): trunk pitch {sum(pitch(r) for r in a) / len(a):+.1f} head_p {deg(a[-1]['q'][10]):.1f} neck_p {deg(a[-1]['q'][11]):.1f}")
        subs = segments(s, lambda r: ckey(r.get("cmd")))
        for ss in subs:
            c = ss[0].get("cmd") or {}
            moving = any(abs(c.get(k, 0) or 0) > 0.01 for k in ("vx", "vy", "vtheta"))
            if not moving and ss[-1]["t"] - ss[0]["t"] < 1.0:
                continue
            yaw, lkr, rkr, steps, mx, fall = seg_stats(ss)
            dur = ss[-1]["t"] - ss[0]["t"]
            hp = [deg(r["q"][10]) for r in ss]
            npi = [deg(r["q"][11]) for r in ss]
            tp = [pitch(r) for r in ss]
            fl = f" FALL {fdir(fall[1], fall[2])} +{fall[0]:.1f}s" if fall else ""
            H.append(f"  {lt(ss[0]['t'])} {dur:4.1f}s [{cshort(c)}] mode={ss[0]['mode']} steps~{steps} knees L{lkr:.0f}/R{rkr:.0f} "
                     f"yaw {yaw:+.0f}deg ({yaw / max(dur, 0.1):+.0f}deg/s) head_p {min(hp):.0f}..{max(hp):.0f} neck_p {min(npi):.0f}..{max(npi):.0f} "
                     f"trunk pitch {min(tp):+.0f}..{max(tp):+.0f} maxtilt {mx:.0f}{fl}")
            if moving and (c.get("vtheta") or 0) < -0.01:
                H.append("    right-turn trace every 0.2 s (servo head_p, neck_p | action[5] neck,[6] head_p,[7] yaw,[8] roll | cmd head):")
                nxt = ss[0]["t"]
                for r in ss + [x for x in own if ss[-1]["t"] < x["t"] <= ss[-1]["t"] + 1.0]:
                    if r["t"] >= nxt:
                        a = r.get("action") or [float("nan")] * 14
                        H.append(f"    {lt(r['t'])} head_p {deg(r['q'][10]):5.1f} neck_p {deg(r['q'][11]):5.1f} | "
                                 f"act {a[5]:+.3f} {a[6]:+.3f} {a[7]:+.3f} {a[8]:+.3f} | {json.dumps((r.get('cmd') or {}).get('head'))} pitch {pitch(r):+.0f}")
                        nxt += 0.2
        H.append("")
    # default-head motion comparisons
    H.append("Owner motion commands at default head (for comparison):")
    for s in segments(own, lambda r: ckey(r.get("cmd"))):
        c = s[0].get("cmd") or {}
        if head_nondefault(c) or not any(abs(c.get(k, 0) or 0) > 0.01 for k in ("vx", "vy", "vtheta")):
            continue
        yaw, lkr, rkr, steps, mx, fall = seg_stats(s)
        dur = s[-1]["t"] - s[0]["t"]
        if dur < 0.3:
            continue
        fl = f" FALL {fdir(fall[1], fall[2])} +{fall[0]:.1f}s" if fall else ""
        H.append(f"  {lt(s[0]['t'])} {dur:4.1f}s [{cshort(c)}] mode={s[0]['mode']} steps~{steps} knees L{lkr:.0f}/R{rkr:.0f} yaw {yaw:+.0f} "
                 f"({yaw / max(dur, 0.1):+.0f}deg/s) head_p {deg(s[-1]['q'][10]):.0f} neck_p {deg(s[-1]['q'][11]):.0f} maxtilt {mx:.0f}{fl}")
    out["owner_head_episodes.txt"] = H

    # ---------- item 3 bend and sit ----------
    B = ["Bend (groundpick) and sit stretches in owner session, trace every 0.2 s + 3 s after", ""]
    msegs = segments(own, lambda r: (r.get("mode") in ("groundpick", "sit")) or ((r.get("cmd") or {}).get("mode") in ("groundpick", "sit")))
    for s in msegs:
        if not ((s[0].get("mode") in ("groundpick", "sit")) or ((s[0].get("cmd") or {}).get("mode") in ("groundpick", "sit"))):
            continue
        t0, t1 = s[0]["t"], s[-1]["t"]
        B.append(f"STRETCH {lt(t0)} to {lt(t1)} ({t1 - t0:.1f}s)")
        prev_mode = None
        nxt = t0
        for r in [x for x in own if t0 - 0.4 <= x["t"] <= t1 + 3.0]:
            if r["t"] >= nxt or r.get("mode") != prev_mode:
                q = r["q"]
                B.append(f"  {lt(r['t'])} mode={r['mode']} slot={r['policy']} cmd[{cshort(r.get('cmd'))}] tilt {tilt(r):4.0f} pitch {pitch(r):+4.0f} roll {roll(r):+3.0f} "
                         f"hip_p R{deg(q[2]):+.0f}/L{deg(q[7]):+.0f} knee R{deg(q[1]):+.0f}/L{deg(q[6]):+.0f} ank R{deg(q[0]):+.0f}/L{deg(q[5]):+.0f} head_p {deg(q[10]):.0f} neck_p {deg(q[11]):.0f}")
                prev_mode = r.get("mode")
                if r["t"] >= nxt:
                    nxt += 0.2
        B.append("")
    out["owner_bend_sit.txt"] = B

    # ---------- item 4 fixed-stand fall, log 2 ----------
    rows2, bad2 = load(L2)
    F = [f"Log 2 rows {len(rows2)} (unparsable {bad2}); {lt(rows2[0]['t'])} to {lt(rows2[-1]['t'])}", ""]

    def trace(rows, t0, t1, title):
        T = [title, "  time mode torque tilt pitch | leg q deg R_ank R_kne R_hpi R_hro R_hya L_ank L_kne L_hpi L_hro L_hya | goal-pos deg (same order) | cur_ma legs | head_p neck_p | bat_dv | cmd"]
        nxt = t0
        for r in rows:
            if r["t"] < t0:
                continue
            if r["t"] > t1:
                break
            if r["t"] < nxt:
                continue
            nxt += 0.2
            q = r["q"]
            g, p = ticks(r.get("goal_tick")), ticks(r.get("pos_tick"))
            if g and p:
                gp = " ".join(f"{(a - b) * TICK:+5.1f}" if a is not None and b is not None else "  nan" for a, b in zip(g[:10], p[:10]))
            else:
                gp = "goal none"
            cm = r.get("cur_ma") or []
            T.append(f"  {lt(r['t'])} {r['mode']} {int(bool(r['torque']))} {tilt(r):4.0f} {pitch(r):+4.0f} | "
                     + " ".join(f"{deg(x):+5.1f}" for x in q[:10]) + f" | {gp} | " + " ".join(str(x) for x in cm[:10])
                     + f" | {deg(q[10]):.1f} {deg(q[11]):.1f} | {r['battery_dv']} | {cshort(r.get('cmd'))}")
        return T

    F += trace(rows2, epoch("00:35:36"), epoch("00:36:10"), "Log 2 trace 00:35:36 to 00:36:10")

    def first_stand_goal(rows):
        for i, r in enumerate(rows):
            if r.get("mode") == "stand" and ticks(r.get("goal_tick")):
                return i, r
        return None, None

    def pose_line(lbl, tk):
        return f"  {lbl}: " + " ".join(f"{n} {(x - 2048) * TICK:+.1f}" if x is not None else f"{n} nan" for n, x in zip(NAMES, tk))

    F.append("")
    i2, s2 = first_stand_goal(rows2)
    last1 = [r for r in rows1[-50:] if r.get("pos_tick")]
    F.append("Stand goal vs pose before restart (tick-2048 in deg, servo order)")
    if s2:
        F.append(f"  log2 first stand row {lt(s2['t'])} cmd[{cshort(s2.get('cmd'))}]")
        F.append(pose_line("log2 stand goal", ticks(s2["goal_tick"])))
        # goal some 1 s later in case it ramps
        for dt in (0.5, 2.0, 5.0):
            later = [r for r in rows2[i2:] if r["t"] >= s2["t"] + dt and ticks(r.get("goal_tick"))]
            if later:
                F.append(pose_line(f"log2 goal +{dt}s", ticks(later[0]["goal_tick"])))
    if last1:
        r = last1[-1]
        F.append(f"  log1 last row {lt(r['t'])} mode {r['mode']} tilt {tilt(r):.0f} pitch {pitch(r):+.0f} cmd[{cshort(r.get('cmd'))}] bat {r['battery_dv']}")
        F.append(pose_line("log1 last pos", ticks(r["pos_tick"])))
        if ticks(r.get("goal_tick")):
            F.append(pose_line("log1 last goal", ticks(r["goal_tick"])))
        if s2:
            g2 = ticks(s2["goal_tick"]); p1 = ticks(r["pos_tick"])
            F.append("  log2 stand goal minus log1 last pos (deg): " + " ".join(
                f"{n} {(a - b) * TICK:+.1f}" for n, a, b in zip(NAMES, g2, p1) if a is not None and b is not None))
            g1 = ticks(r.get("goal_tick"))
            if g1:
                F.append("  log2 stand goal minus log1 last goal (deg): " + " ".join(
                    f"{n} {(a - b) * TICK:+.1f}" for n, a, b in zip(NAMES, g2, g1) if a is not None and b is not None))
    F.append("")
    F.append("Battery over log 1 in 5-minute steps (min, max battery_dv):")
    t = rows1[0]["t"]
    while t < rows1[-1]["t"]:
        b = [r["battery_dv"] for r in rows1 if t <= r["t"] < t + 300 and r.get("battery_dv") is not None]
        if b:
            F.append(f"  {lt(t)} min {min(b)} max {max(b)}")
        t += 300
    b = [r["battery_dv"] for r in rows2 if r.get("battery_dv") is not None]
    F.append(f"  log2 whole: min {min(b)} max {max(b)}")
    out["standfall_log2.txt"] = F

    # ---------- item 5 safe restarts ----------
    S = ["Safe restarts: moment mode becomes stand", ""]
    rows0, bad0 = load(L0, t1=None)
    for name, rows in (("log1 1124-000156", rows1), ("log0 1123-235419", rows0)):
        st = rows[0]["t"]
        first60 = [r for r in rows if r["t"] <= st + 60]
        S.append(f"{name}: start {lt(st)}; modes in first 60 s: " + ", ".join(
            f"{lt(sg[0]['t'])} {sg[0]['mode']} cmd[{cshort(sg[0].get('cmd'))}]" for sg in segments(first60, lambda r: (r.get('mode'), ckey(r.get('cmd'))))[:12]))
        i, s = first_stand_goal(rows)
        if s is None:
            S.append("  no stand row with goal")
            continue
        S.append(f"  first stand {lt(s['t'])} cmd[{cshort(s.get('cmd'))}] bat {s['battery_dv']} tilt {tilt(s):.0f} pitch {pitch(s):+.0f}")
        S.append(pose_line("stand goal", ticks(s["goal_tick"])))
        prev = rows[max(0, i - 1)]
        if ticks(prev.get("pos_tick")):
            S.append(pose_line("pos at handover", ticks(prev["pos_tick"])))
        if s2:
            S.append("  this stand goal minus log2 stand goal (deg): " + " ".join(
                f"{n} {(a - b) * TICK:+.1f}" for n, a, b in zip(NAMES, ticks(s["goal_tick"]), ticks(s2["goal_tick"])) if a is not None and b is not None))
        S += trace(rows, s["t"] - 2, s["t"] + 15, f"  trace {name} stand -2 s to +15 s")
        S.append("")
    # the log-2 stand handover state for symmetry
    if s2:
        S.append(f"log2: first stand {lt(s2['t'])} bat {s2['battery_dv']} tilt {tilt(s2):.0f} pitch {pitch(s2):+.0f}")
        prev = rows2[max(0, i2 - 1)]
        if ticks(prev.get("pos_tick")):
            S.append(pose_line("pos at handover", ticks(prev["pos_tick"])))
    out["standfall_safe_restarts.txt"] = S

    for fn, lines in out.items():
        with open(os.path.join(D, fn), "w") as f:
            f.write("\n".join(lines) + "\n")
        print(fn, len(lines))


if __name__ == "__main__":
    main()
