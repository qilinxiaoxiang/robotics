"""Read-only digest: what NEW (t1_s1_1499.onnx) does in the first seconds after the hand-over at zero command,
against OLD (rcn030_w918), cell 1701_s1, same seeds. Streams one tick log at a time (no folder loads).

Time t is seconds after the hand-over (sim t - STAND_S, STAND_S = 6.0 as y4_cell.py). The replayed command stays
zero until 7.276 s (head_pitch 0.85) and the first walking press at 10.431 s (y4-out/replays/1701_s1.json).
Both runs fill walk61 and stand61 with the same policy; before the first stepping press brain_sim_check runs the
"stand" slot, so NEW's early falls are NEW itself at zero command.
Measures:
- pitch = atan2(gb_x, -gb_z) (+ nose down), roll = atan2(gb_y, -gb_z), tilt = acos(-gb_z/|gb|); no IMU trim applied;
- goal pose: goal_tick converted to model rad with pi/joint_signs.py (as walk_brain.to_model);
- foot lift: tick-diag foot body z above that foot's median z over the last 0.5 s of the scripted stand by > 4 mm
  (rising edges = swings); airborne: tick-diag foot contact force fn == 0;
- action jumps: ticks where one of the 14 action entries changes by > 0.5 rad (compare.jumps), per s.
The log holds only the final action; there is no separate base-policy action, so the correction size is not read.
"""
import gzip
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
MS = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, os.path.join(MS, "guide", "firmware", "pi"))
from joint_signs import MOTOR_OFFSET as OFFSET, MOTOR_SIGN as SIGN  # noqa: E402

NEW = os.path.join(MS, "extensions/flight-20261110/train/aws/out/bw-t1-exam-s1/out/cells/bw-t1-exam-s1/1701_s1")
OLD = os.path.join(HERE, "y4-out/bw-y4-aws-3/cells/bw-y4-aws-3/1701_s1")
OUT = os.path.join(HERE, "t1_s1_standing_falls.txt")
STAND_S = 6.0
TICK = 2 * math.pi / 4096
NAMES = ["right_ankle", "right_knee", "right_hip_pitch", "right_hip_roll", "right_hip_yaw",
         "left_ankle", "left_knee", "left_hip_pitch", "left_hip_roll", "left_hip_yaw",
         "head_pitch", "neck_pitch", "head_yaw", "head_roll"]
SHORT = ["R_ank", "R_knee", "R_hpit", "R_hrol", "R_hyaw", "L_ank", "L_knee", "L_hpit", "L_hrol", "L_hyaw"]
FALLERS = [1, 11, 0, 13, 8]   # NEW's five earliest falls in 1701_s1 (1.28, 2.18, 2.22, 2.80, 2.94 s)
SURVIVORS = [2, 6]            # NEW first falls at 46.66 and 21.34 s
REPLAY = json.load(open(os.path.join(HERE, "y4-out/replays/1701_s1.json")))


def to_model(name, tick):
    return ((tick - 2048) * TICK - OFFSET[name]) * SIGN[name]


def cmd_at(t):
    c = {}
    for rt, rc in REPLAY:
        if rt <= t + 1e-9:
            c = rc
    return (float(c.get("vx") or 0), float(c.get("vy") or 0), float(c.get("vtheta") or 0))


def rows_of(path, t_end):
    op = gzip.open if path.endswith(".gz") else open
    with op(path, "rt") as f:
        for line in f:
            try:
                r = json.loads(line)
            except ValueError:
                break
            if r["t"] > STAND_S + t_end:
                break
            yield r


def load(folder, seed, t_end):
    p = os.path.join(folder, f"seed{seed}.ticks.jsonl")
    if not os.path.exists(p):
        p += ".gz"
    T, MODE, POL, GB, GOAL, ACT, ZL, ZR, FL, FR = ([] for _ in range(10))
    for r in rows_of(p, t_end):
        gb, gt, dg = r.get("gb"), r.get("goal_tick"), r.get("diag")
        if not gb or not gt or not dg:
            continue
        T.append(r["t"] - STAND_S)
        MODE.append(r["mode"])
        POL.append(r.get("policy") or "")
        GB.append(gb)
        GOAL.append([to_model(NAMES[i], gt[str(i + 1)]) for i in range(14)])
        a = r.get("action")
        ACT.append(a[:14] if a else [np.nan] * 14)
        ZL.append(dg["left"]["pos"][2]); ZR.append(dg["right"]["pos"][2])
        FL.append(dg["left"]["fn"]); FR.append(dg["right"]["fn"])
    d = {k: np.array(v, float) for k, v in dict(t=T, gb=GB, goal=GOAL, act=ACT, zl=ZL, zr=ZR, fl=FL, fr=FR).items()}
    d["mode"], d["pol"] = np.array(MODE), np.array(POL)
    g = d["gb"]
    d["pitch"] = np.degrees(np.arctan2(g[:, 0], -g[:, 2]))
    d["roll"] = np.degrees(np.arctan2(g[:, 1], -g[:, 2]))
    d["tilt"] = np.degrees(np.arccos(np.clip(-g[:, 2] / np.linalg.norm(g, axis=1), -1, 1)))
    st = (d["t"] < 0) & (d["t"] >= -0.5)
    d["refl"], d["refr"] = np.median(d["zl"][st]), np.median(d["zr"][st])
    d["liftl"] = d["zl"] - d["refl"] > 0.004
    d["liftr"] = d["zr"] - d["refr"] > 0.004
    return d


def edges(b):
    return int(np.sum(b[1:] & ~b[:-1]))


def jumps(act, t):
    if len(t) < 2:
        return float("nan")
    da = np.abs(np.diff(act, axis=0))
    ok = np.isfinite(da).all(axis=1)
    return int(((da.max(axis=1) > 0.5) & ok).sum()) / (t[-1] - t[0] + 0.02)


def fall_t(d):
    k = np.where((d["t"] >= 0) & (d["tilt"] > 30))[0]
    return float(d["t"][k[0]]) if len(k) else None


def dom_freq(x, t):
    if len(x) < 20:
        return float("nan"), float("nan")
    x = x - np.polyval(np.polyfit(t, x, 1), t)
    dt = float(np.median(np.diff(t)))
    f = np.fft.rfftfreq(len(x), dt)
    s = np.abs(np.fft.rfft(x * np.hanning(len(x))))
    s[0] = 0
    s[f < 0.4] = 0
    i = int(np.argmax(s))
    return float(f[i]), float(np.std(x) * 2 * math.sqrt(2))  # freq, approx peak-to-peak deg


def window(d, a, b):
    return (d["t"] >= a) & (d["t"] < b)


def stats(d, a, b):
    k = window(d, a, b)
    t = d["t"][k]
    if len(t) < 3:
        return None
    span = t[-1] - t[0] + 0.02
    fp, pp = dom_freq(d["pitch"][k], t)
    return dict(n=len(t), span=span, pitch_mean=float(np.mean(d["pitch"][k])), roll_mean=float(np.mean(d["roll"][k])),
                pitch_sd=float(np.std(d["pitch"][k])), roll_sd=float(np.std(d["roll"][k])),
                swl=edges(d["liftl"][k]) / span, swr=edges(d["liftr"][k]) / span,
                airl=float(np.mean(d["fl"][k] == 0)), airr=float(np.mean(d["fr"][k] == 0)),
                jumps=jumps(d["act"][k], t), f_pitch=fp, pp_pitch=pp,
                maxlift_l=float(np.max(d["zl"][k] - d["refl"]) * 1000), maxlift_r=float(np.max(d["zr"][k] - d["refr"]) * 1000))


def fmt_stats(s):
    if s is None:
        return "no rows"
    return (f"pitch {s['pitch_mean']:+.1f}+-{s['pitch_sd']:.1f} deg, roll {s['roll_mean']:+.1f}+-{s['roll_sd']:.1f} deg, "
            f"swings L {s['swl']:.2f} R {s['swr']:.2f} /s, airborne L {100*s['airl']:.0f}% R {100*s['airr']:.0f}%, "
            f"max lift L {s['maxlift_l']:.1f} R {s['maxlift_r']:.1f} mm, jumps {s['jumps']:.2f} /s, "
            f"pitch osc {s['f_pitch']:.2f} Hz ~{s['pp_pitch']:.1f} deg p-p")


def handover(d):
    pre = np.where(d["t"] < 0)[0]
    post = np.where((d["t"] >= 0) & (d["t"] < 0.5))[0]
    g0 = d["goal"][pre[-1], :10]
    dg = d["goal"][post, :10] - g0
    first = dg[0]
    peak = dg[np.argmax(np.abs(dg), axis=0), np.arange(10)]
    mean = dg.mean(axis=0)
    return first, peak, mean, d["pol"][post[0]]


def recovery(d, tf):
    t_end = tf if tf is not None else 10.0
    k = np.where((d["t"] >= 0) & (d["t"] <= t_end) & (d["tilt"] > 5))[0]
    if not len(k):
        return "tilt never passed 5 deg"
    i5 = k[0]
    msg = f"tilt>5 at {d['t'][i5]:.2f} s (pitch {d['pitch'][i5]:+.1f}, roll {d['roll'][i5]:+.1f})"
    lift = np.where((np.arange(len(d["t"])) >= i5) & (d["t"] <= t_end) & (d["liftl"] | d["liftr"]))[0]
    lift_before = np.any((d["liftl"] | d["liftr"])[(d["t"] >= 0) & (d["t"] < d["t"][i5])])
    if len(lift):
        j = lift[0]
        foot = "L" if d["liftl"][j] else "R"
        n_after = edges(d["liftl"][i5:j + 200]) + edges(d["liftr"][i5:j + 200])
        msg += (f"; first lift after it: {foot} foot at {d['t'][j]:.2f} s, tilt {d['tilt'][j]:.1f} deg "
                f"(pitch {d['pitch'][j]:+.1f}, roll {d['roll'][j]:+.1f})")
    else:
        msg += "; no foot lift > 4 mm after it"
    msg += f"; any lift before tilt>5: {'yes' if lift_before else 'no'}"
    if tf is not None:
        kk = (d["t"] >= d["t"][i5]) & (d["t"] <= tf)
        msg += (f"; swings tilt5->fall L {edges(d['liftl'][kk])} R {edges(d['liftr'][kk])} in "
                f"{tf - d['t'][i5]:.2f} s")
        k1 = (d["t"] >= tf - 1.0) & (d["t"] <= tf)
        lifted = np.where(k1 & (d["liftl"] | d["liftr"]))[0]
        last = (f"last lift at {d['t'][lifted[-1]]:.2f} s, tilt {d['tilt'][lifted[-1]]:.1f} deg"
                if len(lifted) else "no lift")
        msg += (f"; last 1 s before fall: swings L {edges(d['liftl'][k1])} R {edges(d['liftr'][k1])}, airborne "
                f"L {100*np.mean(d['fl'][k1] == 0):.0f}% R {100*np.mean(d['fr'][k1] == 0):.0f}%, {last}, "
                f"tilt 1 s before fall {d['tilt'][k1][0]:.1f} deg")
    return msg


def timeline(d, tf):
    t_end = min(tf if tf is not None else 10.0, 10.0)
    out = []
    for ts in np.arange(0, t_end + 1e-9, 0.2):
        i = int(np.argmin(np.abs(d["t"] - ts)))
        out.append(f"{d['pitch'][i]:+.1f}/{d['roll'][i]:+.1f}")
    return " ".join(out)


def zero_stretches(d, t_end):
    """zero-command stretches after a press, from the replay (t after hand-over)."""
    segs, cur = [], None
    for ts in np.arange(0, t_end, 0.02):
        z = cmd_at(ts) == (0.0, 0.0, 0.0)
        if z and cur is None:
            cur = ts
        if not z and cur is not None:
            segs.append((cur, ts)); cur = None
    if cur is not None:
        segs.append((cur, t_end))
    return segs


def main():
    L = []
    P = L.append
    P("t1_s1_standing_falls: NEW = t1_s1_1499.onnx (bw-t1-exam-s1), OLD = rcn030_w918 (bw-y4-aws-3), cell 1701_s1")
    P("t = s after the hand-over from the 6.0 s scripted stand. Command zero until 10.431 s (first press); "
      "head_pitch 0.85 command at 7.276 s.")
    P("pitch + = nose down, from gb, no IMU trim. Script: t1_s1_standing_falls.py (definitions in its docstring).")
    P("Log holds only the final action (no base-policy action column): correction size NOT readable.")
    P("")
    res = {}
    for seed in FALLERS + SURVIVORS:
        t_end = 26.0 if seed in SURVIVORS else 10.5
        for tag, folder in (("NEW", NEW), ("OLD", OLD)):
            d = load(folder, seed, t_end)
            tf = fall_t(d)
            res[(tag, seed)] = (d, tf)
            first, peak, mean, pol0 = handover(d)
            P(f"== seed {seed} {tag}: first fall {tf if tf is not None else 'none'} s (to {d['t'][-1]:.1f} s read), "
              f"slot at hand-over '{pol0}', pitch at hand-over {d['pitch'][np.argmax(d['t'] >= 0)]:+.1f} deg")
            P("  Q1 goal - last stand goal (rad), legs " + " ".join(SHORT))
            P("     first tick " + " ".join(f"{x:+.3f}" for x in first))
            P("     peak 0-0.5s " + " ".join(f"{x:+.3f}" for x in peak))
            P("     mean 0-0.5s " + " ".join(f"{x:+.3f}" for x in mean))
            P(f"     |peak| max {np.max(np.abs(peak)):.3f} rad at {SHORT[int(np.argmax(np.abs(peak)))]}; "
              f"sum|mean| {np.sum(np.abs(mean)):.3f} rad")
            e = min(tf, 10.0) if tf is not None else 10.0
            P(f"  Q2 0->{e:.1f} s: " + fmt_stats(stats(d, 0, e)))
            P("     pitch/roll every 0.2 s: " + timeline(d, tf))
            P("  Q3 " + recovery(d, tf))
            if seed in SURVIVORS:
                for a, b in zero_stretches(d, min(d["t"][-1], 26.0)):
                    if b - a < 1.0:
                        continue
                    if tf is not None and a >= tf:
                        break
                    bb = min(b, tf) if tf is not None else b
                    P(f"  Q4 zero cmd {a:.2f}-{bb:.2f} s: " + fmt_stats(stats(d, a, bb)))
            P("")
            del d
    # Q5 compact comparison: standing 0-1 s and 0-min(fall,10) s
    P("== Q5 summary, mean over the 7 seeds (0-1 s and 0-min(fall,10) s)")
    for tag in ("NEW", "OLD"):
        s1, s2 = [], []
        for seed in FALLERS + SURVIVORS:
            d, tf = res[(tag, seed)]
            s1.append(stats(d, 0, 1.0))
            s2.append(stats(d, 0, min(tf, 10.0) if tf is not None else 10.0))
        def m(S, k):
            return float(np.nanmean([x[k] for x in S if x]))
        P(f"  {tag}: 0-1 s pitch {m(s1,'pitch_mean'):+.1f} roll {m(s1,'roll_mean'):+.1f} deg; whole: pitch "
          f"{m(s2,'pitch_mean'):+.1f}+-{m(s2,'pitch_sd'):.1f} roll {m(s2,'roll_mean'):+.1f}+-{m(s2,'roll_sd'):.1f} deg, "
          f"swings L {m(s2,'swl'):.2f} R {m(s2,'swr'):.2f} /s, jumps {m(s2,'jumps'):.2f} /s, pitch osc "
          f"{m(s2,'f_pitch'):.2f} Hz {m(s2,'pp_pitch'):.1f} deg p-p")
    open(OUT, "w").write("\n".join(L) + "\n")
    print("\n".join(L))


if __name__ == "__main__":
    main()
