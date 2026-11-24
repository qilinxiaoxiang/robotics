"""1 s timeline before each fall of the 17:18:56 rcn030_w918 log, and zero-command thrash measure for every zero run.
Uses evening.py's loader. Mac mini. Usage: ~/.venvs/microduck-dyn/bin/python evening_falls.py > robot_test_evening_falls.txt
Per 1 s bin: command (vx, vt) at bin end, jumps/s (compare.py rule), pitch / roll mean and max |deviation| (deg),
swings per foot (compare.gait), max |action| over legs (rad), max |action - previous action| (rad), servo_v."""
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import compare as C  # noqa: E402
import evening as E  # noqa: E402

FALLS = ["17:20:13", "17:20:27", "17:21:12", "17:24:48"]


def main():
    fk = C.FK()
    d = E.load(os.path.join(HERE, "logs-evening", "duck_wired_log_app1124-171856.jsonl"))
    t = d["t"]; p, r = C.pr(d["gb"]); tl = C.tilt(d["gb"]); wm = d["mode"] == "walk"
    cmd = np.round(d["cmd"], 3)
    clk = np.array([E.clock(x) for x in t])
    for f in FALLS:
        i0 = np.where((clk == f) & (tl > 30))[0]
        if not len(i0):
            continue
        te = t[i0[0]]
        print(f"\n=== fall {f} (t_fall = first row tilt > 30)")
        for s in range(-12, 1):
            a, b = te + s - 1, te + s
            k = np.where((t >= a) & (t < b))[0]
            if len(k) < 5:
                print(f"  {s - 1:+d}..{s:+d}s: {len(k)} rows"); continue
            A = d["act"][k][:, :10]
            da = np.abs(np.diff(A, axis=0)).max() if len(k) > 1 else np.nan
            g = C.gait(d, fk, a, b)
            print(f"  {s - 1:+d}..{s:+d}s mode {d['mode'][k[-1]]:5s} cmd vx {cmd[k[-1], 0]:+.2f} vt {cmd[k[-1], 2]:+.2f} | jumps/s "
                  f"{C.jumps(d['act'][k], t[k]):5.1f} | pitch {p[k].mean():+5.1f} (max {p[k].max():+5.1f}) roll {r[k].mean():+5.1f} "
                  f"(abs max {np.abs(r[k]).max():4.1f}) | swings {g['swings']} | max|act| {np.nanmax(np.abs(A)):.2f} max|dact| {da:.2f} | servo_v {np.nanmean(d['sv'][k]):.2f}")
    print("\n=== zero-command walk runs >= 1.5 s (start clock, dur, s since last nonzero release, jumps/s, pitch mean, pitch sd, swings/s/foot)")
    nz = np.any(cmd != 0, axis=1)
    for a, b in C.runs(t, wm & ~nz, minrun=0.0):
        if t[b] - t[a] < 1.5:
            continue
        prev = np.where(nz[:a] & wm[:a])[0]
        since = t[a] - t[prev[-1]] if len(prev) else np.nan
        k = np.arange(a, b + 1)
        g = C.gait(d, fk, t[a], t[b])
        for lo in np.arange(t[a], t[b], 2.0):
            kk = k[(t[k] >= lo) & (t[k] < lo + 2.0)]
            if len(kk) < 20: continue
            print(f"  {E.clock(t[a])} dur {t[b] - t[a]:5.1f} | bin {lo - t[a]:4.1f}s: jumps/s {C.jumps(d['act'][kk], t[kk]):5.1f} "
                  f"pitch {p[kk].mean():+5.1f} sd {p[kk].std():4.1f} | run swings/s/foot {g['sw_per_s_foot']:.2f}"
                  f"{' | release gap %.1f s' % since if lo == t[a] else ''}")


if __name__ == "__main__":
    main()
