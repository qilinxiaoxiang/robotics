"""Turn-in-place presses one by one: the proposed turn score, under-turning against stop-and-go, and what the trunk
does just before a stall. MacBook, read-only. Follows GPT round 15 (answer_r15.md, points 3 and 4).
Usage: ~/.venvs/microduck-dyn/bin/python turn_press.py CACHE_DIR > turn_press.txt

Per press (same press rule as walk_measures.py; command 0.5 rad/s, sign = commanded direction):
- score: mean of exp(-(0.5 - trailing 0.5 s mean of the yaw rate)^2 / 0.1), yaw only (the proposed reward component)
- bias: 0.5 - press-mean yaw rate (rad/s; + = turns slower than commanded on average)
- stall: run of rows whose 0.2 s yaw rate is under 0.125 rad/s (a quarter of the command) lasting >= 0.25 s
- before each stall onset: trunk pitch (atan2(gb_x, -gb_z), + = nose down) and roll (atan2(gb_y, -gb_z)) averaged over
  the 0.3 s before the onset, minus the press mean (deg), and the largest |pitch or roll rate| in that window.
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from walk_measures import POL, load, presses, runs  # noqa: E402

CMD = 0.5


def trail(t, x, win):
    lo = np.searchsorted(t, t - win)
    hi = np.arange(len(t)) + 1
    cs = np.concatenate([[0.0], np.cumsum(x)])
    return (cs[hi] - cs[lo]) / (hi - lo)


def centre(t, x, half):
    lo = np.searchsorted(t, t - half)
    hi = np.searchsorted(t, t + half, side="right")
    cs = np.concatenate([[0.0], np.cumsum(x)])
    return (cs[hi] - cs[lo]) / (hi - lo)


def q(v):
    v = np.asarray(v, float)
    return f"median {np.median(v):.2f} (range {v.min():.2f} to {v.max():.2f})"


def main():
    cache = sys.argv[1]
    for g in POL:
        pol = load(cache, g)
        P = []
        pre_p, pre_r, pre_w, all_w = [], [], [], []
        for _f, d in pol:
            for c, k in presses(d):
                if not (c[0] == 0 and c[1] == 0 and abs(abs(c[2]) - CMD) < 0.01):
                    continue
                gy = d["gyro"][k]
                if np.isnan(gy).any():
                    continue
                sg = np.sign(c[2])
                t = d["t"][k]
                wz = gy[:, 2] * sg
                gb = d["gb"][k]
                pitch = np.degrees(np.arctan2(gb[:, 0], -gb[:, 2]))
                roll = np.degrees(np.arctan2(gb[:, 1], -gb[:, 2]))
                tm = trail(t, wz, 0.5)
                ok = t - t[0] >= 0.5
                score = float(np.mean(np.exp(-(CMD - tm[ok]) ** 2 / 0.1)))
                ws = centre(t, wz, 0.1)
                st = [(a, b) for a, b in runs(t, ws < 0.25 * CMD, minrun=0.0) if t[b] - t[a] + 0.021 >= 0.25]
                longest = max([t[b] - t[a] + 0.021 for a, b in st], default=0.0)
                tilt_rate = np.hypot(gy[:, 0], gy[:, 1])
                all_w.append(tilt_rate)
                for a, _b in st:
                    m = (t >= t[a] - 0.3) & (t < t[a])
                    if m.sum() < 5:
                        continue
                    pre_p.append(pitch[m].mean() - pitch.mean())
                    pre_r.append(abs(roll[m].mean() - roll.mean()))
                    pre_w.append(tilt_rate[m].max())
                ez = (CMD - wz) ** 2
                xy = gy[:, 0] ** 2 + gy[:, 1] ** 2
                P.append(dict(sg=sg, T=t[-1] - t[0], score=score, bias=CMD - wz.mean(), n=len(st), longest=longest,
                              f_full=float(np.exp(-(ez + xy) / 0.5).mean()), f_yaw=float(np.exp(-ez / 0.5).mean()),
                              f_cyc5=float(np.mean(np.exp(-(CMD - tm[ok]) ** 2 / 0.5))), sd=float(wz.std()),
                              rock=float(np.sqrt(xy.mean())),
                              stall_time=sum(t[b] - t[a] + 0.021 for a, b in st)))
        if not P:
            print(f"{g:15s} no turn presses")
            continue
        T = sum(p["T"] for p in P)
        print(f"{g:15s} {len(P)} presses, {T:.1f} s (left {sum(p['sg'] > 0 for p in P)}, right "
              f"{sum(p['sg'] < 0 for p in P)}; press length {q([p['T'] for p in P])} s)")
        print(f"    A per tick, three rates, width 0.5 (as trained): {q([p['f_full'] for p in P])}")
        print(f"    B per tick, yaw only, width 0.5:                 {q([p['f_yaw'] for p in P])}")
        print(f"    C 0.5 s mean, yaw only, width 0.5:               {q([p['f_cyc5'] for p in P])}")
        print(f"    D 0.5 s mean, yaw only, width 0.1 (score):       {q([p['score'] for p in P])}")
        print(f"    yaw-rate sd inside a press (rad/s): {q([p['sd'] for p in P])}; roll+pitch rate rms: "
              f"{q([p['rock'] for p in P])}")
        print(f"    bias per press (rad/s): {q([p['bias'] for p in P])}")
        print(f"    stalls >= 0.25 s: {sum(p['n'] for p in P)} in {T:.1f} s = {sum(p['n'] for p in P) / T * 10:.1f} "
              f"per 10 s; share of turn time stalled {sum(p['stall_time'] for p in P) / T:.2f}; longest stall per "
              f"press {q([p['longest'] for p in P])} s; presses with a stall {sum(p['n'] > 0 for p in P)} of {len(P)}")
        if pre_p:
            aw = np.concatenate(all_w)
            print(f"    0.3 s before a stall ({len(pre_p)} stalls): pitch minus press mean {q(pre_p)} deg; |roll minus "
                  f"press mean| {q(pre_r)} deg; peak tilt rate {q(pre_w)} rad/s (all rows: median "
                  f"{np.median(aw):.2f}, 95th percentile {np.percentile(aw, 95):.2f})")


if __name__ == "__main__":
    main()
