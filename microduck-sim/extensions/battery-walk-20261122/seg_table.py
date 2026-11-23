"""Per-segment table of one robot brain log (copied slice on this Mac): every walk-mode segment and stand-mode stretch.

    python3 seg_table.py c1-robot/duck_wired_log_c2s1b-1122.slice.jsonl [more slices ...]

Segments come from c1_robot_vs_sim.robot_segments (walk mode, one command, >= 40 ticks) and gapcheck.standmode_segments
(the open-loop stand pose). Per segment: class, command, length, fall (time, direction), pitch mean / drift (mean of the
last 0.5 s minus the first 0.5 s), pitch and roll sd, action jumps per second, yaw over the first 2 s (walks), mean yaw
rate against the command and the share of 0.5 s windows that turn under a quarter of the command (turns: stall share),
and for stands gapcheck.steady numbers (leg rms, still share, settle). The last block gives per-class medians and
the stand-mode lean the walk mode starts from (pitch and roll over the last 0.5 s of each stand-mode stretch).
"""
import math
import os
import sys
import time

import numpy as np

W = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, W)
import c1_robot_vs_sim as C  # noqa: E402
import c1_walk_yaw as Y  # noqa: E402
import gapcheck as G  # noqa: E402


def drift(R):
    t = np.array([r["t"] for r in R], float)
    P, _ = C.angles(R)
    a, b = t - t[0] < 0.5, t[-1] - t >= 0
    b = t[-1] - t < 0.5
    return float(P[b].mean() - P[a].mean())


def turn_stats(R, vt):
    t = np.array([r["t"] for r in R], float)
    g = np.degrees(np.array([r.get("gyro_body") or [0, 0, 0] for r in R], float)[:, 2])
    cmd = math.degrees(vt)
    win, stall = [], 0
    s = t[0]
    while s + 0.5 <= t[-1] + 1e-6:
        k = (t >= s) & (t < s + 0.5)
        if k.sum() > 5:
            w = float(g[k].mean())
            win.append(w)
            stall += abs(w) < 0.25 * abs(cmd) or np.sign(w) != np.sign(cmd)
        s += 0.5
    return float(g.mean()), (stall / len(win)) if win else None, cmd


def table(path):
    segs = C.robot_segments(path, keep_rows=True)
    A = C.attempts(path)
    rows = []
    for s in segs:
        R = s["rows"]
        vx, vy, vt = s["cmd"]
        c = s["cls"]
        if c == "stand" and s["policy"] != "stand":
            c = "stand(walk61)"
        flags = []
        if c == "stand":
            lab, flags = G.stand_label(s)
            if lab != "balance":
                c = f"stand({lab})"
        d = dict(cls=c, cmd=s["cmd"], dur=s["dur"], fall=s["fall"], pitch=s["pitch_mean"], pitch_sd=s["pitch_sd"],
                 roll=s["roll_mean"], roll_sd=s["roll_sd"], jumps=s["jumps_s"] or 0.0, drift=drift(R), t0=s["t0"])
        if c == "walk":
            d["yaw2s"] = Y.summ(R)[0]
        if c == "turn":
            d["rate"], d["stall"], d["cmd_rate"] = turn_stats(R, vt)
        if c == "stand" and s["dur"] >= 2.0:
            st = G.steady(R)
            att = [a for a in A if a["kind"] == "stand" and a["t0"] - 0.1 <= s["t0"] <= a["t1"]]
            ok, why = G.seg_steady(dict(st, jumps_s=s["jumps_s"] or 0.0, fall=s["fall"], flags=flags,
                                        attempt=att[0]["outcome"] if att else None))
            d.update(leg_rms=st["leg_rms"], still=st["still_frac"], settle=st["settle_s"], steady=ok, why=why)
        rows.append(d)
    sm = []
    for s in G.standmode_segments(path):
        R = s["rows"]
        t = np.array([r["t"] for r in R], float)
        P, Ro = C.angles(R)
        k = t[-1] - t < 0.5
        sm.append(dict(dur=s["dur"], fall=s["fall"], pitch_end=float(P[k].mean()), roll_end=float(Ro[k].mean())))
    return rows, sm


def f(v, n=1, sign=True):
    if v is None:
        return "-"
    return f"{v:+.{n}f}" if sign else f"{v:.{n}f}"


def main():
    for path in sys.argv[1:]:
        rows, sm = table(path)
        print(f"== {os.path.basename(path)}: {len(rows)} walk-mode segments, {len(sm)} stand-mode stretches")
        for d in rows:
            fl = f"FALL {d['fall']['t']:.1f}s {d['fall']['dir']}" if d["fall"] else ""
            ex = ""
            if "yaw2s" in d:
                ex = f"yaw2s {f(d['yaw2s'])}"
            if "rate" in d:
                ex = f"yaw rate {f(d['rate'])} of {f(d['cmd_rate'])} deg/s stall {d['stall']:.0%}" if d["stall"] is not None \
                    else f"yaw rate {f(d['rate'])}"
            if "leg_rms" in d:
                ex = (f"leg rms {d['leg_rms']:.2f} still {d['still'] or 0:.0%} settle {f(d['settle'], 1, False)} "
                      + ("steady" if d["steady"] else "NOT steady: " + ", ".join(d["why"])))
            print(f"  {d['cls']:13s} cmd {d['cmd'][0]:.2f}/{d['cmd'][2]:+.2f} {d['dur']:5.1f}s pitch {f(d['pitch'])} "
                  f"drift {f(d['drift'])} sd {d['pitch_sd']:.1f}/{d['roll_sd']:.1f} roll {f(d['roll'])} "
                  f"jumps {d['jumps']:4.1f}/s {ex} {fl}")
        print("  -- medians per class")
        for c in sorted({d["cls"] for d in rows}):
            D = [d for d in rows if d["cls"] == c]
            nf = sum(1 for d in D if d["fall"])
            tf = [d["fall"]["t"] for d in D if d["fall"]]
            line = (f"  {c:13s} n {len(D)} falls {nf} t_fall {f(np.median(tf) if tf else None, 1, False)} "
                    f"dur {np.median([d['dur'] for d in D]):.1f} pitch {f(np.median([d['pitch'] for d in D]))} "
                    f"drift {f(np.median([d['drift'] for d in D]))} pitch sd {np.median([d['pitch_sd'] for d in D]):.1f} "
                    f"roll sd {np.median([d['roll_sd'] for d in D]):.1f} jumps {np.median([d['jumps'] for d in D]):.1f}")
            if c == "walk":
                line += f" yaw2s {f(np.median([d['yaw2s'] for d in D if d['yaw2s'] is not None]))}"
            if c == "turn":
                for sg in (1, -1):
                    T = [d for d in D if np.sign(d["cmd"][2]) == sg]
                    if T:
                        line += (f" | {'L' if sg > 0 else 'R'} n {len(T)} rate {f(np.median([d['rate'] for d in T]))} "
                                 f"stall {np.median([d['stall'] or 0 for d in T]):.0%} falls {sum(1 for d in T if d['fall'])}")
            if c == "stand":
                L = [d for d in D if "leg_rms" in d]
                if L:
                    line += (f" | >=2s n {len(L)} steady {sum(d['steady'] for d in L)} (upper bound: props are not "
                             f"visible) leg rms {np.median([d['leg_rms'] for d in L]):.2f} still "
                             f"{np.median([d['still'] or 0 for d in L]):.0%}")
            print(line)
        A = C.attempts(path)
        print("  -- attempts (the unit that passes or fails; IMU tilt decides falls)")
        for a in A:
            if a["outcome"] == "short":
                continue
            fl = f" fall {a['fall']['dir']} at {a['fall']['t']:.1f}s" + (" (in a break)" if a["fall"]["in_break"] else "") \
                if a["fall"] else ""
            print(f"  {a['kind']:5s} {time.strftime('%H:%M:%S', time.localtime(a['t0']))} {a['dur']:5.1f}s "
                  f"{a['outcome']:7s} policy {a['policy']} presses {a['presses']} max tilt {a['max_tilt']:.0f}"
                  f"{' held by hand' if a['held'] else ''}{fl}")
        print("  " + G.attempt_line(A))
        if sm:
            print(f"  stand mode: n {len(sm)} falls {sum(1 for s in sm if s['fall'])} end pitch median "
                  f"{f(np.median([s['pitch_end'] for s in sm]))} (range {f(min(s['pitch_end'] for s in sm))}.."
                  f"{f(max(s['pitch_end'] for s in sm))}) end roll {f(np.median([s['roll_end'] for s in sm]))}")


if __name__ == "__main__":
    main()
