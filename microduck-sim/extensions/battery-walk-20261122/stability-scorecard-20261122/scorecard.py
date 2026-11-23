"""Per-attempt walking-stability scorecard from MicroDuck robot brain logs (read-only on existing logs).

Attempts: c1_robot_vs_sim.attempts (tick by tick, IMU tilt > 30 deg = fall), reused by import.
Metrics: gap-c2-20261122/gap_metrics.attempt_metrics, reused by import, over the same rows robot_attempts.py feeds it
(walk mode, torque on, gb present, before the fall onset). Walks: pressed ticks (nonzero command), exactly as the C2
gap comparison. Stands: the same function with every tick marked pressed (cmd_of -> (1, 0, 0)), so jumps/s, leg rms,
pitch/roll sd, step_hz and the yaw rate (drift_dps) use identical definitions over the whole stand.
Extra: upright_s (fall time, else attempt duration, from the first press / stand start), peak tilt (cutter's
max_tilt, ticks before the fall onset), leg_cur_ma (mean |cur_ma| over the 10 leg servos, same ticks), and for walks
upright > 8 s the first 5 s (t0..t0+5) and the rest separately. Speed along the command: no odometry or position
estimate in these logs, left empty.
Usage: python scorecard.py            (writes scorecard.json, scorecard.txt beside this file)
"""
import glob
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
W = os.path.dirname(HERE)
GAP = os.path.join(W, "gap-c2-20261122")
sys.path.insert(0, W)
sys.path.insert(0, GAP)
import c1_robot_vs_sim as c1  # noqa: E402
from gap_metrics import attempt_metrics, robot_yaw  # noqa: E402
import robot_attempts as ra  # noqa: E402  (load, klass, nz)

R = "robot-logs-20261122/duck_wired_log_"
GROUPS = [  # (group, backpack, [log paths relative to W])
    ("walk61_650", "650 mAh", sorted(os.path.relpath(p, W) for p in glob.glob(os.path.join(HERE, "ref650", "*.jsonl")))),
    ("walk61_3000", "3000 mAh", [R + s + ".jsonl" for s in ("app1122-184800", "app1122-192008", "app1122-192543",
                                                            "app1122-noshift", "app1122-pitch6", "app1122-pitch8",
                                                            "app1122-shift")]),
    ("C1", "3000 mAh", ["c1-robot/duck_wired_log_c1s1-1122.slice.jsonl",
                        "c1-robot/duck_wired_log_c1s1b-1122b.slice.jsonl"]),
    ("C2_seed1", "3000 mAh", ["c1-robot/duck_wired_log_c2s1b-1122.slice.jsonl", R + "hdg1122.jsonl",
                              R + "bat1122c.jsonl"]),
    ("C2_seed2", "3000 mAh", [R + "c2s2b1122.jsonl"]),
]
MAX_MB = 300
KEYS = ("leg_rms", "jumps_s", "pitch_sd", "roll_sd", "step_hz", "drift_dps", "pitch_mean", "roll_mean")


def leg_cur(S):
    c = [r["cur_ma"][:10] for r in S if r.get("cur_ma")]
    return round(float(np.abs(np.array(c, float)).mean()), 0) if c else None


def mrow(S, stand):
    if len(S) < 5:
        return None
    m = attempt_metrics(S, robot_yaw(S), cmd_of=(lambda r: (1.0, 0.0, 0.0)) if stand else None)
    if not m.get("pressed_s") or m["pressed_s"] < 1.0:     # under 1 s of ticks the rates are noise
        return None
    out = {k: m.get(k) for k in KEYS}
    out["metric_s"] = m["pressed_s"]
    out["leg_cur_ma"] = leg_cur([r for r in S if stand or ra.nz(r["cmd"])])
    return out


def main():
    rows, seen = [], set()
    for grp, pack, logs in GROUPS:
        for rel in logs:
            path = os.path.join(W, rel)
            mb = os.path.getsize(path) / 1e6
            if mb > MAX_MB:
                print(f"SKIP {rel}: {mb:.0f} MB > {MAX_MB}")
                continue
            data = ra.load(path)
            T = np.array([r["t"] for r in data])
            for k, a in enumerate(c1.attempts(path)):
                key = round(a["t0"], 2)
                if key in seen:          # overlapping slices of one A7Z log
                    continue
                seen.add(key)
                fall_t = a["t0"] + a["fall"]["t"] if a.get("fall") else None
                i0 = int(np.searchsorted(T, a["t0"]))
                i1 = int(np.searchsorted(T, a["t1"], side="right"))
                win = [r for r in data[i0:i1 + 1] if r["mode"] == "walk" and r.get("torque") and r.get("gb")
                       and (fall_t is None or r["t"] < fall_t) and r["t"] <= a["t1"]]
                stand = a["kind"] == "stand"
                cls = "stand" if stand else ra.klass([r["cmd"] for r in win if ra.nz(r["cmd"])])
                up = a["fall"]["t"] if a.get("fall") else a["dur"]
                rec = dict(group=grp, backpack=pack, log=os.path.basename(rel), idx=k, kind=a["kind"], cls=cls,
                           policy=a.get("policy"), outcome=a["outcome"], fell=a["outcome"] == "fell",
                           upright_s=round(up, 2), dur=a["dur"], presses=a.get("presses"),
                           fall_dir=(a.get("fall") or {}).get("dir"), peak_tilt=round(a["max_tilt"], 1),
                           speed_mps=None,
                           cmds=sorted({(round(float(r["cmd"].get("vx") or 0), 3),
                                         round(float(r["cmd"].get("vtheta") or 0), 3))
                                        for r in win if ra.nz(r["cmd"])}))
                rec["all"] = mrow(win, stand)
                if not stand and up > 8.0:
                    rec["first5"] = mrow([r for r in win if r["t"] < a["t0"] + 5.0], False)
                    rec["rest"] = mrow([r for r in win if r["t"] >= a["t0"] + 5.0], False)
                rows.append(rec)
            print(f"{grp:12s} {rel}: {mb:.0f} MB")
    json.dump(rows, open(os.path.join(HERE, "scorecard.json"), "w"), indent=1)
    write_txt(rows)


def f(v, w=6, p=2):
    return f"{'-':>{w}}" if v is None else f"{v:>{w}.{p}f}"


def line(r, m, tag):
    m = m or {}
    return (f"{r['group']:12s} {r['log'][15:40]:25s} {r['idx']:3d} {r['cls']:8s} {tag:6s} {r['outcome']:8s} "
            f"{f(r['upright_s'], 6, 1)} {f(r['peak_tilt'], 5, 1)} {f(m.get('metric_s'), 6, 1)} "
            f"{f(m.get('pitch_sd'))} {f(m.get('roll_sd'))} {f(m.get('leg_rms'))} {f(m.get('jumps_s'), 6, 1)} "
            f"{f(m.get('step_hz'))} {f(m.get('drift_dps'), 6, 1)} {f(m.get('leg_cur_ma'), 6, 0)} "
            f"{(r['policy'] or '')[:18]}")


def write_txt(rows):
    hdr = (f"{'group':12s} {'log':25s} {'#':>3s} {'class':8s} {'window':6s} {'outcome':8s} {'up_s':>6s} "
           f"{'tilt':>5s} {'met_s':>6s} {'p_sd':>6s} {'r_sd':>6s} {'legrms':>6s} {'jmp/s':>6s} {'stepHz':>6s} "
           f"{'yaw/s':>6s} {'cur_mA':>6s} policy")
    L = ["MicroDuck walking-stability scorecard (scorecard.py). Units: s, deg, rad/s, jumps/s, Hz, deg/s, mA.",
         "up_s upright seconds; tilt peak tilt before fall onset; met_s seconds of ticks the metrics use (walk:",
         "pressed ticks; stand: all); yaw/s yaw rate (+ left); speed along the command: no odometry in logs, empty.",
         "", hdr]
    for r in rows:                 # every attempt; turns and mixed attempts are listed but not summarised
        L.append(line(r, r["all"], "all"))
        if r.get("first5"):
            L.append(line(r, r["first5"], "0-5s"))
            L.append(line(r, r["rest"], "5s-end"))
    L += ["", "Group summary: median [min..max] over attempts (straight walks: window all)", ""]
    for grp, _, _ in GROUPS:
        G = [r for r in rows if r["group"] == grp]
        n_all, n_fell = len(G), sum(r["fell"] for r in G)
        L.append(f"{grp}: {n_all} attempts, {n_fell} fell (all classes: "
                 + ", ".join(f"{c} {sum(r['cls'] == c for r in G)}/{sum(r['cls'] == c and r['fell'] for r in G)}f"
                             for c in sorted({r['cls'] for r in G})) + ")")
        for c in ("straight", "stand"):
            S = [r for r in G if r["cls"] == c]
            if not S:
                continue
            parts = [f"  {c:8s} n={len(S)} fell={sum(r['fell'] for r in S)}"]
            for k, src in (("upright_s", None), ("peak_tilt", None), ("pitch_sd", "all"), ("roll_sd", "all"),
                           ("leg_rms", "all"), ("jumps_s", "all"), ("step_hz", "all"), ("drift_dps", "all"),
                           ("leg_cur_ma", "all")):
                v = [(r[k] if src is None else (r[src] or {}).get(k)) for r in S]
                v = [x for x in v if x is not None]
                if v:
                    parts.append(f"{k} {np.median(v):.2f} [{min(v):.2f}..{max(v):.2f}]")
            L.append("; ".join(parts))
            if c == "straight":
                F5 = [r for r in S if r.get("first5")]
                for tag in ("first5", "rest"):
                    pp = []
                    for k in ("pitch_sd", "leg_rms", "jumps_s"):
                        v = [(r[tag] or {}).get(k) for r in F5]
                        v = [x for x in v if x is not None]
                        if v:
                            pp.append(f"{k} {np.median(v):.2f}")
                    if pp:
                        L.append(f"    walks > 8 s (n={len(F5)}) {tag}: " + "; ".join(pp))
        L.append("")
    open(os.path.join(HERE, "scorecard.txt"), "w").write("\n".join(L) + "\n")
    print("\n".join(L[-60:]))


if __name__ == "__main__":
    main()
