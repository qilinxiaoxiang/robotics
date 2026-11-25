"""Stage T1 exam verdict: one T1 policy against rcn030_w918 on the same replay cells and seeds, from t1_summary.json files
only (no tick logs, runs in about a second).

    python3 t1_compare.py --t1 <fetched bw-t1-exam-sN/out> --rcn-y4 y4-out/bw-y4-aws-3 \
        --rcn-long <fetched bw-t1-exam-rcn030/out>

Each folder holds t1_summary.json (t1_summary.py). Cells: Y4 = 1701_s1, 1718_s1..s4 (the 2026-11-24 evening robot
commands); mixed = 1718_s1..s4; long = the scripted long_* set (t1_long_prep.py). A cell-seed enters an item only when
both policies have its data (cell.json measured for a and b; a complete tick log for c to f), so both sides are read
on the same cell-seeds. Per seed: presses pooled over the item's cells with duration weights (y4_metrics.back_summary,
y4_combine p4), releases averaged; then the median over seeds. n = seeds with a value (T1/rcn030).
Measures (definitions in y4_metrics.py, settle/settle_after_release.py, michael-compare-20261124/evening.py):
odo = compare.gait leg odometry, true = sim trunk speed along heading, swings = compare.gait swings per s per foot,
jumps = compare.jumps action jumps per s, sw 1-5 s = settle sw_win, jumps 0-5 s = settle jumps_s, last 2 s held =
settle pre.jumps_s, turn share = evening.py share (yaw rate about world up / command, whole press). Presses cut by a
fall are left out (back_summary's rule); scored releases only (zero stretch >= 1.0 s).
"""
import argparse
import json
import os
import statistics
import sys

Y4 = ["1701_s1", "1718_s1", "1718_s2", "1718_s3", "1718_s4"]
MIXED = ["1718_s1", "1718_s2", "1718_s3", "1718_s4"]


def load(d):
    p = os.path.join(d, "t1_summary.json")
    if not os.path.exists(p):
        sys.exit(f"no {p}: build it with t1_summary.py --cells {d}/cells/<run> --stretches ... --out {p}")
    return json.load(open(p))["cells"]


def pairs(A, B, cells, need):
    """(cell, seed) present on both sides with the data the item needs."""
    out = []
    for c in cells:
        if c not in A or c not in B:
            continue
        for s, ra in A[c]["seeds"].items():
            rb = B[c]["seeds"].get(s)
            if rb is not None and ra[need] and rb[need]:
                out.append((c, s))
    return out


def per_seed_press(side, P, rows_of, key, keep):
    """Duration-weighted mean of `key` over the kept presses of each seed, pooled over its cells."""
    acc = {}
    for c, s in P:
        for r in rows_of(side[c]["seeds"][s]):
            if r["cut_by_fall"] or not keep(r) or r.get(key) is None:
                continue
            w, v = acc.setdefault(s, ([], []))
            w.append(r["dur_s"]); v.append(r[key])
    return {s: sum(a * b for a, b in zip(w, v)) / sum(w) for s, (w, v) in acc.items() if sum(w) > 0}


def per_seed_rel(side, P, key):
    acc = {}
    for c, s in P:
        for r in side[c]["seeds"][s].get("releases", []):
            if r["scored"] and r.get(key) is not None:
                acc.setdefault(s, []).append(r[key])
    return {s: statistics.fmean(v) for s, v in acc.items()}


def med(d):
    return None if not d else float(statistics.median(d.values()))


def f(x, n=3):
    return "no data" if x is None else f"{x:+.{n}f}" if n == 3 else f"{x:.{n}f}"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--t1", required=True, help="fetched out/ folder of bw-t1-exam-sN (or any run with t1_summary.json)")
    ap.add_argument("--rcn-y4", required=True, help="bw-y4-aws-3 folder (rcn030 on the five Y4 cells)")
    ap.add_argument("--rcn-long", help="fetched out/ folder of bw-t1-exam-rcn030 (rcn030 on the long set)")
    ap.add_argument("--label", default="T1")
    a = ap.parse_args()
    T = load(a.t1)
    R = {k: v for k, v in load(a.rcn_y4).items() if k in Y4}
    if a.rcn_long and os.path.exists(os.path.join(a.rcn_long, "t1_summary.json")):
        R.update({k: v for k, v in load(a.rcn_long).items() if k.startswith("long_")})
    LONG = sorted(k for k in T if k.startswith("long_"))
    ALL = Y4 + LONG
    L, verdict = [], []

    def item(tag, text, tv, rv, nt, nr, ok):
        st = "no data" if ok is None else "PASS" if ok else "FAIL"
        verdict.append((tag, ok))
        L.append(f"{tag} {text}: {a.label} {tv} | rcn030 {rv} | n {nt}/{nr} | {st}")

    back = lambda r: r.get("back", [])  # noqa: E731
    is_vx = lambda vx: (lambda r: abs(r["cmd"][0] - vx) < 1e-6)  # noqa: E731
    # a. back -0.4: replay cells and long set
    P = pairs(T, R, ALL, "measured")
    to, ro = (per_seed_press(S, P, back, "odo_v", is_vx(-0.4)) for S in (T, R))
    tt, rt = (per_seed_press(S, P, back, "true_v", is_vx(-0.4)) for S in (T, R))
    mo, mt = med(to), med(tt)
    item("a", "back -0.4 presses, odo m/s (<= -0.08) / true m/s (<= -0.05)", f"{f(mo)} / {f(mt)}",
         f"{f(med(ro))} / {f(med(rt))}", len(to), len(ro),
         None if mo is None or mt is None else bool(mo <= -0.08 and mt <= -0.05))
    # b. back -0.2: long set
    P = pairs(T, R, LONG, "measured")
    ts, rs = (per_seed_press(S, P, back, "swings_per_s_foot", is_vx(-0.2)) for S in (T, R))
    item("b", "back -0.2 presses (long), swings/s/foot (>= 1.0)", f(med(ts), 2), f(med(rs), 2), len(ts), len(rs),
         None if med(ts) is None else bool(med(ts) >= 1.0))
    # c. after a release
    for tag, cells, lab in (("c1", MIXED, "mixed 1718_s1..s4"), ("c2", LONG, "long set")):
        P = pairs(T, R, cells, "ticks")
        tw, rw = (per_seed_rel(S, P, "sw_win") for S in (T, R))
        tj, rj = (per_seed_rel(S, P, "jumps_s") for S in (T, R))
        ok = None if med(tw) is None or med(tj) is None else bool(med(tw) <= 0.35 and med(tj) <= 1.0)
        item(tag, f"after release, {lab}: swings 1-5 s (<= 0.35) / jumps 0-5 s (<= 1.0)",
             f"{f(med(tw), 2)} / {f(med(tj), 2)}", f"{f(med(rw), 2)} / {f(med(rj), 2)}", len(tw), len(rw), ok)
    # d. forward presses
    P = pairs(T, R, ALL, "ticks")
    fwd = lambda r: r.get("fwd", [])  # noqa: E731
    tj, rj = (per_seed_press(S, P, fwd, "jumps_s", lambda r: True) for S in (T, R))
    tv, rv = (per_seed_press(S, P, fwd, "odo_v", lambda r: True) for S in (T, R))
    ok = None
    if None not in (med(tj), med(rj), med(tv), med(rv)):
        ok = bool(med(tj) <= 1.2 * med(rj) and med(tv) >= 0.8 * med(rv))
    item("d", "forward presses, jumps/s (<= 1.2x rcn030) / odo m/s (>= 0.8x rcn030)",
         f"{f(med(tj), 2)} / {f(med(tv))}", f"{f(med(rj), 2)} / {f(med(rv))}", len(tj), len(rj), ok)
    # e. turns in place at 0.5 rad/s
    turn = lambda r: r.get("turn", [])  # noqa: E731
    t5 = lambda r: abs(abs(r["cmd"][2]) - 0.5) < 1e-6  # noqa: E731
    te, re_ = (per_seed_press(S, P, turn, "share", t5) for S in (T, R))
    ok = None if med(te) is None or med(re_) is None else bool(med(te) >= 0.8 * med(re_))
    item("e", "turn in place 0.5 rad/s, share of commanded rate (>= 0.8x rcn030)", f(med(te), 2), f(med(re_), 2),
         len(te), len(re_), ok)
    # f. last 2 s held before a release
    tp, rp = (per_seed_rel(S, P, "pre_jumps_s") for S in (T, R))
    ok = None if med(tp) is None or med(rp) is None else bool(med(tp) <= 1.2 * med(rp))
    item("f", "last 2 s held before a release, jumps/s (<= 1.2x rcn030)", f(med(tp), 2), f(med(rp), 2), len(tp),
         len(rp), ok)
    # report only: falls
    fl = []
    for c in ALL:
        if c not in T and c not in R:
            continue
        g = lambda S: "-" if c not in S else (  # noqa: E731
            f"{sum(bool(r['falls']) for r in S[c]['seeds'].values() if r['measured'])}/"
            f"{sum(r['measured'] for r in S[c]['seeds'].values())}")
        fl.append(f"{c} {g(T)} vs {g(R)}")
    L.append(f"falls (report only, seeds with a fall / measured, {a.label} vs rcn030): " + "; ".join(fl))
    fails = [t for t, ok in verdict if ok is False]
    nod = [t for t, ok in verdict if ok is None]
    head = ("FAIL: " + ", ".join(fails)) if fails else ("INCOMPLETE, no data: " + ", ".join(nod)) if nod else "PASS"
    if fails and nod:
        head += "; no data: " + ", ".join(nod)
    print(f"T1 exam verdict ({a.t1}): {head}")
    print("\n".join(L))


if __name__ == "__main__":
    main()
