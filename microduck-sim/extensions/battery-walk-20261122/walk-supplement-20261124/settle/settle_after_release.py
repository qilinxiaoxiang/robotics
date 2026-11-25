"""Settle and steadiness after each release, robot vs Y4 sim replay (bw-y4-aws-3), same definitions as y4_metrics.

    <venv with mujoco>/python settle_after_release.py

Read-only. Robot rows: michael-compare-20261124/logs-evening (the logs y4_prep.py split). Sim rows: the seed tick logs
of bw-y4-aws-3. Each file is streamed line by line and slimmed to the fields y4_metrics.frame reads.

Per release (end of a nonzero press; the zero stretch runs to the next press, the stretch end or the fall, exactly as
y4_metrics.measure builds zero_after_release):
- whole-stretch swings_per_s_foot = compare.gait over [z0, z1] (y4_metrics' own; the self-check value);
- windowed swings = compare.gait over [z0 + 1.0, min(z1, z0 + 5.0)] (None if that window is under 0.2 s);
- settled = no fall in the stretch and windowed swings < 0.3 (settled_whole: same with whole-stretch swings);
- steadiness over [z0, min(z1, z0 + 5.0)], rows in walk mode at zero command: pitch range and sd (deg, compare.pr),
  peak tilt (compare.tilt), action jumps per s (compare.jumps), swings per s per foot (compare.gait);
- time to quiet: first row time tau >= z0 with tau + 1.0 <= z1 such that no foot swing (compare.gait's swing runs:
  FK foot lift > 4 mm over its rolling 10th percentile, runs >= 0.06 s) overlaps [tau, tau + 1.0] and tilt stays within
  3 deg of its mean over that second; reported as tau - z0, or never.
Scored releases: zero stretch >= 1.0 s. Shorter ones are listed, not scored.
"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.dirname(HERE)
E = os.path.dirname(WS)
SIMROOT = os.path.abspath(os.path.join(E, "..", ".."))
os.environ.setdefault("Y4_FK_XML", os.path.join(SIMROOT, "microduck_rl-walkstep", "src", "mjlab_microduck", "robot",
                                                "microduck", "robot_groundcontact.xml"))
sys.path.insert(0, WS)
sys.path.insert(0, os.path.join(E, "michael-compare-20261124"))
import y4_metrics as Y  # noqa: E402
C = Y.C

RUN = os.path.join(WS, "y4-out", "bw-y4-aws-3")
CELLS = os.path.join(RUN, "cells", "bw-y4-aws-3")
STRETCHES = os.path.join(WS, "y4-out", "stretches.json")
REPLAYS = os.path.join(WS, "y4-out", "replays")
ROBOT_LOGS = os.path.join(E, "michael-compare-20261124", "logs-evening")
STAND_S, TAIL_S = 6.0, 0.5
KEEP = ("t", "mode", "q", "gb", "gyro_body", "action", "cmd", "imu_valid", "diag")
SESS = {"burst": ["1701_s1"], "mixed": ["1718_s1", "1718_s2", "1718_s3", "1718_s4"], "1713": ["1713_s1"]}
REF_LOGS = {
    "walk61 good 11-17 (2 of 13 logs on this MacBook)": [
        os.path.join(E, "stability-scorecard-20261122", "ref650", f"duck_wired_log_{s}.jsonl")
        for s in ("app1117-163111", "app1117-192353")],
    "walk61 650 mAh 11-04..06 (extra good set)": [
        os.path.expanduser(f"~/duck-walks/raw/duck_wired_log_{s}.jsonl")
        for s in ("app1104-105329", "app1104-111127", "app1106-135049", "app1106-140057", "app1106-140704",
                  "app1106-154805")],
}


def slim(r, diag=False):
    return {k: r[k] for k in KEEP if k in r and (diag or k != "diag")}


def stream(path, lo, hi, diag=False):
    out = []
    with open(path, "rb") as f:
        for raw in f:
            if b'"q"' not in raw:
                continue
            try:
                r = json.loads(raw)
            except ValueError:
                continue
            t = r.get("t")
            if t is None or not (lo - 1e-6 <= t <= hi + 1e-6):
                continue
            out.append(slim(r, diag))
    out.sort(key=lambda r: r["t"])
    return out


def swing_runs(d, fk, t_a, t_b):
    """compare.gait's swing detection, returning (start, end) times of every run on either foot."""
    t = d["t"]
    s = np.where((t >= t_a - 0.5) & (t <= t_b + 0.5))[0]
    if len(s) < 3:
        return []
    P = fk.feet(d["q"][s], d["gb"][s])
    ts = t[s]
    out = []
    for j in (0, 1):
        z = P[:, j, 2]
        lift = z - C.roll_pct(ts, z)
        for a, b in C.runs(ts, lift > C.H):
            out.append((float(ts[a]), float(ts[b])))
    return out


def quiet_time(t, tl, sw, z0, z1):
    idx = np.where((t >= z0) & (t <= z1 - 1.0))[0]
    S = np.array(sw) if sw else np.zeros((0, 2))
    for i in idx:
        tau = t[i]
        if len(S) and np.any((S[:, 0] < tau + 1.0) & (S[:, 1] > tau)):
            continue
        k = (t >= tau) & (t <= tau + 1.0)
        x = tl[k]
        if len(x) and np.max(np.abs(x - x.mean())) <= 3.0:
            return round(float(tau - z0), 2)
    return None  # never


def analyse(d, span):
    fk = Y.fk()
    m = Y.measure(d, span)
    t, cmd, mode = d["t"], d["cmd"], d["mode"]
    tl = C.tilt(d["gb"])
    p, rl = C.pr(d["gb"])
    nz = np.any(cmd != 0, axis=1)
    P = C.presses(d)
    falls = m["falls"]
    t_end = falls[0]["t_s"] if falls else (t[-1] if len(t) else 0.0)
    rel = []
    for j, (c, a, b) in enumerate(P):
        z0 = float(t[b]) + 0.02
        if z0 >= t_end - 0.05:
            continue  # the stretch (or the sim seed) had already ended or fallen: release not reached
        z1 = float(t[P[j + 1][1]]) if j + 1 < len(P) else float(t[-1])
        z1 = min(z1, t_end)
        k = np.where((t >= z0) & (t < z1) & (mode == "walk") & ~nz)[0]
        dur = z1 - z0
        fall = bool(falls and abs(z1 - t_end) < 0.05)
        row = dict(after=Y.kind(c), start_s=Y.r3(z0, 2), dur_s=Y.r3(dur, 2), rows=int(len(k)), ends_in_fall=fall)
        if dur < 0.5 or len(k) < 20:
            row.update(short=True, scored=False)
            rel.append(row)
            continue
        whole = C.gait(d, fk, z0, z1)["sw_per_s_foot"]
        wa, wb = z0 + 1.0, min(z1, z0 + 5.0)
        win = C.gait(d, fk, wa, wb)["sw_per_s_foot"] if wb - wa >= 0.2 else None
        e5 = min(z1, z0 + 5.0)
        k5 = k[t[k] <= e5]
        sw5 = C.gait(d, fk, z0, e5)["sw_per_s_foot"]
        sw = swing_runs(d, fk, z0, z1)
        # before the release: up to 2.0 s while this press's command was held
        plen = float(t[b] - t[a]) + 0.02
        pa = max(float(t[a]), z0 - 2.0)
        kp = np.where((t >= pa) & (t < z0) & (mode == "walk") & np.all(cmd == np.array(c), axis=1))[0]
        if len(kp) >= 5:
            row.update(pre=dict(vx=float(c[0]), vy=float(c[1]), vtheta=float(c[2]), press_s=Y.r3(plen, 2),
                                window_s=Y.r3(z0 - pa, 2), shorter=bool(plen < 2.0),
                                pitch_sd=Y.r3(float(np.std(p[kp])), 2), roll_sd=Y.r3(float(np.std(rl[kp])), 2),
                                peak_tilt=Y.r3(float(np.max(tl[kp])), 2), jumps_s=Y.r3(C.jumps(d["act"][kp], t[kp]), 3),
                                sw=Y.r3(C.gait(d, fk, pa, z0 - 0.02)["sw_per_s_foot"], 3)))
        else:
            row.update(pre=None)
        row.update(short=dur < 1.0, scored=dur >= 1.0,
                   sw_whole=Y.r3(whole, 2), sw_win=None if win is None else Y.r3(win, 3),
                   settled=bool(not fall and win is not None and win < 0.3),
                   settled_whole=bool(not fall and whole < 0.3),
                   pitch_range=Y.r3(float(np.ptp(p[k5])), 2), pitch_sd=Y.r3(float(np.std(p[k5])), 2),
                   peak_tilt=Y.r3(float(np.max(tl[k5])), 2), jumps_s=Y.r3(C.jumps(d["act"][k5], t[k5]), 3),
                   sw5=Y.r3(sw5, 3), t_quiet=quiet_time(t, tl, sw, z0, z1))
        rel.append(row)
    return m, rel


_CJ = {}


def cells_json(name):
    if name not in _CJ:
        _CJ[name] = json.load(open(os.path.join(CELLS, name, "cell.json")))
    return _CJ[name]


def cmd_at_fn(replay):
    def cmd_at(ts):
        rc = None
        for rt, c in replay:
            if ts >= rt:
                rc = c
            else:
                break
        return rc
    return cmd_at


def q(v, f):
    v = [x for x in v if x is not None]
    return None if not v else round(float(np.percentile(v, f)), 3)


def tq_stats(L):
    v = np.array([np.inf if r["t_quiet"] is None else r["t_quiet"] for r in L], float)
    if not len(v):
        return "n/a"
    f = lambda x: "never" if not np.isfinite(x) else f"{x:.2f}"  # noqa: E731
    return f"{f(np.percentile(v, 50))} [{f(np.percentile(v, 25))}, {f(np.percentile(v, 75))}] never {int(np.sum(~np.isfinite(v)))}"


METRICS = ("pitch_range", "pitch_sd", "peak_tilt", "jumps_s", "sw5")


def stats(L):
    o = {}
    for k in METRICS:
        v = [r[k] for r in L]
        o[k] = (q(v, 50), q(v, 25), q(v, 75))
    v = np.array([np.inf if r["t_quiet"] is None else r["t_quiet"] for r in L], float)
    o["t_quiet"] = tuple(float(np.percentile(v, x)) if len(v) else None for x in (50, 25, 75))
    o["n"] = len(L)
    return o


def fmt(o, k):
    a, b, c = o[k]
    return "n/a" if a is None else f"{a} [{b}, {c}]"


def main():
    out = []
    st = {c["cell"]: c for c in json.load(open(STRETCHES))["cells"]}
    stored = json.load(open(os.path.join(RUN, "y4_replay.json")))["cells"]
    robot, sim = {}, {}
    # ---------------- robot + self-check ----------------
    bad = []
    for name, c in st.items():
        path = os.path.join(ROBOT_LOGS, f"duck_wired_log_{c['log']}.jsonl")
        # y4_prep's stretch: the contiguous walk-mode run that starts at start_clock (span_s is rounded to 0.01 s)
        allr = stream(path, c["start_clock"], c["start_clock"] + c["span_s"] + 1.0)
        rows = []
        for r in allr:
            if r.get("mode") != "walk":
                break
            rows.append(r)
        del allr
        d = Y.frame(rows, c["start_clock"])
        m, rel = analyse(d, c["span_s"])
        robot[name] = rel
        mine = [(r["start_s"], r["sw_whole"]) for r in rel if r.get("sw_whole") is not None]
        ref = [(z["start_s"], z["swings_per_s_foot"]) for z in stored[name]["robot_zero_after_release"]]
        if mine != ref:
            bad.append((name, mine, ref))
        print(name, "robot", len(rel), "releases; self-check", "ok" if mine == ref else "MISMATCH", flush=True)
    out.append("SELF-CHECK robot whole-stretch swings_per_s_foot vs y4_replay.json robot_zero_after_release: " +
               ("all equal (" + str(sum(len(stored[n]["robot_zero_after_release"]) for n in st)) + " stretches)"
                if not bad else "MISMATCH " + json.dumps(bad)))
    if bad:
        open(os.path.join(HERE, "settle_after_release.txt"), "w").write("\n".join(out) + "\n")
        sys.exit(1)
    # ---------------- sim ----------------
    for name, c in st.items():
        replay = json.load(open(os.path.join(REPLAYS, f"{name}.json")))
        sim[name] = {}
        for s in range(16):
            path = os.path.join(CELLS, name, f"seed{s}.ticks.jsonl")
            if not os.path.exists(path):
                sim[name][s] = dict(rel=[], fell=None, fall_t=None, missing=True)
                continue
            rows =stream(path, STAND_S, STAND_S + c["span_s"] + TAIL_S, diag=False)
            # the local copy of a tick log can be truncated: it must reach the seed's own fall or the run end
            cs = next(x for x in cells_json(name)["seeds"] if x["seed"] == s)
            ff = cs["sim"]["falls"][0]["t_s"] if cs["sim"] and cs["sim"]["falls"] else None
            need = STAND_S + (ff if ff is not None else c["span_s"] + TAIL_S) - 0.1
            last = rows[-1]["t"] if rows else -1
            if last < need:
                sim[name][s] = dict(rel=[], fell=None, fall_t=None, missing=True,
                                    truncated=f"last t {last:.2f} < {need:.2f}")
                print(name, "seed", s, "TRUNCATED", sim[name][s]["truncated"], flush=True)
                del rows
                continue
            d = Y.frame(rows, STAND_S, cmd_at_fn(replay))
            del rows
            m, rel = analyse(d, c["span_s"])
            sim[name][s] = dict(rel=rel, fell=bool(m["falls"]), fall_t=m["falls"][0]["t_s"] if m["falls"] else None)
            print(name, "seed", s, len(rel), "releases, fall", sim[name][s]["fall_t"], flush=True)
    json.dump(dict(robot=robot, sim=sim), open(os.path.join(HERE, "settle_after_release.json"), "w"), indent=1)

    # ---------------- report ----------------
    def scored(L):
        return [r for r in L if r["scored"]]

    def pool_robot(cells):
        return [r for n in cells for r in scored(robot[n])]

    def pool_sim(cells):
        return [r for n in cells for s in range(16) for r in scored(sim[n][s]["rel"])]

    out.append("Definitions: release = end of a nonzero walk press; scored = zero stretch >= 1.0 s; steadiness window "
               "= release to min(stretch end, release + 5.0 s); time to quiet = first time with 1.0 s of no foot swing "
               "and tilt within 3 deg of its 1 s mean (never if the stretch ends first). Values: median [p25, p75].")
    miss = [f"{n} seed {s}" + (" (truncated local copy)" if sim[n][s].get("truncated") else " (no tick log)")
            for n in sim for s in sim[n] if sim[n][s].get("missing")]
    if miss:
        out.append(f"Sim seeds left out of the sim pools ({len(miss)}): " + "; ".join(miss))
    out.append("Sim zero stretches run 0.5 s past the robot stretch end (y4_cell TAIL_S), so a robot release cut short "
               "by the stretch end can be a scored release in the sim.")
    # ---------------- before-release steadiness vs struggle after ----------------
    PRE = ("pitch_sd", "roll_sd", "peak_tilt", "jumps_s", "sw", "press_s", "vx", "vtheta")

    def struggled(r):
        return bool(r["ends_in_fall"] or r["t_quiet"] is None or r["t_quiet"] > 2.0 or r["pitch_range"] > 10.0)

    def best_split(L, k):
        x = np.array([r["pre"][k] for r in L], float)
        y = np.array([struggled(r) for r in L])
        best = (0, None, None)
        for th in np.unique(x):
            for sign in (1, -1):
                pred = (x >= th) if sign == 1 else (x <= th)
                ok = int(np.sum(pred == y))
                if ok > best[0]:
                    best = (ok, float(th), ">=" if sign == 1 else "<=")
        return best

    def pre_block(label, L):
        L = [r for r in L if r.get("pre")]
        g1 = [r for r in L if struggled(r)]
        g0 = [r for r in L if not struggled(r)]
        lines = [f"{label}: {len(L)} scored releases with a held press before them, {len(g1)} struggled after, "
                 f"{len(g0)} settled; {sum(r['pre']['shorter'] for r in L)} had a press shorter than 2.0 s "
                 f"(window = whole press)"]
        base = max(len(g1), len(g0))
        bestk = None
        for k in PRE:
            def rng(G):
                v = [r["pre"][k] for r in G]
                return "n/a" if not v else f"{np.median(v):.3g} [{min(v):.3g}, {max(v):.3g}]"
            ok, th, op = best_split(L, k)
            lines.append(f"  pre {k}: struggled {rng(g1)}; settled {rng(g0)}; best threshold struggled if {k} {op} "
                         f"{th:.3g}: {ok} of {len(L)} right (always-majority guess {base} of {len(L)})")
            if bestk is None or ok > bestk[1]:
                bestk = (k, ok, th, op)
        return lines, bestk, len(L), base

    robot_all = [r for n in st for r in scored(robot[n])]
    sim_all = [r for n in st for s in range(16) for r in scored(sim[n][s]["rel"])]
    lr, br, nr, mr = pre_block("ROBOT all three logs", robot_all)
    ls_, bs, ns, ms = pre_block("SIM pooled over seeds", sim_all)
    top = ["Struggled-after rule: fall in the stretch, or time to quiet over 2.0 s (or never), or pitch range over "
           "10 deg in release..release+5 s. Before window: up to 2.0 s before the release while the press's command "
           "was held."]
    for who, b, n, m in (("robot", br, nr, mr), ("sim", bs, ns, ms)):
        top.append(f"{who}: best single before-release measure {b[0]} ({b[3]} {b[2]:.3g} -> struggle): {b[1]} of {n} "
                   f"right, against {m} of {n} for always guessing the larger group")
    out[1:1] = top + lr + ls_
    order = {}
    R, S = {}, {}
    for sess, cells in SESS.items():
        R[sess], S[sess] = stats(pool_robot(cells)), stats(pool_sim(cells))
    out.append("\nSTEADINESS after release (scored releases)")
    for who, D in (("robot", R), ("sim  ", S)):
        for sess in SESS:
            o = D[sess]
            L = pool_robot(SESS[sess]) if who == "robot" else pool_sim(SESS[sess])
            out.append(f"{who} {sess:5s} n={o['n']}: pitch range {fmt(o, 'pitch_range')} deg; pitch sd "
                       f"{fmt(o, 'pitch_sd')} deg; peak tilt {fmt(o, 'peak_tilt')} deg; jumps/s {fmt(o, 'jumps_s')}; "
                       f"swings/s/foot {fmt(o, 'sw5')}; time to quiet {tq_stats(L)} s")
    out.append("\nORDER burst vs mixed (median mixed minus burst; robot and sim same sign?)")
    for k in METRICS + ("t_quiet",):
        rd = R["mixed"][k][0] - R["burst"][k][0] if R["mixed"][k][0] is not None else None
        sd = S["mixed"][k][0] - S["burst"][k][0] if S["mixed"][k][0] is not None else None
        same = None if rd is None or sd is None or not (np.isfinite(rd) or np.isfinite(sd)) else (
            np.sign(rd) == np.sign(sd))
        order[k] = same
        out.append(f"  {k}: robot burst {R['burst'][k][0]} mixed {R['mixed'][k][0]} (diff {rd}); sim burst "
                   f"{S['burst'][k][0]} mixed {S['mixed'][k][0]} (diff {sd}); same order {same}")

    # walk61 reference
    out.append("\nGOOD REFERENCE walk61 (robot), same five numbers")
    missing = [s for s in ("app1117-204457", "app1117-nooffset", "app1119-174443", "walk61", "w61apptest",
                           "w61apptest2", "w61appball", "w61appball2", "w61appball3", "w61appball4",
                           "walk611121-193057")]
    out.append("  missing on this MacBook (compare.py GROUPS walk61, 11-17..21): " +
               ", ".join(f"duck_wired_log_{s}.jsonl" for s in missing))
    ref_rows = {}
    for label, paths in REF_LOGS.items():
        L = []
        for path in paths:
            if not os.path.exists(path):
                out.append(f"  not found: {path}")
                continue
            rows = stream(path, -1e300, 1e300)
            seg, cur = [], None
            for i, r in enumerate(rows):
                if r.get("mode") == "walk":
                    cur = [i, i] if cur is None else [cur[0], i]
                elif cur is not None:
                    seg.append(cur); cur = None
            if cur is not None:
                seg.append(cur)
            for i0, i1 in seg:
                ta, tb = rows[i0]["t"], rows[i1]["t"]
                if tb - ta < 0.5:
                    continue
                d = Y.frame(rows[i0:i1 + 1], ta)
                if len(d["t"]) < 20:
                    continue
                _, rel = analyse(d, tb - ta + 0.02)
                L += [dict(r, log=os.path.basename(path), stretch_start=ta) for r in rel]
            del rows
            print("ref", path, len(L), flush=True)
        ref_rows[label] = L
        sc = scored(L)
        o = stats(sc)
        out.append(f"  {label}: n={o['n']} scored releases ({sum(r['short'] for r in L)} short listed): pitch range "
                   f"{fmt(o, 'pitch_range')}; pitch sd {fmt(o, 'pitch_sd')}; peak tilt {fmt(o, 'peak_tilt')}; jumps/s "
                   f"{fmt(o, 'jumps_s')}; swings/s/foot {fmt(o, 'sw5')}; time to quiet {tq_stats(sc)} s; settled "
                   f"{sum(r['settled'] for r in sc)} of {len(sc)}; falls {sum(r['ends_in_fall'] for r in sc)}")
    json.dump(ref_rows, open(os.path.join(HERE, "settle_walk61_reference.json"), "w"), indent=1)

    # settled and fall shares (context)
    out.append("\nSETTLED / FALL shares (context). settled = no fall and swings/s/foot < 0.3 from release+1.0 s to "
               "min(end, release+5.0 s) [windowed, reported]; whole-stretch version in brackets")
    for sess, cells in SESS.items():
        L = pool_robot(cells)
        out.append(f"robot {sess}: settled {sum(r['settled'] for r in L)} of {len(L)} "
                   f"[whole {sum(r['settled_whole'] for r in L)} of {len(L)}]; fall {sum(r['ends_in_fall'] for r in L)} "
                   f"of {len(L)}; short (<1.0 s, not scored) "
                   f"{[(r['start_s'], r['dur_s']) for n in cells for r in robot[n] if not r['scored']]}")
        L = pool_sim(cells)
        per = []
        for s in range(16):
            Ls = [r for n in cells for r in scored(sim[n][s]["rel"])]
            if Ls:
                per.append(sum(r["settled"] for r in Ls) / len(Ls))
        fper = []
        for s in range(16):
            Ls = [r for n in cells for r in scored(sim[n][s]["rel"])]
            if Ls:
                fper.append(sum(r["ends_in_fall"] for r in Ls) / len(Ls))
        out.append(f"sim   {sess}: settled {sum(r['settled'] for r in L)} of {len(L)} "
                   f"({100 * sum(r['settled'] for r in L) / max(1, len(L)):.0f} %) [whole "
                   f"{sum(r['settled_whole'] for r in L)} of {len(L)}]; fall {sum(r['ends_in_fall'] for r in L)} of "
                   f"{len(L)}; per-seed settled share {min(per):.2f}..{max(per):.2f}, fall share "
                   f"{min(fper):.2f}..{max(fper):.2f}")
        # releases reached per robot release
        for n in cells:
            for r in robot[n]:
                reached = sum(any(abs(x["start_s"] - r["start_s"]) < 0.15 for x in sim[n][s]["rel"]) for s in range(16))
                fell_before = sum(1 for s in range(16) if sim[n][s]["fall_t"] is not None
                                  and sim[n][s]["fall_t"] < r["start_s"])
                avail = sum(not sim[n][s].get("missing") for s in range(16))
                out.append(f"    {n} release at {r['start_s']} s (robot dur {r['dur_s']}, scored {r['scored']}): sim "
                           f"seeds reaching it {reached} of {avail} usable, fallen before it {fell_before}")
    open(os.path.join(HERE, "settle_after_release.txt"), "w").write("\n".join(out) + "\n")
    print("\n".join(out))


if __name__ == "__main__":
    main()
