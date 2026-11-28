"""Near-ball move screen reader (2026-11-28): how far and where each small move takes the trunk and the toes.
Usage: python3 moves_read.py [--dir DIR]   (DIR holds moves.json, ticks/<pol>_<move>_s<k>.jsonl[.gz], out/*.out)
Writes moves_read.json beside moves.json and prints one line per policy x move (segment) over the seeds.

All positions are the sim's ground truth from --tick-diag (brain_sim_check.tick_diag):
  trunk      diag.trunk = world position of the trunk body (m).
  heading    diag.trunk_yaw (deg), the trunk's true world yaw, added by yaw_diag_check.py ("head"; brain_sim_check's
             own tick_diag logs no trunk orientation). Cross-checks below.
  head_feet  the feet's world yaw (diag.left.yaw, diag.right.yaw), each less its offset from the stance heading
             (perpendicular to the right-to-left foot vector) over the stand ticks 4-6 s, averaged over both feet, at
             the nearest tick within +-0.3 s where both feet carry at least 20 % of the floor force; "head_feet".
             Cross-checks: "head_gyro" = integral of the Brain's world yaw rate -gb . gyro_body (the noisy, 1-tick-late
             reading the policy sees), and brain_sim_check's own yaw_walk_deg (true trunk yaw, from --walk-at to the
             last command end; for low-head moves that window starts 2 s before the step, at zero command).
             After a turn the feet can point away from the trunk (hip yaw), so head_feet is a check, not the heading;
             it is the heading only for a log without trunk_yaw.
  frame      forward/left axes of the trunk heading at the move start; dx = forward, dy = left, cm.
  toes       toe point = foot body origin + L along the foot's yaw, L from the stand ticks (4-6 s): the largest front of
             the lowest sole band (diag.<side>_sole_mm[1], mm along the heading from the COM) minus the foot origin's own
             projection along the stance heading; it points along the foot's calibrated heading. Foot pitch is ignored (a lifted toe counts at its plan position).
             reach = furthest forward position of either toe, from the move start to 4 s after the command end, beyond
             the starting toe line (the front-most toe at the move start), cm. A ball 3 cm in front of the toes is
             counted as touched when reach >= 3.0.
Times: (i) command end, (ii) 4 s after it; coast = (ii) - (i). A seed that fell (out row fell_at) at or before (ii)
is counted in falls and left out of the statistics.
"""
import argparse
import glob
import gzip
import json
import math
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SETTLE = 4.0
KICK_CM = 3.0
STEP_DEG = 20.0          # a turn counts as stepped at |heading change| >= 20 deg over the command (robot: the 6 of
#                          21 turns that did not step turned 1.9 to 14.8 deg in all)
TOTAL_RUNS, MIN_RC0 = 380, 360


def rows(path):
    op = gzip.open if path.endswith(".gz") else open
    with op(path, "rt") as h:
        for line in h:
            try:
                yield json.loads(line)
            except Exception:
                pass


def out_row(path):
    last = None
    if os.path.exists(path):
        for line in open(path):
            line = line.strip()
            if line.startswith("{"):
                try:
                    last = json.loads(line)
                except Exception:
                    pass
    return last


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Run:
    def __init__(self, path):
        t, trunk, fy, fpos, fn, gz, sole, ty = [], [], [], [], [], [], [], []
        for r in rows(path):
            dg = r.get("diag")
            if dg is None:
                continue
            t.append(r["t"])
            trunk.append(dg["trunk"][:2])
            ty.append(None if dg.get("trunk_yaw") is None else math.radians(dg["trunk_yaw"]))
            com = dg["com"][:2]
            fy.append([math.radians(dg["left"]["yaw"]), math.radians(dg["right"]["yaw"])])
            fpos.append([dg["left"]["pos"][:2], dg["right"]["pos"][:2]])
            fn.append([dg["left"]["fn"], dg["right"]["fn"]])
            gb, gy = r.get("gb"), r.get("gyro_body")
            gz.append(-float(np.dot(gb, gy)) if gb and gy else 0.0)
            sole.append([None if dg.get(s + "_sole_mm") is None else dg[s + "_sole_mm"][1] / 1000.0 for s in ("left", "right")]
                        + [com])
        self.t = np.array(t)
        self.trunk = np.array(trunk)
        self.fy = np.array(fy)
        self.fpos = np.array(fpos)
        self.fn = np.array(fn)
        self.psi_g = np.concatenate([[0.0], np.cumsum(np.array(gz)[:-1] * 0.02)]) if len(gz) else np.array([])
        self.sole = sole
        self.has_yaw = bool(ty) and all(v is not None for v in ty)
        self.ty = np.unwrap(np.array(ty, float)) if self.has_yaw else None
        self.toe_l = self._toe_len()

    def trunk_heading(self, tt):
        """True trunk yaw (unwrapped rad) at tt; the feet heading for a log without trunk_yaw."""
        if self.has_yaw:
            return float(self.ty[self.idx(tt)])
        return self.feet_heading(tt)[0]

    def idx(self, tt):
        return int(np.clip(np.searchsorted(self.t, tt - 1e-6), 0, len(self.t) - 1))

    def _stand_ticks(self):
        return np.where((self.t >= 4.0) & (self.t < 6.0))[0]

    @staticmethod
    def _pos_heading(pl, pr):
        """Heading of a side-by-side stance: perpendicular to the right-to-left foot vector."""
        v = np.asarray(pl) - np.asarray(pr)
        return math.atan2(-v[0], v[1])

    def _calibrate(self):
        """The foot body frames are not toe-aligned (MJCF export: the left foot's x points backward, about 180 deg
        from the right's; read 2026-11-28 on a walk-supplement diag log). Per foot, the offset between its frame yaw
        and the stance heading (perpendicular to the foot-to-foot vector) is taken over the stand ticks 4-6 s, so
        foot heading = frame yaw - offset (the stand toe-out is folded into the offset)."""
        st = self._stand_ticks()
        if len(st) == 0:
            self.off = np.zeros(2)
            return
        off = [[], []]
        for i in st:
            h = self._pos_heading(self.fpos[i, 0], self.fpos[i, 1])
            for s in (0, 1):
                off[s].append(wrap(self.fy[i, s] - h))
        self.off = np.array([math.atan2(np.sin(o).mean(), np.cos(o).mean()) for o in off])

    def heading_at(self, i):
        a = self.fy[i] - self.off
        return math.atan2(np.sin(a).sum(), np.cos(a).sum())

    def feet_heading(self, tt, win=0.3):
        """Mean calibrated foot heading at the planted tick nearest to tt (None when none within win)."""
        tot = self.fn.sum(axis=1)
        ok = (self.fn.min(axis=1) >= 0.2 * np.maximum(tot, 1e-9)) & (np.abs(self.t - tt) <= win)
        if not ok.any():
            return None, None
        cand = np.where(ok)[0]
        i = cand[np.argmin(np.abs(self.t[cand] - tt))]
        return self.heading_at(i), float(self.t[i])

    def _toe_len(self):
        """L per foot (m): front of the lowest sole band along the stance heading, from the stand ticks 4-6 s."""
        self._calibrate()
        Ls = [[], []]
        for i in self._stand_ticks():
            h = self._pos_heading(self.fpos[i, 0], self.fpos[i, 1])
            fwd = np.array([math.cos(h), math.sin(h)])
            com = np.array(self.sole[i][2])
            for s in (0, 1):
                front = self.sole[i][s]
                if front is not None:
                    Ls[s].append(front - float(fwd @ (self.fpos[i, s] - com)))
        # max: the band is the part of the sole within 0.3 mm of its lowest point, so a sole tilted on its heel shows
        # a short band; the longest band seen while standing is the nearest to the real toe (still a lower bound)
        return [float(np.max(L)) if L else 0.0 for L in Ls]

    def toes(self, i):
        out = []
        for s in (0, 1):
            h = self.fy[i, s] - self.off[s]
            out.append(self.fpos[i, s] + self.toe_l[s] * np.array([math.cos(h), math.sin(h)]))
        return out


def stats(v):
    v = [x for x in v if x is not None]
    if not v:
        return None
    a = np.array(v, float)
    return dict(mean=round(float(a.mean()), 2), median=round(float(np.median(a)), 2),
                sd=round(float(a.std(ddof=1)) if len(a) > 1 else 0.0, 2),
                min=round(float(a.min()), 2), max=round(float(a.max()), 2), n=len(a))


def segment(run, walk_at, s0, s1, fell_at):
    t0, t1 = walk_at + s0, walk_at + s1
    t2 = t1 + SETTLE
    if fell_at is not None and fell_at <= t2:
        return dict(fell=True, fell_at=fell_at)
    h0 = run.trunk_heading(t0)
    hf0, _ = run.feet_heading(t0)
    if h0 is None:
        return dict(fell=False, error="no heading at the move start")
    fwd, left = np.array([math.cos(h0), math.sin(h0)]), np.array([-math.sin(h0), math.cos(h0)])
    i0, i1, i2 = run.idx(t0), run.idx(t1), run.idx(t2)
    p0 = run.trunk[i0]
    res = dict(fell=False, trunk_yaw_logged=run.has_yaw)
    for tag, i, tt in (("end", i1, t1), ("after", i2, t2)):
        d = run.trunk[i] - p0
        h = run.trunk_heading(tt)
        hf, _ = run.feet_heading(tt)
        res[tag] = dict(dx=round(float(fwd @ d) * 100, 2), dy=round(float(left @ d) * 100, 2),
                        head=None if h is None else round(math.degrees(h - h0) if run.has_yaw else math.degrees(wrap(h - h0)), 2),
                        head_feet=None if hf is None or hf0 is None else round(math.degrees(wrap(hf - hf0)), 2),
                        head_gyro=round(math.degrees(float(run.psi_g[i] - run.psi_g[i0])), 2))
    e, a = res["end"], res["after"]
    res["coast"] = dict(dx=round(a["dx"] - e["dx"], 2), dy=round(a["dy"] - e["dy"], 2),
                        head=None if e["head"] is None or a["head"] is None else round(a["head"] - e["head"], 2))
    # turn rate as the robot table computes it (robot-20261128/move-scatter/moves.py line 169):
    # (yaw(t1) - yaw(t0 + 0.3)) / (dur - 0.3), deg/s, only for dur > 0.8; the robot averages yaw over 0.1 s around
    # t0 + 0.3, here the tick at t0 + 0.3. stepped: |heading change t0 -> t1| >= STEP_DEG
    dur = t1 - t0
    hs = run.trunk_heading(t0 + 0.3)
    h1 = run.trunk_heading(t1)
    if run.has_yaw and h1 is not None:
        res["turn_cmd_deg"] = round(math.degrees(h1 - h0), 2)
        res["stepped"] = abs(res["turn_cmd_deg"]) >= STEP_DEG
        res["rate_dps"] = round(math.degrees(h1 - hs) / (dur - 0.3), 2) if dur > 0.8 and hs is not None else None
    line0 = max(float(fwd @ p) for p in run.toes(i0))
    reach = max(max(float(fwd @ p) for p in run.toes(i)) for i in range(i0, i2 + 1)) - line0
    res["toe_reach_cm"] = round(reach * 100, 2)
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dir", default=HERE)
    ap.add_argument("--n1", action="store_true", help="stage N1: read out_n1/ and ticks_n1/, write n1_verdict.*")
    ap.add_argument("--n1-selftest", action="store_true", help="check the N1 verdict logic on synthetic medians")
    a = ap.parse_args()
    if a.n1_selftest:
        n1_selftest()
        return
    if a.n1:
        n1_main(a.dir)
        return
    spec = json.load(open(os.path.join(a.dir, "moves.json")))
    walk_at = spec["walk_at"]
    report, lines, toe_ls = {}, [], set()
    run_falls = {"s3": [0, 0], "walk61": [0, 0]}  # runs that fell anywhere (out row fell_at), runs read
    for pol in ("s3", "walk61"):
        for mv in spec["moves"]:
            segs = mv["segments"]
            per = [[] for _ in segs]
            seeds = 0
            yaw_walk = []
            for f in sorted(glob.glob(os.path.join(a.dir, "ticks", f"{pol}_{mv['name']}_s*.jsonl*"))):
                stem = os.path.basename(f).split(".jsonl")[0]
                o = out_row(os.path.join(a.dir, "out", stem + ".out"))
                if o is None:
                    continue
                seeds += 1
                run_falls[pol][1] += 1
                run_falls[pol][0] += o.get("fell_at") is not None
                run = Run(f)
                toe_ls.add(tuple(round(x * 1000, 1) for x in run.toe_l))
                yaw_walk.append(o.get("yaw_walk_deg"))
                for k, (s0, s1) in enumerate(segs):
                    per[k].append(segment(run, walk_at, s0, s1, o.get("fell_at")))
            for k, res in enumerate(per):
                name = mv["name"] + (f"#{k + 1}" if len(segs) > 1 else "")
                up = [r for r in res if not r.get("fell") and "error" not in r]
                g = lambda tag, key: stats([r[tag][key] for r in up])
                summ = dict(seeds=seeds, falls=sum(1 for r in res if r.get("fell")),
                            errors=sum(1 for r in res if "error" in r),
                            end=dict(dx=g("end", "dx"), dy=g("end", "dy"), head=g("end", "head"),
                                     head_feet=g("end", "head_feet"), head_gyro=g("end", "head_gyro")),
                            after=dict(dx=g("after", "dx"), dy=g("after", "dy"), head=g("after", "head"),
                                       head_feet=g("after", "head_feet"), head_gyro=g("after", "head_gyro")),
                            coast=dict(dx=g("coast", "dx"), dy=g("coast", "dy"), head=g("coast", "head")),
                            trunk_yaw_logged=all(r.get("trunk_yaw_logged") for r in up) if up else None,
                            toe_reach_cm=stats([r["toe_reach_cm"] for r in up]),
                            toe_over_3cm=sum(1 for r in up if r["toe_reach_cm"] >= KICK_CM),
                            yaw_walk_deg_true=stats(yaw_walk) if k == len(segs) - 1 else None,
                            rate_dps_stepped=stats([abs(r["rate_dps"]) for r in up
                                                    if r.get("stepped") and r.get("rate_dps") is not None]),
                            not_stepped=sum(1 for r in up if r.get("stepped") is False),
                            turn_cmd_deg=stats([r.get("turn_cmd_deg") for r in up]),
                            runs=res)
                report[f"{pol}/{name}"] = summ

                def ms(x):
                    return "      -" if x is None else f"{x['median']:+6.1f} sd {x['sd']:.1f} [{x['min']:+.1f},{x['max']:+.1f}]"
                af, tr = summ["after"], summ["toe_reach_cm"]
                extra = ""
                if name.startswith("spin"):
                    rt = summ["rate_dps_stepped"]
                    extra = (f"  |rate| stepped {'-' if rt is None else rt['median']:>5} deg/s"
                             f" not stepped {summ['not_stepped']}")
                lines.append(f"{pol:7s} {name:11s} n{len(up):2d} fall {summ['falls']}  "
                             f"+4s dx {ms(af['dx'])}  dy {ms(af['dy'])}  yaw {ms(af['head'])}  "
                             f"toe {ms(tr)} >=3cm {summ['toe_over_3cm']}{extra}"
                             + ("" if summ["trunk_yaw_logged"] in (True, None) else "  [yaw = FEET heading]"))
    head = ("cm and deg over upright seeds: median sd [min,max]; trunk displacement 4 s after the command end in the "
            "frame of the trunk heading at the command start (dx forward, dy left); yaw + = left (true trunk yaw); "
            f"toe = reach beyond the start toe line; toe lengths L (mm, left/right) seen: {sorted(toe_ls)}")
    print(head)
    for line in lines:
        print(line)
    print("\nrepeat spread (sd over seeds, +4 s): dx dy yaw")
    for key, s in report.items():
        af = s["after"]
        sd = lambda x: "  -  " if x is None else f"{x['sd']:5.2f}"
        print(f"  {key:20s} {sd(af['dx'])} {sd(af['dy'])} {sd(af['head'])}")
    json.dump(dict(note=head, spec=os.path.join(a.dir, "moves.json"), cells=report, run_falls=run_falls),
              open(os.path.join(a.dir, "moves_read.json"), "w"), indent=1)
    verdict(a.dir, report, run_falls)


def rc_ok(d):
    p = os.path.join(d, "out", "rc.txt")
    return sum(1 for line in open(p) if line.rstrip().endswith("rc 0")) if os.path.exists(p) else 0


def verdict(d, report, run_falls):
    """Stage N0 verdict, policy s3: PASS when (5) holds and at least 2 of (1), (2), (3) hold, and >= MIN_RC0 runs
    finished with rc 0; else KILL. (4) falls are printed, not deciding."""
    out, res = [], {}

    def med(cell, tag, key):
        s = report.get(cell)
        x = None if s is None else s[tag][key]
        return None if x is None else x["median"]

    def band(v, lo, hi):
        return v is not None and lo <= v <= hi

    def fmt(v):
        return "missing" if v is None else f"{v:+.2f}"

    b = med("s3/back12", "after", "dx")
    retreat = None if b is None else -b
    res["1"] = band(retreat, -1.0, 6.0)
    out.append(f"(1) back12 median retreat {fmt(retreat)} cm, band -1..6: {'HOLDS' if res['1'] else 'FAILS'}")

    ok2 = []
    for mv in ("spinL", "spinR"):
        s = report.get(f"s3/{mv}")
        rt = None if s is None or s["rate_dps_stepped"] is None else s["rate_dps_stepped"]["median"]
        ok2.append(band(rt, 7.7, 18.5))
        ns = None if s is None else s["not_stepped"]
        out.append(f"(2) {mv} median |rate| stepped {fmt(rt)} deg/s, band 7.7..18.5: {'in' if ok2[-1] else 'out'}"
                   f"; not stepped {ns} of {None if s is None else len([r for r in s['runs'] if not r.get('fell')])}"
                   f" (robot: 6 of 21)")
    res["2"] = all(ok2)
    out.append(f"(2) both spins: {'HOLDS' if res['2'] else 'FAILS'}")

    n3 = 0
    for mv, lo, hi in (("burstA", 1.7, 5.1), ("burstC", 3.8, 11.3), ("creepB", 6.0, 17.9)):
        v = med(f"s3/{mv}", "after", "dx")
        n3 += band(v, lo, hi)
        out.append(f"(3) {mv} median forward {fmt(v)} cm, band {lo}..{hi}: {'in' if band(v, lo, hi) else 'out'}")
    res["3"] = n3 >= 2
    out.append(f"(3) {n3} of 3 in band (needs 2): {'HOLDS' if res['3'] else 'FAILS'}")

    vr, vl = med("s3/spinR", "after", "dx"), med("s3/spinL", "after", "dx")
    res["5"] = band(vr, 2.9, 15.0)
    out.append(f"(5) spinR median forward travel {fmt(vr)} cm, band 2.9..15 (robot +5.7, ~10): "
               f"{'HOLDS' if res['5'] else 'FAILS'}; spinL {fmt(vl)} cm")

    for pol in ("walk61", "s3"):
        f, n = run_falls[pol]
        out.append(f"(4) falls {pol}: {f} of {n} runs (not deciding)")

    n_rc = rc_ok(d)
    rc_hold = n_rc >= MIN_RC0
    out.append(f"runs finished rc 0: {n_rc} of {TOTAL_RUNS} (needs {MIN_RC0}): {'HOLDS' if rc_hold else 'FAILS'}")
    n123 = sum(res[k] for k in ("1", "2", "3"))
    stage = "PASS" if res["5"] and n123 >= 2 and rc_hold else "KILL"
    out.append(f"STAGE VERDICT: {stage}  ((5) {'holds' if res['5'] else 'fails'}, {n123} of (1)(2)(3) hold, "
               f"rc 0 {n_rc})")
    print("\n" + "\n".join(out))
    with open(os.path.join(d, "n0_verdict.txt"), "w") as f:
        f.write("\n".join(out) + "\n")
    json.dump(dict(verdict=stage, lines=res, rc0=n_rc, text=out), open(os.path.join(d, "n0_verdict.json"), "w"),
              indent=1)


# ---------------------------------------------------------------------------------------------------------------
# Stage N1 (moves_n1.sh): policies s3, n1s1, n1s2 x 25 moves ("moves" + "n1_moves" of moves.json) x 10 seeds.
# Reads out_n1/ and ticks_n1/, writes moves_read_n1.json, n1_verdict.json and n1_verdict.txt. The N0 path above is
# unchanged. Sign convention (from segment()): dx = forward, dy = left positive, head = trunk yaw change, left
# (counterclockwise seen from above) positive, all in the frame of the trunk heading at the command start and read
# 4 s after the command end. travel = hypot(dx, dy) per run; its median over seeds is used.
# Every threshold of the N1 verdict is here.
N1_POLICIES = ("s3", "n1s1", "n1s2")
N1_NEW = ("n1s1", "n1s2")
N1_TOTAL_RUNS, N1_MIN_RC0 = 750, 720
# (A) short steps
G_FWD_DX, G_SIDE_DY = 4.8, 4.2      # cm, targets: 0.08 m/s x 0.6 s and 0.07 m/s x 0.6 s
A_TOL_CM = 1.5                      # target axis and cross axis, median
A_TOL_DEG = 5.0                     # heading, median
A_SD_CM = 1.5                       # sd over seeds of the target-axis displacement
# (B) turns
SPIN_TRAVEL_MAX = 2.0               # cm, spinL and spinR median travel
G_TURN_DEG = 20.6                   # 0.3 rad/s x 1.2 s
B_TOL_DEG = 5.0
G_TURN_TRAVEL_MAX = 1.5             # cm
# (C) no kick, real steps
C_REACH_MARGIN = 1.0                # cm
# median forward toe reach limit per cell, cm: g_fwd = commanded forward displacement + margin; g_side is commanded
# sideways, so its limit is line (A)'s cross-axis allowance + margin
C_REACH_LIMIT = {"g_fwd": G_FWD_DX + C_REACH_MARGIN, "g_side": A_TOL_CM + C_REACH_MARGIN}
C_TURN_CELLS = ("g_turn",)          # kick count decides here only
C_TURN_PRINT_ONLY = ("spinL", "spinR")
C_TURN_REASON = ("spinL/spinR toe reach is a reading only: a pure in-place turn swings a toe forward by up to about "
                 "1 cm, the 60 deg turns are bounded by (B)'s travel line and its KILL, and the coordinator only turns "
                 "with the ball 10 cm or more away")
C_TURN_MAX_KICKS = 0                # seeds with toe reach >= KICK_CM allowed on each turn cell
C_LIFT_CELLS = ("g_fwd", "g_side", "g_turn")
LIFT_MM = 5.0                       # foot lift: foot-body origin z >= its stand median + this, during the command
C_MIN_LIFT_SEEDS = 9                # of 10 seeds
TOE_REACH_DEF = ("toe reach = furthest forward position of either toe point (foot-body origin + L along the foot's "
                 "calibrated yaw, L = front of the lowest sole band from the stand ticks 4-6 s), projected on the "
                 "forward axis of the trunk heading at the command start, from the command start to 4 s after the "
                 "command end, minus the front-most toe at the command start, cm (forward only, also on g_side)")
LIFT_DEF = (f"foot lift = either foot's body-origin z (diag.<side>.pos[2]) at {LIFT_MM:.0f} mm or more above its "
            "median over the stand ticks 4-6 s at any tick from the command start to the command end")
# (D) walking kept, against s3's own medians in the same run
D_MOVES = ("fwd10", "fwd15")
D_TOL_CM, D_TOL_DEG = 2.0, 5.0
D_MAX_FALLS = 0                     # over all runs of the policy
# (D) the parent's presses still start: per seed, the cell's main quantity in the command's direction >= this
# fraction of s3's median of it, in >= D_MIN_START_SEEDS of 10 seeds, and no fall in the cell
D_START_CELLS = {"fwd10": ("dx", 1), "fwd15": ("dx", 1), "vxm20": ("dx", -1), "back12": ("dx", -1),
                 "t05": ("head", 1), "t10": ("head", -1)}
D_START_FRAC = 0.5
D_MIN_START_SEEDS = 9
D_PARENT_MIN = {"dx": 1.0, "head": 3.0}  # s3 median under this (cm, deg): parent does not start, not deciding
# kill lines, for either new policy
KILL_SPIN_TRAVEL = 3.5              # cm or more
KILL_TURN_KICKS = 3                 # seeds with toe reach >= KICK_CM on g_turn, or more
KILL_TARGET_OFF = 3.0               # cm or more from target along the move's own axis (g_fwd dx, g_side dy)
KILL_FALLS = 3                      # falls over all runs of the policy, or more
# printed, not deciding
N1_PRINT_ONLY = ("g_back", "vxm10", "vxp10", "vyp10", "vym10", "vtp15")


def n1_foot_z(path):
    """Tick times and foot-body origin z (m, columns left, right) from a --tick-diag log."""
    t, z = [], []
    for r in rows(path):
        dg = r.get("diag")
        if dg is None:
            continue
        t.append(r["t"])
        z.append([dg["left"]["pos"][2], dg["right"]["pos"][2]])
    return np.array(t), np.array(z)


def n1_lift(t, z, walk_at, s0, s1):
    """Largest rise (mm) of either foot's z above its stand median (ticks 4-6 s) from command start to end; None when
    the log has no stand ticks or no command ticks."""
    st = (t >= 4.0) & (t < 6.0)
    win = (t >= walk_at + s0 - 1e-6) & (t <= walk_at + s1 + 1e-6)
    if not st.any() or not win.any():
        return None
    base = np.median(z[st], axis=0)
    return round(float((z[win] - base).max()) * 1000, 2)


def n1_summarize(d, pols, moves_list, walk_at, tick_sub="ticks_n1", out_sub="out_n1"):
    """Per policy x move cell summaries, the same fields as main() plus travel; returns report, lines, toe_ls,
    run_falls."""
    report, lines, toe_ls = {}, [], set()
    run_falls = {p: [0, 0] for p in pols}

    def ms(x):
        return "      -" if x is None else f"{x['median']:+6.1f} sd {x['sd']:.1f} [{x['min']:+.1f},{x['max']:+.1f}]"

    for pol in pols:
        for mv in moves_list:
            segs = mv["segments"]
            per = [[] for _ in segs]
            seeds = 0
            for f in sorted(glob.glob(os.path.join(d, tick_sub, f"{pol}_{mv['name']}_s*.jsonl*"))):
                stem = os.path.basename(f).split(".jsonl")[0]
                o = out_row(os.path.join(d, out_sub, stem + ".out"))
                if o is None:
                    continue
                seeds += 1
                run_falls[pol][1] += 1
                run_falls[pol][0] += o.get("fell_at") is not None
                run = Run(f)
                toe_ls.add(tuple(round(x * 1000, 1) for x in run.toe_l))
                tz, zz = n1_foot_z(f)
                for k, (s0, s1) in enumerate(segs):
                    r = segment(run, walk_at, s0, s1, o.get("fell_at"))
                    if not r.get("fell") and "error" not in r:
                        r["lift_mm"] = n1_lift(tz, zz, walk_at, s0, s1)
                    per[k].append(r)
            for k, res in enumerate(per):
                name = mv["name"] + (f"#{k + 1}" if len(segs) > 1 else "")
                up = [r for r in res if not r.get("fell") and "error" not in r]
                g = lambda tag, key: stats([r[tag][key] for r in up])
                summ = dict(seeds=seeds, falls=sum(1 for r in res if r.get("fell")),
                            errors=sum(1 for r in res if "error" in r),
                            end=dict(dx=g("end", "dx"), dy=g("end", "dy"), head=g("end", "head")),
                            after=dict(dx=g("after", "dx"), dy=g("after", "dy"), head=g("after", "head"),
                                       head_feet=g("after", "head_feet"), head_gyro=g("after", "head_gyro")),
                            travel=stats([math.hypot(r["after"]["dx"], r["after"]["dy"]) for r in up]),
                            trunk_yaw_logged=all(r.get("trunk_yaw_logged") for r in up) if up else None,
                            toe_reach_cm=stats([r["toe_reach_cm"] for r in up]),
                            toe_over_3cm=sum(1 for r in up if r["toe_reach_cm"] >= KICK_CM),
                            lift_mm=stats([r.get("lift_mm") for r in up]),
                            lifted=sum(1 for r in up if r.get("lift_mm") is not None and r["lift_mm"] >= LIFT_MM),
                            runs=res)
                report[f"{pol}/{name}"] = summ
                af, tr = summ["after"], summ["toe_reach_cm"]
                lines.append(f"{pol:7s} {name:11s} n{len(up):2d} fall {summ['falls']}  "
                             f"+4s dx {ms(af['dx'])}  dy {ms(af['dy'])}  yaw {ms(af['head'])}  "
                             f"travel {ms(summ['travel'])}  toe {ms(tr)} >=3cm {summ['toe_over_3cm']}  "
                             f"lift {ms(summ['lift_mm'])} >={LIFT_MM:.0f}mm {summ['lifted']}"
                             + ("" if summ["trunk_yaw_logged"] in (True, None) else "  [yaw = FEET heading]"))
    return report, lines, toe_ls, run_falls


def n1_medians(report, pols):
    """Plain dict {pol: {move: {dx, dy, head, travel, dx_sd, dy_sd, falls, n}}} of the +4 s medians."""
    out = {}
    for key, s in report.items():
        pol, mv = key.split("/", 1)
        if pol not in pols:
            continue
        af = s["after"]
        m = lambda x, f="median": None if x is None else x[f]
        up = [r for r in s["runs"] if not r.get("fell") and "error" not in r]
        out.setdefault(pol, {})[mv] = dict(dx=m(af["dx"]), dy=m(af["dy"]), head=m(af["head"]),
                                           travel=m(s["travel"]), dx_sd=m(af["dx"], "sd"), dy_sd=m(af["dy"], "sd"),
                                           falls=s["falls"], n=None if af["dx"] is None else af["dx"]["n"],
                                           seeds=s["seeds"], toe=m(s["toe_reach_cm"]), toe_over3=s["toe_over_3cm"],
                                           lifted=s["lifted"],
                                           dx_runs=[r["after"]["dx"] for r in up],
                                           head_runs=[r["after"]["head"] for r in up])
    return out


def n1_verdict(med, run_falls, rc0):
    """Stage N1 verdict from plain dicts.
    med: {pol: {move: {"dx", "dy", "head", "travel", "dx_sd", "dy_sd", "toe" (medians, cm, deg), "toe_over3",
    "lifted", "falls", "seeds", "n" (counts), "dx_runs", "head_runs" (per upright seed)}}}; run_falls: {pol: [falls,
    runs]}; rc0: runs with rc 0. A missing value fails its line and never kills. Returns dict(verdict="PASS"|"FAIL"|"KILL", reason=str, text=[lines], lines={...})."""
    text, held, kills = [], {}, []

    def v(pol, mv, key):
        return med.get(pol, {}).get(mv, {}).get(key)

    def within(x, target, tol):
        return x is not None and abs(x - target) <= tol

    def at_most(x, lim):
        return x is not None and x <= lim

    def f(x):
        return "missing" if x is None else f"{x:+.2f}"

    def s3b(mv, key):
        return f" (s3 {f(v('s3', mv, key))})"

    for pol in N1_NEW:
        # (A) short steps
        a = []
        for mv, ax, cross, tgt, sdk in (("g_fwd", "dx", "dy", G_FWD_DX, "dx_sd"), ("g_side", "dy", "dx", G_SIDE_DY, "dy_sd")):
            checks = [("along", v(pol, mv, ax), within(v(pol, mv, ax), tgt, A_TOL_CM), f"{tgt}+-{A_TOL_CM} cm", ax),
                      ("cross", v(pol, mv, cross), within(v(pol, mv, cross), 0.0, A_TOL_CM), f"0+-{A_TOL_CM} cm", cross),
                      ("heading", v(pol, mv, "head"), within(v(pol, mv, "head"), 0.0, A_TOL_DEG), f"0+-{A_TOL_DEG} deg", "head"),
                      ("sd", v(pol, mv, sdk), at_most(v(pol, mv, sdk), A_SD_CM), f"<={A_SD_CM} cm", sdk)]
            for lab, x, ok, band, key in checks:
                a.append(ok)
                text.append(f"(A) {pol} {mv} {lab} {key} {f(x)}, {band}: {'in' if ok else 'out'}{s3b(mv, key)}")
            off = v(pol, mv, ax)
            if off is not None and abs(off - tgt) >= KILL_TARGET_OFF:
                kills.append(f"{pol} {mv} {ax} {off:+.2f} cm is {KILL_TARGET_OFF} cm or more from {tgt}")
        held[(pol, "A")] = all(a)
        text.append(f"(A) {pol}: {'HOLDS' if all(a) else 'FAILS'}")

        # (B) turns
        b = []
        for mv in ("spinL", "spinR"):
            tr = v(pol, mv, "travel")
            ok = at_most(tr, SPIN_TRAVEL_MAX)
            b.append(ok)
            text.append(f"(B) {pol} {mv} travel {f(tr)} cm, <={SPIN_TRAVEL_MAX}: {'in' if ok else 'out'}{s3b(mv, 'travel')}")
            if tr is not None and tr >= KILL_SPIN_TRAVEL:
                kills.append(f"{pol} {mv} travel {tr:+.2f} cm is {KILL_SPIN_TRAVEL} cm or more")
        hd, tr = v(pol, "g_turn", "head"), v(pol, "g_turn", "travel")
        ok_h, ok_t = within(hd, G_TURN_DEG, B_TOL_DEG), at_most(tr, G_TURN_TRAVEL_MAX)
        b += [ok_h, ok_t]
        text.append(f"(B) {pol} g_turn heading {f(hd)} deg, {G_TURN_DEG}+-{B_TOL_DEG}: {'in' if ok_h else 'out'}"
                    f"{s3b('g_turn', 'head')}")
        text.append(f"(B) {pol} g_turn travel {f(tr)} cm, <={G_TURN_TRAVEL_MAX}: {'in' if ok_t else 'out'}"
                    f"{s3b('g_turn', 'travel')}")
        held[(pol, "B")] = all(b)
        text.append(f"(B) {pol}: {'HOLDS' if all(b) else 'FAILS'}  (travel = median over seeds of hypot(dx, dy), cm)")

        # (C) no kick, real steps
        c = []
        for mv, lim in C_REACH_LIMIT.items():
            x = v(pol, mv, "toe")
            ok = at_most(x, lim)
            c.append(ok)
            text.append(f"(C) {pol} {mv} median toe reach {f(x)} cm, <={lim:.1f}: {'in' if ok else 'out'}{s3b(mv, 'toe')}")
        for mv in C_TURN_CELLS:
            nk = v(pol, mv, "toe_over3")
            ok = nk is not None and v(pol, mv, "n") and nk <= C_TURN_MAX_KICKS
            c.append(bool(ok))
            text.append(f"(C) {pol} {mv} seeds with toe reach >={KICK_CM} cm: {nk}, <={C_TURN_MAX_KICKS}: "
                        f"{'in' if ok else 'out'} (s3 {v('s3', mv, 'toe_over3')})")
            if nk is not None and nk >= KILL_TURN_KICKS:
                kills.append(f"{pol} {mv} {nk} seeds with toe reach >= {KICK_CM} cm ({KILL_TURN_KICKS} or more)")
        for mv in C_TURN_PRINT_ONLY:
            text.append(f"(C reading, not deciding) {pol} {mv} median toe reach {f(v(pol, mv, 'toe'))} cm, seeds >="
                        f"{KICK_CM} cm: {v(pol, mv, 'toe_over3')} (s3 {f(v('s3', mv, 'toe'))} cm, "
                        f"{v('s3', mv, 'toe_over3')} seeds)")
        text.append(f"(C) {C_TURN_REASON}")
        for mv in C_LIFT_CELLS:
            nl = v(pol, mv, "lifted")
            ok = nl is not None and nl >= C_MIN_LIFT_SEEDS
            c.append(ok)
            text.append(f"(C) {pol} {mv} seeds with a foot lift: {nl}, >={C_MIN_LIFT_SEEDS}: {'in' if ok else 'out'}"
                        f" (s3 {v('s3', mv, 'lifted')})")
        held[(pol, "C")] = all(c)
        text.append(f"(C) {pol}: {'HOLDS' if all(c) else 'FAILS'}")

        # (D) walking kept
        dd = []
        for mv in D_MOVES:
            for key, tol, unit in (("dx", D_TOL_CM, "cm"), ("head", D_TOL_DEG, "deg")):
                x, ref = v(pol, mv, key), v("s3", mv, key)
                ok = ref is not None and within(x, ref, tol)
                dd.append(ok)
                text.append(f"(D) {pol} {mv} {key} {f(x)} {unit}, s3 {f(ref)} +-{tol}: {'in' if ok else 'out'}")
        for mv, (key, sgn) in D_START_CELLS.items():
            ref = v("s3", mv, key)
            ref = None if ref is None else sgn * ref
            unit = "cm" if key == "dx" else "deg"
            if ref is None or ref < D_PARENT_MIN[key]:
                text.append(f"(D) {pol} {mv}: not deciding: parent does not start (s3 median {f(ref)} {unit} in the "
                            f"command direction, under {D_PARENT_MIN[key]})")
                continue
            vals = [sgn * x for x in (v(pol, mv, key + "_runs") or []) if x is not None]
            n_ok = sum(1 for x in vals if x >= D_START_FRAC * ref)
            nfc = v(pol, mv, "falls")
            ok = n_ok >= D_MIN_START_SEEDS and nfc == 0
            dd.append(ok)
            text.append(f"(D) {pol} {mv} seeds with {key} >= {D_START_FRAC} x s3 median ({D_START_FRAC * ref:+.2f} "
                        f"{unit}): {n_ok} of {v(pol, mv, 'seeds')}, >={D_MIN_START_SEEDS}, falls {nfc}: "
                        f"{'in' if ok else 'out'}")
        nf, nr = run_falls.get(pol, [None, 0])
        ok_f = nf is not None and nr > 0 and nf <= D_MAX_FALLS
        dd.append(ok_f)
        sf = run_falls.get("s3", [None, 0])
        text.append(f"(D) {pol} falls {nf} of {nr} runs, <={D_MAX_FALLS}: {'in' if ok_f else 'out'} (s3 {sf[0]} of {sf[1]})")
        if nf is not None and nf >= KILL_FALLS:
            kills.append(f"{pol} {nf} falls ({KILL_FALLS} or more)")
        held[(pol, "D")] = all(dd)
        text.append(f"(D) {pol}: {'HOLDS' if all(dd) else 'FAILS'}")

    for mv in N1_PRINT_ONLY:
        parts = [f"{p} dx {f(v(p, mv, 'dx'))} dy {f(v(p, mv, 'dy'))} yaw {f(v(p, mv, 'head'))}" for p in N1_POLICIES]
        text.append(f"(print) {mv}: " + " | ".join(parts))

    rc_hold = rc0 is not None and rc0 >= N1_MIN_RC0
    text.append(f"runs finished rc 0: {rc0} of {N1_TOTAL_RUNS} (needs {N1_MIN_RC0}): {'HOLDS' if rc_hold else 'FAILS'}")
    for k in kills:
        text.append(f"KILL {k}")
    failed = [f"{p} {c}" for (p, c), ok in held.items() if not ok]
    if kills:
        stage, reason = "KILL", "kill line: " + "; ".join(kills)
    elif not failed and rc_hold:
        stage, reason = "PASS", "(A), (B), (C), (D) hold for n1s1 and n1s2, rc 0 " + str(rc0)
    else:
        stage = "FAIL"
        reason = "not held: " + ", ".join(failed + ([] if rc_hold else [f"rc 0 {rc0} < {N1_MIN_RC0}"]))
    text.append(f"definitions: {TOE_REACH_DEF}; {LIFT_DEF}; travel = median over seeds of hypot(dx, dy)")
    text.append(f"STAGE VERDICT: {stage}  ({reason})")
    return dict(verdict=stage, reason=reason, text=text, lines={f"{p} {c}": ok for (p, c), ok in held.items()},
                kills=kills, rc0=rc0)


def n1_main(d):
    spec = json.load(open(os.path.join(d, "moves.json")))
    moves_list = spec["moves"] + spec["n1_moves"]
    report, lines, toe_ls, run_falls = n1_summarize(d, N1_POLICIES, moves_list, spec["walk_at"])
    head = ("stage N1, cm and deg over upright seeds: median sd [min,max]; trunk displacement 4 s after the command "
            "end in the frame of the trunk heading at the command start (dx forward, dy left); yaw + = left (true "
            "trunk yaw); travel = hypot(dx, dy); toe = reach beyond the start toe line; toe lengths L (mm, "
            f"left/right) seen: {sorted(toe_ls)}")
    print(head)
    by_move = {}
    for line in lines:  # group the rows by move so s3 sits beside n1s1 and n1s2
        by_move.setdefault(line[8:20].strip(), []).append(line)
    for mv in by_move:
        for line in by_move[mv]:
            print(line)
    json.dump(dict(note=head, spec=os.path.join(d, "moves.json"), cells=report, run_falls=run_falls),
              open(os.path.join(d, "moves_read_n1.json"), "w"), indent=1)
    p = os.path.join(d, "out_n1", "rc.txt")
    rc0 = sum(1 for line in open(p) if line.rstrip().endswith("rc 0")) if os.path.exists(p) else 0
    res = n1_verdict(n1_medians(report, N1_POLICIES), run_falls, rc0)
    print("\n" + "\n".join(res["text"]))
    with open(os.path.join(d, "n1_verdict.txt"), "w") as f:
        f.write("\n".join(res["text"]) + "\n")
    json.dump(res, open(os.path.join(d, "n1_verdict.json"), "w"), indent=1)


def n1_selftest():
    """Synthetic per-cell values for n1_verdict; each case asserts the stage verdict and, where it matters, which
    line failed or that a cell was printed as not deciding."""
    import copy

    def cell(dx=0.0, dy=0.0, head=0.0, sd=0.5, toe=2.0, kicks=0, lifted=10):
        return dict(dx=dx, dy=dy, head=head, travel=math.hypot(dx, dy), dx_sd=sd, dy_sd=sd, falls=0, n=10, seeds=10,
                    toe=toe, toe_over3=kicks, lifted=lifted, dx_runs=[dx] * 10, head_runs=[head] * 10)

    good = dict(g_fwd=cell(dx=4.8, dy=0.2, head=1.0, toe=5.0), g_side=cell(dx=-0.3, dy=4.0, head=-1.0, toe=0.5),
                g_turn=cell(dx=0.5, dy=0.4, head=21.0), spinL=cell(dx=1.0, dy=0.8, head=60.0),
                spinR=cell(dx=0.9, dy=-0.7, head=-60.0), fwd10=cell(dx=12.0, head=2.0), fwd15=cell(dx=20.0, head=3.0),
                vxm20=cell(dx=-15.0), back12=cell(dx=-14.0), t05=cell(head=43.0), t10=cell(head=-86.0),
                g_back=cell(dx=-4.0))
    s3 = dict(copy.deepcopy(good), fwd10=cell(dx=12.5, head=1.0), fwd15=cell(dx=19.0, head=2.0), spinL=cell(dx=6.4),
              spinR=cell(dx=4.7))
    base = dict(s3=s3, n1s1=copy.deepcopy(good), n1s2=copy.deepcopy(good))
    falls = dict(s3=[0, 250], n1s1=[0, 250], n1s2=[0, 250])

    def edit(pol, mv, **kw):
        m = copy.deepcopy(base)
        m[pol][mv].update(kw)
        return m

    t05_short = [43.0] * 6 + [0.3 * 43.0] * 4
    s3_no_t10 = edit("s3", "t10", head=-1.0, head_runs=[-1.0] * 10)
    s3_no_t10["n1s1"]["t10"].update(head=-1.0, head_runs=[-1.0] * 10)
    cases = [  # name, medians, falls, rc0, verdict, text that must appear
        ("all pass", base, falls, 750, "PASS", None),
        ("spin travel 2.6 cm", edit("n1s2", "spinL", travel=2.6), falls, 750, "FAIL", "n1s2 B"),
        ("spin travel 4 cm", edit("n1s2", "spinL", travel=4.0), falls, 750, "KILL", "spinL travel"),
        ("g_fwd toe reach median 6.5 cm", edit("n1s1", "g_fwd", toe=6.5), falls, 750, "FAIL", "n1s1 C"),
        ("g_turn 3 seeds at 3.2 cm toe reach", edit("n1s2", "g_turn", toe_over3=3), falls, 750, "KILL", "g_turn 3 seeds"),
        ("spinL 3 seeds over 3 cm toe reach, travel 1.8 cm", edit("n1s1", "spinL", toe=3.4, toe_over3=3, travel=1.8),
         falls, 750, "PASS", "(C reading, not deciding) n1s1 spinL"),
        ("g_side toe reach median 3.0 cm", edit("n1s2", "g_side", toe=3.0), falls, 750, "FAIL", "n1s2 C"),
        ("t05 at 30 % of s3 in 4 seeds", edit("n1s1", "t05", head_runs=t05_short), falls, 750, "FAIL", "n1s1 D"),
        ("s3 does not start t10", s3_no_t10, falls, 750, "PASS", "t10: not deciding: parent does not start"),
        ("shuffle: 0 lifts on g_fwd", edit("n1s1", "g_fwd", lifted=0), falls, 750, "FAIL", "n1s1 C"),
        ("rc 0 719", base, falls, 719, "FAIL", "rc 0 719"),
        ("3 falls", base, dict(falls, n1s1=[3, 250]), 750, "KILL", "3 falls"),
        ("1 fall", base, dict(falls, n1s1=[1, 250]), 750, "FAIL", "n1s1 D"),
    ]
    for name, m, fl, rc0, want, must in cases:
        got = n1_verdict(m, fl, rc0)
        assert got["verdict"] == want, (name, want, got["verdict"], got["reason"])
        if must:
            assert any(must in line for line in got["text"]), (name, must, got["reason"])
        print(f"selftest {name}: {got['verdict']} ok  ({got['reason']})")
    print("N1 selftest passed:", len(cases), "cases")


if __name__ == "__main__":
    main()
