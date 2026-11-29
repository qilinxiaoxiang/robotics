"""Offline replay of ball_fusion on the 2026-11-28 robot record at the brain's 50 Hz, with a source ablation and
approach.py's own carry as the baseline.

Data
  data/ticks.npz        brain ticks (extract_ticks.py): q, gb, gyro, raw quat, raw accelerometer, command
  e2ec-diag a1/a2       near-ball-20261128/robot-20261128/e2ec-diag/{a1,a2}.jsonl (scan.py): every recorded camera
                        frame of the two e2ec seepick attempts with the colour blobs' floor points (capture-time joints)
  moves_final.json      the five moves whose translation the standing camera measured (lm: ball before b0, after b1)

Estimators
  heading      BallFusion(sources=()): camera + IMU heading, the speed free (mean 0, sd FREE_SD)
  +cmd         + the command speed prior (fit_speed.py; refitted leave-one-out for the truth-move test)
  +acc         + the accelerometer (still / stepping, zero-velocity updates, stall and coast, integrated accel)
  +legs        + leg odometry (LegOdometry)
  approach     approach.py's carry: IMU heading, V_REAL x dt for any nonzero vx (half speed in the first V_ONSET_S),
               sightings blended ALPHA_WALK / ALPHA_STAND with its JUMP_M rule

Tests
  truth moves  seed at the standing sighting b0, run the ticks blind to b1, error against b1 (5 moves, the cleanest
               test of the motion sources: no sighting in between)
  contact      a moving sample whose sightings, from the last one before the window through k, put the ball within
               CONTACT_X x CONTACT_Y of the toes: the ball may have been touched and rolled, which no robot motion
               source predicts; "free" summaries leave these out
  camera gaps  every sighting k of a1/a2 predicted after holding out the sightings captured in (t_k - G, t_k],
               G = next (k alone), 0.5, 1, 2 s; counted only when the last sighting before the window is at most
               PREV_MAX_S older (the 15 mm ball rolls when touched: e2ec kicked it and re-found it elsewhere)
Sightings reach the filters LAG_S after capture, stamped at capture.

    python3 replay_fusion.py            (seconds; writes replay_fusion.json)
"""
import bisect
import copy
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
MAC = os.path.join(HERE, "..")
sys.path.insert(0, MAC)
import ball_fusion as bf  # noqa: E402

REC = os.path.join(MAC, "..", "..", "..", "extensions", "battery-walk-20261122", "near-ball-20261128", "robot-20261128")
FRAMES = os.path.join(REC, "e2ec-diag")
MOVES = os.path.join(REC, "move-scatter", "moves_final.json")
V_REAL, V_ONSET_S, ALPHA_WALK, ALPHA_STAND, JUMP_M, JUMP_AGREE_M, MIN_AREA = 0.15, 1.0, 0.5, 0.8, 0.25, 0.10, 60
LAG_S = 0.06
PREV_MAX_S = 1.0
CONTACT_X, CONTACT_Y = 0.08, 0.06   # a sighting this close to the toes while the robot steps: the ball may be touched
GAPS = (0.0, 0.5, 1.0, 2.0)
VARIANTS = {"heading": (), "+cmd": ("cmd",), "+acc": ("cmd", "acc"), "+legs": ("cmd", "acc", "legs")}
EXTRA = {"cmd+legs": ("cmd", "legs"), "acc only": ("acc",), "legs only": ("legs",)}


def ticks():
    z = np.load(os.path.join(HERE, "data", "ticks.npz"))
    n = len(z["t"])
    yaw = z["yaw"]
    names = [str(x) for x in z["names"]]
    acc = np.array([bf.linear_accel_heading(a, q, y) for a, q, y in zip(z["acc"], z["quat"], yaw)])
    gyro = np.linalg.norm(z["gyro"], axis=1)
    cmds = [dict(mode=str(m).split("|")[0], vx=float(c[0]), vtheta=float(c[2])) for m, c in zip(z["mode"], z["cmd"])]
    odo = [None] * n
    leg = None
    for i in range(n):
        if i == 0 or z["src"][i] != z["src"][i - 1] or z["t"][i] - z["t"][i - 1] > 0.5:
            leg = bf.LegOdometry(names=names)
        odo[i] = leg.step(list(z["q"][i]), list(z["gb"][i]), yaw[i])
    return dict(t=z["t"], src=z["src"], yaw=yaw, acc=acc, gyro=gyro, cmd=cmds, odo=odo)


def sightings(name):
    out, prev = [], None
    for ln in open(os.path.join(FRAMES, name)):
        r = json.loads(ln)
        hr = 0.0 if prev is None else (r["hp"] - prev["hp"]) / max(1e-3, r["t"] - prev["t"])
        prev = r
        cands = [c for c in r["colour"] if c["ok_min"] and c["floor"] and c["below_h"] and c["floor"][0] >= 0.03]
        if not cands:
            continue
        c = max(cands, key=lambda c: c["area"])
        cmd = r.get("cmd") or {}
        out.append(dict(t=r["t"], xy=tuple(c["floor"]), q=dict(cut=c["box"][1] + c["box"][3] >= 359,
                                                               walking=bool(cmd.get("vx") or cmd.get("vtheta")),
                                                               gyro=float(np.linalg.norm(r.get("gyro") or [0, 0, 0])),
                                                               head_rate=hr)))
    return out


class Carry:
    """approach.py's estimate: Approach.predict and Approach.look's blend, copied from approach.py at 227ee28f."""

    def __init__(self):
        self.est = self.est_yaw = self.walk_t0 = self.pending = self.t = None
        self.ht, self.hy, self.hw = [], [], []
        self.walked = 0.0

    def predict(self, t, yaw, cmd):
        dt = 0.0 if self.t is None else max(0.0, t - self.t)
        vx = cmd.get("vx") or 0.0
        moving = bool(vx or cmd.get("vtheta"))
        self.walk_t0 = (self.walk_t0 or t) if moving else None
        step = V_REAL * (0.5 if t - self.walk_t0 < V_ONSET_S else 1.0) * dt if self.walk_t0 is not None and vx else 0.0
        self.walked += step
        if self.est is not None:
            x, y = bf.rot(-bf.wrap(yaw - self.est_yaw)) @ np.array(self.est)
            self.est = (x - step, y)
        self.est_yaw, self.t = yaw, t
        self.ht.append(t)
        self.hy.append(yaw)
        self.hw.append(self.walked)

    def update(self, t_cap, xy, walking):
        i = min(max(bisect.bisect_left(self.ht, t_cap), 0), len(self.ht) - 1)
        x, y = bf.rot(-bf.wrap(self.est_yaw - self.hy[i])) @ np.array(xy)
        x -= max(0.0, self.walked - self.hw[i])
        if self.est is None:
            self.est = (x, y)
            return
        if math.hypot(x - self.est[0], y - self.est[1]) > JUMP_M:
            if self.pending is not None and math.hypot(x - self.pending[0], y - self.pending[1]) < JUMP_AGREE_M:
                self.est, self.pending = (x, y), None
            else:
                self.pending = (x, y)
            return
        self.pending = None
        a = ALPHA_WALK if walking else ALPHA_STAND
        self.est = (self.est[0] + a * (x - self.est[0]), self.est[1] + a * (y - self.est[1]))

    def reset(self, xy, cov):
        self.est = tuple(xy)

    def estimate(self, t=None):
        return None if self.est is None else (self.est[0], self.est[1], None)


def make(name):
    if name == "approach":
        return Carry()
    return bf.BallFusion(sources=VARIANTS.get(name, EXTRA.get(name)))


def tick(f, T, i):
    if isinstance(f, Carry):
        f.predict(T["t"][i], T["yaw"][i], T["cmd"][i])
    else:
        f.predict(T["t"][i], T["yaw"][i], T["gyro"][i], T["cmd"][i], acc_h=T["acc"][i], odo_dxy=T["odo"][i])


def deliver(f, s):
    if isinstance(f, Carry):
        f.update(s["t"], s["xy"], s["q"]["walking"])
    else:
        f.update(s["t"], s["xy"], s["q"])


def summary(errs):
    if not errs:
        return dict(n=0)
    a = np.array(errs) * 100
    return dict(n=len(a), median_cm=round(float(np.median(a)), 2), mean_cm=round(float(a.mean()), 2),
                p90_cm=round(float(np.percentile(a, 90)), 2))


def within2(e, xy):
    if e[2] is None:
        return None
    d = np.array([e[0] - xy[0], e[1] - xy[1]])
    S = e[2] + bf.measurement_cov(xy)
    return bool(d @ np.linalg.solve(S, d) < 6.18)


def loo_prior(k):
    """speed_fit.json's class fit without move k (the truth-move test must not see its own move)."""
    fit = json.load(open(os.path.join(HERE, "speed_fit.json")))
    out = {}
    for c in ("forward", "back", "turn"):
        vs = [r["dx"] / r["dur"] for r in fit["rows"] if r["cls"] == c and r["k"] != k]
        out[c] = (float(np.mean(vs)), max(0.015, float(np.std(vs, ddof=1)) if len(vs) > 1 else 0.05))
    return out


def truth_moves(T, names):
    res = []
    moves = [m for m in json.load(open(MOVES)) if m.get("lm")]
    saved = (bf.SPEED_FWD, bf.SPEED_BACK, bf.SPEED_TURN)
    for m in moves:
        p = loo_prior(m["k"])
        bf.SPEED_FWD, bf.SPEED_BACK, bf.SPEED_TURN = p["forward"], p["back"], p["turn"]
        b0, b1 = m["lm"]["b0"], m["lm"]["b1"]
        idx = [i for i in range(len(T["t"])) if T["src"][i] == m["src"] and b0["t"] <= T["t"][i] <= b1["t"]]
        rec = dict(k=m["k"], prim=m["prim"], dur=round(m["dur"], 2), cmd=[m["vx"], round(m["vth"], 3)],
                   b0=[round(b0["x"], 3), round(b0["y"], 3)], b1=[round(b1["x"], 3), round(b1["y"], 3)],
                   blind_s=round(b1["t"] - b0["t"], 1))
        for nm in names:
            f = make(nm)
            tick(f, T, idx[0])
            cov = bf.measurement_cov((b0["x"], b0["y"]))
            f.reset((b0["x"], b0["y"]), cov)
            for i in idx[1:]:
                tick(f, T, i)
            e = f.estimate()
            rec[nm] = dict(pred=[round(e[0], 3), round(e[1], 3)], err_cm=round(100 * math.hypot(e[0] - b1["x"], e[1] - b1["y"]), 1))
            if e[2] is not None:
                rec[nm]["sd_cm"] = round(100 * math.sqrt(max(np.linalg.eigvalsh(e[2]))), 1)
                rec[nm]["within_2sd"] = within2(e, (b1["x"], b1["y"]))
        res.append(rec)
    bf.SPEED_FWD, bf.SPEED_BACK, bf.SPEED_TURN = saved
    return res


def camera_gaps(T, names):
    out = {nm: {G: dict(moving=[], still=[], cover=[], rows=[], free=[]) for G in GAPS} for nm in names}
    e2 = [i for i in range(len(T["t"])) if T["src"][i] == "e2ecdiag"]
    t_all = T["t"][e2]
    for run in ("a1.jsonl", "a2.jsonl"):
        S = sightings(run)
        st = [s["t"] for s in S]
        i0 = e2[max(0, bisect.bisect_left(t_all, S[0]["t"]) - 50)]
        i1 = e2[min(len(e2) - 1, bisect.bisect_left(t_all, S[-1]["t"]) + 5)]
        jobs = {}   # start tick -> [(k, G, lo)]: the hold-out window opens at that tick
        for k in range(1, len(S)):
            tk = S[k]["t"]
            for G in GAPS:
                lo = tk - G - 1e-6 if G else tk - 1e-6
                prev = [s for s in st[:k] if s <= lo]
                if not prev or lo - prev[-1] > PREV_MAX_S:
                    continue
                i_start = e2[min(len(e2) - 1, bisect.bisect_right(t_all, lo))]
                jobs.setdefault(i_start, []).append((k, G, lo))
        for nm in names:
            # one full pass; at a job's start tick the state equals the full run's, so the hold-out resumes from a copy
            f = make(nm)
            j = 0
            for i in range(i0, i1 + 1):
                for k, G, lo in jobs.get(i, ()):
                    g, jj, tk = copy.deepcopy(f), j, S[k]["t"]
                    ii = i
                    while ii <= i1 and T["t"][ii] <= tk:
                        tick(g, T, ii)
                        while jj < len(S) and S[jj]["t"] + LAG_S <= T["t"][ii]:
                            if not (lo < S[jj]["t"] <= tk):
                                deliver(g, S[jj])
                            jj += 1
                        ii += 1
                    e = g.estimate()
                    if e is None:
                        continue
                    err = math.hypot(e[0] - S[k]["xy"][0], e[1] - S[k]["xy"][1])
                    moved = any(T["cmd"][x]["vx"] or T["cmd"][x]["vtheta"] for x in range(max(i0, i - 25), ii))
                    out[nm][G]["moving" if moved else "still"].append(err)
                    near = [s for s in S[:k + 1] if s["t"] >= (max([x for x in st[:k] if x <= lo], default=lo))]
                    contact = moved and any(s["xy"][0] < CONTACT_X and abs(s["xy"][1]) < CONTACT_Y for s in near)
                    if moved and not contact:
                        out[nm][G]["free"].append(err)
                    out[nm][G]["rows"].append((run[:2], k, round(float(tk), 2), bool(moved), round(100 * err, 2), contact))
                    c = within2(e, S[k]["xy"])
                    if c is not None:
                        out[nm][G]["cover"].append(c)
                tick(f, T, i)
                while j < len(S) and S[j]["t"] + LAG_S <= T["t"][i]:
                    deliver(f, S[j])
                    j += 1
    return out


def main():
    T = ticks()
    names = list(VARIANTS) + list(EXTRA) + ["approach"]
    tm = truth_moves(T, names)
    cg = camera_gaps(T, list(VARIANTS) + ["approach"])
    summ = {}
    for nm in names:
        errs = [r[nm]["err_cm"] / 100 for r in tm]
        summ[f"truth/{nm}"] = summary(errs)
        cov = [r[nm].get("within_2sd") for r in tm if r[nm].get("within_2sd") is not None]
        if cov:
            summ[f"truth/{nm}"]["within_2sd"] = f"{sum(cov)}/{len(cov)}"
    for nm in cg:
        for G in GAPS:
            d = cg[nm][G]
            key = "next" if G == 0 else f"gap{G}"
            for part in ("moving", "still", "free"):
                summ[f"{key}/{nm}/{part}"] = summary(d[part])
            if d["cover"]:
                summ[f"{key}/{nm}/within_2sd"] = round(sum(d["cover"]) / len(d["cover"]), 3)
    with open(os.path.join(HERE, "replay_fusion_samples.json"), "w") as f:   # per held-out sighting, for diagnosis
        json.dump({nm: {str(G): cg[nm][G]["rows"] for G in GAPS} for nm in cg}, f)
    with open(os.path.join(HERE, "replay_fusion.json"), "w") as f:
        json.dump(dict(summary=summ, truth_moves=tm), f, indent=1)
    for r in tm:
        print(r["k"], r["prim"], r["dur"], "s cmd", r["cmd"], "b0", r["b0"], "b1", r["b1"], "|",
              " ".join(f"{nm} {r[nm]['err_cm']}" + (f"(sd {r[nm]['sd_cm']})" if "sd_cm" in r[nm] else "") for nm in names))
    for k, v in summ.items():
        print(k, v)


if __name__ == "__main__":
    main()
