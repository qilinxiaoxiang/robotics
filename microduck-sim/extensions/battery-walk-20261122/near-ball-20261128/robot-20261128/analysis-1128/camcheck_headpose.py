"""Head-pose dependence of the camera's ball position on the 2026-11-28 pick trials (no pictures needed).

For every trial where the same still ball was sighted from two or more head poses before the bite (feet unchanged),
re-project each sighting's box centre (u, v) onto the plane z = 6 mm (the 12 mm ball's centre) with the joints of the
brain row at the capture time, put every sighting in one frame with the IMU heading, and measure how far the
pose-group medians lie apart. Then fit single candidate corrections that would make them agree:
  head_yaw_off   rad added to the head_yaw reading
  head_yaw_gain  the head really turns gain x its head_yaw reading
  mount_yaw / mount_pitch / mount_roll   deg added to u20cam_mount.json's residual offsets
  focal_scale    fx and fy times this (a lens term that grows towards the picture's edge)
Each candidate is fitted on all trials, and leave-one-trial-out for held-out residuals.

usage: python camcheck_headpose.py   (prints; writes camcheck_headpose.json beside this file)"""
import copy
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import camcheck_size as cs  # noqa: E402  (brain_rows, nearest, NAMES, jl, PICK_FILES)

import duck_kin as dk  # noqa: E402

R_BALL = 0.006
LEGS = [i for i, n in enumerate(cs.NAMES) if "hip" in n or "knee" in n or "ankle" in n]
HEADS = [cs.NAMES.index(n) for n in ("neck_pitch", "head_pitch", "head_yaw")]
STILL = 0.01        # rad: head joints within this over +-0.15 s
GROUP = 0.05        # rad: sightings whose head (neck, pitch, yaw) differ by more than this are different poses
LAG = (0.0, 0.10)   # frame stamp to state time: 0 (as the tools ran) and +0.10 (CURRENT-STATE camera_delay fact)


def heading_rows(rows):
    return [(r["t"], r["yaw"]) for r in rows if "yaw" in r and "t" in r and "meas" not in r]


def at(series, t):
    ts = np.array([s[0] for s in series])
    return series[int(np.argmin(abs(ts - t)))][1]


def collect(lag):
    trials = {}
    for rec in json.load(open(os.path.join(HERE, "camcheck_size.json"))):
        stamp = rec["stamp"]
        br = cs.brain_rows(stamp)
        name = ("pickrun_" if stamp.startswith("1128-") else "pick_map_1128_") + stamp + ".jsonl"
        rows = cs.jl(os.path.join(cs.PICK_FILES, name))
        hd = heading_rows(rows)
        bt = np.array([b["t"] for b in br])
        out = []
        for s in rec["sightings"]:
            if not s["before_bite"]:
                continue
            t = s["t"] + lag
            b, dt = cs.nearest(br, t)
            if abs(dt) > 0.03:
                continue
            win = [br[i] for i in np.nonzero(abs(bt - t) < 0.15)[0]]
            hq = np.array([[w["q"][i] for i in HEADS] for w in win])
            if len(win) < 3 or np.ptp(hq, 0).max() > STILL:
                continue
            out.append(dict(t=t, u=s["u"], v=s["v"], w=s["w"], q=list(b["q"]), gb=list(b["gb"]),
                            legs=[b["q"][i] for i in LEGS], head=[b["q"][i] for i in HEADS],
                            yaw=at(hd, s["t"]) if hd else 0.0, x_rec=s["x"], y_rec=s["y"]))
        if not out:
            continue
        # pose groups
        groups = []
        for s in out:
            for g in groups:
                if max(abs(a - c) for a, c in zip(g[0]["head"], s["head"])) < GROUP:
                    g.append(s)
                    break
            else:
                groups.append([s])
        if len(groups) < 2:
            continue
        groups = [g[:: max(1, len(g) // 6)][:6] for g in groups]   # at most 6 sightings per pose (speed)
        legs = np.array([s["legs"] for s in out])
        trials[stamp] = dict(groups=groups, leg_span=float(np.ptp(legs, 0).max()),
                             yaw_span=float(np.ptp([s["yaw"] for s in out])))
    return trials


BASE = dk.DuckKin()
P0, Y0, R0 = BASE.offsets


def kin_for(p):
    k = copy.copy(BASE)
    k._key = None
    k.set_mount_offsets(P0 + p.get("mount_pitch", 0.0), Y0 + p.get("mount_yaw", 0.0), R0 + p.get("mount_roll", 0.0),
                        BASE.shift)
    if "focal_scale" in p:
        K0 = BASE.K
        k.K = dk.Intrinsics(K0.fx * p["focal_scale"], K0.fy * p["focal_scale"], K0.cx, K0.cy, K0.width, K0.height,
                            K0.model, K0.dist)
    return k


def point(k, s, p):
    q = dict(zip(cs.NAMES, s["q"]))
    gb = np.array(s["gb"], float)
    if "head_yaw_off" in p or "head_yaw_gain" in p:
        q["head_yaw"] = q["head_yaw"] * p.get("head_yaw_gain", 1.0) + p.get("head_yaw_off", 0.0)
        xy = k.pixel_to_ground(s["u"], s["v"], q, gb, 640, 360, z=R_BALL)
    else:   # the head's body pose does not change: reuse it (camera_pose = camera_from_body + bow_dz)
        if "_body" not in s:
            s["_body"] = BASE.camera_body_pose(q, gb), BASE.bow_dz(q)
        (Rb, pb), dz = s["_body"]
        pos, R = k.camera_from_body(Rb, pb)
        xy = k.pixel_to_ground_pose(s["u"], s["v"], pos + np.array([0.0, 0.0, dz]), R, 640, 360, z=R_BALL)
    if xy is None:
        return None
    # into the frame of the trial's first sighting (heading change about the trunk origin)
    return xy, s["yaw"]


def trial_gap(k, tr, p):
    """(dx, dy) m: the far-yaw group's median minus the near-zero-yaw group's median, in the latter's frame."""
    meds = []
    yaw_ref = tr["groups"][0][0]["yaw"]
    for g in tr["groups"]:
        pts = []
        for s in g:
            r = point(k, s, p)
            if r is None:
                continue
            (x, y), yw = r
            c, sn = math.cos(yw - yaw_ref), math.sin(yw - yaw_ref)
            pts.append((c * x - sn * y, sn * x + c * y))
        if pts:
            meds.append((abs(np.median([s["head"][2] for s in g])), np.median(np.array(pts), 0), len(pts),
                         float(np.median([s["u"] for s in g]))))
    meds.sort(key=lambda m: m[0])
    if len(meds) < 2:
        return None
    return meds[-1][1] - meds[0][1], meds


CANDS = {"head_yaw_off": (-0.3, 0.3), "head_yaw_gain": (0.6, 1.4), "mount_yaw": (-8, 8), "mount_pitch": (-8, 8),
         "mount_roll": (-8, 8), "focal_scale": (0.85, 1.15)}


def cost(name, val, trs):
    p = {name: val}
    k = kin_for(p)
    e = []
    for tr in trs:
        g = trial_gap(k, tr, p)
        if g is not None:
            e.append(float(np.hypot(*g[0])))
    return float(np.sqrt(np.mean(np.square(e)))) if e else 1e9


def fit(name, trs):
    lo, hi = CANDS[name]
    for _ in range(3):
        xs = np.linspace(lo, hi, 25)
        cs_ = [cost(name, x, trs) for x in xs]
        i = int(np.argmin(cs_))
        step = (hi - lo) / 24
        lo, hi = xs[i] - 2 * step, xs[i] + 2 * step
    return float(xs[i]), float(cs_[i])


def main():
    report = {}
    for lag in LAG:
        trials = collect(lag)
        keep = {s: t for s, t in trials.items() if t["leg_span"] < 0.03}
        print(f"\n== state lag {lag:.2f} s: {len(trials)} multi-pose trials, {len(keep)} with feet unchanged "
              f"(leg span < 0.03 rad)")
        base = {}
        for s, tr in trials.items():
            g = trial_gap(BASE, tr, {})
            d, meds = g
            base[s] = d
            desc = " vs ".join(f"yaw {m[0]:.2f} u {m[3]:.0f} n{m[2]}" for m in meds)
            print(f"{s:>12} legs {tr['leg_span']:.3f} heading {math.degrees(tr['yaw_span']):.1f} deg | {desc} | "
                  f"gap dx {d[0]*100:+.2f} dy {d[1]*100:+.2f} cm")
        names = sorted(keep)
        trs = [keep[s] for s in names]
        res = {"trials": names, "baseline_cm": {s: [round(float(v) * 100, 2) for v in base[s]] for s in names}}
        print(f"baseline rms gap {cost('mount_yaw', 0.0, trs)*100:.2f} cm")
        res["baseline_rms_cm"] = round(cost("mount_yaw", 0.0, trs) * 100, 2)
        report[f"lag_{lag:.2f}"] = res
        if lag != LAG[0]:
            continue   # head-still sightings: the fits do not depend on the lag; baseline only
        for c in CANDS:
            v, e = fit(c, trs)
            k = kin_for({c: v})
            per = {s: [round(float(x) * 100, 2) for x in trial_gap(k, keep[s], {c: v})[0]] for s in names}
            loo = {}
            for i, s in enumerate(names):
                vi, _ = fit(c, trs[:i] + trs[i + 1:])
                ki = kin_for({c: vi})
                loo[s] = dict(value=round(vi, 4), gap_cm=[round(float(x) * 100, 2)
                                                          for x in trial_gap(ki, keep[s], {c: vi})[0]])
            vals = [l["value"] for l in loo.values()]
            ho = float(np.sqrt(np.mean([np.hypot(*l["gap_cm"]) ** 2 for l in loo.values()])))
            # left-only and right-only fits (left: y > 0)
            side = {}
            for nm, sel in (("left", [s for s in names if keep[s]["groups"][0][0]["y_rec"] > 0]),
                            ("right", [s for s in names if keep[s]["groups"][0][0]["y_rec"] < 0])):
                if sel:
                    side[nm] = round(fit(c, [keep[s] for s in sel])[0], 4)
            res[c] = dict(value=round(v, 4), rms_cm=round(e * 100, 2), per_trial_cm=per, loo=loo,
                          loo_spread=round(float(np.ptp(vals)), 4), heldout_rms_cm=round(ho, 2), side_fit=side)
            print(f"  {c:>13} = {v:+.4f}  rms {e*100:.2f} cm  held-out rms {ho:.2f} cm  LOO values "
                  f"{min(vals):+.4f}..{max(vals):+.4f}  left/right fit {side}")
            print("       per trial (fit on all):", {s: per[s] for s in names})
            print("       per trial (held out): ", {s: loo[s]["gap_cm"] for s in names})
    json.dump(report, open(os.path.join(HERE, "camcheck_headpose.json"), "w"), indent=1)


if __name__ == "__main__":
    main()
