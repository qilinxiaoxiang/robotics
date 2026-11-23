"""Colour-classed two-way multi-start rigid fits (scan-20261101/cfit_lib.fit, no scale) of trunk, backpack, head, feet
and thighs of the 2026-11-23 scan against the current model posed at the logged angles with the IMU trunk pitch.

    python fit_current.py <dir> <cfit_lib.py> <scan> <pose> <yaw_deg> <tx> <ty> [starts]

yaw/tx/ty: fit_scan.py's "global planar ICP" line (rotation about the floor normal only, so the fitted frame is the
floor frame). Every rotation printed is real minus model, about world axes (x forward, y left, z up); + pitch (about y)
= nose further down. Writes fit_current.json and posture numbers (trunk pitch against the floor = model trunk pitch +
fitted pitch; soles; feet-flat model pitch)."""
import json
import math
import sys

import numpy as np

S, LIB, scan, pose, yaw, tx, ty = sys.argv[1:8]
NST = int(sys.argv[8]) if len(sys.argv) > 8 else 30
_argv = sys.argv
sys.argv = [_argv[0], S]
exec(open(LIB).read())  # classes, fit, rz, KD, Rot (no edits to the shared tool)
sys.argv = _argv

D = np.load(f"{S}/{scan}_robot.npz")
Q = D["L"] @ rz(float(yaw)).T + np.array([float(tx), float(ty), 0.0])
cls = classes(D["C"])
M = np.load(f"{S}/model_{pose}.npz", allow_pickle=True)
mp, lab, names, gcl, sub = M["pts"], M["lab"], list(M["names"]), M["gcolor"], M["sub"]
info = json.load(open(f"{S}/model_info.json"))[pose]
bi = names.index
ALL = {"white": "w", "orange": "o", "yellow": "y"}
# part: (mask over model points, model colour -> scan class, reach m, reference point (world, model) for shifts)
tb = lab == bi("trunk_base")
PARTS = {
    "trunk_front": (tb & (sub == ""), {"white": "w", "orange": "o"}, 0.03),
    "trunk_all": (tb, {"white": "w", "orange": "o"}, 0.03),
    "backpack_o": (tb & (sub == "backpack"), {"orange": "o"}, 0.03),
    "backpack_geo": (tb & (sub == "backpack"), "geo", 0.02),
    "head": (lab == bi("jaw_soft"), {"white": "w", "yellow": "y"}, 0.03),
    "foot_l": (lab == bi("ankle_left"), {"yellow": "y", "orange": "o"}, 0.045),
    "foot_r": (lab == bi("ankle_right"), {"yellow": "y", "orange": "o"}, 0.045),
    "thigh_l": (lab == bi("upper_leg_left"), {"white": "w"}, 0.03),
    "thigh_r": (lab == bi("upper_leg_right"), {"white": "w"}, 0.03),
}
REF = {"backpack_o": info["backpack_com_world"], "backpack_geo": info["backpack_com_world"],
       "head": info["head_com_world"], "trunk_front": info["backpack_com_world"], "trunk_all": info["backpack_com_world"]}
rng = np.random.default_rng(11)
out = {}
for part, (mask, want, reach) in PARTS.items():
    if want == "geo":
        Pm = {"a": mp[mask][::2]}
        sc = np.full(len(Q), "a")
    else:
        Pm = {want[k]: mp[mask & (gcl == k)][::2] for k in want if (mask & (gcl == k)).sum() > 200}
        sc = cls
    c = np.vstack(list(Pm.values())).mean(0)
    src = {}
    for k in Pm:
        dd, _ = KD(Pm[k]).query(Q, distance_upper_bound=reach)
        src[k] = Q[np.isfinite(dd) & (sc == k) & (Q[:, 2] > 0.001)]
    near_all = KD(mp[mask][::2]).query(Q, distance_upper_bound=reach)[0]
    ccount = {k: int(((np.isfinite(near_all)) & (cls == k)).sum()) for k in "wyox"}
    if min(len(v) for v in src.values()) < 60:
        print(part, "too few scan points", {k: len(v) for k, v in src.items()}, ccount)
        continue
    res = []
    for s in range(NST):
        R0 = Rot.from_rotvec(rng.normal(0, np.radians(5), 3) if s else np.zeros(3)).as_matrix()
        f = fit(src, Pm, R0, c - R0 @ c + (rng.uniform(-0.012, 0.012, 3) if s else np.zeros(3)))
        if f:
            res.append(f)
    res.sort(key=lambda f: f[2])
    b = res[0]
    near = [f for f in res if f[2] < b[2] * 1.08]
    ref = np.array(REF.get(part, c))
    rv = np.array([Rot.from_matrix(f[0]).as_rotvec(degrees=True) for f in near])
    sh = np.array([(f[0] @ ref + f[1] - ref) * 1000 for f in near])
    out[part] = dict(cost_mm=b[2], coverage=b[3], near=len(near), starts=len(res), rot_deg=rv[0].tolist(), rot_sd=rv.std(0).tolist(),
                     ref_model=ref.tolist(), ref_shift_mm=sh[0].tolist(), ref_shift_sd=sh.std(0).tolist(),
                     R=b[0].tolist(), t=b[1].tolist(), n_scan={k: len(v) for k, v in src.items()}, scan_classes_near=ccount)
    print(f"{part:12s} n {out[part]['n_scan']} cost {b[2]:.2f} mm cov {b[3]:.2f} {len(near)}/{len(res)} agree | rot x/y/z "
          f"{np.round(rv[0], 2)} +-{np.round(rv.std(0), 2)} | ref shift mm {np.round(sh[0], 1)} +-{np.round(sh.std(0), 1)} | near classes {ccount}")


def apply(part, p):
    f = out[part]
    return np.array(f["R"]) @ np.asarray(p) + np.array(f["t"])


def rel(a, b, p):
    """where part a's fit puts model point p, in the frame of part b's fit (b's model frame): (b^-1 a)(p) - p."""
    fa, fb = out[a], out[b]
    x = apply(a, p)
    return np.array(fb["R"]).T @ (x - np.array(fb["t"])) - np.asarray(p)


Rt = np.array(info["trunk_R"])
summ = {"model_trunk_pitch_deg": info["trunk_pitch_deg"]}
for tp in ("trunk_front", "trunk_all"):
    if tp in out:
        Rr = np.array(out[tp]["R"]) @ Rt
        summ[f"scan_trunk_pitch_{tp}"] = math.degrees(math.atan2(-Rr[2, 0], Rr[0, 0]))
        summ[f"scan_trunk_roll_{tp}"] = math.degrees(math.atan2(Rr[2, 1], Rr[2, 2]))
for p in ("backpack_o", "backpack_geo", "head"):
    for tp in ("trunk_front", "trunk_all"):
        if p in out and tp in out:
            dw = rel(p, tp, REF[p]) * 1000  # world-axis vector in model frame at the model pose
            summ[f"{p}_vs_{tp}_mm_trunkframe"] = (Rt.T @ dw).tolist()
            summ[f"{p}_vs_{tp}_mm_world"] = dw.tolist()
# ankle axis from the foot fits; head and backpack against it, scan and model (world x, z)
anc = np.array(info["ankle_axis_mid_world"])
if "foot_l" in out and "foot_r" in out:
    a_real = 0.5 * (apply("foot_l", info["ankle_left_world"]) + apply("foot_r", info["ankle_right_world"]))
    summ["ankle_mid_shift_mm"] = ((a_real - anc) * 1000).tolist()
    for p in ("head", "backpack_o", "backpack_geo"):
        if p in out:
            pr_ = apply(p, REF[p])
            summ[f"{p}_minus_ankle_scan_mm"] = ((pr_ - a_real) * 1000).tolist()
            summ[f"{p}_minus_ankle_model_mm"] = ((np.array(REF[p]) - anc) * 1000).tolist()
print(json.dumps(summ, indent=1))
json.dump({"parts": out, "summary": summ}, open(f"{S}/fit_current.json", "w"), indent=1)
