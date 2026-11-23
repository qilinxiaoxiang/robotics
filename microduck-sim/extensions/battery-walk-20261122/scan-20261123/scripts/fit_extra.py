"""Cross-checks for fit_current.py: geometry-only (all colours) two-way fits of the whole trunk, the trunk without the
backpack, and the backpack, with wide random starts (+-10 deg, +-20 mm) to test sliding.
    python fit_extra.py <dir> <cfit_lib.py> <scan> <pose> <yaw_deg> <tx> <ty> [starts]"""
import json
import math
import sys

import numpy as np

S, LIB, scan, pose, yaw, tx, ty = sys.argv[1:8]
NST = int(sys.argv[8]) if len(sys.argv) > 8 else 20
_argv = sys.argv
sys.argv = [_argv[0], S]
exec(open(LIB).read())
sys.argv = _argv
D = np.load(f"{S}/{scan}_robot.npz")
Q = D["L"] @ rz(float(yaw)).T + np.array([float(tx), float(ty), 0.0])
Q = Q[Q[:, 2] > 0.001]
M = np.load(f"{S}/model_{pose}.npz", allow_pickle=True)
mp, lab, names, sub = M["pts"], M["lab"], list(M["names"]), M["sub"]
info = json.load(open(f"{S}/model_info.json"))[pose]
Rt = np.array(info["trunk_R"])
tb = lab == names.index("trunk_base")
ref_b, ref_h = np.array(info["backpack_com_world"]), np.array(info["head_com_world"])
anc = np.array(info["ankle_axis_mid_world"])
rng = np.random.default_rng(5)
out = {}
for part, mask, reach in (("trunk_geo", tb, 0.02), ("trunk_front_geo", tb & (sub == ""), 0.02), ("backpack_geo_wide", tb & (sub == "backpack"), 0.02)):
    Pm = {"a": mp[mask][::2]}
    c = Pm["a"].mean(0)
    dd, _ = KD(Pm["a"]).query(Q, distance_upper_bound=reach + 0.01)
    src = {"a": Q[np.isfinite(dd)]}
    res = []
    for s in range(NST):
        R0 = Rot.from_rotvec(rng.normal(0, np.radians(10), 3) if s else np.zeros(3)).as_matrix()
        f = fit(src, Pm, R0, c - R0 @ c + (rng.uniform(-0.02, 0.02, 3) if s else np.zeros(3)))
        if f:
            res.append(f)
    res.sort(key=lambda f: f[2])
    near = [f for f in res if f[2] < res[0][2] * 1.08]
    rv = np.array([Rot.from_matrix(f[0]).as_rotvec(degrees=True) for f in near])
    pit = [math.degrees(math.atan2(-(f[0] @ Rt)[2, 0], (f[0] @ Rt)[0, 0])) for f in near]
    shb = np.array([(f[0] @ ref_b + f[1] - ref_b) * 1000 for f in near])
    out[part] = dict(cost_mm=res[0][2], cov=res[0][3], near=len(near), starts=len(res), rot_deg=rv[0].tolist(), rot_sd=rv.std(0).tolist(),
                     trunk_pitch_deg=pit[0], trunk_pitch_sd=float(np.std(pit)), backpack_shift_mm=shb[0].tolist(), backpack_shift_sd=shb.std(0).tolist(),
                     n=len(src["a"]))
    print(part, json.dumps({k: (np.round(v, 2).tolist() if isinstance(v, (list, float)) else v) for k, v in out[part].items()}))
json.dump(out, open(f"{S}/fit_extra.json", "w"), indent=1)
