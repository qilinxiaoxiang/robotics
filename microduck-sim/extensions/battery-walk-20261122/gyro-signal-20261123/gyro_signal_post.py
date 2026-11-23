"""Post-process gyro_signal.json: split the gyro into a white part and a smooth (motion) part per axis.

Model: gyro = m + n, n white sd s, m smooth. Then d = diff(gyro) has var D = Vm + 2 s^2 and lag-1 autocorrelation
rho = (rho_m Vm - s^2) / D, so s^2 = D (rho_m - rho) / (1 + 2 rho_m), with rho_m the lag-1 autocorrelation of the
difference of noise-free motion, taken from the noise-free sims (walk61 fric 1.0 and cur-s1 A4none, both ends given).
Checked on the sims with known added noise (A2gyro: s = hypot(0.02, 0.35 x leg rms)). Writes gyro_signal_post.json.
"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
d = json.load(open(os.path.join(HERE, "gyro_signal.json")))
G, PF = d["groups"], d["per_file"]
RHO_M = {"walk61_clean": G["sim_bw-s1-ref-walk61_nonoise_fric1"]["acf_d"],
         "s1_A4none": G["sim_bw-s1-cur-s1_A4none"]["acf_d"]}


def white(diff_sd, rho, rho_m):
    D = diff_sd ** 2
    s2 = D * (rho_m - rho) / (1 + 2 * rho_m)
    return math.sqrt(max(0.0, s2))


out = {"groups": {}, "per_stretch": []}
for name, A in G.items():
    r = {"seconds": A["seconds"], "leg_rms": A["leg_rms"]}
    for k, rm in RHO_M.items():
        s = [white(A["diff_sd"][a], A["acf_d"][a][0], rm[a][0]) for a in range(3)]
        r[f"white_sd_{k}"] = s
        r[f"white_K_{k}"] = [x / A["leg_rms"] for x in s]
        r[f"white_var_share_{k}"] = [x ** 2 / A["sd"][a] ** 2 for a, x in enumerate(s)]
        r[f"motion_sd_{k}"] = [math.sqrt(max(0.0, A["sd"][a] ** 2 - x ** 2)) for a, x in enumerate(s)]
    out["groups"][name] = r
for p in PF:
    rm = RHO_M["walk61_clean"]
    s = [white(p["diff_sd"][a], p["acf_d"][a][0], rm[a][0]) for a in range(3)]
    out["per_stretch"].append(dict(group=p["group"], file=p["file"], dur=p["dur"], leg_rms=p["leg_rms"], f0=p["f0"],
                                   rms=p["rms"], diff_sd=p["diff_sd"], ratio=p["ratio"], locked_g=p["locked_g"],
                                   white_sd=s, white_K=[x / p["leg_rms"] for x in s]))
# does the white part scale with leg speed? (robot stretches, old pack walk61 all commands)
rob = [p for p in out["per_stretch"] if p["group"].startswith("robot_old650|walk61")]
if len(rob) > 4:
    L = np.array([p["leg_rms"] for p in rob])
    out["old650_white_sd_vs_leg_rms_corr"] = [float(np.corrcoef(L, [p["white_sd"][a] for p in rob])[0, 1]) for a in range(3)]
    out["old650_leg_rms_range"] = [float(L.min()), float(L.max())]
json.dump(out, open(os.path.join(HERE, "gyro_signal_post.json"), "w"), indent=1)
f = lambda v: "/".join(f"{x:.2f}" for x in v)
for n, r in out["groups"].items():
    print(f"{n:42s} {r['seconds']:6.1f}s leg {r['leg_rms']:.2f} white_sd {f(r['white_sd_walk61_clean'])} "
          f"({f(r['white_sd_s1_A4none'])}) K {f(r['white_K_walk61_clean'])} share {f(r['white_var_share_walk61_clean'])} "
          f"motion_sd {f(r['motion_sd_walk61_clean'])}")
for p in out["per_stretch"]:
    if p["group"].startswith("robot") and "vx0.25" in p["group"] and "walk61" in p["group"]:
        print(p["group"][:13], p["file"][15:], f"{p['dur']:.1f}s leg {p['leg_rms']:.2f} f0 {p['f0']:.2f} rms {f(p['rms'])} "
              f"diff {f(p['diff_sd'])} ratio {f(p['ratio'])} locked {f(p['locked_g'])} whiteK {f(p['white_K'])}")
print("old650 white sd vs leg rms corr", out.get("old650_white_sd_vs_leg_rms_corr"), out.get("old650_leg_rms_range"))
for n in ("sim_bw-s1-ref-walk61_A2gyro", "sim_bw-s1-cur-s1_A2gyro", "sim_bw-s1-cur-s1_A1gate", "sim_bw-s1-ref-walk61_A1gate"):
    L = G[n]["leg_rms"]
    print("known added noise", n, f"{math.hypot(0.02, 0.35 * L):.2f} (at pooled leg rms; per tick it varies)")
