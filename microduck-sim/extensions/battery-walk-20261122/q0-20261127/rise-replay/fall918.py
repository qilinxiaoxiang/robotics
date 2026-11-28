"""Cross-check (b) of the friction fit: the two 918 g robot bends that fell backward (2026-11-24 00:26:32 and 00:26:47,
robot-logs-20261123/s2-night/owner_slice_1124.jsonl, bend-feasibility-20261124/bend_fall_joints.txt) replayed open loop
on the current 918 g model (cmu/model/current.json) through action_replay's Replayer, Q0 conditions, feet-flat start,
at one or more BAM friction scales. Windows: (s) from the skill-start row to the last groundpick row, (p) from the row
of the robot's highest trunk pitch in the bend (the last frame before it tipped back) to the same end.
  python3 fall918.py cut                     (MacBook: json slice -> windows/raw918_<name>.json.gz)
  python3 fall918.py sim --fric 1.25 1.6     (Mac mini: -> results918/<name>_<win>_f<scale>.json, fall918.txt)
"""
import argparse
import gzip
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import rise_replay as RR  # noqa: E402

LOG = os.path.join(RR.W, "robot-logs-20261123", "s2-night", "owner_slice_1124.jsonl")
FALLS = {"fall1_002632": 1795497992.4606695, "fall2_002647": 1795498007.4289293}  # groundpick command ticks


def cut(a):
    keep = {k: [] for k in FALLS}
    with open(LOG, "rb") as f:
        for raw in f:
            try:
                r = json.loads(raw)
            except ValueError:
                continue
            t = r.get("t")
            if t is None:
                continue
            for k, t0 in FALLS.items():
                if t0 - 0.3 <= t <= t0 + 1.5:
                    keep[k].append({x: r.get(x) for x in RR.KEEP} | {"rel": t - t0})
    os.makedirs(os.path.join(HERE, "windows"), exist_ok=True)
    for k, rows in keep.items():
        with gzip.open(os.path.join(HERE, "windows", f"raw918_{k}.json.gz"), "wt") as f:
            json.dump(dict(name=k, log=LOG, rows=rows), f)
        print(k, len(rows), "rows", sum(r["mode"] == "groundpick" for r in rows), "groundpick", flush=True)


def windows(raw, AR):
    names, to_model, *_ = AR.tick_to_model()
    rows = [r for r in raw["rows"] if r.get("pos_tick") and r.get("quat")]
    gp = [k for k, r in enumerate(rows) if r["mode"] == "groundpick"]
    ok = [k for k in gp if rows[k].get("fresh") and rows[k].get("imu_valid") and rows[k].get("goal_tick")]
    MF, IM = AR.tick_to_model()[5], AR.tick_to_model()[4]
    S = AR.q_pr(*RR.STARTS["cell"])  # only to find the robot's pitch peak; the replay start uses the flat-sole offset

    def pitch(r):
        return AR.pitch_roll(AR.grav_body(AR.qmul(AR.qmul(AR.qmul(r["quat"], MF), IM), AR.qconj(S))))[0]
    kp = max(ok, key=lambda k: pitch(rows[k]))
    out = {}
    for tag, i0 in (("s", ok[0]), ("p", kp)):
        sub = rows[i0:gp[-1] + 1]
        prev = next((r for r in reversed(rows[:i0]) if r.get("goal_tick")), rows[i0])
        prev = AR.row_rec(prev, names, to_model, None)
        R = []
        for r in sub:
            x = AR.row_rec(r, names, to_model, R[-1]["g"] if R else prev["g"])
            x.update(rel=r["rel"], mode=r["mode"])
            R.append(x)
        out[tag] = dict(id=f"{raw['name']}_{tag}", group="w918", kind="bend", log=os.path.basename(LOG),
                        t0=float(rows[i0]["t"]), split="all", goal_prev=prev["g"], kp_prev=prev["kp"], rows=R,
                        rel0=rows[i0]["rel"], t_rise=1e9, t_end_gp=rows[gp[-1]]["rel"])
    return out


def sim(a):
    sys.path.insert(0, RR.AR_DIR)
    import action_replay as AR
    import mujoco as mj
    from scipy.optimize import least_squares
    rp = AR.Replayer("current")
    rp.m.opt.cone = mj.mjtCone.mjCONE_ELLIPTIC
    rp.m.opt.impratio = 10.0
    os.makedirs(os.path.join(HERE, "results918"), exist_ok=True)
    lines = [f"918 g robot bends that fell backward, replayed open loop on the current model "
             f"({rp.model_info.get('variant')}, {1000 * float(rp.m.body_subtreemass[0]):.1f} g), Q0 conditions, flat-sole "
             f"start; pitch + = nose down; s = from skill start, p = from the robot's peak-pitch frame"]
    for k in FALLS:
        with gzip.open(os.path.join(HERE, "windows", f"raw918_{k}.json.gz"), "rt") as f:
            raw = json.load(f)
        for tag, w in windows(raw, AR).items():
            for r in w["rows"]:
                r["v"] = RR.VOLT_Q0
            r0 = w["rows"][0]
            sb = AR.qmul(AR.qmul(r0["quat"], rp.wb.MOUNT_FIX), rp.wb.IMU_MOUNT_QUAT)
            q14 = np.zeros(14)
            q14[rp.idx] = r0["q"]
            Rt = rp.B.feet_flat_rot(rp.m, rp.d, rp.names, dict(zip(rp.names, q14)))
            qt = np.zeros(4)
            mj.mju_mat2Quat(qt, Rt.ravel())
            gs, gt = AR.grav_body(sb), AR.grav_body(qt)
            ff = least_squares(lambda x: AR.qrot(AR.qconj(AR.q_pr(*x)), gt) - gs, [0.0, 0.0]).x
            for fr in a.fric:
                P = dict(RR.COND_Q0, fric=fr, imu_pitch=float(ff[0]), imu_roll=float(ff[1]))
                o, fell, trace = RR.run_one(rp, AR, w, P, {})
                res, tr = RR.analyse(w, o, fell, trace, P, AR)
                tt, ps, pr_ = np.array(tr["tt"]), np.array(tr["p_s"]), np.array(tr["p_r"])
                k60 = np.nonzero(pr_ < -45)[0]
                t_rob = float(tt[k60[0]]) if len(k60) else None
                ks = np.nonzero(ps < -45)[0]
                t_sim = float(tt[ks[0]]) if len(ks) else None
                ke = len(tt) - 1
                res.update(fric=fr, robot_back45_t=t_rob, sim_back45_t=t_sim)
                json.dump(dict(res=res, trace=tr), open(os.path.join(HERE, "results918", f"{w['id']}_f{fr}.json"), "w"))
                lines.append(f"{w['id']:16s} fric {fr:4.2f}: robot pitch {pr_[0]:+.1f} -> min {np.nanmin(pr_):+.1f} "
                             f"(past -45 at {t_rob}); sim {ps[0]:+.1f} -> min {np.min(ps):+.1f} (past -45 at {t_sim}), at the "
                             f"window end ({tt[ke]:.2f} s) robot {pr_[ke]:+.1f} sim {ps[ke]:+.1f}; first divergence "
                             f"{res['first_channel']} at {res['first_t']}")
                print(lines[-1], flush=True)
    open(os.path.join(HERE, "fall918.txt"), "w").write("\n".join(lines) + "\n")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=("cut", "sim"))
    ap.add_argument("--fric", type=float, nargs="+", default=[1.25])
    a = ap.parse_args()
    dict(cut=cut, sim=sim)[a.cmd](a)


if __name__ == "__main__":
    main()
