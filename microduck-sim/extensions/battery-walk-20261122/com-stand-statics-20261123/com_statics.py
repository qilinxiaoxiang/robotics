"""Fore-aft centre of mass, robot against the 918 g model, from static joint torques in quiet stands. Read-only.

Robot torque per joint (model joint direction): BAM XL330 voltage model at rest,
  tau = kt * duty * vin / R,  duty = kp * (goal_tick - pos_tick) / (256 * 885)
(bam/dynamixel/actuator.py XL330Actuator: error_gain = (4096/2pi)/(256*885); bam/params/xl330/m6.json kt 0.36601,
R 2.81139; walk_wired.py: the XL330 turns P/256 PWM per tick of error). Leg joint signs are +1 (pi/joint_signs.py), so a
positive tick error is a positive model-joint torque. Present Current (cur_ma) is reported alongside, not converted.

Model statics (no time stepping): measured joint angles (plus the hidden zero shifts the policy does not see), trunk
orientation either from the IMU (trimmed gravity gb = gravity in the imu site frame) or chosen so both soles are flat.
For a set of two joints (both ankles, both knees, both hip pitches) cutting the robot into the part above (mass M,
COM x_c) and below: moment balance of the part above about the world lateral axis gives
  sum_j tau_j (a_j . y) = M g (x_c - xbar_j)     (a_j = joint axis in world, xbar = mean joint x; equal vertical
  split assumed; the exact split matters only by (x_L - x_R)(w - 1/2), printed).
delta x (robot minus model COM of the part above, world forward +x) = (S_robot - S_model) / (M g).
Usage: python com_statics.py  (paths below, on the Mac mini mirror)."""
import json, math, os, sys
import numpy as np
import mujoco

H = os.path.dirname(os.path.abspath(__file__))
E = os.path.dirname(H)
KT, R = 0.36601349688984386, 2.8113923539223227
G = 9.81
TICK = 2 * math.pi / 4096
IDS_NAMES = ["right_ankle", "right_knee", "right_hip_pitch", "right_hip_roll", "right_hip_yaw",
             "left_ankle", "left_knee", "left_hip_pitch", "left_hip_roll", "left_hip_yaw",
             "head_pitch", "neck_pitch", "head_yaw", "head_roll"]
HEAD_SHIFT = {"head_roll": -3.5, "head_yaw": -5.0}
HIP_SHIFT = {"left_hip_roll": 5.5, "right_hip_roll": -3.5}
LOGS = {  # name: (path, hip shift on)
    "s1": (os.path.join(E, "robot-logs-20261123/duck_wired_log_ckbw-s1-cur-s1.jsonl"), True),
    "s2": (os.path.join(E, "robot-logs-20261123/seed2/duck_wired_log_ckbw-s1-cur-s2.jsonl"), True),
    "a165336": (os.path.join(H, "logs/duck_wired_log_app1123-165336.jsonl"), True),
    "nohip": (os.path.join(H, "logs/duck_wired_log_app1123-nohip-165437.jsonl"), False),
}
for extra in sys.argv[1:]:  # name=path for further logs (hip shift on)
    k, p = extra.split("=", 1)
    LOGS[k] = (p, True)


def rows(p):
    for l in open(p):
        if l.startswith("{"):
            try:
                yield json.loads(l)
            except ValueError:
                pass


def pitch(gb):
    return math.degrees(math.atan2(gb[0], -gb[2]))


def tilt(gb):
    return math.degrees(math.acos(max(-1.0, min(1.0, -gb[2] / max(1e-9, math.sqrt(sum(x * x for x in gb)))))))


def zero_kind(cmd):
    if not isinstance(cmd, dict):
        return None
    if cmd.get("mode") == "walk":
        return "walk0" if all(abs(float(cmd.get(k, 0) or 0)) < 1e-6 for k in ("vx", "vy", "vtheta")) else "walkcmd"
    return cmd.get("mode")


def segments(path):
    """(a) open-loop: mode stand, kp 400, goal constant, upright (tilt < 15), legs still; runs >= 4 s, the first 2 s
    after any goal change dropped. (b) closed-loop: walk mode, zero command, kp uniform 200, first 1.5 s after the
    zero command dropped, upright; runs >= 3 s."""
    out, cur, key_prev, t_key, t_goal, goal_prev = [], None, None, None, None, None
    for r in rows(path):
        if not (r.get("gb") and r.get("pos_tick") and r.get("goal_tick") and r.get("torque")):
            key_prev = None; cur = None; continue
        mode, kp, zk = r.get("mode"), r.get("kp"), zero_kind(r.get("cmd"))
        key = (mode, json.dumps(kp, sort_keys=True), zk)
        g = tuple(r["goal_tick"].get(str(i + 1)) for i in range(10))
        if key != key_prev:
            t_key = r["t"]; key_prev = key; cur = None
        if g != goal_prev:
            t_goal = r["t"]; goal_prev = g
        ok_up = tilt(r["gb"]) < 15
        if mode == "stand" and kp == 400:
            ok = ok_up and r["t"] - t_goal >= 2.0 and max(abs(x) for x in r["dq"][:10]) < 0.3
            kind = "open"
        elif mode == "walk" and zk == "walk0" and kp == 200:
            ok = ok_up and r["t"] - t_key >= 1.5
            kind = "closed"
        else:
            ok = False; kind = None
        if ok:
            if cur is None or cur["kind"] != kind or r["t"] - cur["rows"][-1]["t"] > 0.1:
                cur = dict(kind=kind, rows=[]); out.append(cur)
            cur["rows"].append(r)
        else:
            cur = None
    return [s for s in out if s["rows"][-1]["t"] - s["rows"][0]["t"] >= (4.0 if s["kind"] == "open" else 3.0)]


def feats(seg, hip_shift):
    Rw = seg["rows"]
    gb = np.array([r["gb"] for r in Rw], float); gbm = gb.mean(0); gbm /= np.linalg.norm(gbm)
    P = np.array([pitch(g) for g in gb])
    acc = np.array([r["acc"] for r in Rw if r.get("acc")], float)
    raw_p = np.degrees(np.arctan2(-acc[:, 1], acc[:, 0])).mean() if len(acc) else float("nan")
    q = np.array([r["q"][:14] for r in Rw], float).mean(0)
    err = np.array([[r["goal_tick"][str(i + 1)] - r["pos_tick"][i] for i in range(10)] for r in Rw], float)
    cur = np.array([r["cur_ma"][:10] for r in Rw if r.get("cur_ma")], float)
    vin = [r["servo_v"][1] for r in Rw if r.get("servo_v") and r["servo_v"][1]]
    vin = float(np.mean(vin)) if vin else 7.6
    kp = float(Rw[0]["kp"])
    k = KT * vin * kp / (256 * 885 * R)  # Nm per tick of error
    tau = err * k
    # 1 s blocks for the spread of the mean
    t = np.array([r["t"] for r in Rw]); blk = ((t - t[0]) // 1.0).astype(int)
    tau_blocks = np.array([tau[blk == b].mean(0) for b in np.unique(blk) if (blk == b).sum() > 20])
    hold = [r.get("hold") or {} for r in Rw]
    qd = {n: q[i] for i, n in enumerate(IDS_NAMES)}
    for n, dg in HEAD_SHIFT.items():
        qd[n] += math.radians(dg)
    if hip_shift:
        for n, dg in HIP_SHIFT.items():
            qd[n] += math.radians(dg)
    legspd = float(np.sqrt((np.array([r["dq"][:10] for r in Rw], float) ** 2).mean()))
    return dict(t0=Rw[0]["t"], dur=t[-1] - t[0] + 0.02, n=len(Rw), gb=gbm, pitch=P.mean(), pitch_sd=P.std(),
                raw_pitch=raw_p, trim=raw_p - P.mean(), q=qd, tau=tau.mean(0), tau_sd=tau.std(0),
                tau_blk_sd=tau_blocks.std(0) if len(tau_blocks) > 1 else np.full(10, np.nan), nblk=len(tau_blocks),
                err=err.mean(0), cur=cur.mean(0) if len(cur) else np.full(10, np.nan), vin=vin, kp=kp, k=k,
                legspd=legspd, hold_s=float(np.mean([h.get("s", 1.0) for h in hold])),
                hold_e=float(np.mean([h.get("e", 0.0) for h in hold])),
                hold_hload=float(np.mean([h.get("h_load", 0.0) for h in hold])))


class Model:
    def __init__(self):
        self.m = mujoco.MjModel.from_xml_path(os.path.join(H, "scene_current.xml"))
        self.d = mujoco.MjData(self.m)
        m = self.m
        self.jid = {m.joint(j).name: j for j in range(m.njnt)}
        self.bid = {m.body(b).name: b for b in range(1, m.nbody)}
        self.sets = {  # joint pair, bodies BELOW the cut
            "ankle": (("left_ankle", "right_ankle"), {"ankle_left", "ankle_right"}),
            "knee": (("left_knee", "right_knee"), {"ankle_left", "ankle_right", "leg", "leg_2"}),
            "hip_pitch": (("left_hip_pitch", "right_hip_pitch"),
                          {"ankle_left", "ankle_right", "leg", "leg_2", "upper_leg_left", "upper_leg_right"}),
        }
        self.foot_sites = [m.site("left_foot").id, m.site("right_foot").id]

    def set_pose(self, qd, quat):
        m, d = self.m, self.d
        d.qpos[:] = 0; d.qpos[3:7] = quat
        for n, v in qd.items():
            d.qpos[m.jnt_qposadr[self.jid[n]]] = v
        mujoco.mj_kinematics(m, d); mujoco.mj_comPos(m, d)

    def quat_from_gb(self, gb):
        """trunk orientation whose imu-site frame sees gravity gb (yaw 0). imu site is aligned with trunk_base."""
        gb = np.asarray(gb, float) / np.linalg.norm(gb)
        p = math.asin(gb[0]); r = math.atan2(-gb[1], -gb[2])  # gb = (sin p, -sin r cos p, -cos r cos p)
        # body = Ry(p) * Rx(r) about world axes in trunk: R = Ry(p) Rx(r)
        qy = np.array([math.cos(p / 2), 0, math.sin(p / 2), 0]); qx = np.array([math.cos(r / 2), math.sin(r / 2), 0, 0])
        q = np.zeros(4); mujoco.mju_mulQuat(q, qy, qx)
        Rm = np.zeros(9); mujoco.mju_quat2Mat(Rm, q); Rm = Rm.reshape(3, 3)
        chk = Rm.T @ np.array([0, 0, -1.0])
        assert np.allclose(chk, gb / np.linalg.norm(gb), atol=1e-6), (chk, gb)
        return q

    def foot_pitch(self):
        """soles' pitch (deg, + = toe down) from each foot site's x axis."""
        out = []
        for s in self.foot_sites:
            x = self.d.site_xmat[s].reshape(3, 3)[:, 0]
            out.append(math.degrees(math.atan2(-x[2], x[0])))
        return out

    def quat_flat(self, qd, roll):
        """trunk pitch that makes the mean sole pitch zero, roll kept."""
        lo, hi = math.radians(-30), math.radians(30)
        def gbf(p):
            return np.array([math.sin(p), -math.sin(roll) * math.cos(p), -math.cos(roll) * math.cos(p)])

        def f(p):
            gb = gbf(p)
            self.set_pose(qd, self.quat_from_gb(gb)); return float(np.mean(self.foot_pitch()))
        for _ in range(60):
            mid = (lo + hi) / 2
            if f(lo) * f(mid) <= 0:
                hi = mid
            else:
                lo = mid
        p = (lo + hi) / 2
        return math.degrees(p), self.quat_from_gb(gbf(p))

    def statics(self, qd, quat):
        self.set_pose(qd, quat)
        m, d = self.m, self.d
        res = {"foot_pitch": self.foot_pitch()}
        for key, (jn, below) in self.sets.items():
            above = [b for n, b in self.bid.items() if n not in below]
            M = sum(m.body_mass[b] for b in above)
            xc = sum(m.body_mass[b] * d.xipos[b] for b in above) / M
            xs = np.array([d.xanchor[self.jid[j]] for j in jn]); ax = np.array([d.xaxis[self.jid[j]] for j in jn])
            xbar = xs[:, 0].mean()
            S = M * G * (xc[0] - xbar)
            res[key] = dict(M=M, xc=xc[0], xbar=xbar, dxLR=xs[0, 0] - xs[1, 0], ay=ax[:, 1].tolist(), S=S,
                            zLR=xs[0, 2] - xs[1, 2])
        return res


IDX = {"ankle": (5, 0), "knee": (6, 1), "hip_pitch": (7, 2)}  # (left, right) in the 10 leg columns, IDS order


def main():
    M = Model()
    allrec = []
    for name, (path, hs) in LOGS.items():
        if not os.path.exists(path):
            print("MISSING", name, path); continue
        segs = segments(path)
        for s in segs:
            f = feats(s, hs)
            roll = math.atan2(-f["gb"][1], -f["gb"][2])
            rec = dict(log=name, kind=s["kind"], **{k: v for k, v in f.items() if k not in ("q",)})
            rec["q_leg_deg"] = {n: math.degrees(f["q"][n]) for n in IDS_NAMES[:10]}
            pf, qflat = M.quat_flat(f["q"], roll)
            rec["pitch_flat"] = pf
            for how, quat in (("imu", M.quat_from_gb(f["gb"])), ("flat", qflat)):
                st = M.statics(f["q"], quat)
                rec["foot_pitch_" + how] = st["foot_pitch"]
                for key, (li, ri) in IDX.items():
                    sr = st[key]
                    Srob = f["tau"][li] * sr["ay"][0] + f["tau"][ri] * sr["ay"][1]
                    Ssd = math.hypot(f["tau_blk_sd"][li], f["tau_blk_sd"][ri]) / math.sqrt(max(1, f["nblk"]))
                    rec[f"{key}_{how}"] = dict(M=sr["M"], Smodel=sr["S"], Srobot=Srob, Srobot_se=Ssd,
                                               dx_mm=1000 * (Srob - sr["S"]) / (sr["M"] * G),
                                               lever_model_mm=1000 * (sr["xc"] - sr["xbar"]), dxLR_mm=1000 * sr["dxLR"],
                                               dzLR_mm=1000 * sr["zLR"], ay=sr["ay"],
                                               tauL=f["tau"][li], tauR=f["tau"][ri])
            allrec.append(rec)
    json.dump(allrec, open(os.path.join(H, "com_statics.json"), "w"), indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))
    import datetime
    for r in allrec:
        ts = datetime.datetime.fromtimestamp(r["t0"]).strftime("%H:%M:%S")
        print(f"\n[{r['log']} {r['kind']} {ts} {r['dur']:.1f}s n={r['n']}] kp {r['kp']:.0f} vin {r['vin']:.2f} k {r['k'] * 1000:.3f} mNm/tick "
              f"legspd {r['legspd']:.3f} hold s {r['hold_s']:.2f} e {r['hold_e']:.2f} hload {r['hold_hload']:.2f}")
        ql = r["q_leg_deg"]
        print("  q deg R ank/knee/hp/hr %+.1f %+.1f %+.1f %+.1f  L %+.1f %+.1f %+.1f %+.1f" % (
            ql["right_ankle"], ql["right_knee"], ql["right_hip_pitch"], ql["right_hip_roll"],
            ql["left_ankle"], ql["left_knee"], ql["left_hip_pitch"], ql["left_hip_roll"]))
        print(f"  trunk pitch trimmed IMU {r['pitch']:+.2f} (sd {r['pitch_sd']:.2f}), raw {r['raw_pitch']:+.2f}, implied trim {r['trim']:.2f}; "
              f"feet-flat pitch {r['pitch_flat']:+.2f}; sole pitch at IMU pose L/R {r['foot_pitch_imu'][0]:+.1f}/{r['foot_pitch_imu'][1]:+.1f}")
        print("  err ticks R ank/knee/hp %+.0f %+.0f %+.0f  L %+.0f %+.0f %+.0f; cur mA R %+.0f %+.0f %+.0f L %+.0f %+.0f %+.0f" % (
            r["err"][0], r["err"][1], r["err"][2], r["err"][5], r["err"][6], r["err"][7],
            r["cur"][0], r["cur"][1], r["cur"][2], r["cur"][5], r["cur"][6], r["cur"][7]))
        for key in IDX:
            for how in ("imu", "flat"):
                x = r[f"{key}_{how}"]
                print(f"  {key:9s} {how:4s}: tau L {x['tauL'] * 1000:+6.1f} R {x['tauR'] * 1000:+6.1f} mNm (ay {x['ay'][0]:+.3f}/{x['ay'][1]:+.3f}); "
                      f"S robot {x['Srobot'] * 1000:+6.1f} (se {x['Srobot_se'] * 1000:.1f}) model {x['Smodel'] * 1000:+6.1f} mNm; "
                      f"M {x['M'] * 1000:.0f} g lever {x['lever_model_mm']:+.1f} mm; dx {x['dx_mm']:+.1f} mm; xL-xR {x['dxLR_mm']:+.1f} zL-zR {x['dzLR_mm']:+.1f}")


if __name__ == "__main__":
    main()
