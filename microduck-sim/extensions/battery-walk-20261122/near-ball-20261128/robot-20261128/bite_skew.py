"""Head skew at the bite, per seepick episode (eps.pkl from episodes.py). Python 3.12 with numpy; DuckKin FK.
Log q / pos_tick / goal_tick are in servo-ID order (walk_brain.NAMES); action is in OBSERVATION_DOF_ORDER; goal = default + action.
usage: python3.12 bite_skew.py eps.pkl [--series]"""
import math, pickle, sys
import numpy as np
sys.path.insert(0, "/Users/xiangzheng/code/robotics/microduck-sim/guide/firmware/mac")
import duck_kin as dk

NAMES = ["right_ankle", "right_knee", "right_hip_pitch", "right_hip_roll", "right_hip_yaw", "left_ankle", "left_knee",
         "left_hip_pitch", "left_hip_roll", "left_hip_yaw", "head_pitch", "neck_pitch", "head_yaw", "head_roll"]
OBS = ["left_hip_yaw", "left_hip_roll", "left_hip_pitch", "left_knee", "left_ankle", "neck_pitch", "head_pitch", "head_yaw",
       "head_roll", "right_hip_yaw", "right_hip_roll", "right_hip_pitch", "right_knee", "right_ankle"]
HJ = ["neck_pitch", "head_pitch", "head_yaw", "head_roll"]
eps = pickle.load(open(sys.argv[1], "rb"))
series = "--series" in sys.argv
K = dk.DuckKin()

# per-joint tick -> rad fit from all rows (q = a * tick + b)
P, Q = [], []
for e in eps:
    for r in e["rows"]:
        if r["pos_tick"] and r["q"]:
            P.append(r["pos_tick"]); Q.append(r["q"])
P, Q = np.array(P, float), np.array(Q, float)
fit = [np.polyfit(P[:, j], Q[:, j], 1) for j in range(14)]
resid = [float(np.std(Q[:, j] - np.polyval(fit[j], P[:, j]))) for j in range(14)]


def goal_q(r):
    gt = r["goal_tick"]
    return [float(np.polyval(fit[j], gt[str(j + 1)])) for j in range(14)]


def qd(r):
    return dict(zip(NAMES, r["q"]))


def feet_frame(q, gb):
    """Mid-sole point and heading (mean foot x axis on the floor) in the DuckKin foot frame."""
    Rs, ps = K.place(q, gb)
    cs, hs = [], []
    for g in K.feet:
        v = (g["v"] @ g["R"].T + g["p"]) @ Rs[g["body"]].T + ps[g["body"]]
        cs.append(v.mean(0)[:2])
    # heading from the sole vertices' principal axis (long axis = fore-aft)
    hd = []
    for g in K.feet:
        v = (g["v"] @ g["R"].T + g["p"]) @ Rs[g["body"]].T + ps[g["body"]]
        xy = v[:, :2] - v[:, :2].mean(0)
        w, U = np.linalg.eigh(xy.T @ xy)
        a = U[:, -1]
        if a[0] < 0:
            a = -a
        hd.append(math.atan2(a[1], a[0]))
    c = (cs[0] + cs[1]) / 2
    return c, float(np.mean(hd)), hd


def to_feet(p, c, h):
    d = np.asarray(p[:2]) - c
    return np.array([math.cos(h) * d[0] + math.sin(h) * d[1], -math.sin(h) * d[0] + math.cos(h) * d[1]])


def from_feet(f, c, h):
    return c + np.array([math.cos(h) * f[0] - math.sin(h) * f[1], math.sin(h) * f[0] + math.cos(h) * f[1]])


rows_out = []
for e in eps:
    R = [r for r in e["rows"] if r["q"] and r["gb"]]
    sp = [r for r in R if r["mode"] == "seepick"]
    t0 = sp[0]["t"]
    obj = (sp[0]["cmd"] or {}).get("object") or {}
    objs = sorted({(round(o.get("x", 0), 4), round(o.get("y", 0), 4), round(o.get("yaw_off", 0), 3))
                   for o in ((r["cmd"] or {}).get("object") for r in sp) if o})
    jd = np.array([r["jaw_deg"] if r["jaw_deg"] is not None else np.nan for r in R])
    tt = np.array([r["t"] for r in R])
    # jaw opening peak in the first 1.6 s, then first tick 1 deg below the plateau after the peak
    m = (tt > t0) & (tt < t0 + 1.8)
    ipk = int(np.nanargmax(np.where(m, jd, -99)))
    plateau = np.nanmax(jd[ipk:ipk + 5])
    ifall = next(i for i in range(ipk, len(R)) if jd[i] < plateau - 1.0 and tt[i] > t0 + 1.0)
    # jaws meet: jaw angle stops falling (next 3 ticks within 0.5 deg) after the fall
    imeet = next(i for i in range(ifall + 1, len(R) - 3) if abs(jd[i + 3] - jd[i]) < 0.5)
    t_fall, t_meet = tt[ifall], tt[imeet]
    # held: jaw angle 1.5 s after meeting
    ihold = int(np.argmin(abs(tt - (t_meet + 1.5))))
    held = jd[ihold] > 4.0
    # world-vertical yaw rate = gyro_body . up, up = -gb; integrate from t_fall-0.6
    yaw = np.zeros(len(R))
    for i in range(1, len(R)):
        up = -np.asarray(R[i]["gb"]); up /= np.linalg.norm(up)
        yaw[i] = yaw[i - 1] + float(np.dot(R[i]["gyro_body"], up)) * (tt[i] - tt[i - 1])
    roll = np.degrees(np.arcsin(np.clip([-r["gb"][1] for r in R], -1, 1)))  # + = left side down? (gb y = gravity on body y)
    iw0 = int(np.argmin(abs(tt - (t_fall - 0.6))))
    # head joints: measured, servo goal (from goal_tick), policy goal (default + action)
    def hj(i):
        r = R[i]; q = r["q"]; g = goal_q(r)
        return {n: (q[NAMES.index(n)], g[NAMES.index(n)]) for n in HJ + ["right_hip_yaw", "left_hip_yaw"]}
    # tip in the feet frame and in the t0 object frame
    c0, h0, _ = feet_frame(qd(sp[0]), sp[0]["gb"])
    def tip(i):
        q = qd(R[i]); p = K.mouth_tip(q, R[i]["gb"])
        c, h, hd = feet_frame(q, R[i]["gb"])
        f = to_feet(p, c, h)
        return p, f, from_feet(f, c0, h0), (c, h, hd)
    p_m, f_m, o_m, fr_m = tip(imeet)
    p_f, f_f, o_f, _ = tip(ifall)
    obj_f = to_feet([obj.get("x", 0), obj.get("y", 0)], c0, h0)
    # cur at meet
    hy_q = [R[i]["q"][12] for i in range(len(R))]
    hy_g = [goal_q(R[i])[12] for i in range(len(R))]
    hr_q = [R[i]["q"][13] for i in range(len(R))]
    hr_g = [goal_q(R[i])[13] for i in range(len(R))]
    act_hy = [R[i]["action"][OBS.index("head_yaw")] if isinstance(R[i]["action"], list) else np.nan for i in range(len(R))]
    rec = dict(t0=t0, file=e["file"][-30:], obj=obj, objs=objs, held=held, jaw_hold=jd[ihold], t_fall=t_fall - t0, t_meet=t_meet - t0,
               ph_fall=R[ifall]["sp_phase"], ph_meet=R[imeet]["sp_phase"], tip_meet=p_m, tip_feet=f_m, tip_obj=o_m, tip_fall_obj=o_f,
               obj_feet=obj_f, feet_head=(math.degrees(fr_m[1]), [math.degrees(x) for x in fr_m[2]]),
               hy_q_w0=hy_q[iw0], hy_q_f=hy_q[ifall], hy_q_m=hy_q[imeet], hy_g_w0=hy_g[iw0], hy_g_f=hy_g[ifall], hy_g_m=hy_g[imeet],
               hr_q_w0=hr_q[iw0], hr_q_f=hr_q[ifall], hr_q_m=hr_q[imeet], hr_g_f=hr_g[ifall], hr_g_m=hr_g[imeet], hr_g_w0=hr_g[iw0],
               yaw_w=math.degrees(yaw[imeet] - yaw[iw0]), yaw_fm=math.degrees(yaw[imeet] - yaw[ifall]), roll_w0=roll[iw0], roll_m=roll[imeet],
               hipR=(R[iw0]["q"][4], R[imeet]["q"][4]), hipL=(R[iw0]["q"][9], R[imeet]["q"][9]),
               jcur_m=R[imeet]["jaw_cur_ma"], cur_head_m=[R[imeet]["cur_ma"][j] for j in (10, 11, 12, 13)] if R[imeet]["cur_ma"] else None)
    rows_out.append(rec)
    print(f"\n== {t0:.2f} {rec['file']} held {held} (jaw {jd[ihold]:.1f} deg 1.5 s after meet) obj {objs}")
    print(f" fall {rec['t_fall']:.2f}s ph {rec['ph_fall']}  meet {rec['t_meet']:.2f}s ph {rec['ph_meet']}  jaw cur at meet {rec['jcur_m']} mA")
    print(f" head_yaw  q w0 {math.degrees(rec['hy_q_w0']):+.1f} fall {math.degrees(rec['hy_q_f']):+.1f} meet {math.degrees(rec['hy_q_m']):+.1f} deg | goal w0 {math.degrees(rec['hy_g_w0']):+.1f} fall {math.degrees(rec['hy_g_f']):+.1f} meet {math.degrees(rec['hy_g_m']):+.1f}")
    print(f" head_roll q w0 {math.degrees(rec['hr_q_w0']):+.1f} fall {math.degrees(rec['hr_q_f']):+.1f} meet {math.degrees(rec['hr_q_m']):+.1f} deg | goal w0 {math.degrees(rec['hr_g_w0']):+.1f} fall {math.degrees(rec['hr_g_f']):+.1f} meet {math.degrees(rec['hr_g_m']):+.1f}")
    print(f" trunk yaw (world) w0->meet {rec['yaw_w']:+.1f} deg, fall->meet {rec['yaw_fm']:+.1f}; roll w0 {rec['roll_w0']:+.1f} meet {rec['roll_m']:+.1f}; hip yaw R {rec['hipR'][0]:+.3f}->{rec['hipR'][1]:+.3f} L {rec['hipL'][0]:+.3f}->{rec['hipL'][1]:+.3f}")
    print(f" tip at meet: DuckKin {np.round(p_m, 4)}  feet frame {np.round(f_m, 4)}  in t0 object frame {np.round(o_m, 4)}  (at fall start {np.round(o_f, 4)}); obj in feet frame {np.round(obj_f, 4)}; feet heading {rec['feet_head'][0]:+.1f} deg")
    # cross-checks: world yaw from the quaternion (twist about world z of R_b R_a^T), feet heading at w0, tip at fixed phases
    def qm(qq):
        w, x, y, z = qq
        return np.array([[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)], [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)], [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]])
    def twist(a, b):
        Rr = qm(R[b]["quat"]) @ qm(R[a]["quat"]).T
        # rotation of a horizontal vector: use the mean of x and y world axes' heading change
        return math.degrees(math.atan2(Rr[1, 0] - Rr[0, 1], Rr[0, 0] + Rr[1, 1]))
    cw, hw, _ = feet_frame(qd(R[iw0]), R[iw0]["gb"])
    tips = {}
    for ph in (0.30, 0.36, 0.39, 0.40):
        i = next((k for k in range(len(R)) if R[k]["sp_phase"] is not None and R[k]["mode"] == "seepick" and R[k]["sp_phase"] >= ph), None)
        if i is not None:
            tips[ph] = tip(i)[2]
    rec["tips"] = tips; rec["qyaw_w"] = twist(iw0, imeet); rec["qyaw_fm"] = twist(ifall, imeet)
    rec["feet_head_w0"] = math.degrees(hw); rec["feet_head_t0"] = math.degrees(h0)
    print(f" quat world yaw w0->meet {rec['qyaw_w']:+.1f} fall->meet {rec['qyaw_fm']:+.1f} deg; feet heading in trunk frame t0 {math.degrees(h0):+.1f} w0 {math.degrees(hw):+.1f} meet {rec['feet_head'][0]:+.1f}")
    print("  tip y (t0 object frame) at phase " + "  ".join(f"{ph}: x {v[0]:.4f} y {v[1]:+.4f}" for ph, v in tips.items()))
    if series:
        for i in range(iw0, min(len(R), imeet + 25), 3):
            r = R[i]; g = goal_q(r)
            print(f"   {tt[i]-t_fall:+.2f} ph {r['sp_phase']} jaw {jd[i]:5.1f} {r['jaw_cur_ma']:5}mA  hy q {math.degrees(r['q'][12]):+5.1f} g {math.degrees(g[12]):+5.1f} a {math.degrees(act_hy[i]) if act_hy[i]==act_hy[i] else 0:+5.1f}"
                  f"  hr q {math.degrees(r['q'][13]):+5.1f} g {math.degrees(g[13]):+5.1f}  neck q {math.degrees(r['q'][11]):+6.1f} g {math.degrees(g[11]):+6.1f}  hp q {math.degrees(r['q'][10]):+6.1f} g {math.degrees(g[10]):+6.1f}"
                  f"  hipyawL q {math.degrees(r['q'][9]):+5.1f} g {math.degrees(g[9]):+5.1f} R q {math.degrees(r['q'][4]):+5.1f} g {math.degrees(g[4]):+5.1f}  yaw {math.degrees(yaw[i]-yaw[iw0]):+5.1f} roll {roll[i]:+5.1f} gb {np.round(r['gb'],2)} tipy {K.mouth_tip(qd(r), r['gb'])[1]:+.4f} hcur {r['cur_ma'][12] if r['cur_ma'] else ''},{r['cur_ma'][13] if r['cur_ma'] else ''}")
print("\nfit resid rad per joint (head):", [round(resid[j], 4) for j in (10, 11, 12, 13)])
pickle.dump(rows_out, open(sys.argv[1].replace(".pkl", "_res.pkl"), "wb"))
