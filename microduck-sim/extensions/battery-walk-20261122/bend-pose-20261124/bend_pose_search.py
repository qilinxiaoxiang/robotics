"""Can the current robot model reach a ball on the floor with its beak while its forehead stays off the floor?
Forward kinematics and static gravity torques only (no simulation step, no policy, no training).

    ~/.venvs/microduck-dyn/bin/python bend_pose_search.py        writes bend_pose_search.txt beside this file

Model: the variant in microduck_rl/cmu/model/current.json. Pose family: symmetric sagittal, hip yaw 0, head yaw and
roll at HOME, right leg = mirror of the left (right angle = -left angle, the HOME convention). Placement: the trunk
turns only in pitch, and trunk pitch and the mirrored hip roll are solved so that both soles are level (the HOME
sole attitude, up to a turn about the vertical); HOME hip roll is -/+0.087 rad, so with a fixed roll a bent leg cannot
keep both feet flat. The body is lowered until the lowest foot point is the floor.
Measures (all heights against that floor):
  beak      site mouth_tip (on jaw_soft), the point head_sweep.py used.
  forehead  lowest vertex of the top_head_shell mesh (the whole upper shell, stricter than one forehead vertex).
  clear     lowest point of every collision geom except the two foot soles: trunk collision geoms (power_support,
            np_f970), the trunk's visual shells (left_shell, right_shell, trunk_base: the trunk has no collision shell),
            hip, shin, and the head collision geoms (top_head_shell, jaw, bottom_head_shell). Must be >= 3 mm.
  COM       whole-body centre of mass against the heel and toe edges (sole points within 3 mm of the lowest foot
            point; bend_statics.py method); must be >= 10 mm inside both.
  torque    bend_statics.py quasi-static method (each leg carries half of everything outside the legs plus its own
            segments above the joint), worst leg, over hip yaw, hip roll, hip pitch, knee and ankle; must be < 0.45 N m.
Frontier poses are re-checked with MuJoCo's own collision pass for head-against-body contact (self-collision is not in
the grid filter) and skipped if any non-floor contact exists.
Method of the grid: the head's geometry is tabulated in the trunk frame per (neck_pitch, head_pitch) cell; because the
symmetric pose turns the trunk only about the world y axis, each table holds the head's lowest point against trunk
pitch at 0.25 deg steps, and each leg cell reads it by interpolation. The sanity check redoes the head_sweep.py case
(groundpick61 held legs with their yaw and roll, 61 x 61 head grid) by direct kinematics.
"""
import json
import sys
import time
from pathlib import Path

import mujoco
import numpy as np

SIM = Path("/Users/xiangzheng/code/robotics/microduck-sim")
E = SIM / "extensions/battery-walk-20261122"
sys.path.insert(0, str(SIM / "microduck_rl/cmu/model"))
sys.path.insert(0, str(E / "k1-launch-20261124"))
import apply_masses as am  # noqa: E402
from bend_statics import geom_points, held_pose  # noqa: E402

HERE = Path(__file__).resolve().parent
LOG = E / "robot-logs-20261124/duck_wired_log_deploy1124-130450.jsonl"
LOG_T = 228.0
G = 9.81
STALL = 1.25
TORQUE_MAX = 0.45
COM_MARGIN = 0.010
CLEAR = 0.003
FORE = [0.010, 0.015, 0.020, 0.030, 0.045]
BEAK_T = [0.006, 0.0065, 0.012]  # beak tip at the 12 mm ball's centre, the 13 mm training ball's centre, ball top
OUT = []


def say(s=""):
    print(s, flush=True)
    OUT.append(s)


variant = json.loads((SIM / "microduck_rl/cmu/model/current.json").read_text())["variant"]
spec, _ = am.build_scene(variant)
m = am._compile(spec)
d = mujoco.MjData(m)
am.home_qpos(m, d)
jn = [m.joint(i).name.split("/")[-1] for i in range(m.njnt)]
hinge = [i for i in range(m.njnt) if m.jnt_type[i] == mujoco.mjtJoint.mjJNT_HINGE]
qa = m.jnt_qposadr
home = {jn[i]: float(d.qpos[qa[i]]) for i in hinge}
lim = {jn[i]: tuple(float(x) for x in m.jnt_range[i]) for i in hinge}
root = next(i for i in range(m.njnt) if m.jnt_type[i] == mujoco.mjtJoint.mjJNT_FREE)
J = {n: next(i for i in hinge if jn[i] == n) for n in home}
trunk = m.jnt_bodyid[root]
mouth = m.site("mouth_tip").id


def subtree(b):
    out = set()
    for c in range(m.nbody):
        p = c
        while p > 0:
            if p == b:
                out.add(c)
                break
            p = m.body_parentid[p]
    return out


head_b = subtree(m.jnt_bodyid[J["neck_pitch"]])
assert m.body_parentid[m.jnt_bodyid[J["neck_pitch"]]] == trunk
leg_b = {s: subtree(m.jnt_bodyid[J[s + "_hip_yaw"]]) for s in ("left", "right")}
upper = set(range(1, m.nbody)) - leg_b["left"] - leg_b["right"]
LEGJ = {s: [J[f"{s}_{p}"] for p in ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle")] for s in ("left", "right")}
OWN = {j: sorted(leg_b[s] - subtree(m.jnt_bodyid[j])) for s in ("left", "right") for j in LEGJ[s]}
feet_g = [g for g in range(m.ngeom) if (m.geom(g).name or "").endswith("foot_collision")]
foot =m.jnt_bodyid[J["left_ankle"]]


def mesh(g):
    return m.mesh(m.geom_dataid[g]).name if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH else ""


coll = [g for g in range(m.ngeom) if m.geom_contype[g] > 0 and m.geom_bodyid[g] > 0 and g not in feet_g]
trunk_vis = [g for g in range(m.ngeom) if m.geom_bodyid[g] == trunk and mesh(g) in ("left_shell", "right_shell",
                                                                                   "trunk_base")]
head_coll = [g for g in coll if m.geom_bodyid[g] in head_b]
body_clear_g = [g for g in coll if g not in head_coll] + trunk_vis
fore_g = next(g for g in head_coll if mesh(g) == "top_head_shell")


def hull_idx(g):
    """Vertex indices of a mesh geom's convex hull (local frame); the lowest point of a rigid point set is a hull vertex."""
    from scipy.spatial import ConvexHull
    a, n = m.mesh_vertadr[m.geom_dataid[g]], m.mesh_vertnum[m.geom_dataid[g]]
    v = m.mesh_vert[a:a + n]
    try:
        return np.unique(ConvexHull(v).vertices)
    except Exception:
        return np.arange(n)


HULL = {g: hull_idx(g) for g in set(body_clear_g + head_coll + feet_g)}


def pts(g):
    a = m.mesh_vertadr[m.geom_dataid[g]]
    v = m.mesh_vert[a + HULL[g]]
    return d.geom_xpos[g] + v @ d.geom_xmat[g].reshape(3, 3).T


def place(pose, quat=(1, 0, 0, 0)):
    d.qpos[:] = m.qpos0
    d.qpos[qa[root]:qa[root] + 3] = (0, 0, 0.3)
    d.qpos[qa[root] + 3:qa[root] + 7] = quat
    for n, v in pose.items():
        d.qpos[qa[J[n]]] = v
    mujoco.mj_kinematics(m, d)


place(home)
FLAT = d.xquat[foot].copy()


def place_flat(pose):
    place(pose)
    qf = d.xquat[foot].copy()
    t = np.zeros(4)
    mujoco.mju_mulQuat(t, FLAT, np.array([qf[0], -qf[1], -qf[2], -qf[3]]))
    place(pose, t)
    return t


def leg_pose(h, k, a, r=None):
    """Left-side angles h, k, a and left hip roll r (None = HOME roll); right side mirrored; hip yaw 0."""
    p = dict(home)
    r = home["left_hip_roll"] if r is None else r
    for s, sg in (("left", 1), ("right", -1)):
        p[f"{s}_hip_yaw"] = 0.0
        p[f"{s}_hip_roll"] = sg * r
        p[f"{s}_hip_pitch"] = sg * h
        p[f"{s}_knee"] = sg * k
        p[f"{s}_ankle"] = sg * a
    return p


def pitch_quat(th):
    return np.array([np.cos(th / 2), 0.0, np.sin(th / 2), 0.0])


place(home)
SOLE_N = d.xmat[foot].reshape(3, 3).T @ np.array([0, 0, 1.0])  # floor normal in the left foot frame at HOME
TH0 = home["left_ankle"] + home["left_hip_pitch"] - home["left_knee"]  # HOME is level, so theta(HOME) = 0


def solve_flat(h, k, a):
    """Trunk pure pitch th and mirrored hip roll r so that both soles are level (HOME foot attitude up to a turn
    about the vertical). Returns (th, r) or None when no level solution exists inside the hip-roll limits."""
    def res(x):
        place(leg_pose(h, k, a, x[1]), pitch_quat(x[0]))
        n = d.xmat[foot].reshape(3, 3) @ SOLE_N
        return np.array([n[0], n[1]])

    x = np.array([k - h - a + TH0, home["left_hip_roll"]])  # planar-chain guess, then Newton with a numeric Jacobian
    for _ in range(12):
        f0 = res(x)
        if np.abs(f0).max() < 1e-9:
            break
        Jm = np.zeros((2, 2))
        for i in range(2):
            dx = np.zeros(2)
            dx[i] = 1e-6
            Jm[:, i] = (res(x + dx) - f0) / 1e-6
        try:
            x = x - np.linalg.solve(Jm, f0)
        except np.linalg.LinAlgError:
            return None
    if np.abs(res(x)).max() > 1e-6:
        return None
    lo, hi = lim["left_hip_roll"]
    if not (lo <= x[1] <= hi) or not (-np.pi / 2 < x[0] < np.pi / 2):
        return None
    place(leg_pose(h, k, a, x[1]), pitch_quat(x[0]))
    return float(x[0]), float(x[1])


def full_eval(pose, quat=None):
    """Direct evaluation of one pose (feet flat unless quat is given). Returns a dict of the measures."""
    q = place_flat(pose) if quat is None else (place(pose, quat) or quat)
    fp = np.vstack([geom_points(m, d, g) for g in feet_g])
    floor = fp[:, 2].min()
    low = fp[fp[:, 2] < floor + 0.003]
    heel, toe = low[:, 0].min(), low[:, 0].max()
    other = max(geom_points(m, d, g)[:, 2].min() for g in feet_g) - floor
    com = (m.body_mass[1:, None] * d.xipos[1:]).sum(0) / m.body_mass[1:].sum()
    mins = {}
    for g in set(body_clear_g + head_coll):
        mins[g] = geom_points(m, d, g)[:, 2].min() - floor
    tq = {}
    for s in ("left", "right"):
        for j in LEGJ[s]:
            own = leg_b[s] - subtree(m.jnt_bodyid[j])
            tau = 0.0
            for bb, w in [(bb, 0.5) for bb in upper] + [(bb, 1.0) for bb in own]:
                r = d.xipos[bb] - d.xanchor[j]
                tau += float(np.dot(d.xaxis[j], np.cross(r, np.array([0, 0, -m.body_mass[bb] * G * w]))))
            tq[jn[j]] = abs(tau)
    return dict(beak=d.site_xpos[mouth, 2] - floor, fore=mins[fore_g],
                head=min(mins[g] for g in head_coll), body=min(mins[g] for g in body_clear_g),
                body_name=m.body(m.geom_bodyid[min(body_clear_g, key=lambda g: mins[g])]).name + "/" +
                mesh(min(body_clear_g, key=lambda g: mins[g])),
                heel=com[0] - heel, toe=toe - com[0], tmax=max(tq.values()), tjoint=max(tq, key=tq.get),
                pitch=float(np.degrees(2 * np.arctan2(q[2], q[0]))), other=other)


def self_contacts(pose, quat):
    place(pose, quat)
    mujoco.mj_forward(m, d)
    out = []
    for c in d.contact[:d.ncon]:
        if 0 in (c.geom1, c.geom2):
            continue
        out.append((m.body(m.geom_bodyid[c.geom1]).name, m.body(m.geom_bodyid[c.geom2]).name, round(c.dist * 1e3, 1)))
    return out


def fmt(r):
    return (f"beak {r['beak'] * 1e3:5.1f}  forehead {r['fore'] * 1e3:5.1f}  head-min {r['head'] * 1e3:5.1f}  "
            f"body-min {r['body'] * 1e3:5.1f} ({r['body_name']})  trunk pitch {r['pitch']:+5.1f} deg  "
            f"COM {r['heel'] * 1e3:+5.1f} ahead of heel / {r['toe'] * 1e3:+5.1f} behind toe  "
            f"max torque {r['tmax']:.3f} N m ({r['tjoint']})  other foot {r['other'] * 1e3:.1f}")


def sanity():
    held, n = held_pose()
    legs = {k: v for k, v in held.items() if any(s in k for s in ("hip", "knee", "ankle"))}
    base = dict(home)
    base.update(legs)
    lo_n, hi_n = lim["neck_pitch"]
    lo_h, hi_h = lim["head_pitch"]
    best = 1.0
    for nq in np.linspace(lo_n, hi_n, 61):
        for hq in np.linspace(lo_h, hi_h, 61):
            place_flat({**base, "neck_pitch": nq, "head_pitch": hq})
            floor = min(geom_points(m, d, g)[:, 2].min() for g in feet_g)
            best = min(best, d.site_xpos[mouth, 2] - floor)
    ok = abs(best * 1e3 - 17.3) <= 1.0
    say(f"Sanity: groundpick61 held legs (with their yaw/roll, {n} episodes), 61 x 61 head grid: lowest beak "
        f"{best * 1e3:.1f} mm (head_sweep.py 17.3) -> {'PASS' if ok else 'FAIL'}")
    return held, ok


def head_tables(NQ, HQ, TH):
    """Per head cell, in the trunk frame: mouth point, head mass moment, and lowest point vs trunk pitch for the
    forehead and for all head collision geoms."""
    nh = len(NQ) * len(HQ)
    mouth_r = np.zeros((nh, 3))
    hm_r = np.zeros((nh, 3))
    fore_t = np.zeros((nh, len(TH)))
    head_t = np.zeros((nh, len(TH)))
    rot = np.stack([-np.sin(TH), np.zeros_like(TH), np.cos(TH)], 1)  # world-z row of a pitch-theta rotation
    hb = sorted(head_b)
    k = 0
    for nq in NQ:
        for hq in HQ:
            place({**home, "neck_pitch": nq, "head_pitch": hq})  # root at (0,0,0.3), identity
            o = d.xpos[trunk]
            mouth_r[k] = d.site_xpos[mouth] - o
            hm_r[k] = (m.body_mass[hb, None] * (d.xipos[hb] - o)).sum(0)
            fz = (pts(fore_g) - o) @ rot.T
            fore_t[k] = fz.min(0)
            head_t[k] = np.min([((pts(g) - o) @ rot.T).min(0) for g in head_coll], 0)
            k += 1
    return mouth_r, hm_r, fore_t, head_t


def main():
    t0 = time.time()
    say(__doc__.strip())
    say()
    say(f"Model {variant}, {m.body_mass.sum() * 1e3:.0f} g. Limits: hip_pitch {lim['left_hip_pitch']}, knee "
        f"{lim['left_knee']}, ankle {lim['left_ankle']}, neck_pitch {lim['neck_pitch']}, head_pitch {lim['head_pitch']}")
    held, ok = sanity()

    NQ = np.linspace(*lim["neck_pitch"], 37)
    HQ = np.linspace(*lim["head_pitch"], 41)
    TH = np.radians(np.arange(-90, 90.01, 0.25))
    mouth_r, hm_r, fore_t, head_t = head_tables(NQ, HQ, TH)
    head_mass = m.body_mass[sorted(head_b)].sum()
    hcell = [(nq, hq) for nq in NQ for hq in HQ]
    say(f"Head tables: {len(NQ)} neck x {len(HQ)} head cells ({time.time() - t0:.0f} s so far)")

    # leg grid, left-side angles (bend: hip negative, knee and ankle positive)
    HG = np.round(np.arange(-1.571, 0.30, 0.06), 4)
    KG = np.round(np.arange(-0.20, 1.5711, 0.06), 4)
    AG = np.round(np.r_[np.arange(-0.25, 1.2501, 0.05), 1.30, 1.36], 4)
    nonhead_upper = sorted(upper - head_b)
    rows = []  # per (leg, head) feasible pose
    nofl = [0]
    best_fore = {B: [] for B in BEAK_T}
    for h in HG:
        for k in KG:
            for a in AG:
                sol = solve_flat(h, k, a)
                if sol is None:
                    nofl[0] += 1
                    continue
                th, rr = sol
                R = d.xmat[trunk].reshape(3, 3)
                o = d.xpos[trunk].copy()
                fp = np.vstack([pts(g) for g in feet_g])
                floor = fp[:, 2].min()
                low = fp[fp[:, 2] < floor + 0.003]
                heel, toe = low[:, 0].min(), low[:, 0].max()
                body_min = min(pts(g)[:, 2].min() for g in body_clear_g) - floor
                if body_min < CLEAR:
                    continue
                # COM per head cell: head bodies at HOME replaced by tabulated head moment
                M = m.body_mass[1:].sum()
                hb = sorted(head_b)
                rest = (m.body_mass[1:, None] * d.xipos[1:]).sum(0) - (m.body_mass[hb, None] * d.xipos[hb]).sum(0)
                head_w = hm_r @ R.T + head_mass * o  # (nh,3) mass moments in world
                com_x = (rest[0] + head_w[:, 0]) / M
                fh, ft = com_x - heel, toe - com_x
                okc = (fh >= COM_MARGIN) & (ft >= COM_MARGIN)
                if not okc.any():
                    continue
                # torques per head cell
                tmax = np.zeros(len(hcell))
                gvec = np.array([0, 0, -G])
                up_rest = (m.body_mass[nonhead_upper, None] * d.xipos[nonhead_upper]).sum(0)
                up_w = m.body_mass[nonhead_upper].sum()
                for s in ("left", "right"):
                    for j in LEGJ[s]:
                        own = OWN[j]
                        S = 0.5 * (up_rest + head_w) + (m.body_mass[own, None] * d.xipos[own]).sum(0)
                        W = 0.5 * (up_w + head_mass) + m.body_mass[own].sum()
                        r = S - W * d.xanchor[j]
                        tau = np.abs(np.cross(r, gvec) @ d.xaxis[j])
                        tmax = np.maximum(tmax, tau)
                okt = tmax < TORQUE_MAX
                ti = np.interp(th, TH, np.arange(len(TH)))
                i0 = int(np.floor(ti))
                f = ti - i0
                fore = (1 - f) * fore_t[:, i0] + f * fore_t[:, i0 + 1] + o[2] - floor
                headm = (1 - f) * head_t[:, i0] + f * head_t[:, i0 + 1] + o[2] - floor
                beak = (mouth_r @ R.T)[:, 2] + o[2] - floor
                ok_all = okc & okt
                keep = set()
                for msk in [ok_all] + [ok_all & (headm >= CLEAR) & (fore >= F) for F in [0.0] + FORE]:
                    ii = np.nonzero(msk)[0]
                    keep.update(ii[np.argsort(beak[ii])][:3].tolist())  # the three lowest beaks per category
                for B in BEAK_T:
                    ii = np.nonzero(ok_all & (headm >= CLEAR) & (beak <= B))[0]
                    for c in ii[np.argsort(-fore[ii])][:3]:
                        best_fore[B].append((fore[c], beak[c], h, k, a, hcell[c][0], hcell[c][1], th, rr))
                for c in sorted(keep):
                    rows.append((beak[c], fore[c], headm[c], h, k, a, hcell[c][0], hcell[c][1],
                                 th, rr, fh[c], ft[c], tmax[c]))
    rows = np.array(rows)
    say(f"Leg grid {len(HG)} hip x {len(KG)} knee x {len(AG)} ankle; {nofl[0]} leg cells have no level-feet solution; "
        f"kept the 3 lowest-beak head cells per category per leg cell that pass COM, torque and the non-head 3 mm "
        f"clearance: {len(rows)} rows ({time.time() - t0:.0f} s)")
    say("Grid steps: hip 0.06, knee 0.06, ankle 0.05 rad; neck 0.073, head 0.079 rad.")

    def frontier(mask, label):
        idx = np.nonzero(mask)[0]
        nself = [0]
        if not len(idx):
            say(f"  {label}: none")
            return None
        for c in idx[np.argsort(rows[idx, 0])][:400]:
            b, fo, hm, h, k, a, nq, hq, th, rr = rows[c][:10]
            pose = {**leg_pose(h, k, a, rr), "neck_pitch": nq, "head_pitch": hq}
            sc = self_contacts(pose, pitch_quat(th))
            if sc:
                nself[0] += 1
                continue
            r = full_eval(pose, pitch_quat(th))
            say(f"  {label}: hip {h:+.3f} knee {k:+.3f} ankle {a:+.3f} hip_roll {rr:+.3f} neck {nq:+.3f} head "
                f"{hq:+.3f} (left-side signs; {nself[0]} lower candidates skipped for self-contact) | {fmt(r)}")
            return r
        say(f"  {label}: lowest 400 candidates all have self-contact")
        return None

    res = {}
    for cap_label, cap in (("ankle |q| <= 1.25 (robot stall)", STALL), ("ankle |q| <= 1.36 (model limit)", 1.36)):
        say()
        say(f"Frontier, {cap_label}:")
        base = (rows[:, 5] <= cap + 1e-9)
        hok = rows[:, 2] >= CLEAR
        for F in FORE:
            res[(cap, F)] = frontier(base & hok & (rows[:, 1] >= F), f"forehead >= {F * 1e3:.0f} mm")
        res[(cap, 0)] = frontier(base & hok, "no forehead rule, head >= 3 mm")
        res[(cap, -1)] = frontier(base, "no head rule at all")

    for cap_label, cap in (("ankle |q| <= 1.25", STALL), ("ankle |q| <= 1.36", 1.36)):
        say()
        say(f"Largest forehead clearance with the beak at or under a given height, head >= 3 mm, {cap_label}:")
        for B in BEAK_T:
            cand = sorted((r for r in best_fore[B] if r[4] <= cap + 1e-9), key=lambda r: -r[0])
            nself = 0
            for fo, b, h, k, a, nq, hq, th, rr in cand[:400]:
                pose = {**leg_pose(h, k, a, rr), "neck_pitch": nq, "head_pitch": hq}
                if self_contacts(pose, pitch_quat(th)):
                    nself += 1
                    continue
                r = full_eval(pose, pitch_quat(th))
                say(f"  beak <= {B * 1e3:.1f} mm: hip {h:+.3f} knee {k:+.3f} ankle {a:+.3f} hip_roll {rr:+.3f} neck "
                    f"{nq:+.3f} head {hq:+.3f} ({nself} skipped for self-contact) | {fmt(r)}")
                break
            else:
                say(f"  beak <= {B * 1e3:.1f} mm: none")

    say()
    say("Reference poses (direct kinematics, all joints as given):")
    r = full_eval(held)
    say(f"  groundpick61 held pose (feet flat): {fmt(r)}")
    # logged robot bend hold, pose_replay method
    t00, row = None, None
    with open(LOG) as fh_:
        for line in fh_:
            try:
                rr = json.loads(line)
            except ValueError:
                continue
            t00 = rr["t"] if t00 is None else t00
            if rr["t"] - t00 >= LOG_T:
                row = rr
                break
    Q = ["right_ankle", "right_knee", "right_hip_pitch", "right_hip_roll", "right_hip_yaw", "left_ankle", "left_knee",
         "left_hip_pitch", "left_hip_roll", "left_hip_yaw", "head_pitch", "neck_pitch", "head_yaw", "head_roll"]
    gb = np.array(row["gb"], float)
    gb /= np.linalg.norm(gb)
    axis = np.cross(gb, np.array([0, 0, -1.0]))
    s_, c_ = np.linalg.norm(axis), float(np.dot(gb, np.array([0, 0, -1.0])))
    quat = np.zeros(4)
    mujoco.mju_axisAngle2Quat(quat, axis / s_, np.arctan2(s_, c_))
    lp = dict(home)
    lp.update(dict(zip(Q, row["q"])))
    r = full_eval(lp, quat)
    say(f"  robot log {LOG.name} at {LOG_T} s (mode {row.get('mode')}, IMU attitude): {fmt(r)}")
    say(f"    joints: " + " ".join(f"{n} {v:+.2f}" for n, v in zip(Q, row["q"]) if "yaw" not in n and "roll" not in n))
    say()
    say(f"Sanity {'PASS' if ok else 'FAIL'}; total {time.time() - t0:.0f} s")
    (HERE / "bend_pose_search.txt").write_text("\n".join(OUT) + "\n")


if __name__ == "__main__":
    main()
