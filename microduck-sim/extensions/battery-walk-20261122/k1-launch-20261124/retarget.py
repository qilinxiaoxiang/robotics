"""Kinematic retarget of the sit-stand targets (HOME + STAND_Z, SIT keyframe + SIT_Z) from Pollen's 737 g body to the
current 918 g body. MuJoCo forward kinematics only (no simulation step, no mjlab), seconds on a laptop. Writes
retarget.json beside this file; retarget.txt is written by hand from it.

Method (bend_statics.py's): feet flat (the body is turned so the left foot has its HOME orientation), heel and toe =
rearmost / foremost world-x of the sole points within 3 mm of the lowest point of the *foot_collision geoms of both
feet, COM = mass-weighted body COM of the whole robot. Trunk pitch = rotation of the root (trunk_base) about world y
needed to put the feet flat, relative to HOME's root orientation, positive = nose down (forward; checked below against
the trunk x axis and the heel-to-toe direction, and against skill_reads.py's pitch = asin(projected_gravity_b[0])).
Trunk z = root (trunk_base origin) height above the lowest sole point, the quantity the env's posture_height reads
(root_link_pos_w z); with the feet flat on the floor.
Sagittal offsets (target_poses.txt 11-14): ankle o: right_ankle -= o, left_ankle += o; hip h: right_hip_pitch += h,
left_hip_pitch -= h. Knee unchanged by the correction.
(iii) For each pose on the 918 g body, every (o, h) with COM-to-heel equal to Pollen's value for the same pose (h on a
0.0025 rad grid in [-0.4, 0.4], o solved by bisection), keeping the one with the smallest |trunk pitch change|; ties
(within 0.05 deg) broken by the smaller |o| + |h|. Pure-ankle (h = 0) and pure-hip (o = 0) solutions are listed too.
Ankle range: the env applies the heel stop |ankle| <= 1.36 rad (apply_masses.ANKLE_HEEL_STOP_RAD); results are checked.
"""
import json
import sys
from pathlib import Path

import mujoco
import numpy as np

SIM = Path("/Users/xiangzheng/code/robotics/microduck-sim")
sys.path.insert(0, str(SIM / "microduck_rl/cmu/model"))
import apply_masses as am  # noqa: E402

HERE = Path(__file__).resolve().parent
SIT = {"left_hip_roll": 0.0, "left_hip_pitch": -0.4079, "left_knee": 1.35, "left_ankle": 0.0,
       "right_hip_roll": 0.0, "right_hip_pitch": 0.4079, "right_knee": -1.35, "right_ankle": 0.0}
LEGS = ("left_hip_pitch", "left_knee", "left_ankle", "right_hip_pitch", "right_knee", "right_ankle")


class Body:
    def __init__(self, variant):
        spec, _ = am.build_scene(variant)
        self.m = m = am._compile(spec)
        self.d = d = mujoco.MjData(m)
        am.home_qpos(m, d)
        self.jn = [m.joint(i).name.split("/")[-1] for i in range(m.njnt)]
        self.hinge = [i for i in range(m.njnt) if m.jnt_type[i] == mujoco.mjtJoint.mjJNT_HINGE]
        self.qa = m.jnt_qposadr
        self.home = {self.jn[i]: float(d.qpos[self.qa[i]]) for i in self.hinge}
        self.root = next(i for i in range(m.njnt) if m.jnt_type[i] == mujoco.mjtJoint.mjJNT_FREE)
        self.rootb = m.jnt_bodyid[self.root]
        self.foot = m.jnt_bodyid[next(i for i in self.hinge if self.jn[i] == "left_ankle")]
        self.feet_g = [g for g in range(m.ngeom) if (m.geom(g).name or "").endswith("foot_collision")]
        self.mass = float(m.body_mass.sum())
        self._place(self.home)
        self.flat = d.xquat[self.foot].copy()

    def _place(self, pose, quat=(1, 0, 0, 0)):
        m, d = self.m, self.d
        d.qpos[:] = m.qpos0
        d.qpos[self.qa[self.root]:self.qa[self.root] + 3] = (0, 0, 0.3)
        d.qpos[self.qa[self.root] + 3:self.qa[self.root] + 7] = quat
        for i in self.hinge:
            if self.jn[i] in pose:
                d.qpos[self.qa[i]] = pose[self.jn[i]]
        mujoco.mj_kinematics(self.m, self.d)

    def measure(self, pose):
        from bend_statics import geom_points
        full = dict(self.home, **pose)
        self._place(full)
        qf = self.d.xquat[self.foot].copy()
        t = np.zeros(4)
        mujoco.mju_mulQuat(t, self.flat, np.array([qf[0], -qf[1], -qf[2], -qf[3]]))
        self._place(full, t)
        d, m = self.d, self.m
        pts = np.vstack([geom_points(m, d, g) for g in self.feet_g])
        lo = pts[:, 2].min()
        low = pts[pts[:, 2] < lo + 0.003]
        heel, toe = low[:, 0].min(), low[:, 0].max()
        com = (m.body_mass[1:, None] * d.xipos[1:]).sum(0) / m.body_mass[1:].sum()
        R = d.xmat[self.rootb].reshape(3, 3)
        g_b = R.T @ np.array([0, 0, -1.0])
        pitch_g = float(np.degrees(np.arcsin(np.clip(g_b[0], -1, 1))))  # skill_reads.py's definition
        return dict(com_heel_mm=(com[0] - heel) * 1e3, toe_com_mm=(toe - com[0]) * 1e3, foot_mm=(toe - heel) * 1e3,
                    trunk_pitch_deg=pitch_g, trunk_z_m=float(d.xpos[self.rootb][2] - lo),
                    trunk_x_axis=R[:, 0].round(4).tolist())


    def seated(self, pose, lo_deg=-40.0, hi_deg=40.0, step=0.25):
        """Rigid-body rest of a seated pose on the floor (feet NOT forced flat). The trunk is rolled about world y
        (pitch > 0 nose down); for each pitch the support is every robot geom point (all meshes: the sit-stand env
        uses FULL_COLLISION) within 3 mm of the lowest point. Rest = the pitch whose support contains the COM with the
        widest smaller margin. Tip-back pitch = going backward from the rest, the first pitch where the support centre
        is no longer behind the COM's x... i.e. where the support straddles or passes the COM (the body would roll on
        backward from there). Returns margins relative to the COM in mm (rear < 0 < front when stable)."""
        from bend_statics import geom_points
        m, d = self.m, self.d
        if not hasattr(self, "_hull"):  # convex-hull vertices per mesh geom (same lowest point, far fewer vertices)
            from scipy.spatial import ConvexHull
            self._hull = {}
            for g in range(m.ngeom):
                if m.geom_bodyid[g] >= 1 and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
                    mid = m.geom_dataid[g]
                    v = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid] + m.mesh_vertnum[mid]]
                    self._hull[g] = v[ConvexHull(v).vertices] if len(v) > 4 else v

        def pts_all():
            out = []
            for g in range(m.ngeom):
                if m.geom_bodyid[g] < 1:
                    continue
                if g in self._hull:
                    out.append(d.geom_xpos[g] + self._hull[g] @ d.geom_xmat[g].reshape(3, 3).T)
                else:
                    out.append(geom_points(m, d, g))
            return np.vstack(out)

        full = dict(self.home, **pose)
        rows = []
        for th in np.arange(lo_deg, hi_deg + 1e-9, step):
            q = np.zeros(4)
            mujoco.mju_axisAngle2Quat(q, np.array([0, 1.0, 0]), np.radians(th))
            self._place(full, q)
            P = pts_all()
            lo = P[:, 2].min()
            S = P[P[:, 2] < lo + 0.003]
            com = (m.body_mass[1:, None] * d.xipos[1:]).sum(0) / m.body_mass[1:].sum()
            rows.append(dict(pitch=float(th), rear=(S[:, 0].min() - com[0]) * 1e3, front=(S[:, 0].max() - com[0]) * 1e3,
                             z=float(d.xpos[self.rootb][2] - lo), com_h=float(com[2] - lo)))
        ok = [r for r in rows if r["rear"] <= 0 <= r["front"]]
        rest = max(ok, key=lambda r: min(-r["rear"], r["front"]))
        i = rows.index(rest)
        tip = None
        # walk backward from the rest through the single-region (rear) contact; the tip is where that contact's
        # front edge reaches the COM x (equilibrium on the thigh/butt curve, unstable beyond it)
        j = i - 1
        while j >= 0 and rows[j]["front"] >= 0:  # still a two-sided support next to the rest
            j -= 1
        while j >= 0 and rows[j]["front"] < 0:
            j -= 1
        if j >= 0:
            tip = rows[j]["pitch"]
        return dict(rest_pitch_deg=rest["pitch"], com_rear_mm=-rest["rear"], com_front_mm=rest["front"],
                    trunk_z_m=rest["z"], com_height_m=rest["com_h"], tip_back_pitch_deg=tip,
                    tip_back_margin_deg=None if tip is None else rest["pitch"] - tip)


def solve_seated(body, pose, target, h_grid=np.round(np.arange(-0.3, 0.3001, 0.02), 3),
                 o_grid=np.round(np.arange(-0.4, 0.4001, 0.04), 3)):
    """Seated retarget: for each h on the grid, o where COM-to-rear-support at rest crosses the target (coarse o scan,
    then bisection, 0.5 deg pitch scan); keep those within 1 mm of the target, then the smallest |rest pitch change|,
    ties (0.25 deg) by the smaller |o| + |h|."""
    S = lambda o, h: body.seated(offset(pose, float(o), float(h)), -30, 30, 0.5)  # noqa: E731
    base = body.seated(pose, -30, 30, 0.5)
    cands = []
    for h in h_grid:
        vals = [S(o, h)["com_rear_mm"] - target for o in o_grid]
        for i in range(len(o_grid) - 1):
            if vals[i] * vals[i + 1] > 0:
                continue
            lo, hi, a = float(o_grid[i]), float(o_grid[i + 1]), vals[i]
            for _ in range(6):
                mid = 0.5 * (lo + hi)
                v = S(mid, h)["com_rear_mm"] - target
                if a * v <= 0:
                    hi = mid
                else:
                    lo, a = mid, v
            o = round(0.5 * (lo + hi), 4)
            r = S(o, h)
            if abs(r["com_rear_mm"] - target) <= 1.0:
                cands.append(dict(o=o, h=float(h), dpitch=r["rest_pitch_deg"] - base["rest_pitch_deg"], **r))
    best = min(cands, key=lambda s: (round(abs(s["dpitch"]) / 0.25), abs(s["o"]) + abs(s["h"]))) if cands else None
    fine = body.seated(offset(pose, best["o"], best["h"])) if best else None
    return dict(base=body.seated(pose), target_com_rear_mm=target, best=best, best_fine=fine, n_solutions=len(cands),
                pose=offset(pose, best["o"], best["h"]) if best else None)


def offset(pose, o, h):
    p = dict(pose)
    p["right_ankle"] -= o
    p["left_ankle"] += o
    p["right_hip_pitch"] += h
    p["left_hip_pitch"] -= h
    return p


def solve(body, pose, target):
    base = body.measure(pose)
    f = lambda o, h: body.measure(offset(pose, o, h))["com_heel_mm"] - target  # noqa: E731

    def root_o(h, lo=-0.6, hi=0.6):
        a, b = f(lo, h), f(hi, h)
        if a * b > 0:
            return None
        for _ in range(40):
            mid = 0.5 * (lo + hi)
            v = f(mid, h)
            if a * v <= 0:
                hi, b = mid, v
            else:
                lo, a = mid, v
        return 0.5 * (lo + hi)

    sols = []
    for h in np.round(np.arange(-0.4, 0.4001, 0.0025), 4):
        o = root_o(float(h))
        if o is None:
            continue
        r = body.measure(offset(pose, o, float(h)))
        sols.append(dict(o=round(o, 4), h=float(h), dpitch=r["trunk_pitch_deg"] - base["trunk_pitch_deg"], **r))
    best = min(sols, key=lambda s: (round(abs(s["dpitch"]) / 0.05), abs(s["o"]) + abs(s["h"])))
    pure_ankle = next((s for s in sols if s["h"] == 0.0), None)
    # pure hip: o = 0, solve h by bisection
    g = lambda h: body.measure(offset(pose, 0.0, h))["com_heel_mm"] - target  # noqa: E731
    lo, hi = -0.6, 0.6
    pure_hip = None
    if g(lo) * g(hi) <= 0:
        a = g(lo)
        for _ in range(40):
            mid = 0.5 * (lo + hi)
            v = g(mid)
            if a * v <= 0:
                hi = mid
            else:
                lo, a = mid, v
        h = 0.5 * (lo + hi)
        r = body.measure(offset(pose, 0.0, h))
        pure_hip = dict(o=0.0, h=round(h, 4), dpitch=r["trunk_pitch_deg"] - base["trunk_pitch_deg"], **r)
    return dict(base=base, target_com_heel_mm=target, best=best, pure_ankle=pure_ankle, pure_hip=pure_hip,
                n_solutions=len(sols), pose=offset(pose, best["o"], best["h"]))


def main():
    dig = json.loads((HERE / "reads-e/sit_digest.json").read_text())
    ours, pol = Body("current"), Body("official")
    home = {k: ours.home[k] for k in LEGS}
    assert all(abs(ours.home[k] - pol.home[k]) < 1e-6 for k in ours.home), "HOME differs between bodies"
    sitp = {k: SIT[k] for k in SIT}
    out = dict(bodies=dict(ours=dict(variant=am.resolve_variant("current"), mass_g=round(ours.mass * 1e3, 1)),
                           pollen=dict(variant="official", mass_g=round(pol.mass * 1e3, 1))))
    # sign check: trunk x axis at HOME (flat) points toward the toes (+x world) and a nose-down offset gives pitch > 0
    h0 = ours.measure({})
    out["sign_check"] = dict(trunk_x_axis_at_home=h0["trunk_x_axis"],
                             heel_to_toe="+x world (heel = min x, toe = max x of the sole points)",
                             pitch_with_ankle_o_minus_0p1=round(ours.measure(offset(home, -0.1, 0))["trunk_pitch_deg"], 2),
                             note="target_poses.txt: negative o tilts the body forward; pitch > 0 here = forward")
    rows = {}
    for nm, b in (("pollen", pol), ("ours", ours)):
        rows[f"HOME {nm}"] = b.measure({})
        rows[f"SIT {nm}"] = b.measure(sitp)
    for tag in ("sit_s1", "sit_s2"):
        dg = dig[tag]
        sj = {k: dg["seated_hold"]["joints"][k] for k in LEGS}
        rows[f"{tag} seated median (ours)"] = dict(ours.measure(dict(sj, left_hip_roll=0.0, right_hip_roll=0.0)),
                                                   measured_pitch_deg=dg["seated_hold"]["pitch_deg"],
                                                   measured_z_m=dg["seated_hold"]["z_m"])
        qj = {k: dg["quiet_stand_initial"]["joints"][k] for k in LEGS}
        rows[f"{tag} standing median (ours)"] = dict(ours.measure(qj),
                                                     measured_pitch_deg=dg["quiet_stand_initial"]["pitch_deg"],
                                                     measured_z_m=dg["quiet_stand_initial"]["z_m"])
    # HOME back-tip angle about the heel (feet flat): atan(COM-to-heel / COM height)
    for nm, b in (("pollen", pol), ("ours", ours)):
        r = rows[f"HOME {nm}"]
        b.measure({})
        com = (b.m.body_mass[1:, None] * b.d.xipos[1:]).sum(0) / b.m.body_mass[1:].sum()
        r["com_height_m"] = float(com[2] - (b.d.xpos[b.rootb][2] - r["trunk_z_m"]))
        r["tip_back_deg"] = float(np.degrees(np.arctan2(r["com_heel_mm"] * 1e-3, r["com_height_m"])))
    seat = {}
    for nm, b in (("pollen", pol), ("ours", ours)):
        seat[f"SIT {nm}"] = b.seated(sitp)
    for tag in ("sit_s1", "sit_s2"):
        sj = {k: dig[tag]["seated_hold"]["joints"][k] for k in LEGS}
        seat[f"{tag} seated median (ours)"] = dict(ours.seated(dict(sj, left_hip_roll=0.0, right_hip_roll=0.0)),
                                                   measured_pitch_deg=dig[tag]["seated_hold"]["pitch_deg"],
                                                   measured_z_m=dig[tag]["seated_hold"]["z_m"])
    out["rows"] = rows
    out["seated_rows"] = seat
    out["retarget"] = dict(
        HOME=solve(ours, home, rows["HOME pollen"]["com_heel_mm"]),
        SIT_feet_flat_not_physical=solve(ours, dict(home, **sitp), rows["SIT pollen"]["com_heel_mm"]),
        SIT_seated=solve_seated(ours, dict(home, **sitp), seat["SIT pollen"]["com_rear_mm"]))
    for k, v in out["retarget"].items():
        v["ankle_within_heel_stop"] = all(abs(v["pose"][j]) <= am.ANKLE_HEEL_STOP_RAD for j in ("left_ankle", "right_ankle"))
    conv = lambda o: o.item() if hasattr(o, "item") else str(o)  # noqa: E731
    out = json.loads(json.dumps(out, default=conv))
    (HERE / "retarget.json").write_text(json.dumps(out, indent=1))
    print(json.dumps(out["sign_check"]))
    for k, r in rows.items():
        extra = f"  (sim median pitch {r['measured_pitch_deg']:+.1f}, z {r['measured_z_m']:.4f})" if "measured_pitch_deg" in r else ""
        print(f"{k:34s} heel {r['com_heel_mm']:+6.1f} toe {r['toe_com_mm']:+6.1f} pitch {r['trunk_pitch_deg']:+6.2f}"
              f" z {r['trunk_z_m']:.4f}{extra}")
    for k in ("HOME pollen", "HOME ours"):
        print(k, "tip back deg", round(rows[k]["tip_back_deg"], 2), "com height", round(rows[k]["com_height_m"], 4))
    for k, r in seat.items():
        print(f"{k:34s} SEATED rest pitch {r['rest_pitch_deg']:+.2f} com-rear {r['com_rear_mm']:+.1f} "
              f"com-front {r['com_front_mm']:+.1f} z {r['trunk_z_m']:.4f} tip-back pitch {r['tip_back_pitch_deg']} "
              f"margin {r['tip_back_margin_deg']}" + (f" (sim {r['measured_pitch_deg']:+.1f}, z {r['measured_z_m']})"
                                                      if "measured_z_m" in r else ""))
    s = out["retarget"]["SIT_seated"]
    print("SIT_seated best", {k: s["best"][k] for k in ("o", "h", "dpitch")} if s["best"] else None, "fine", s["best_fine"],
          "n", s["n_solutions"])
    print("SIT_seated pose", {j: round(x, 4) for j, x in s["pose"].items() if j in LEGS} if s["pose"] else None)
    for k, v in out["retarget"].items():
        if k == "SIT_seated":
            continue
        for lab in ("best", "pure_ankle", "pure_hip"):
            s = v[lab]
            if s:
                print(f"{k} {lab:10s} o {s['o']:+.4f} h {s['h']:+.4f} heel {s['com_heel_mm']:+.1f} toe {s['toe_com_mm']:+.1f}"
                      f" pitch {s['trunk_pitch_deg']:+.2f} (d {s['dpitch']:+.2f}) z {s['trunk_z_m']:.4f}")
        print(k, "pose", {j: round(x, 4) for j, x in v["pose"].items() if j in LEGS}, "heel stop ok",
              v["ankle_within_heel_stop"], "solutions", v["n_solutions"])


if __name__ == "__main__":
    main()
