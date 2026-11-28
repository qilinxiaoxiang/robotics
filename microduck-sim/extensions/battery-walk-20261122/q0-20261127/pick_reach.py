"""Static beak reach on the 918 g body, kinematics only (no stepping, no training): how far in front of and beside the
feet can the beak tip be put at floor-ball height with both feet flat and the whole-robot COM inside the measured real
tip band? Answers how wide a pick window a feet-still pick policy can be trained for, against approach.py's real stops
(approach_stops_20261127.json: x 0.113-0.176, y -0.06..+0.03; trained spot x 0.087).

Solver, not sampling: for each target tip position, scipy least_squares (penalty form, random restarts, joints inside
body.ranges) finds a pose of right hip pitch, knee, ankle (left leg mirrored by pose_from_right), neck pitch, head pitch
(+ head yaw for lateral targets) that puts the mouth_tip site on the target with COM 9.25..25.5 mm ahead of the heel
and forehead >= 5 mm; feasible solutions are then polished with SLSQP toward COM 17.4 mm (band middle).
Where a target is infeasible, a second SLSQP gives the lowest tip height reachable at that x under the same constraints.

Reuses bend-feasibility-20261124/bend_feasibility.py (Body: feet-flat placement, heel/toe patch, COM, forehead height).
Run: ~/.venvs/microduck-dyn/bin/python pick_reach.py     (writes pick_reach.txt beside this file)
"""
import sys
import time
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares, minimize

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "bend-feasibility-20261124"))
import bend_feasibility as bf  # noqa: E402
from bend_feasibility import STAND_POSE_20261122  # noqa: E402

MARGIN = 3.0  # mm kept inside the real band on both sides
COM_LO, COM_HI = bf.REAL_BACK + MARGIN, bf.REAL_FWD - MARGIN  # 9.25 .. 25.5 mm ahead of the heel
COM_MID = (bf.REAL_BACK + bf.REAL_FWD) / 2  # 17.4 mm
FORE_MIN = 5.0  # mm forehead above the floor
SPOT_X = 87.0  # mm, the trained spot in the foot frame (heel = 0 assumed)
XS = list(range(60, 201, 10))
ZS = (8.0, 20.0)
YS = (-60, -40, -20, 0, 20, 40, 60)
RESTARTS = 8
TOL_TIP, TOL_C = 1.0, 0.1  # mm: tip within 1 mm of target, constraints violated by at most 0.1 mm
# Body.measure levels the LEFT sole only; the mirrored right sole then sits off the floor by flat_mm (model asymmetry).
# Without a cap the solver found folded-over poses (trunk pitch 145-167 deg, right sole 14-15 mm up) that "reach".
RL_MAX = 3.5  # mm, right sole height above the left one
PITCH_MAX = 90.0  # deg trunk pitch, excludes folded-over poses
JOINTS = ("right_hip_pitch", "right_knee", "right_ankle", "neck_pitch", "head_pitch", "head_yaw")
NEVAL = [0]


def seed(s, nq):
    """a start pose of length nq (head yaw 0 appended to a 5-joint pose)."""
    s = np.asarray(s, float)
    return np.r_[s, np.zeros(max(0, nq - len(s)))][:nq]


class Reach:
    def __init__(self, body):
        self.b = body
        m = body.m
        self.sid = next(i for i in range(m.nsite) if (m.site(i).name or "").endswith("mouth_tip"))
        self.lo = np.array([body.ranges[j][0] for j in JOINTS])
        self.hi = np.array([body.ranges[j][1] for j in JOINTS])
        self.cache = {}

    def pose(self, q):
        p = bf.pose_from_right(*q[:5])
        p["head_yaw"] = q[5] if len(q) > 5 else 0.0
        return p

    def ev(self, q):
        """mm: tip x ahead of heel, tip y from the feet midline, tip z above floor; COM, forehead, pitch."""
        key = tuple(np.round(np.asarray(q, float), 12))
        if key in self.cache:
            return self.cache[key]
        if len(self.cache) > 20000:
            self.cache.clear()
        e = self.cache[key] = self._ev(q)
        return e

    def _ev(self, q):
        NEVAL[0] += 1
        b, m, d = self.b, self.b.m, self.b.d
        ms = b.measure(self.pose(q))
        pts = np.vstack([bf.geom_points(m, d, g) for g in b.feet])
        z0 = pts[:, 2].min()
        low = pts[pts[:, 2] < z0 + 0.003]
        # midline = mean of the two soles' y centres (each foot on its own: the low patch can hold one foot only)
        mid = np.mean([np.ptp(q := bf.geom_points(m, d, g)[:, 1]) / 2 + q.min() for g in b.feet])
        p = d.site_xpos[self.sid]
        return dict(x=(p[0] - low[:, 0].min()) * 1e3, y=(p[1] - mid) * 1e3, z=(p[2] - z0) * 1e3,
                    com=ms["heel_mm"], fore=ms["fore_mm"], pitch=ms["pitch"], rl=ms["flat_mm"])

    @staticmethod
    def gaps(e):
        """inequality margins, all >= 0 when feasible (mm, deg)."""
        return [e["com"] - COM_LO, COM_HI - e["com"], e["fore"] - FORE_MIN, RL_MAX - abs(e["rl"]), PITCH_MAX - e["pitch"]]

    def viol(self, e):
        return max(0.0, *(-g for g in self.gaps(e)))

    def cons(self, keys=(), tgt=()):
        c = [{"type": "eq", "fun": (lambda qq, k=k, t=t: self.ev(qq)[k] - t)} for k, t in zip(keys, tgt)]
        c += [{"type": "ineq", "fun": (lambda qq, i=i: self.gaps(self.ev(qq))[i])} for i in range(5)]
        return c

    def _res(self, q, tgt, keys, w_mid):
        e = self.ev(q)
        r = [e[k] - t for k, t in zip(keys, tgt)]
        r += [max(0.0, -g) for g in self.gaps(e)]
        r.append(w_mid * (e["com"] - COM_MID))
        return np.array(r)

    def extreme(self, key, sign, keys, tgt, nq, rng, seeds=(), nrand=4):
        """SLSQP: minimise sign * tip[key] with tip[keys] = tgt under all constraints; best feasible (q, e) or None."""
        lo, hi = self.lo[:nq], self.hi[:nq]
        starts = [seed(s, nq) for s in seeds] + [rng.uniform(lo, hi) for _ in range(nrand)]
        best = None
        for q0 in starts:
            q0 = np.clip(q0, lo + 1e-6, hi - 1e-6)
            s = minimize(lambda qq: sign * self.ev(qq)[key], q0, method="SLSQP", bounds=list(zip(lo, hi)),
                         constraints=self.cons(keys, tgt), options=dict(maxiter=60, ftol=1e-3, eps=1e-4))
            e = self.ev(s.x)
            if any(abs(e[k] - t) > TOL_TIP for k, t in zip(keys, tgt)) or self.viol(e) > TOL_C:
                continue
            if best is None or sign * e[key] < sign * best[1][key]:
                best = (s.x, e)
        return best

    def solve(self, tgt, keys, nq, rng, seeds=()):
        """best feasible pose (COM nearest the band middle) for tip[keys] = tgt, or None plus the closest attempt."""
        lo, hi = self.lo[:nq], self.hi[:nq]
        starts = [seed(s, nq) for s in seeds] + [rng.uniform(lo, hi) for _ in range(RESTARTS)]
        best, closest = None, None
        for q0 in starts:
            q0 = np.clip(q0, lo + 1e-6, hi - 1e-6)
            r = least_squares(self._res, q0, bounds=(lo, hi), args=(tgt, keys, 0.02), diff_step=1e-4,
                              xtol=1e-6, ftol=1e-6, max_nfev=120)
            q = r.x
            e = self.ev(q)
            err = max(abs(e[k] - t) for k, t in zip(keys, tgt))
            score = err + self.viol(e)
            if closest is None or score < closest[0]:
                closest = (score, q, e)
            if err > TOL_TIP or self.viol(e) > TOL_C:
                continue
            # polish toward the band middle with the tip held on target
            s = minimize(lambda qq: (self.ev(qq)["com"] - COM_MID) ** 2, q, method="SLSQP", bounds=list(zip(lo, hi)),
                         constraints=self.cons(keys, tgt), options=dict(maxiter=40, ftol=1e-4, eps=1e-4))
            q2, e2 = s.x, self.ev(s.x)
            err2 = max(abs(e2[k] - t) for k, t in zip(keys, tgt))
            if err2 > TOL_TIP or self.viol(e2) > TOL_C:
                q2, e2 = q, e
            if best is None or abs(e2["com"] - COM_MID) < abs(best[1]["com"] - COM_MID):
                best = (q2, e2)
        return best, closest

    def binding(self, q, e):
        act = []
        if e["com"] - COM_LO < 0.5:
            act.append("COM back limit")
        if COM_HI - e["com"] < 0.5:
            act.append("COM front limit")
        if e["fore"] - FORE_MIN < 0.5:
            act.append("forehead")
        if RL_MAX - abs(e["rl"]) < 0.3:
            act.append("right sole lift")
        if PITCH_MAX - e["pitch"] < 1:
            act.append("pitch cap")
        for j, v, lo, hi in zip(JOINTS, q, self.lo, self.hi):
            if v - lo < 0.01 or hi - v < 0.01:
                act.append(f"{j} at {'min' if v - lo < 0.01 else 'max'}")
        return ", ".join(act) or "none active"


def fmt_pose(q):
    s = f"hip {q[0]:+.3f} knee {q[1]:+.3f} ankle {q[2]:+.3f} neck {q[3]:+.3f} head {q[4]:+.3f}"
    return s + (f" yaw {q[5]:+.3f}" if len(q) > 5 else "")


def fmt_e(e):
    return (f"tip ({e['x']:.1f}, {e['y']:+.1f}, {e['z']:.1f}) COM {e['com']:.1f} pitch {e['pitch']:+.1f} "
            f"forehead {e['fore']:.1f} R-L sole z {e['rl']:+.1f}")


def main():
    t0 = time.time()
    body = bf.Body("battery-v2m5-w918-20261123")
    R = Reach(body)
    rng = np.random.default_rng(0)
    qA = np.array([bf.POSE_A[j] for j in JOINTS[:5]] + [0.0])
    out = [f"pick_reach.py, 918 g body ({body.mass_g:.1f} g), solver (least_squares + SLSQP, {RESTARTS} random restarts "
           f"plus warm starts per target). Feet flat (Body.measure). COM {COM_LO}..{COM_HI} mm ahead of the heel (real "
           f"tip band {bf.REAL_BACK}..{bf.REAL_FWD} with {MARGIN} mm kept), forehead >= {FORE_MIN} mm, tip within "
           f"{TOL_TIP} mm of target. x = mm ahead of the model heel (foot-frame x with heel = 0, assumption); y = mm from "
           f"the midline of the two foot contact patches; z = mm above the floor. Joints in rad, right-side sign, left leg "
           f"mirrored; hip roll/yaw and head roll stay at NEUTRAL.",
           "joint ranges (rad): " + ", ".join(f"{j} {lo:+.2f}..{hi:+.2f}" for j, lo, hi in zip(JOINTS, R.lo, R.hi)),
           "", "Anchors"]
    eA = R.ev(qA)
    out.append(f"  pose A: {fmt_e(eA)}  (your measurement: 107.3 ahead, 42.8 high, COM 16.3)")
    S = dict(STAND_POSE_20261122)
    qS = np.array([S.get(j, 0.0) for j in JOINTS])
    eS = R.ev(qS)
    sym = all(abs(S.get("left_" + k, 0) + S.get("right_" + k, 0)) < 1e-9 for k in ("hip_pitch", "knee", "ankle"))
    out.append(f"  stand (STAND_POSE_20261122 right side, mirrored{'' if sym else '; NOTE the stand pose is not exactly mirrored'}): "
               f"{fmt_e(eS)}")

    seeds = [qA]
    fwd = {}
    gridq = {}
    lowz = {}
    for z in ZS:
        out += ["", f"Forward reach, tip z = {z:.0f} mm, head yaw 0, tip y left free and reported (with yaw 0 the 5 "
                    f"sagittal joints cannot steer y; y = 0 with head yaw is the y 0 row of the lateral tables)"]
        warm = list(seeds)
        for x in XS:
            best, closest = R.solve((x, z), ("x", "z"), 5, rng, warm)
            if best:
                q, e = best
                fwd.setdefault(z, []).append(x)
                gridq.setdefault(z, []).append(q)
                warm = [q] + seeds
                out.append(f"  x {x:3d} ({x / 1e3:.3f} m) YES  {fmt_pose(q)}  {fmt_e(e)}  active: {R.binding(q, e)}")
            else:
                sc, q, e = closest
                out.append(f"  x {x:3d} ({x / 1e3:.3f} m) no   closest: {fmt_pose(q)}  {fmt_e(e)}  miss {sc:.1f} mm; "
                           f"active: {R.binding(q, e)}")
    out += ["", "Continuous forward limits (SLSQP max / min tip x at the given z, y free, yaw 0, seeded from the grid)"]
    lim = {}
    for z in ZS:
        sd = gridq.get(z, []) + [qA]
        hi_ = R.extreme("x", -1, ("z",), (z,), 5, rng, sd)
        lo_ = R.extreme("x", +1, ("z",), (z,), 5, rng, sd)
        lim[z] = (lo_[1]["x"] if lo_ else None, hi_[1]["x"] if hi_ else None)
        for lab, r_ in (("max x", hi_), ("min x", lo_)):
            if r_:
                out.append(f"  z {z:.0f}: {lab} {r_[1]['x']:6.1f} mm  {fmt_pose(r_[0])}  {fmt_e(r_[1])}  active: "
                           f"{R.binding(*r_)}")
            else:
                out.append(f"  z {z:.0f}: {lab} none found")
    out += ["", "Lowest tip height reachable per x (y free, yaw 0; same constraints)"]
    for x in XS:
        lb = R.extreme("z", +1, ("x",), (float(x),), 5, rng, [qA], nrand=RESTARTS)
        if lb:
            q, e = lb
            lowz[x] = e["z"]
            out.append(f"  x {x:3d}: z min {e['z']:6.1f} mm  {fmt_pose(q)}  {fmt_e(e)}  active: {R.binding(q, e)}")
        else:
            out.append(f"  x {x:3d}: no pose with the tip at this x under the constraints")

    lat = {}
    for z in ZS:
        if z not in fwd:
            continue
        xmax = int(np.floor(lim[z][1])) if lim[z][1] else max(fwd[z])
        for x in sorted({xmax - 20, int(SPOT_X)}):
            out += ["", f"Lateral reach at x = {x} mm, z = {z:.0f} mm, head yaw free (no hip roll/yaw)"]
            sd = [qA] + gridq.get(z, [])[:3]
            y0, _ = R.solve((x, 0.0, z), ("x", "y", "z"), 6, rng, sd)
            if y0:
                sd = [y0[0]] + sd
            for sgn, lab in ((-1, "max +y (left)"), (+1, "max -y (right)")):
                r_ = R.extreme("y", sgn, ("x", "z"), (float(x), z), 6, rng, sd)
                if r_:
                    lat.setdefault((z, x), {})[lab] = r_[1]["y"]
                    out.append(f"  {lab}: y {r_[1]['y']:+6.1f} mm  {fmt_pose(r_[0])}  {fmt_e(r_[1])}  active: "
                               f"{R.binding(*r_)}")
                else:
                    out.append(f"  {lab}: none found")
            for y in YS:
                best, closest = R.solve((x, float(y), z), ("x", "y", "z"), 6, rng, sd)
                if best:
                    q, e = best
                    out.append(f"  y {y:+3d} YES  {fmt_pose(q)}  {fmt_e(e)}  active: {R.binding(q, e)}")
                else:
                    sc, q, e = closest
                    out.append(f"  y {y:+3d} no   closest: {fmt_pose(q)}  {fmt_e(e)}  miss {sc:.1f} mm; active: "
                               f"{R.binding(q, e)}")

    dt = time.time() - t0
    out += ["", "Reading"]
    for z in ZS:
        xs = fwd.get(z, [])
        a, b_ = lim.get(z, (None, None))
        cont = f"continuous {a:.0f}..{b_:.0f} mm" if a is not None and b_ is not None else "continuous n/a"
        out.append(f"  z {z:.0f} mm: grid-feasible x " + (f"{min(xs)}..{max(xs)} mm" if xs else "none") + f", {cont}; "
                   "lateral " + "; ".join(f"at x {x}: y " + " / ".join(f"{k} {v:+.0f}" for k, v in d_.items())
                                          for (zz, x), d_ in sorted(lat.items()) if zz == z))
    out.append("  Static only (no momentum, servo sag, contact or ball); a pose here is necessary for a feet-still pick, "
               "not sufficient. Real stops: x 0.113..0.176 m, y -0.06..+0.03 m.")
    out.append(f"run time {dt:.0f} s, {NEVAL[0]} kinematic evaluations")
    text = "\n".join(out) + "\n"
    (HERE / "pick_reach.txt").write_text(text)
    print(text)


if __name__ == "__main__":
    main()
