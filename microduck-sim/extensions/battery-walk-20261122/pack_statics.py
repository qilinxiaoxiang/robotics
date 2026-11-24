"""Static leg joint torques of the robot carrying the flight pack at fixed pack fractions, on paper from the model:
inverse dynamics at zero velocity and zero acceleration, no simulation step.

Body at fraction f: the bodies the pack changes get mass and first moment (m * ipos) blended linearly between the base
robot (battery-v2m5-w918-20261123, f = 0) and the pack variant (flightpack-v1-w918-20261124, f = 1). This is what the
pack_mass_ramp event does (linear pseudo-inertia blend), and gravity torques depend only on mass and first moment.

Pose: the robot cfg's HOME joint angles (init_state.joint_pos), trunk level (the feet then have their HOME orientation,
as in skill_torque.py).
Support: a 6-D wrench (force and moment) at each stance foot's site. Root rows of the static equation
  qfrc_bias(q, 0) = tau + sum_f J_f^T W_f,  tau_root = 0
fix the wrench: single support (one foot, 6 unknowns) is unique; double support (12 unknowns) takes the least-norm
wrench with moments scaled by 0.05 m. Joint torque tau = qfrc_bias - sum_f J_f^T W_f on the servo joints.
Single support at the HOME pose leaves the COM where it is, so the stance foot's wrench carries a moment: the centre of
pressure it implies is printed (it lies off the foot when the COM is not over the foot).

  PYTHONPATH=src .venv/bin/python <this file> --fractions 0,0.5,0.75,1.0 --out statics.json
"""
from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path

PACK = "flightpack-v1-w918-20261124"
LIMITS = (0.538, 0.6405)
GROUPS = ("hip_roll", "hip_pitch", "knee", "ankle")
L_MOM = 0.05


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--fractions", default="0,0.5,0.75,1.0")
    ap.add_argument("--out", required=True)
    a = ap.parse_args(argv)

    import mujoco
    import numpy as np
    from mjlab_microduck.tasks.cmu_asbuilt import PACK_VARIANTS, cmu_robot_spec_fn
    from mjlab_microduck.tasks.microduck_velocity_env_cfg import make_microduck_velocity_env_cfg

    cfg = make_microduck_velocity_env_cfg()
    ent = cfg.scene.entities["robot"]
    base_fn = ent.spec_fn
    m0 = cmu_robot_spec_fn(base_fn, PACK_VARIANTS[PACK], tag="statics0")().compile()
    m1 = cmu_robot_spec_fn(base_fn, PACK, tag="statics1")().compile()
    assert m0.nbody == m1.nbody and m0.nv == m1.nv
    bn = [m1.body(i).name for i in range(m1.nbody)]
    assert bn == [m0.body(i).name for i in range(m0.nbody)]
    changed = [i for i in range(1, m1.nbody) if abs(m0.body_mass[i] - m1.body_mass[i]) > 1e-7
               or not np.allclose(m0.body_ipos[i], m1.body_ipos[i], atol=1e-7)]
    m = m1
    d = mujoco.MjData(m)
    jn = [m.joint(i).name.split("/")[-1] for i in range(m.njnt)]
    hinge = [i for i in range(m.njnt) if m.jnt_type[i] == mujoco.mjtJoint.mjJNT_HINGE]
    home = {}
    for i in hinge:
        for pat, v in ent.init_state.joint_pos.items():
            if re.fullmatch(pat, jn[i]):
                home[jn[i]] = float(v)
    root = next(i for i in range(m.njnt) if m.jnt_type[i] == mujoco.mjtJoint.mjJNT_FREE)
    rd = int(m.jnt_dofadr[root])
    root_dofs = list(range(rd, rd + 6))
    sites = {s: next(k for k in range(m.nsite) if m.site(k).name.split("/")[-1] == f"{s}_foot") for s in ("left", "right")}
    leg = {s: {g: next(i for i in hinge if not jn[i].startswith("passive_") and s in jn[i] and g in jn[i])
               for g in GROUPS} for s in ("left", "right")}

    def set_fraction(f):
        for i in changed:
            mm = (1 - f) * m0.body_mass[i] + f * m1.body_mass[i]
            mc = (1 - f) * m0.body_mass[i] * m0.body_ipos[i] + f * m1.body_mass[i] * m1.body_ipos[i]
            m.body_mass[i] = mm
            m.body_ipos[i] = mc / mm

    m1_mass, m1_ipos = m1.body_mass.copy(), m1.body_ipos.copy()

    def place():
        d.qpos[:] = m.qpos0
        qa = m.jnt_qposadr
        d.qpos[qa[root]:qa[root] + 3] = (0, 0, 0.2)
        d.qpos[qa[root] + 3:qa[root] + 7] = (1, 0, 0, 0)
        for i in hinge:
            if jn[i] in home:
                d.qpos[qa[i]] = home[jn[i]]
        d.qvel[:] = 0
        d.qacc[:] = 0
        mujoco.mj_forward(m, d)

    def foot_jac(s):
        jp, jr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
        mujoco.mj_jacSite(m, d, jp, jr, sites[s])
        return np.vstack([jp, jr])

    def solve(stance):
        bias = d.qfrc_bias.copy()
        J = np.vstack([foot_jac(s) for s in stance])  # (6k, nv)
        S = np.diag(np.tile([1, 1, 1, L_MOM, L_MOM, L_MOM], len(stance)))
        A = (J[:, root_dofs]).T @ S  # (6, 6k)
        y = np.linalg.pinv(A) @ bias[root_dofs]
        W = S @ y
        resid = float(np.abs(A @ y - bias[root_dofs]).max())
        tau = bias - J.T @ W
        out = {}
        for s in ("left", "right"):
            for g in GROUPS:
                out[f"{s}_{g}"] = float(tau[m.jnt_dofadr[leg[s][g]]])
        cop = {}
        for k, s in enumerate(stance):
            F, M = W[6 * k:6 * k + 3], W[6 * k + 3:6 * k + 6]
            p = d.site_xpos[sites[s]]
            # centre of pressure on the ground plane through the site: M_site = r x F with r = (x, y, 0) offset
            cop[s] = dict(fz_n=round(float(F[2]), 3), cop_dx_mm=round(float(-M[1] / F[2]) * 1000, 1),
                          cop_dy_mm=round(float(M[0] / F[2]) * 1000, 1), mz_nm=round(float(M[2]), 4))
            _ = p
        return out, cop, resid

    rows = []
    for f in [float(x) for x in a.fractions.split(",")]:
        m.body_mass[:] = m1_mass
        m.body_ipos[:] = m1_ipos
        set_fraction(f)
        place()
        mass = float(m.body_mass[1:].sum())
        com = (m.body_mass[1:, None] * d.xipos[1:]).sum(0) / mass
        feet = {s: d.site_xpos[sites[s]].copy() for s in ("left", "right")}
        for case, stance in (("double", ("left", "right")), ("single_left", ("left",)), ("single_right", ("right",))):
            tau, cop, resid = solve(stance)
            rows.append(dict(fraction=f, mass_g=round(mass * 1000, 1), case=case, tau_nm={k: round(v, 4) for k, v in tau.items()},
                             cop=cop, root_residual=resid,
                             com_minus_foot_mm={s: [round(float(x) * 1000, 1) for x in (com - feet[s])[:2]] for s in feet}))
    Path(a.out).write_text("\n".join(json.dumps(r) for r in rows) + "\n")
    for r in rows:
        if r["case"] == "single_right":
            continue
        st = ("left", "right") if r["case"] == "double" else ("left",)
        worst = {g: max(abs(r["tau_nm"][f"{s}_{g}"]) for s in st) for g in GROUPS}
        print(f"f {r['fraction']:.2f} {r['mass_g']:.0f} g {r['case']:12s} " +
              " ".join(f"{g} {v:.3f} ({v / LIMITS[0]:.0%}/{v / LIMITS[1]:.0%})" for g, v in worst.items()) +
              f" cop {r['cop']} resid {r['root_residual']:.1e}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
