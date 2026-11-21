"""Stage B2F of ../TRAIN-CONTRACT.json, method.implementation and method.families: the servo friction of the runtime
simulation, changed inside this process only (microduck_rl stays read only).

Two parts, both installed by install() in a worker process that has imported the cmu brain_sim_check:

1. The scales, applied once per model load (evaluate_delay.load is wrapped on top of b2i_score's wrapper, whose knobs
   stay at fs 1, lfs 1, hard off and so change nothing):
     sb multiplies friction_base and friction_stribeck;
     sl multiplies every parameter of the BAM model whose name starts with load_friction_ (for bam/params/xl330/m6.json:
        load_friction_motor, load_friction_external, load_friction_motor_stribeck, load_friction_external_stribeck,
        load_friction_motor_quad, load_friction_external_quad);
     hard (None or 10) is --stiction-hard with brain_sim_check.main's arithmetic (b2i_score.friction_knobs, same lines).
2. The F1 term, applied on every physics substep: bam.mujoco.MujocoController.update rewrites dof_frictionloss on every
   call, so the wrapper runs the original update and then adds, on each leg dof (hip yaw, roll, pitch, knee, ankle, both
   legs), N x (c_slide + c_stick x S). S is BAM's own Stribeck factor of that dof's velocity, exp(-|dq / dtheta_stribeck|
   ^ alpha) with the controller model's dtheta_stribeck and alpha (1 at rest, towards 0 as it moves). N is the load
   carried across the joint, from d.cfrc_int of the joint's child body as left by the previous substep (MuJoCo's
   com-based spatial force: moment in the first three components about the subtree com of the tree's root body, force in
   the last three, world axes):
     F1f: N = |force|;
     F1m: N = |moment about the joint anchor, minus its component along the joint axis|, the moment first moved from the
          root's subtree com to the joint anchor (n_anchor = n_com + (com - anchor) x force).
   The scene must fill cfrc_int itself (the as-built scene has an accelerometer, which makes mj_step run
   mj_rnePostConstraint); if it is all zero the wrapper calls mujoco.mj_rnePostConstraint and counts it in STATE.

A third, diagnostic member of no family, "C" (method.first_look (2)): a constant friction c_const added on the hip pitch
joints and the left ankle, everything else off.

With every coefficient 0 and sb = sl = 1, hard off, the wrapper adds exactly 0.0 and multiplies by exactly 1.0: the
replay is bit-identical to the unwrapped one (checked by b2f_fit.py's validity step against B2I attempt 2).
"""
import numpy as np

SB_TERMS = ("friction_base", "friction_stribeck")
LEG_KEYS = ("hip", "knee", "ankle")
CONST_JOINTS = ("left_hip_pitch", "right_hip_pitch", "left_ankle")
FAMILIES = ("F0", "F1f", "F1m", "C")
OFF = dict(family="F0", sb=1.0, sl=1.0, hard=None, c_slide=0.0, c_stick=0.0, c_const=0.0)

SET = dict(OFF)       # the setting this worker process applies
STATE = dict(applied=None, rne_calls=0, updates=0, trace=None, trace_n=0)


def set_setting(s):
    for k in s:
        assert k in OFF, f"unknown setting key {k}"
    SET.clear()
    SET.update(OFF)
    SET.update(s)
    assert SET["family"] in FAMILIES, SET["family"]
    assert SET["c_stick"] >= SET["c_slide"] >= 0.0, f"c_stick {SET['c_stick']} >= c_slide {SET['c_slide']} >= 0 is required"
    if SET["family"] == "F0":
        assert SET["c_slide"] == SET["c_stick"] == 0.0
    STATE.update(applied=None, rne_calls=0, updates=0)


def sl_terms(bam):
    return sorted(p for p in bam.get_parameters() if p.startswith("load_friction_"))


def scale(m, bam, sb, sl, hard):
    """the F0 scales on a freshly loaded model and BAM actuator model; returns every friction term after the change"""
    if hard is not None:  # brain_sim_check.main --stiction-hard, b2i_score.friction_knobs
        dmin = 1.0 - (1.0 - 0.99) / hard
        m.dof_solimp[6:, 0], m.dof_solimp[6:, 1] = dmin, 1.0 - (1.0 - dmin) / 100
        m.dof_solref[6:, 1] = -200.0 * hard
    for p in SB_TERMS:
        prm = getattr(bam, p)
        prm.value = prm.value * sb
    for p in sl_terms(bam):
        prm = getattr(bam, p)
        prm.value = prm.value * sl
    return {p: float(getattr(bam, p).value) for p in sorted(bam.get_parameters()) if "friction" in p} | dict(
        dtheta_stribeck=float(bam.dtheta_stribeck.value), alpha=float(bam.alpha.value))


def carried(m, d, jids):
    """per joint id: (|force|, |moment perpendicular to the axis at the anchor|, moment along the axis) from cfrc_int of
    the joint's child body"""
    f_out, m_out, ax_out = [], [], []
    for j in jids:
        b = m.jnt_bodyid[j]
        c = d.subtree_com[m.body_rootid[b]]
        n, f = d.cfrc_int[b][:3], d.cfrc_int[b][3:]
        p, ax = d.xanchor[j], d.xaxis[j]
        na = n + np.cross(c - p, f)
        along = float(np.dot(na, ax))
        f_out.append(float(np.linalg.norm(f)))
        m_out.append(float(np.linalg.norm(na - along * ax)))
        ax_out.append(along)
    return np.array(f_out), np.array(m_out), np.array(ax_out)


def _leg(self):
    """indexes into the controller's dof vector, and joint ids, of the leg joints (and of the constant-friction joints)"""
    if getattr(self, "_b2f_leg", None) is None:
        m = self.mujoco_model
        names = [m.joint(int(j)).name for j in self.joint_indexes]
        leg = [i for i, n in enumerate(names) if any(k in n for k in LEG_KEYS)]
        assert len(leg) == 10, f"expected 10 leg joints, got {[names[i] for i in leg]}"
        const = [names.index(n) for n in CONST_JOINTS]
        self._b2f_leg = dict(names=names, leg=leg, leg_jids=[int(self.joint_indexes[i]) for i in leg],
                             leg_dofs=np.array([int(self.dof_indexes[i]) for i in leg]),
                             const_dofs=np.array([int(self.dof_indexes[i]) for i in const]))
        STATE["leg_names"] = [names[i] for i in leg]
    return self._b2f_leg


def start_trace(n):
    """record the first n substeps of the next controller (method.first_look (1)): motor torque, carried force and
    moment, axis moment, BAM frictionloss and the added term on the leg dofs"""
    STATE.update(trace=[], trace_n=n)


def install():
    import bam.mujoco as bm
    import brain_sim_check as b
    import mujoco
    ev = b.ev
    if not hasattr(ev, "_b2f_orig_load"):
        ev._b2f_orig_load = ev.load

        def load(config):
            m, d, c, names, bam = ev._b2f_orig_load(config)
            STATE["applied"] = scale(m, bam, SET["sb"], SET["sl"], SET["hard"])
            STATE["applied"]["sl_terms"] = sl_terms(bam)
            return m, d, c, names, bam
        ev.load = load
    C = bm.MujocoController
    if not hasattr(C, "_b2f_orig_update"):
        C._b2f_orig_update = C.update

        def update(self):
            C._b2f_orig_update(self)
            STATE["updates"] += 1
            fam = SET["family"]
            tr = STATE["trace"]
            m, d = self.mujoco_model, self.mujoco_data
            L = _leg(self)
            if fam == "F0" and tr is None:
                return
            if fam == "C":
                d_ = L["const_dofs"]
                m.dof_frictionloss[d_] = m.dof_frictionloss[d_] + SET["c_const"]
                return
            if not np.any(d.cfrc_int[1:]):
                mujoco.mj_rnePostConstraint(m, d)
                STATE["rne_calls"] += 1
            nf, nm, nax = carried(m, d, L["leg_jids"])
            dq = d.qvel[L["leg_dofs"]]
            bmod = self.model
            S = np.exp(-(np.abs(dq / bmod.dtheta_stribeck.value) ** bmod.alpha.value))
            N = nf if fam == "F1f" else nm
            add = N * (SET["c_slide"] + SET["c_stick"] * S)
            if fam != "F0":
                m.dof_frictionloss[L["leg_dofs"]] = m.dof_frictionloss[L["leg_dofs"]] + add
            if tr is not None and len(tr) < STATE["trace_n"]:
                tr.append(dict(t=float(d.time), motor=d.qfrc_actuator[L["leg_dofs"]].tolist(), force=nf.tolist(), moment=nm.tolist(),
                               axis_moment=nax.tolist(), qfrc_sum=(d.qfrc_actuator + d.qfrc_passive + d.qfrc_constraint)[L["leg_dofs"]].tolist(),
                               frictionloss=m.dof_frictionloss[L["leg_dofs"]].tolist(), added=add.tolist() if fam != "F0" else [0.0] * 10,
                               S=S.tolist()))
        C.update = update
    return b


def leg_names(c):
    return [c.mujoco_model.joint(int(j)).name for j in c.joint_indexes if any(k in c.mujoco_model.joint(int(j)).name for k in LEG_KEYS)]
