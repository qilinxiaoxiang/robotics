"""Feet-flat trunk pitch of the robot model for logged joint angles (forward kinematics only, no stepping).
The model is the one stance_read.py uses (asbuilt config + the 650 mAh manifest); masses do not enter the pitch.
+ pitch = nose down, from gravity in the trunk frame as static_gap.report does: atan2(g_x, -g_z)."""
import math
import os
import sys

import numpy as np
import mujoco

HERE = os.path.dirname(os.path.abspath(__file__))
Q1 = os.path.dirname(HERE)
CMU = os.path.normpath(os.path.join(Q1, "..", "..", "..", "microduck_rl", "cmu"))
for p in (os.path.join(CMU, "whole", "dynamics", "realgap-20261014"), os.path.join(CMU, "whole", "delay-repair-20260912")):
    sys.path.insert(0, p)
import evaluate_delay as ev  # noqa: E402
import static_gap as sg  # noqa: E402

MANIFEST = os.path.join(Q1, "out", "bw-q0c-1", "manifests", "battery-20261104-w-20261124.json")
setup = sg.setup


def load():
    c0 = sg.cfg(0.09, model="asbuilt", kp=200, voltage=7.2)
    c0["mass_manifest"] = MANIFEST
    m, d, c, names, bam = ev.load(c0)
    return m, d, names


def _rot_to_down(n):
    t = np.array([0, 0, -1.])
    n = n / np.linalg.norm(n)
    ax = np.cross(n, t); s = np.linalg.norm(ax); cth = n @ t
    if s < 1e-12:
        return np.eye(3)
    ax /= s
    K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
    return np.eye(3) + math.sin(math.atan2(s, cth)) * K + (1 - cth) * K @ K


def _pitch(R):
    g = R.T @ np.array([0, 0, -1.])
    return math.degrees(math.atan2(g[0], -g[2]))


def flat(m, d, names, pose):
    """Trunk pitch with the mean sole normal down (static_gap convention), and with each sole alone flat."""
    pose = {n: float(pose[n]) for n in names}
    setup(m, d, names, pose)  # trunk identity: sole normals are expressed in the trunk frame
    nl = sg.sole_normal(m, d, "left_foot_collision")
    nr = sg.sole_normal(m, d, "right_foot_collision")
    nm = nl + nr
    return dict(mean=_pitch(_rot_to_down(nm)), left=_pitch(_rot_to_down(nl)), right=_pitch(_rot_to_down(nr)))
