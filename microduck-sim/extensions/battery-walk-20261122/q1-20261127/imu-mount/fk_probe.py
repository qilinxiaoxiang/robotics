"""Check the kinematic model before using it (forward kinematics only): the imu site's rotation against the trunk body,
the per-sole flat pitch, and agreement with stance_read.py on its first two stand poses.

  microduck_rl/.venv/bin/python fk_probe.py
"""
import json
import math
import os
import sys

import numpy as np
import mujoco

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import fk_lib as fl  # noqa: E402

m, d, names = fl.load()
root = m.jnt_bodyid[0]
print("root body", m.body(root).name, "| sites:", [m.site(i).name for i in range(m.nsite)])
fl.setup(m, d, names, {n: 0.0 for n in names})
Rt = d.xmat[root].reshape(3, 3)
for s in ("imu",):
    Rs = d.site_xmat[m.site(s).id].reshape(3, 3)
    Rrel = Rt.T @ Rs
    print(s, "site rotation in trunk frame:\n", np.round(Rrel, 4))
J = json.load(open(os.path.join(HERE, "..", "trace-read", "stance_read.json")))
for b in J["bends"][:3]:
    q = b["stand"]["joints"]
    r = fl.flat(m, d, names, q)
    print(b["bend"], "stance_read model pitch", b["stand"]["model"]["trunk_pitch_deg"], "| here", {k: round(v, 2) for k, v in r.items()})
