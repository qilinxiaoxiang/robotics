"""One picture of BatteryV2-M3 from behind and above (frame see-through, cap left off), with the DFR1202, its soldered leads,
plug 2, the battery and the three battery plugs on top visible. Writes m3-view-rear-top.png here.
    ~/.venvs/microduck-cad/bin/python render_m3_view.py      (after build_v2.py)"""
from pathlib import Path
import numpy as np, trimesh, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
HERE = Path(__file__).resolve().parent; BD = HERE / "build"; PD = BD / "parts"
ITEMS = [  # file, colour, alpha, label
    (PD / "battery_2S_3000-world.stl", (0.23, 0.42, 0.21), 0.35, "battery"),
    (PD / "DFR1202-world.stl", (0.12, 0.25, 0.56), 1.0, "DFR1202"),
    (PD / "DFR1202_solder_joints-world.stl", (0.85, 0.75, 0.3), 1.0, "solder joints"),
    (PD / "DFR1202_leads-world.stl", (0.75, 0.19, 0.19), 1.0, "DFR1202 leads (bend room)"),
    (PD / "plug_2-world.stl", (0.88, 0.75, 0.12), 1.0, "plug 2"),
    (PD / "Swann_39_switch-world.stl", (0.17, 0.17, 0.17), 0.8, "switch"),
    (PD / "plug_1-world.stl", (0.95, 0.80, 0.10), 1.0, "plug 1 (outside, on top)"),
    (PD / "balance_plug-world.stl", (0.95, 0.95, 0.95), 1.0, "balance plug (on top)"),
    (PD / "DC5_5_plug-world.stl", (0.10, 0.10, 0.10), 1.0, "DC5.5 (on top)"),
    (BD / "battery_v2_frame-world.stl", (0.93, 0.50, 0.10), 0.10, "frame (orange, see-through; cap left off)"),
]
LIGHT = np.array([-0.6, 0.3, 0.8]); LIGHT /= np.linalg.norm(LIGHT)
fig = plt.figure(figsize=(10, 9), dpi=150); ax = fig.add_subplot(111, projection="3d")
for f, c, a, lab in ITEMS:
    m = trimesh.load(f, force="mesh")
    k = np.clip(0.45 + 0.55 * np.abs(m.face_normals @ LIGHT), 0, 1)[:, None]
    fc = np.hstack([np.array(c)[None, :] * k, np.full((len(k), 1), a)])
    ax.add_collection3d(Poly3DCollection(m.triangles, facecolors=fc, edgecolors="none"))
    ax.plot([], [], color=c, lw=6, label=lab)
ax.set_xlim(-95, -40); ax.set_ylim(-35, 35); ax.set_zlim(-48, 62); ax.set_box_aspect((55, 70, 110))
ax.view_init(elev=28, azim=-130)          # behind (-x), above, from the left (+y) where the DFR1202 sits
ax.set_axis_off(); ax.legend(loc="upper left", fontsize=8, frameon=False)
ax.set_title("MicroDuck battery backpack V2 M3, from behind and above (cap off, frame see-through)", fontsize=10)
out = HERE / "m3-view-rear-top.png"; fig.savefig(out, bbox_inches="tight"); print(out)
