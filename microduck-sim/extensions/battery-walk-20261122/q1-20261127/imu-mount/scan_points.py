"""Method A (scans) for the IMU mount pitch X, with the same feet-flat kinematics as imu_mount.py at the scans' logged
joint angles. Scan trunk pitches are the recorded results (no scan is refit here):
  11-01 stand (charger pack, scan-20261101/README.md): trunk +2.7 to +8 deg nose-down of the trimmed-IMU-posed model by
        fit method, free fit on the ruler ticks +5.0 +- 1.5; trim 4 in the brain (the README's own -1.0 / +3.0).
  11-23 stand (918 g, scan-20261123/summary.txt): backpack-block trunk pitch +2.0 +- 2.5 against the floor; raw IMU +6.72.
  11-04 (scan-11-04-stand-fit.json) and 11-12 (Mac mini ~/sims/scan-1112, not on this Mac): trunk fits weak or roll only.

  microduck_rl/.venv/bin/python scan_points.py
"""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import fk_lib as fl  # noqa: E402

MS = os.path.normpath(os.path.join(HERE, "..", "..", "..", ".."))
IDS = ["right_ankle", "right_knee", "right_hip_pitch", "right_hip_roll", "right_hip_yaw", "left_ankle", "left_knee",
       "left_hip_pitch", "left_hip_roll", "left_hip_yaw", "head_pitch", "neck_pitch", "head_yaw", "head_roll"]


def pitch(gb):
    return math.degrees(math.atan2(gb[0], -gb[2]))


m, d, names = fl.load()
out = {}
P1 = json.load(open(os.path.join(MS, "scan-20261101", "poses.json")))
for pose in ("stand", "bend"):
    q = dict(zip(IDS, P1[pose]["q"]))
    seen = pitch(P1[pose]["gb"])
    raw = seen + 4.0
    f = fl.flat(m, d, names, q)
    rec = dict(raw=raw, seen_trim4=seen, flat=f, X_kin=raw - f["mean"])
    if pose == "stand":
        rec["scan_trunk_ruler"] = seen + 5.0
        rec["X_scan_ruler"] = [raw - (seen + 5.0), 1.5]
        rec["X_scan_fit_range"] = [raw - (seen + 8.0), raw - (seen + 2.7)]
    out[f"1101_{pose}"] = rec
P2 = json.load(open(os.path.join(MS, "extensions", "battery-walk-20261122", "scan-20261123", "work", "poses.json")))["scan"]
q = dict(zip(IDS, P2["q"]))
seen = pitch(P2["gb"])
raw = 6.72
f = fl.flat(m, d, names, q)
out["1123_stand"] = dict(raw=raw, seen_trim4=seen, flat=f, X_kin=raw - f["mean"], scan_trunk_backpack=2.0,
                         X_scan_backpack=[raw - 2.0, 2.5])
txt = json.dumps(out, indent=1)
print(txt)
json.dump(out, open(os.path.join(HERE, "scan_points.json"), "w"), indent=1)
