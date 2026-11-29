"""Re-project each sighting's box centre (u, v) onto the plane z = 6 mm (the 12 mm ball's centre height) and compare
with the recorded (x, y), which the tools take from the box's bottom edge on z = 0 pushed out by size/2 along the
line from the trunk origin (approach.Approach.project). The box centre is insensitive to a symmetric box inflation.
usage: python camcheck_centre.py   (reads camcheck_size.json from camcheck_size.py)"""
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, "/Users/xiangzheng/code/robotics/microduck-sim/guide/firmware/mac")
import camcheck_size as cs  # noqa: E402  (rebuilds the sightings; same kinematics)

recs = json.load(open(os.path.join(HERE, "camcheck_size.json")))
for rec in recs:
    br = cs.brain_rows(rec["stamp"])
    d = []
    for s in rec["sightings"]:
        if not s["before_bite"]:
            continue
        b, _ = cs.nearest(br, s["t"])
        q = dict(zip(cs.NAMES, b["q"]))
        xy = cs.K.pixel_to_ground(s["u"], s["v"], q, np.array(b["gb"], float), 640, 360, z=cs.R_BALL)
        if xy is not None:
            d.append((xy[0] - s["x"], xy[1] - s["y"], s["cam"]))
    if d:
        a = np.array([[p, r] for p, r, _ in d])
        cam = d[0][2]
        print(f"{rec['stamp']:>12} rec x {rec['x_med']*100:5.1f} y {rec['y_med']*100:5.1f} | centre-ray minus record "
              f"dx {np.median(a[:,0])*100:+.2f} dy {np.median(a[:,1])*100:+.2f} cm | cam {cam[0]*100:.1f} {cam[1]*100:.1f} {cam[2]*100:.1f} cm")
