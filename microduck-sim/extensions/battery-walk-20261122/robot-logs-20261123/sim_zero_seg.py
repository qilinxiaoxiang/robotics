"""Read existing sim tick logs (fa_schedule cases F/G/H): per run, largest |action| and joint in the zero-command
segment (sim t 14-20 s = schedule 8-14 s after walk-at 6 s), and right_hip_yaw position vs its 0.4363 clamp.
Usage: python sim_zero_seg.py TICKFILE..."""
import json, sys
import numpy as np
ORDER = ["left_hip_yaw", "left_hip_roll", "left_hip_pitch", "left_knee", "left_ankle", "neck_pitch", "head_pitch",
         "head_yaw", "head_roll", "right_hip_yaw", "right_hip_roll", "right_hip_pitch", "right_knee", "right_ankle"]
for p in sys.argv[1:]:
    mx, n, walk_mx, rhy = np.zeros(14), 0, np.zeros(14), []
    end = None
    for line in open(p):
        r = json.loads(line)
        a = r.get("action")
        if a is None:
            continue
        t = r["t"]
        if 14.0 <= t < 20.0 and r.get("mode") == "walk":
            mx = np.maximum(mx, np.abs(a)); n += 1; rhy.append(abs(a[9]))
        elif 6.0 <= t < 14.0:
            walk_mx = np.maximum(walk_mx, np.abs(a))
        end = t
    k = int(mx.argmax()); w = int(walk_mx.argmax())
    print(f"{p.split('/')[-1]}: zero-seg ticks {n}, max {mx[k]:.2f} {ORDER[k]}, right_hip_yaw max {max(rhy) if rhy else 0:.2f}"
          f" p95 {np.percentile(rhy, 95) if rhy else 0:.2f}; walk max {walk_mx[w]:.2f} {ORDER[w]}; last t {end}")
