"""Neck -25 pose sweeps (lines 11, 13, 14 and later) have no log copy: non-swept joints = mean logged q over line 10's
pre-sweep second (same --pose neck_pitch=-25,ankle=-5), ankles replaced by line 11's q0 (at the ankle -5 goal), swept
pair from results q0 + sign*moved (onset: onset q)."""
import json, math, sys
win = json.load(open(sys.argv[1])); res = [json.loads(l) for l in open(sys.argv[2]) if l.strip()]
NAMES = ["right_ankle", "right_knee", "right_hip_pitch", "right_hip_roll", "right_hip_yaw", "left_ankle", "left_knee",
         "left_hip_pitch", "left_hip_roll", "left_hip_yaw", "head_pitch", "neck_pitch", "head_yaw", "head_roll"]
SW = {"ankle": {"left_ankle": -1, "right_ankle": +1}, "knee": {"left_knee": +1, "right_knee": -1},
      "hip_pitch": {"left_hip_pitch": -1, "right_hip_pitch": +1}}
t0 = res[9]["t0"]; pre = [r for r in win["10"] if t0 - 1.0 <= r["t"] < t0]
base = {n: sum(r["q"][i] for r in pre) / len(pre) for i, n in enumerate(NAMES)}
for j in ("left_ankle", "right_ankle"): base[j] = math.radians(res[10]["q0"][j])
states = {}
for ln in range(11, len(res) + 1):
    s = res[ln - 1]
    if s.get("pose") != {"neck_pitch": -25.0, "ankle": -5.0} or s["sweep"] not in SW: continue
    sg = SW[s["sweep"]]
    q = dict(base)
    for j in sg: q[j] = math.radians(s["q0"][j])
    states[f"{ln}_start"] = dict(q)
    for st in s["steps"]:
        q = dict(base)
        for j in sg: q[j] = math.radians(s["q0"][j] + sg[j] * st["moved"])
        states[f"{ln}_d{st['d']:+.2f}"] = q
    if s.get("onset"):
        q = dict(base)
        for j in sg: q[j] = math.radians(s["onset"]["q"][j])
        states[f"{ln}_onset"] = q
json.dump({"states": states}, open(sys.argv[3], "w")); print(len(pre), len(states))
