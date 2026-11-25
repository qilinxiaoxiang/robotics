"""cx (mm ahead of the heel, sole frame) of stand poses on each body: ankle tilt and hip-pitch lean around the old STAND.
ANKLE_BACK convention of pi/stand_pose.py: right_ankle = NEUTRAL - a, left = NEUTRAL + a (a < 0 tilts the body forward).
hip h: right_hip_pitch = NEUTRAL + h, left = NEUTRAL - h. Run on the Mac mini: python statics.py MANIFEST..."""
import sys, json, math
import standsim as S
for man in sys.argv[1:]:
    S.G.clear(); S.setup_world(man, 7.2)
    N = {k: v for k, v in S.OLD.items()}
    def pose(a, h=0.0, k=0.0):
        p = dict(S.OLD)
        p["right_ankle"] = -0.4530 - a; p["left_ankle"] = 0.4530 + a
        p["right_hip_pitch"] = 0.4579 + h; p["left_hip_pitch"] = -0.4579 - h
        p["right_knee"] = 0.0049 + k; p["left_knee"] = -0.0049 - k
        return p
    S.kpose(S.OLD); zc = S.G["kd"].subtree_com[1][2]
    print("##", man.split("/")[-1], "mass g", round(S.G["mass"] * 1e3, 1))
    print("  ankle a (rad): cx", [(a, round(S.cx_of(pose(a)), 2)) for a in (0.0, -0.045, -0.09, -0.135, -0.18)])
    print("  hip h (rad) at a -0.045: cx", [(h, round(S.cx_of(pose(-0.045, h)), 2)) for h in (-0.1, -0.05, 0.05, 0.1)])
    print("  knee k (rad) at a -0.045: cx", [(k, round(S.cx_of(pose(-0.045, 0, k)), 2)) for k in (-0.1, -0.05, 0.05, 0.1)])
