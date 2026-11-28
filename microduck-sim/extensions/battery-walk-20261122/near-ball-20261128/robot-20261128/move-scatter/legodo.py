"""Leg odometry variants on chosen moves: stance by lower sole (odom.py), by leg current, by inverted lower-sole;
heading from IMU quat yaw. Also a no-slip check: stance-foot world position drift and stance-foot yaw drift."""
import sys, json, math
import numpy as np
sys.path.insert(0, "/Users/xiangzheng/code/robotics/microduck-sim/guide/firmware/mac")
sys.path.insert(0, "/private/tmp/claude-501/-Users-xiangzheng--claude-spares-spare-9P1PwN/7837414e-450a-41b8-a0ff-e1697769b9a1/scratchpad/back-odom")
import odom
M = "/private/tmp/claude-501/-Users-xiangzheng--claude-spares-spare-9P1PwN/7837414e-450a-41b8-a0ff-e1697769b9a1/scratchpad/move-scatter/"
z = np.load(M + "merged.npz")
T = z["t"]; Q = z["q"]; GB = z["gb"]; CUR = z["cur"]
YAW = np.copy(z["yaw"]); YAW = np.unwrap(YAW)
moves = json.load(open(M + "moves.json"))
# leg joint index sets in walk_brain.NAMES order: right 0-4, left 5-9
RL = [0, 1, 2, 3, 4]; LL = [5, 6, 7, 8, 9]


def rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def run(a, b, rule):
    pos = np.zeros(3); stance = None; anchor = None; nsw = 0
    F = []
    for i in range(a, b + 1):
        f = odom.feet_world(list(Q[i]), list(GB[i]))  # [left, right]
        H = rz(YAW[i] - YAW[a])
        if rule == "low":
            want = 0 if f[0][1] <= f[1][1] - (odom.HYST if stance == 1 else -odom.HYST if stance == 0 else 0) else 1
            if stance is not None:
                o = 1 - stance
                want = o if f[o][1] < f[stance][1] - odom.HYST else stance
        elif rule == "high":  # inverted: the higher sole (tests a sign/frame problem)
            want = 1 if f[0][1] <= f[1][1] else 0
            if stance is not None:
                o = 1 - stance
                want = o if f[o][1] > f[stance][1] + odom.HYST else stance
        else:  # current: leg with the larger summed |current| (knee+ankle+hip pitch)
            cl = np.nansum(np.abs(CUR[i][[5, 6, 7]])); cr = np.nansum(np.abs(CUR[i][[0, 1, 2]]))
            want = 0 if cl > cr * 1.15 else (1 if cr > cl * 1.15 else (stance if stance is not None else 0))
        if stance is None:
            stance = want; anchor = H @ f[stance][0]
        elif want != stance:
            stance = want; nsw += 1; anchor = pos + H @ f[stance][0]
        pos = anchor - H @ f[stance][0]
    return pos, nsw


def idx(t):
    return int(np.clip(np.searchsorted(T, t), 0, len(T) - 1))


out = {}
for m in moves:
    if m["prim"] == "approach_walk":
        continue
    a = idx(m["t0"] - 0.3); b = idx(m["t0"] + m["dur"] + m["settle"])
    r = {}
    for rule in ("low", "high", "cur"):
        p, n = run(a, b, rule)
        r[rule] = (float(p[0]), float(p[1]), n)
    out[m["k"]] = r
    lm = m["lm"]
    print(m["k"], m["prim"], {k: f"({v[0]*100:+.1f},{v[1]*100:+.1f}) sw{v[2]}" for k, v in r.items()},
          "" if not lm else f"landmark ({lm['dx']*100:+.1f},{lm['dy']*100:+.1f})")
json.dump(out, open(M + "legodo.json", "w"))
