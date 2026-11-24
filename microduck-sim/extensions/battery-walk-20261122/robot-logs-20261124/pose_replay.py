"""Where is the head when the robot is in a logged pose? Forward kinematics only (no simulation step).

    ~/.venvs/microduck-dyn/bin/python pose_replay.py LOG.jsonl T [T ...]      T in s from the log's first row

For each time: the current robot model (cmu/model/current.json variant) gets the 14 logged joint angles, the trunk
attitude the brain read from the IMU (gravity in the body frame, pitch trim included), and is lowered until the
lowest foot collision point touches the floor. Printed: the lowest point of every geom on the head (bodies below
the neck_pitch joint) and of the trunk, against the floor at 0. A negative head height means the logged pose puts
the head through the floor with the feet down, i.e. on the robot the head was on the floor and carried load.
"""
import json
import sys
from pathlib import Path

import mujoco
import numpy as np

SIM = Path("/Users/xiangzheng/code/robotics/microduck-sim")
sys.path.insert(0, str(SIM / "microduck_rl/cmu/model"))
sys.path.insert(0, str(SIM / "extensions/battery-walk-20261122/k1-launch-20261124"))
import apply_masses as am  # noqa: E402
from bend_statics import geom_points  # noqa: E402

Q = ["right_ankle", "right_knee", "right_hip_pitch", "right_hip_roll", "right_hip_yaw", "left_ankle", "left_knee",
     "left_hip_pitch", "left_hip_roll", "left_hip_yaw", "head_pitch", "neck_pitch", "head_yaw", "head_roll"]


def rows_at(path, times):
    out, t0, want = {}, None, sorted(times)
    with open(path) as f:
        for line in f:
            try:
                r = json.loads(line)
            except ValueError:
                continue
            if t0 is None:
                t0 = r["t"]
            while want and r["t"] - t0 >= want[0]:
                out[want.pop(0)] = r
            if not want:
                break
    return out


def main():
    variant = json.loads((SIM / "microduck_rl/cmu/model/current.json").read_text())["variant"]
    spec, _ = am.build_scene(variant)
    m = am._compile(spec)
    d = mujoco.MjData(m)
    am.home_qpos(m, d)
    jn = [m.joint(i).name.split("/")[-1] for i in range(m.njnt)]
    qa = m.jnt_qposadr
    root = next(i for i in range(m.njnt) if m.jnt_type[i] == mujoco.mjtJoint.mjJNT_FREE)
    jid = {n: next(i for i in range(m.njnt) if jn[i] == n) for n in Q}
    home = {n: float(d.qpos[qa[jid[n]]]) for n in Q}
    print("model", variant, "HOME:", " ".join(f"{n} {home[n]:+.2f}" for n in Q if "yaw" not in n and "roll" not in n))

    def below(b, top):
        while b > 0:
            if b == top:
                return True
            b = m.body_parentid[b]
        return False

    head_top = m.jnt_bodyid[jid["neck_pitch"]]
    leg_tops = [m.jnt_bodyid[jid[s + "_hip_yaw"]] for s in ("left", "right")]
    head_g = [g for g in range(m.ngeom) if below(m.geom_bodyid[g], head_top)]
    feet_g = [g for g in range(m.ngeom) if (m.geom(g).name or "").endswith("foot_collision")]
    trunk_g = [g for g in range(m.ngeom) if m.geom_bodyid[g] > 0 and g not in head_g
               and not any(below(m.geom_bodyid[g], t) for t in leg_tops)]
    path, times = sys.argv[1], [float(x) for x in sys.argv[2:]]
    rows = rows_at(path, times)
    for t in times:
        r = rows[t]
        gb = np.array(r["gb"], float)
        gb /= np.linalg.norm(gb)
        quat = np.zeros(4)
        mujoco.mju_quatZ2Vec(quat, np.array([0.0, 0.0, 1.0]))  # identity
        # shortest rotation taking the body-frame gravity direction to world -z
        axis = np.cross(gb, np.array([0, 0, -1.0]))
        s, c = np.linalg.norm(axis), float(np.dot(gb, np.array([0, 0, -1.0])))
        ang = np.arctan2(s, c)
        mujoco.mju_axisAngle2Quat(quat, axis / s if s > 1e-9 else np.array([0, 1.0, 0]), ang)
        d.qpos[:] = m.qpos0
        d.qpos[qa[root]:qa[root] + 3] = (0, 0, 0.3)
        d.qpos[qa[root] + 3:qa[root] + 7] = quat
        for n, v in zip(Q, r["q"]):
            d.qpos[qa[jid[n]]] = v
        mujoco.mj_kinematics(m, d)
        floor = min(geom_points(m, d, g)[:, 2].min() for g in feet_g)
        foot_low = {s: min(geom_points(m, d, g)[:, 2].min() for g in feet_g if s in m.geom(g).name) - floor
                    for s in ("left", "right")}
        lows = sorted(((geom_points(m, d, g)[:, 2].min() - floor, m.geom(g).name or f"geom{g}",
                        m.body(m.geom_bodyid[g]).name) for g in head_g))
        R = d.xmat[m.jnt_bodyid[root]].reshape(3, 3)
        fwd = R[:, 0] * np.array([1, 1, 0]); fwd /= np.linalg.norm(fwd)
        fp = np.vstack([geom_points(m, d, g) for g in feet_g])
        fp = fp[fp[:, 2] < floor + 0.004]
        com = (m.body_mass[1:, None] * d.xipos[1:]).sum(0) / m.body_mass[1:].sum()
        toe, heel = (fp @ fwd).max(), (fp @ fwd).min()
        com_f = float(com @ fwd)
        tlow = min((geom_points(m, d, g)[:, 2].min() - floor, m.geom(g).name or f"geom{g}") for g in trunk_g)
        pitch = np.degrees(np.arctan2(gb[0], -gb[2]))
        q = dict(zip(Q, r["q"]))
        print(f"\nt={t:.2f} s mode {r.get('mode')} pitch {pitch:+.1f} deg | knees {q['right_knee']:+.2f} "
              f"{q['left_knee']:+.2f} ankles {q['right_ankle']:+.2f} {q['left_ankle']:+.2f} hips "
              f"{q['right_hip_pitch']:+.2f} {q['left_hip_pitch']:+.2f} neck {q['neck_pitch']:+.2f} head "
              f"{q['head_pitch']:+.2f}")
        print(f"   head lowest point {lows[0][0] * 1000:+.0f} mm above the floor ({lows[0][1]} on {lows[0][2]}); next "
              f"{lows[1][0] * 1000:+.0f} mm ({lows[1][1]}); trunk lowest {tlow[0] * 1000:+.0f} mm ({tlow[1]}); other "
              f"foot {max(foot_low.values()) * 1000:+.0f} mm; centre of mass {(com_f - heel) * 1000:+.0f} mm ahead of the "
              f"rearmost sole contact, {(toe - com_f) * 1000:+.0f} mm behind the foremost (negative = past the toes)")


main()
