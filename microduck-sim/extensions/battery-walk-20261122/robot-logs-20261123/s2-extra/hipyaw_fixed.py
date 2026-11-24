"""Hip yaw and hip roll per policy with the logged q read in joint-ID order (walk_brain NAMES), plus the b1 freeze
re-check. Mac mini. Usage: python hipyaw_fixed.py > hipyaw_fixed.txt
Uses the extract.py caches (cache/<group>__<log>.npz) and readings.py runs()/load()/tilt().
q index = joint ID - 1: 0 R ankle, 1 R knee, 2 R hip pitch, 3 R hip roll, 4 R hip yaw, 5 L ankle, 6 L knee,
7 L hip pitch, 8 L hip roll, 9 L hip yaw, 10 head_pitch, 11 neck_pitch, 12 head_yaw, 13 head_roll.
Straight: walk-mode run (readings.runs, by slot) with cmd exactly (0.25, 0, 0), first 1 s of each run dropped.
Stand: walk-mode zero-command run >= 3 s, tilt < 30 deg throughout, first 1 s dropped (readings.py reading 1).
Means are tick-weighted over all selected ticks."""
import os, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import readings as R  # noqa: E402

IDX = {"R_ankle": 0, "R_knee": 1, "R_hip_pitch": 2, "R_hip_roll": 3, "R_hip_yaw": 4, "L_ankle": 5, "L_knee": 6,
       "L_hip_pitch": 7, "L_hip_roll": 8, "L_hip_yaw": 9, "head_pitch": 10, "neck_pitch": 11, "head_yaw": 12,
       "head_roll": 13}
SHOW = ["L_hip_yaw", "R_hip_yaw", "L_hip_roll", "R_hip_roll"]
CHECK = ["L_hip_pitch", "L_ankle", "R_hip_pitch", "R_ankle", "neck_pitch"]
GROUPS = ["walk61", "b2", "a1", "a2", "b1"]


def sign_convention():
    print("== 0. hip yaw sign from the MJCF (robot_groundcontact.xml, same joint axes in every variant)")
    try:
        import mujoco
        xml = os.path.expanduser("~/code/flight-train-mirror/robotics/microduck-sim/microduck_rl/src/mjlab_microduck/"
                                 "robot/microduck/robot_groundcontact.xml")
        m = mujoco.MjModel.from_xml_path(xml); d = mujoco.MjData(m)
        mujoco.mj_forward(m, d)
        tb = m.body("trunk_base").id
        Rt = d.xmat[tb].reshape(3, 3)
        for leg, foot in (("left", "ankle_left"), ("right", "ankle_right")):
            j = m.joint(f"{leg}_hip_yaw").id
            ax = Rt.T @ d.xaxis[j]
            fy = (Rt.T @ (d.xpos[m.body(foot).id] - d.xpos[tb]))[1]
            print(f"  {leg}_hip_yaw axis in trunk frame {np.round(ax, 3)}; foot y in trunk {fy:+.4f} m (trunk +x = head side)")
        print("  axis points down (-z) for both legs: + angle turns the toes clockwise seen from above, i.e. toward -y (right).")
        print("  So: left_hip_yaw + = toe IN, - = toe OUT; right_hip_yaw + = toe OUT, - = toe IN.")
    except Exception as e:  # noqa: BLE001
        print("  could not load MJCF:", e)


def collect():
    out = {}
    for g in GROUPS:
        W, S, slots = {}, {}, {}
        for name, d in R.load(g):
            t, cmd = d["t"], np.round(d["cmd"], 3)
            for a, b in R.runs(d):
                if d["mode"][a] != "walk":
                    continue
                c = cmd[a]
                k = np.arange(a, b + 1)[t[a:b + 1] >= t[a] + 1.0]
                if not len(k):
                    continue
                slot = d["policy"][a]
                if np.allclose(c, [0.25, 0, 0]):
                    W.setdefault(slot, []).append(d["q"][k])
                elif np.all(c == 0) and t[b] - t[a] >= 3.0 and R.tilt(d["gb"][a:b + 1]).max() < 30:
                    S.setdefault(slot, []).append(d["q"][k])
        out[g] = ({s: np.degrees(np.vstack(v)) for s, v in W.items()}, {s: np.degrees(np.vstack(v)) for s, v in S.items()})
    return out


def fmt(A, names):
    return " ".join(f"{n} {A[:, IDX[n]].mean():+6.1f}" for n in names)


def main():
    sign_convention()
    D = collect()
    print("\n== 1. index check at quiet stand (deg; default pose L_hip_pitch -26.2, L_ankle +26.0, R_hip_pitch +26.2,"
          " R_ankle -26.0)")
    for g in GROUPS:
        for s, A in sorted(D[g][1].items()):
            print(f"  {g:6s} slot {s:5s} n {len(A):6d}: {fmt(A, CHECK)}")
    # reference: walk61 slot with the most straight ticks
    ws = max(D["walk61"][0], key=lambda s: len(D["walk61"][0][s]))
    ss_ = max(D["walk61"][1], key=lambda s: len(D["walk61"][1][s]))
    refW, refS = D["walk61"][0][ws], D["walk61"][1][ss_]
    print(f"\n== 2. straight vx 0.25 (first 1 s of each run dropped) and quiet stand; reference walk61 slot {ws}/{ss_}")
    for label, i, ref in (("straight", 0, refW), ("stand", 1, refS)):
        for g in GROUPS:
            for s, A in sorted(D[g][i].items()):
                line = f"  {label:8s} {g:6s} slot {s:5s} n {len(A):6d}: {fmt(A, SHOW)}"
                if g != "walk61":
                    line += " | vs walk61: " + " ".join(f"{n} {A[:, IDX[n]].mean() - ref[:, IDX[n]].mean():+5.1f}" for n in SHOW)
                print(line)
    print("\n  what hipyaw.py printed as L / R was q[0] = R_ankle and q[9] = L_hip_yaw; same ticks here:")
    for g in GROUPS:
        for s, A in sorted(D[g][0].items()):
            print(f"  straight {g:6s} slot {s:5s}: q[0] (R_ankle) {A[:, 0].mean():+6.1f}  q[9] (L_hip_yaw) {A[:, 9].mean():+6.1f}")
    freeze()


def freeze():
    print("\n== 3. b1: the press near 63.4 s after the first walk row (largest leg-joint change per tick, rad)")
    name, d = R.load("b1")[0]
    t, mode, cmd, q = d["t"], d["mode"], np.round(d["cmd"], 3), d["q"]
    t0 = t[np.where(mode == "walk")[0][0]]
    RU = R.runs(d, by_slot=False)
    starts = [(a, b) for n, (a, b) in enumerate(RU) if n and mode[a] == "walk" and np.any(cmd[a] != 0)
              and np.all(cmd[RU[n - 1][0]] == 0)]
    a, b = min(starts, key=lambda ab: abs(t[ab[0]] - t0 - 63.4))
    tp = t[a] - t0
    print(f"  press at {tp:.2f} s, cmd {cmd[a].tolist()}, dur {t[b] - t[a] + 0.02:.2f} s, slot {d['policy'][a]}")
    k = np.where((t >= t[a] - 2.0) & (t < t[a]))[0]
    kk = np.r_[k[0] - 1, k]
    new = np.abs(np.diff(q[kk][:, :10], axis=0)).max(1)
    old_idx = [0, 1, 2, 3, 4, 9, 10, 11, 12, 13]
    old = np.abs(np.diff(q[kk][:, old_idx], axis=0)).max(1)
    rel = t[k] - t[a]
    for lo in np.arange(-2.0, 0.0, 0.2):
        m = (rel >= lo) & (rel < lo + 0.2)
        print(f"  {lo:+.1f}..{lo + 0.2:+.1f} s: legs (q[0:10]) max {new[m].max():.4f}  old freeze.py set max {old[m].max():.4f}"
              f"  mode {set(mode[k][m].tolist())} cmd {sorted(set(map(tuple, cmd[k][m].tolist())))}")
    for thr in (0.002, 0.005, 0.01):
        mv = np.where(new >= thr)[0]
        print(f"  last tick with a leg change >= {thr}: " + (f"{rel[mv[-1]]:+.2f} s before press" if len(mv) else "none in 2 s"))
    print(f"  zero-command run before the press starts {t[RU[[i for i, r in enumerate(RU) if r[0] == a][0] - 1][0]] - t[a]:+.2f} s")


if __name__ == "__main__":
    main()
