"""Reading 3 (backing up vs straight forward) from the extract.py caches. Mac mini. Usage: python backing.py
Presses: walk mode, same command key, rows <= 0.1 s apart (feel.py rule), >= 2.5 s; window = press start + 0.5 s to end.
Kinds: back = vx < 0, vy 0, vtheta 0; fwd = vx 0.25, vy 0, vtheta 0.
Step rate: feel.py steps(): zero crossings of the knee difference q[6]-q[1] (mean removed) / 2 / window length.
Speed: turn-load-20261121/yardstick/odo2.py leg odometry (stance foot fixed, as-built current model kinematics) on the
rows t0-1.5 .. t1+0.3 of each press (checkup.py odometry() slice), then checkup.py's trunk-frame forward sum over the
window divided by its length. Leg odometry assumes no foot slip and under-reads forward walking by about a third, so only
the backward/forward ratio is comparable across policies."""
import glob, json, math, os, subprocess
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
CACHE = os.path.join(HERE, "cache")
WORK = os.path.join(HERE, "odo_work")
ODO2 = os.path.abspath(os.path.join(HERE, "..", "..", "..", "turn-load-20261121", "yardstick", "odo2.py"))
SIM = os.path.expanduser("~/code/robotics/microduck-sim")
PY = os.path.expanduser("~/.venvs/microduck-dyn/bin/python")
GROUPS = ["walk61", "walk61_650pack", "b2", "a1", "a2", "b1"]


def manifest():
    cur = json.load(open(os.path.join(SIM, "microduck_rl", "cmu", "model", "current.json")))
    return os.path.join(SIM, "microduck_rl", "cmu", cur["mass_manifest"].split("cmu/", 1)[1])


def presses(d):
    t, mode, cmd = d["t"], d["mode"], np.round(d["cmd"], 3)
    out, cur = [], None
    for i in range(len(t)):
        if mode[i] != "walk" or not np.any(cmd[i] != 0) or np.any(np.isnan(cmd[i])):
            continue
        if cur and t[i] - t[cur[1]] <= 0.1 and np.array_equal(cmd[i], cmd[cur[0]]):
            cur[1] = i
        else:
            if cur:
                out.append(cur)
            cur = [i, i]
    if cur:
        out.append(cur)
    return out


def steps_hz(q, t):
    x = q[:, 6] - q[:, 1]; x = x - x.mean()
    return (np.sign(x[1:]) != np.sign(x[:-1])).sum() / 2 / (t[-1] - t[0])


def main():
    os.makedirs(WORK, exist_ok=True)
    man = manifest()
    print("odometry model manifest:", os.path.basename(man))
    for g in GROUPS:
        res = {"back": [], "fwd": []}
        BACKLIST = []
        for f in sorted(glob.glob(os.path.join(CACHE, g + "__*.npz"))):
            d = dict(np.load(f)); t, cmd = d["t"], np.round(d["cmd"], 3)
            sel = []
            for a, b in presses(d):
                vx, vy, vt = cmd[a]
                if vx < 0 and vy == 0 and vt == 0:
                    BACKLIST.append(f"{os.path.basename(f)} vx {vx:+.2f} dur {t[b] - t[a] + 0.02:.2f}")
                need = 1.5 if vx < 0 else 2.5   # backward presses were short on some days: >= 1.5 s (window >= 1.0 s)
                if t[b] - t[a] < need or vy != 0 or vt != 0:
                    continue
                kind = "back" if vx < 0 else ("fwd" if abs(vx - 0.25) < 0.005 else None)
                if kind:
                    sel.append((kind, float(vx), t[a], t[b]))
            if not sel:
                continue
            tag = os.path.basename(f).replace(".npz", "")
            sl, o2 = os.path.join(WORK, tag + "_slice.jsonl"), os.path.join(WORK, tag + "_o2.json")
            keep = np.zeros(len(t), bool)
            for _, _, a, b in sel:
                keep |= (t >= a - 1.5) & (t <= b + 0.3)
            with open(sl, "w") as h:
                for i in np.where(keep)[0]:
                    h.write(json.dumps(dict(t=float(t[i]), q=d["q"][i].tolist(), gb=d["gb"][i].tolist(),
                                            gyro_body=d["gyro"][i].tolist(), mode=str(d["mode"][i]),
                                            cmd=dict(vx=float(cmd[i][0]), vy=float(cmd[i][1]), vtheta=float(cmd[i][2])))) + "\n")
            p = subprocess.run([PY, ODO2, sl, man, o2], capture_output=True, text=True, timeout=170)
            if p.returncode != 0:
                print(g, tag, "odo2 failed:", (p.stderr.strip().splitlines() or ["?"])[-1]); continue
            o = json.load(open(o2)); ot = np.array([r["t"] for r in o])
            for kind, vx, a, b in sel:
                k = np.where((ot >= a + 0.5) & (ot <= b))[0]
                w = (t >= a + 0.5) & (t <= b)
                if len(k) < 40:
                    continue
                bf = 0.0
                for x in range(k[0] + 1, k[-1] + 1):
                    dx, dy = o[x]["x"] - o[x - 1]["x"], o[x]["y"] - o[x - 1]["y"]
                    yy = o[x - 1]["yaw"]
                    bf += math.cos(yy) * dx + math.sin(yy) * dy
                T = ot[k[-1]] - ot[k[0]]
                res[kind].append((vx, bf / T, steps_hz(d["q"][w], t[w]), T))
        line = f"{g:7s}"
        med = {}
        for kind in ("fwd", "back"):
            L = res[kind]
            if not L:
                line += f" | {kind} n 0"; continue
            vxs = sorted({round(v[0], 3) for v in L})
            med[kind] = float(np.median([v[1] for v in L]))
            line += (f" | {kind} n {len(L)} cmd vx {vxs} odo speed med {med[kind]:+.3f} m/s "
                     f"(range {min(v[1] for v in L):+.3f}..{max(v[1] for v in L):+.3f}) step {np.median([v[2] for v in L]):.2f} Hz")
        if len(med) == 2 and med["fwd"] != 0:
            line += f" | back/fwd speed ratio {med['back'] / med['fwd']:+.2f}"
        print(line, flush=True)
        print(f"{g:7s} all backward presses (any length): {len(BACKLIST)}: " + "; ".join(BACKLIST[:12]), flush=True)


if __name__ == "__main__":
    main()
