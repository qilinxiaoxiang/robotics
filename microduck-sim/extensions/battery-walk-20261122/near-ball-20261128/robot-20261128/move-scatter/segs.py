"""Merge the compact brain arrays (dedupe by t), find command segments, print a summary. Saves merged.npz."""
import sys, math, json
import numpy as np
sys.path.insert(0, "/Users/xiangzheng/code/robotics/microduck-sim/guide/firmware/mac")
from walk_brain import body_quat, yaw_of

M = "/private/tmp/claude-501/-Users-xiangzheng--claude-spares-spare-9P1PwN/7837414e-450a-41b8-a0ff-e1697769b9a1/scratchpad/move-scatter/"
names = ["q0r_lean_all", "q0r_leanimu_all", "back_t1", "back_t2", "back_t3", "fresh", "e2e", "ecdiag_placeholder"]
names = ["q0r_lean_all", "q0r_leanimu_all", "back_t1", "back_t2", "back_t3", "fresh", "e2e", "e2ecdiag", "e2ec"]
parts = {}
for n in names:
    z = np.load(M + n + ".npz")
    d = {k: z[k] for k in z.files}
    d["src"] = np.array([n] * len(d["t"]))
    parts[n] = d
keys = list(parts["back_t1"].keys())
cat = {k: np.concatenate([parts[n][k] for n in names]) for k in keys}
o = np.argsort(cat["t"], kind="stable")
cat = {k: v[o] for k, v in cat.items()}
keep = np.concatenate([[True], np.diff(cat["t"]) > 1e-4])
cat = {k: v[keep] for k, v in cat.items()}
# yaw from quat (walk_brain convention), unwrapped per contiguous block
yaw = np.array([yaw_of(body_quat(list(qq))) if np.all(np.isfinite(qq)) else np.nan for qq in cat["quat"]])
cat["yaw"] = yaw
np.savez_compressed(M + "merged.npz", **cat)
t = cat["t"]; c = cat["cmd"]
print("rows", len(t), "gaps>1s:", [(round(t[i], 1), round(t[i + 1] - t[i], 1)) for i in np.where(np.diff(t) > 1)[0]])
on = (np.abs(c[:, 0]) > 1e-3) | (np.abs(c[:, 1]) > 1e-3) | (np.abs(c[:, 2]) > 1e-3)
segs = []
i = 0
while i < len(t):
    if on[i]:
        j = i
        while j + 1 < len(t) and on[j + 1] and t[j + 1] - t[j] < 0.2:
            j += 1
        segs.append((i, j))
        i = j + 1
    else:
        i += 1
print("segments", len(segs))
out = []
for (i, j) in segs:
    vx = c[i:j + 1, 0]; vth = c[i:j + 1, 2]
    prev_idle = t[i] - (t[segs[segs.index((i, j)) - 1][1]] if segs.index((i, j)) > 0 else t[0])
    out.append(dict(i=int(i), j=int(j), t0=float(t[i]), dur=float(t[j] - t[i] + 0.02), vx=[float(vx.min()), float(vx.max())],
                    vth=[float(vth.min()), float(vth.max())], vy=float(np.abs(c[i:j + 1, 1]).max()), idle_before=float(prev_idle),
                    src=str(cat["src"][i]), mode=str(cat["mode"][i]), pol=str(cat["pol"][i])))
json.dump(out, open(M + "segs.json", "w"), indent=0)
for s in out:
    print(f"{s['t0']:.2f} {s['src']:16s} dur {s['dur']:5.2f} vx {s['vx'][0]:+.2f}..{s['vx'][1]:+.2f} vth {s['vth'][0]:+.2f}..{s['vth'][1]:+.2f} vy {s['vy']:.2f} idle {s['idle_before']:5.1f} {s['mode']} {s['pol']}")
