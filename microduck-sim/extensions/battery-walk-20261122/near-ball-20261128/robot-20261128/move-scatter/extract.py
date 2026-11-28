"""Stream one brain jsonl into a compact npz (one file at a time). Prints key union and cmd key union."""
import json, sys, os
import numpy as np

src, dst = sys.argv[1], sys.argv[2]
keys, ckeys = {}, {}
T, Q, GB, GY, QU, AC, CMD, CUR, BAT, MODE, POL, HEAD = ([] for _ in range(12))
bad = 0
for line in open(src):
    try:
        d = json.loads(line)
    except Exception:
        bad += 1
        continue
    if "t" not in d or "q" not in d:
        bad += 1
        continue
    for k in d:
        keys[k] = keys.get(k, 0) + 1
    c = d.get("cmd") or {}
    for k in c:
        ckeys[k] = ckeys.get(k, 0) + 1
    T.append(d["t"]); Q.append(d["q"][:14])
    GB.append(d.get("gb") or [np.nan] * 3)
    GY.append(d.get("gyro_body") or [np.nan] * 3)
    QU.append(d.get("quat") or [np.nan] * 4)
    AC.append(d.get("acc") or [np.nan] * 3)
    CMD.append([c.get("vx") or 0.0, c.get("vy") or 0.0, c.get("vtheta") or 0.0, c.get("for_s") or 0.0])
    cu = d.get("cur_ma") or [np.nan] * 14
    CUR.append([np.nan if v is None else v for v in cu[:14]])
    BAT.append(d.get("battery_dv") if d.get("battery_dv") is not None else np.nan)
    MODE.append(str(c.get("mode")) + "|" + str(d.get("mode")))
    POL.append(str(d.get("policy")))
    HEAD.append(json.dumps(c.get("head")))
np.savez_compressed(dst, t=np.array(T), q=np.array(Q, float), gb=np.array(GB, float), gyro=np.array(GY, float),
                    quat=np.array(QU, float), acc=np.array(AC, float), cmd=np.array(CMD, float),
                    cur=np.array(CUR, float), bat=np.array(BAT, float), mode=np.array(MODE), pol=np.array(POL),
                    head=np.array(HEAD))
print(os.path.basename(src), "rows", len(T), "bad", bad, "t", round(T[0], 2), round(T[-1], 2))
print(" keys:", sorted(keys))
print(" cmd keys:", ckeys)
print(" policies:", sorted(set(POL)), "modes:", sorted(set(MODE))[:10])
