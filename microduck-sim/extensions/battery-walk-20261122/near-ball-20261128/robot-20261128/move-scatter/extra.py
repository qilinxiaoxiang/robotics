import json, math
import numpy as np
M = "/private/tmp/claude-501/-Users-xiangzheng--claude-spares-spare-9P1PwN/7837414e-450a-41b8-a0ff-e1697769b9a1/scratchpad/move-scatter/"
mv = {m["k"]: m for m in json.load(open(M + "moves.json"))}
z = np.load(M + "merged.npz"); T = z["t"]; GB = z["gb"]; GY = z["gyro"]; Q = z["q"]
Y = np.copy(z["yaw"]); ok = np.isfinite(Y); Y[ok] = np.unwrap(Y[ok])
backs = [m for m in mv.values() if m["prim"] == "back" and m["dur"] > 1.0]
d = np.array([m["dyaw"] for m in backs])
for name, f in (("L hip yaw0", lambda m: m["hipyaw0"][1]), ("R hip yaw0", lambda m: m["hipyaw0"][0]), ("gb0 x", lambda m: m["gb0"][0]),
                ("gb0 y", lambda m: m["gb0"][1]), ("idle", lambda m: min(m["idle"], 60)), ("bat", lambda m: m["bat"]),
                ("Lfirst", lambda m: 1.0 if m["first_lift"][0] == "L" else 0.0)):
    x = np.array([f(m) for m in backs], float)
    print(f"r(dyaw,{name}) = {np.corrcoef(x, d)[0, 1]:+.2f}   r(|dyaw|,{name}) = {np.corrcoef(x, np.abs(d))[0, 1]:+.2f}")
print("back |over|/|dyaw| median", np.median([abs(m["over"]) / max(abs(m["dyaw"]), 1) for m in backs]).round(2),
      "| yaw at cmd end minus start:", [round(m["dyaw"] - m["over"], 1) for m in backs])
# ripple and end-rate with finite yaw only
rip = []; endr = []
for m in mv.values():
    stepping_turn = m["prim"].startswith("turn") and m["dur"] > 2.5 and abs(m["dyaw"]) > 20
    if not (stepping_turn or (m["prim"] == "back" and m["dur"] > 1)):
        continue
    a = np.searchsorted(T, m["t0"] + 0.3); b = np.searchsorted(T, m["t0"] + m["dur"])
    y = np.degrees(Y[a:b]); y = y[np.isfinite(y)]
    k = 25; ma = np.convolve(y, np.ones(k) / k, mode="valid"); rip.append(np.std(y[k // 2:k // 2 + len(ma)] - ma))
    if stepping_turn:
        g = GY[b - 15:b]; up = -GB[b - 15:b] / np.linalg.norm(GB[b - 15:b], axis=1)[:, None]
        endr.append(math.degrees(np.mean(np.sum(g * up, 1))) * np.sign(m["vth"]))
print(f"yaw ripple while stepping: median {np.median(rip):.2f} deg, max {np.max(rip):.2f}, n{len(rip)}")
print("gyro yaw rate in last 0.3 s of stepping turns (signed):", np.round(np.mean(endr), 1), "+-", np.round(np.std(endr), 1), "n", len(endr))
# cmd x time fits on the landmark moves
fw = [(mv[20]["dur"], mv[20]["lm"]["dx"]), (mv[29]["dur"], mv[29]["lm"]["dx"])]
bk = [(mv[34]["dur"], mv[34]["lm"]["dx"]), (mv[2]["dur"], mv[2]["lm"]["dx"])]
for nm, P in (("fwd", fw), ("back", bk)):
    (t1, d1), (t2, d2) = P; v = (d2 - d1) / (t2 - t1); on = t1 - d1 / v
    print(f"{nm}: v_eff {v*100:+.1f} cm/s onset {on:.2f} s (2 points, exact fit)")
