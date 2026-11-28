import json, math, sys
import numpy as np
M = "/private/tmp/claude-501/-Users-xiangzheng--claude-spares-spare-9P1PwN/7837414e-450a-41b8-a0ff-e1697769b9a1/scratchpad/move-scatter/"
mv = json.load(open(M + "moves.json"))
lo = json.load(open(M + "legodo.json"))
z = np.load(M + "merged.npz")
T = z["t"]; YAW = np.unwrap(z["yaw"]); CMD = z["cmd"]; GY = z["gyro"]; Q = z["q"]


def st(a):
    a = np.array(a, float)
    return f"n{len(a)} mean {a.mean():+.1f} sd {a.std(ddof=1) if len(a) > 1 else 0:.1f} [{a.min():+.1f},{a.max():+.1f}]"


# --- step backs: first vs second of a sequence
backs = [m for m in mv if m["prim"] == "back"]
prev_back_end = -1e9
print("STEP BACKS (k t dur dyaw over first/second gb0 hipyaw0(R,L) headpitch idle bat lift)")
for m in backs:
    second = (m["t0"] - prev_back_end) < 15
    m["second"] = second
    prev_back_end = m["t0"] + m["dur"]
    hp = None if not m["head"] else m["head"].get("head_pitch")
    print(f"  k{m['k']:2d} dur {m['dur']:.2f} dyaw {m['dyaw']:+6.1f} over {m['over']:+6.1f} {'2nd' if second else '1st'} gb0 {m['gb0']} hy {m['hipyaw0']}"
          f" hp {hp} idle {m['idle']:5.1f} bat {m['bat']} lift {m['first_lift']} tilt0 {m['tilt0']:.1f} tiltmax {m['tilt']:.1f}")
full = [m for m in backs if m["dur"] > 1.0]
print("back 1.2 s, all:", st([m["dyaw"] for m in full]), "| abs:", st([abs(m["dyaw"]) for m in full]))
print("  first:", st([m["dyaw"] for m in full if not m["second"]]), " second:", st([m["dyaw"] for m in full if m["second"]]))
print("  share of yaw after cmd end (over/dyaw):", st([m["over"] for m in full]))
print("back 0.3 s:", st([m["dyaw"] for m in backs if m["dur"] < 0.5]))
for p in ("turn_look", "turn_face", "turn_other"):
    L = [m for m in mv if m["prim"] == p]
    if L:
        print(p, "dyaw", st([m["dyaw"] for m in L]), "| deg/s of cmd", st([m["dyaw"] / m["dur"] for m in L]),
              "| signed overshoot", st([m["over"] * np.sign(m["vth"]) for m in L]))
tl = [m for m in mv if m["prim"].startswith("turn") and m["dur"] > 2.5]
moved = [m for m in tl if abs(m["dyaw"]) > 20]
stalled = [m for m in tl if abs(m["dyaw"]) <= 20]
print("turns >2.5 s: stepping (|dyaw|>20):", st([abs(m["dyaw"]) / m["dur"] for m in moved]), "deg/s; stalled:", [(m["k"], round(m["dyaw"], 1), round(m["gyro"], 2)) for m in stalled])
print("  overshoot (deg, signed + = keeps turning) stepping turns:", st([m["over"] * np.sign(m["vth"]) for m in moved]))
fw = [m for m in mv if m["prim"].startswith("fwd")]
print("fwd <2 s: dyaw", st([m["dyaw"] for m in fw]), "deg/s", st([m["dyaw"] / m["dur"] for m in fw]), [(m["k"], round(m["dur"], 2), m["vth"]) for m in fw])
print("tilt/gyro peaks: back", st([m["tilt"] for m in full]), st([m["gyro"] for m in full]), "| turns", st([m["tilt"] for m in moved]), "| fwd", st([m["tilt"] for m in fw]))

# --- landmark rows
print("\nLANDMARK MOVES (truth from the ball; IMU rotation used; error = method - truth, cm)")
for m in mv:
    if not m["lm"]:
        continue
    l = m["lm"]; dx, dy = l["dx"] * 100, l["dy"] * 100
    o = lo[str(m["k"])]["low"]; oc = lo[str(m["k"])]["cur"]
    a = m["acc"]
    print(f"  k{m['k']} {m['prim']} dur {m['dur']:.2f} truth ({dx:+.1f},{dy:+.1f}) imu {l['dpsi_imu']:+.1f} pivot-only {l['pivot_rot']:+.1f}"
          f" | leg-low ({o[0]*100:+.1f},{o[1]*100:+.1f}) err {math.hypot(o[0]*100-dx, o[1]*100-dy):.1f} | leg-cur err {math.hypot(oc[0]*100-dx, oc[1]*100-dy):.1f}"
          f" | acc ({a[0]*100:+.1f},{a[1]*100:+.1f}) err {math.hypot(a[0]*100-dx, a[1]*100-dy):.1f} vdrift {m['acc_vdrift']:.2f} m/s")

# --- stand noise: yaw at stand (cmd zero >3 s after any command, gyro small)
on = (np.abs(CMD[:, 0]) > 1e-3) | (np.abs(CMD[:, 2]) > 1e-3)
last_on = -1e9; quiet = np.zeros(len(T), bool)
for i in range(len(T)):
    if on[i]:
        last_on = T[i]
    quiet[i] = (not on[i]) and T[i] - last_on > 3 and np.abs(GY[i]).max() < 0.05
sd1, dr5 = [], []
i = 0
while i < len(T) - 260:
    if quiet[i:i + 250].all() and T[i + 249] - T[i] < 5.5:
        y = np.degrees(YAW[i:i + 250])
        dr5.append(y[-1] - y[0])
        for j in range(0, 250, 50):
            sd1.append(np.std(y[j:j + 50]))
        i += 250
    else:
        i += 25
print(f"\nSTAND yaw: 1 s sd median {np.median(sd1):.3f} deg (95th {np.percentile(sd1, 95):.3f}, n{len(sd1)}); 5 s drift median |{np.median(np.abs(dr5)):.2f}| deg, 95th {np.percentile(np.abs(dr5), 95):.2f}, n{len(dr5)}")
# yaw ripple within stepping (detrended with a 0.5 s moving average) during stepping turns and backs
rip = []
for m in moved + full:
    a = np.searchsorted(T, m["t0"] + 0.3); b = np.searchsorted(T, m["t0"] + m["dur"])
    y = np.degrees(YAW[a:b])
    if len(y) > 30:
        k = 25
        ma = np.convolve(y, np.ones(k) / k, mode="same")
        rip.append(np.std((y - ma)[k:-k]))
print(f"yaw ripple while stepping (sd about 0.5 s mean): median {np.median(rip):.2f} deg, max {np.max(rip):.2f}, n{len(rip)}")
# yaw rate at the instant the command ends (deg/s) and the yaw added after it, stepping turns
for m in moved:
    b = np.searchsorted(T, m["t0"] + m["dur"])
    r = np.degrees((YAW[b] - YAW[b - 10]) / (T[b] - T[b - 10]))
    m["rate_end"] = r
print("yaw rate in the last 0.2 s of a stepping turn:", st([m["rate_end"] * np.sign(m["vth"]) for m in moved]), "deg/s")
json.dump(mv, open(M + "moves_final.json", "w"), indent=1, default=float)
