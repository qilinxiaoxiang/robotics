"""Straighten the duck on its hips until the flight pack's fans stand vertical, then exit holding that pose.

Shawn 2026-11-24: "你可以调踝关节或者肩关节，让它往后，一直站到差不多水平再起飞". The brain (walk_wired.py, stand mode)
takes hip overrides from /tmp/duck_cmd.json and ramps to each over 1.5 s. Hips are used because they move the mass
centre back least per degree of trunk rotation (TIP-POINT-TAKEOFF.md). Steps of 0.01 rad (0.58 deg) every 1.7 s
until the FC pitch reaches the target (default -1.0 deg; fans-vertical reference +0.9). Stops and backs off 0.03 rad
if the FC sees a nose-up rate over 8 deg/s twice in a row (the backward tip starting), and reverts if three steps
moved the pitch the wrong way. Run on the A7Z: python3 a7z_lean_back.py [target_deg] [start_d]. Exit 0 = level, else not.
"""
import json
import os
import sys
import time

sys.path.insert(0, os.path.expanduser("~"))
import a7z_fc_hover as F  # noqa: E402

CMD = "/tmp/duck_cmd.json"
R0, L0 = 0.4579, -0.4579      # STAND hip pitch (right, left), model rad; d > 0 straightens the trunk
STEP, DMAX, DWELL = 0.01, 0.26, 1.7


def write(d):
    tmp = CMD + ".lean.tmp"
    with open(tmp, "w") as f:
        json.dump({"mode": "stand", "right_hip_pitch": round(R0 - d, 4), "left_hip_pitch": round(L0 + d, 4)}, f)
    os.replace(tmp, CMD)


def main():
    target = float(sys.argv[1]) if len(sys.argv) > 1 else -1.0
    with open(CMD) as f:
        if json.load(f).get("mode") != "stand":
            raise SystemExit("brain is not in stand mode")
    h = F.Hover()
    h.k.command(511, 30, 50000)   # ATTITUDE at 20 Hz
    h.pump(1.5)
    p0 = h.st.get("pitch")
    if p0 is None:
        raise SystemExit("no FC attitude")
    print(f"start FC pitch {p0:+.1f} roll {h.st.get('roll', 0):+.1f}, target {target:+.1f}", flush=True)
    d, fast = (float(sys.argv[2]) if len(sys.argv) > 2 else 0.0), 0   # resume from the hip override in force
    d0 = d
    sign = 1.0 if h.st["pitch"] < target else -1.0   # +1 straighten (nose up), -1 lean forward (try 11 landed at +6.3)
    while (h.st["pitch"] - target) * sign < 0 and abs(h.st["pitch"] - target) > 1.0:
        if d >= DMAX - 1e-9 or d <= -0.10 + 1e-9:
            print(f"reached hip d {d:+.2f} without the target: pitch {h.st['pitch']:+.1f}", flush=True)
            sys.exit(4)
        d += sign * STEP
        write(d)
        t, prev, pt = time.time(), h.st["pitch"], time.time()
        while time.time() - t < DWELL:
            h.pump(0.05)
            now = time.time()
            rate = (h.st["pitch"] - prev) / max(now - pt, 1e-3)
            prev, pt = h.st["pitch"], now
            fast = fast + 1 if rate * sign > 8.0 else 0
            if fast >= 2:
                d = d - sign * 0.03
                write(d)
                print(f"TIP: nose-up {rate:+.1f} deg/s at pitch {h.st['pitch']:+.1f}; backed off to hip d {d:+.2f}", flush=True)
                sys.exit(2)
        print(f"hip d {d:+.2f}  FC pitch {h.st['pitch']:+.1f}  roll {h.st.get('roll', 0):+.1f}", flush=True)
        if abs(d - d0) >= 3 * STEP - 1e-9 and (h.st["pitch"] - p0) * sign < -1.0:
            write(d0)
            print("pitch moved the wrong way: reverted to the start pose", flush=True)
            sys.exit(3)
    print(f"LEVEL: hip d {d:+.2f}, FC pitch {h.st['pitch']:+.1f}; holding this pose", flush=True)


if __name__ == "__main__":
    main()
