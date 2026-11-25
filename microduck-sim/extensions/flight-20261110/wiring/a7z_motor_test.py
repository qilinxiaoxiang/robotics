"""Spin each flight-pack fan alone at the same throttle and print its current, to tell a weak fan from an off-centre
mass (tip take-off try 12: front-right motor pinned near 1950, rear-left at 1150, yaw authority gone).

ArduPilot MAV_CMD_DO_MOTOR_TEST (209), disarmed, board output order (1 front-right, 2 rear-left, 3 front-left,
4 rear-right on the X frame). Someone holds the battery box on the floor. Run on the A7Z:
python3 a7z_motor_test.py [percent] [seconds]
"""
import os
import sys
import time

sys.path.insert(0, os.path.expanduser("~"))
import a7z_fc_hover as F  # noqa: E402

NAMES = {1: "front-right", 2: "rear-left", 3: "front-left", 4: "rear-right"}


def main():
    pct = float(sys.argv[1]) if len(sys.argv) > 1 else 30.0
    secs = float(sys.argv[2]) if len(sys.argv) > 2 else 3.0
    h = F.Hover()
    for mid, us in ((1, 100000), (36, 100000), (0, 1000000)):
        h.k.command(511, mid, us)
    h.pump(1.5)
    if h.st.get("armed"):
        raise SystemExit("FC is armed: disarm first")
    idle = h.st.get("amp", 0.0)
    print(f"idle current {idle:.1f} A, battery {h.st.get('volt', 0):.2f} V, test {pct:.0f} % for {secs:.0f} s each", flush=True)
    res = {}
    order = [int(x) for x in sys.argv[3].split(',')] if len(sys.argv) > 3 else [1, 2, 3, 4]
    for m in order:
        r = h.cmd(209, m, 0, pct, secs, 1, 2)
        if r != 0:
            print(f"motor {m} ({NAMES[m]}): FC refused the test (result {r})", flush=True)
            continue
        t, amps, pwm = time.time(), [], []
        while time.time() - t < secs + 0.3:
            h.pump(0.1)
            if time.time() - t > 1.0:   # skip spool-up
                amps.append(h.st.get("amp", 0.0) - idle)
                pwm.append(h.st.get("mot", (0, 0, 0, 0))[m - 1])
            print(f"  motor {m} {NAMES[m]:11s} pwm {h.st.get('mot', ())} current {h.st.get('amp', 0):5.1f} A", flush=True)
        res[m] = (sum(amps) / max(len(amps), 1), max(pwm) if pwm else 0)
        h.pump(1.5)
    print("RESULT (mean current above idle, after spool-up):", flush=True)
    for m, (a, p) in res.items():
        print(f"  {m} {NAMES[m]:11s} {a:5.2f} A at pwm {p}", flush=True)


if __name__ == "__main__":
    main()
