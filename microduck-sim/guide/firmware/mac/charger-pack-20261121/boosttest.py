"""Drive the duck through turns in place with the spin boost levers and report what each did.

    python3 boosttest.py -0.5:1.25:1.0 -0.5:1.6:1.0 -0.5:1.25:1.5 [...]     each trial = vtheta:spin_max:yaw_gain[:seconds]

Per trial: 1.5 s at zero command, the turn, 2.5 s at zero command, then the newest brain log tail is read on the Mac.
Printed: degrees turned during the command (gyro about gravity), degrees it came back in the 2.5 s after, the mean turn
input, the largest tilt, and the mode at the end. A trial that leaves walk mode (tilt stop, fall) ends the run.
"""
import json
import math
import subprocess
import sys
import time


def sh(c):
    return subprocess.run(c, shell=True, capture_output=True, text=True, timeout=60).stdout


def send(cmd):
    j = json.dumps(cmd).replace('"', '\\"')
    sh(f"ssh a7z 'echo \"{j}\" > /tmp/duck_cmd.json.tmp && mv /tmp/duck_cmd.json.tmp /tmp/duck_cmd.json'")


def log(n):
    f = sh("ssh a7z 'ls -t /home/radxa/duck-logs/duck_wired_log_*.jsonl | head -1'").strip()
    out = []
    for line in sh(f"ssh a7z 'tail -n {n} {f}'").splitlines():
        if line.startswith("{"):
            try:
                out.append(json.loads(line))
            except ValueError:
                pass
    return out


def yaw_deg(rows):
    y = 0.0
    for a, b in zip(rows, rows[1:]):
        dt = b["t"] - a["t"]
        if dt < 0.1:
            g, gb = b.get("gyro_body") or [0, 0, 0], b["gb"]
            y += -(g[0] * gb[0] + g[1] * gb[1] + g[2] * gb[2]) * dt
    return math.degrees(y)


def trial(vt, smax, gain, dur):
    send({"mode": "walk", "vx": 0, "vy": 0, "vtheta": 0})
    time.sleep(1.5)
    cmd = {"mode": "walk", "vx": 0, "vy": 0, "vtheta": vt, "for_s": dur, "spin_max": smax, "yaw_gain": gain}
    send(cmd)
    time.sleep(dur + 2.5)
    rows = log(int((dur + 6) * 50))
    on = [i for i, r in enumerate(rows) if (r.get("cmd") or {}).get("vtheta") == vt and (r.get("cmd") or {}).get("spin_max") == smax
          and (r.get("cmd") or {}).get("yaw_gain") == gain and r.get("mode") == "walk"]
    if not on:
        print(f"vtheta {vt:+.2f} max {smax} gain {gain}: no ticks with this command in the log tail; mode now {rows[-1].get('mode') if rows else None}", flush=True)
        return False
    seg, after = rows[on[0]:on[-1] + 1], rows[on[-1]:]
    tilt = max(math.degrees(math.acos(max(-1.0, min(1.0, -r["gb"][2])))) for r in seg + after)
    turn = sum(r.get("turn") or 0 for r in seg) / len(seg)
    T = seg[-1]["t"] - seg[0]["t"]
    mode = rows[-1].get("mode")
    print(f"vtheta {vt:+.2f} max {smax} gain {gain}: {yaw_deg(seg):+6.1f} deg in {T:.1f} s ({yaw_deg(seg) / max(T, 0.1):+5.1f} deg/s), "
          f"back {yaw_deg(after):+5.1f} deg after, mean input {turn:+.2f}, max tilt {tilt:.0f} deg, mode {mode}", flush=True)
    return mode == "walk"


for spec in sys.argv[1:]:
    p = [float(x) for x in spec.split(":")]
    if not trial(p[0], p[1], p[2], p[3] if len(p) > 3 else 3.0):
        print("left walk mode: stopping the run", flush=True)
        break
send({"mode": "walk", "vx": 0, "vy": 0, "vtheta": 0})
