"""Right turn in bursts: python3 burst.py ON_S OFF_S N [spin_vx] [vtheta]. Prints the heading after every burst and rest."""
import json, math, subprocess, sys, time
def sh(c): return subprocess.run(c, shell=True, capture_output=True, text=True, timeout=90).stdout
def send(cmd):
    j = json.dumps(cmd).replace('"', '\\"')
    sh(f"ssh a7z 'echo \"{j}\" > /tmp/duck_cmd.json.tmp && mv /tmp/duck_cmd.json.tmp /tmp/duck_cmd.json'")
on, off, n = float(sys.argv[1]), float(sys.argv[2]), int(sys.argv[3])
svx = float(sys.argv[4]) if len(sys.argv) > 4 else 0.0
vt = float(sys.argv[5]) if len(sys.argv) > 5 else -0.5
zero = {"mode": "walk", "vx": 0, "vy": 0, "vtheta": 0}
send(zero); time.sleep(1.2); t0 = time.time()
for k in range(n):
    send(dict(zero, vtheta=vt, for_s=on, spin_vx=svx)); time.sleep(on)
    send(zero); time.sleep(off)
time.sleep(2.0)
f = sh("ssh a7z 'ls -t /home/radxa/duck-logs/duck_wired_log_*.jsonl | head -1'").strip()
rows = [json.loads(l) for l in sh(f"ssh a7z 'tail -n {int((time.time() - t0 + 3) * 52)} {f}'").splitlines() if l.startswith("{") and l.rstrip().endswith("}")]
h = 0.0; out = []; prev = None; tilt = 0
for a, b in zip(rows, rows[1:]):
    dt = b["t"] - a["t"]
    if dt < 0.1: h += -math.degrees(sum(g * x for g, x in zip(b["gyro_body"], b["gb"]))) * dt
    tilt = max(tilt, math.degrees(math.acos(max(-1.0, min(1.0, -b["gb"][2])))))
    st = bool((b.get("cmd") or {}).get("vtheta"))
    if prev is not None and st != prev: out.append(f"{'on ' if st else 'off'}@{h:+.0f}")
    prev = st
T = rows[-1]["t"] - rows[0]["t"]
print(f"bursts {on}s on / {off}s off x{n} vx {svx} vth {vt}: net {h:+.0f} deg in {n * (on + off):.0f} s = {h / (n * (on + off)):+.1f} deg/s, max tilt {tilt:.0f}, mode {rows[-1].get('mode')}\n  " + " ".join(out))
