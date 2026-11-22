"""One driven command, with the robot's own view saved before and after (same rule as seqtest.py: look at both frames
before the next command). Used to step the robot back to where a turn trial started.

    python3 drive_once.py VX VTHETA SECONDS      # e.g. -0.4 0 1.2 (seepick's robot-tested step back)

Frames go to $DUCK_FRAMES (default /tmp/duck-frames). Prints the heading change (gyro about gravity) and the largest tilt.
"""
import json, math, os, struct, subprocess, sys, time
def sh(c, t=60): return subprocess.run(c, shell=True, capture_output=True, text=True, timeout=t).stdout
def send(cmd):
    j = json.dumps(cmd).replace('"', '\\"')
    sh(f"ssh a7z 'echo \"{j}\" > /tmp/duck_cmd.json.tmp && mv /tmp/duck_cmd.json.tmp /tmp/duck_cmd.json'")
def frame(tag):
    d = os.environ.get("DUCK_FRAMES", "/tmp/duck-frames"); os.makedirs(d, exist_ok=True)
    raw = subprocess.run(["ssh", "-o", "ConnectTimeout=8", "a7z", "cat /dev/shm/a7z_cam.bgr"], capture_output=True, timeout=30).stdout
    if len(raw) != 16 + 640 * 360 * 3: print(f"frame {tag}: NO FRAME ({len(raw)} bytes): do not drive blind"); return None
    pix = raw[16:]; rgb = bytearray(len(pix)); rgb[0::3], rgb[1::3], rgb[2::3] = pix[2::3], pix[1::3], pix[0::3]
    base = os.path.join(d, time.strftime("%H%M%S") + "_" + tag)
    open(base + ".ppm", "wb").write(b"P6\n640 360\n255\n" + bytes(rgb))
    subprocess.run(["sips", "-s", "format", "png", base + ".ppm", "--out", base + ".png"], capture_output=True)
    print(f"LOOK AT frame {tag}: {base}.png", flush=True); return base + ".png"
if len(sys.argv) != 4: sys.exit(__doc__)
vx, vth, secs = float(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3])
if secs > 6 or abs(vx) > 0.4 or abs(vth) > 0.5: sys.exit("drive_once: at most 6 s, |vx| 0.4, |vtheta| 0.5")
log = sh("ssh a7z 'ls -t /home/radxa/duck-logs/duck_wired_log_*.jsonl | head -1'").strip()
try: mode = json.loads(sh(f"ssh a7z 'tail -n 1 {log}'")).get("mode")
except ValueError: mode = None
if mode != "walk": sys.exit(f"drive_once: brain mode is {mode}, not walk: not driving")
if frame("before") is None: sys.exit(1)
zero = {"mode": "walk", "vx": 0, "vy": 0, "vtheta": 0}
t0 = time.time(); send(dict(zero, vx=vx, vtheta=vth, for_s=secs)); time.sleep(secs + 2.0); send(zero)
frame("after")
n = int((time.time() - t0 + 3) * 52)
rows = [json.loads(l) for l in sh(f"ssh a7z 'tail -n {n} {log}'").splitlines() if l.startswith("{") and l.rstrip().endswith("}")]
h = 0.0; tilt = 0.0
for a, b in zip(rows, rows[1:]):
    dt = b["t"] - a["t"]
    if dt < 0.1:
        g, gb = b.get("gyro_body") or [0, 0, 0], b["gb"]
        h += -math.degrees(g[0] * gb[0] + g[1] * gb[1] + g[2] * gb[2]) * dt
    tilt = max(tilt, math.degrees(math.acos(max(-1.0, min(1.0, -b["gb"][2])))))
print(f"vx {vx} vtheta {vth} for {secs} s: heading change {h:+.0f} deg, largest tilt {tilt:.0f} deg, mode now {rows[-1].get('mode') if rows else None}")
