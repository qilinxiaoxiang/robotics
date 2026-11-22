"""Turn the head to each yaw given (rad, +left, at most 1.4), save the camera frame there, then bring the head home.
Used before a backward step: the camera sees only forward, the head can look over each shoulder.

    python3 look.py 1.4 -1.4        # frames to $DUCK_FRAMES (default /tmp/duck-frames)
"""
import json, os, subprocess, sys, time
def sh(c, t=60): return subprocess.run(c, shell=True, capture_output=True, text=True, timeout=t).stdout
def send(cmd):
    j = json.dumps(cmd).replace('"', '\\"')
    sh(f"ssh a7z 'echo \"{j}\" > /tmp/duck_cmd.json.tmp && mv /tmp/duck_cmd.json.tmp /tmp/duck_cmd.json'")
def frame(tag):
    d = os.environ.get("DUCK_FRAMES", "/tmp/duck-frames"); os.makedirs(d, exist_ok=True)
    raw = subprocess.run(["ssh", "-o", "ConnectTimeout=8", "a7z", "cat /dev/shm/a7z_cam.bgr"], capture_output=True, timeout=30).stdout
    if len(raw) != 16 + 640 * 360 * 3: print(f"frame {tag}: NO FRAME ({len(raw)} bytes)"); return None
    pix = raw[16:]; rgb = bytearray(len(pix)); rgb[0::3], rgb[1::3], rgb[2::3] = pix[2::3], pix[1::3], pix[0::3]
    base = os.path.join(d, time.strftime("%H%M%S") + "_" + tag)
    open(base + ".ppm", "wb").write(b"P6\n640 360\n255\n" + bytes(rgb))
    subprocess.run(["sips", "-s", "format", "png", base + ".ppm", "--out", base + ".png"], capture_output=True)
    print(f"LOOK AT frame {tag}: {base}.png", flush=True); return base + ".png"
yaws = [float(a) for a in sys.argv[1:]]
if not yaws or any(abs(y) > 1.4 for y in yaws): sys.exit(__doc__)
zero = {"mode": "walk", "vx": 0, "vy": 0, "vtheta": 0}
for y in yaws:
    send(dict(zero, head={"head_yaw": y})); time.sleep(2.5)
    frame(f"look{y:+.1f}")
send(zero); time.sleep(2.0); frame("look_home")
