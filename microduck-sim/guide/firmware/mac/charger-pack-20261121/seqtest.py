"""Compare spin boost settings from the same start: each trial turns left (plain) LEFT_S, rests, then turns right
RIGHT_S with the trial's spin_max:yaw_gain, rests. Afterwards the brain log is copied and the absolute heading
(gyro about gravity, integrated over the whole log) is printed second by second for every right turn.

    python3 seqtest.py 1.25:1.0 1.6:1.0 1.25:1.6 [--left 2.5] [--right 8]
"""
import json, math, subprocess, sys, time, os
def sh(c, t=120): return subprocess.run(c, shell=True, capture_output=True, text=True, timeout=t).stdout
def send(cmd):
    j = json.dumps(cmd).replace('"', '\\"')
    sh(f"ssh a7z 'echo \"{j}\" > /tmp/duck_cmd.json.tmp && mv /tmp/duck_cmd.json.tmp /tmp/duck_cmd.json'")
def mode_now():
    f = sh("ssh a7z 'ls -t /home/radxa/duck-logs/duck_wired_log_*.jsonl | head -1'").strip()
    try: return json.loads(sh(f"ssh a7z 'tail -n 1 {f}'")).get("mode"), f
    except ValueError: return None, f
args = sys.argv[1:]; LEFT_S, RIGHT_S = 2.5, 8.0
if "--left" in args: i = args.index("--left"); LEFT_S = float(args[i + 1]); del args[i:i + 2]
if "--right" in args: i = args.index("--right"); RIGHT_S = float(args[i + 1]); del args[i:i + 2]
RIGHT_FIRST = "--right-first" in args
if RIGHT_FIRST: args.remove("--right-first")
zero = {"mode": "walk", "vx": 0, "vy": 0, "vtheta": 0}
# One trial per call, with the robot's own view saved before and after: the caller looks at both frames before the next
# trial. 2026-11-21: five trials in one call pushed the robot into a bean bag after trial 2 and nobody looked (the same
# day it had walked into a corner the same way); trials 3 to 5 measured the bean bag.
if len(args) != 1:
    sys.exit("seqtest: one trial per call. Look at the frame it saves (where is the robot, what is in front of it) before the next one.")
def frame(tag):
    import struct
    d = os.environ.get("DUCK_FRAMES", "/tmp/duck-frames"); os.makedirs(d, exist_ok=True)
    raw = subprocess.run(["ssh", "-o", "ConnectTimeout=8", "a7z", "cat /dev/shm/a7z_cam.bgr"], capture_output=True, timeout=30).stdout
    if len(raw) != 16 + 640 * 360 * 3: print(f"frame {tag}: NO FRAME ({len(raw)} bytes): do not drive blind"); return None
    pix = raw[16:]; rgb = bytearray(len(pix)); rgb[0::3], rgb[1::3], rgb[2::3] = pix[2::3], pix[1::3], pix[0::3]
    base = os.path.join(d, time.strftime("%H%M%S") + "_" + tag)
    open(base + ".ppm", "wb").write(b"P6\n640 360\n255\n" + bytes(rgb))
    subprocess.run(["sips", "-s", "format", "png", base + ".ppm", "--out", base + ".png"], capture_output=True)
    print(f"LOOK AT frame {tag}: {base}.png", flush=True); return base + ".png"
# Zero command first, then the frame: a command without "head" brings the head home, so the frame shows what is in front
# of the body. 2026-11-21 19:24 the name-call program had the head scanning 80 deg to the side when the frame was taken.
send(zero); time.sleep(3.0)
if frame("before") is None: sys.exit(1)
t_run = time.time()
for spec in args:
    smax, gain, svx = (list(float(x) for x in spec.split(":")) + [0.0])[:3]
    # --right-first: right turn, then left (the lead is on the robot's left: a left turn first winds it). A side with 0 s is skipped.
    for side in (("R", "L") if RIGHT_FIRST else ("L", "R")):
        if side == "L" and LEFT_S > 0:
            # the hold-back speed (third value of the trial) applies to the left turn too; clamp and gain stay plain
            send(dict(zero, vtheta=0.5, for_s=LEFT_S, spin_vx=svx)); time.sleep(LEFT_S + 2.5)
        if side == "R" and RIGHT_S > 0:
            send(dict(zero, vtheta=-0.5, for_s=RIGHT_S, spin_max=smax, yaw_gain=gain, spin_vx=svx)); time.sleep(RIGHT_S + 2.5)
    m, f = mode_now(); print(f"trial {spec}: mode {m}", flush=True)
    if m != "walk": print("left walk mode: stopping"); break
send(zero)
frame("after")
m, f = mode_now()
n = int((time.time() - t_run + 5) * 52)
rows = [json.loads(l) for l in sh(f"ssh a7z 'tail -n {n} {f}'").splitlines() if l.startswith("{") and l.rstrip().endswith("}")]
h = 0.0; H = [0.0]
for a, b in zip(rows, rows[1:]):
    dt = b["t"] - a["t"]
    if dt < 0.1:
        g, gb = b.get("gyro_body") or [0, 0, 0], b["gb"]
        h += -math.degrees(g[0] * gb[0] + g[1] * gb[1] + g[2] * gb[2]) * dt
    H.append(h)
i = 0
while i < len(rows):
    c = rows[i].get("cmd") or {}
    if rows[i].get("mode") == "walk" and c.get("vtheta") and not c.get("vx"):
        j = i
        while j + 1 < len(rows) and (rows[j + 1].get("cmd") or {}) == c and rows[j + 1].get("mode") == "walk": j += 1
        t0 = rows[i]["t"]; marks = []; k = i
        for s in range(0, int(rows[j]["t"] - t0) + 1):
            while k < j and rows[k]["t"] - t0 < s: k += 1
            marks.append(f"{H[k]:+.0f}")
        after = [x for x in range(j, len(rows)) if rows[x]["t"] - rows[j]["t"] <= 2.3]
        tilt = max(math.degrees(math.acos(max(-1.0, min(1.0, -rows[x]["gb"][2])))) for x in range(i, after[-1] + 1))
        inp = sum(rows[x].get("turn") or 0 for x in range(i, j + 1)) / (j - i + 1)
        print(f"{'RIGHT' if c['vtheta'] < 0 else 'LEFT '} max {c.get('spin_max', 1.25)} gain {c.get('yaw_gain', 1.0)} vx {c.get('spin_vx', 0.0)}: heading {H[i]:+.0f} -> {H[j]:+.0f} "
              f"({rows[j]['t'] - t0:.1f} s), back to {H[after[-1]]:+.0f}, input {inp:+.2f}, tilt {tilt:.0f} | each s: {' '.join(marks)}", flush=True)
        i = j + 1
    else: i += 1
