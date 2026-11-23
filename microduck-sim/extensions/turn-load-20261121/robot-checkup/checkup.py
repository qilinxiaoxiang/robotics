"""Robot checkup for one walking policy (stage T1, turn-load-20261121/TRAIN-CONTRACT.json). Run through checkup.sh.

    checkup.py run POLICY_NAME [--bank TEXT] [--no-pause]
                                               at the robot: stand, walk x3, then right/left alternating x3 each, back to
                                               zero command; before every item after the first walk the zero command is
                                               held and the operator puts the duck back and presses Enter (--no-pause
                                               skips that, for a robot off the charging lead)
    checkup.py run POLICY_NAME --profile s1 [...]
                                               the S1 pass line (battery-walk-20261122): stand 15 s x3 (each opened by
                                               the S1_NUDGE so the walk slot, the new model, runs it), walk 20 s x3
                                               each with a 3 s release window recorded as walkN_release, the same six
                                               turns; rows carry "profile": "s1"; --from ITEM starts at that item (after
                                               a stop, the run prints the command that continues from the next item)
    checkup.py replay LOGFILE [--min-s S]      the same numbers from a brain log already on this Mac

Commands go to walk_wired.py's control file /tmp/duck_cmd.json on the A7Z (atomic rename, as t1_robot_test.py). After
each segment only `tail -n N` of the brain log is copied off over ssh; nothing is parsed or loaded on the A7Z (2 GB
RAM; 2026-10-30 a log read there stalled the brain and the robot fell). The numbers are computed on this Mac:

- degrees: heading from the gyro about gravity, integrated over the commanded window (odo2.py's formula, so it equals
  segmetrics.jsonl `hd`); `back` is the heading 2.3 s after the command ended, as seqtest.py prints it.
- forward_cm / left_cm / steps: leg odometry by the unchanged yardstick/odo2.py (joint angles through the as-built
  model, stance foot assumed not to slide, about 35 % low on straight walks), trunk-frame sums as fwd-robot/fc_metrics.py.
  odo2.py needs numpy and mujoco: it runs in ~/.venvs/microduck-dyn (or $CHECKUP_ODO_PY); without it the line says so.
- tilt: largest angle between body gravity and straight down; stop: the brain left walk mode (its tilt or action guard
  writes {"mode": "stand"}); jumps: ticks where any action moved more than 0.5 rad (compare_walks.py).
Segments are cut as fwd-robot/fc_scan.py cuts them: same command, rows less than 0.2 s apart.
"""
import json
import math
import os
import statistics
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.abspath(os.path.join(HERE, "..", "..", ".."))           # microduck-sim
ODO2 = os.path.join(HERE, "..", "yardstick", "odo2.py")
RESULTS = os.path.join(HERE, "results.jsonl")
A7Z = "a7z"
CMD = "/tmp/duck_cmd.json"
BRAIN_PY = "/home/radxa/.venvs/duck-policy/bin/python walk_wired.py"
OVERLAY = "/home/radxa/rt/microduck-sim/hardware-design-20260912/whole-robot-20260912/runtime-overlay"
MAC = os.path.join(SIM, "guide", "firmware", "mac")
PRE, POST, BACK_S, JUMP = 1.5, 0.3, 2.3, 0.5
ZERO = {"mode": "walk", "vx": 0, "vy": 0, "vtheta": 0}
# Every value here was run on the robot: vx 0.25 is the robot-tested walk speed (CURRENT-STATE walking_policy,
# walk_speed_vx025; t1_robot_test.py walk), vtheta -0.5 / +0.5 for 6 s the 2026-11-21 turn trials (seqtest.py,
# drive_once.py; robot-1121-evening.md trials A to H), plain (no spin_max, yaw_gain or spin_vx).
WALK = dict(ZERO, vx=0.25, for_s=2)
RIGHT = dict(ZERO, vtheta=-0.5, for_s=6)
LEFT = dict(ZERO, vtheta=0.5, for_s=6)
# Each item (walk, right, left) at least 3 times; turns alternate so the lead does not wind up one way.
STEPS = [("stand", "站立 5 秒，零指令", dict(ZERO), 5.0)]
STEPS += [(f"walk{n}", f"直走 2 秒，vx 0.25（第 {n} 次）", dict(WALK), 2.0) for n in (1, 2, 3)]
for n in (1, 2, 3):
    STEPS += [(f"right{n}", f"原地右转 6 秒（第 {n} 次）", dict(RIGHT), 6.0),
              (f"left{n}", f"原地左转 6 秒（第 {n} 次）", dict(LEFT), 6.0)]
ITEMS = [s[0] for s in STEPS if s[0] != "stand"]      # the 9 numbered items: walk1..3, right1, left1, ... left3
# Opt-in profile s1 (--profile s1): the robot pass line of battery-walk-20261122/TRAIN-CONTRACT.json stage S1. Three
# zero-command stands of 15 s, three vx 0.25 walks of 20 s, each followed by a 3 s release window at zero command that
# is logged and recorded as its own row (walkN_release), then the same six turns as the default routine.
S1_STEPS = [(f"stand{n}", f"站立 15 秒，零指令（第 {n} 次）", dict(ZERO), 15.0) for n in (1, 2, 3)]
S1_STEPS += [(f"walk{n}", f"直走 20 秒，vx 0.25（第 {n} 次），松开后零指令记录 3 秒", dict(ZERO, vx=0.25, for_s=20), 20.0)
             for n in (1, 2, 3)]
S1_STEPS += [(name, text, dict(cmd), secs) for name, text, cmd, secs in STEPS if name.startswith(("right", "left"))]
RELEASE_S = 3.0
# s1 stands run the new walking policy (walk_brain.py's "walk" slot), not stand61. walk_brain.py picks
# `policy = "walk" if self.stepped else "stand"`, and `stepped` turns on (and stays on until the next mode change, get-up
# or kick end) on the first tick with hypot(vx, vy, turn) > 1e-3; a turn in place enters that branch only for
# |vtheta| > 1e-3, and on its first tick turn = vtheta * (1 + HEADING_KP * 0.02) = 1.06 vtheta. So each s1 stand first
# sends vtheta 0.002 (above the 1e-3 threshold with margin, as the earlier sim run did), held S1_NUDGE_S, then the zero
# command; the 15 s start when the zero command is written. walk_wired.py reads the control file every 20 ms tick, and
# put() returns only after its ssh write has landed, so the nudge is in the file for S1_NUDGE_S plus the next put's ssh
# time: at least 10 ticks, where two ticks could fall between reads. yaw_gain 1.0 and spin_vx 0 override any
# ~/duck-spin-boost.json entry for the nudge. At most the policy is asked for 0.0021 rad/s: about 0.1 deg over a
# typical 0.2 s + 0.5 s ssh, 1 deg even if the second put waited out ssh's 8 s connect timeout.
S1_NUDGE = dict(ZERO, vtheta=0.002, yaw_gain=1.0, spin_vx=0.0)
S1_NUDGE_S = 0.2
# profile ->(steps, numbered items for the put-back rule, release window after walks in s)
PROFILES = {None: (STEPS, ITEMS, 0.0),
            "s1": (S1_STEPS, [s[0] for s in S1_STEPS if not s[0].startswith("stand")], RELEASE_S)}
KNOWN = {"walk61": OVERLAY + "/models", "t3bt": OVERLAY + "/models-t3bt-a", "t3bt_a": OVERLAY + "/models-t3bt-a"}
T1_KILL_RIGHT_DEG = 60.0      # TRAIN-CONTRACT.json T1 kill: under 60 deg in 6 s to the right, or a fall / tilt stop
IN_PLACE_M = 0.05             # Shawn 2026-11-21: "转身的时候位置不应该动" (T1 approval_note: 0.05 m)


# ---------------------------------------------------------------- log rows and metrics (stdlib)
def tick_rows(lines):
    out = []
    for l in lines:
        if not l.startswith('{"q"'):
            continue
        try:
            r = json.loads(l)
        except ValueError:
            continue
        if r.get("t"):
            out.append((r, l if l.endswith("\n") else l + "\n"))
    return out


def fnum(x):
    try:
        return float(x or 0)
    except (TypeError, ValueError):
        return None


def seg_key(r, min_class=False):
    """fc_scan.py key: (class, vtheta, other command keys); straight is any forward walk without turn."""
    if r.get("mode") != "walk" or not r.get("torque"):
        return None
    c = r.get("cmd") or {}
    vx, vy, vth = fnum(c.get("vx")), fnum(c.get("vy")), fnum(c.get("vtheta"))
    if None in (vx, vy, vth):
        return None
    if vx == 0 and vy == 0 and vth != 0:
        cl = "turn"
    elif vx == 0 and vy == 0 and vth == 0:
        cl = "zero"
    elif vx > 0 and vy == 0 and vth == 0:
        cl = "straight25" if abs(vx - 0.25) < 1e-6 else "straight"
    else:
        return None
    return (cl, vth, vx, json.dumps({k: c[k] for k in sorted(c) if k not in ("mode", "vx", "vy", "vtheta")}, sort_keys=True))


def segments(rows, min_s):
    segs, cur = [], None
    for i, (r, _) in enumerate(rows):
        k = seg_key(r)
        if k is not None and cur and k == cur[0] and r["t"] - rows[i - 1][0]["t"] < 0.2:
            cur[2] = i
        else:
            if cur:
                segs.append(cur)
            cur = [k, i, i] if k is not None else None
    if cur:
        segs.append(cur)
    return [(k, i, j) for k, i, j in segs if rows[j][0]["t"] - rows[i][0]["t"] >= min_s]


def heading_track(rows):
    """odo2.py yaw: -gyro_body . gb/|gb| integrated over rows less than 0.1 s apart (radians)."""
    yaw, prev, H = 0.0, None, []
    for r, _ in rows:
        t = r["t"]
        gb, g = r.get("gb"), r.get("gyro_body")
        if prev is not None and 0 < t - prev < 0.1 and gb and g:
            n = math.sqrt(sum(x * x for x in gb)) or 1.0
            yaw += -sum(a * b for a, b in zip(g, gb)) / n * (t - prev)
        H.append(yaw)
        prev = t
    return H


def tilt(gb):
    if not gb:
        return None
    n = math.sqrt(sum(x * x for x in gb)) or 1.0
    return math.degrees(math.acos(max(-1.0, min(1.0, -gb[2] / n))))


def plain_metrics(rows, i, j):
    """Numbers that need only the log rows: heading, back, tilt, stop, jumps, turn input."""
    H = heading_track(rows)
    t0, t1 = rows[i][0]["t"], rows[j][0]["t"]
    after = [x for x in range(j, len(rows)) if rows[x][0]["t"] - t1 <= BACK_S]
    k_end = after[-1]
    win = range(i, k_end + 1)
    tilts = [tilt(rows[x][0].get("gb")) for x in win if rows[x][0].get("gb")]
    stop = sorted({str(rows[x][0].get("mode")) for x in win if rows[x][0].get("mode") != "walk"})
    jumps = 0
    for x in range(i + 1, j + 1):
        a, b = rows[x][0].get("action"), rows[x - 1][0].get("action")
        if a and b and max(abs(p - q) for p, q in zip(a, b)) > JUMP:
            jumps += 1
    turns = [rows[x][0].get("turn") for x in range(i, j + 1) if rows[x][0].get("turn") is not None]
    T = t1 - t0
    return dict(t0=t0, t1=t1, T=round(T, 2), degrees=round(math.degrees(H[j] - H[i]), 1),
                back_deg=round(math.degrees(H[k_end] - H[i]), 1), back_complete=rows[k_end][0]["t"] - t1 >= BACK_S - 0.3,
                tilt_max=round(max(tilts), 1) if tilts else None, stop=stop, jumps=jumps,
                jumps_per_s=round(jumps / T, 2) if T > 0 else None,
                turn_input=round(sum(turns) / len(turns), 2) if turns else None)


def release_metrics(rows, j, secs):
    """The window after a walk command ended at row j: rows with t1 < t <= t1 + secs. Heading change, tilt, stop (modes
    other than walk), the first stop's time after t1, action jumps, and whether the log covers the whole window."""
    H = heading_track(rows)
    t1 = rows[j][0]["t"]
    win = [x for x in range(j + 1, len(rows)) if rows[x][0]["t"] - t1 <= secs]
    if not win:
        return dict(t0=t1, T=0.0, degrees=0.0, tilt_max=None, stop=[], stop_at_s=None, jumps_per_s=None, complete=False)
    k = win[-1]
    tilts = [tilt(rows[x][0].get("gb")) for x in win if rows[x][0].get("gb")]
    off = [x for x in win if rows[x][0].get("mode") != "walk"]
    jumps = 0
    for x in win:
        a, b = rows[x][0].get("action"), rows[x - 1][0].get("action")
        if a and b and max(abs(p - q) for p, q in zip(a, b)) > JUMP:
            jumps += 1
    T = rows[k][0]["t"] - t1
    return dict(t0=t1, T=round(T, 2), degrees=round(math.degrees(H[k] - H[j]), 1),
                tilt_max=round(max(tilts), 1) if tilts else None,
                stop=sorted({str(rows[x][0].get("mode")) for x in off}),
                stop_at_s=round(rows[off[0]][0]["t"] - t1, 2) if off else None,
                jumps_per_s=round(jumps / T, 2) if T > 0 else None, complete=T >= secs - 0.1)


def odo_python():
    for p in (os.environ.get("CHECKUP_ODO_PY"), os.path.expanduser("~/.venvs/microduck-dyn/bin/python")):
        if p and os.access(p, os.X_OK):
            return p
    return None


def manifest():
    cur = json.load(open(os.path.join(SIM, "microduck_rl", "cmu", "model", "current.json")))
    return os.path.join(SIM, "microduck_rl", "cmu", cur["mass_manifest"].split("cmu/", 1)[1])


def odometry(rows, i, j, work):
    """odo2.py on the slice t0-1.5 .. t1+0.3 (as fc_scan.py writes it), then fc_metrics.py's trunk-frame sums."""
    py = odo_python()
    if py is None:
        return dict(odo="no python with numpy and mujoco (~/.venvs/microduck-dyn or $CHECKUP_ODO_PY)")
    t0, t1 = rows[i][0]["t"], rows[j][0]["t"]
    sl = os.path.join(work, f"slice_{t0:.3f}.jsonl")
    o2 = os.path.join(work, f"o2_{t0:.3f}.json")
    with open(sl, "w") as g:
        for r, l in rows:
            if t0 - PRE <= r["t"] <= t1 + POST:
                g.write(l)
    p = subprocess.run([py, os.path.abspath(ODO2), sl, manifest(), o2], capture_output=True, text=True, timeout=180)
    if p.returncode != 0 or not os.path.exists(o2):
        return dict(odo="odo2.py failed: " + (p.stderr.strip().splitlines() or ["?"])[-1])
    o = json.load(open(o2))
    k = [x for x, r in enumerate(o) if t0 <= r["t"] <= t1]
    if len(k) < 20:
        return dict(odo="short")
    a, b = k[0], k[-1]
    bf = bl = 0.0
    for x in range(a + 1, b + 1):
        dx, dy = o[x]["x"] - o[x - 1]["x"], o[x]["y"] - o[x - 1]["y"]
        yy = o[x - 1]["yaw"]
        bf += math.cos(yy) * dx + math.sin(yy) * dy
        bl += -math.sin(yy) * dx + math.cos(yy) * dy
    T = o[b]["t"] - o[a]["t"]
    steps = sum(1 for x in range(a + 1, b + 1) if o[x]["st"] != o[x - 1]["st"])
    return dict(odo="ok", forward_cm=round(100 * bf, 1), left_cm=round(100 * bl, 1), bf=bf, bl=bl,
                hd=math.degrees(o[b]["yaw"] - o[a]["yaw"]), steps=steps, steps_ps=round(steps / T, 2) if T > 0 else None)


def say(name, m):
    """One Chinese line per segment."""
    parts = [f"{m['T']:.1f} 秒"]
    if not name.startswith("stand") or abs(m["degrees"]) >= 5:
        parts.append(f"转了 {m['degrees']:+.0f} 度（右负左正），停后 2.3 秒到 {m['back_deg']:+.0f} 度" +
                     ("" if m["back_complete"] else "（停后的行不够 2.3 秒）"))
    if m.get("odo") == "ok":
        parts.append(f"前进 {m['forward_cm']:+.1f} cm、向左 {m['left_cm']:+.1f} cm")
        parts.append(f"迈步 {m['steps']} 步（{m['steps_ps']} 步/秒）" if m["steps"] else "没有迈步")
    else:
        parts.append(f"前进距离未算：{m.get('odo')}")
    parts.append(f"最大倾斜 {m['tilt_max']} 度" if m["tilt_max"] is not None else "无倾斜读数")
    parts.append(f"倾倒停止：有（模式变成 {'/'.join(m['stop'])}）" if m["stop"] else "倾倒停止：无")
    parts.append(f"动作跳变 {m['jumps_per_s']} 次/秒")
    return "；".join(parts)


def say_release(r):
    """One Chinese line for the release window after a walk."""
    parts = [f"{r['T']:.1f} 秒" + ("" if r["complete"] else "（日志不够整个窗口）"), f"转了 {r['degrees']:+.0f} 度"]
    parts.append(f"最大倾斜 {r['tilt_max']} 度" if r["tilt_max"] is not None else "无倾斜读数")
    parts.append(f"倾倒停止：有（松开后 {r['stop_at_s']} 秒，模式变成 {'/'.join(r['stop'])}）" if r["stop"] else "倾倒停止：无")
    parts.append(f"动作跳变 {r['jumps_per_s']} 次/秒")
    return "；".join(parts)


# ---------------------------------------------------------------- A7Z (only writes the control file and tails the log)
QUIET = ("post-quantum", "store now", "openssh.com", "upgraded")


def ssh(cmd, stdin=None, timeout=40):
    p = subprocess.run(["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8", A7Z, cmd], input=stdin,
                       capture_output=True, text=True, timeout=timeout)
    if p.returncode != 0:
        err = "\n".join(l for l in p.stderr.splitlines() if not any(q in l for q in QUIET))
        raise SystemExit(f"ssh a7z 失败（{p.returncode}）：{err.strip()}")
    return p.stdout


def put(cmd):
    ssh(f"cat > {CMD}.ck && mv {CMD}.ck {CMD}", stdin=json.dumps(cmd))
    print(f"  {time.strftime('%H:%M:%S')} 已发送 {json.dumps(cmd)}", flush=True)
    return time.time()


def brain():
    out = ssh(f"ps -eo args | grep '^{BRAIN_PY}' | grep -v grep || true")
    for line in out.splitlines():
        a = line.split()
        if "--log" in a:
            return a[a.index("--log") + 1], (a[a.index("--models") + 1] if "--models" in a else None)
    return None, None


def frame(tag, policy):
    """The head camera's current frame, as seqtest.py saves it, when a7z_cam.py is publishing one; else one line."""
    p = subprocess.run(["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8", A7Z, "cat /dev/shm/a7z_cam.bgr 2>/dev/null"],
                       capture_output=True, timeout=30)
    raw = p.stdout
    if len(raw) != 16 + 640 * 360 * 3:
        print(f"  （没有头部相机画面：a7z_cam.py 没在发布 /dev/shm/a7z_cam.bgr；位置靠你现场看）")
        return None
    pix = raw[16:]
    rgb = bytearray(len(pix))
    rgb[0::3], rgb[1::3], rgb[2::3] = pix[2::3], pix[1::3], pix[0::3]
    d = os.path.join(HERE, "frames")
    os.makedirs(d, exist_ok=True)
    base = os.path.join(d, f"{time.strftime('%m%d-%H%M%S')}_{policy}_{tag}")
    with open(base + ".ppm", "wb") as f:
        f.write(b"P6\n640 360\n255\n" + bytes(rgb))
    subprocess.run(["sips", "-s", "format", "png", base + ".ppm", "--out", base + ".png"], capture_output=True)
    print(f"  头部相机画面：{base}.png")
    return base + ".png"


def countdown(text):
    print(f"\n>> {text}", flush=True)
    for s in (3, 2, 1):
        print(f"   {s} ...", flush=True)
        time.sleep(1)


def wait(secs, progress=False):
    """Sleep secs; with progress (the s1 profile's long items) print the elapsed time every 5 s."""
    if not progress:
        time.sleep(secs)
        return
    done = 0.0
    while done < secs:
        d = min(5.0, secs - done)
        time.sleep(d)
        done += d
        if done < secs:
            print(f"   已过 {done:.0f} 秒（共等 {secs:.1f} 秒）", flush=True)


def needs_pause(name, pause=True, items=None):
    """Put-back wait before every item after the first walk (walk2 .. left3), unless --no-pause."""
    items = ITEMS if items is None else items
    return pause and name in items and items.index(name) > 0


def put_back(name, items=None):
    """Hold the zero command and wait for Enter while the operator puts the duck back on its start mark."""
    items = ITEMS if items is None else items
    put(dict(ZERO))
    input(f"把鸭子放回起点、朝向起始方向，放好后按回车继续（第 {items.index(name) + 1} 项，共 {len(items)} 项）：")


def switch_hint(policy):
    t1 = os.path.join(MAC, "t1_robot_test.py")
    if policy == "walk61":
        return f"python3 {t1} back"
    if policy in ("t3bt", "t3bt_a"):
        return f"python3 {t1} restart t3bt"
    return (f"cd {os.path.join(SIM, 'microduck_rl')} && uv run --no-sync python cmu/deploy/deploy_policy.py deploy "
            f"<{policy} 的 walk.onnx 路径> --name {policy}\n  然后：ssh a7z '~/duck-run.sh ck{time.strftime('%m%d-%H%M%S')}'")


def models_match(policy, models, duck_policy):
    if policy == "walk61":
        return (models or "").rstrip("/") == KNOWN["walk61"] or (models is None and not duck_policy)
    if policy in KNOWN:
        return (models or "").rstrip("/") == KNOWN[policy]
    base = os.path.basename((models or duck_policy or "").rstrip("/"))
    return base in (policy, "models-" + policy)


def pick(rows, name, t_send, secs):
    """Row range (i, j) of the segment a step's command produced: the longest segment of the step's class that ends
    after the command was sent, starting no earlier than the send; the stand window is cut to its secs."""
    want_cl = "zero" if name.startswith("stand") else "straight25" if name.startswith("walk") else "turn"
    cand = [(k, i, j) for k, i, j in segments(rows, 0.5) if k[0] == want_cl and rows[j][0]["t"] >= t_send]
    if not cand:
        return None
    k, i, j = max(cand, key=lambda c: rows[c[2]][0]["t"] - rows[c[1]][0]["t"])
    while i < j and rows[i][0]["t"] < t_send - 0.05:
        i += 1
    if name.startswith("stand"):
        while j > i and rows[j][0]["t"] > t_send + secs:
            j -= 1
    return i, j


def stand_slot(rows, i, j):
    """(slot, Chinese failure or None) for an s1 stand window: the brain logs info["policy"] every walk-mode tick;
    every row must be the walk slot (the new model)."""
    got = [rows[x][0].get("policy") for x in range(i, j + 1)]
    if any(p is None for p in got):
        return None, "大脑日志里没有 policy 字段，确认不了这次站立跑的是哪个模型（应是新模型的 walk 槽）。这一项不算数。"
    slots = sorted(set(got))
    if slots == ["walk"]:
        return "walk", None
    slot = "+".join(slots)
    return slot, (f"这次站立跑的是 {slot} 槽，不是新模型的 walk 槽（stand 槽是旧的 stand61）：开头的轻推没让大脑切到 walk。"
                  "这一项不算数。")


def item_sends(name, cmd, profile):
    """The commands an item writes in order, with the hold after each but the last: an s1 stand is the nudge, held
    S1_NUDGE_S, then its zero command; every other item is its one command."""
    if profile == "s1" and name.startswith("stand"):
        return [(dict(S1_NUDGE), S1_NUDGE_S), (cmd, None)]
    return [(cmd, None)]


BANK_DEFAULT = "标准位置（见 README.zh.md）"


def start_steps(profile, item):
    """The profile's step list from item on (--from); refused without a profile or for an item the profile lacks."""
    if profile is None:
        raise SystemExit(f"--from 只能和 --profile 一起用，例如：./checkup.sh 策略名 --profile s1 --from {item}")
    steps = PROFILES[profile][0]
    names = [s[0] for s in steps]
    if item not in names:
        raise SystemExit(f"--from {item} 不是 {profile} 流程里的项目；可用：{'、'.join(names)}")
    return steps[names.index(item):]


def continue_hint(policy, profile, name, pause=True, bank=BANK_DEFAULT):
    """After a stop at item name: the exact command that continues from the next item, or that it was the last one."""
    names = [s[0] for s in PROFILES[profile][0]]
    k = names.index(name)
    if k + 1 >= len(names):
        return f"{name} 是 {profile} 流程的最后一项，没有剩下的项目。"
    cmd = f"./checkup.sh {policy} --profile {profile} --from {names[k + 1]}"
    if not pause:
        cmd += " --no-pause"
    if bank != BANK_DEFAULT:
        cmd += f" --bank {json.dumps(bank, ensure_ascii=False)}"
    return f"把鸭子扶起来、四脚着地站好后，从下一项 {names[k + 1]} 接着做：\n  {cmd}"


def earlier_rows(policy, profile, day):
    """The profile's rows of this policy already in results.jsonl from the given day (YYYY-MM-DD)."""
    out = []
    if not os.path.exists(RESULTS):
        return out
    with open(RESULTS) as f:
        for line in f:
            try:
                r = json.loads(line)
            except ValueError:
                continue
            if r.get("profile") == profile and r.get("policy") == policy and str(r.get("time", "")).startswith(day):
                out.append(r)
    return out


def run(policy, bank, pause=True, profile=None, start=None):
    steps, items, release = PROFILES[profile]
    earlier = None
    if start is not None:
        steps = start_steps(profile, start)
        earlier = earlier_rows(policy, profile, time.strftime("%Y-%m-%d"))
    log, models = brain()
    if log is None:
        raise SystemExit("A7Z 上没有在跑的大脑（walk_wired.py）。先启动对应策略：\n  " + switch_hint(policy))
    duck_policy = ssh("cat ~/duck-policy 2>/dev/null || true").strip()
    if not models_match(policy, models, duck_policy):
        raise SystemExit(f"大脑现在跑的是 {models or '默认 walk61（--models 未给）'}（~/duck-policy: {duck_policy or '无'}），"
                         f"不是 {policy}。切换策略要单独执行（扭矩保持）：\n  {switch_hint(policy)}\n切换后再运行本检查。")
    boost = ssh("ls ~/duck-spin-boost.json ~/duck-pitch-trim.json 2>/dev/null || true").strip()
    if boost:
        print(f"注意：A7Z 上有调节文件，会改变转身：{boost}")
    print(f"策略 {policy}；大脑日志 {log}；模型 {models or '默认'}")
    supply = ssh("cat ~/duck-supply 2>/dev/null || true").strip()
    if supply != "battery":
        print(f"供电线位置记录为：{bank}")
    if profile == "s1":
        print(f"S1 流程：站立 15 秒 3 次，直走 20 秒 3 次（每次松开后零指令记录 {release:.0f} 秒），右转 3 次，左转 3 次（右左交替）。" +
              ("第 1 次直走之后，每项之间会停下来等你把鸭子放回起点。" if pause else "--no-pause：项与项之间不停。"))
        if start is not None:
            print(f"--from {start}：这次从 {start} 开始，共 {len(steps)} 项。")
    else:
        print(f"共 {len(ITEMS)} 项：直走 3 次，右转 3 次，左转 3 次（右左交替）。" +
              ("每项之间会停下来等你把鸭子放回起点。" if pause else "--no-pause：项与项之间不停。"))
    lead = "" if supply == "battery" else "、供电线按说明放好"
    input(f"鸭子四脚着地站好、前方 1 米内没有东西{lead}后，按回车开始（Ctrl-C 随时停）：")
    work = tempfile.mkdtemp(prefix="checkup_")
    results = []
    frame("before", policy)
    try:
        for name, text, cmd, secs in steps:
            if needs_pause(name, pause, items) and not (start is not None and name == start):
                put_back(name, items)
            countdown(text)
            sends = item_sends(name, cmd, profile)
            t_first = None
            for c, hold in sends[:-1]:
                t_first = put(c) if t_first is None else t_first
                time.sleep(hold)
            t_send = put(sends[-1][0])              # the item's own time (and the stand's 15 s) starts here
            after = max(BACK_S, release) if name.startswith("walk") else BACK_S
            if name.startswith("stand"):
                wait(secs + 1.5, profile is not None)               # the brain log is buffered about 1 s
            else:
                wait(secs + after + 1.2, profile is not None)   # the brain log is buffered about 1 s
            n = int((time.time() - t_send + PRE + 3) * 60)
            rows = tick_rows(ssh(f"tail -n {n} {log}", timeout=60).splitlines(True))
            rows = [x for x in rows if x[0]["t"] >= t_send - PRE - 0.5]
            with open(os.path.join(work, f"{name}.jsonl"), "w") as g:
                g.writelines(l for _, l in rows)
            got = pick(rows, name, t_send, secs)
            if got is None:
                modes = sorted({str(r.get("mode")) for r, _ in rows if r["t"] >= t_send})
                print(f"  没找到这段的日志行（发送后模式 {modes}）。停止检查，发零指令。")
                put(dict(ZERO))
                break
            i, j = got
            m = plain_metrics(rows, i, j)
            m.update(odometry(rows, i, j, work))
            print(f"  【{text}】" + say(name, m), flush=True)
            rec = dict(policy=policy, segment=name, command=cmd, seconds=m["T"], degrees=m["degrees"],
                       forward_cm=m.get("forward_cm"), left_cm=m.get("left_cm"), steps=m.get("steps"),
                       back_deg=m["back_deg"], tilt_max=m["tilt_max"], stop=m["stop"], jumps_per_s=m["jumps_per_s"],
                       turn_input=m["turn_input"], odo=m.get("odo"), bank=bank, log=log, models=models,
                       time=time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime(m["t0"])))
            if profile:
                rec["profile"] = profile
            if t_first is not None:
                slot, why = stand_slot(rows, i, j)
                rec.update(policy_slot=slot, nudge=dict(command=S1_NUDGE, hold_s=S1_NUDGE_S, sent_s=round(t_send - t_first, 2)))
                if why:
                    rec["slot_fail"] = why
                    print(f"  不合格：{why}", flush=True)
                else:
                    print("  模型槽：walk（新模型）", flush=True)
            with open(RESULTS, "a") as f:
                f.write(json.dumps(rec, ensure_ascii=False) + "\n")
            results.append(rec)
            if release and name.startswith("walk"):
                r = release_metrics(rows, j, release)
                print(f"  【松开后 {release:.0f} 秒，零指令（释放窗口）】" + say_release(r), flush=True)
                rel = dict(policy=policy, segment=f"{name}_release", command=dict(ZERO), seconds=r["T"],
                           degrees=r["degrees"], tilt_max=r["tilt_max"], stop=r["stop"], stop_at_s=r["stop_at_s"],
                           jumps_per_s=r["jumps_per_s"], complete=r["complete"], walk_seconds=m["T"], bank=bank,
                           log=log, models=models, time=time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime(r["t0"])),
                           profile=profile)
                with open(RESULTS, "a") as f:
                    f.write(json.dumps(rel, ensure_ascii=False) + "\n")
                results.append(rel)
            if m["stop"] or results[-1]["stop"]:
                print("  大脑离开了行走模式（倾倒或动作保护）。检查到此为止，不再发指令。")
                if profile:
                    print("  " + continue_hint(policy, profile, name, pause, bank))
                break
    except KeyboardInterrupt:
        print("\n中断：发零指令")
        put(dict(ZERO))
        raise SystemExit(1)
    if not results or not results[-1]["stop"]:
        countdown("回到零指令站立")
        put(dict(ZERO))
    frame("after", policy)
    summary(policy, results, profile, earlier, start)
    print(f"\n逐段数据已追加到 {RESULTS}；日志切片在 {work}")
    print("扭矩保持开着，等你说松。")


def item_stats(res):
    """Per item the three values in run order, with min and median: walk forward cm, right degrees (rightward
    positive), left degrees. A segment that was not run, or a walk whose odometry was not computed, is None."""
    by = {r["segment"]: r for r in res}
    spec = (("walk", "直走前进", "cm", lambda r: r["forward_cm"]),
            ("right", "右转", "度", lambda r: -r["degrees"]),
            ("left", "左转", "度", lambda r: r["degrees"]))
    out = []
    for item, label, unit, val in spec:
        vals = [val(by[f"{item}{n}"]) if f"{item}{n}" in by else None for n in (1, 2, 3)]
        got = [v for v in vals if v is not None]
        out.append(dict(item=item, label=label, unit=unit, values=vals, min=min(got) if got else None,
                        median=statistics.median(got) if got else None))
    return out


def item_lines(res):
    lines = []
    for s in item_stats(res):
        vs = " / ".join("没做或未算" if v is None else f"{v:+.1f}" for v in s["values"])
        tail = (f"，最少 {s['min']:+.1f}，中位 {s['median']:+.1f} {s['unit']}" if s["min"] is not None else "，没有数")
        lines.append(f"{s['label']} 3 次：{vs} {s['unit']}{tail}")
    return lines


def summary(policy, res, profile=None, earlier=None, start=None):
    steps = PROFILES[profile][0] if start is None else start_steps(profile, start)
    by = {r["segment"]: r for r in res}
    print(f"\n========== {policy} 体检结果{'（' + profile + '）' if profile else ''} ==========")
    for name, text, _, _ in steps:
        r = by.get(name)
        if r is None:
            print(f"{text}：没做")
            continue
        fwd = "未算" if r["forward_cm"] is None else f"{r['forward_cm']:+.1f} cm"
        print(f"{text}：{r['degrees']:+.0f} 度，前进 {fwd}，最大倾斜 {r['tilt_max']} 度，"
              f"跳变 {r['jumps_per_s']} 次/秒{'，倾倒停止' if r['stop'] else ''}")
        rel = by.get(name + "_release")
        if rel is not None:
            print(f"  松开后 {rel['seconds']:.1f} 秒：{rel['degrees']:+.0f} 度，最大倾斜 {rel['tilt_max']} 度，"
                  f"跳变 {rel['jumps_per_s']} 次/秒{'，倾倒停止（松开后 ' + str(rel['stop_at_s']) + ' 秒）' if rel['stop'] else ''}")
    if profile == "s1":
        return s1_summary(res, earlier, start)
    stops = [r["segment"] for r in res if r["stop"]]
    rights = [-r["degrees"] for r in res if r["segment"].startswith("right")]
    turns = [r for r in res if r["segment"].startswith(("right", "left"))]
    moved = [abs(r["forward_cm"]) for r in turns if r["forward_cm"] is not None]
    for line in item_lines(res):
        print(line)
    print(f"倾倒停止：{'、'.join(stops) if stops else '无'}")
    if rights:
        low = min(rights)
        print(f"右转最少 {low:.0f} 度 / 6 秒：{'低于' if low < T1_KILL_RIGHT_DEG else '不低于'} T1 淘汰线 60 度")
    if moved:
        print(f"转身时前后位移最多 {max(moved):.1f} cm（Shawn 的要求：不超过 {100 * IN_PLACE_M:.0f} cm）")
    if stops or (rights and min(rights) < T1_KILL_RIGHT_DEG):
        print("判定：淘汰（T1 kill 条件）。换回 walk61：" + switch_hint("walk61"))
    else:
        print("判定：没触发淘汰条件；通过线（左右各 120 度 / 6 秒、5 次转身 3 次直走）见 TRAIN-CONTRACT.json T1。")


def s1_counts(res):
    """S1 robot pass line (battery-walk-20261122 TRAIN-CONTRACT.json), judged per attempt: stands of 15 s without a
    stop; walks that ran their 20 s with no stop in the walk row and none in its release window (a fall right after the
    command is released belongs to that attempt); turns run and turns with a stop. The latest row of a segment wins."""
    by = {r["segment"]: r for r in res}
    res = list(by.values())
    # a stand counts only when it ran the new model (policy_slot "walk"; stand61 rows from before the nudge do not)
    stands = sum(1 for n in (1, 2, 3) if f"stand{n}" in by and by[f"stand{n}"]["seconds"] >= 14.7
                 and not by[f"stand{n}"]["stop"] and by[f"stand{n}"].get("policy_slot") == "walk")
    slot_fails = [f"stand{n}：跑的是 {by[f'stand{n}'].get('policy_slot') or '未知'} 槽，不是新模型的 walk 槽"
                  for n in (1, 2, 3) if f"stand{n}" in by and by[f"stand{n}"].get("policy_slot") != "walk"]
    walks, walk_fails = 0, []
    for n in (1, 2, 3):
        w, rel = by.get(f"walk{n}"), by.get(f"walk{n}_release")
        if w is None:
            continue
        if rel is not None and rel["stop"]:
            walk_fails.append(f"walk{n}：松开后摔（松开后 {rel['stop_at_s']} 秒）")
        elif w["stop"] or w["seconds"] < 19.7:
            walk_fails.append(f"walk{n}：{w['seconds']:.1f} 秒内倾倒停止或没走满 20 秒")
        else:
            walks += 1
    release_stops = [r["segment"] for r in res if r["segment"].endswith("_release") and r["stop"]]
    turns = [r for r in res if r["segment"].startswith(("right", "left"))]
    return dict(stands=stands, slot_fails=slot_fails, walks=walks, walk_fails=walk_fails, release_stops=release_stops, turns_run=len(turns),
                turn_stops=sum(1 for r in turns if r["stop"]))


def s1_summary(res, earlier=None, start=None):
    if start is not None:
        if earlier:
            print(f"这次从 {start} 开始：计数含本次 {len(res)} 行，加上 results.jsonl 里今天同一策略之前的 "
                  f"{len(earlier)} 行 s1 记录（同一项以最新一行为准）。")
        else:
            print(f"这次从 {start} 开始：results.jsonl 里没有今天同一策略更早的 s1 记录，计数只含本次的项目。")
        res = list(earlier or []) + list(res)
    for line in item_lines(res):
        print(line)
    c = s1_counts(res)
    print(f"站立 15 秒无倾倒停止（新模型 walk 槽）：{c['stands']}/3（通过线 3/3）")
    for line in c["slot_fails"]:
        print(f"  站立不算数：{line}")
    print(f"直走 20 秒走满、走时和松开后 3 秒都无倾倒停止：{c['walks']}/3（通过线 3/3）")
    for line in c["walk_fails"]:
        print(f"  直走没过：{line}")
    print(f"松开后 3 秒内倾倒停止：{'、'.join(c['release_stops']) if c['release_stops'] else '无'}")
    print(f"原地转身：做了 {c['turns_run']}/6 次，倾倒停止 {c['turn_stops']} 次（通过线最多 1 次）")
    if c["stands"] == 3 and c["walks"] == 3 and c["turns_run"] == 6 and c["turn_stops"] <= 1:
        print("S1 机器人通过线：达到。")
    elif c["stands"] < 3 or c["walks"] < 3 or c["turn_stops"] > 1:
        print("S1 机器人通过线：没达到。")
    else:
        print("S1 机器人通过线：没做完（一次倾倒停止后脚本停了，用打印的 --from 命令接着做剩下的项目）。")


# ---------------------------------------------------------------- replay
def replay(path, min_s):
    with open(path, errors="ignore") as fh:
        rows = tick_rows(fh)
    work = tempfile.mkdtemp(prefix="checkup_replay_")
    out = []
    names = {"zero": "零指令", "turn": "原地转身", "straight25": "直走 vx 0.25", "straight": "直走"}
    for k, i, j in segments(rows, min_s):
        m = plain_metrics(rows, i, j)
        m.update(odometry(rows, i, j, work))
        cl = k[0]
        label = names[cl] + (f" vtheta {k[1]:+.2f}" if cl == "turn" else "")
        when = time.strftime("%m-%d %H:%M:%S", time.localtime(m["t0"]))
        print(f"{when} 【{label}】" + say("turn" if cl == "turn" else "stand" if cl == "zero" else "walk", m))
        m.update(cl=cl, vth=k[1], vx=k[2], extra=k[3], when=when)
        out.append(m)
    return out


def main():
    a = sys.argv[1:]
    if len(a) >= 2 and a[0] == "run":
        bank = BANK_DEFAULT
        if "--bank" in a:
            bank = a[a.index("--bank") + 1]
        profile = a[a.index("--profile") + 1] if "--profile" in a else None
        if profile not in PROFILES:
            raise SystemExit(f"不认识的 --profile {profile}；可用：s1")
        start = a[a.index("--from") + 1] if "--from" in a else None
        if start is not None:
            start_steps(profile, start)              # refuse before touching the A7Z
        return run(a[1], bank, pause="--no-pause" not in a, profile=profile, start=start)
    if len(a) >= 2 and a[0] == "replay":
        ms = float(a[a.index("--min-s") + 1]) if "--min-s" in a else 1.5
        replay(a[1], ms)
        return
    raise SystemExit(__doc__)


if __name__ == "__main__":
    main()
