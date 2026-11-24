#!/usr/bin/env python3
"""MicroDuck robot session of 2026-11-24 (battery-walk-20261122 contract: stage S3 precondition and pass line, stage P1
robot order and pass line). Runs on the Mac; plain python3 (the steadiness numbers use ~/.venvs/microduck-dyn).

    python3 s3_session.py --block starts [--policy bw-s2c-b2]    bare robot, policy already in both slots
    python3 s3_session.py --block pack --policy NAME               pack fitted, flight batteries strapped in, unplugged
    python3 s3_session.py --block starts --dry-run                 no ssh: the timed sequence, its minutes, and last
                                                                   night's slices replayed through the scoring path
    python3 s3_session.py --block bend [--attempts 5]              bend and rise (groundpick 0.4, hold, 1.0), 20 s each
    python3 s3_session.py --block sit [--attempts 5]               sit and rise, 24 s each; refuses unless the brain
                                                                   carries the widened sit guards (motion_blocks.py)
    python3 s3_session.py --block bend|sit --dry-run               timeline, checks, verdicts on fabricated rows
    python3 s3_session.py --block bend|sit --enter-walk ...        from the monitor mode ~/duck-run.sh leaves, duck
                                                                   held upright: 3 s countdown, walk zero, 3 s stand

starts  From a quiet stand of 10 s (policy stand, zero command), one press, release, 2 s watch. Head level: 10 each of
        forward 0.25 m/s, backward -0.2 m/s, left +0.5 rad/s, right -0.5 rad/s, in the order F B L R so the robot
        shuttles about its start; then 10 forward presses with the head raised and 10 lowered, each followed by a
        backward press that walks it back (those backward presses are scored and kept, labelled with their head pose).
        The backward press length is set from the dead-reckoned position (leg travel), 2.5 to 6 s.
pack    P1 robot order: a hand-guarded policy stand of 10 s, 3 unaided stands of 10 s, 5 forward walks of 4 s at 0.25
        m/s. A fall, a tilt stop or a catch ends the block.

Robot side (FAULTS.json brain-loop-stall-220ms): ONE ssh session for the whole run, carrying a7z_agent.py (sent as
base64, nothing installed). The agent writes the control file atomically and ends each press itself on a timer on the
A7Z by writing the zero command; for_s is not sent unless --brain-for-s says the brain's for_s fix is deployed. The log
is never parsed on the robot: once per press the agent returns the tail of the brain log as raw bytes and this script
saves it as a slice and scores it here. If this script or the link dies, the agent writes the zero command.

Scoring: robot-logs-20261123/start_score.py (press start, travel, yaw, steps, fall = IMU tilt over 30 deg, loop gap over
100 ms from 0.5 s before to 1.5 s after the release); steadiness: steadiness.py (S2's straight_stability.py code).
Results: robot-session-20261124/<block>_<policy>_<time>.jsonl and .txt (the table), slices in slices/<same stem>/.
"""
import argparse
import base64
import glob
import json
import math
import os
import statistics
import subprocess
import sys
import tempfile
import time
from datetime import datetime

HERE = os.path.dirname(os.path.abspath(__file__))   # results, slices, frames
CODE = HERE                                         # a7z_agent.py, steadiness.py
E = os.path.abspath(os.path.join(HERE, ".."))
RL = os.path.join(E, "robot-logs-20261123")
sys.path.insert(0, RL)
import start_score as sc  # noqa: E402
sys.path.insert(0, HERE)
import motion_blocks as mb  # noqa: E402

A7Z = "a7z"
ZERO = {"mode": "walk", "vx": 0, "vy": 0, "vtheta": 0}
# Phone head pose (microduck_rl/cmu/simulator/app/src/robot-remote.js): the walk command carries "head" with absolute
# model rad for head_pitch, head_yaw and head_roll (HEAD_DEFAULT pitch 0.3497; + pitch looks down); at the default the
# phone sends no "head" key. walk_brain.head_target turns it into deltas clipped to +-1.10 (pitch). Raised: -0.65, the
# middle of the contract's -0.55 to -0.75 (Shawn's phone session sent -0.55, -0.65, -0.75). Lowered: the same delta from
# the default the other way (0.35 + 1.0 = 1.35); no robot record sets this value, it is a choice (--head-down).
HEAD_DEFAULT_PITCH = 0.3497
HEAD_PITCH_DELTA_MAX = 1.10
HEAD_NAMES = {"level": "头平", "up": "抬头", "down": "低头"}
DIR_NAMES = {"forward": "前进", "backward": "后退", "left": "左转", "right": "右转"}
CMDS = {"forward": dict(vx=0.25), "backward": dict(vx=-0.2), "left": dict(vtheta=0.5), "right": dict(vtheta=-0.5)}

QUIET_S = 10.0          # quiet stand before every press (S3 precondition)
PRESS_S = {"forward": 3.5, "left": 3.0, "right": 3.0, "backward": 4.0}   # forward >= 3 s: the steadiness line reads
BACK_MIN_S, BACK_MAX_S = 2.5, 6.0                                        # its first 3 s
WATCH_S = 2.0           # watch after the release (fall window)
LOG_BUFFER_S = 1.3      # the brain log reaches the card about 1 s late (s2_routine.py)
BYTES_PER_S = 155_000   # brain log: about 47 rows/s of 2.3 kB (routine slices 2026-11-23), with margin
FETCH_EST_S = 1.5       # estimate of one tail copy + scoring, for the planned minutes only
PROMPT_EST_S = 30.0     # estimate of one operator stop, for the planned minutes only
CM_PER_L = 7.0          # start_score travel unit (one leg segment) in cm: odo2 7.0 cm per L (start_score --validate,
                        # 26 presses). Not scaled by checkup.py's 1.5: b2 then reads 26 cm/s at vx 0.25, against the
                        # 0.15 m/s of CURRENT-STATE walk_speed_vx025 (7.0 gives about 17). A rough position estimate.
KEEP_CM, KEEP_DEG = 100.0, 60.0   # beyond this estimated distance or heading from the start: stop for the operator
N_PER = 10
PASS = dict(within_s=1.0, n=10, j3=6.5, slow_sd=19.0)
PACK_STAND_S, PACK_WALK_S, PACK_STANDS, PACK_WALKS = 10.0, 4.0, 3, 5
ODO_PY = os.path.expanduser("~/.venvs/microduck-dyn/bin/python")


# ------------------------------------------------------------------ plan
def head_cmd(pose, up, down):
    if pose == "level":
        return None
    return {"head_pitch": up if pose == "up" else down, "head_yaw": 0, "head_roll": 0}


def with_head(cmd, head):
    return dict(cmd, head=head) if head else dict(cmd)


def plan_starts():
    out = []
    for _ in range(N_PER):
        for d in ("forward", "backward", "left", "right"):
            out.append(dict(direction=d, head="level"))
    for pose in ("up", "down"):
        for _ in range(N_PER):
            out.append(dict(direction="forward", head=pose))
            out.append(dict(direction="backward", head=pose))
    for n, p in enumerate(out, 1):
        p["n"] = n
        p["press_s"] = PRESS_S[p["direction"]]
        p["group"] = "level" if p["head"] == "level" else p["head"]
    return out


def group_starts(plan):
    """Indices where an operator stop (wall / camera check) comes before the press: the start of each head group."""
    return {i for i, p in enumerate(plan) if i == 0 or p["group"] != plan[i - 1]["group"]}


def press_cycle_s(press_s):
    return QUIET_S + press_s + WATCH_S + LOG_BUFFER_S + FETCH_EST_S


def print_plan(block, plan=None):
    t = 0.0
    lines = []
    if block == "starts":
        stops = group_starts(plan)
        for i, p in enumerate(plan):
            if i in stops:
                lines.append(f"{t / 60:6.1f} min  操作员停：看墙/相机，确认起点（{HEAD_NAMES[p['head']]}组）")
                t += PROMPT_EST_S
            lines.append(f"{t / 60:6.1f} min  #{p['n']:2d} 静站 {QUIET_S:.0f}s -> {DIR_NAMES[p['direction']]} "
                         f"{HEAD_NAMES[p['head']]} {p['press_s']:.1f}s{'（按位置调 2.5-6 s）' if p['direction'] == 'backward' else ''}"
                         f" -> 看 {WATCH_S:.0f}s")
            t += press_cycle_s(p["press_s"])
    else:
        lines.append(f"{t / 60:6.1f} min  操作员：扶住鸭子站直，按回车；它自己站后手离开再按回车")
        t += 2 * PROMPT_EST_S
        lines.append(f"{t / 60:6.1f} min  护着的策略站立 {PACK_STAND_S:.0f}s")
        t += PACK_STAND_S + LOG_BUFFER_S + FETCH_EST_S
        for k in range(1, PACK_STANDS + 1):
            lines.append(f"{t / 60:6.1f} min  无扶站立 {k}/{PACK_STANDS}：按回车开始，{PACK_STAND_S:.0f}s，问是否扶过")
            t += PROMPT_EST_S / 2 + PACK_STAND_S + LOG_BUFFER_S + FETCH_EST_S + PROMPT_EST_S / 2
        for k in range(1, PACK_WALKS + 1):
            lines.append(f"{t / 60:6.1f} min  前进 {k}/{PACK_WALKS}：放回起点按回车，静 2s，vx 0.25 {PACK_WALK_S:.0f}s，看 "
                         f"{WATCH_S:.0f}s，问是否往前走了")
            t += PROMPT_EST_S + 2.0 + PACK_WALK_S + WATCH_S + LOG_BUFFER_S + FETCH_EST_S + PROMPT_EST_S / 2
    for l in lines:
        print(l)
    print(f"合计约 {t / 60:.1f} 分钟（操作员每停一次按 {PROMPT_EST_S:.0f} 秒估；倒地重站和重复的按下另算，"
          f"每次重复约 {press_cycle_s(3.5) / 60:.1f} 分钟）")
    return t / 60


# ------------------------------------------------------------------ the one ssh session
class Link:
    def __init__(self):
        code = base64.b64encode(open(os.path.join(CODE, "a7z_agent.py"), "rb").read()).decode()
        remote = f"exec nice -n 5 python3 -u -c 'import sys,base64;exec(base64.b64decode(sys.argv[1]))' {code}"
        self.p = subprocess.Popen(["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8", "-o", "ServerAliveInterval=5",
                                   "-o", "ServerAliveCountMax=3", A7Z, remote],
                                  stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
        self.n = 0
        first = self.p.stdout.readline()
        if not first:
            raise SystemExit("连不上 A7Z（ssh a7z 失败）。鸭子开机了吗？")
        self.ready = json.loads(first)

    def call(self, op, **kw):
        self.n += 1
        self.p.stdin.write((json.dumps(dict(n=self.n, op=op, **kw)) + "\n").encode())
        self.p.stdin.flush()
        line = self.p.stdout.readline()
        if not line:
            raise SystemExit("和 A7Z 的连接断了。鸭子那边已自动发了零速指令。")
        h = json.loads(line)
        raw = None
        if "len" in h:
            raw = b""
            while len(raw) < h["len"]:
                chunk = self.p.stdout.read(h["len"] - len(raw))
                if not chunk:
                    raise SystemExit("和 A7Z 的连接断了（读日志时）。")
                raw += chunk
        return h, raw

    def close(self):
        try:
            self.p.stdin.close()
            self.p.wait(timeout=10)
        except Exception:
            self.p.kill()


def check_robot(link, policy):
    h, _ = link.call("hello")
    b = h.get("brain")
    if not b:
        raise SystemExit("A7Z 上没有在跑的大脑（walk_wired.py）。先启动大脑再运行。")
    base = os.path.basename((h.get("models") or "").rstrip("/"))
    if base not in (policy, "models-" + policy):
        raise SystemExit(f"大脑跑的是 {h.get('models')}，不是 {policy}。本脚本不部署策略。")
    s = h.get("slots") or {}
    if not s.get("walk61") or s.get("walk61") != s.get("stand61"):
        raise SystemExit(f"{policy} 不在两个槽里（walk61 和 stand61 的文件不同或缺失）。")
    lease = h.get("lease")
    if lease and 0 <= lease["idle_s"] <= 20:
        raise SystemExit(f"手机遥控页还在控制鸭子（{lease['name']}，{lease['idle_s']} 秒前）。关掉那个页面再运行。")
    print(f"大脑在跑：{h['models']}（两个槽都是 {policy}），日志 {b['log']}，当前指令 {json.dumps(h.get('cmd'))}", flush=True)
    return h


def last_row(link):
    _, raw = link.call("tail", bytes=40_000)
    rows = [l for l in raw.decode(errors="ignore").splitlines() if l.startswith('{"q"')]
    return json.loads(rows[-1]) if rows else None


def enter_policy_stand(link, head, why):
    """stand_entry_notes.md (b): the operator holds the duck upright, the direct walk-zero write starts the policy stand
    from the held pose; never the open-loop fixed stand ({"mode": "stand"}), which tips this robot."""
    input(f"\n>>> {why}把鸭子放在起点，四脚着地站直，用手扶着。好了按回车。")
    print("收到。现在让它自己站（策略站立，零速）……", flush=True)
    mb.send_walk_zero(link, head)
    time.sleep(4.0)
    r = last_row(link) or {}
    tl = sc.tilt(r["gb"]) if r.get("gb") else None
    if r.get("mode") != "walk" or r.get("policy") is None:
        raise SystemExit(f"没进入策略站立：mode={r.get('mode')} policy={r.get('policy')}。停止。")
    print(f"它在自己站了（模式 walk，策略槽 {r.get('policy')}，倾斜 {tl:.0f} 度）。", flush=True)
    input(">>> 慢慢松手。手离开后按回车。")
    print("收到，继续。", flush=True)


def look(link, stem, head):
    """Last night's wall/camera check (s2_routine.py look): head up, then left, ahead, right, one frame each, when
    a7z_cam.py publishes frames; otherwise the operator looks. Ends with the operator's Enter."""
    h, raw = link.call("frame")
    if not h.get("ok") or len(raw) != 16 + 640 * 360 * 3:
        input("\n>>> 没有头部相机画面。请你看一眼：鸭子前后各 1 米、左右半米内没有墙和东西，就按回车。")
        print("收到。", flush=True)
        return
    os.makedirs(os.path.join(HERE, "frames"), exist_ok=True)
    for name, yaw in (("left", 1.2), ("ahead", 0.0), ("right", -1.2)):
        link.call("put", cmd=with_head(ZERO, {"head_pitch": -0.7, "head_yaw": yaw, "head_roll": 0}))
        time.sleep(2.0)
        h, raw = link.call("frame")
        if len(raw) == 16 + 640 * 360 * 3:
            pix = raw[16:]
            rgb = bytearray(len(pix))
            rgb[0::3], rgb[1::3], rgb[2::3] = pix[2::3], pix[1::3], pix[0::3]
            base = os.path.join(HERE, "frames", f"{stem}_{time.strftime('%H%M%S')}_{name}")
            with open(base + ".ppm", "wb") as f:
                f.write(b"P6\n640 360\n255\n" + bytes(rgb))
            subprocess.run(["sips", "-s", "format", "png", base + ".ppm", "--out", base + ".png"], capture_output=True)
            print(f"  相机画面：{base}.png", flush=True)
    link.call("put", cmd=with_head(ZERO, head))
    input(">>> 看过画面和现场，周围没墙就按回车。")
    print("收到。", flush=True)


def fetch(link, t_from_mac, path):
    secs = time.time() - t_from_mac + 1.0
    h, raw = link.call("tail", bytes=int(secs * BYTES_PER_S))
    with open(path, "wb") as f:
        f.write(raw)
    return path


# ------------------------------------------------------------------ scoring (the same path for live and replay)
def heading_after(R, i):
    yaw, prev = 0.0, None
    for r in R[i:]:
        if prev is not None:
            dt = r["t"] - prev["t"]
            if 0 < dt < 0.1 and r["gyro"]:
                n = math.sqrt(sum(v * v for v in r["gb"])) or 1.0
                yaw += -math.degrees(sum(a * b for a, b in zip(r["gyro"], r["gb"])) / n * dt)
        prev = r
    return yaw


def score_slice(path, t_send, key, tol=0.1):
    """The press in this slice that starts at t_send (A7Z clock) with this (vx, vy, vtheta): start_score's press and
    release numbers, plus the heading change to the end of the slice, any fall or tilt stop in the slice after the press
    began, and the tilt in the quiet stand before it."""
    R = sc.read_rows([path])
    pick = None
    for i, j in sc.presses(R):
        if R[i]["key"] == key and R[i]["t"] >= t_send - tol and (tol <= 0.1 or abs(R[i]["t"] - t_send) <= tol):
            pick = (i, j)
            break
    if pick is None:
        return dict(missing=True, rows=len(R))
    i, j = pick
    s = dict(sc.score_press(R, i, j), **sc.score_release(R, j))
    after = R[i:]
    stop = sorted({str(r["mode"]) for r in after if r["mode"] != "walk"})
    tilt_after = max(sc.tilt(r["gb"]) for r in after)
    quiet = [r for r in R[:i] if s["t0"] - r["t"] <= QUIET_S]
    s.update(heading_slice=round(heading_after(R, i), 1), stop_modes=stop, tilt_slice_max=round(tilt_after, 1),
             quiet_tilt_max=round(max((sc.tilt(r["gb"]) for r in quiet), default=0.0), 1),
             quiet_s=round(s["t0"] - quiet[0]["t"], 1) if quiet else 0.0, missing=False)
    s["fall"] = bool(s["fell_in_press"] or s["fell"] or tilt_after > sc.FALL_DEG or "stand" in stop)
    s.pop("cmd", None)
    return s


def decide(s, is_repeat):
    """missing | fall | fall+repeat | repeat | next. A release with a loop gap over 100 ms is repeated once (S3 pass
    line), also when it fell (after the re-entry); a repeat is not repeated again."""
    if s.get("missing"):
        return "missing"
    rep = bool(s["gap"]) and not is_repeat
    if s["fall"]:
        return "fall+repeat" if rep else "fall"
    return "repeat" if rep else "next"


def press_line(p, s, x_cm=None, head_deg=None):
    tag = f"#{p['n']:2d}{'重复' if p.get('repeat_of') else ''} {DIR_NAMES[p['direction']]} {HEAD_NAMES[p['head']]}"
    if s.get("missing"):
        return f"{tag} | 日志里没找到这次按下"
    st = ("起步 是 " + f"{s['t_start']:.2f} 秒" + ("" if s["within_1s"] else "（超过 1 秒）")) if s["started"] else "起步 否"
    mv = (f"转 {s['yaw']:+.0f} 度" if p["direction"] in ("left", "right")
          else f"移动约 {s['travel'] * CM_PER_L:+.0f} cm（{s['travel']:+.2f} 段）")
    fall = f"倒了（倾斜 {s['tilt_slice_max']:.0f} 度）" if s["fall"] else "没倒"
    gap = (f"松开时卡顿 有（{max(s['loop_ms_max'], s['row_gap_ms_max']):.0f} ms）" if s["gap"] else "松开时卡顿 无")
    pos = "" if x_cm is None else f" | 离起点约 {x_cm:+.0f} cm，朝向 {head_deg:+.0f} 度"
    return f"{tag} | {st} | {mv} | {fall} | {gap}{pos}"


# ------------------------------------------------------------------ the starts block
def run_starts(args, link, stem, out):
    plan = plan_starts()
    stops = group_starts(plan)
    up, down = args.head_up, args.head_down
    h = check_robot(link, args.policy)
    print_plan("starts", plan)
    if (h.get("cmd") or {}).get("mode") != "walk":
        enter_policy_stand(link, None, "大脑不在策略站立。")
    else:
        link.call("zero", cmd=dict(ZERO))
        print("它已经在策略站立（walk 零速）。", flush=True)
    input(f"\n>>> 共 {len(plan)} 次按下。准备好了按回车开始。随时按 Ctrl-C 停（会发零速）。")
    print("收到，开始。", flush=True)
    sl = os.path.join(HERE, "slices", stem)
    os.makedirs(sl, exist_ok=True)
    x_l, heading, back_rate = 0.0, 0.0, None
    done = []
    queue = list(plan)
    k = 0
    while k < len(queue):
        p = queue[k]
        k += 1
        head = head_cmd(p["head"], up, down)
        if not p.get("repeat_of") and plan.index(p) in stops:
            look(link, stem, head)
        if p["direction"] == "backward":
            want = x_l / back_rate if back_rate else p["press_s"]
            p["press_s"] = round(min(BACK_MAX_S, max(BACK_MIN_S, want)), 1)
        zero = with_head(ZERO, head)
        t_mac = time.time()
        link.call("put", cmd=zero)
        print(f"\n#{p['n']:2d} 静站 {QUIET_S:.0f} 秒（下一下：{DIR_NAMES[p['direction']]}，{HEAD_NAMES[p['head']]}）", flush=True)
        time.sleep(QUIET_S - 3)
        for c in (3, 2, 1):
            print(f"   {c}", flush=True)
            time.sleep(1)
        cmd = with_head(dict(ZERO, **CMDS[p["direction"]]), head)
        if args.brain_for_s:
            cmd["for_s"] = p["press_s"]
            a, _ = link.call("put", cmd=cmd, release_after_s=p["press_s"] + 1.0, release_cmd=zero)
        else:
            a, _ = link.call("put", cmd=cmd, release_after_s=p["press_s"], release_cmd=zero)
        print(f"   按下：{DIR_NAMES[p['direction']]} {p['press_s']:.1f} 秒", flush=True)
        r, _ = link.call("released", timeout_s=p["press_s"] + 5)
        print("   松开", flush=True)
        time.sleep(WATCH_S + LOG_BUFFER_S)
        path = fetch(link, t_mac, os.path.join(sl, f"{p['n']:02d}{'r' if p.get('repeat_of') else ''}_{p['direction']}_{p['head']}.jsonl"))
        key = (float(cmd.get("vx", 0)), float(cmd.get("vy", 0)), float(cmd.get("vtheta", 0)))
        s = score_slice(path, a["t_write"], key)
        if not s.get("missing"):
            if p["direction"] in ("forward", "backward"):
                x_l += s["travel"]
                if p["direction"] == "backward" and s["travel"] < -0.3:
                    back_rate = -s["travel"] / p["press_s"]
            heading += s["heading_slice"]
        rec = dict(block="starts", policy=args.policy, **p, cmd=cmd, t_write=a["t_write"], t_release=r.get("t_release"),
                   release_by="brain for_s" if args.brain_for_s else "session agent zero write", slice=path,
                   x_cm=round(x_l * CM_PER_L), heading_deg=round(heading), **s)
        act = decide(s, bool(p.get("repeat_of")))
        rec["action"] = act
        print("   " + press_line(p, s, x_l * CM_PER_L, heading), flush=True)
        out.write(json.dumps(rec, ensure_ascii=False) + "\n")
        out.flush()
        done.append(rec)
        if act in ("repeat", "fall+repeat"):
            print("   松开时有大于 100 ms 的卡顿：这一下再做一次，两次都记下。", flush=True)
            queue.insert(k, dict(p, repeat_of=p["n"], press_s=PRESS_S[p["direction"]]))
        if act == "missing":
            input(">>> 日志里没找到这次按下。看一眼鸭子；它站着就按回车继续，不行就 Ctrl-C。")
            print("收到。", flush=True)
        elif act.startswith("fall"):
            print("   鸭子倒了，不再发指令。", flush=True)
            enter_policy_stand(link, head, "鸭子倒了。扶起来，")
            x_l, heading = 0.0, 0.0
            continue
        if abs(x_l * CM_PER_L) > KEEP_CM or abs(heading) > KEEP_DEG:
            link.call("zero", cmd=zero)
            input(f">>> 估计离起点 {x_l * CM_PER_L:+.0f} cm、朝向 {heading:+.0f} 度。把鸭子放回起点、朝原来的方向，按回车。")
            print("收到。", flush=True)
            x_l, heading = 0.0, 0.0
    link.call("zero", cmd=dict(ZERO))
    return done


# ------------------------------------------------------------------ the pack block
def stand_numbers(path, t_from, secs):
    R = [r for r in sc.read_rows([path]) if t_from <= r["t"] <= t_from + secs]
    if not R:
        return dict(missing=True)
    modes = sorted({str(r["mode"]) for r in R if r["mode"] != "walk"})
    tmax = max(sc.tilt(r["gb"]) for r in R)
    return dict(missing=False, rows=len(R), covered_s=round(R[-1]["t"] - R[0]["t"], 1), tilt_max=round(tmax, 1),
                stop_modes=modes, upright=tmax <= sc.FALL_DEG and not modes)


def ask_ok(text):
    a = input(f">>> {text}").strip().lower()
    print("收到。", flush=True)
    return a in ("", "y", "yes", "是")


def run_pack(args, link, stem, out):
    check_robot(link, args.policy)
    print_plan("pack")
    sl = os.path.join(HERE, "slices", stem)
    os.makedirs(sl, exist_ok=True)
    res = []

    def log(rec):
        rec.update(block="pack", policy=args.policy)
        out.write(json.dumps(rec, ensure_ascii=False) + "\n")
        out.flush()
        res.append(rec)

    print("\n飞行包装好，飞行电池绑好、不插电。", flush=True)
    enter_policy_stand(link, None, "")
    a, _ = link.call("zero", cmd=dict(ZERO))
    t_mac = time.time()
    print(f"护着的站立 {PACK_STAND_S:.0f} 秒开始（手护在旁边，不碰它）", flush=True)
    time.sleep(PACK_STAND_S + LOG_BUFFER_S)
    path = fetch(link, t_mac, os.path.join(sl, "guarded_stand.jsonl"))
    s = stand_numbers(path, a["t_write"], PACK_STAND_S)
    print(f"  护着的站立：{'站住了' if s.get('upright') else '没站住'}，最大倾斜 {s.get('tilt_max')} 度", flush=True)
    log(dict(trial="guarded_stand", slice=path, **s))
    if not s.get("upright"):
        return res
    for k in range(1, PACK_STANDS + 1):
        input(f"\n>>> 无扶站立 {k}/{PACK_STANDS}：手离开它，按回车开始 {PACK_STAND_S:.0f} 秒。")
        a, _ = link.call("zero", cmd=dict(ZERO))
        t_mac = time.time()
        print(f"  开始计时 {PACK_STAND_S:.0f} 秒", flush=True)
        time.sleep(PACK_STAND_S + LOG_BUFFER_S)
        path = fetch(link, t_mac, os.path.join(sl, f"stand{k}.jsonl"))
        s = stand_numbers(path, a["t_write"], PACK_STAND_S)
        print(f"  站立 {k}：{'站住了' if s.get('upright') else '没站住'}，最大倾斜 {s.get('tilt_max')} 度", flush=True)
        caught = not ask_ok("这 10 秒你没扶它？没扶直接回车，扶了输入 n 回车：")
        s["caught"] = caught
        s["ok"] = bool(s.get("upright")) and not caught
        log(dict(trial=f"stand{k}", slice=path, **s))
        if not s["ok"]:
            print("  这一项没过，本组结束。", flush=True)
            return res
    for k in range(1, PACK_WALKS + 1):
        input(f"\n>>> 前进 {k}/{PACK_WALKS}：把鸭子放回起点、朝前，手离开后按回车。")
        zero = dict(ZERO)
        t_mac = time.time()
        link.call("put", cmd=zero)
        print("  静 2 秒", flush=True)
        time.sleep(2.0)
        cmd = dict(ZERO, vx=0.25)
        if args.brain_for_s:
            cmd["for_s"] = PACK_WALK_S
            a, _ = link.call("put", cmd=cmd, release_after_s=PACK_WALK_S + 1.0, release_cmd=zero)
        else:
            a, _ = link.call("put", cmd=cmd, release_after_s=PACK_WALK_S, release_cmd=zero)
        print(f"  按下：前进 {PACK_WALK_S:.0f} 秒", flush=True)
        link.call("released", timeout_s=PACK_WALK_S + 5)
        print("  松开", flush=True)
        time.sleep(WATCH_S + LOG_BUFFER_S)
        path = fetch(link, t_mac, os.path.join(sl, f"walk{k}.jsonl"))
        s = score_slice(path, a["t_write"], (0.25, 0.0, 0.0))
        p = dict(n=k, direction="forward", head="level")
        print("  " + press_line(p, s), flush=True)
        seen = ask_ok("看到它往前走了、没倒、你也没扶？是就直接回车，否则输入 n 回车：")
        ok = not s.get("missing") and not s["fall"] and seen
        log(dict(trial=f"walk{k}", slice=path, owner_saw_ok=seen, ok=ok, travel_cm_est=None if s.get("missing")
                 else round(s["travel"] * CM_PER_L), **s))
        if not ok:
            print("  这一项没过，本组结束。", flush=True)
            return res
    return res


def pack_table(res):
    st = [r for r in res if r["trial"].startswith("stand")]
    wk = [r for r in res if r["trial"].startswith("walk")]
    L = ["P1 有飞行包（飞行电池绑好不插电）", ""]
    for r in res:
        if r["trial"] == "guarded_stand":
            L.append(f"护着的站立 10 秒：{'站住' if r.get('upright') else '没站住'}，最大倾斜 {r.get('tilt_max')} 度")
        elif r["trial"].startswith("stand"):
            L.append(f"{r['trial']}：{'站住' if r.get('ok') else '没过'}（倾斜 {r.get('tilt_max')} 度，扶过 {'是' if r.get('caught') else '否'}）")
        else:
            L.append(f"{r['trial']}：{'过' if r.get('ok') else '没过'}；前进估计 {r.get('travel_cm_est')} cm；倒 {'是' if r.get('fall') else '否'}；"
                     f"你看到往前走 {'是' if r.get('owner_saw_ok') else '否'}")
    L.append("")
    L.append(f"无扶站立 {sum(bool(r.get('ok')) for r in st)}/{PACK_STANDS}（过线 3/3）；"
             f"前进 {sum(bool(r.get('ok')) for r in wk)}/{PACK_WALKS}（过线 5/5）")
    return "\n".join(L)


# ------------------------------------------------------------------ the S3 table
def steadiness(paths, tag):
    if not paths:
        return []
    if not os.access(ODO_PY, os.X_OK):
        return None
    fd, tmp = tempfile.mkstemp(prefix=f"steady_{tag}_", suffix=".json")
    os.close(fd)
    p = subprocess.run([ODO_PY, os.path.join(CODE, "steadiness.py"), tmp] + paths, capture_output=True, text=True,
                       timeout=600)
    if p.returncode != 0:
        return None
    return json.load(open(tmp))


def med(v):
    v = [x for x in v if x is not None]
    return round(statistics.median(v), 2) if v else None


def starts_table(done, title, tag):
    L = [title, "", "方向 头 | 1.0 秒内起步 n/N（过线 10/10）| 起步过（不限时） | 起步秒数中位 | 松开后 2 秒内倒 / 动着松开数（过线 0/10）"
                    " | 松开时卡顿 >100 ms 次数"]
    groups = []
    for d in ("forward", "backward", "left", "right"):
        for h in ("level", "up", "down"):
            G = [r for r in done if r["direction"] == d and r["head"] == h and not r.get("missing")]
            if G:
                groups.append((d, h, G))
    for d, h, G in groups:
        n1 = sum(r["within_1s"] for r in G)
        ns = sum(r["started"] for r in G)
        moving = [r for r in G if r["started"]]
        falls = sum(r["fall"] for r in moving)
        L.append(f"{DIR_NAMES[d]} {HEAD_NAMES[h]} | {n1}/{len(G)} | {ns}/{len(G)} | "
                 f"{med([r['t_start'] for r in G if r['started']])} 秒 | {falls}/{len(moving)} | "
                 f"{sum(r['gap'] for r in G)}（重复 {sum(1 for r in G if r.get('repeat_of'))}）")
    miss = sum(1 for r in done if r.get("missing"))
    if miss:
        L.append(f"日志里没找到的按下：{miss}")
    qf = sum(1 for r in done if not r.get("missing") and r["quiet_tilt_max"] > sc.FALL_DEG)
    if qf:
        L.append(f"静站时倒：{qf}")
    L += ["", "直走稳定性（S2 的脚本；前进按下 >= 1 秒）：前 3 秒动作跳变中位（过线 <= 6.5 次/秒）| 慢偏航率 sd 中位（过线 <= 19 度/秒）"]
    for h in ("level", "up", "down"):
        paths = sorted({r["slice"] for r in done if r["direction"] == "forward" and r["head"] == h and not r.get("missing")})
        if not paths:
            continue
        st = steadiness(paths, f"{tag}_{h}")
        if st is None:
            L.append(f"前进 {HEAD_NAMES[h]}：没算出来（{ODO_PY} 不可用或 steadiness.py 出错）")
            continue
        ok = [x for x in st if x.get("j3") is not None]
        j3, sd = med([x["j3"] for x in ok]), med([x["slow_sd"] for x in ok])
        L.append(f"前进 {HEAD_NAMES[h]}：{len(ok)} 次 | 跳变 {j3}（{'过' if j3 is not None and j3 <= PASS['j3'] else '没过'}）| "
                 f"慢偏航 sd {sd}（{'过' if sd is not None and sd <= PASS['slow_sd'] else '没过'}）")
    fw = [r for r in done if r["direction"] == "forward" and r["head"] == "level" and not r.get("repeat_of")][:3]
    if fw:
        L.append(f"\n淘汰线（机器人）：前 3 次直走倒 {sum(r['fall'] for r in fw)} 次（2 次即淘汰）")
    return "\n".join(L)


# ------------------------------------------------------------------ dry run: last night's slices
EXPECT = {"b1_right": (15, 3, None), "b2": (9, 9, 6)}


def replay_starts():
    rec = [json.loads(l) for l in open(os.path.join(RL, "s2-routine", "routine_results.jsonl"))]
    files = [f for f in sorted(glob.glob(os.path.join(RL, "s2-routine", "slices", "*", "*.jsonl")))
             if not os.path.basename(f).startswith("slice_")]
    by_name = {}
    for f in files:
        by_name.setdefault(os.path.basename(f)[:-6], []).append(f)
    out = []
    for r in rec:
        if r.get("kind") not in ("walk", "turn") or r["policy"] not in ("bw-s2c-b1", "bw-s2c-b2"):
            continue
        t = datetime.fromisoformat(r["time"]).replace(tzinfo=sc.EST).timestamp()
        key = (float(r["command"]["vx"]), float(r["command"].get("vy", 0)), float(r["command"]["vtheta"]))
        s = None
        for f in by_name.get(r["name"], []):
            s = score_slice(f, t, key, tol=1.5)
            if not s.get("missing"):
                s["slice"] = f
                break
        if s is None or s.get("missing"):
            out.append(dict(record=r, missing=True))
            continue
        d = ("left" if key[2] > 0 else "right") if key[0] == 0 else ("forward" if key[0] > 0 else "backward")
        out.append(dict(record=r, direction=d, head="level" if not r.get("head") else "up", **s))
    return out


def dry_run(args):
    print(f"========== 演练（不连机器人）：{args.block} ==========")
    if args.block == "starts":
        plan = plan_starts()
        print(f"按下 {len(plan)} 次：头平 前进/后退/左转/右转 各 {N_PER}；抬头（head_pitch {args.head_up}）前进 {N_PER} + 后退 "
              f"{N_PER}；低头（head_pitch {args.head_down}）前进 {N_PER} + 后退 {N_PER}")
        mins = print_plan("starts", plan)
    else:
        mins = print_plan("pack")
    print(f"\n---------- 用昨晚的日志切片走一遍同一条打分路径 ----------")
    R = replay_starts()
    ok = [x for x in R if not x.get("missing")]
    print(f"routine_results 里 b1/b2 的按下 {len(R)} 次，找到切片 {len(ok)} 次")
    b1r = [x for x in ok if x["record"]["policy"] == "bw-s2c-b1" and x["direction"] == "right"
           and x["record"]["command"]["vtheta"] == -0.5 and not x["record"]["name"].startswith("fix")]
    b2 = [x for x in ok if x["record"]["policy"] == "bw-s2c-b2"]
    checks = []
    for tag, G in (("b1_right", b1r), ("b2", b2)):
        n, st, w1 = len(G), sum(x["started"] for x in G), sum(x["within_1s"] for x in G)
        en, est, ew1 = EXPECT[tag]
        good = n == en and st == est and (ew1 is None or w1 == ew1)
        checks.append(good)
        print(f"{tag}: {n} 次，起步 {st}，1 秒内 {w1}；应为 {en} 次，起步 {est}" + (f"，1 秒内 {ew1}" if ew1 is not None else "")
              + f" -> {'对' if good else '不对'}")
    print("\n逐次（b2，按 live 时的打印格式；会采取的动作）：")
    for k, x in enumerate(b2, 1):
        p = dict(n=k, direction=x["direction"], head=x["head"])
        print("  " + press_line(p, x) + f" -> {decide(x, False)}  [{x['record']['plan']}:{x['record']['name']}]")
    acts = {}
    for x in ok:
        acts[decide(x, False)] = acts.get(decide(x, False), 0) + 1
    print(f"全部 {len(ok)} 次的动作：{acts}（repeat = 松开时卡顿，重做一次；fall = 停发指令，请操作员扶起后重进策略站立）")
    done = []
    for k, x in enumerate(ok, 1):
        d = {kk: v for kk, v in x.items() if kk != "record"}
        d.update(n=k, policy=x["record"]["policy"])
        done.append(d)
    for pol in ("bw-s2c-b1", "bw-s2c-b2"):
        print("\n" + starts_table([d for d in done if d["policy"] == pol], f"表格演练：{pol}（昨晚的按下，不是 S3 的顺序）",
                                  f"dry_{pol}"))
    st = steadiness([os.path.join(RL, "s2-routine", "slices", "g8fjfsu_", f) for f in ("walk1.jsonl", "walk2.jsonl")],
                    "dry_passline")
    want = {(1795496250.71, 8.65, 23.9), (1795496284.71, 1.66, 25.4), (1795496286.06, 17.64, 33.3)}
    got = set() if st is None else {(x["t0"], x["j3"], x["slow_sd"]) for x in st}
    checks.append(got == want)
    print(f"\n稳定性脚本复现 b2_passline_result.json 的 3 次直走（j3 / 慢偏航 sd）：{sorted(got)} -> {'对' if got == want else '不对'}")
    if args.block == "pack":
        print("\n包组打分演练（b2 昨晚的 stand1 和 walk1 切片）：")
        f = os.path.join(RL, "s2-routine", "slices", "g8fjfsu_", "stand1.jsonl")
        t0 = sc.read_rows([f])[0]["t"] + 2.0
        print(f"  站立 10 秒：{stand_numbers(f, t0, PACK_STAND_S)}")
        w = next(x for x in b2 if x["record"]["name"] == "walk1")
        print("  前进：" + press_line(dict(n=1, direction="forward", head="level"), w)
              + f"；前进估计 {round(w['travel'] * CM_PER_L)} cm")
    print(f"\n计划时长 {mins:.1f} 分钟；验证 {'全部对' if all(checks) else '有不对的'}")
    return 0 if all(checks) else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--block", choices=("starts", "pack", "bend", "sit"), required=True)
    ap.add_argument("--attempts", type=int, default=5, help="bend / sit: number of attempts")
    ap.add_argument("--sit-default-guards", action="store_true",
                    help="sit: run although the brain has the default sit guards and the set has no brain-args file")
    ap.add_argument("--policy", default=None, help="policy set name on the A7Z (starts: default bw-s2c-b2)")
    ap.add_argument("--dry-run", action="store_true", help="no ssh: sequence, minutes, replay of last night's slices")
    ap.add_argument("--brain-for-s", action="store_true",
                    help="the brain's for_s fix is deployed: presses carry for_s (the agent still writes zero 1 s later)")
    ap.add_argument("--head-up", type=float, default=-0.65, help="head_pitch for the raised head (phone, absolute rad)")
    ap.add_argument("--head-down", type=float, default=1.35, help="head_pitch for the lowered head (absolute rad)")
    ap.add_argument("--enter-walk", action="store_true",
                    help="bend / sit: if the brain is in monitor and the duck is held upright (tilt <= 20 deg), count "
                         "down 3 s, write walk at zero command, wait for walk mode, stand 3 s, then the usual checks")
    args = ap.parse_args()
    if args.enter_walk and args.block not in ("bend", "sit"):
        raise SystemExit("--enter-walk 只用于 --block bend 和 --block sit")
    if args.block in ("bend", "sit"):
        if args.attempts < 1:
            raise SystemExit("--attempts 至少 1")
        if args.dry_run:
            sys.exit(mb.dry_run(args.block, args.attempts, args.enter_walk))
        stem = f"{args.block}_{args.policy or 'active'}_{time.strftime('%Y%m%d-%H%M%S')}"
        path = os.path.join(HERE, stem + ".jsonl")
        link = Link()
        done = []
        with open(path, "a") as out:
            out.write(json.dumps(dict(session=stem, args=vars(args), a7z_ready=link.ready), ensure_ascii=False) + "\n")
            try:
                done = mb.run_block(args, link, stem, out)
            finally:
                link.close()
        if not done:
            print(f"没有结果。逐次记录：{path}")
            return
        table = mb.table(args.block, done, stem)
        print("\n" + table)
        with open(os.path.join(HERE, stem + ".txt"), "w") as f:
            f.write(table + "\n")
        print(f"\n逐次记录：{path}\n表格：{os.path.join(HERE, stem + '.txt')}")
        return
    if args.policy is None:
        if args.block == "pack" and not args.dry_run:
            raise SystemExit("pack 要给 --policy（P1 的策略名）")
        args.policy = "bw-s2c-b2"
    for v in (args.head_up, args.head_down):
        if abs(v - HEAD_DEFAULT_PITCH) > HEAD_PITCH_DELTA_MAX:
            raise SystemExit(f"head_pitch {v} 超出手机和大脑的范围（{HEAD_DEFAULT_PITCH} ± {HEAD_PITCH_DELTA_MAX}）")
    if args.dry_run:
        sys.exit(dry_run(args))
    stem = f"{args.block}_{args.policy}_{time.strftime('%Y%m%d-%H%M%S')}"
    path = os.path.join(HERE, stem + ".jsonl")
    link = Link()
    done = []
    with open(path, "a") as out:
        out.write(json.dumps(dict(session=stem, args=vars(args), a7z_ready=link.ready), ensure_ascii=False) + "\n")
        try:
            done = run_starts(args, link, stem, out) if args.block == "starts" else run_pack(args, link, stem, out)
        except KeyboardInterrupt:
            print("\n停止。发零速。", flush=True)
            try:
                link.call("zero", cmd=dict(ZERO))
            except SystemExit:
                pass
        finally:
            link.close()
    if not done:
        print(f"没有结果。逐次记录：{path}")
        return
    if args.block == "starts":
        table = starts_table(done, f"S3 起步测试 {args.policy} {stem}", stem)
    else:
        table = pack_table(done)
    print("\n" + table)
    with open(os.path.join(HERE, stem + ".txt"), "w") as f:
        f.write(table + "\n")
    print(f"\n逐次记录：{path}\n表格：{os.path.join(HERE, stem + '.txt')}")


if __name__ == "__main__":
    main()
