"""Bend-and-rise and sit-and-rise blocks for s3_session.py (--block bend, --block sit). Plain python3, stdlib only.

    python3 s3_session.py --block bend [--attempts 5] [--policy SET]      groundpick phase 0.4, hold, phase 1.0
    python3 s3_session.py --block sit  [--attempts 5] [--policy SET]      sit, then a walk command at zero stands it up
    python3 s3_session.py --block bend --dry-run                          no ssh: timeline, checks, fabricated-row verdicts

Commands (walk_wired.py 30-38 and 53-57): every attempt starts standing in walk mode at zero command (stand61), never
{"mode": "stand"} (the open-loop stand tips this robot forward: CURRENT-STATE walking_policy). The bend is
{"mode": "groundpick", "phase": 0.4} then {"phase": 1.0}; once the policy phase reaches 0.9 the brain itself writes walk
at zero command (walk_wired.py 1579-1582). The sit is {"mode": "sit"}; a walk command at zero stands it up, and the
brain hands over to that walk command once it is up for RISE_UP_S (walk_brain.py 773-781).

Timeline (A7Z-side seconds from the attempt's first write; the k1 brain rehearsal, k1-launch-20261124/COMMANDS.md 255):
  bend  0 walk zero (stand) | 5 groundpick 0.4 (reached about 1.6 s later: 0.02/GP_PERIOD per 20 ms tick,
        walk_brain.py 114 and 1062) | 10.6 groundpick 1.0 (after a 4 s hold at the bottom) | end 20
  sit   0 walk zero (stand) | 4 sit | 12 walk zero (stand up) | end 24

Verdicts, from the brain log only (rows of walk_wired.py 1754: info from walk_brain.tick 907-1224 plus t, mode, cmd):
  fall        IMU tilt (start_score.tilt, the existing blocks' rule) over 30 deg in walk mode, or over 60 deg while the
              bend or the sit runs (the bend pitches the trunk 24-30 deg and the sit sways back to about 38 deg in sim, so
              30 deg there is the motion, not a fall; 60 is above both brain guards, --max-tilt-gp 55, --max-tilt-sit 45)
  brain stop  any row in mode monitor, stand or off after the attempt starts: the brain's own trips (groundpick/sit trip
              -> monitor, walk trip -> stand; walk_wired.py 1454-1468); this script never writes those modes
  bend        went down = policy phase gp_phase reached 0.38 and peak tilt >= 10 deg; came back = gp_phase >= 0.9 then
              a walk row; handed back = walk at zero command afterwards; stood = 5 s of walk rows after the hand-back
  sit         seated = rows with sit_phase "seated" and sit_stalled not true (walk_brain.py 1096-1105); rose = sit_phase
              "rise" after the stand-up command and then a walk row; handed back, stood as for the bend
A fall or a brain stop ends the block (no more commands; the brain's own hold stays). So does an attempt that does not
end standing in walk mode.
"""
import json
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "robot-logs-20261123"))
import start_score as sc  # noqa: E402

ZERO = {"mode": "walk", "vx": 0, "vy": 0, "vtheta": 0}
GP_PERIOD_S = 4.0            # walk_brain.py 114
GP_DONE_PHASE = 0.9          # walk_wired.py 913
MOTION_FALL_DEG = 60.0
BEND_MIN_TILT_DEG = 10.0
STAND_AFTER_S = 5.0
STOP_MODES = ("monitor", "stand", "off")
LOG_BUFFER_S = 1.3           # s3_session.py: the brain log reaches the card about 1 s late
BYTES_PER_S = 155_000        # s3_session.py
LIVE_TAIL_BYTES = 12_000     # the last few rows of 2.3 kB


# ------------------------------------------------------------------ timeline
def bend_timeline(stand_s=5.0, phase_down=0.4, hold_s=4.0, end_s=20.0):
    descend_s = phase_down / (0.02 / GP_PERIOD_S) * 0.02
    up_t = round(stand_s + descend_s + hold_s, 2)
    steps = [dict(t=0.0, cmd=dict(ZERO), what="走路模式零速站"),
             dict(t=stand_s, cmd={"mode": "groundpick", "phase": phase_down}, what=f"弯腰到 phase {phase_down}"),
             dict(t=up_t, cmd={"mode": "groundpick", "phase": 1.0}, what="起身（phase 1.0，起完大脑自己交回零速站）")]
    if not stand_s < up_t < end_s:
        raise ValueError("bend timeline out of order")
    return dict(block="bend", steps=steps, end_s=float(end_s), up_t=up_t, sit_t=None, down_t=stand_s)


def sit_timeline(sit_at=4.0, up_at=12.0, end_after=12.0):
    if not 0 < sit_at < up_at:
        raise ValueError("sit timeline out of order")
    steps = [dict(t=0.0, cmd=dict(ZERO), what="走路模式零速站"),
             dict(t=sit_at, cmd={"mode": "sit"}, what="坐下"),
             dict(t=up_at, cmd=dict(ZERO), what="站起（走路零速），起来后交回 b2")]
    return dict(block="sit", steps=steps, end_s=float(up_at + end_after), up_t=up_at, sit_t=sit_at, down_t=sit_at)


def timeline(block, **kw):
    return bend_timeline(**kw) if block == "bend" else sit_timeline(**kw)


def print_timeline(tl, attempts):
    print(f"每次 {tl['end_s']:.0f} 秒，{attempts} 次，约 {attempts * (tl['end_s'] + 4) / 60:.1f} 分钟（含每次取日志）：")
    for s in tl["steps"]:
        print(f"  t = {s['t']:5.1f} s  {s['what']:<34s} {json.dumps(s['cmd'])}")
    print(f"  t = {tl['end_s']:5.1f} s  这一次结束，取日志切片打分")


# ------------------------------------------------------------------ rows
def motion_row(r):
    c = r.get("cmd") or {}
    try:
        key = (float(c.get("vx") or 0), float(c.get("vy") or 0), float(c.get("vtheta") or 0))
    except (TypeError, ValueError):
        key = None
    act = r.get("action")
    gb = r.get("gb")
    return dict(t=float(r["t"]), mode=r.get("mode"), cmd_mode=c.get("mode"), key=key, gb=gb,
                tilt=sc.tilt(gb) if gb else None, pitch=pitch_fwd(gb) if gb else None,
                gp_phase=r.get("gp_phase"), sit_phase=r.get("sit_phase"), sit_stalled=r.get("sit_stalled"),
                sit_up=r.get("sit_up"), amax=max(abs(a) for a in act) if act else None, loop_ms=r.get("loop_ms"))


def pitch_fwd(gb):
    """Trunk pitch in deg, + = forward: body gravity x is + when the robot leans forward (CURRENT-STATE.json
    open_loop_stand_pose: gravity x +0.066 = 4.0 deg forward)."""
    return math.degrees(math.atan2(gb[0], -gb[2]))


def read_rows(path):
    out = []
    with open(path, errors="ignore") as f:
        for line in f:
            if not line.startswith('{"q"'):
                continue
            try:
                r = json.loads(line)
            except ValueError:
                continue
            if r.get("t") and r.get("gb"):
                out.append(motion_row(r))
    out.sort(key=lambda x: x["t"])
    return out


# ------------------------------------------------------------------ verdicts
def _common(R, t0, tl):
    W = [r for r in R if t0 - 0.05 <= r["t"] <= t0 + tl["end_s"] + 0.5]
    falls = [r for r in W if r["tilt"] is not None and (
        r["tilt"] > MOTION_FALL_DEG or (r["mode"] == "walk" and r["tilt"] > sc.FALL_DEG))]
    stops = [r for r in W if r["mode"] in STOP_MODES]
    acts = [r["amax"] for r in W if r["amax"] is not None]
    return W, dict(rows=len(W), covered_s=round(W[-1]["t"] - W[0]["t"], 1) if W else 0.0,
                   fall=bool(falls), t_fall=round(falls[0]["t"] - t0, 2) if falls else None,
                   brain_stop=bool(stops), stop_mode=stops[0]["mode"] if stops else None,
                   t_stop=round(stops[0]["t"] - t0, 2) if stops else None,
                   peak_tilt=round(max((r["tilt"] for r in W if r["tilt"] is not None), default=0.0), 1),
                   max_action=round(max(acts), 2) if acts else None,
                   loop_ms_max=round(max((r["loop_ms"] or 0 for r in W), default=0.0), 1))


def _handback(W, t_from, t0, tl):
    """First walk row at zero command after t_from, and whether walk rows then cover STAND_AFTER_S upright."""
    hb = next((r for r in W if r["t"] >= t_from and r["mode"] == "walk" and r["key"] == (0.0, 0.0, 0.0)), None)
    if hb is None:
        return None, False, 0.0
    after = [r for r in W if r["t"] >= hb["t"]]
    run_end = hb["t"]
    for r in after:
        if r["mode"] != "walk" or r["tilt"] is None or r["tilt"] > sc.FALL_DEG:
            break
        run_end = r["t"]
    stood_s = run_end - hb["t"]
    return round(hb["t"] - t0, 2), stood_s >= STAND_AFTER_S - 0.05, round(stood_s, 1)


def verdict_bend(R, t0, tl):
    W, v = _common(R, t0, tl)
    gp = [r for r in W if r["mode"] == "groundpick" and r["gp_phase"] is not None]
    v["gp_max"] = round(max((r["gp_phase"] for r in gp), default=0.0), 3)
    down = [r for r in gp if r["gp_phase"] <= tl["steps"][1]["cmd"]["phase"] + 0.01]
    v["max_pitch_fwd"] = round(max((r["pitch"] for r in down if r["pitch"] is not None), default=0.0), 1)
    reached = any(r["gp_phase"] >= tl["steps"][1]["cmd"]["phase"] - 0.02 for r in gp)
    v["went_down"] = reached and v["peak_tilt"] >= BEND_MIN_TILT_DEG
    done = next((r for r in gp if r["gp_phase"] >= GP_DONE_PHASE), None)
    v["came_back"] = done is not None and any(r["t"] > done["t"] and r["mode"] == "walk" for r in W)
    t_hb, stood, stood_s = _handback(W, done["t"], t0, tl) if done else (None, False, 0.0)
    v.update(t_handback=t_hb, handed_back=t_hb is not None, stood_5s=stood, stood_s=stood_s)
    v["complete"] = v["went_down"] and v["came_back"] and stood and not v["fall"] and not v["brain_stop"]
    return v


def verdict_sit(R, t0, tl):
    W, v = _common(R, t0, tl)
    t_up = t0 + tl["up_t"]
    seated = [r for r in W if r["mode"] == "sit" and r["sit_phase"] == "seated"]
    v["stalled"] = any(r["sit_stalled"] is True for r in seated)
    v["seated"] = bool(seated) and not v["stalled"]
    v["seated_s"] = round(seated[-1]["t"] - seated[0]["t"], 1) if seated else 0.0
    sat = [r for r in W if r["mode"] == "sit" and r["sit_phase"] in ("down", "seated") and r["t"] < t_up]
    v["min_pitch"] = round(min((r["pitch"] for r in sat if r["pitch"] is not None), default=0.0), 1)
    rise = [r for r in W if r["mode"] == "sit" and r["sit_phase"] == "rise" and r["t"] >= t_up - 0.05]
    walk_after = next((r for r in W if rise and r["t"] > rise[0]["t"] and r["mode"] == "walk"), None)
    v["rose"] = bool(rise) and walk_after is not None
    t_hb, stood, stood_s = _handback(W, rise[0]["t"], t0, tl) if v["rose"] else (None, False, 0.0)
    v.update(t_handback=t_hb, handed_back=t_hb is not None, stood_5s=stood, stood_s=stood_s)
    v["complete"] = v["seated"] and v["rose"] and stood and not v["fall"] and not v["brain_stop"]
    return v


def verdict(block, R, t0, tl):
    return verdict_bend(R, t0, tl) if block == "bend" else verdict_sit(R, t0, tl)


def verdict_line(block, n, v):
    st = "完成" if v["complete"] else "没完成"
    parts = [f"第 {n} 次 {st}"]
    if block == "bend":
        parts.append(f"弯下 {'是' if v['went_down'] else '否'}（phase 到 {v['gp_max']:.2f}，最大前倾 {v['max_pitch_fwd']:+.0f} 度）")
        parts.append(f"起来 {'是' if v['came_back'] else '否'}")
    else:
        parts.append(f"坐下 {'是' if v['seated'] else '否'}（坐了 {v['seated_s']:.1f} 秒，最低后仰 {v['min_pitch']:+.0f} 度"
                     f"{'，腿没动：STALLED' if v['stalled'] else ''}）")
        parts.append(f"起来 {'是' if v['rose'] else '否'}")
    parts.append(f"交回走路零速 {'是 +' + format(v['t_handback'], '.1f') + ' s' if v['handed_back'] else '否'}，"
                 f"站了 {v['stood_s']:.1f} 秒{'（够 5 秒）' if v['stood_5s'] else ''}")
    parts.append(f"倒 {'是 +' + str(v['t_fall']) + ' s' if v['fall'] else '否'}")
    parts.append(f"大脑刹车 {'是（' + str(v['stop_mode']) + ' +' + str(v['t_stop']) + ' s）' if v['brain_stop'] else '否'}")
    parts.append(f"最大倾斜 {v['peak_tilt']:.0f} 度，最大动作 {v['max_action'] if v['max_action'] is not None else '-'} rad")
    return " | ".join(parts)


def summary_line(res):
    n = len(res)
    k = sum(1 for r in res if r.get("complete"))
    f = sum(1 for r in res if r.get("fall"))
    s = sum(1 for r in res if r.get("brain_stop"))
    return f"{n} attempts, {k} complete, {f} falls, {s} brain stops"


# ------------------------------------------------------------------ sit options
WIDE_OPTS = ("--hard-max-action", "--hard-max-action-sit", "--max-tilt-sit")


def _opts(tokens):
    out, i = {}, 0
    while i < len(tokens):
        t = tokens[i]
        if t.startswith("--"):
            if "=" in t:
                k, val = t.split("=", 1)
                out[k] = val
            elif i + 1 < len(tokens) and not tokens[i + 1].startswith("--"):
                out[t] = tokens[i + 1]
                i += 1
            else:
                out[t] = ""
        i += 1
    return out


def sit_option_check(argv, brain_args_text, allow_default=False):
    """(ok, message). With a brain-args file in the active set: every guard option it names must be on the running
    brain's command line with the same value. Without one: the running brain must carry a widened sit tilt guard (over
    30) and a widened action limit (over 3.0, plain or sit-only), unless allow_default (the defaults stop every sim
    sit halfway, ROBOT-DAY step 3)."""
    run = _opts(list(argv or []))
    if brain_args_text is not None:
        want = {k: v for k, v in _opts(brain_args_text.split()).items() if k in WIDE_OPTS}
        if not want:
            return True, f"brain-args 里没有放宽的坐下选项（{brain_args_text.strip()!r}），按大脑现在的选项跑"
        def same(a, b):
            try:
                return float(a) == float(b)
            except (TypeError, ValueError):
                return a == b
        bad = [f"{k} {v}（大脑：{run.get(k, '没有')}）" for k, v in want.items() if not same(run.get(k), v)]
        if bad:
            return False, ("大脑不是用这套策略要求的坐下选项启动的：" + "，".join(bad)
                           + "。按 brain-args 的选项重启大脑后再跑。")
        return True, "大脑带着 brain-args 要求的坐下选项：" + " ".join(f"{k} {v}" for k, v in want.items())
    tilt = float(run.get("--max-tilt-sit") or 30.0)
    act = max(float(run.get("--hard-max-action") or 3.0), float(run.get("--hard-max-action-sit") or 0.0))
    if tilt > 30.0 and act > 3.0:
        return True, f"大脑带着放宽的坐下选项：倾斜保护 {tilt:g} 度，动作保护 {act:g} rad（这套策略没有 brain-args 文件）"
    if allow_default:
        return True, f"大脑用默认保护值（倾斜 {tilt:g} 度，动作 {act:g} rad），按 --sit-default-guards 照跑"
    return False, (f"大脑的坐下保护值没放宽（倾斜 {tilt:g} 度，动作 {act:g} rad；这套策略也没有 brain-args 文件）。"
                   "模拟里默认值下每次都在坐到一半被刹住。用带 brain-args 的策略集部署（deploy_policy.py --brain-args "
                   "\"--hard-max-action-sit 4.5 --max-tilt-sit 45\"，只放宽坐下，走路保护不变）并重启大脑后再跑。")


# ------------------------------------------------------------------ robot side
def last_row(link):
    _, raw = link.call("tail", bytes=LIVE_TAIL_BYTES)
    rows = [l for l in raw.decode(errors="ignore").splitlines() if l.startswith('{"q"')]
    for l in reversed(rows):
        try:
            return motion_row(json.loads(l))
        except (ValueError, KeyError):
            continue
    return None


def live_line(rel, cmd, r):
    if r is None:
        return f"  +{rel:4.0f}s  指令 {cmd.get('mode')}{' ' + str(cmd['phase']) if 'phase' in cmd else ''} | 日志没读到"
    extra = ""
    if r["gp_phase"] is not None:
        extra = f" phase {r['gp_phase']:.2f}"
    elif r["sit_phase"]:
        extra = f"/{r['sit_phase']}"
    return (f"  +{rel:4.0f}s  指令 {cmd.get('mode')}{' ' + str(cmd['phase']) if 'phase' in cmd else ''} | "
            f"大脑 {r['mode']}{extra} | 倾斜 {r['tilt']:.0f} 度 前倾 {r['pitch']:+.0f} 度 | "
            f"动作 {'-' if r['amax'] is None else format(r['amax'], '.2f')} rad（日志约晚 1 秒）")


def live_alarm(r):
    if r is None:
        return None
    if r["mode"] in STOP_MODES:
        return f"大脑刹车了（模式 {r['mode']}）"
    if r["tilt"] is not None and (r["tilt"] > MOTION_FALL_DEG or (r["mode"] == "walk" and r["tilt"] > sc.FALL_DEG)):
        return f"倒了（倾斜 {r['tilt']:.0f} 度）"
    return None


def preflight(link, args):
    h, _ = link.call("hello")
    b = h.get("brain")
    if not b:
        raise SystemExit("A7Z 上没有在跑的大脑（walk_wired.py）。先启动大脑再运行。")
    lease = h.get("lease")
    if lease and 0 <= lease["idle_s"] <= 20:
        raise SystemExit(f"手机遥控页还在控制鸭子（{lease['name']}，{lease['idle_s']} 秒前）。关掉那个页面再运行。")
    models = h.get("models")
    base = os.path.basename((models or "").rstrip("/"))
    if args.policy and base not in (args.policy, "models-" + args.policy):
        raise SystemExit(f"大脑跑的是 {models}，不是 {args.policy}。本脚本不部署策略。")
    print(f"策略：~/duck-policy = {h.get('duck_policy')}；大脑 --models {b.get('models')}", flush=True)
    m = h.get("manifest_full") or h.get("manifest")
    print("MANIFEST：" + (json.dumps(m, ensure_ascii=False) if m else "没有 MANIFEST.json"), flush=True)
    print("槽 sha256：" + ", ".join(f"{k} {(v or '缺')[:12]}" for k, v in (h.get("slots") or {}).items()), flush=True)
    slot = "groundpick61" if args.block == "bend" else "sitstand61"
    if not (h.get("slots") or {}).get(slot):
        raise SystemExit(f"{models} 里没有 {slot}.onnx。")
    print("大脑命令行：" + " ".join(b.get("argv") or []), flush=True)
    _, raw = link.call("brainout")
    head = [l for l in raw.decode(errors="ignore").splitlines() if l.strip()][:12]
    print("大脑启动输出（前几行）：" + ("\n    " + "\n    ".join(head) if head else "读不到 .out"), flush=True)
    print(f"brain-args：{(h.get('brain_args') or '没有这个文件').strip()}", flush=True)
    if args.block == "sit":
        ok, msg = sit_option_check(b.get("argv"), h.get("brain_args"), args.sit_default_guards)
        print(msg, flush=True)
        if not ok:
            raise SystemExit(msg)
    r = last_row(link)
    if r is None or r["mode"] != "walk" or r["key"] != (0.0, 0.0, 0.0) or r["tilt"] is None or r["tilt"] > 20.0:
        state = "读不到日志" if r is None else f"模式 {r['mode']}，指令 {r['key']}，倾斜 {r['tilt']}"
        raise SystemExit(f"鸭子现在不是走路模式零速站着（{state}）。先让它在走路模式零速站稳，再运行这一段。")
    print(f"它在走路模式零速站着，倾斜 {r['tilt']:.0f} 度。", flush=True)
    return h


# ------------------------------------------------------------------ --enter-walk: monitor -> walk zero, no Enter key
ENTER_IDLE_MODES = ("monitor",)   # the mode ~/duck-run.sh starts the brain in
ENTER_TILT_MAX_DEG = 20.0         # the same upright line as preflight
ENTER_WAIT_S = 5.0
ENTER_SETTLE_S = 3


def send_walk_zero(link, head=None):
    """The one way these scripts start the policy stand: the agent's "zero" op with walk at zero command (s3_session
    enter_policy_stand, the pack block, uses this too). Never {"mode": "stand"}."""
    return link.call("zero", cmd=dict(ZERO, head=head) if head else dict(ZERO))


def enter_walk_decision(r):
    """("skip" | "send" | "refuse", message) from the brain's last log row."""
    if r is None:
        return "refuse", "读不到大脑日志，不知道鸭子现在什么状态。不发指令。"
    tilt = "?" if r["tilt"] is None else f"{r['tilt']:.0f}"
    if r["mode"] == "walk" and r["key"] == (0.0, 0.0, 0.0):
        return "skip", f"大脑已经在走路模式零速（倾斜 {tilt} 度），不用切换。"
    if r["mode"] not in ENTER_IDLE_MODES:
        return "refuse", (f"大脑现在是 {r['mode']} 模式（指令 {r['key']}），不是刚启动时的 monitor。"
                          "不发指令，先看看它在干什么。")
    if r["tilt"] is None or r["tilt"] > ENTER_TILT_MAX_DEG:
        return "refuse", (f"鸭子倾斜 {tilt} 度，没有立着（可能侧躺着）。先把它扶正、四脚着地用手扶住，"
                          "再运行。这次不发指令。")
    return "send", f"大脑在 monitor 模式，倾斜 {tilt} 度（扶着立着）。倒数 3 秒后切到走路模式零速站立。"


def _send_gate(h, args):
    """Refusal message or None: the preflight conditions that do not depend on the walk mode, checked before the
    switch so nothing is sent to a wrong brain (preflight repeats them, unchanged, afterwards)."""
    b = h.get("brain")
    if not b:
        return "A7Z 上没有在跑的大脑（walk_wired.py）。先启动大脑再运行。"
    lease = h.get("lease")
    if lease and 0 <= lease["idle_s"] <= 20:
        return f"手机遥控页还在控制鸭子（{lease['name']}，{lease['idle_s']} 秒前）。关掉那个页面再运行。"
    models = h.get("models")
    base = os.path.basename((models or "").rstrip("/"))
    if args.policy and base not in (args.policy, "models-" + args.policy):
        return f"大脑跑的是 {models}，不是 {args.policy}。本脚本不部署策略。"
    slot = "groundpick61" if args.block == "bend" else "sitstand61"
    if not (h.get("slots") or {}).get(slot):
        return f"{models} 里没有 {slot}.onnx。"
    if args.block == "sit":
        ok, msg = sit_option_check(b.get("argv"), h.get("brain_args"), args.sit_default_guards)
        if not ok:
            return msg
    return None


def enter_walk(link, args, poll_s=0.25):
    """--enter-walk: from the monitor mode ~/duck-run.sh leaves, with Shawn holding the duck upright, count down and
    write walk at zero command, wait for the brain to report walk, stand ENTER_SETTLE_S. True when it switched."""
    h, _ = link.call("hello")
    msg = _send_gate(h, args)
    if msg:
        raise SystemExit(msg)
    what, msg = enter_walk_decision(last_row(link))
    print(msg, flush=True)
    if what == "skip":
        return False
    if what == "refuse":
        raise SystemExit(msg)
    for c in (3, 2, 1):
        print(f"   {c}", flush=True)
        time.sleep(1)
    send_walk_zero(link)
    print(f"  发出：走路模式零速 {json.dumps(ZERO)}", flush=True)
    r = None
    for _ in range(int(round(ENTER_WAIT_S / poll_s))):
        time.sleep(poll_s)
        r = last_row(link)
        if r is not None and r["mode"] == "walk":
            break
    else:
        state = "读不到日志" if r is None else f"模式 {r['mode']}"
        raise SystemExit(f"发了走路零速，{ENTER_WAIT_S:.0f} 秒内大脑没有报走路模式（最后：{state}）。不再发指令；"
                         "控制文件里留着走路零速。先看大脑输出。")
    print(f"大脑进了走路模式。站 {ENTER_SETTLE_S} 秒：", flush=True)
    for k in range(1, ENTER_SETTLE_S + 1):
        time.sleep(1)
        r = last_row(link)
        tilt = "日志没读到" if r is None or r["tilt"] is None else f"倾斜 {r['tilt']:.0f} 度（模式 {r['mode']}）"
        print(f"  +{k}s  {tilt}", flush=True)
    return True


def prepare(link, args):
    """--enter-walk first when asked, then the unchanged preflight."""
    if getattr(args, "enter_walk", False):
        enter_walk(link, args)
    return preflight(link, args)


def run_attempt(link, tl, n, sl):
    t_mac = time.time()
    t_mono = time.monotonic()
    writes = []
    steps = list(tl["steps"])
    cmd_now = steps[0]["cmd"]
    alarm = None
    next_live = 1.0
    while True:
        rel = time.monotonic() - t_mono
        while steps and rel >= steps[0]["t"]:
            s = steps.pop(0)
            a, _ = link.call("put", cmd=s["cmd"])
            writes.append(dict(t=s["t"], t_write=a["t_write"], cmd=s["cmd"]))
            cmd_now = s["cmd"]
            print(f"  +{rel:4.1f}s  发出：{s['what']} {json.dumps(s['cmd'])}", flush=True)
        if rel >= tl["end_s"]:
            break
        if rel >= next_live:
            next_live += 1.0
            r = last_row(link)
            print(live_line(rel, cmd_now, r), flush=True)
            alarm = live_alarm(r)
            if alarm:
                print(f"  !! {alarm}：不再发指令，这一段结束。", flush=True)
                break
        time.sleep(0.05)
    time.sleep(LOG_BUFFER_S)
    path = os.path.join(sl, f"attempt_{n:02d}.jsonl")
    _, raw = link.call("tail", bytes=int((time.time() - t_mac + 1.0) * BYTES_PER_S))
    with open(path, "wb") as f:
        f.write(raw)
    t0 = writes[0]["t_write"]
    v = verdict(tl["block"], read_rows(path), t0, tl)
    return dict(attempt=n, t0=t0, t_end=t0 + tl["end_s"], writes=writes, slice=path, live_alarm=alarm, **v)


def run_block(args, link, stem, out):
    """Returns the attempt records. Ctrl-C mid-attempt: bend -> phase 1.0 (rise), sit -> walk zero (stand up),
    nothing when the brain has tripped."""
    tl = timeline(args.block)
    h = prepare(link, args)
    print_timeline(tl, args.attempts)
    sl = os.path.join(HERE, "logs", stem)
    os.makedirs(sl, exist_ok=True)
    res = []
    out.write(json.dumps(dict(block=args.block, preflight=dict(models=h.get("models"), duck_policy=h.get("duck_policy"),
                                                               manifest=h.get("manifest_full") or h.get("manifest"),
                                                               argv=(h.get("brain") or {}).get("argv"),
                                                               brain_args=h.get("brain_args"), slots=h.get("slots")),
                              timeline=tl), ensure_ascii=False) + "\n")
    try:
        for n in range(1, args.attempts + 1):
            print(f"\n第 {n}/{args.attempts} 次，{'弯腰起身' if args.block == 'bend' else '坐下起身'}，{tl['end_s']:.0f} 秒", flush=True)
            for c in (3, 2, 1):
                print(f"   {c}", flush=True)
                time.sleep(1)
            rec = run_attempt(link, tl, n, sl)
            print("  " + verdict_line(args.block, n, rec), flush=True)
            out.write(json.dumps(rec, ensure_ascii=False) + "\n")
            out.flush()
            res.append(rec)
            if rec["fall"] or rec["brain_stop"] or rec["live_alarm"]:
                print("  倒了或大脑刹车：这一段停，不再发指令。", flush=True)
                break
            if not rec["stood_5s"]:
                print("  这次没有以走路零速站住收尾：这一段停，先看日志。", flush=True)
                break
    except KeyboardInterrupt:
        r = last_row(link)
        if r is not None and r["mode"] not in STOP_MODES:
            cmd = {"mode": "groundpick", "phase": 1.0} if r["mode"] == "groundpick" else dict(ZERO)
            link.call("put", cmd=cmd)
            print(f"\n停止。发 {json.dumps(cmd)}。", flush=True)
        else:
            print("\n停止。大脑已刹车，不发指令。", flush=True)
    with open(os.path.join(sl, "windows.json"), "w") as f:
        json.dump([dict(attempt=r["attempt"], t0=r["t0"], t_end=r["t_end"], slice=os.path.basename(r["slice"]),
                        writes=r["writes"], complete=r["complete"]) for r in res], f, indent=1, ensure_ascii=False)
    return res


def table(block, res, stem):
    L = [f"{'弯腰起身' if block == 'bend' else '坐下起身'} {stem}", summary_line(res), ""]
    for r in res:
        L.append(verdict_line(block, r["attempt"], r))
    L.append(f"\n日志切片和每次的时间窗：{os.path.join(HERE, 'logs', stem)}/（attempt_NN.jsonl, windows.json，A7Z 时钟）")
    return "\n".join(L)


# ------------------------------------------------------------------ dry run
def fake_rows(block, case, t0=1000.0, dt=0.02):
    """Brain-log-shaped rows (walk_wired.py 1754 fields this module reads) for the verdict tests and the dry run."""
    tl = timeline(block)
    rows, t = [], t0
    up = [0.0, 0.0, -1.0]

    def g(deg_fwd):
        a = math.radians(deg_fwd)
        return [round(math.sin(a), 3), 0.0, round(-math.cos(a), 3)]

    def row(mode, gb, cmd, **kw):
        r = {"q": [0.0] * 14, "gb": gb, "action": kw.pop("action", [0.3] * 14), "t": round(t, 3), "mode": mode,
             "cmd": cmd, "loop_ms": 20.0}
        r.update(kw)
        return r

    while t < t0 + tl["end_s"] + 0.5:
        rel = t - t0
        if block == "bend":
            if rel < tl["down_t"]:
                rows.append(row("walk", up, dict(ZERO)))
            elif rel < tl["up_t"]:
                ph = min(0.4, (rel - tl["down_t"]) * 0.25)
                if case == "brain_stop" and rel > tl["down_t"] + 1.0:
                    rows.append(row("monitor", g(28), {"mode": "monitor"}))
                elif case == "fell" and rel > tl["down_t"] + 1.2:
                    rows.append(row("groundpick", g(85), {"mode": "groundpick", "phase": 0.4}, gp_phase=ph))
                else:
                    rows.append(row("groundpick", g(70 * ph), {"mode": "groundpick", "phase": 0.4}, gp_phase=ph,
                                    action=[1.6] + [0.2] * 13))
            else:
                ph = min(1.0, 0.4 + (rel - tl["up_t"]) * 0.25)
                if case in ("brain_stop", "fell"):
                    rows.append(rows[-1] | {"t": round(t, 3)})
                elif ph < GP_DONE_PHASE + 0.02 or case == "never_rose":
                    rows.append(row("groundpick", g(28 * (1 - ph) / 0.6), {"mode": "groundpick", "phase": 1.0},
                                    gp_phase=min(ph, 0.85) if case == "never_rose" else ph))
                else:
                    rows.append(row("walk", g(2), dict(ZERO)))
        else:
            if rel < tl["sit_t"] or (case == "never_sat" and rel < tl["up_t"]):
                rows.append(row("walk", up, dict(ZERO) if rel < tl["sit_t"] else {"mode": "sit"}))
            elif rel < tl["up_t"]:
                s = rel - tl["sit_t"]
                phase = "prep" if s < 0.8 else "down" if s < 2.8 else "seated"
                if case == "brain_stop" and s > 1.5:
                    rows.append(row("monitor", g(-46), {"mode": "monitor"}))
                elif case == "fell" and s > 1.5:
                    rows.append(row("sit", g(-88), {"mode": "sit"}, sit_phase=phase, sit_flag=1.0))
                else:
                    gb = g(-37) if phase == "down" else g(-5) if phase == "seated" else up
                    kw = dict(sit_phase=phase, sit_flag=0.0 if phase == "prep" else 1.0, action=[3.9] + [0.3] * 13)
                    if phase == "seated":
                        kw["sit_stalled"] = False
                    rows.append(row("sit", gb, {"mode": "sit"}, **kw))
            else:
                s = rel - tl["up_t"]
                if case in ("brain_stop", "fell"):
                    rows.append(rows[-1] | {"t": round(t, 3)})
                elif case == "never_sat":
                    rows.append(row("walk", up, dict(ZERO)))
                elif case == "never_rose" or s < 1.2:
                    rows.append(row("sit", g(-5 + 5 * min(1.0, s)), dict(ZERO), sit_phase="rise" if s < 4.0 or case != "never_rose" else "down",
                                    sit_flag=0.0, sit_stalled=False, sit_up=False))
                else:
                    rows.append(row("walk", g(2), dict(ZERO)))
        t += dt
    return [motion_row(r) for r in rows], t0


CASES = ("complete", "fell", "brain_stop", "never_sat", "never_rose")


def dry_run(block, attempts, enter_walk=False):
    print(f"========== 演练（不连机器人）：{block} ==========")
    tl = timeline(block)
    if enter_walk:
        print(f"--enter-walk：先读大脑最后一行日志。已经走路零速就不动；monitor 模式且倾斜 ≤ {ENTER_TILT_MAX_DEG:.0f} 度"
              f"（你扶着它立着）就倒数 3、2、1，发 {json.dumps(ZERO)}，等大脑报走路模式（最多 {ENTER_WAIT_S:.0f} 秒），"
              f"站 {ENTER_SETTLE_S} 秒每秒报倾斜，再做下面的开跑检查。倾斜大于 {ENTER_TILT_MAX_DEG:.0f} 度就拒绝，什么都不发。")
        up, side = [0.0, 0.0, -1.0], [0.0, -0.94, -0.34]
        for label, r in (("走路零速", dict(mode="walk", key=(0.0, 0.0, 0.0), tilt=sc.tilt(up))),
                         ("monitor 扶正", dict(mode="monitor", key=(0.0, 0.0, 0.0), tilt=sc.tilt(up))),
                         ("monitor 侧躺", dict(mode="monitor", key=(0.0, 0.0, 0.0), tilt=sc.tilt(side)))):
            what, msg = enter_walk_decision(r)
            print(f"  [{label}] -> {dict(skip='不发', send='发一次', refuse='拒绝')[what]}：{msg}")
        print()
    print_timeline(tl, attempts)
    print(f"\n摔倒：走路模式倾斜 > {sc.FALL_DEG:.0f} 度，{'弯腰' if block == 'bend' else '坐下'}过程中 > {MOTION_FALL_DEG:.0f} 度；"
          f"大脑刹车：模式变成 {'/'.join(STOP_MODES)}；交回后要站 {STAND_AFTER_S:.0f} 秒。倒了或刹车就停这一段。")
    if block == "sit":
        print("开跑前查坐下选项（例子）：")
        for argv, ba in ((["walk_wired.py", "--hard-max-action", "4.5", "--max-tilt-sit", "45"], None),
                         (["walk_wired.py"], None),
                         (["walk_wired.py", "--max-tilt-sit", "45"], "--hard-max-action 4.5 --max-tilt-sit 45\n")):
            ok, msg = sit_option_check(argv, ba)
            print(f"  {' '.join(argv[1:]) or '(默认)'} / brain-args {ba.strip() if ba else '无'} -> {'跑' if ok else '拒绝'}：{msg}")
    print("\n用造的日志行走一遍打分（每种情况一次）：")
    want = {"complete": True}
    good = True
    res = []
    for k, case in enumerate(c for c in CASES if not (block == "bend" and c == "never_sat")):
        R, t0 = fake_rows(block, case)
        v = verdict(block, R, t0, tl)
        v["attempt"] = k + 1
        res.append(v)
        ok = v["complete"] == want.get(case, False)
        good = good and ok
        print(f"  [{case}] " + verdict_line(block, k + 1, v) + f" -> {'对' if ok else '不对'}")
    print("\n" + summary_line(res))
    print(f"验证 {'全部对' if good else '有不对的'}")
    return 0 if good else 1
