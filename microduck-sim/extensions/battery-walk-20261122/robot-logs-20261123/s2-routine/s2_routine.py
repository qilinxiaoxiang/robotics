#!/usr/bin/env python3
"""Unattended robot routines for the S2 walking policies (battery-walk-20261122, stage S2). Runs on the Mac.

    python3 s2_routine.py POLICY passline     S2 pass-line routine: 3 zero-command stands of 15 s, 5 straight presses of
                                              5.5 s at vx 0.25, 3 left and 3 right turns of 6 s at vtheta 0.5
    python3 s2_routine.py POLICY back         backward presses (vx -0.4 x3, -0.2 x2, 4 s) with forward walks between
    python3 s2_routine.py POLICY starts       starts from a settled stand: stand 3 s or 10 s, then right, left or
                                              straight for 3 s, two of each

Walks and turns alternate so the robot shuttles about its start point; a dead-reckoned position (gyro heading, leg
odometry x 1.5) inserts a correcting turn before a walk that would end more than KEEP_M from the start. Every command
carries for_s, so the brain drops it by itself if this script dies. The robot side is only what checkup.py does: write
/tmp/duck_cmd.json, ps, tail -n of the brain log. One JSON row per step goes to routine_results.jsonl beside this file.
The pass-line steadiness measures (jumps over the first 3 s, slow yaw sd, turn-input sd) are computed afterwards from
the brain log with ../s2-*/analyse.py on the Mac mini; this script prints only the on-the-spot numbers.
"""
import json
import math
import os
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "..", "turn-load-20261121", "robot-checkup"))
import checkup as ck  # noqa: E402

ZERO = dict(ck.ZERO)
# S2_HEAD='{"neck_pitch": 0.6}' in the environment adds that head pose command (absolute model rad) to every command
# of the run, zero commands included, so the head stays there through stands, walks and turns.
HEAD = json.loads(os.environ.get("S2_HEAD") or "null")
if HEAD:
    ZERO["head"] = HEAD
KEEP_M = 1.2         # a walk may not be predicted to end farther than this from the start point
WALK_M = 1.0          # assumed length of a 5.5 s press for that prediction
ODO_GAIN = 1.5        # leg odometry under-reads straight walking by about a third (checkup README)
TURN_DPS = 33.0       # measured turn rate of the S2 policies at vtheta 0.5 (robot_comparison_20261123)
RESULTS = os.path.join(HERE, "routine_results.jsonl")


def step(name, kind, secs, release, **cmd):
    return dict(name=name, kind=kind, secs=secs, release=release, cmd=dict(ZERO, **cmd))


def plan_passline():
    w = lambda n: step(f"walk{n}", "walk", 5.5, 3.0, vx=0.25)
    L = lambda n: step(f"left{n}", "turn", 6.0, 2.5, vtheta=0.5)
    R = lambda n: step(f"right{n}", "turn", 6.0, 2.5, vtheta=-0.5)
    s = lambda n: step(f"stand{n}", "stand", 15.0, 0.0)
    return [s(1), w(1), L(1), w(2), R(1), w(3), L(2), w(4), R(2), w(5), L(3), R(3), s(2), s(3)]


def plan_back():
    out = []
    for n, vx in enumerate((-0.4, -0.4, -0.4, -0.2, -0.2), 1):
        out.append(step(f"back{n}", "walk", 4.0, 3.0, vx=vx))
        out.append(step(f"fwd{n}", "walk", 3.0, 3.0, vx=0.25))
    return out


def plan_starts():
    out = []
    n = 0
    for hold in (3.0, 10.0):
        for rep in (1, 2):
            for kind, cmd in (("turn", dict(vtheta=-0.5)), ("turn", dict(vtheta=0.5)), ("walk", dict(vx=0.25))):
                n += 1
                label = "right" if cmd.get("vtheta", 0) < 0 else "left" if cmd.get("vtheta", 0) > 0 else "walk"
                out.append(step(f"hold{hold:.0f}_{n}", "stand", hold, 0.0))
                out.append(step(f"start{hold:.0f}_{label}{rep}", kind, 3.0, 2.5, **cmd))
    return out


def plan_seq(spec):
    """A hand-written sequence, e.g. L2.7,W5,S10,R6,B4: L/R turn left/right at 0.5 rad/s, W walk at vx 0.25,
    B back at vx -0.4, b back at vx -0.2, S stand at zero command; the number is the seconds."""
    out = []
    for n, item in enumerate(spec.split(","), 1):
        item, _, smax = item.partition("s")          # R3s1.0: a turn with the brain's spin_max key set to 1.0
        item, _, amp = item.partition("v")           # R3v1.0: a turn commanded at 1.0 rad/s (the default is 0.5)
        k, secs = item[0], float(item[1:])
        if amp and k in "LR":
            out.append(step(f"seq{n}_{'left' if k == 'L' else 'right'}_v{amp}", "turn", secs, 2.5,
                            vtheta=float(amp) if k == "L" else -float(amp)))
            continue
        if k == "S":
            out.append(step(f"seq{n}_stand", "stand", secs, 0.0))
        elif k in "LR":
            extra = dict(spin_max=float(smax)) if smax else {}
            out.append(step(f"seq{n}_{'left' if k == 'L' else 'right'}{'_smax' + smax if smax else ''}", "turn", secs, 2.5,
                            vtheta=0.5 if k == "L" else -0.5, **extra))
        else:
            vx = dict(W=0.25, B=-0.4, b=-0.2)[k]
            out.append(step(f"seq{n}_{'walk' if vx > 0 else 'back'}", "walk", secs, 3.0, vx=vx))
    return out


PLANS = dict(passline=plan_passline, back=plan_back, starts=plan_starts, look=lambda: [],
             seq=lambda: plan_seq(sys.argv[3]))
LAT_M = 0.4           # a walk predicted to end farther than this to the side of the start heading's line is re-aimed
STOP_M = 1.3         # the plan stops (exit 4) when the position estimate is farther than this from its start point
LOOK_PITCH = -0.7     # head_pitch command (absolute model rad) that lifts the camera to the room; default 0.349


def look(tag):
    """Head up, then left, ahead and right (head_yaw +1.2, 0, -1.2 rad): three camera frames into frames/, so the
    agent can see how much free floor there is before the next plan. The feet do not move."""
    import shutil
    os.makedirs(os.path.join(HERE, "frames"), exist_ok=True)
    out = []
    for name, yaw in (("left", 1.2), ("ahead", 0.0), ("right", -1.2)):
        ck.put(dict(ZERO, head=dict(head_pitch=LOOK_PITCH, head_yaw=yaw)))
        time.sleep(2.0)
        p = ck.frame(f"{tag}_{name}", "look")
        if p:
            dst = os.path.join(HERE, "frames", f"{tag}_{name}.png")
            shutil.copy(p, dst)
            out.append(dst)
    ck.put(dict(ZERO))
    time.sleep(1.5)
    return out


def fetch(log, t_from):
    n = int((time.time() - t_from + 4) * 60)
    rows = ck.tick_rows(ck.ssh(f"tail -n {n} {log}", timeout=60).splitlines(True))
    return [x for x in rows if x[0]["t"] >= t_from]


def span(rows, cmd, t_send):
    """Row range of the first run of ticks after the send whose logged command has this vx and vtheta."""
    i = None
    for x, (r, _) in enumerate(rows):
        c = r.get("cmd") or {}
        hit = (r["t"] >= t_send - 0.05 and r.get("mode") == "walk"
               and abs(float(c.get("vx") or 0) - cmd["vx"]) < 1e-6 and abs(float(c.get("vtheta") or 0) - cmd["vtheta"]) < 1e-6)
        if hit and i is None:
            i = x
        if i is not None and not hit:
            return i, x - 1
    return (i, len(rows) - 1) if i is not None else None


def start_numbers(rows, i, j):
    """Start delay: first tick after the command where any joint is more than 0.08 rad from its value at the command;
    settled: largest joint change per tick under 0.002 rad over the second before the command."""
    q0, t0 = rows[i][0]["q"], rows[i][0]["t"]
    delay = None
    for x in range(i, j + 1):
        if max(abs(a - b) for a, b in zip(rows[x][0]["q"], q0)) > 0.08:
            delay = round(rows[x][0]["t"] - t0, 2)
            break
    pre = [x for x in range(1, i + 1) if t0 - rows[x][0]["t"] <= 1.0]
    dq = [max(abs(a - b) for a, b in zip(rows[x][0]["q"], rows[x - 1][0]["q"])) for x in pre]
    return dict(start_delay_s=delay, settled=bool(dq) and max(dq) < 0.002, pre_rows=len(dq),
                pre_max_dq=round(max(dq), 4) if dq else None)


def run_step(st, log, work, policy, plan):
    cmd = dict(st["cmd"])
    if st["kind"] != "stand":
        cmd["for_s"] = st["secs"] + 0.5
    print(f"\n>> {st['name']}：{json.dumps(st['cmd'])}，{st['secs']:.1f} 秒", flush=True)
    t_send = ck.put(cmd)
    time.sleep(st["secs"])
    if st["kind"] != "stand":
        ck.put(dict(ZERO))
        time.sleep(st["release"])
    time.sleep(1.3)                                  # the brain log is buffered about 1 s
    rows = fetch(log, t_send - 2.0)
    with open(os.path.join(work, f"{st['name']}.jsonl"), "w") as g:
        g.writelines(l for _, l in rows)
    got = span(rows, st["cmd"], t_send)
    off = sorted({str(r.get("mode")) for r, _ in rows if r["t"] >= t_send and r.get("mode") != "walk"})
    if got is None:
        print(f"  没找到这段的日志行（发送后模式 {off or ['walk']}）")
        return dict(name=st["name"], stop=off or ["no rows"], missing=True)
    i, j = got
    if st["kind"] == "stand":
        while j > i and rows[j][0]["t"] > t_send + st["secs"]:
            j -= 1
    m = ck.plain_metrics(rows, i, j)
    m.update(ck.odometry(rows, i, j, work))
    rec = dict(policy=policy, plan=plan, name=st["name"], kind=st["kind"], command=st["cmd"], seconds=m["T"],
               degrees=m["degrees"], back_deg=m["back_deg"], forward_cm=m.get("forward_cm"), left_cm=m.get("left_cm"),
               steps=m.get("steps"), steps_ps=m.get("steps_ps"), tilt_max=m["tilt_max"], stop=m["stop"] or off,
               jumps_per_s=m["jumps_per_s"], turn_input=m["turn_input"], slot=sorted({str(rows[x][0].get("policy")) for x in range(i, j + 1)}),
               battery_dv=rows[j][0].get("battery_dv"), log=log, head=HEAD,
               neck_pitch_deg=round(math.degrees(sum(rows[x][0]["q"][11] for x in range(i, j + 1)) / (j - i + 1)), 1),
               head_pitch_deg=round(math.degrees(sum(rows[x][0]["q"][10] for x in range(i, j + 1)) / (j - i + 1)), 1),
               time=time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime(m["t0"])))
    if st["kind"] != "stand":
        rec.update(start_numbers(rows, i, j))
    line = ck.say("stand" if st["kind"] == "stand" else st["name"], m)
    if st["kind"] != "stand":
        line += f"；起步延迟 {rec['start_delay_s']} 秒（起步前{'静止' if rec['settled'] else '未静止'}）"
    print("  " + line, flush=True)
    with open(RESULTS, "a") as f:
        f.write(json.dumps(rec, ensure_ascii=False) + "\n")
    return rec


def main():
    policy, plan = sys.argv[1], sys.argv[2]
    steps = PLANS[plan]()
    log, models = ck.brain()
    if log is None:
        raise SystemExit("A7Z 上没有在跑的大脑")
    duck_policy = ck.ssh("cat ~/duck-policy 2>/dev/null || true").strip()
    if not ck.models_match(policy, models, duck_policy):
        raise SystemExit(f"大脑跑的是 {models}，不是 {policy}")
    cur = json.loads(ck.ssh(f"cat {ck.CMD}"))
    if cur.get("mode") != "walk":                    # after a brain restart: fixed stand first, then the walk slot
        ck.put({"mode": "stand"})
        time.sleep(3.0)
        ck.put(dict(ZERO))
        time.sleep(4.0)
    print(f"策略 {policy}，流程 {plan}，共 {len(steps)} 步；大脑日志 {log}", flush=True)
    if plan == "look":
        for p in look(time.strftime("%H%M%S")):
            print(p)
        return
    work = tempfile.mkdtemp(prefix="s2routine_")
    out_of_range = False
    x = y = 0.0
    head = 0.0                                       # degrees, left positive, 0 = the heading at the start
    done = []
    try:
        for st in steps:
            if st["kind"] == "walk":
                reach = WALK_M * (1 if st["cmd"]["vx"] > 0 else -0.5) * st["secs"] / 5.5
                ex, ey = x + reach * math.cos(math.radians(head)), y + reach * math.sin(math.radians(head))
                want = None
                if math.hypot(ex, ey) > KEEP_M:
                    want = math.degrees(math.atan2(-y, -x)) + (0 if st["cmd"]["vx"] > 0 else 180)
                elif abs(ey) > LAT_M:
                    # the start heading is the corridor axis: aim the walk so it ends on that centre line
                    along = (1 if ex >= x else -1) * max(abs(reach), 0.3)
                    want = math.degrees(math.atan2(-y, along)) + (0 if st["cmd"]["vx"] > 0 else 180)
                if want is not None:
                    d = (want - head + 180) % 360 - 180
                    if abs(d) > 12:
                        fix = step(f"fix_before_{st['name']}", "turn", min(8.0, max(0.8, abs(d) / TURN_DPS)), 2.5,
                                   vtheta=0.5 if d > 0 else -0.5)
                        print(f"  位置估计 ({x:+.2f}, {y:+.2f}) m、朝向 {head:+.0f} 度：先转 {d:+.0f} 度朝回起点", flush=True)
                        r = run_step(fix, log, work, policy, plan)
                        done.append(r)
                        if r["stop"]:
                            break
                        head += r["back_deg"]
            r = run_step(st, log, work, policy, plan)
            done.append(r)
            if r["stop"]:
                print(f"  大脑离开了行走模式或没有日志行：{r['stop']}。停止，不再发指令。", flush=True)
                break
            h0 = head
            head += r["back_deg"]
            if st["kind"] == "walk" and r.get("forward_cm") is not None:
                mid = math.radians((h0 + head) / 2)
                dist = ODO_GAIN * r["forward_cm"] / 100
                x, y = x + dist * math.cos(mid), y + dist * math.sin(mid)
                print(f"  位置估计 ({x:+.2f}, {y:+.2f}) m，朝向 {head:+.0f} 度", flush=True)
                if math.hypot(x, y) > STOP_M:
                    print(f"  位置估计 ({x:+.2f}, {y:+.2f}) m 超出 {STOP_M} m：停下，先看环境。", flush=True)
                    out_of_range = True
                    break
    except KeyboardInterrupt:
        ck.put(dict(ZERO))
        raise SystemExit(1)
    if done and not done[-1]["stop"]:
        ck.put(dict(ZERO))
    print(f"\n========== {policy} {plan}：做了 {len(done)} 步，位置估计 ({x:+.2f}, {y:+.2f}) m，朝向 {head:+.0f} 度 ==========")
    for r in done:
        if r.get("missing"):
            print(f"{r['name']}：没有日志行")
            continue
        extra = "" if r["kind"] == "stand" else f"，起步延迟 {r.get('start_delay_s')} 秒{'（静止后）' if r.get('settled') else ''}"
        print(f"{r['name']}：{r['seconds']:.1f} 秒，{r['degrees']:+.0f} 度，前进 {r['forward_cm']} cm，{r['steps_ps']} 步/秒，"
              f"倾斜 {r['tilt_max']} 度，跳变 {r['jumps_per_s']}/秒{extra}{'，停止 ' + '/'.join(r['stop']) if r['stop'] else ''}")
    print(f"日志切片在 {work}；逐步结果追加到 {RESULTS}")
    sys.exit(3 if done and done[-1]["stop"] else 4 if out_of_range else 0)


if __name__ == "__main__":
    main()
