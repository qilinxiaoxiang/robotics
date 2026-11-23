"""Offline tests of checkup.py (nothing touches the A7Z).

    python3 test_checkup.py

1. Replay: every segment of at least 3 s in the 2026-11-20 brain logs kept on this Mac (~/Backups/a7z-duck-logs-local)
   reproduces its row in ../yardstick/fwd-robot/segmetrics.jsonl: same start, length and step count, heading within
   0.1 deg, forward and left travel within 0.05 cm. The 2026-11-21 raw logs are not on this Mac (they are on the A7Z
   and the Mac mini's ~/duck-walks/raw), so the 11-20 battery-day segments stand in: a right turn of 4.6 s, three
   vx 0.25 walks and two zero-command stretches.
2. The live step picker finds the same segment in a tail-sized slice as the full replay does, and cuts the stand to 5 s.
3. Arithmetic on a synthetic log: a 0.5 rad/s turn for 6 s gives +171.9 deg, the tilt and the jump count are exact.
4. The routine: stand, walk1..3, right1, left1, right2, left2, right3, left3; a put-back wait (zero command held,
   Enter read) before every item after the first walk, none with --no-pause; the run loop against a fake A7Z both ways.
5. The summary: per item the three values with min and median, and the T1 kill line on the smallest right turn.
"""
import contextlib
import io
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import checkup  # noqa: E402

LOGDIR = os.path.expanduser("~/Backups/a7z-duck-logs-local")
SEGM = os.path.join(HERE, "..", "yardstick", "fwd-robot", "segmetrics.jsonl")
LOGS = ["app1120-ours55b", "app1120-165314"]
fails = []


def check(ok, what):
    print(("PASS " if ok else "FAIL ") + what)
    if not ok:
        fails.append(what)


def test_replay():
    ref = [json.loads(l) for l in open(SEGM)]
    for name in LOGS:
        path = os.path.join(LOGDIR, f"duck_wired_log_{name}.jsonl")
        if not os.path.exists(path):
            check(False, f"{name}: raw log missing at {path}")
            continue
        with contextlib.redirect_stdout(io.StringIO()):
            got = checkup.replay(path, 3.0)
        want = [s for s in ref if s["log"] == name]
        check(len(got) == len(want), f"{name}: {len(got)} segments, segmetrics has {len(want)}")
        for s in want:
            m = [g for g in got if abs(g["t0"] - s["t0"]) < 1e-6]
            if not m:
                check(False, f"{s['tag']}: no replayed segment starts at {s['t0']}")
                continue
            m = m[0]
            ok = (m["cl"] == s["cl"] and abs(m["T"] - s["T"]) < 0.006 and m.get("odo") == "ok" and m["steps"] == s["steps"]
                  and abs(m["degrees"] - s["hd"]) <= 0.1 and abs(m["hd"] - s["hd"]) < 1e-6
                  and abs(100 * m["bf"] - 100 * s["bf"]) < 0.05 and abs(100 * m["bl"] - 100 * s["bl"]) < 0.05)
            check(ok, f"{s['tag']}: deg {m['degrees']:+.1f} (ref {s['hd']:+.1f}), fwd {m['forward_cm']:+.1f} cm "
                      f"(ref {100 * s['bf']:+.1f}), left {m['left_cm']:+.1f} (ref {100 * s['bl']:+.1f}), "
                      f"steps {m['steps']} (ref {s['steps']}), T {m['T']} (ref {s['T']})")


def test_pick():
    path = os.path.join(LOGDIR, "duck_wired_log_app1120-ours55b.jsonl")
    if not os.path.exists(path):
        check(False, "pick: raw log missing")
        return
    with open(path, errors="ignore") as fh:
        rows = checkup.tick_rows(fh)
    full = {(k[0], round(rows[i][0]["t"], 3)): (i, j) for k, i, j in checkup.segments(rows, 3.0)}
    turn = [v for k, v in full.items() if k[0] == "turn"][0]
    t0, t1 = rows[turn[0]][0]["t"], rows[turn[1]][0]["t"]
    tail = [x for x in rows if t0 - 0.03 - checkup.PRE - 0.5 <= x[0]["t"] <= t1 + checkup.BACK_S + 1.0]
    i, j = checkup.pick(tail, "right1", t0 - 0.03, 6.0)
    a = checkup.plain_metrics(rows, *turn)
    b = checkup.plain_metrics(tail, i, j)
    check(abs(tail[i][0]["t"] - t0) < 1e-9 and abs(tail[j][0]["t"] - t1) < 1e-9 and a["degrees"] == b["degrees"]
          and a["back_deg"] == b["back_deg"], f"pick turn in a tail slice: {b['degrees']:+.1f} deg, back {b['back_deg']:+.1f} "
                                              f"(full log {a['degrees']:+.1f}, back {a['back_deg']:+.1f})")
    zero = [v for k, v in full.items() if k[0] == "zero"][0]
    z0 = rows[zero[0]][0]["t"]
    tail = [x for x in rows if z0 - 2 <= x[0]["t"] <= z0 + 9]
    i, j = checkup.pick(tail, "stand", z0, 5.0)
    T = tail[j][0]["t"] - tail[i][0]["t"]
    check(4.9 <= T <= 5.0, f"pick stand cut to 5 s: {T:.2f} s")


def test_synthetic():
    lines, t = [], 1000.0
    for n in range(301):  # 6 s at 50 Hz
        r = {"q": [0.0] * 14, "t": t + n * 0.02, "mode": "walk", "torque": True,
             "cmd": {"mode": "walk", "vx": 0, "vy": 0, "vtheta": 0.5, "for_s": 6},
             "gb": [0.0, math.sin(math.radians(10)) if n == 150 else 0.0, -1.0], "gyro_body": [0.0, 0.0, 0.5],
             "action": [0.6 if n % 100 == 50 else 0.0] + [0.0] * 13, "turn": 1.0}
        lines.append(json.dumps(r) + "\n")
    rows = checkup.tick_rows(lines)
    (k, i, j), = checkup.segments(rows, 1.0)
    m = checkup.plain_metrics(rows, i, j)
    want_deg = math.degrees(0.5 * 6.0)
    tilt_want = math.degrees(math.atan(math.sin(math.radians(10))))
    check(abs(m["degrees"] - want_deg) < 0.05, f"synthetic turn: {m['degrees']} deg (want {want_deg:.1f})")
    check(abs(m["tilt_max"] - tilt_want) < 0.05, f"synthetic tilt: {m['tilt_max']} deg (want {tilt_want:.1f})")
    check(m["jumps"] == 6 and m["stop"] == [], f"synthetic jumps: {m['jumps']} (want 6: up and down at ticks 50, 150, 250), stop {m['stop']}")
    lines[-1] = lines[-1].replace('"mode": "walk", "torque"', '"mode": "stand", "torque"')
    rows = checkup.tick_rows(lines)
    k, i, j = checkup.segments(rows, 1.0)[0]
    check(checkup.plain_metrics(rows, i, j)["stop"] == ["stand"], "synthetic stop: a row in stand mode after the turn is a stop")


def test_steps():
    names = [s[0] for s in checkup.STEPS]
    check(names == ["stand", "walk1", "walk2", "walk3", "right1", "left1", "right2", "left2", "right3", "left3"],
          f"segment order {names}")
    cmds = {s[0]: s[2] for s in checkup.STEPS}
    check(cmds["stand"] == checkup.ZERO and cmds["stand"] is not checkup.ZERO, "stand sends a copy of the zero command")
    check(all(cmds[f"walk{n}"] == dict(checkup.ZERO, vx=0.25, for_s=2) for n in (1, 2, 3)), "walks: vx 0.25 for 2 s")
    check(all(cmds[f"right{n}"] == dict(checkup.ZERO, vtheta=-0.5, for_s=6) and
              cmds[f"left{n}"] == dict(checkup.ZERO, vtheta=0.5, for_s=6) for n in (1, 2, 3)), "turns: vtheta -/+0.5 for 6 s")
    check(checkup.ITEMS == names[1:], "nine numbered items, walk1 first")
    paused = [n for n in names if checkup.needs_pause(n)]
    check(paused == names[2:], f"put-back before every item after the first walk: {paused}")
    check(not any(checkup.needs_pause(n, False) for n in names), "--no-pause: no put-back")
    z = {"mode": "walk", "vx": 0, "vy": 0, "vtheta": 0}
    exact = [("stand", "站立 5 秒，零指令", z, 5.0)]
    exact += [(f"walk{n}", f"直走 2 秒，vx 0.25（第 {n} 次）", dict(z, vx=0.25, for_s=2), 2.0) for n in (1, 2, 3)]
    for n in (1, 2, 3):
        exact += [(f"right{n}", f"原地右转 6 秒（第 {n} 次）", dict(z, vtheta=-0.5, for_s=6), 6.0),
                  (f"left{n}", f"原地左转 6 秒（第 {n} 次）", dict(z, vtheta=0.5, for_s=6), 6.0)]
    check(checkup.STEPS == exact and checkup.PROFILES[None] == (checkup.STEPS, checkup.ITEMS, 0.0),
          "default routine is exactly the existing list (names, texts, commands, seconds), no release window")


def test_profile_s1():
    steps, items, release = checkup.PROFILES["s1"]
    names = [s[0] for s in steps]
    check(names == ["stand1", "stand2", "stand3", "walk1", "walk2", "walk3",
                    "right1", "left1", "right2", "left2", "right3", "left3"], f"s1 order {names}")
    cmds, secs = {s[0]: s[2] for s in steps}, {s[0]: s[3] for s in steps}
    check(all(cmds[f"stand{n}"] == checkup.ZERO and cmds[f"stand{n}"]["mode"] == "walk" and secs[f"stand{n}"] == 15.0
              for n in (1, 2, 3)), "s1 stands: 3 x 15 s, walk mode at zero command")
    check(all(cmds[f"walk{n}"] == dict(checkup.ZERO, vx=0.25, for_s=20) and secs[f"walk{n}"] == 20.0 for n in (1, 2, 3)),
          "s1 walks: 3 x vx 0.25 for 20 s")
    check(release == 3.0, f"s1 release window {release} s after each walk")
    default = [s for s in checkup.STEPS if s[0].startswith(("right", "left"))]
    check(steps[6:] == default, "s1 turns: the default six turns unchanged")
    check(items == names[3:] and [n for n in names if checkup.needs_pause(n, True, items)] == names[4:],
          "s1 put-back before every item after the first walk")


def test_summary():
    def rec(seg, deg, fwd=None, stop=()):
        return dict(segment=seg, degrees=deg, forward_cm=fwd, tilt_max=8.0, jumps_per_s=0.1, stop=list(stop))
    res = [rec("stand", 0.0, 0.1), rec("walk1", 0.0, 20.0), rec("walk2", 1.0, None), rec("walk3", 0.0, 24.0),
           rec("right1", -150.0, 2.0), rec("left1", 140.0, 1.0), rec("right2", -55.0, 3.0), rec("left2", 120.0, 1.0),
           rec("right3", -130.0, 1.0)]
    st = {s["item"]: s for s in checkup.item_stats(res)}
    check(st["walk"]["values"] == [20.0, None, 24.0] and st["walk"]["min"] == 20.0 and st["walk"]["median"] == 22.0,
          f"summary walks {st['walk']}")
    check(st["right"]["values"] == [150.0, 55.0, 130.0] and st["right"]["min"] == 55.0 and st["right"]["median"] == 130.0,
          f"summary rights {st['right']}")
    check(st["left"]["values"] == [140.0, 120.0, None] and st["left"]["min"] == 120.0 and st["left"]["median"] == 130.0,
          f"summary lefts {st['left']}")
    with contextlib.redirect_stdout(io.StringIO()) as out:
        checkup.summary("x", res)
    o = out.getvalue()
    check("右转 3 次：+150.0 / +55.0 / +130.0 度，最少 +55.0，中位 +130.0 度" in o and "直走前进 3 次：" in o
          and "左转 3 次：" in o, "summary prints the three values, min and median per item")
    check("右转最少 55 度 / 6 秒：低于 T1 淘汰线" in o and "判定：淘汰" in o, "T1 kill on the smallest right turn")
    with contextlib.redirect_stdout(io.StringIO()) as out:
        checkup.summary("x", [r for r in res if r["segment"] != "right2"])
    check("不低于 T1 淘汰线" in out.getvalue() and "没触发淘汰条件" in out.getvalue(), "no kill when every right turn >= 60")


SENT = []      # (virtual time, command) of the last fake_run


def fake_run(pause, profile=None, fall=None, start=None, earlier=(), lose_nudge=False):
    """The whole `run` loop against a fake A7Z: a virtual clock, and a fake brain that writes 50 Hz rows for the commands
    put() sends (for_s expiry as walk_wired.py does it, turning at vtheta rad/s, and walk_brain.py's slot choice: walk
    mode logs policy "stand" until a tick with a command above 1e-3, then "walk" until the mode changes; lose_nudge makes
    it miss commands under 0.01 rad/s). Returns the commands sent, the result records, the prompts shown by input() and
    the printed text."""
    import builtins
    import tempfile
    clock = [5000.0]
    sent, rows, prompts = [], [], []
    brain = {"mode": None, "stepped": False}
    SENT[:] = []
    log = "/home/radxa/duck-logs/duck_wired_log_fake.jsonl"

    def advance(dt):
        end = clock[0] + dt
        t = rows[-1]["t"] if rows else clock[0]
        while t + 0.02 <= end:
            t += 0.02
            c = dict(sent[-1][1]) if sent else {"mode": "monitor"}
            if c.get("for_s") is not None and t - sent[-1][0] > c["for_s"]:
                c = {"mode": "walk", "vx": 0.0, "vy": 0.0, "vtheta": 0.0}
            if fall and sent and fall(sent[-1][1]) and t - sent[-1][0] > 3.0:
                c = dict(c, mode="stand")          # the brain's tilt guard: the duck fell during this command
            if c.get("mode") != brain["mode"]:
                brain.update(mode=c.get("mode"), stepped=False)
            vx, vy, vth = (float(c.get(k) or 0) for k in ("vx", "vy", "vtheta"))
            if math.hypot(vx, vy, vth) > 1e-3 and not (lose_nudge and math.hypot(vx, vy, vth) < 0.01):
                brain["stepped"] = True
            r = {"q": [0.0] * 14, "t": t, "mode": c.get("mode"), "torque": True, "cmd": c, "gb": [0.0, 0.0, -1.0],
                 "gyro_body": [0.0, 0.0, vth], "action": [0.0] * 14, "turn": 0.0}
            if c.get("mode") == "walk":
                r["policy"] = "walk" if brain["stepped"] else "stand"
            rows.append(r)
        clock[0] = end

    def fake_ssh(cmd, stdin=None, timeout=40):
        if cmd.startswith("ps "):
            return f"/home/radxa/.venvs/duck-policy/bin/python walk_wired.py --port /dev/ttyAS2 --models {checkup.KNOWN['walk61']} --log {log}\n"
        if cmd.startswith("cat > /tmp/duck_cmd.json"):
            sent.append((clock[0], json.loads(stdin)))
            return ""
        if cmd.startswith("tail -n "):
            n = int(cmd.split()[2])
            return "".join(json.dumps(r) + "\n" for r in rows[-n:])
        return ""
    saved = (checkup.ssh, checkup.time.time, checkup.time.sleep, builtins.input, checkup.RESULTS, checkup.odometry)
    res = os.path.join(tempfile.mkdtemp(), "results.jsonl")
    with open(res, "w") as f:
        f.writelines(json.dumps(r, ensure_ascii=False) + "\n" for r in earlier)
    checkup.ssh, checkup.time.time, checkup.time.sleep = fake_ssh, lambda: clock[0], advance
    def fake_input(prompt=""):
        prompts.append(prompt)
        advance(10.0)              # the operator takes 10 s to put the duck back; the brain keeps logging
        return ""
    builtins.input, checkup.RESULTS = fake_input, res
    checkup.odometry = lambda *a: dict(odo="skipped in the fake-robot test")
    saved_frame, checkup.frame = checkup.frame, (lambda *a: None)   # frame() calls ssh itself: never reach the A7Z
    try:
        with contextlib.redirect_stdout(io.StringIO()) as out:
            checkup.run("walk61", "test", pause=pause, profile=profile, start=start)
    finally:
        checkup.ssh, checkup.time.time, checkup.time.sleep, builtins.input, checkup.RESULTS, checkup.odometry = saved
        checkup.frame = saved_frame
    SENT[:] = sent
    return [c for _, c in sent], [json.loads(l) for l in open(res)][len(earlier):], prompts, out.getvalue()


def test_run_with_fake_robot():
    for pause in (True, False):
        tag = "fake robot" + ("" if pause else " --no-pause")
        cmds, got, prompts, out = fake_run(pause)
        want = []
        for name, _, cmd, _ in checkup.STEPS:
            if pause and name not in ("stand", "walk1"):
                want.append(checkup.ZERO)          # zero command held during the put-back
            want.append(cmd)
        want.append(checkup.ZERO)
        check(cmds == want, f"{tag}: {len(cmds)} commands sent in order")
        deg = {r["segment"]: r["degrees"] for r in got}
        check([r["segment"] for r in got] == [s[0] for s in checkup.STEPS], f"{tag}: one result per step {list(deg)}")
        check(all(abs(deg[f"right{n}"] + 171.9) < 1.5 and abs(deg[f"left{n}"] - 171.9) < 1.5 for n in (1, 2, 3))
              and abs(deg["stand"]) < 0.1 and all(abs(deg[f"walk{n}"]) < 0.1 for n in (1, 2, 3)), f"{tag}: degrees {deg}")
        backs = prompts[1:]
        if pause:
            check(len(backs) == 8 and all("把鸭子放回起点" in p for p in backs)
                  and [p.split("（第 ")[1].split(" 项")[0] for p in backs] == [str(n) for n in range(2, 10)]
                  and all("共 9 项" in p for p in backs), f"{tag}: put-back prompts for items 2 to 9")
        else:
            check(backs == [], f"{tag}: only the start prompt, no put-back ({len(prompts)} prompts)")
        rights = " / ".join(f"{-deg[f'right{n}']:+.1f}" for n in (1, 2, 3))
        check("体检结果" in out and "扭矩保持" in out and f"右转 3 次：{rights} 度" in out and "左转 3 次：" in out
              and "直走前进 3 次：" in out, f"{tag}: summary block printed with three right turns ({rights}), torque left on")
        check(all("profile" not in r and "_release" not in r["segment"] for r in got), f"{tag}: default rows unchanged")


def test_run_s1_with_fake_robot():
    steps = checkup.PROFILES["s1"][0]
    for pause in (True, False):
        tag = "fake robot s1" + ("" if pause else " --no-pause")
        cmds, got, prompts, out = fake_run(pause, "s1")
        want = []
        for name, _, cmd, _ in steps:
            if pause and name not in ("stand1", "stand2", "stand3", "walk1"):
                want.append(checkup.ZERO)
            if name.startswith("stand"):
                want.append(checkup.S1_NUDGE)      # the nudge that selects the walk slot, then the zero command
            want.append(cmd)
        want.append(checkup.ZERO)
        check(cmds == want, f"{tag}: {len(cmds)} commands sent in order, a nudge before each stand's zero command")
        segs = [r["segment"] for r in got]
        want_segs = []
        for name, _, _, _ in steps:
            want_segs += [name, name + "_release"] if name.startswith("walk") else [name]
        check(segs == want_segs, f"{tag}: rows {segs}")
        check(all(r.get("profile") == "s1" for r in got), f"{tag}: every row carries profile s1")
        by = {r["segment"]: r for r in got}
        check(all(14.9 <= by[f"stand{n}"]["seconds"] <= 15.05 and 19.9 <= by[f"walk{n}"]["seconds"] <= 20.0
                  for n in (1, 2, 3)), f"{tag}: stands 15 s, walks 20 s")
        rel = [by[f"walk{n}_release"] for n in (1, 2, 3)]
        check(all(r["complete"] and r["seconds"] >= 2.9 and r["stop"] == [] and r["command"] == checkup.ZERO for r in rel),
              f"{tag}: release windows logged at zero command {[r['seconds'] for r in rel]}")
        check(len(prompts) - 1 == (8 if pause else 0) and all("共 9 项" in p for p in prompts[1:]),
              f"{tag}: put-back prompts {len(prompts) - 1}")
        check("已过 5 秒" in out and "【站立 15 秒，零指令（第 1 次）】" in out and "释放窗口" in out
              and "S1 机器人通过线：达到" in out and "站立 15 秒无倾倒停止（新模型 walk 槽）：3/3" in out
              and out.count("模型槽：walk（新模型）") == 3, f"{tag}: live lines and S1 tally")
        check(all(by[f"stand{n}"]["policy_slot"] == "walk" and "slot_fail" not in by[f"stand{n}"]
                  and by[f"stand{n}"]["nudge"]["command"] == checkup.S1_NUDGE and by[f"stand{n}"]["nudge"]["sent_s"] >= 0.2
                  for n in (1, 2, 3)) and all("policy_slot" not in r for r in got if not r["segment"].startswith("stand")),
              f"{tag}: stand rows record policy_slot walk and the nudge; other rows carry no slot field")


def test_s1_fall_and_resume():
    steps = checkup.PROFILES["s1"][0]
    cmds, got, prompts, out = fake_run(False, "s1", fall=lambda c: c.get("vtheta") == 0.5)
    segs = [r["segment"] for r in got]
    check(segs[-1] == "left1" and got[-1]["stop"] == ["stand"] and "right2" not in segs,
          f"fake fall on left1 stops the run: {segs[-3:]}")
    check("./checkup.sh walk61 --profile s1 --from right2 --no-pause --bank \"test\"" in out,
          "on a stop the run prints the command continuing from the next item")
    import time as _t
    day = _t.strftime("%Y-%m-%d")
    earlier = [dict(r, time=day + "T10:00:00") for r in got] + [dict(got[0], policy="other", time=day + "T10:00:00")]
    for pause in (False, True):
        cmds, got2, prompts, out = fake_run(pause, "s1", start="right2", earlier=earlier)
        check(cmds[0] == steps[8][2] and [r["segment"] for r in got2] == [s[0] for s in steps[8:]],
              f"--from right2{'' if not pause else ' (pauses)'}: runs right2..left3 only")
        check(len(prompts) - 1 == (3 if pause else 0), f"--from: no put-back before the first resumed item ({len(prompts) - 1})")
        check(f"之前的 {len(earlier) - 1} 行 s1 记录" in out and "原地转身：做了 6/6 次，倾倒停止 1 次" in out
              and "站立 15 秒无倾倒停止（新模型 walk 槽）：3/3" in out and "S1 机器人通过线：达到" in out,
              "resumed summary counts this run plus today's earlier rows of the same policy")
    cmds, got3, prompts, out = fake_run(False, "s1", start="left3")
    check("计数只含本次的项目" in out, "resume with no earlier rows says the count covers this run only")


def test_s1_counts():
    def r(seg, s, stop=(), at=None, **kw):
        return dict(segment=seg, seconds=s, stop=list(stop), stop_at_s=at, forward_cm=None, degrees=0.0, **kw)
    res = [r("stand1", 15.0, policy_slot="walk"), r("stand2", 15.0, policy_slot="walk"), r("stand3", 15.0, policy_slot="walk"),
           r("walk1", 20.0), r("walk1_release", 3.0),
           r("walk2", 20.0, ["stand"]), r("walk2_release", 1.5, ["stand"], 1.5),
           r("walk3", 12.0, ["stand"]), r("walk3_release", 3.0, ["stand"], 0.02)]
    c = checkup.s1_counts(res)
    check(c["stands"] == 3 and c["walks"] == 1 and c["release_stops"] == ["walk2_release", "walk3_release"]
          and "walk2：松开后摔（松开后 1.5 秒）" in c["walk_fails"],
          f"s1 counts: a stop in the release window fails the walk, as does a stop ending it early {c}")
    with contextlib.redirect_stdout(io.StringIO()) as out:
        checkup.s1_summary(res)
    check("直走没过：walk2：松开后摔（松开后 1.5 秒）" in out.getvalue(), "s1 summary names the walk that fell after release")
    old = [dict(x, policy_slot="stand") if x["segment"] == "stand2" else x for x in res]
    old = [{k: v for k, v in x.items() if k != "policy_slot"} if x["segment"] == "stand3" else x for x in old]
    c = checkup.s1_counts(old)
    check(c["stands"] == 1 and len(c["slot_fails"]) == 2 and "stand2：跑的是 stand 槽" in c["slot_fails"][0]
          and "stand3：跑的是 未知 槽" in c["slot_fails"][1], f"s1 counts: a stand on the stand slot or with no slot does not count {c}")


def test_s1_nudge():
    n = checkup.S1_NUDGE
    # walk_brain.py: |vtheta| > 1e-3 enters the turn branch; first tick turn = vtheta * (1 + HEADING_KP * 0.02)
    check(n["mode"] == "walk" and n["vx"] == 0 and n["vy"] == 0 and 1e-3 < n["vtheta"] < 0.01
          and n["vtheta"] * (1 + 3.0 * 0.02) > 1e-3 and n["yaw_gain"] == 1.0 and n["spin_vx"] == 0.0
          and checkup.S1_NUDGE_S >= 0.2, f"nudge {n} held {checkup.S1_NUDGE_S} s: above the stepped threshold, tiny")
    s1 = checkup.PROFILES["s1"][0]
    check(all(checkup.item_sends(nm, c, None) == [(c, None)] for nm, _, c, _ in checkup.STEPS)
          and all(checkup.item_sends(nm, c, "s1") == [(c, None)] for nm, _, c, _ in s1 if not nm.startswith("stand"))
          and all(checkup.item_sends(nm, c, "s1") == [(n, checkup.S1_NUDGE_S), (c, None)] for nm, _, c, _ in s1
                  if nm.startswith("stand")), "nudge only before s1 stands; default items and other s1 items send one command")
    for pause in (True, False):
        cmds, _, _, _ = fake_run(pause)
        check(all(c.get("vtheta") != n["vtheta"] and "yaw_gain" not in c for c in cmds),
              f"default routine{'' if pause else ' --no-pause'}: no nudge sent")
    # the 15 s count starts at the zero command after the nudge
    cmds, got, _, _ = fake_run(False, "s1")
    sent, by = list(SENT), {r["segment"]: r for r in got}
    nud = [k for k, (_, c) in enumerate(sent) if c == n]
    ok = len(nud) == 3
    for k in nud:
        tn, tz, tnext = sent[k][0], sent[k + 1][0], sent[k + 2][0]
        ok = ok and sent[k + 1][1] == checkup.ZERO and abs(tz - tn - checkup.S1_NUDGE_S) < 1e-6 and tnext - tz >= 15.0 + 1.5
    check(ok and all(14.9 <= by[f"stand{i}"]["seconds"] <= 15.05 for i in (1, 2, 3)),
          "s1 stand: zero command 0.2 s after the nudge, then 15 s of zero command measured from it")
    rows, t = [], 100.0
    for k in range(int((0.2 + 16.5) / 0.02) + 1):
        tt = t + k * 0.02
        c = dict(n) if tt < t + 0.2 else dict(checkup.ZERO)
        rows.append(({"q": [0.0] * 14, "t": tt, "mode": "walk", "torque": True, "cmd": c, "policy": "walk"}, ""))
    i, j = checkup.pick(rows, "stand1", t + 0.2, 15.0)
    check(rows[i][0]["t"] >= t + 0.2 - 0.05 and all(rows[x][0]["cmd"]["vtheta"] == 0 for x in range(i, j + 1))
          and 14.9 <= rows[j][0]["t"] - rows[i][0]["t"] <= 15.0, "pick: the stand window has no nudge rows and is 15 s")


def test_s1_slot_fail():
    cmds, got, _, out = fake_run(False, "s1", lose_nudge=True)
    by = {r["segment"]: r for r in got}
    check(all(by[f"stand{n}"]["policy_slot"] == "stand" and "不是新模型的 walk 槽" in by[f"stand{n}"]["slot_fail"]
              for n in (1, 2, 3)) and out.count("不合格：") == 3,
          "brain missed the nudge: each stand row records the stand slot and fails with the Chinese message")
    check("站立 15 秒无倾倒停止（新模型 walk 槽）：0/3" in out and "站立不算数：stand1" in out
          and "S1 机器人通过线：没达到" in out, "S1 tally: stands on the stand slot do not count")


def test_from():
    steps = checkup.PROFILES["s1"][0]
    check(checkup.start_steps("s1", "left2") == steps[9:] and checkup.start_steps("s1", "stand1") == steps,
          "--from left2 starts the s1 list at left2")
    for args, want in ((["run", "walk61", "--from", "left2"], "--from 只能和 --profile 一起用"),
                       (["run", "walk61", "--profile", "s1", "--from", "left9"], "不是 s1 流程里的项目")):
        saved, sys.argv = sys.argv, ["checkup.py"] + args
        try:
            checkup.main()
            msg = ""
        except SystemExit as e:
            msg = str(e)
        finally:
            sys.argv = saved
        check(want in msg, f"{' '.join(args)} refused: {msg[:60]}")
    check("./checkup.sh p --profile s1 --from right2 --no-pause" in checkup.continue_hint("p", "s1", "left1", False)
          and "最后一项" in checkup.continue_hint("p", "s1", "left3"), "continue command names the next item")


if __name__ == "__main__":
    test_steps()
    test_profile_s1()
    test_summary()
    test_s1_counts()
    test_s1_nudge()
    test_s1_slot_fail()
    test_run_with_fake_robot()
    test_run_s1_with_fake_robot()
    test_from()
    test_s1_fall_and_resume()
    test_synthetic()
    test_pick()
    test_replay()
    print(f"\n{'ALL PASS' if not fails else str(len(fails)) + ' FAILED'}")
    sys.exit(1 if fails else 0)
