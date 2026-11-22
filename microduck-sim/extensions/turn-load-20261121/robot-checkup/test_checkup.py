"""Offline tests of checkup.py (nothing touches the A7Z).

    python3 test_checkup.py

1. Replay: every segment of at least 3 s in the 2026-11-20 brain logs kept on this Mac (~/Backups/a7z-duck-logs-local)
   reproduces its row in ../yardstick/fwd-robot/segmetrics.jsonl: same start, length and step count, heading within
   0.1 deg, forward and left travel within 0.05 cm. The 2026-11-21 raw logs are not on this Mac (they are on the A7Z
   and the Mac mini's ~/duck-walks/raw), so the 11-20 battery-day segments stand in: a right turn of 4.6 s, three
   vx 0.25 walks and two zero-command stretches.
2. The live step picker finds the same segment in a tail-sized slice as the full replay does, and cuts the stand to 5 s.
3. Arithmetic on a synthetic log: a 0.5 rad/s turn for 6 s gives +171.9 deg, the tilt and the jump count are exact.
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


def test_run_with_fake_robot():
    """The whole `run` loop against a fake A7Z: a virtual clock, and a fake brain that writes 50 Hz rows for the commands
    put() sends (for_s expiry as walk_wired.py does it, turning at vtheta rad/s). Checks the commands sent, one result per
    step, and the degrees of each turn."""
    import builtins
    import tempfile
    clock = [5000.0]
    sent, rows = [], []
    log = "/home/radxa/duck-logs/duck_wired_log_fake.jsonl"

    def advance(dt):
        end = clock[0] + dt
        t = rows[-1]["t"] if rows else clock[0]
        while t + 0.02 <= end:
            t += 0.02
            c = dict(sent[-1][1]) if sent else {"mode": "monitor"}
            if c.get("for_s") is not None and t - sent[-1][0] > c["for_s"]:
                c = {"mode": "walk", "vx": 0.0, "vy": 0.0, "vtheta": 0.0}
            rows.append({"q": [0.0] * 14, "t": t, "mode": c.get("mode"), "torque": True, "cmd": c, "gb": [0.0, 0.0, -1.0],
                         "gyro_body": [0.0, 0.0, float(c.get("vtheta") or 0)], "action": [0.0] * 14, "turn": 0.0})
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
    checkup.ssh, checkup.time.time, checkup.time.sleep = fake_ssh, lambda: clock[0], advance
    builtins.input, checkup.RESULTS = (lambda *_: ""), res
    checkup.odometry = lambda *a: dict(odo="skipped in the fake-robot test")
    saved_frame, checkup.frame = checkup.frame, (lambda *a: None)   # frame() calls ssh itself: never reach the A7Z
    try:
        with contextlib.redirect_stdout(io.StringIO()) as out:
            checkup.run("walk61", "test")
    finally:
        checkup.ssh, checkup.time.time, checkup.time.sleep, builtins.input, checkup.RESULTS, checkup.odometry = saved
        checkup.frame = saved_frame
    cmds = [c for _, c in sent]
    want = [s[2] for s in checkup.STEPS] + [checkup.ZERO]
    check(cmds == want, f"fake robot: commands sent {json.dumps(cmds)}")
    got = [json.loads(l) for l in open(res)]
    deg = {r["segment"]: r["degrees"] for r in got}
    check([r["segment"] for r in got] == [s[0] for s in checkup.STEPS], f"fake robot: one result per step {list(deg)}")
    check(abs(deg["right1"] + 171.9) < 1.5 and abs(deg["left"] - 171.9) < 1.5 and abs(deg["stand"]) < 0.1,
          f"fake robot: degrees {deg}")
    check("体检结果" in out.getvalue() and "扭矩保持" in out.getvalue(), "fake robot: summary block printed, torque left on")


if __name__ == "__main__":
    test_run_with_fake_robot()
    test_synthetic()
    test_pick()
    test_replay()
    print(f"\n{'ALL PASS' if not fails else str(len(fails)) + ' FAILED'}")
    sys.exit(1 if fails else 0)
