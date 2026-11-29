#!/usr/bin/env python3
"""pickrun: one near-ball bite trial on the MicroDuck, run by Shawn from the Mac terminal.

    python3 ~/code/robotics/microduck-sim/guide/firmware/mac/pickrun.py            # one trial
    python3 .../pickrun.py --note "球放在网格 6,左3"                                 # with a note
    python3 .../pickrun.py --list                                                  # all trials so far
    python3 .../pickrun.py --dry-run                                               # read-only: state and plan, moves nothing

What one run does:
  1. Puts the brain into walk mode at zero command (the S3 walking policy of the set in force) if it is not, waits for
     it to stand still, and refuses when the robot is not standing or another writer (the phone remote page) keeps
     overwriting the command file.
  2. Runs pick_map.py --tries 1 on the A7Z: the robot finds the ball, measures where it starts (cm from the toe line,
     left/right), bites once and reads the jaw.
  3. Copies back the result, pick_map's per-tick record (commands, head, trunk tilt, gyro) and a slice of the brain log
     covering the trial (every joint at 50 Hz: the movement path) into
     ~/code/robotics/microduck-sim/extensions/battery-walk-20261122/near-ball-20261128/robot-20261128/pickrun/<stamp>/.
  4. Classifies it (叼住 / 咬空 / 摔倒 / 没开始 / 中途停), appends one line to pickrun/results.jsonl and prints all trials.
Nothing is parsed on the A7Z (AGENTS.md: no brain-log parsing there); slices are copied off with tail.
The last stdout line is always "PICKRUN_RESULT {json}" (the summary plus "record" and "results" paths), read by the phone
remote's bridge (microduck-simulator/app/a7z-bridge.mjs, POST /api/a7z/pick), which runs this on the Mac mini.
--dry-run reads the brain state, the command file and its lease over ssh, prints the pick_map command it would run and
exits: it writes no command, starts nothing on the A7Z and appends no result.
"""
import argparse
import json
import math
import pathlib
import shlex
import subprocess
import sys
import time

HERE = pathlib.Path(__file__).resolve().parent
OUT = HERE.parents[2] / "extensions/battery-walk-20261122/near-ball-20261128/robot-20261128/pickrun"
RT = "~/rt/microduck-sim/guide/firmware/mac"
PY = "~/.venvs/duck-policy/bin/python"
CMD = "/tmp/duck_cmd.json"
WALK_ZERO = {"mode": "walk", "vx": 0.0, "vy": 0.0, "vtheta": 0.0,
             "head": {"head_pitch": 0.3497, "head_yaw": 0.0, "neck_pitch": 0.3497}}
SETTLE_S = 4.0          # s standing in walk mode before the trial (pick_map wants 2 s of zero commands)
FALL_TILT_DEG = 30.0    # trunk tilt after the bite that counts as a fall
TOE_GUESS_X = 0.03      # m: toe line in the foot frame when the trial left no record (2026-11-28 stance 0.02 to 0.033)
SLICE_ROWS_PER_S = 55   # brain log rows per second (50 Hz plus event lines)


def ssh(cmd, check=True, capture=True, timeout=60):
    r = subprocess.run(["ssh", "-o", "ConnectTimeout=5", "-o", "LogLevel=ERROR", "a7z", cmd],
                       capture_output=capture, text=True, timeout=timeout)
    if check and r.returncode != 0:
        raise SystemExit(f"ssh a7z 失败：{cmd}\n{(r.stderr or '').strip()}")
    return r.stdout if capture else ""


def brain_log():
    out = ssh("pgrep -af walk_wired.py || true")
    for line in out.splitlines():
        a = line.split()
        if "--log" in a:
            return a[a.index("--log") + 1]
    raise SystemExit("A7Z 上没有在跑 walk_wired.py（大脑没启动）")


def last_rows(log, n):
    rows = []
    for line in ssh(f"tail -n {int(n)} {shlex.quote(log)}").splitlines():
        try:
            r = json.loads(line)
        except ValueError:
            continue
        if "t" in r and "mode" in r:
            rows.append(r)
    return rows


def tilt_deg(gb):
    return math.degrees(math.acos(max(-1.0, min(1.0, -gb[2]))))


def why_en(why):
    """English for ready()'s reasons, shown on the (English) phone remote; None when the reason is not one of them."""
    import re
    for pat, en in ((r"^读不到大脑状态", "cannot read the brain state"),
                    (r"^舵机没上力", "servo torque is off"),
                    (r"^鸭子没站着（倾斜 (\d+)°）", r"the duck is not standing (tilt \1 deg); set it upright"),
                    (r"^大脑没进走路模式（现在 (.*)）", r"the brain did not enter walk mode (now \1)"),
                    (r"^命令文件又被改成 .*写入者：(.*?)。", r"another writer changed the command file (\1); close the other remote page"),
                    (r"^走路模式下倾斜 (\d+)°", r"tilted \1 deg in walk mode; not standing steady")):
        m = re.match(pat, why or "")
        if m:
            return m.expand(en)
    return None


def ready(log):
    """Walk mode at zero command, standing, the command file still ours. Returns None or the reason it is not."""
    rows = last_rows(log, 20)
    if not rows:
        return "读不到大脑状态"
    r = rows[-1]
    if r.get("torque") is False:
        return "舵机没上力"
    t = tilt_deg(r["gb"])
    if t > 20:
        return f"鸭子没站着（倾斜 {t:.0f}°），先扶正"
    if r["mode"] != "walk":
        ssh(f"printf '%s' {shlex.quote(json.dumps(WALK_ZERO))} > {CMD}.tmp && mv {CMD}.tmp {CMD}")
        print("切到走路模式零速度，等它站稳 ...")
    time.sleep(SETTLE_S)
    cmd = ssh(f"cat {CMD}; echo; cat {CMD}.driver 2>/dev/null || true").splitlines()
    rows = last_rows(log, 20)
    if not rows or rows[-1]["mode"] != "walk":
        return f"大脑没进走路模式（现在 {rows[-1]['mode'] if rows else '?'}）"
    try:
        c = json.loads(cmd[0])
    except (ValueError, IndexError):
        c = {}
    if c.get("mode") != "walk":
        who = cmd[1] if len(cmd) > 1 and cmd[1].strip() else "未知"
        return f"命令文件又被改成 {c}，写入者：{who}。手机遥控页面开着的话先关掉"
    t = tilt_deg(rows[-1]["gb"])
    if t > 15:
        return f"走路模式下倾斜 {t:.0f}°，没站稳"
    return None


def classify(res, ticks, brain):
    """叼住 / 咬空 / 摔倒 / 没开始 / 中途停, plus the numbers behind it."""
    out = {}
    recs = res.get("records") or []
    rec = recs[0] if recs else {}
    for k in ("ahead_cm", "left_cm", "x", "y", "toe_x", "jaw_deg", "held", "skipped"):
        if k in rec:
            out[k] = round(rec[k], 4) if isinstance(rec[k], float) else rec[k]
    seep = [r for r in ticks if (r.get("sent") or {}).get("mode") == "seepick"]
    if seep:
        o = seep[0]["sent"]["object"]
        out["sent"] = {"x": o.get("x"), "y": o.get("y")}
        out.setdefault("x", o.get("x"))
    t_pick = seep[0]["t"] if seep else None
    after = [r for r in brain if t_pick and r["t"] >= t_pick]
    if after:
        # the bite itself bows the trunk 40 to 50 deg (every pick of 2026-11-28): a fall is judged after the hand-back
        out["max_tilt_in_bite_deg"] = round(max(tilt_deg(r["gb"]) for r in after), 1)
        hb = next((r for r in after if r["mode"] == "walk" and r["t"] > t_pick + 0.5), None)
        if hb:
            out["handback_pitch_deg"] = round(math.degrees(math.asin(max(-1, min(1, hb["gb"][0])))), 1)
            post = [r for r in after if r["t"] >= hb["t"]]
            out["max_tilt_after_handback_deg"] = round(max(tilt_deg(r["gb"]) for r in post), 1)
            out["brain_left_walk"] = any(r["mode"] == "stand" for r in post)
    find = [r for r in ticks if r.get("gyro") and (r.get("where") or [None] * 3)[2] == "find"]
    if find:
        out["find_gyro_max"] = round(max(math.sqrt(sum(v * v for v in r["gyro"])) for r in find), 2)
    ab, ref = res.get("aborted"), res.get("refused")
    if ref:
        out["result"], out["why"] = "没开始", ref
    elif (out.get("max_tilt_after_handback_deg", 0) >= FALL_TILT_DEG or out.get("brain_left_walk")
          or (ab and ("倾斜" in ab or "stand" in ab) and t_pick)):
        out["result"], out["why"] = "摔倒", ab or ""
    elif ab:
        out["result"], out["why"] = "中途停", ab
    elif rec.get("skipped"):
        out["result"], out["why"] = "跳过", rec["skipped"]
    elif rec.get("held"):
        out["result"] = "叼住"
    elif recs:
        out["result"] = "咬空"
    else:
        out["result"], out["why"] = "没看到球", ""
    return out


def where_from_sent(e):
    """A trial that ended before its record (a fall): the place the pick was given, toe line taken as TOE_GUESS_X."""
    o = e.get("sent") or {}
    if o.get("x") is None:
        return "位置未知"
    side = "" if o.get("y") in (None, 0, 0.0) else f"、给的 y {o['y']:+.3f}"
    return f"约脚尖前 {(o['x'] - TOE_GUESS_X) * 100:.1f} cm（足坐标 x {o['x']:.3f}{side}）"


def line(e):
    where = (f"脚尖前 {e['ahead_cm']:.1f} cm、{'偏左' if e['left_cm'] >= 0 else '偏右'} {abs(e['left_cm']):.1f} cm"
             if "ahead_cm" in e else where_from_sent(e))
    extra = []
    if e.get("jaw_deg") is not None:
        extra.append(f"下巴 {e['jaw_deg']:.1f}°")
    if e.get("handback_pitch_deg") is not None:
        extra.append(f"交回时前倾 {e['handback_pitch_deg']:.0f}°")
    if e.get("why"):
        extra.append(e["why"])
    if e.get("note"):
        extra.append(f"备注：{e['note']}")
    return f"{e['stamp']}  {e['result']}  {where}" + (f"（{'，'.join(extra)}）" if extra else "")


def show_all():
    f = OUT / "results.jsonl"
    rows = [json.loads(l) for l in f.read_text().splitlines() if l.strip()] if f.exists() else []
    if not rows:
        print("还没有记录")
        return
    print(f"共 {len(rows)} 次：")
    for e in rows:
        print("  " + line(e))
    counts = {}
    for e in rows:
        counts[e["result"]] = counts.get(e["result"], 0) + 1
    print("合计：" + "，".join(f"{k} {v}" for k, v in counts.items()))


def pick_cmd(remote, a):
    return (f"cd {RT} && yes '' | timeout 150 {PY} pick_map.py --tries 1 --skip-ends --out {remote}"
            + (" --far-x 0.135" if a.far else "") + (" --side" if a.side else "")
            + (" --handback-early" if a.handback_early else ""))


def result_line(e, **extra):
    print("PICKRUN_RESULT " + json.dumps({**e, **extra}, ensure_ascii=False), flush=True)


def dry_run(a):
    """Read-only: what a run would see and do. No write to the command file, nothing started, no record."""
    log = brain_log()
    rows = last_rows(log, 20)
    r = rows[-1] if rows else {}
    cmd = ssh(f"cat {CMD} 2>/dev/null; echo; cat {CMD}.driver 2>/dev/null || true").splitlines()
    state = {"brain_log": log, "mode": r.get("mode"), "torque": r.get("torque"),
             "tilt_deg": round(tilt_deg(r["gb"]), 1) if "gb" in r else None,
             "command": cmd[0] if cmd else "", "lease": cmd[1] if len(cmd) > 1 else ""}
    plan = [] if r.get("mode") == "walk" else [f"write {json.dumps(WALK_ZERO)} to {CMD}"]
    plan += [f"wait {SETTLE_S:.0f} s, check walk mode, standing, command file unchanged",
             "ssh a7z " + pick_cmd("~/duck-logs/pickrun_<stamp>.json", a),
             f"copy record back to {OUT}/<stamp>/, append {OUT / 'results.jsonl'}"]
    print("dry run, nothing written or started")
    for k, v in state.items():
        print(f"  {k}: {v}")
    for i, step in enumerate(plan, 1):
        print(f"  plan {i}: {step}")
    result_line({"result": "dry-run"}, state=state, plan=plan, results=str(OUT / "results.jsonl"))
    return 0


def main(argv=None):
    p = argparse.ArgumentParser(description="one near-ball bite trial")
    p.add_argument("--note", default="", help="free text saved with the trial (e.g. where you put the ball)")
    p.add_argument("--list", action="store_true", help="print every trial so far and exit")
    p.add_argument("--side", action="store_true", help="also bite balls outside the beak sideways; they fell 3 of 5")
    p.add_argument("--far", action="store_true", help="also bite far balls (up to foot-frame x 0.135); they fell 2 of 5")
    p.add_argument("--handback-early", action="store_true",
                   help="pick_map --handback-early: an empty bite hands back once the trunk is quiet after the rise")
    p.add_argument("--dry-run", action="store_true",
                   help="read-only: print the brain state and the plan, write no command, record nothing")
    a = p.parse_args(argv)
    if a.dry_run:
        return dry_run(a)
    if a.list:
        show_all()
        return 0
    log = brain_log()
    why = ready(log)
    stamp = time.strftime("%m%d-%H%M%S")
    d = OUT / stamp
    d.mkdir(parents=True, exist_ok=True)
    if why:
        e = dict(stamp=stamp, result="没开始", why=why, why_en=why_en(why), note=a.note)
        print("没开始：" + why)
    else:
        remote = f"~/duck-logs/pickrun_{stamp}.json"
        t0 = time.time()
        print("开始：找球、量位置、叼一次 ...")
        # -t only from a terminal: under the remote's bridge (launchd, no tty) ssh would warn and allocate none anyway
        subprocess.run(["ssh", "-o", "LogLevel=ERROR", *(["-t"] if sys.stdin.isatty() else []), "a7z",
                        pick_cmd(remote, a)], timeout=200)
        dur = time.time() - t0
        for suf in ("", "l"):
            subprocess.run(["scp", "-q", "-o", "LogLevel=ERROR", f"a7z:{remote}{suf}", str(d / f"pick_map.json{suf}")])
        raw = ssh(f"tail -n {int((dur + 8) * SLICE_ROWS_PER_S)} {shlex.quote(log)}")
        (d / "brain_slice.jsonl").write_text(raw)
        try:
            res = json.loads((d / "pick_map.json").read_text())
        except (OSError, ValueError):
            res = {"aborted": "pick_map 没有写出结果"}
        if res.get("frames_dir"):   # seepick.FrameLog's pictures of this try (sightings, bite, result) beside the record
            subprocess.run(["scp", "-q", "-r", "-o", "LogLevel=ERROR", f"a7z:{res['frames_dir']}",
                            str(d / "frames")])
        ticks = []
        if (d / "pick_map.jsonl").exists():
            ticks = [json.loads(l) for l in (d / "pick_map.jsonl").read_text().splitlines() if l.strip()]
        t_start = ticks[0]["t"] if ticks else 0
        brain = []
        for l in raw.splitlines():
            try:
                r = json.loads(l)
            except ValueError:
                continue
            if "t" in r and "mode" in r and r["t"] >= t_start - 1:
                brain.append(r)
        e = dict(stamp=stamp, note=a.note, **classify(res, ticks, brain))
    (d / "summary.json").write_text(json.dumps(e, ensure_ascii=False, indent=1))
    with (OUT / "results.jsonl").open("a") as f:
        f.write(json.dumps(e, ensure_ascii=False) + "\n")
    print("\n这次：" + line(e))
    print(f"记录：{d}\n")
    show_all()
    result_line(e, record=str(d), results=str(OUT / "results.jsonl"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
