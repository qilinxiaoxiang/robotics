#!/usr/bin/env python3
"""Slow tip sweep (owner's test, 2026-11-23): in the open-loop stand, move one joint pair a little at a time until the
robot tips, freeze, record, and return to the stand pose. Runs on the Mac; the A7Z side is only a shell loop that
renames lines into /tmp/duck_cmd.json and `tail -F` of the brain log (no Python, no parsing there).

Mechanism (A7Z copy a7z-copy/walk_brain.py l.851-855): in mode "stand" a command may carry absolute joint goals in model
rad for any STAND joint, {"mode": "stand", "left_ankle": 0.40, ...}; the brain ramps its goals to them over 1.5 s
(smoothstep, KP 400) and holds. No tilt stop runs in stand mode (walk_wired.py l.1234: only policy modes); torque is
never written here.

  python3 tip_sweep.py --sweep ankle --dir back --dry-run       print the command sequence, no ssh
  python3 tip_sweep.py --sweep ankle --dir back                 run it (owner guarding the robot)
  python3 tip_sweep.py --solve                                  centre of mass from results.jsonl (point 3)

d > 0 always leans the moving part forward. Signs and predictions: predict_tip.json (predict_tip.py).
"""
import argparse
import json
import math
import os
import re
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE / "a7z-copy"))
from stand_pose import STAND_POSE  # noqa: E402  (A7Z copy; sha bba72863, equal to the repository file)

A7Z = "a7z"
CMD = "/tmp/duck_cmd.json"
RESULTS = HERE / "results.jsonl"
PRED = json.loads((HERE / "predict_tip.json").read_text())
# joint -> sign that leans the moving part forward for d > 0 (predict_tip.json sign_left_or_single; right mirrored)
SWEEPS = {
    "ankle": {"left_ankle": -1, "right_ankle": +1},
    "knee": {"left_knee": +1, "right_knee": -1},
    "hip_pitch": {"left_hip_pitch": -1, "right_hip_pitch": +1},
    "neck_pitch": {"neck_pitch": -1},
}
LEAN_PER_DEG = {"ankle": 1.0, "knee": 1.0, "hip_pitch": 1.0, "neck_pitch": 0.0}  # trunk lean per deg of joint motion
# Hard limit |d| per sweep: model tip at the 3 mm sole edge plus 5 deg (the robot stands about 3.6 deg further forward
# than the model's flat-sole stand, so forward tips come earlier and backward ones later than predicted).
LIMIT = {("ankle", "back"): 16.0, ("ankle", "fwd"): 26.5, ("knee", "back"): 18.0, ("knee", "fwd"): 39.0,
         ("hip_pitch", "back"): 22.0, ("hip_pitch", "fwd"): 57.0, ("neck_pitch", "back"): 28.5}
DEPART_DEG = 15.0    # owner 2026-11-23: his hands catch it; a lean 15 deg beyond what the swept joints explain counts
                     # as fallen (was 1.5; a rounded sole rocks gently before it tips). Every step's pitch is recorded.
RATE_DEG_S = 400.0    # |d pitch / dt| over 0.1 s; tipping about a sole edge grows with tau = sqrt(0.135 m / g) = 0.12 s,
                     # so 1.5 deg of departure already means about 12 deg/s; a 0.25 deg step peaks at 0.25 deg/s
TICK_DEG = 360.0 / 4096
OTHER_WRITERS = r"namecall|approach\.py|pickup|seepick|ball_loop|stance_switch|checkup|robot-live|duck-command|tip_sweep|burst"
QUIET = ("post-quantum", "store now", "openssh.com", "upgraded")
# Log order of q / pos_tick = servo IDs 1..14 (walk_brain NAMES = ID_TO_NAME over IDS, pi/microduck_rt/constants.py);
# goal_tick is a dict keyed by the ID as a string.
NAMES = ["right_ankle", "right_knee", "right_hip_pitch", "right_hip_roll", "right_hip_yaw", "left_ankle", "left_knee",
         "left_hip_pitch", "left_hip_roll", "left_hip_yaw", "head_pitch", "neck_pitch", "head_yaw", "head_roll"]


POSE = {}  # extra fixed joints for this run: name -> offset from the stand goal in deg (--pose)


def base_cmd():
    c = {"mode": "stand"}
    for j, off in POSE.items():
        if j in ("ankle", "knee", "hip_pitch"):   # a leg pair, offset in lean deg (+ forward), same signs as a sweep
            for jj, sg in SWEEPS[j].items():
                c[jj] = round(STAND_POSE[jj] + sg * math.radians(off), 5)
        else:
            c[j] = round(STAND_POSE[j] + math.radians(off), 5)
    return c


def command(sweep, d):
    c = base_cmd()
    for j, s in SWEEPS[sweep].items():
        c[j] = round(STAND_POSE[j] + s * math.radians(d + POSE.get(sweep, 0.0)), 5)
    return c


def ssh(cmd, timeout=20):
    p = subprocess.run(["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8", A7Z, cmd], capture_output=True,
                       text=True, timeout=timeout)
    if p.returncode:
        err = "\n".join(l for l in p.stderr.splitlines() if not any(q in l for q in QUIET))
        sys.exit(f"ssh a7z failed ({p.returncode}): {err}")
    return p.stdout


def pitch_of(row):
    g = row["gb"]
    return math.degrees(math.atan2(g[0], -g[2]))  # forward lean (nose down) positive, as gravity x > 0


def joint_deg(row, j):
    return math.degrees(row["q"][NAMES.index(j)])


def preflight(sweep):
    ps = ssh("ps -eo args | grep -v grep | grep -E 'walk_wired|python' || true")
    brain = [l for l in ps.splitlines() if "walk_wired.py" in l]
    if len(brain) != 1:
        sys.exit(f"refused: expected one walk_wired.py, found {len(brain)}")
    if "--arbiter-socket" in brain[0]:
        sys.exit("refused: the brain runs a command arbiter; this script writes the legacy file only")
    m = re.search(r"--log (\S+)", brain[0])
    if not m:
        sys.exit("refused: brain has no --log")
    others = [l for l in ps.splitlines() if re.search(OTHER_WRITERS, l)]
    if others:
        sys.exit("refused: another process may drive the robot:\n  " + "\n  ".join(others))
    log = m.group(1)
    now = float(ssh("date +%s.%N"))
    # the phone app's writer (a7z-bridge, base64 Python) keeps a driver lease next to the control file; a page that
    # drives renews it with every command
    lease = ssh(f"stat -c %Y {CMD}.driver 2>/dev/null || echo 0").strip()
    if now - float(lease or 0) < 3.0:
        sys.exit("refused: the phone app wrote a command in the last 3 s; leave the app on the stand and retry")
    cmd = json.loads(ssh(f"cat {CMD}"))
    if cmd != base_cmd() and cmd == {"mode": "stand"} and POSE:
        ssh("printf '%s' '" + json.dumps(base_cmd()) + f"' > {CMD}.tip && mv {CMD}.tip {CMD}")
        sys.exit("refused: head pose just written, wait for it to settle")
    if cmd != base_cmd():
        sys.exit(f"refused: control file is {cmd}, not {base_cmd()}")
    rows = []
    for l in ssh(f"tail -n 150 {log}").splitlines():
        try:
            rows.append(json.loads(l))
        except ValueError:
            pass  # a line still being written
    rows = [r for r in rows if r.get("t", 0) > now - 2.5]
    if len(rows) < 60:
        sys.exit(f"refused: only {len(rows)} log rows in the last 2.5 s (brain stalled or log path wrong)")
    bad = [r for r in rows if r.get("mode") != "stand" or r.get("cmd") != base_cmd() or not r.get("torque")]
    if bad:
        sys.exit(f"refused: last 2 s not all open-loop stand with torque on and a plain stand command ({len(bad)} rows)")
    goals = {tuple(sorted(r["goal_tick"].items())) if isinstance(r["goal_tick"], dict) else tuple(r["goal_tick"])
             for r in rows if r.get("goal_tick") is not None}
    if len(goals) > 1:
        sys.exit("refused: goals still changing (stand ramp running); wait 2 s and retry")
    p = [pitch_of(r) for r in rows]
    if max(p) - min(p) > 1.0 or abs(p[-1]) > 10:
        sys.exit(f"refused: not standing still (pitch {min(p):+.1f}..{max(p):+.1f} deg)")
    return log, rows[-1]


class Reader(threading.Thread):
    def __init__(self, log):
        super().__init__(daemon=True)
        self.p = subprocess.Popen(["ssh", "-o", "BatchMode=yes", A7Z, f"tail -n 0 -F {log}"], stdout=subprocess.PIPE,
                                  stderr=subprocess.DEVNULL, text=True, bufsize=1)
        self.rows, self.lock = [], threading.Lock()

    def run(self):
        for line in self.p.stdout:
            try:
                r = json.loads(line)
            except ValueError:
                continue
            with self.lock:
                self.rows.append(r)
                del self.rows[:-50]

    def last(self, n=1):
        with self.lock:
            return list(self.rows[-n:])


class Writer:
    """One ssh shell loop on the A7Z: every line on stdin becomes the control file by an atomic rename."""

    def __init__(self):
        loop = (f"while IFS= read -r l; do printf '%s\\n' \"$l\" > {CMD}.tip && mv {CMD}.tip {CMD}; done")
        self.p = subprocess.Popen(["ssh", "-o", "BatchMode=yes", A7Z, loop], stdin=subprocess.PIPE, text=True,
                                  stderr=subprocess.DEVNULL)

    def put(self, c):
        self.p.stdin.write(json.dumps(c) + "\n")
        self.p.stdin.flush()


def run(a):
    seq, d = [], 0.0
    lim = LIMIT[(a.sweep, a.dir)] if a.limit is None else min(a.limit, LIMIT[(a.sweep, a.dir)])
    sgn = 1 if a.dir == "fwd" else -1
    while abs(d) + a.step <= lim + 1e-9:
        d += sgn * a.step
        seq.append(round(d, 3))
    pred = PRED[a.sweep]["tips"]
    ptxt = ", ".join(f"{k.split('_')[1]} {v['offset_deg']:+.2f}" if v.get("tip") else f"{k.split('_')[1]} none"
                     for k, v in pred.items() if k.startswith(a.dir))
    print(f"sweep {a.sweep} {a.dir}: {len(seq)} steps of {a.step} deg every {a.period} s, hard limit {lim} deg; "
          f"model tip at sole edge {ptxt}")
    if a.dry_run:
        for x in seq:
            print(f"  d {x:+6.2f}  write {json.dumps(command(a.sweep, x))}")
        print('  on tip or Ctrl-C: hold 2 s, then write {"mode": "stand"} (brain ramps back over 1.5 s)')
        return
    log, r0 = preflight(a.sweep)
    rd = Reader(log); rd.start()
    wr = Writer()
    stop = {"why": None}
    signal.signal(signal.SIGINT, lambda *_: stop.update(why="Ctrl-C"))
    t_wait = time.time() + 5
    while not rd.last() and time.time() < t_wait:
        time.sleep(0.05)
    if not rd.last():
        sys.exit("no live log rows from tail -F")
    base = rd.last(25)
    p0 = sum(pitch_of(r) for r in base) / len(base)
    q0 = {j: sum(joint_deg(r, j) for r in base) / len(base) for j in SWEEPS[a.sweep]}
    k = LEAN_PER_DEG[a.sweep]
    print(f"start pitch {p0:+.2f} deg (IMU, trimmed); Ctrl-C returns to the stand pose")
    res = {"sweep": a.sweep, "dir": a.dir, "step": a.step, "period": a.period, "t0": time.time(), "pitch0": p0,
           "q0": q0, "log": log, "pose": dict(POSE), "steps": []}
    onset = None
    written = [base_cmd()]
    for x in seq:
        if stop["why"]:
            break
        mine = command(a.sweep, x)
        wr.put(mine)
        written = written[-1:] + [mine]  # the brain may still show the previous command for a tick or two
        t_end = time.time() + a.period
        while time.time() < t_end and onset is None and not stop["why"]:
            rows = rd.last(6)
            if len(rows) < 6:
                time.sleep(0.02); continue
            r = rows[-1]
            if r.get("mode") != "stand" or r.get("cmd") not in written:
                stop["why"] = f"brain left stand mode ({r.get('mode')}, cmd {r.get('cmd')}): someone else drives"
                break
            if r.get("imu_age") is not None and r["imu_age"] > 0.2:
                time.sleep(0.02); continue  # IMU stall (FAULTS imu-bno085-stall-1p9s): no judgement on stale data
            p = pitch_of(r)
            moved = sum(SWEEPS[a.sweep][j] * (joint_deg(r, j) - q0[j]) for j in q0) / len(q0)
            expect = p0 + k * moved
            rate = (pitch_of(rows[-1]) - pitch_of(rows[0])) / max(1e-3, rows[-1]["t"] - rows[0]["t"])
            if abs(p - expect) > DEPART_DEG or abs(rate) > RATE_DEG_S:
                onset = {"d": x, "pitch": p, "expect": expect, "rate": rate, "moved": moved, "row_t": r["t"],
                         "q": {j: joint_deg(r, j) for j in q0},
                         "pitch_prev_step": res["steps"][-1]["pitch"] if res["steps"] else p0}
            time.sleep(0.02)
        r = rd.last()[-1]
        err = [r["pos_tick"][NAMES.index(j)] - r["goal_tick"][str(NAMES.index(j) + 1)] for j in SWEEPS[a.sweep]] \
            if r.get("pos_tick") and isinstance(r.get("goal_tick"), dict) else []
        p = pitch_of(r)
        moved = sum(SWEEPS[a.sweep][j] * (joint_deg(r, j) - q0[j]) for j in q0) / len(q0)
        step = {"d": x, "pitch": p, "expect": p0 + k * moved, "moved": moved,
                "pos_err_deg": [round(e * TICK_DEG, 2) for e in err]}
        res["steps"].append(step)
        print(f"d {x:+6.2f}  IMU pitch {p:+6.2f}  expected {step['expect']:+6.2f}  joint moved {moved:+6.2f}  "
              f"pos-goal {step['pos_err_deg']} deg" + ("   TIP" if onset else ""), flush=True)
        if onset:
            break
        # wrong sign or wrong joint shows at once: after 2 deg the trunk must have followed (leg sweeps)
        if k and abs(x) >= 9.0 and (p - p0) / x < 0.1:
            stop["why"] = f"lean {p - p0:+.2f} deg after d {x:+.2f}: trunk not following, wrong sign or joint"
            break
    res["onset"] = onset
    res["end"] = "tip" if onset else (stop["why"] or "hard limit reached, no tip")
    print(("TIP at d %+.2f, pitch %+.2f (expected %+.2f, rate %+.0f deg/s); holding 2 s"
           % (onset["d"], onset["pitch"], onset["expect"], onset["rate"])) if onset else f"end: {res['end']}")
    if not (stop["why"] or "").startswith("brain left"):
        time.sleep(2.0)
        wr.put(base_cmd())
        print(f'wrote {json.dumps(base_cmd())}: back to the stand pose over 1.5 s')
    with open(RESULTS, "a") as f:
        f.write(json.dumps(res) + "\n")
    print(f"appended to {RESULTS}")
    time.sleep(0.5)
    wr.p.stdin.close(); rd.p.terminate()


def tip_rows(fixed, pred=PRED):
    """One linear equation in (D, Z) per tip. D = whole-COM x minus the tipping edge at the start, Z = whole-COM height
    (sole frame, mm). The moving part turns by phi about its axis (a_x, a_z); the fixed part (model: feet, shanks,
    thighs) has moments (Fx, Fz) = M*COM_model - m*moving_COM_model. Tip: whole-COM x = edge:
      M D cos(phi) + M Z sin(phi) = (Fx + m a_x - M e)(1 - cos(phi)) + (Fz + m a_z) sin(phi)
    (exact for a rigid moving part; e = model edge enters only through (1 - cos phi), under 0.02 mm)."""
    M = pred["mass_g"]
    X0, Z0 = pred["stand"]["com_x_from_heel_mm"], pred["stand"]["com_z_mm"]
    out = []
    for sw, d, phi_deg, e in fixed:
        P = pred[sw]
        m, ax, az = P["m_moving_g"], P["axis_x_mm"], P["axis_z_mm"]
        Fx, Fz = M * X0 - m * P["moving_com_x_mm"], M * Z0 - m * P["moving_com_z_mm"]
        ph = math.radians(phi_deg)
        out.append((M * math.cos(ph), M * math.sin(ph),
                    (Fx + m * ax - M * e) * (1 - math.cos(ph)) + (Fz + m * az) * math.sin(ph), sw, d))
    return out


def lstsq2(rows):
    a11 = sum(r[0] * r[0] for r in rows); a12 = sum(r[0] * r[1] for r in rows); a22 = sum(r[1] * r[1] for r in rows)
    b1 = sum(r[0] * r[2] for r in rows); b2 = sum(r[1] * r[2] for r in rows)
    det = a11 * a22 - a12 * a12
    return (b1 * a22 - b2 * a12) / det, (a11 * b2 - a12 * b1) / det


def solve(tips=None, quiet=False):
    """Point 3: all back tips together give D_back (COM ahead of the rear tipping edge) and Z; all forward tips give
    D_fwd (COM behind the front edge, negative) and Z. One back tip alone gives D with Z taken from the model."""
    if tips is None:
        tips = []
        for l in RESULTS.read_text().splitlines():
            r = json.loads(l)
            if r.get("onset") and r["sweep"] != "neck_pitch":
                # rotation of the moving part when the tip began: IMU lean at the last settled step against the start
                tips.append((r["sweep"], r["dir"], r["onset"]["pitch_prev_step"] - r["pitch0"]))
    res = {}
    for direction in ("back", "fwd"):
        t = [x for x in tips if x[1] == direction]
        if not t:
            continue
        e = PRED["edges_mm"]["1.0"][0 if direction == "back" else 1] * 1e3
        rows = tip_rows([(sw, dd, ph, e) for sw, dd, ph in t])
        if len(rows) >= 2:
            D, Z = lstsq2(rows)
            res[direction] = (D, Z)
            if not quiet:
                print(f"{direction}: {len(rows)} tips -> COM {D:+.2f} mm from the {direction} tipping edge, height {Z:.1f} mm"
                      f" above the sole; residuals " + ", ".join(f"{r[3]} {(r[0] * D + r[1] * Z - r[2]) / PRED['mass_g']:+.2f} mm" for r in rows))
        Zm = PRED["stand"]["com_z_mm"]
        for r in rows:
            Dz = (r[2] - r[1] * Zm) / r[0]
            if not quiet:
                print(f"  {r[3]} {direction} alone, model height {Zm:.0f} mm: COM {Dz:+.2f} mm from the edge"
                      f" (model {PRED['stand']['com_x_from_heel_mm'] - e:+.2f} at the 1 mm edge)")
    if "back" in res and not quiet:
        e = {h: v[0] * 1e3 for h, v in PRED["edges_mm"].items()}
        print("  COM x from the heel = D_back + rear edge: " + ", ".join(f"{res['back'][0] + v:.1f} mm (edge {h} mm)" for h, v in e.items())
              + f"; model {PRED['stand']['com_x_from_heel_mm']:.1f}")
    return res


def selftest():
    """Feed the model's own tip leans (1 mm edge) back in: solve() must return the model's COM."""
    tips = [(sw, dd, PRED[sw]["tips"][f"{dd}_1.0mm"]["lean_change_deg"]) for sw in ("ankle", "knee", "hip_pitch")
            for dd in ("back", "fwd")]
    res = solve(tips)
    eb, ef = (v * 1e3 for v in PRED["edges_mm"]["1.0"])
    X0, Z0 = PRED["stand"]["com_x_from_heel_mm"], PRED["stand"]["com_z_mm"]
    print(f"selftest: model D_back {X0 - eb:+.2f} Z {Z0:.1f}; D_fwd {X0 - ef:+.2f}")
    # sensitivity: every lean +0.25 deg (one step late) and +1 deg (start lean off)
    for dphi in (0.25, -0.25):
        r = solve([(a, b, c + dphi) for a, b, c in tips], quiet=True)
        print(f"  all leans {dphi:+.2f} deg: back D {r['back'][0]:+.2f} Z {r['back'][1]:.1f}; fwd D {r['fwd'][0]:+.2f} Z {r['fwd'][1]:.1f}")
    for i, (a, b, c) in enumerate(tips):
        t2 = list(tips); t2[i] = (a, b, c + 0.25)
        r = solve(t2, quiet=True)[b]
        print(f"  {a} {b} +0.25 deg alone: {b} D {r[0]:+.2f} Z {r[1]:.1f}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--sweep", choices=list(SWEEPS))
    ap.add_argument("--dir", choices=("back", "fwd"))
    ap.add_argument("--step", type=float, default=0.25)
    ap.add_argument("--period", type=float, default=1.5)
    ap.add_argument("--limit", type=float, default=None, help="lower the hard limit (deg)")
    ap.add_argument("--pose", default="", help="fixed extra joints, offsets from stand in deg: neck_pitch=-25,head_pitch=20")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--solve", action="store_true")
    ap.add_argument("--selftest", action="store_true")
    a = ap.parse_args()
    for item in filter(None, a.pose.split(",")):
        name, val = item.split("=")
        if name not in ("neck_pitch", "head_pitch", "ankle", "knee", "hip_pitch") or abs(float(val)) > 35:
            sys.exit(f"refused: pose {item}")
        POSE[name] = float(val)
    if a.selftest:
        selftest()
    elif a.solve:
        solve()
    elif not a.sweep or not a.dir or (a.sweep, a.dir) not in LIMIT:
        sys.exit(f"choose --sweep and --dir among {sorted(LIMIT)}")
    else:
        run(a)
