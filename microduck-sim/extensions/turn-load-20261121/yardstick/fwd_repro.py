"""Stage Y3 (TRAIN-CONTRACT.json): does the evaluation sim show walk61 walking forward during a turn in place on the
charger pack, in both turn directions, as the robot did on 2026-11-21 (3.3 cm/s, 35 turns), while it stays in place on
the battery mass list (robot 0.4 cm/s, 72 turns) and stands still at zero command?

Run on the Mac mini from guide/firmware/mac:
  python fwd_repro.py OUT CHARGER_MANIFEST BATTERY_MANIFEST BATCH
Tick logs go to OUT/ticks/, leg odometry (odo2.py, the pipeline used on the robot logs, battery manifest for the leg
geometry) to OUT/o2/, rows to OUT/rows_BATCH.jsonl, the summary to OUT/summary_BATCH.json and stdout; OUT/STATUS is
the heartbeat (RUNNING n/N, ODO n/N, then DONE or FAILED).

Conditions pinned for every run: 7.15 V, 3.6 % read drops, floor friction 1.0, --imu-pitch 2 (CURRENT-STATE.json
imu_mount_trim: "Sims that should match the robot pass --imu-pitch 2"; the brain's own trim stays 4.0, and the Mac
mini has no ~/duck-pitch-trim.json, ~/duck-zero-offset.json or MICRODUCK_IMU_* override, checked 2026-11-21). The
odometry loads the battery mass list for every run: it uses the leg geometry only, and the charger list is the battery
list with the pack parts on the trunk replaced, so the legs are the same.

Each cell is one model setting: mass list, the hip-roll zero shifts the robot's brain applies outside the policy
(--zero, from ~/duck-zero-offset.json on the robot), forward shift of the centre of mass (--com-x, a diagnostic knob
without a source), and the lead of stage Y2 or none. It runs three commands after 4 s of standing: R (vtheta -0.5 for 7 s),
L (+0.5 for 6 s) and Z (zero command in walk mode for 6 s). Read per run, over the whole commanded window as on the
robot logs: forward and left travel by leg odometry in the trunk frame, steps per second, the pitch the policy sees
(atan2(gb_x, -gb_z), forward positive, as fwd-robot/fc_scan.py reads the robot logs), heading change, falls.

Batches:
  smoke  two cells, seed 0
  tilt   the diagnostic grid of attempt 1, eval seeds 0 to 2
  cells  the cells named in OUT/cells.json ([name, "charger"|"battery", com_x_mm, lead dict or null, extra args,
         optional list of commands from R, L, Z, W]), eval seeds 0 to 4. Without the sixth element a cell runs R, L, Z
         as before. W is a straight walk (vx 0.25, vtheta 0, 12 s); its rows and summary entry also carry dist_x and
         path_m from the sim's JSON line. Each summary cell records its extra args and the --models directory
         (policy_dir, null for the brain's default walk61).
"""
import json
import math
import os
import statistics
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor

OUT, CHARGER, BATTERY, BATCH = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4]
HERE = os.path.dirname(os.path.abspath(__file__))
PY = os.path.expanduser("~/.venvs/microduck-dyn/bin/python")
MAN = {"charger": CHARGER, "battery": BATTERY}
CMD = {"R": ("-0.5", 7.0), "L": ("0.5", 6.0), "Z": ("0", 6.0), "W": ("0", 12.0)}
VX = {"W": "0.25"}  # every other command turns or stands in place at vx 0
DEFAULT_CMDS = "RLZ"


def cmds(cell):
    """The commands a cell runs: its optional sixth element, else R, L, Z as in every batch before stage C2."""
    if len(cell) > 5 and cell[5] is not None:
        ks = list(cell[5])
        bad = [k for k in ks if k not in CMD]
        if bad:
            raise ValueError(f"cell {cell[0]}: unknown commands {bad}")
        return ks
    return list(DEFAULT_CMDS)
WALK_AT = 4.0


def lead(bearing, ei=4e-3):
    """Stage Y2's lead: 1 m rubber lead, plain bow, bank 0.45 m away, memory 0.5. Bearing 135 at EI 4e-3 is the cell
    that holds the right turn."""
    return dict(type="rubber", layout="bow", ei_nm2=ei, length_m=1.0, bank_dist_m=0.45, bank_bearing_deg=bearing, memory=0.5)


def zero(left, right):
    """Hip-roll zero shifts the policy cannot see, as ~/duck-zero-offset.json on the robot (pi/joint_signs.py): goal and
    reading move together, the real joint sits further round. left + and right - both put the foot outward (checked
    in the model 2026-11-21: +5 deg moves the left foot 7 mm outward and the right foot 7 mm inward)."""
    return ["--zero", "left_hip_roll", str(left), "--zero", "right_hip_roll", str(right)]


Z55 = zero(5.5, -3.5)  # on the robot since 2026-11-20 17:07:58 (CURRENT-STATE imu_mount_trim), so on every 2026-11-21 turn
Z35 = zero(3.5, -3.5)  # on the robot 2026-11-17 16:28 to 2026-11-20 17:07


def cells_tilt():
    cells = [("bat_none", "battery", 0, None, []), ("chg_none", "charger", 0, None, [])]
    # the robot's own brain condition: the hip-roll zero shifts (Y1, B0, C1 and Y2 ran without them)
    cells += [("bat_zero35", "battery", 0, None, Z35), ("bat_zero55", "battery", 0, None, Z55), ("chg_zero55", "charger", 0, None, Z55),
              ("chg_zero55_lead_b135", "charger", 0, lead(135), Z55), ("chg_zero55_lead_b180", "charger", 0, lead(180), Z55),
              ("chg_zero55_com10", "charger", 10, None, Z55),
              ("chg_zero55_head", "charger", 0, None, Z55 + ["--zero", "head_roll", "-3.5", "--zero", "head_yaw", "-5"])]
    # sensitivity to the sensor pitch the sim assumes (0 = Y1 to Y2's runs, 2 = CURRENT-STATE, 4 = the brain's trim)
    for ip in (0, 4):
        cells += [(f"bat_none_imu{ip}", "battery", 0, None, ["--imu-pitch", str(ip)]),
                  (f"chg_zero55_imu{ip}", "charger", 0, None, Z55 + ["--imu-pitch", str(ip)])]
    for cx in (5, 10, 15, 20):
        cells.append((f"chg_com{cx}", "charger", cx, None, []))
    for b in (135, 160, 180):
        cells.append((f"chg_lead_b{b}", "charger", 0, lead(b), []))
    return cells, range(3)


def cells_named():
    return [tuple(c) for c in json.load(open(os.path.join(OUT, "cells.json")))], range(5)


def cells_smoke():
    return [c for c in cells_tilt()[0] if c[0] in ("bat_none", "chg_zero55_lead_b135")], range(1)


def cells_held():
    """Stage Y4's verdict batch: the cells of OUT/cells.json on eval seeds 5 to 9, which no fit or cell choice has seen."""
    return cells_named()[0], range(5, 10)


CELLS, SEEDS = {"smoke": cells_smoke, "tilt": cells_tilt, "cells": cells_named, "held": cells_held}[BATCH]()
CASES = [(c, k, s) for c in CELLS for s in SEEDS for k in cmds(c)]
for sub in ("ticks", "o2"):
    os.makedirs(os.path.join(OUT, sub), exist_ok=True)


def pitch(g):
    return math.degrees(math.atan2(g[0], -g[2]))


def run(case):
    c, k, s = case
    name, man, comx, ld, extra = c[:5]
    vth, secs = CMD[k]
    tag = f"{name}_{k}_s{s}"
    tick = os.path.join(OUT, "ticks", tag + ".jsonl")
    cmd = [PY, "brain_sim_check.py", "--model", "asbuilt", "--manifest", MAN[man], "--historical-model",
           "stage Y3 forward walk in turns: charger pack of 2026-11-21 against the battery list", "--volt", "7.15",
           "--drop", "0.036", "--imu-pitch", "2", "--after-walk", "2.5", "--seed", str(s), "--vx", VX.get(k, "0"), "--vtheta", vth,
           "--walk-s", str(secs), "--tick-log", tick] + list(extra)  # a flag repeated in extra wins (argparse keeps the last)
    if comx:
        cmd += ["--com-x", str(comx)]
    if ld is not None:
        cmd += ["--lead", ",".join(f"{a}={b}" for a, b in dict(dict(rest_curv=0), **ld).items())]
    row = dict(cell=name, cmd=k, seed=s, tag=tag)
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=900)
    except subprocess.TimeoutExpired:
        row["err"] = "timeout 900 s"
        return row
    row["rc"] = r.returncode
    try:
        j = json.loads([x for x in r.stdout.splitlines() if x.startswith("{")][-1])
        yaw = j["yaw_walk_deg"]  # null when the robot fell before the command started: a fall row, not an error
        row.update(heading=None if yaw is None else round(yaw, 1), fell=j["fell_at"], fall_dir=j.get("fall_dir"), tilt=j["max_tilt"])
        if k == "W":
            row.update(dist_x=j.get("dist_x"), path_m=j.get("path_m"))
        if ld is not None:
            row.update(tension_max=j["lead"]["lead_tension_max"], bank_moved=j["lead"]["bank_moved_m"],
                       leg_contacts=j["lead"]["lead_leg_contacts"], mz_mean=j["lead"]["lead_moment_z_mean"])
    except (IndexError, ValueError, KeyError, TypeError) as e:
        row["err"] = f"{type(e).__name__}: {e} | " + (r.stderr or r.stdout)[-400:]
    return row


def odometry(row):
    """odo2.py on the run's tick log, then travel in the trunk frame over the commanded window (fwd.py's formula)."""
    if "err" in row:
        return row
    tag = row["tag"]
    tick, o2 = os.path.join(OUT, "ticks", tag + ".jsonl"), os.path.join(OUT, "o2", tag + ".json")
    r = subprocess.run([PY, os.path.join(HERE, "odo2.py"), tick, BATTERY, o2], capture_output=True, text=True, timeout=900)
    if r.returncode or not os.path.exists(o2):
        row["err"] = "odo2: " + (r.stderr or r.stdout)[-300:]
        return row
    t0, t1 = WALK_AT, WALK_AT + CMD[row["cmd"]][1]  # the whole commanded window, as on the robot logs
    o = json.load(open(o2))
    f = l = 0.0
    steps = 0
    for a, b in zip(o, o[1:]):
        if not (t0 <= b["t"] <= t1):
            continue
        dx, dy = b["x"] - a["x"], b["y"] - a["y"]
        c, s = math.cos(a["yaw"]), math.sin(a["yaw"])
        f += c * dx + s * dy
        l += -s * dx + c * dy
        steps += b["st"] != a["st"]
    p = []
    for line in open(tick):
        x = json.loads(line)
        if "gb" in x and t0 <= x.get("t", -1) <= t1:
            p.append(pitch(x["gb"]))
    row.update(fwd_cm_s=round(100 * f / (t1 - t0), 3), left_cm_s=round(100 * l / (t1 - t0), 3),
               steps_per_s=round(steps / (t1 - t0), 2), pitch_seen=round(statistics.median(p), 2) if p else None)
    return row


def status(text):
    open(os.path.join(OUT, "STATUS"), "w").write(text + "\n")


def med(rows, key):
    v = [r[key] for r in rows if r.get(key) is not None]
    return round(statistics.median(v), 3) if v else None


def main():
    t0 = time.time()
    rows = []
    status(f"RUNNING 0/{len(CASES)} 0s batch {BATCH}")
    with ThreadPoolExecutor(6) as ex:
        for row in ex.map(run, CASES):
            rows.append(row)
            status(f"RUNNING {len(rows)}/{len(CASES)} {time.time() - t0:.0f}s batch {BATCH}")
    done = []
    with open(os.path.join(OUT, f"rows_{BATCH}.jsonl"), "w") as f, ThreadPoolExecutor(4) as ex:
        for row in ex.map(odometry, rows):
            done.append(row)
            f.write(json.dumps(row) + "\n")
            f.flush()
            status(f"ODO {len(done)}/{len(rows)} {time.time() - t0:.0f}s batch {BATCH}")
    summary = {}
    cell_cmds = {}
    for c in CELLS:
        name, man, comx, ld, extra = c[:5]
        cell_cmds[name] = cmds(c)
        ex = list(extra)
        idx = [i for i, a in enumerate(ex[:-1]) if a == "--models"]
        pdir = ex[idx[-1] + 1] if idx else None  # the last --models wins, as argparse keeps it
        s = dict(mass_list=man, com_x_mm=comx, lead=None if ld is None else f"bearing {ld['bank_bearing_deg']}, EI {ld['ei_nm2']:g}",
                 errors=sum(r["cell"] == name and "err" in r for r in done), extra=ex, policy_dir=pdir)
        for k in cell_cmds[name]:
            ok = [r for r in done if r["cell"] == name and r["cmd"] == k and "err" not in r]
            up = [r for r in ok if r["fell"] is None]
            s[k] = dict(fwd_cm_s=med(up, "fwd_cm_s"), fwd_all=[r["fwd_cm_s"] for r in up], left_cm_s=med(up, "left_cm_s"),
                        pitch_seen=med(up, "pitch_seen"), heading=med(up, "heading"), steps_per_s=med(up, "steps_per_s"),
                        falls=len(ok) - len(up), n=len(up))
            if k == "W":
                s[k].update(dist_x=med(up, "dist_x"), dist_x_all=[r.get("dist_x") for r in up], path_m=med(up, "path_m"))
        summary[name] = s
    json.dump(summary, open(os.path.join(OUT, f"summary_{BATCH}.json"), "w"), indent=1)
    for name, s in summary.items():
        print(name, " | ".join(f"{k} fwd {s[k]['fwd_cm_s']} cm/s pitch {s[k]['pitch_seen']} head {s[k]['heading']} steps {s[k]['steps_per_s']} falls {s[k]['falls']}"
                               + (f" dist_x {s[k]['dist_x']} m" if k == "W" else "")
                               for k in cell_cmds[name]), f"errors {s['errors']}")
    status(f"DONE {len(done)}/{len(CASES)} {time.time() - t0:.0f}s batch {BATCH} errors={sum('err' in r for r in done)}")


if __name__ == "__main__":
    try:
        main()
    except Exception as e:  # the heartbeat must say so
        status(f"FAILED {type(e).__name__}: {e}")
        raise
