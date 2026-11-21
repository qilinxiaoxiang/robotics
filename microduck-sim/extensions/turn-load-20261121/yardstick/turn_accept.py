"""Stage C1 acceptance cells (TRAIN-CONTRACT.json): each candidate and walk61 under the Y1 yaw loads, eval seeds 0-4.

Run on the Mac mini from guide/firmware/mac:
  python turn_accept.py OUT MANIFEST name=models_dir [name=models_dir ...]
Each models_dir holds walk61.onnx (the candidate) and stand61.onnx. Rows go to OUT/accept_rows.jsonl, the summary to
OUT/accept_summary.json and stdout; OUT/ACCEPT_STATUS is the heartbeat.

Cells (vtheta +-0.5 in place, 6 s): fitted robot load k 0.014 N m/rad with 0.004 N m pushing left; a constant
0.02 N m against the turn; no load. Plus a 12 s walk at 0.25 m/s with no load and with the fitted load.
Deciding lines per candidate (reject only): no fall anywhere, no load >= 150 deg each way, walks no shorter than
walk61. The load cells are a stand-in fitted on walk61's own robot numbers: they are reported (fitted >= 120 deg,
constant >= 100 deg) and compared with the control arm, and never accept a policy; the robot does (stage T1).
"""
import json
import os
import statistics
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor

OUT, MAN = sys.argv[1], sys.argv[2]
CANDS = {"walk61": None}
CANDS.update(dict(a.split("=", 1) for a in sys.argv[3:]))
PY = os.path.expanduser("~/.venvs/microduck-dyn/bin/python")
SEEDS = range(5)
CASES = []
for p in CANDS:
    for s in SEEDS:
        for d, sign in (("R", -1), ("L", 1)):
            CASES += [(p, "fitted", d, s, ["--vx", "0", "--vtheta", str(0.5 * sign), "--walk-s", "6", "--yaw-spring", "0.014", "--yaw-torque", "0.004"]),
                      (p, "const02", d, s, ["--vx", "0", "--vtheta", str(0.5 * sign), "--walk-s", "6", "--yaw-torque", str(-0.02 * sign)]),
                      (p, "none", d, s, ["--vx", "0", "--vtheta", str(0.5 * sign), "--walk-s", "6"])]
        CASES += [(p, "walk_none", "F", s, ["--vx", "0.25", "--walk-s", "12"]),
                  (p, "walk_fitted", "F", s, ["--vx", "0.25", "--walk-s", "12", "--yaw-spring", "0.014", "--yaw-torque", "0.004"])]


def run(case):
    p, cell, d, s, extra = case
    cmd = [PY, "brain_sim_check.py", "--model", "asbuilt", "--manifest", MAN, "--historical-model",
           "charger pack refitted 2026-11-21, stage C1 acceptance", "--volt", "7.15", "--drop", "0.036",
           "--after-walk", "3", "--seed", str(s)] + extra  # 7.15 V: servo-reported on the charger pack 2026-11-21; 3.6 % read drops: robot_state_check.py --print-sim-args
    if CANDS[p]:
        cmd += ["--models", CANDS[p]]
    r = subprocess.run(cmd, capture_output=True, text=True)
    row = dict(policy=p, cell=cell, dir=d, seed=s, rc=r.returncode)
    try:
        j = json.loads([l for l in r.stdout.splitlines() if l.startswith("{")][-1])
        row.update(yaw_walk=j["yaw_walk_deg"], fell=j["fell_at"], jumps=j["action_jumps"], tilt=j["max_tilt"],
                   dist_x=j["dist_x"], path_m=j["path_m"])
    except (IndexError, ValueError, KeyError):
        row["err"] = (r.stderr or r.stdout)[-300:]
    return row


t0 = time.time()
rows = []
with open(os.path.join(OUT, "accept_rows.jsonl"), "w") as f, ThreadPoolExecutor(8) as ex:
    for row in ex.map(run, CASES):
        rows.append(row)
        f.write(json.dumps(row) + "\n")
        f.flush()
        open(os.path.join(OUT, "ACCEPT_STATUS"), "w").write(f"RUNNING {len(rows)}/{len(CASES)} {time.time() - t0:.0f}s\n")

summary = {}
for p in CANDS:
    mine = [r for r in rows if r["policy"] == p and "err" not in r]
    med = lambda cell, d: round(statistics.median(abs(r["yaw_walk"]) * (1 if (r["yaw_walk"] > 0) == (d == "L") else -1)
                                                  for r in mine if r["cell"] == cell and r["dir"] == d), 1)
    summary[p] = dict(fitted_R=med("fitted", "R"), fitted_L=med("fitted", "L"), const02_R=med("const02", "R"),
                      const02_L=med("const02", "L"), none_R=med("none", "R"), none_L=med("none", "L"),
                      walk_none_m=round(statistics.median(r["dist_x"] for r in mine if r["cell"] == "walk_none"), 3),
                      walk_fitted_m=round(statistics.median(r["dist_x"] for r in mine if r["cell"] == "walk_fitted"), 3),
                      falls=sum(r["fell"] is not None for r in mine), jumps_max=max(r["jumps"] for r in mine),
                      tilt_max=max(r["tilt"] for r in mine), errors=sum(r["policy"] == p and "err" in r for r in rows))
for p, s in summary.items():
    if p == "walk61":
        continue
    s["reject"] = bool(s["falls"] > 0 or s["errors"] > 0 or min(s["none_R"], s["none_L"]) < 150
                       or s["walk_none_m"] < summary["walk61"]["walk_none_m"]
                       or s["walk_fitted_m"] < summary["walk61"]["walk_fitted_m"])
    s["reported_load_lines_met"] = bool(min(s["fitted_R"], s["fitted_L"]) >= 120 and min(s["const02_R"], s["const02_L"]) >= 100)
json.dump(summary, open(os.path.join(OUT, "accept_summary.json"), "w"), indent=1)
print(json.dumps(summary, indent=1))
open(os.path.join(OUT, "ACCEPT_STATUS"), "w").write(f"DONE {len(rows)}/{len(CASES)} {time.time() - t0:.0f}s\n")
