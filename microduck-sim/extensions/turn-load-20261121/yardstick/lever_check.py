"""Held-out check of the Y1 stand-in load: does the sim with the fitted yaw load predict what the robot did when the
command-side levers were tried on 2026-11-21 (FAULTS.json spin-stall-fixed-heading T4)? The load was fitted on plain
turns only, so these rows are robot evidence it was not tuned on.

Robot, right turn in place at vtheta -0.5, charger pack: plain 38 deg in 8 s; spin_max 1.6: 44; yaw_gain 1.6: 36;
both: 48; spin_vx -0.08 / -0.15: 34.

Run on the Mac mini from guide/firmware/mac:  python lever_check.py OUT MANIFEST
One brain_sim_check run per lever in its own process (walk_brain.SPIN_BOOST is set before the sim is imported).
"""
import json
import os
import subprocess
import sys

OUT, MAN = sys.argv[1], sys.argv[2]
PY = os.path.expanduser("~/.venvs/microduck-dyn/bin/python")
LEVERS = {"plain": {}, "spin_max1.6": {"spin_max": 1.6}, "yaw_gain1.6": {"yaw_gain": 1.6},
          "both1.6": {"spin_max": 1.6, "yaw_gain": 1.6}, "spin_vx-0.08": {"spin_vx": -0.08}, "spin_vx-0.15": {"spin_vx": -0.15}}
ROBOT = {"plain": 38, "spin_max1.6": 44, "yaw_gain1.6": 36, "both1.6": 48, "spin_vx-0.08": 34, "spin_vx-0.15": 34}
CHILD = """
import sys, json, runpy
import walk_brain
lever = json.loads(sys.argv[1])
walk_brain.SPIN_BOOST = {"left": {}, "right": lever}
sys.argv = ["brain_sim_check.py"] + sys.argv[2:]
runpy.run_path("brain_sim_check.py", run_name="__main__")
"""
rows = []
procs = []
for load, extra in (("fitted", ["--yaw-spring", "0.014", "--yaw-torque", "0.004"]), ("none", [])):
    for name, lever in LEVERS.items():
        cmd = [PY, "-c", CHILD, json.dumps(lever), "--model", "asbuilt", "--manifest", MAN, "--historical-model",
               "charger pack refitted 2026-11-21, lever check", "--volt", "7.15", "--drop", "0.036", "--vx", "0",
               "--vtheta", "-0.5", "--walk-s", "8", "--after-walk", "3"] + extra
        procs.append((load, name, subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)))
for load, name, p in procs:
    out, err = p.communicate()
    row = dict(load=load, lever=name, rc=p.returncode, robot_deg=ROBOT[name] if load == "fitted" else None)
    try:
        j = json.loads([l for l in out.splitlines() if l.startswith("{")][-1])
        row.update(sim_deg=round(-j["yaw_walk_deg"], 1), fell=j["fell_at"], dist_x=j["dist_x"], turn_mean=j["turn_mean"], tilt=j["max_tilt"])
    except (IndexError, ValueError, KeyError):
        row["err"] = (err or out)[-300:]
    rows.append(row)
    print(json.dumps(row), flush=True)
json.dump(rows, open(os.path.join(OUT, "lever_rows.json"), "w"), indent=1)
