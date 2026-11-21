"""Yaw-load fit for the 2026-11-21 charger-pack turn stall, and the same loads on the 2026-10-30 candidate t3bt_a.

Robot today (walk61, charger pack, vtheta +-0.5 in place): right about 40 deg in 2 s then stalls (38-48 deg after
6-8 s), left about 33 deg in 2 s and 62-68 deg in 6 s, heading springs back 6-30 deg when a right command ends.
Sweep: yaw spring k (N m per rad of heading change) x constant yaw torque b (+ = left) x direction x duration x policy.
Run on the Mac mini from guide/firmware/mac. One JSON row per case in rows.jsonl; STATUS is the heartbeat.
"""
import itertools
import json
import os
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor

OUT = sys.argv[1]
MODELS = {"walk61": None, "t3bt_a": os.path.join(OUT, "t3bt_a")}
PY = os.path.expanduser("~/.venvs/microduck-dyn/bin/python")
MAN = "/tmp/chargersim1121/charger-scratch-20261121.json"
KS = [0.0, 0.006, 0.010, 0.014, 0.018, 0.024, 0.04]
BS = [0.0, 0.004, 0.008, 0.02, 0.04]
CASES = [(p, k, b, d, s) for p in MODELS for k, b in itertools.product(KS, BS) for d in (-0.5, 0.5) for s in (2, 6)]


def run(case):
    p, k, b, d, s = case
    cmd = [PY, "brain_sim_check.py", "--model", "asbuilt", "--manifest", MAN, "--historical-model",
           "charger pack refitted 2026-11-21, scratch check", "--volt", "7.15", "--vx", "0", "--vtheta", str(d),
           "--walk-s", str(s), "--after-walk", "3", "--yaw-spring", str(k), "--yaw-torque", str(b)]
    if MODELS[p]:
        cmd += ["--models", MODELS[p]]
    r = subprocess.run(cmd, capture_output=True, text=True)
    row = dict(policy=p, k=k, b=b, vtheta=d, walk_s=s, rc=r.returncode)
    try:
        j = json.loads([l for l in r.stdout.splitlines() if l.startswith("{")][-1])
        row.update(yaw_walk=j["yaw_walk_deg"], yaw_end=j["yaw_deg"], fell=j["fell_at"], jumps=j["action_jumps"],
                   tilt=j["max_tilt"], dist_x=j["dist_x"], turn_mean=j["turn_mean"])
    except (IndexError, ValueError, KeyError):
        row["err"] = (r.stderr or r.stdout)[-300:]
    return row


t0 = time.time()
done = 0
with open(os.path.join(OUT, "rows.jsonl"), "w") as f, ThreadPoolExecutor(12) as ex:
    for row in ex.map(run, CASES):
        f.write(json.dumps(row) + "\n")
        f.flush()
        done += 1
        open(os.path.join(OUT, "STATUS"), "w").write(f"RUNNING {done}/{len(CASES)} {time.time() - t0:.0f}s\n")
open(os.path.join(OUT, "STATUS"), "w").write(f"DONE {done}/{len(CASES)} {time.time() - t0:.0f}s\n")
