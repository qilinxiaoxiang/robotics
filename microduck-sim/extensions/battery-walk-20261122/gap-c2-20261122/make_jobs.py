"""jobs.txt for gap_run.sh: one line per walk attempt and seed: id set clamp volt yaw_trim replay_s seed.
Usage: python3 make_jobs.py [--seeds 0,1,2,3,4,5] [--only ID,ID] [--out jobs.txt]"""
import argparse
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
ap = argparse.ArgumentParser()
ap.add_argument("--seeds", default="0,1,2,3,4,5")
ap.add_argument("--only", default="")
ap.add_argument("--out", default="jobs.txt")
a = ap.parse_args()
only = set(filter(None, a.only.split(",")))
lines = []
for r in json.load(open(os.path.join(HERE, "robot_attempts.json"))):
    if r["kind"] != "walk" or (only and r["id"] not in only):
        continue
    for s in a.seeds.split(","):
        lines.append(f"{r['id']} {r['set']} {r['clamp']} {r['volt']} {r['yaw_trim'] or 0} {r['replay_s']} {s}")
open(os.path.join(HERE, a.out), "w").write("\n".join(lines) + "\n")
print(len(lines), "jobs ->", a.out)
