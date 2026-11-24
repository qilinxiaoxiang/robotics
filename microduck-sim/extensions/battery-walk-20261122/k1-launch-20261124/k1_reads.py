#!/usr/bin/env python3
"""K1 training-side reads from what the AWS launcher pulls to the Mac mini (metrics.jsonl, job.log, the eval JSONs of
skill_reads.py runs); reads small text files over ssh, runs no simulation. Prints one line per run and read point.

  python3 k1_reads.py bw-k1-sit-s1 bw-k1-sit-s2 bw-k1-bend4-s1 [--evals RUN ...]

Sit (early clause, iterations 500 and 1000): episode length and the main task term posture_composite (and the larger
posture_pose_legs) per s at each 250-iteration read against the read before; the clause holds when neither rises at
two consecutive reads. Bend4 (bend_guard windows of 250 iterations in job.log): median hold knee, mean hold pitch, falls
per env-minute; clause: two consecutive windows with knee above 1.30 rad or pitch under 20 deg.
"""
import json
import re
import subprocess
import sys

BASE = "code/microduck-train-aws"


def remote(path):
    r = subprocess.run(["ssh", "mac-mini", "cat " + path], capture_output=True, text=True, timeout=60)
    return r.stdout if r.returncode == 0 else ""


def sit_reads(run):
    rows = [json.loads(x) for x in remote(f"{BASE}/{run}/out/runs/{run}/metrics.jsonl").splitlines() if x.strip()]
    by = {r["iter"]: r for r in rows}
    out, prev, flat = [], None, 0
    for it in range(250, 2251, 250):
        r = by.get(it)
        if not r:
            continue
        t = r["terms_per_s"]
        cur = (r["mean_ep_len_steps"], t.get("posture_composite"), t.get("posture_pose_legs"))
        # contract kill.early_clause_reading_20261124: ep_len is fixed and does not decide; a sit seed is dead early only
        # when neither mean episode reward nor posture_composite rises from the 500 read to the 1000 read
        rising = None
        if prev:
            rising = (r["mean_reward"] or 0) > (prev[3] or 0) or (cur[1] or 0) > (prev[1] or 0)
        note = ""
        if it == 1000 and 500 in by:
            r5 = by[500]
            up = r["mean_reward"] > r5["mean_reward"] or (cur[1] or 0) > (r5["terms_per_s"].get("posture_composite") or 0)
            note = "early clause not met (a decider rose from 500)" if up else "early clause MET (neither rose from 500 to 1000)"
        out.append(f"{run} it {it}: mean_reward {r['mean_reward']}, posture_composite {cur[1]}/s (deciders); "
                   f"posture_pose_legs {cur[2]}/s, ep_len {cur[0]} (recorded); rising vs previous read {rising}; "
                   f"{note or 'no clause at this read'}")
        prev = cur + (r["mean_reward"],)
    return out


def bend_reads(run):
    log = remote(f"{BASE}/{run}/out/job.log")
    pat = re.compile(r"\[bend-guard\] window (\d+) step (\d+): hold knee ([\d.na]+) rad, pitch ([-\d.na]+) deg.*?"
                     r"falls/env-min ([\d.na]+)")
    # contract kill.bend_clause_reading_20261124: from-scratch arms (-s) record windows from 0 but knee/pitch windows
    # decide only from iteration 1500 on (with the hold-phase clause); warm arms (-w) are judged from their first window
    warm = "-w" in run.split("bend")[-1]
    first = 0 if warm else 1500
    out, bad = [], 0
    for m in pat.finditer(log):
        w, step, knee, pitch, falls = m.groups()
        it = int(step) // 24
        k, p = float(knee), float(pitch)
        b = (k > 1.30) or (p < 20.0)
        deciding = it >= first
        bad = (bad + 1 if b else 0) if deciding else 0
        tail = ("; KILL CLAUSE MET (two consecutive deciding windows)" if bad >= 2
                else "" if deciding else f"; recorded only (decides from {first})")
        out.append(f"{run} it {it} (guard window {w}): hold knee median {k:.3f} rad, hold pitch mean {p:.1f} deg, "
                   f"falls/env-min {falls}; window {'outside' if b else 'inside'} the kill bounds{tail}")
    return out


def main(argv):
    runs = [a for a in argv if not a.startswith("--")]
    for run in runs:
        lines = bend_reads(run) if "bend" in run else sit_reads(run)
        print("\n".join(lines) if lines else f"{run}: no read point yet")


if __name__ == "__main__":
    main(sys.argv[1:])
