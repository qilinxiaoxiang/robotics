"""Stage Y4: one cell = one robot walk-mode stretch replayed through the brain sim on N seeds (one sim job under the lock).

    python y4_cell.py --bsc <worktree>/cmu/mac/brain_sim_check.py --run-name bw-y4-1 --cell 1718_s2 \
        --stretches out/stretches.json --models models-rcn030 --seeds 0-15 --workers 8 --out out/cells

Each seed: cmu/simcheck/noisy_check.py (the deploy gate's sim_suite route to brain_sim_check.py) with the suite's
real-condition base flags (sim_suite.base_flags on the worktree's cmu/robot-condition.json: supply, dropped reads,
sensor noise, servo friction), --model asbuilt --manifest current (918 g variant), rcn030_w918 in walk61 and stand61
(--models), walk_wired.py's own stops (--wired-guards, as on the robot), walk_brain's IMU pitch trim 4 deg as in the
robot's meta, a fresh standing start (open-loop stand 6 s, the suite's direct start), then the stretch's command
replay from --walk-at (--cmd-replay; brain_sim_check smooths it with CMD_ALPHA as walk_wired does) for the stretch's
length plus 0.5 s, --tick-log with --tick-diag. Measures: y4_metrics.measure on the sim rows from the replay start,
the same function prep ran on the robot rows. Tick logs are gzipped after measuring.
"""
import argparse
import gzip
import json
import os
import shutil
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import y4_metrics as Y  # noqa: E402

STAND_S = 6.0  # sim_suite DIRECT_STAND_S
TAIL_S = 0.5


def seeds_of(s):
    if "-" in s:
        a, b = s.split("-")
        return list(range(int(a), int(b) + 1))
    return [int(x) for x in s.split(",")]


def base_flags(wt):
    sys.path.insert(0, os.path.join(wt, "cmu", "simcheck"))
    import sim_suite
    return sim_suite.base_flags(sim_suite.DEFAULT_CONDITION), sim_suite.DEFAULT_CONDITION


def run_seed(job):
    t0 = time.time()
    with open(job["stdout"], "w") as so, open(job["stderr"], "w") as se:
        try:
            p = subprocess.run(job["argv"], cwd=job["cwd"], env=job["env"], stdout=so, stderr=se,
                               timeout=job["timeout"])
            rc = p.returncode
        except subprocess.TimeoutExpired:
            rc = "timeout"
    return rc, round(time.time() - t0, 1)


def last_json(path):
    try:
        lines = [l for l in open(path).read().splitlines() if l.strip().startswith("{")]
        return json.loads(lines[-1]) if lines else None
    except (OSError, ValueError):
        return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bsc", required=True, help="the worktree's cmu/mac/brain_sim_check.py")
    ap.add_argument("--run-name", required=True)
    ap.add_argument("--cell", required=True)
    ap.add_argument("--stretches", required=True)
    ap.add_argument("--models", required=True)
    ap.add_argument("--seeds", default="0-15")
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--out", required=True)
    ap.add_argument("--python", default=sys.executable)
    a = ap.parse_args()
    assert a.run_name.startswith(("bw-y4-", "bw-t1-exam-")), "Y4 / T1 exam run names start with bw-y4- or bw-t1-exam-"
    bsc = os.path.abspath(a.bsc)
    wt = os.path.dirname(os.path.dirname(os.path.dirname(bsc)))
    noisy = os.path.join(wt, "cmu", "simcheck", "noisy_check.py")
    st = json.load(open(a.stretches))
    cell = next(c for c in st["cells"] if c["cell"] == a.cell)
    replay_path = os.path.join(os.path.dirname(os.path.abspath(a.stretches)), cell["replay"])
    replay = json.load(open(replay_path))
    span = float(cell["span_s"])
    base, cond = base_flags(wt)
    od = os.path.join(os.path.abspath(a.out), a.run_name, a.cell)
    os.makedirs(od, exist_ok=True)
    env = dict(os.environ, OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1", MICRODUCK_IMU_PITCH_TRIM="4",
               PYTHONPATH=os.path.join(wt, "src"))
    flags = ["--model", "asbuilt", "--manifest", "current", "--models", os.path.abspath(a.models), *base,
             "--stand-s", str(STAND_S), "--walk-at", str(STAND_S), "--walk-s", "0", "--after-walk", "0",
             "--until", str(round(STAND_S + span + TAIL_S, 2)), "--cmd-replay", replay_path, "--wired-guards",
             "--tick-diag"]
    jobs = []
    for s in seeds_of(a.seeds):
        tl = os.path.join(od, f"seed{s}.ticks.jsonl")
        jobs.append(dict(seed=s, tick_log=tl, stdout=os.path.join(od, f"seed{s}.out"),
                         stderr=os.path.join(od, f"seed{s}.err"), cwd=wt, env=env, timeout=max(900, int(8 * span)),
                         argv=[a.python, noisy, *flags, "--seed", str(s), "--tick-log", tl]))
    print(f"{a.run_name} {a.cell}: {len(jobs)} seeds, span {span} s, {a.workers} at once; flags {' '.join(flags)}",
          flush=True)
    t0 = time.time()
    with ThreadPoolExecutor(a.workers) as ex:
        res = list(ex.map(run_seed, jobs))
    seeds = []
    for j, (rc, wall) in zip(jobs, res):
        row = last_json(j["stdout"])
        m = None
        if os.path.exists(j["tick_log"]):
            rows = []
            with open(j["tick_log"]) as f:
                for line in f:
                    r = json.loads(line)
                    if STAND_S - 1e-6 <= r["t"] <= STAND_S + span + TAIL_S:
                        rows.append(r)

            def cmd_at(ts):
                rc_ = None
                for rt, c in replay:
                    if ts >= rt:
                        rc_ = c
                    else:
                        break
                return rc_
            d = Y.frame(rows, STAND_S, cmd_at)
            m = Y.measure(d, span)
            m["back_0.2"], m["back_0.4"] = Y.back_summary(m, -0.2), Y.back_summary(m, -0.4)
            with open(j["tick_log"], "rb") as fi, gzip.open(j["tick_log"] + ".gz", "wb") as fo:
                shutil.copyfileobj(fi, fo)
            os.remove(j["tick_log"])
        sim = None if row is None else {k: row.get(k) for k in ("fell_at", "fall_dir", "max_tilt", "guard_stop_at",
                                                                 "guard_why", "action_jumps", "max_action", "end_mode")}
        seeds.append(dict(seed=j["seed"], exit=rc, wall_s=wall, bsc=sim, sim=m))
        print(f"  seed {j['seed']}: exit {rc}, {wall} s, falls "
              f"{None if m is None else [(f['t_s'], f['direction'], f['held'], f['s_since_release']) for f in m['falls']]}",
              flush=True)
    ok = all(s["exit"] == 0 and s["sim"] is not None for s in seeds)
    Y.dump(os.path.join(od, "cell.json"), dict(run_name=a.run_name, cell=a.cell, log=cell["log"], span_s=span,
                                               replay=replay_path, condition_file=cond, flags=flags,
                                               imu_pitch_trim_deg=4, wall_s=round(time.time() - t0, 1),
                                               all_ok=ok, robot=cell["robot"], seeds=seeds))
    print(f"{a.cell}: wrote {od}/cell.json, all ok {ok}, {time.time() - t0:.0f} s", flush=True)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
