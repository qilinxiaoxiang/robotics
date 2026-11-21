"""Stage B2Y of ../TRAIN-CONTRACT.json: the walk-window action-jump count as a yardstick (no training, Mac mini only).

  python3 train/b2y_score.py chain [--dry]   MacBook: contract check, push, start train/b2y_score.sh chain detached on the
                                             Mac mini (parent pid 1); --dry prints the plan and starts nothing
  python3 train/b2y_score.py status          MacBook: one line from the mini's status file and heartbeat
  python3 train/b2y_score.py pull            MacBook: copy train/out/b2y_score/ back
  $PY train/b2y_score.py _check              Mac mini (zsh train/mini.sh run): the two scorer checks of HANDOVER.md 0.2
  $PY train/b2y_score.py _drive              Mac mini (b2y_score.sh): every chunk under train/mini_lock.sh, then the verdict
  $PY train/b2y_score.py _run <k>            Mac mini: chunk k (inside mini_lock.sh run)
  $PY train/b2y_score.py _verdict            Mac mini or MacBook: summary.json from the cell files

Policies and the walk episode are b0_yardstick.py's: flight_eval.episode with manifests/flightpack-none.json, case
"walk" (stand mode to 0.3 s, zero command to 2.0 s, the command from 2.0 s to 17.0 s, zero command to 20.0 s), the
condition's flags appended (gain400 = --kp-rl 400, nominal = none). The command speed is passed as --vx (0.25, or 0.10
for the t1 neck cell); a neck cell adds --neck-pitch -0.4, which brain_sim_check.py sends with every walk-mode command
from --walk-at (2.0 s) to the end of the episode, as walk_wired did on the robot (the neck command arrived in the same
control write as the walk command in t2b/2_walk_neck.jsonl and 10_walk_at_010_neck04.jsonl).

Counts (contract B2Y cells.count). Every episode writes a per-tick log (--tick-log, the path ts3_jump_where.py reads).
A jump is a tick whose action differs from the previous action tick's by more than 0.5 rad on any of the 14 joints,
the probe's own action_jumps rule. Walk-window count: jumps on ticks from 2.0 s to 17.0 s (or to the fall), per 10 s
of upright time inside that window; an episode with less than 1.5 s upright in the window gives no count; the cell's
reading is the median over the episodes with a count. Whole-episode count: b0_yardstick.summarise's own formula
(action_jumps / max(fell_at or 20.0, 0.5) x 10, median = sorted[n // 2]), reported beside it. The recount of the
whole log must equal the probe's action_jumps in every episode (asserted).

Pass (contract B2Y pass): W = median walk-window count of walk61's 120 gain400 episodes (both seed sets);
L = max(1.5 x W, W + 2). (a) t2b default head at most L; (b) t2b neck -0.4 above L; (c) t1 0.10 m/s neck -0.4 above L;
(d) walk61's two 60-episode medians differ by less than 0.5 x W. PASS only if all four hold. Everything else is
reported only. Heartbeat train/logs/b2y_score_heartbeat.txt (DONE / FAILED), status train/logs/b2y_score_status.json,
log train/logs/b2y_score.log; results train/out/b2y_score/<cell>.json and summary.json.
"""
import argparse
import hashlib
import json
import os
import statistics
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
EFF = HERE.parent
sys.path.insert(0, str(HERE))

CONTRACT = EFF / "TRAIN-CONTRACT.json"
STAGE = "B2Y"
OUT = HERE / "out" / "b2y_score"
SUMMARY = OUT / "summary.json"
FROZEN = OUT / "contract_frozen.json"
HB = HERE / "logs" / "b2y_score_heartbeat.txt"
STATUS = HERE / "logs" / "b2y_score_status.json"
MIRROR = "code/flight-train-mirror/robotics/microduck-sim/extensions/flight-20261110"  # under $HOME on the Mac mini
LOCK = Path.home() / ".flight-mirror-sim.lock"
OVERLAY = (HERE / "../../../microduck_rl/cmu/whole/runtime-overlay").resolve()
NONE = str(HERE / "manifests/flightpack-none.json")

POL = {"walk61": OVERLAY / "models", "t2b": HERE / "ckpt/ref_t2b", "t1": HERE / "ckpt/ref_t1",
       "ft3": OVERLAY / "models-ft3-it999"}
# label: (policy, neck pitch or None, vx, seed0, in the pass); the contract's cells, in its order
CELLS = {"walk61_s5000": ("walk61", None, 0.25, 5000, True),
         "walk61_s6000": ("walk61", None, 0.25, 6000, True),
         "t2b_head": ("t2b", None, 0.25, 5000, True),
         "t2b_neck": ("t2b", -0.4, 0.25, 5000, True),
         "t1_neck_vx010": ("t1", -0.4, 0.10, 5000, True),
         "t1_head": ("t1", None, 0.25, 5000, False),
         "ft3_head": ("ft3", None, 0.25, 5000, False)}
COND = {"gain400": ["--kp-rl", "400"], "nominal": []}


def _kp_robot():
    """KP_RL of the robot's walk mode, from CURRENT-STATE.json walking_policy (as b1_rescore.py)"""
    import re
    st = json.loads((HERE / "../../../CURRENT-STATE.json").read_text())
    m = re.search(r"KP_RL (\d+)", json.dumps(st["facts"]["walking_policy"]))
    assert m, "CURRENT-STATE.json walking_policy names no KP_RL"
    return int(m.group(1))


KP_ROBOT = _kp_robot()
KP_COND = {"gain400": 400, "nominal": KP_ROBOT}
SEEDS = 60
WIN0, WIN1, MIN_UP = 2.0, 17.0, 1.5     # walk window (s) and the least upright time in it that gives a count
JUMP = 0.5                              # rad, the probe's action_jumps threshold
FALL_WINDOW = 6.0                       # b0_yardstick WINDOW["walk"]: falls in the first 4 s of the walk command
OLD_LINE = 3.0                          # B2's nominal walking jump line, reported against
EP_END = 20.0
WORKERS = 7
CHUNK_CELLS = 4                         # cell-condition pairs per chunk: 240 episodes, about 4 min at 7 workers
WAIT_H = 6
RULE_QUOTES = {  # verbatim pieces of the B2Y block; every one must be found or nothing runs
    ("cells", "episode"): ["b0_yardstick.py's walk episode (2 s stand, 15 s walk command, 3 s zero command), no pack, "
                           "60 episodes per cell, conditions gain400 (--kp-rl 400) and nominal",
                           "brain_sim_check.py --neck-pitch"],
    ("cells", "cells"): ["walk61 (deployed set), default head, vx 0.25, seeds 5000 to 5059",
                         "walk61 (deployed set), default head, vx 0.25, seeds 6000 to 6059",
                         "t2b (ckpt/ref_t2b), default head, vx 0.25, seeds 5000 to 5059",
                         "t2b, neck pitch -0.4, vx 0.25, seeds 5000 to 5059",
                         "t1 (ckpt/ref_t1), neck pitch -0.4, vx 0.10, seeds 5000 to 5059",
                         "reported only: t1 default head vx 0.25; ft3 (runtime-overlay/models-ft3-it999) default head vx 0.25"],
    ("cells", "count"): ["ticks from 2.0 s to 17.0 s of an episode (or to the fall) where the largest action change exceeds "
                         "0.5 rad, per 10 s of upright time inside that window", "less than 1.5 s upright in the window gives no count",
                         "Median over the episodes with a count", "The old whole-episode count is reported beside it"],
    ("pass", "metric"): ["median walk-window jumps per 10 s in the gain400 cell",
                         "L = max(1.5 x W, W + 2) with W = walk61's median over its 120 episodes"],
    ("pass", "threshold"): ["(a) t2b default head at most L", "(b) t2b with neck -0.4 above L",
                            "(c) t1 at 0.10 m/s with neck -0.4 above L",
                            "(d) walk61's two 60-episode medians differ by less than 0.5 x W", "All four."],
}


def sha16(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()[:16]


def now():
    return time.strftime("%Y-%m-%dT%H:%M:%S")


def hb(msg):
    HB.parent.mkdir(parents=True, exist_ok=True)
    with open(HB, "a") as f:
        f.write(now() + " " + msg + "\n")


def status_write(**kw):
    st = json.loads(STATUS.read_text()) if STATUS.is_file() else {}
    st.update(kw, updated=now())
    STATUS.parent.mkdir(parents=True, exist_ok=True)
    STATUS.write_text(json.dumps(st, indent=1))


# --------------------------------------------------------------------------------------------- contract assertion
def block():
    c = json.loads(CONTRACT.read_text())
    for line in c["lines"]:
        for s in line.get("stages", []):
            if s.get("id") == STAGE:
                return s, sha16(CONTRACT)
    sys.exit(f"{CONTRACT}: no stage {STAGE}")


def assert_contract(s, need_open):
    bad = []
    for (a, b), quotes in RULE_QUOTES.items():
        text = json.dumps(s[a][b], ensure_ascii=False) if not isinstance(s[a][b], str) else s[a][b]
        bad += [f"{a}.{b}: {q!r}" for q in quotes if q not in text]
    if s["budget"].get("usd") != 0 or s["budget"].get("gpu_hours") != 0:
        bad.append(f"budget {s['budget']} is not 0 USD and 0 GPU hours")
    att = s.get("attempts", [])
    if len(att) > s["budget"]["max_attempts"]:
        bad.append(f"{len(att)} attempts, more than {s['budget']['max_attempts']}")
    if need_open:
        if s.get("status") != "running" or not att or att[-1].get("verdict") != "running":
            bad.append(f"no open attempt (status {s.get('status')}, attempts {len(att)})")
        elif not any("b2y_score" in m for m in att[-1].get("launch_match", [])):
            bad.append("the open attempt's launch_match does not name b2y_score")
    if bad:
        print("REFUSED: the contract's B2Y block does not say what this script runs:\n  " + "\n  ".join(bad), file=sys.stderr)
        sys.exit(2)
    return dict(attempt_n=len(att), attempt_verdict=att[-1].get("verdict") if att else None,
                max_attempts=s["budget"]["max_attempts"])


def freeze_contract():
    s, h = block()
    info = assert_contract(s, need_open=True)
    OUT.mkdir(parents=True, exist_ok=True)
    FROZEN.write_text(json.dumps(dict(source="TRAIN-CONTRACT.json", sha256_16=h, frozen=now(), stage=s), indent=1, ensure_ascii=False))
    return info, h


def frozen_contract():
    """on the mini: the block the MacBook checked, checked again here"""
    if CONTRACT.is_file():
        s, h = block()
    else:
        f = json.loads(FROZEN.read_text())
        s, h = f["stage"], f["sha256_16"]
    return assert_contract(s, need_open=True), h


# ------------------------------------------------------------------------------------------------------ episodes
def model_files():
    return {p: {f: sha16(d / f) for f in ("walk61.onnx", "stand61.onnx")} for p, d in POL.items()}


def neck_default(models):
    """the brain's default neck_pitch (absolute model rad) from the walk file's metadata, as ts3_jump_where.default_pose"""
    import onnxruntime as ort
    for p in (Path(models) / "walk61.onnx", OVERLAY / "models/walk61.onnx"):
        meta = ort.InferenceSession(str(p), providers=["CPUExecutionProvider"]).get_modelmeta().custom_metadata_map
        if "joint_names" in meta:
            return dict(zip(meta["joint_names"].split(","), [float(v) for v in meta["default_joint_pos"].split(",")]))["neck_pitch"]
    raise RuntimeError("no default pose metadata")


def extra_for(cond, neck, vx, log):
    return list(COND[cond]) + ["--vx", str(vx)] + ([] if neck is None else ["--neck-pitch", str(neck)]) + ["--tick-log", log]


def count(rows, fell_at):
    """(whole-log recount, walk-window jumps, upright seconds in the window) from the tick rows"""
    prev, whole, win = None, 0, 0
    end = WIN1 if fell_at is None else min(WIN1, fell_at)
    for r in rows:
        a = r.get("action")
        if a is None:
            continue
        if prev is not None and max(abs(x - y) for x, y in zip(a, prev)) > JUMP:
            whole += 1
            if WIN0 <= r["t"] < WIN1 and (fell_at is None or r["t"] <= fell_at):
                win += 1
        prev = a
    return whole, win, max(0.0, end - WIN0)


def one(job):
    label, cond, models, neck, vx, seed = job
    for k in ("FLIGHT_THRUST", "FLIGHT_GYRO_NOISE_DQ"):  # as b0_yardstick.one: no thrust, no gyro noise
        os.environ.pop(k, None)
    import flight_eval as fe
    log = f"/tmp/b2y_{os.getpid()}_{label}_{cond}_{seed}.jsonl"
    t0 = time.time()
    # brain_sim_check sets walk_brain.KP_RL only when --kp-rl is given and never puts it back, so a reused worker
    # process kept 400 into a nominal episode (2026-11-21, walk61_s5000 nominal read exactly as gain400): put the
    # robot's gain back before every episode and assert the gain the episode ran at
    wb = sys.modules.get("walk_brain")
    found = None if wb is None else int(wb.KP_RL)
    if wb is not None:
        wb.KP_RL = KP_ROBOT
    r = fe.episode((models, NONE, "walk", seed, 0.0, 8.0, False, extra_for(cond, neck, vx, log)))
    kp = int(sys.modules["walk_brain"].KP_RL)
    assert kp == KP_COND[cond], f"{label} {cond} seed {seed}: ran at walk gain {kp}, not {KP_COND[cond]}"
    bsc = sys.modules["brain_sim_check"]  # the probe opens its tick log in main() and never closes it: flush the tail
    if bsc.tick_log is not None:
        bsc.tick_log.close()
        bsc.tick_log = None
    rows = [json.loads(x) for x in open(log)]
    os.remove(log)
    whole, win, up = count(rows, r["fell_at"])
    assert whole == r["action_jumps"], f"{label} {cond} seed {seed}: log recount {whole} != probe action_jumps {r['action_jumps']}"
    e = {k: r.get(k) for k in ("seed", "fell_at", "fall_dir", "max_tilt", "speed", "action_jumps")}
    e.update(kp_rl=kp, kp_rl_found_on_entry=found, whole_per10=round(r["action_jumps"] / max(r["fell_at"] if r["fell_at"] is not None else EP_END, 0.5) * 10, 1),
             win_jumps=win, win_upright_s=round(up, 3), win_per10=round(win / up * 10, 2) if up >= MIN_UP else None,
             secs=round(time.time() - t0, 2))
    if neck is not None:  # the brain's filtered head command (deltas from the default), absolute neck from 2.5 s to 17 s
        import walk_brain as wb
        k = list(wb.HEAD_JOINTS).index("neck_pitch")
        d0 = neck_default(models)
        v = [d0 + x["head_cmd"][k] for x in rows if x.get("head_cmd") and 2.5 <= x["t"] < WIN1]
        e["neck_cmd_abs"] = [round(min(v), 3), round(statistics.median(v), 3), round(max(v), 3)] if v else None
    return label, cond, e


# --------------------------------------------------------------------------------------------------- cells, summary
def pairs():
    """(label, cond) in run order: the pass cells at gain400 first"""
    order = [(lb, "gain400") for lb, c in CELLS.items() if c[4]] + [(lb, "gain400") for lb, c in CELLS.items() if not c[4]]
    return order + [(lb, "nominal") for lb in CELLS]


def chunks():
    p = pairs()
    return [p[i:i + CHUNK_CELLS] for i in range(0, len(p), CHUNK_CELLS)]


def key(label, cond, files):
    pol, neck, vx, s0, _ = CELLS[label]
    return dict(cell=label, cond=cond, policy=pol, files=files[pol], neck_pitch=neck, vx=vx, seeds=[s0, SEEDS], flags=extra_for(cond, neck, vx, "<log>"))


def q(v, p):
    import numpy as np
    return round(float(np.percentile(v, p)), 2)


def summarise(label, cond, eps):
    eps = sorted(eps, key=lambda e: e["seed"])
    wins = [e["win_per10"] for e in eps if e["win_per10"] is not None]
    old = sorted(e["whole_per10"] for e in eps)
    sp = [e["speed"] for e in eps if e["speed"] is not None and e["fell_at"] is None]
    falls = sorted(e["fell_at"] for e in eps if e["fell_at"] is not None)
    s = dict(cell=label, cond=cond, episodes=len(eps), seed0=eps[0]["seed"],
             walk_window_jumps_per_10s=dict(median=round(statistics.median(wins), 2) if wins else None,
                                            quartiles=[q(wins, 25), q(wins, 75)] if wins else None, n_with_count=len(wins)),
             whole_episode_jumps_per_10s=dict(median=old[len(old) // 2], quartiles=[old[len(old) // 4], old[(3 * len(old)) // 4]],
                                              n=len(old)),
             falls_in_window=sum(1 for f in falls if f <= FALL_WINDOW), falls_whole_episode=len(falls), fall_times=falls,
             falls_in_walk_command=sum(1 for f in falls if WIN0 <= f < WIN1),
             speed_mean_upright=round(sum(sp) / len(sp), 4) if sp else None)
    nk = [e["neck_cmd_abs"] for e in eps if e.get("neck_cmd_abs")]
    if nk:
        s["neck_cmd_abs_min_median_max"] = [min(x[0] for x in nk), round(statistics.median(x[1] for x in nk), 3), max(x[2] for x in nk)]
    return s


def load():
    summ, eps = {}, {}
    for lb, cond in pairs():
        f = OUT / f"{lb}__{cond}.json"
        if f.is_file():
            d = json.loads(f.read_text())
            summ[(lb, cond)], eps[(lb, cond)] = d["summary"], d["episodes"]
    return summ, eps


def verdict():
    summ, eps = load()
    missing = [f"{lb} {c}" for lb, c in pairs() if (lb, c) not in summ]
    out = dict(stage=STAGE, written=now(), model_files_sha256_16=model_files(), conditions=COND,
               episode="flight_eval.episode, case walk: stand mode to 0.3 s, zero command to 2.0 s, command 2.0 to 17.0 s, "
                       "zero command to 20.0 s; neck command (neck cells) from 2.0 s to 20.0 s",
               count=dict(walk_window=f"jumps (> {JUMP} rad on any action) on ticks {WIN0} s <= t < {WIN1} s and t <= fell_at, "
                                      f"per 10 s of upright time in that window; no count under {MIN_UP} s upright; median "
                                      "statistics.median over the episodes with a count",
                          whole_episode="b0_yardstick.summarise: action_jumps / max(fell_at or 20.0, 0.5) x 10, median sorted[n // 2]"),
               cells={f"{lb}__{c}": summ[(lb, c)] for lb, c in pairs() if (lb, c) in summ}, missing=missing)
    if missing:
        out["stage_verdict"] = dict(verdict="INCOMPLETE", missing=missing)
        SUMMARY.write_text(json.dumps(out, indent=1, default=str))
        return out
    med = lambda lb: summ[(lb, "gain400")]["walk_window_jumps_per_10s"]["median"]  # noqa: E731
    w120 = [e["win_per10"] for lb in ("walk61_s5000", "walk61_s6000") for e in eps[(lb, "gain400")] if e["win_per10"] is not None]
    W = round(statistics.median(w120), 2)
    L = round(max(1.5 * W, W + 2), 2)
    gap = round(abs(med("walk61_s5000") - med("walk61_s6000")), 2)
    lines = {"a": dict(text="t2b default head at most L", value=med("t2b_head"), limit=L, met=med("t2b_head") <= L),
             "b": dict(text="t2b with neck -0.4 above L", value=med("t2b_neck"), limit=L, met=med("t2b_neck") > L),
             "c": dict(text="t1 at 0.10 m/s with neck -0.4 above L", value=med("t1_neck_vx010"), limit=L, met=med("t1_neck_vx010") > L),
             "d": dict(text="walk61's two 60-episode medians differ by less than 0.5 x W", value=gap, limit=round(0.5 * W, 2),
                       medians=[med("walk61_s5000"), med("walk61_s6000")], met=gap < 0.5 * W)}
    ok = all(v["met"] for v in lines.values())
    out["W"], out["W_episodes_with_count"], out["L"] = W, len(w120), L
    out["lines"] = lines
    out["stage_verdict"] = dict(verdict="PASS" if ok else "FAIL", missed=[k for k, v in lines.items() if not v["met"]])
    ref = [summ[(lb, "gain400")]["falls_in_window"] for lb in ("walk61_s5000", "walk61_s6000")]
    sp = [summ[(lb, "nominal")]["speed_mean_upright"] for lb in ("walk61_s5000", "walk61_s6000")]
    out["reference_check"] = dict(  # HANDOVER.md section 4, "the measure itself is in doubt"
        walk61_gain400_window_falls=ref, limit=6, walk61_nominal_speed=sp, speed_ref=0.089, speed_band="+-30 %",
        holds=all(f <= 6 for f in ref) and all(s is not None and abs(s - 0.089) <= 0.3 * 0.089 for s in sp))
    out["reported"] = dict(
        robot_did_not_fall_in={c: {k: summ[(c, cond)][k] for k in ("falls_in_window", "falls_in_walk_command", "falls_whole_episode")}
                               for c in ("t2b_head", "t2b_neck", "t1_neck_vx010") for cond in ("gain400",)},
        nominal_against_old_3_0_line={lb: dict(walk_window=summ[(lb, "nominal")]["walk_window_jumps_per_10s"]["median"],
                                               whole_episode=summ[(lb, "nominal")]["whole_episode_jumps_per_10s"]["median"],
                                               within_3_0=summ[(lb, "nominal")]["whole_episode_jumps_per_10s"]["median"] <= OLD_LINE)
                                      for lb in CELLS})
    SUMMARY.write_text(json.dumps(out, indent=1, default=str))
    return out


# ------------------------------------------------------------------------------------------------- Mac mini: run
def run_chunk(k):
    from concurrent.futures import ProcessPoolExecutor
    frozen_contract()
    ch = chunks()
    assert 1 <= k <= len(ch), f"chunk {k} of {len(ch)}"
    files = model_files()
    OUT.mkdir(parents=True, exist_ok=True)
    todo = []
    for lb, cond in ch[k - 1]:
        kk = key(lb, cond, files)
        try:
            old = json.loads((OUT / f"{lb}__{cond}.json").read_text())
            s0 = CELLS[lb][3]
            if old["key"] == json.loads(json.dumps(kk)) and sorted(e["seed"] for e in old["episodes"]) == list(range(s0, s0 + SEEDS)):
                continue
        except (OSError, ValueError, KeyError, TypeError):
            pass
        todo.append((lb, cond, kk))
    hb(f"START chunk {k}/{len(ch)} pid {os.getpid()}: {len(todo)} of {len(ch[k - 1])} cells to run, {WORKERS} workers")
    jobs = [(lb, cond, str(POL[CELLS[lb][0]]), CELLS[lb][1], CELLS[lb][2], s)
            for lb, cond, _ in todo for s in range(CELLS[lb][3], CELLS[lb][3] + SEEDS)]
    got = {(lb, cond): [] for lb, cond, _ in todo}
    keys = {(lb, cond): kk for lb, cond, kk in todo}
    t0 = time.time()
    with ProcessPoolExecutor(WORKERS) as ex:
        for lb, cond, e in ex.map(one, jobs):
            got[(lb, cond)].append(e)
            if len(got[(lb, cond)]) < SEEDS:
                continue
            s = summarise(lb, cond, got[(lb, cond)])
            (OUT / f"{lb}__{cond}.json").write_text(json.dumps(dict(key=keys[(lb, cond)], summary=s, episodes=got[(lb, cond)]),
                                                               indent=1, default=str))
            ww, wo = s["walk_window_jumps_per_10s"], s["whole_episode_jumps_per_10s"]
            hb(f"{lb} {cond}: walk-window jumps/10 s median {ww['median']} quartiles {ww['quartiles']} (n {ww['n_with_count']}); "
               f"whole episode {wo['median']}; window falls {s['falls_in_window']}, whole {s['falls_whole_episode']}; "
               f"speed {s['speed_mean_upright']}; {time.time() - t0:.0f} s")
    wall = time.time() - t0
    hb(f"END chunk {k}/{len(ch)}: {len(todo)} cells in {wall:.0f} s" + (" (OVER 10 MIN)" if wall > 600 else ""))


def lock_holder():
    try:
        h = int(LOCK.read_text().strip())
        os.kill(h, 0)
        return h
    except (OSError, ValueError):
        return None


def drive():
    status_write(stage="chain starting", started=now(), state="RUNNING", last_exit=None, pid=os.getpid())
    hb(f"DRIVE chain pid {os.getpid()}")
    try:
        frozen_contract()
        n = len(chunks())
        for k in range(1, n + 1):
            for attempt in range(1, 4):
                t0 = time.time()
                while lock_holder() is not None:  # another job of the mirror: wait without taking anything
                    if time.time() - t0 > WAIT_H * 3600:
                        raise RuntimeError(f"the mirror's lock was held by pid {lock_holder()} for {WAIT_H} h")
                    time.sleep(60)
                status_write(stage="cells", chunk=f"{k}/{n}", state="RUNNING")
                rc = subprocess.run(["zsh", str(HERE / "mini_lock.sh"), "run", sys.executable, str(Path(__file__).resolve()),
                                     "_run", str(k)], cwd=EFF).returncode
                status_write(stage="cells", chunk=f"{k}/{n}", last_exit=rc, state="RUNNING")
                if rc not in (3, 4):  # 3: lock not taken in 90 min, 4: machine loaded; both start nothing
                    break
                hb(f"chunk {k}/{n}: mini_lock.sh exit {rc} (nothing started), retry {attempt} of 3 in 5 min")
                time.sleep(300)
            if rc:
                raise RuntimeError(f"chunk {k}/{n} exited {rc}")
        v = verdict()
        sv = v["stage_verdict"]
        hb(f"VERDICT {sv['verdict']} (missed {sv.get('missed')}): W {v.get('W')} L {v.get('L')}; "
           + "; ".join(f"({k}) {x['value']} vs {x['limit']} {'met' if x['met'] else 'MISSED'}" for k, x in v.get("lines", {}).items())
           + f"; reference check holds {v.get('reference_check', {}).get('holds')}")
        status_write(stage="chain", state="DONE", last_exit=0, result=str(SUMMARY.relative_to(HERE)), verdict=sv["verdict"])
        hb("DONE chain")
    except BaseException as e:
        status_write(stage="chain", state="FAILED", error=f"{type(e).__name__}: {e}")
        hb(f"FAILED chain: {type(e).__name__}: {e}")
        raise


def check():
    """HANDOVER.md 0.2: (1) 3 episodes of walk61 gain400 seeds 5000-5002: the whole-episode count equals what
    b0_yardstick.py's code gives for the same episodes, and the walk-window jumps are at most the whole-episode total;
    (2) 1 episode of the t2b neck cell: the logged neck command reads -0.4."""
    _argv, sys.argv = sys.argv, sys.argv[:1] + ["workers=1"]  # b0_yardstick parses key=value argv at import
    import b0_yardstick as b0
    sys.argv = _argv
    rep, ok = [], True
    for s in (5000, 5001, 5002):
        _, _, e = one(("walk61_s5000", "gain400", str(POL["walk61"]), None, 0.25, s))
        _, r0 = b0.one(("ref", b0.POL["deployed"][0], "walk", b0.COND["gain400"][0], b0.COND["gain400"][1], s))
        b0_per = round(r0["action_jumps"] / max(r0["fell_at"] if r0["fell_at"] is not None else 20.0, 0.5) * 10, 1)
        same = (e["action_jumps"], e["fell_at"], e["whole_per10"]) == (r0["action_jumps"], r0["fell_at"], b0_per)
        le = e["win_jumps"] <= e["action_jumps"]
        ok &= same and le
        rep.append(f"seed {s}: b2y whole {e['action_jumps']} jumps ({e['whole_per10']}/10 s, fell {e['fell_at']}) vs b0 "
                   f"{r0['action_jumps']} ({b0_per}/10 s, fell {r0['fell_at']}) equal {same}; walk-window {e['win_jumps']} jumps "
                   f"in {e['win_upright_s']} s ({e['win_per10']}/10 s) <= whole {le}")
    _, _, e = one(("t2b_neck", "gain400", str(POL["t2b"]), -0.4, 0.25, 5000))
    nk = e.get("neck_cmd_abs")
    neck_ok = nk is not None and abs(nk[1] - (-0.4)) < 0.01 and abs(nk[0] - (-0.4)) < 0.02 and abs(nk[2] - (-0.4)) < 0.02
    ok &= neck_ok
    rep.append(f"t2b neck seed 5000: logged absolute neck command (min, median, max from 2.5 s) {nk}, reads -0.4 {neck_ok}; "
               f"walk-window {e['win_per10']}/10 s, whole {e['whole_per10']}, fell {e['fell_at']}")
    for x in rep:
        print("[check]", x, flush=True)
    print("[check]", "PASS" if ok else "FAIL", flush=True)
    sys.exit(0 if ok else 1)


# ------------------------------------------------------------------------------------------- MacBook: launch, status
def ssh(cmd, timeout=120):
    return subprocess.run(["ssh", "-o", "ConnectTimeout=15", "-o", "ServerAliveInterval=15", "mac-mini", cmd],
                          capture_output=True, text=True, timeout=timeout)


def launch(dry):
    s, h = block()
    info = assert_contract(s, need_open=not dry)
    if not dry:
        freeze_contract()
    ch = chunks()
    print(f"contract {CONTRACT} sha256 {h}: cells, count and lines match (attempt {info['attempt_n']}, {info['attempt_verdict']}, "
          f"at most {info['max_attempts']})")
    print(f"policies: " + ", ".join(f"{p} {d}" for p, d in POL.items()))
    for lb, (pol, neck, vx, s0, inpass) in CELLS.items():
        print(f"  {lb}: {pol}, neck {neck if neck is not None else 'default'}, vx {vx}, seeds {s0} to {s0 + SEEDS - 1}"
              + ("" if inpass else " (reported only)"))
    print(f"{len(pairs())} cell-condition pairs x {SEEDS} = {len(pairs()) * SEEDS} episodes in {len(ch)} chunks of at most "
          f"{CHUNK_CELLS} pairs; {WORKERS} workers; outputs {OUT}")
    remote = f"~/{MIRROR}"
    sh_cmd = "nohup zsh train/b2y_score.sh chain > /dev/null 2>&1 < /dev/null & echo $!"
    cmds = [f"zsh {HERE / 'mini.sh'} push", f"ssh mac-mini 'cd {remote} && {sh_cmd}'", "ssh mac-mini 'ps -o ppid= -p <pid>'   (must be 1)"]
    if dry:
        print("[dry] would run:\n  " + "\n  ".join(cmds))
        print(f"[dry] heartbeat on the mini: {remote}/{HB.relative_to(EFF)}, status {remote}/{STATUS.relative_to(EFF)}")
        return
    r = subprocess.run(["zsh", str(HERE / "mini.sh"), "push"], capture_output=True, text=True)
    if r.returncode:
        sys.exit(f"mini.sh push failed: {r.stderr[-800:]}")
    r = ssh(f"cd {remote} && {sh_cmd}")
    pid = r.stdout.strip().splitlines()[-1] if r.stdout.strip() else ""
    assert pid.isdigit(), f"no pid from the mini: {r.stdout!r} {r.stderr!r}"
    time.sleep(3)
    pp = ssh(f"ps -o ppid= -p {pid}").stdout.strip()
    print(f"started chain on the mac mini: pid {pid}, parent {pp or 'gone'}" + ("" if pp == "1" else "  (EXPECTED PARENT 1)"))
    print(f"heartbeat: mac-mini:{remote}/{HB.relative_to(EFF)}; status: mac-mini:{remote}/{STATUS.relative_to(EFF)}")


def status():
    remote = f"~/{MIRROR}"
    r = ssh(f"cat {remote}/{STATUS.relative_to(EFF)}; echo ===; tail -n 1 {remote}/{HB.relative_to(EFF)}")
    js, _, last = r.stdout.partition("===")
    try:
        s = json.loads(js)
    except ValueError:
        print(f"no status file on the mini ({r.stderr.strip() or 'empty'})")
        return
    print(f"B2Y {s.get('state')}: stage {s.get('stage')} chunk {s.get('chunk', '-')}, started {s.get('started')}, updated "
          f"{s.get('updated')}, last exit {s.get('last_exit')}" + (f", verdict {s['verdict']}" if s.get("verdict") else "")
          + (f", error {s['error']}" if s.get("error") else "") + f" | last heartbeat: {last.strip()[:240]}")


def pull():
    OUT.mkdir(parents=True, exist_ok=True)
    r = subprocess.run(["rsync", "-a", f"mac-mini:{MIRROR}/{OUT.relative_to(EFF)}/", f"{OUT}/"], capture_output=True, text=True)
    print(r.stdout, r.stderr, f"exit {r.returncode}; {OUT}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=["chain", "status", "pull", "_check", "_drive", "_run", "_verdict"])
    ap.add_argument("args", nargs="*")
    ap.add_argument("--dry", action="store_true", help="print the plan; no ssh job, no simulation")
    a = ap.parse_args()
    if a.cmd == "chain":
        launch(a.dry)
    elif a.cmd == "status":
        status()
    elif a.cmd == "pull":
        pull()
    elif a.cmd == "_check":
        check()
    elif a.cmd == "_drive":
        drive()
    elif a.cmd == "_run":
        try:
            run_chunk(int(a.args[0]))
        except Exception as e:
            hb(f"FAILED chunk {a.args}: {type(e).__name__}: {e}")
            raise
    else:
        v = verdict()
        print(json.dumps(v.get("stage_verdict")), v.get("W"), v.get("L"))


if __name__ == "__main__":
    main()
