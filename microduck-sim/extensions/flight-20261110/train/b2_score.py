"""Stage B2 of ../TRAIN-CONTRACT.json: the scoring wrapper for the two arms of attempt 1. Its output decides whether
the stage passes or is killed. Nothing here trains; every number of the rule is the contract's and is checked against
the contract text before anything runs (assert_contract; a mismatch exits 2).

MacBook (run from the flight folder):
  python3 train/b2_score.py fetch  [--dry]   Kaggle status + download of the paired kernel (kaggle_flight.py status /
                                             fetch b2a-fq2-gain), every model_<N>.pt (N > 0) of each arm converted with
                                             ckpt2onnx.py into train/ckpt/b2a_<N>/ and b2b_<N>/ (walk61.onnx = stand61.onnx),
                                             sha256 prefixes listed, train/out/b2_score/saves.json; exit 1 if an arm has no save
  python3 train/b2_score.py screen [--dry]   step 1, detached on the Mac mini (push, nohup zsh train/b2_score.sh screen)
  python3 train/b2_score.py final  [--dry]   step 2, same (needs screen.json on the mini)
  python3 train/b2_score.py chain  [--dry]   step 1 then step 2 in one detached script on the Mac mini, no agent turn between
  python3 train/b2_score.py status           one line from the mini's status file
  python3 train/b2_score.py pull             copy train/out/b2_score/ back from the mini
Mac mini (started by b2_score.sh, never by hand): _drive <screen|final|chain>, _run <screen|final> <chunk>, _select, _verdict.

The rule (TRAIN-CONTRACT.json, stage B2, pass.metric, quoted in RULE_QUOTES and checked word for word):
  step 1 screen  every save of the arm (every model_<N>.pt, N > 0, the kernel wrote: 125, 250, ..., 875 and the last
                 one, 999 for a 1000-iteration run), 10 episodes per cell on seeds 3000 to 3009 in the six gain400
                 with-pack cells; the save with the fewest window falls (counted with the floor below) summed over those six cells goes on; a tie goes
                 to the earlier save (lower iteration), as the contract writes it.
  step 2 final   the chosen save of each arm, 60 episodes per cell on seeds 2000 to 2059 in the 12 with-pack cells
                 {load050, load075, pack} x {stand, walk} x {nominal, gain400}, beside walk61/stand61 ("deployed") in
                 the two no-pack nominal cells of the same run (the speed and jump references).
  screen floor   (amended before launch) a gain400 walking cell whose mean speed over all 10 episodes (fallen ones
                 included, a missing speed as 0) is below 0.03 m/s counts as 10 falls of 10 before the sums are compared.
  lines          (pass.threshold) at most 6 window falls of 60 in each of the 12 cells; pack_nominal_walk speed at least
                 0.6 x deployed none_nominal_walk speed of this run; mean speed over upright episodes at least 0.03 m/s in
                 each of the six walking cells (none upright fails it); median jumps per 10 s at most
                 max(1.5 x walk61, walk61 + 2) in the six nominal cells, each against deployed none_nominal_<same case>.
                 Stage PASS when arm A (b2a-fq2-gain) meets all three; arm B (b2b-uni5-pack) is reported beside it.
Cells, conditions, window, falls, speed, jumps, the episode and the feed are b1_rescore.py's (cell_specs, one,
summarise, jump_limit, FALL_MAX, SPEED_FRACTION, VERDICT seeds), the code b1k_rescore.py runs for its plain 61-input
row; the fall and jump lines are cross-checked against b1k_rescore.group_reading on the same results.

Job discipline on the mini: b2_score.sh waits while the mirror's lock is held, then runs _drive; each chunk is one
python job under train/mini_lock.sh run, sized to at most CHUNK_EPISODES episodes (about 5 min at the slowest recorded
plain-policy rate). Heartbeat train/logs/b2_score_heartbeat.txt (one line per cell and per chunk) and status file
train/logs/b2_score_status.json (stage, chunk, started, updated, last exit, RUNNING / DONE / FAILED), both rewritten
after every chunk. A restart keeps finished cell files of the same save, file hash, cell and seeds.
"""
import argparse
import hashlib
import json
import os
import re
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
EFF = HERE.parent
sys.path.insert(0, str(HERE))
_argv, sys.argv = sys.argv, sys.argv[:1]  # b1_rescore / b1k_rescore parse key=value argv at import; give them none
import b1_rescore as b1  # noqa: E402  cells, episode, summarise, lines: unchanged
import b1k_rescore as b1k  # noqa: E402  group_reading (cross-check of the fall and jump lines)
sys.argv = _argv

CONTRACT = EFF / "TRAIN-CONTRACT.json"
OUT = HERE / "out" / "b2_score"
FROZEN = OUT / "contract_b2.json"        # the B2 block as checked on the MacBook; the mirror has no TRAIN-CONTRACT.json
SAVES = OUT / "saves.json"
SCREEN = OUT / "screen.json"
SUMMARY = OUT / "summary.json"
HB = HERE / "logs" / "b2_score_heartbeat.txt"
STATUS = HERE / "logs" / "b2_score_status.json"
LOG = HERE / "logs" / "b2_score.log"
RL = (HERE / "../../../microduck_rl").resolve()
PY_RL = RL / ".venv/bin/python"
MIRROR = "code/flight-train-mirror/robotics/microduck-sim/extensions/flight-20261110"  # under $HOME on the Mac mini
LOCK = Path.home() / ".flight-mirror-sim.lock"

# ---- the rule, from the contract (assert_contract checks every value against the text) -----------------------------
STAGE = "B2"
KERNEL = "b2a-fq2-gain"                    # a paired kernel is named after its first run (kaggle_job.py)
ARMS = {"A": dict(run="b2a-fq2-gain", tag="b2a"), "B": dict(run="b2b-uni5-pack", tag="b2b")}
SAVE_INTERVAL, MAX_ITERS = 125, 1000
WITH_PACK = {"50 %": "load050", "75 %": "load075", "full pack": "pack"}
CASE_WORDS = {"standing": "stand", "walking": "walk"}
SCREEN_SEED0, SCREEN_SEEDS = 3000, 10     # "10 episodes per cell (seeds 3000 to 3009)"
FINAL_SEED0, FINAL_SEEDS = b1.VERDICT_SEED0, b1.VERDICT_SEEDS  # "60 episodes per cell (seeds 2000 to 2059)"
SCREEN_CELLS = [f"{WITH_PACK[w]}_gain400_{c}" for w in WITH_PACK for c in b1.CASES]
FINAL_CELLS = [f"{WITH_PACK[w]}_{cond}_{c}" for cond in b1.COND for w in WITH_PACK for c in b1.CASES]
REF_CELLS = [f"none_nominal_{c}" for c in b1.CASES]
SPEED_CELL = "pack_nominal_walk"
RULE_QUOTES = {  # verbatim pieces of the contract's B2 fields; every one must be found or nothing runs
    "pass.metric": [
        "one save per arm, chosen by a rule fixed here",
        "every save of the arm is screened on 10 episodes per cell (seeds 3000 to 3009) in the six gain400 with-pack cells",
        "a gain400 walking cell whose mean speed along the command over its 10 episodes (fallen episodes included) is "
        "below 0.03 m/s counts as 10 falls of 10",
        "the save with the fewest window falls counted this way goes on (ties: the earlier save)",
        "That save is scored on 60 episodes per cell (seeds 2000 to 2059) in the with-pack cells "
        "{50 %, 75 %, full pack} x {standing, walking} x {nominal, gain400}",
        "The policy is fed only its 61 inputs.",
    ],
    "pass.threshold": [
        "at most 6 window falls of 60 in each of the 12 cells",
        "full-pack nominal walking speed at least 0.6 of walk61's no-pack nominal speed in the same run",
        "mean walking speed over upright episodes at least 0.03 m/s in each of the six walking cells",
        "median jumps at most max(1.5 x walk61, walk61 + 2) in the six nominal cells, each held to walk61's no-pack "
        "nominal cell of the same case (the B1 rule, unchanged)",
        "The stage passes when arm A's save meets it; arm B meeting it alone is reported as a finding",
    ],
    "kill.condition": [
        "after 2 attempts no save of either arm has at most 6 window falls of 60 in every gain400 with-pack cell",
    ],
}
SCREEN_WALK_FLOOR = 0.03   # m/s, "below 0.03 m/s counts as 10 falls of 10" (pass.metric)
FINAL_WALK_FLOOR = 0.03    # m/s, "mean walking speed over upright episodes at least 0.03 m/s" (pass.threshold)
SELECTION_RULE = ("per save: window falls (b1_rescore.summarise falls_in_window) in the six gain400 with-pack cells, 10 "
                  "episodes each on seeds 3000 to 3009, except that a gain400 walking cell whose mean speed over all 10 "
                  "episodes (fallen ones included; a missing speed counts as 0) is below 0.03 m/s counts as 10 falls of 10; "
                  "the lowest counted sum goes on; equal sums: the lower iteration (contract: 'ties: the earlier save')")
WORKERS = 7                                 # b1k_rescore.py's default on the mini
CHUNK_EPISODES = 480                        # 480 x 4.34 s / 7 workers = 5.0 min at the slowest recorded plain rate
EP_SECS = (1.15, 4.34)                      # out/rescore_b1k/summary.json episode_secs_mean: fq2 falling at gain400 .. deployed standing
WAIT_H = 12


def sha16(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()[:16]


def now():
    return time.strftime("%Y-%m-%dT%H:%M:%S")


# --------------------------------------------------------------------------------------------- contract assertion
def b2_block():
    c = json.loads(CONTRACT.read_text())
    for line in c["lines"]:
        for s in line.get("stages", []):
            if s.get("id") == STAGE:
                return s, sha16(CONTRACT)
    sys.exit(f"{CONTRACT}: no stage {STAGE}")


def assert_contract(s):
    """every cell, seed, threshold and run name this script uses, against the contract's own words; exit 2 on a mismatch"""
    bad = []
    fields = {"pass.metric": s["pass"]["metric"], "pass.threshold": s["pass"]["threshold"], "kill.condition": s["kill"]["condition"]}
    for f, quotes in RULE_QUOTES.items():
        bad += [f"{f} no longer says: {q!r}" for q in quotes if q not in fields[f]]
    m = fields["pass.metric"]
    g = re.search(r"screened on (\d+) episodes per cell \(seeds (\d+) to (\d+)\)", m)
    if not g or (int(g[1]), int(g[2]), int(g[3])) != (SCREEN_SEEDS, SCREEN_SEED0, SCREEN_SEED0 + SCREEN_SEEDS - 1):
        bad.append(f"screen seeds in the contract {g and g.groups()} are not {SCREEN_SEEDS} from {SCREEN_SEED0}")
    g = re.search(r"scored on (\d+) episodes per cell \(seeds (\d+) to (\d+)\)", m)
    if not g or (int(g[1]), int(g[2]), int(g[3])) != (FINAL_SEEDS, FINAL_SEED0, FINAL_SEED0 + FINAL_SEEDS - 1):
        bad.append(f"final seeds in the contract {g and g.groups()} are not {FINAL_SEEDS} from {FINAL_SEED0}")
    g = re.search(r"\{([^}]*)\} x \{([^}]*)\} x \{([^}]*)\}", m)
    if not g:
        bad.append("the with-pack cell set {...} x {...} x {...} is not in pass.metric")
    else:
        loads, cases, conds = ([x.strip() for x in grp.split(",")] for grp in g.groups())
        if loads != list(WITH_PACK) or [CASE_WORDS.get(x) for x in cases] != list(b1.CASES) or conds != list(b1.COND):
            bad.append(f"cell set {loads} x {cases} x {conds} is not {list(WITH_PACK)} x {list(CASE_WORDS)} x {list(b1.COND)}")
        if len(loads) * len(cases) * len(conds) != 12 or len(FINAL_CELLS) != 12 or len(SCREEN_CELLS) != 6:
            bad.append("the contract's 12 cells / six gain400 cells do not match the cell lists")
    want_man = {"load050": "flightpack-load050.json", "load075": "flightpack-load075.json", "pack": "flightpack-nominal.json"}
    if {k: b1.LOADS[k] for k in want_man} != want_man:
        bad.append(f"b1_rescore.LOADS changed: {b1.LOADS}")
    if b1.COND.get("gain400") != ["--kp-rl", "400"] or b1.COND.get("nominal") != [] or b1.KP_ROBOT != 200:
        bad.append(f"b1_rescore conditions changed: {b1.COND}, robot gain {b1.KP_ROBOT}")
    t = fields["pass.threshold"]
    g = re.search(r"at most (\d+) window falls of (\d+) in each of the (\d+) cells", t)
    if not g or (int(g[1]), int(g[2]), int(g[3])) != (b1.FALL_MAX, FINAL_SEEDS, 12):
        bad.append(f"fall line {g and g.groups()} is not {b1.FALL_MAX} of {FINAL_SEEDS} in 12 cells")
    g = re.search(r"speed at least ([0-9.]+) of walk61", t)
    if not g or float(g[1]) != b1.SPEED_FRACTION:
        bad.append(f"speed fraction {g and g[1]} is not b1_rescore.SPEED_FRACTION {b1.SPEED_FRACTION}")
    g = re.search(r"max\(([0-9.]+) x walk61, walk61 \+ ([0-9.]+)\)", t)
    if not g or any(b1.jump_limit(x) != round(max(float(g[1]) * x, x + float(g[2])), 2) for x in (0.0, 1.0, 3.0, 4.0, 7.5, 19.0)):
        bad.append(f"jump line {g and g.groups()} is not b1_rescore.jump_limit")
    a = s["attempts"][-1]
    g = re.search(r"--run-name (\S+) --pair-run-name (\S+)", a["command"])
    if not g or (g[1], g[2]) != (ARMS["A"]["run"], ARMS["B"]["run"]):
        bad.append(f"run names in the attempt command {g and g.groups()} are not arm A {ARMS['A']['run']}, arm B {ARMS['B']['run']}")
    for f, val in (("pass.metric", SCREEN_WALK_FLOOR), ("pass.threshold", FINAL_WALK_FLOOR)):
        g = re.search(r"(?:below|at least) ([0-9.]+) m/s", fields[f])
        if not g or float(g[1]) != val:
            bad.append(f"{f}: walking floor {g and g[1]} m/s is not {val}")
    jobs = a["command"].split(" -- ")[1:]
    want = {"A": "--onnx /root/assets/init/fq2_1999.onnx", "B": "--onnx /root/assets/init/walk61.onnx"}
    if len(jobs) != 2:
        bad.append(f"the attempt command has {len(jobs)} job groups after --, not 2")
    else:
        for arm, job in zip(ARMS, jobs):
            for flag in (want[arm], "--delta universal5_pack", f"--max-iters {MAX_ITERS}", f"--save-interval {SAVE_INTERVAL}",
                         "--seed 1", "--track-grace 700"):
                if flag not in job:
                    bad.append(f"arm {arm} job of the attempt command does not say {flag!r}")
    # 2026-11-20 21:20: arm A changed before launch to arm B's delta from fq2 1999 (contract, attempts[0].pre_launch)
    if not s["arms"]["A_main"].startswith("delta universal5_pack") or "start fq2 iteration 1999" not in s["arms"]["A_main"] \
            or not s["arms"]["B_control"].startswith("delta universal5"):
        bad.append("arms.A_main / arms.B_control no longer name universal5_pack from fq2 1999 / universal5")
    if not any(re.search(p, "b2_score.py") for p in a.get("launch_match", [])):
        bad.append("no launch_match of the running attempt covers b2_score.py")
    if bad:
        print("CONTRACT MISMATCH, nothing runs:\n  " + "\n  ".join(bad), file=sys.stderr)
        sys.exit(2)
    return dict(attempt_n=a.get("n"), attempt_verdict=a.get("verdict"), max_attempts=s["budget"]["max_attempts"])


def freeze_contract():
    s, h = b2_block()
    info = assert_contract(s)
    OUT.mkdir(parents=True, exist_ok=True)
    FROZEN.write_text(json.dumps(dict(source="TRAIN-CONTRACT.json", sha256_16=h, frozen=now(), stage=s), indent=1, ensure_ascii=False))
    return info, h


def frozen_contract():
    """on the mini: the block the MacBook checked, checked again here"""
    if CONTRACT.is_file():
        s, h = b2_block()
    else:
        f = json.loads(FROZEN.read_text())
        s, h = f["stage"], f["sha256_16"]
    return assert_contract(s), h, s


# ------------------------------------------------------------------------------------------------------ fetch (MacBook)
def kaggle(cmd, *args):
    return subprocess.run([sys.executable, "cmu/finetune/flight/kaggle_flight.py", cmd, *args], cwd=RL, capture_output=True, text=True)


def fetch(dry):
    k_out = HERE / "kaggle/out" / KERNEL / "runs"
    if dry:
        print(f"[dry] cd {RL} && python3 cmu/finetune/flight/kaggle_flight.py status {KERNEL}")
        print(f"[dry] cd {RL} && python3 cmu/finetune/flight/kaggle_flight.py fetch {KERNEL}   -> {HERE / 'kaggle/out' / KERNEL}")
        for arm, a in ARMS.items():
            print(f"[dry] arm {arm}: {k_out / a['run']}/model_<N>.pt (N > 0) -> {PY_RL} ckpt2onnx.py -> train/ckpt/{a['tag']}_<N>/"
                  "{walk61,stand61}.onnx")
        print(f"[dry] writes {SAVES}")
        return
    st = kaggle("status", KERNEL)
    text = (st.stdout + st.stderr).strip()
    print(f"kaggle status {KERNEL}: {text}")
    if not re.search(r"COMPLETE|ERROR|CANCEL", text.upper()):
        sys.exit(f"kernel {KERNEL} is not finished ({text!r}): its saves are downloadable only after it ends")
    fr = kaggle("fetch", KERNEL)
    print(fr.stdout[-3000:], fr.stderr[-2000:])
    rec = dict(kernel=KERNEL, fetched=now(), kaggle_status=text, fetch_exit=fr.returncode, arms={})
    empty = []
    for arm, a in ARMS.items():
        src = k_out / a["run"]
        pts = sorted(src.glob("model_[0-9]*.pt"), key=lambda p: int(p.stem.split("_")[1])) if src.is_dir() else []
        saves = []
        for pt in pts:
            it = int(pt.stem.split("_")[1])
            if it == 0:
                continue  # the start weights, not a save of this training
            d = HERE / "ckpt" / f"{a['tag']}_{it}"
            d.mkdir(parents=True, exist_ok=True)
            r = subprocess.run([str(PY_RL), str(RL / "cmu/finetune/modal/ckpt2onnx.py"), str(pt), str(d / "walk61.onnx")],
                               capture_output=True, text=True)
            (d / "ckpt2onnx.log").write_text(r.stdout + r.stderr)
            if r.returncode:
                sys.exit(f"ckpt2onnx failed for {pt}: {r.stderr[-800:]}")
            (d / "stand61.onnx").write_bytes((d / "walk61.onnx").read_bytes())
            saves.append(dict(save=d.name, iteration=it, pt=str(pt.relative_to(HERE)), pt_sha256_16=sha16(pt),
                              onnx_sha256_16=sha16(d / "walk61.onnx"), checkpoint=f"train/ckpt/{d.name}"))
        rec["arms"][arm] = dict(run=a["run"], tag=a["tag"], source=str(src.relative_to(HERE)) if src.is_dir() else None, saves=saves)
        print(f"arm {arm} ({a['run']}): {len(saves)} saves" + ("" if len(saves) == MAX_ITERS // SAVE_INTERVAL else
                                                               f" (the contract expects {MAX_ITERS // SAVE_INTERVAL})"))
        for x in saves:
            print(f"  {x['save']:10s} pt {x['pt_sha256_16']}  onnx {x['onnx_sha256_16']}")
        if not saves:
            empty.append(f"arm {arm} ({a['run']}): no model_<N>.pt with N > 0 in {src}")
    OUT.mkdir(parents=True, exist_ok=True)
    SAVES.write_text(json.dumps(rec, indent=1))
    print(f"wrote {SAVES}")
    if fr.returncode:
        print(f"WARNING: kaggle_flight.py fetch exited {fr.returncode} (a job of the kernel reported a non-zero exit); "
              "the saves above are what it wrote", file=sys.stderr)
    if empty:
        sys.exit("NO SAVE: " + "; ".join(empty))


# ----------------------------------------------------------------------------------------------------------- plan
def saves_by_arm(allow_expected):
    if SAVES.is_file():
        r = json.loads(SAVES.read_text())
        return {arm: [(x["save"], x["onnx_sha256_16"]) for x in r["arms"][arm]["saves"]] for arm in ARMS}, "saves.json"
    if not allow_expected:
        sys.exit(f"{SAVES} is missing: run fetch first")
    its = [SAVE_INTERVAL * i for i in range(1, MAX_ITERS // SAVE_INTERVAL)] + [MAX_ITERS - 1]
    return {arm: [(f"{a['tag']}_{i}", None) for i in its] for arm, a in ARMS.items()}, "expected (not fetched yet)"


def iteration(save):
    return int(save.rsplit("_", 1)[1])


def chosen_saves(allow_placeholder):
    if SCREEN.is_file():
        s = json.loads(SCREEN.read_text())
        return {arm: (s["chosen"][arm]["save"], s["chosen"][arm]["onnx_sha256_16"]) for arm in ARMS}, "screen.json"
    if not allow_placeholder:
        sys.exit(f"{SCREEN} is missing: step 1 (screen) has not finished")
    return {arm: (f"<{ARMS[arm]['tag']} chosen by step 1>", None) for arm in ARMS}, "placeholder (step 1 not run)"


def cells_for(step, allow=False):
    """[(label, save, cell, seed0, seeds, sha)] in run order"""
    if step == "screen":
        by_arm, src = saves_by_arm(allow)
        rows = [(f"{s}__{c}", s, c, SCREEN_SEED0, SCREEN_SEEDS, h) for arm in ARMS for s, h in by_arm[arm] for c in SCREEN_CELLS]
        return rows, src
    ch, src = chosen_saves(allow)
    rows = [(f"{b1.REF}__{c}", b1.REF, c, FINAL_SEED0, FINAL_SEEDS, None) for c in REF_CELLS]
    for arm in ARMS:
        s, h = ch[arm]
        rows += [(f"{s}__{c}", s, c, FINAL_SEED0, FINAL_SEEDS, h) for c in FINAL_CELLS]
    return rows, src


def chunks(rows):
    out, cur, n = [], [], 0
    for r in rows:
        if cur and n + r[4] > CHUNK_EPISODES:
            out.append(cur)
            cur, n = [], 0
        cur.append(r)
        n += r[4]
    return out + ([cur] if cur else [])


def describe_plan(step, allow):
    rows, src = cells_for(step, allow)
    ch = chunks(rows)
    eps = sum(r[4] for r in rows)
    lines = [f"{step}: {len(rows)} cells, {eps} episodes, {len(ch)} chunks of at most {CHUNK_EPISODES} episodes, {WORKERS} workers; "
             f"policies from {src}; estimated {eps * EP_SECS[0] / WORKERS / 60:.0f} to {eps * EP_SECS[1] / WORKERS / 60:.0f} min"]
    for i, c in enumerate(ch):
        e = sum(r[4] for r in c)
        saves = sorted({r[1] for r in c}, key=lambda s: (s != b1.REF, s))
        lines.append(f"  chunk {i + 1}/{len(ch)}: {len(c)} cells, {e} episodes (~{e * EP_SECS[1] / WORKERS / 60:.1f} min max); "
                     f"seeds {c[0][3]}..{c[0][3] + c[0][4] - 1}; policies {saves}; cells {sorted({r[2] for r in c})}")
    return lines


# --------------------------------------------------------------------------------------------- mini: heartbeat, runs
def hb(msg):
    HB.parent.mkdir(parents=True, exist_ok=True)
    with open(HB, "a") as f:
        f.write(now() + " " + msg + "\n")


def status_write(**kw):
    st = json.loads(STATUS.read_text()) if STATUS.is_file() else {}
    st.update(kw, updated=now())
    STATUS.parent.mkdir(parents=True, exist_ok=True)
    STATUS.write_text(json.dumps(st, indent=1))


def check_policy(save, want):
    """the folder holds the fetched 61-input one-frame file in both slots, loadable by the unchanged runtime"""
    d = (b1.OVERLAY / "models") if save == b1.REF else HERE / "ckpt" / save
    rec = b1.describe(d)
    facts, ok, reason = b1.judge(rec)
    if save == b1.REF:
        assert rec["files"] == b1.REF_SHA, f"the deployed pair is not the files B0 ran: {rec['files']}"
    else:
        assert rec["files"] == {f: want for f in b1.FILES}, f"{save}: files {rec['files']} are not the fetched {want} in both slots"
    assert ok is True and not facts["recurrent"] and facts["gain_flag_col"] is None and facts["pack_flag_col"] is None \
        and facts["input_size"] == 61, f"{save}: {reason}"
    return str(d), rec["files"], reason


def cell_key(save, files, cell, seed0, seeds):
    C = b1.cell_specs()
    return dict(save=save, files=files, cell=cell, manifest=Path(C[cell]["manifest"]).name, flags=C[cell]["extra"],
                kp=b1.KP[C[cell]["cond"]], seeds=[seed0, seeds])


def run_chunk(step, k):
    from concurrent.futures import ProcessPoolExecutor
    frozen_contract()
    rows, _ = cells_for(step)
    ch = chunks(rows)
    assert 1 <= k <= len(ch), f"chunk {k} of {len(ch)}"
    C = b1.cell_specs()
    outdir = OUT / step
    outdir.mkdir(parents=True, exist_ok=True)
    pol = {}
    for _, save, _, _, _, h in ch[k - 1]:
        if save not in pol:
            pol[save] = check_policy(save, h)
    todo = []
    for label, save, cell, s0, n, _ in ch[k - 1]:
        key = cell_key(save, pol[save][1], cell, s0, n)
        try:
            old = json.loads((outdir / f"{label}.json").read_text())
            if old["key"] == json.loads(json.dumps(key)) and sorted(e["seed"] for e in old["episodes"]) == list(range(s0, s0 + n)):
                continue
        except (OSError, ValueError, KeyError, TypeError):
            pass
        todo.append((label, save, cell, s0, n, key))
    hb(f"START {step} chunk {k}/{len(ch)} pid {os.getpid()}: {len(todo)} of {len(ch[k - 1])} cells to run, {WORKERS} workers")
    jobs = [(label, pol[save][0], C[cell]["manifest"], C[cell]["case"], C[cell]["extra"], None, b1.KP[C[cell]["cond"]], seed)
            for label, save, cell, s0, n, _ in todo for seed in range(s0, s0 + n)]
    got = {t[0]: [] for t in todo}
    info = {t[0]: t for t in todo}
    t0 = time.time()
    with ProcessPoolExecutor(WORKERS) as ex:
        for label, e in ex.map(b1.one, jobs):
            got[label].append(e)
            _, save, cell, s0, n, key = info[label]
            if len(got[label]) < n:
                continue
            s = b1.summarise(label, got[label])
            (outdir / f"{label}.json").write_text(json.dumps(dict(key=key, summary=s, episodes=got[label]), indent=1, default=str))
            hb(f"{label}: window falls {s['falls_in_window']} of {n}; whole episode {s['falls_whole_episode']}; jumps/10 s median "
               f"{s['jumps_per_10s_median']}; speed {s['speed_mean_upright']}; walk gain {s['kp_rl']}; {time.time() - t0:.0f} s")
    wall = time.time() - t0
    hb(f"END {step} chunk {k}/{len(ch)}: {len(todo)} cells in {wall:.0f} s" + (" (OVER 10 MIN)" if wall > 600 else ""))


def load_cells(step, episodes=False):
    """(rows, {label: summary}) or with episodes=True (rows, {label: episode list})"""
    rows, _ = cells_for(step)
    res, missing = {}, []
    for label, save, cell, s0, n, _ in rows:
        p = OUT / step / f"{label}.json"
        if not p.is_file():
            missing.append(label)
            continue
        d = json.loads(p.read_text())
        assert d["key"]["seeds"] == [s0, n] and d["summary"]["seeds"] == n, f"{p}: seeds {d['key']['seeds']}"
        res[label] = d["episodes"] if episodes else d["summary"]
        if episodes:
            assert len(d["episodes"]) == n, f"{p}: {len(d['episodes'])} episodes, not {n}"
    assert not missing, f"{step}: cells missing {missing}"
    return rows, res


def select():
    info, h, _ = frozen_contract()
    rows, res = load_cells("screen")
    eps = load_cells("screen", episodes=True)[1]
    by_arm, _ = saves_by_arm(False)
    out = dict(stage=STAGE, contract_sha256_16=h, written=now(), rule=SELECTION_RULE, rule_quote=RULE_QUOTES["pass.metric"][1:4],
               walk_floor_m_s=SCREEN_WALK_FLOOR, cells=SCREEN_CELLS, seeds=[SCREEN_SEED0, SCREEN_SEED0 + SCREEN_SEEDS - 1],
               arms={}, chosen={})
    for arm in ARMS:
        table = []
        for save, sha in by_arm[arm]:
            per = {}
            for c in SCREEN_CELLS:
                label = f"{save}__{c}"
                raw = res[label]["falls_in_window"]
                walk = c.endswith("_walk")
                # mean speed along the command over all 10 episodes, fallen ones included, a missing value as 0
                sp_all = round(sum((e["speed"] or 0.0) for e in eps[label]) / len(eps[label]), 4) if walk else None
                floor = walk and sp_all < SCREEN_WALK_FLOOR
                per[c] = dict(raw_window_falls_of_10=raw, speed_mean_all_episodes=sp_all, walk_floor_applied=floor,
                              counted_falls_of_10=SCREEN_SEEDS if floor else raw)
            table.append(dict(save=save, iteration=iteration(save), onnx_sha256_16=sha, per_cell=per,
                              raw_window_falls_sum_of_60=sum(v["raw_window_falls_of_10"] for v in per.values()),
                              window_falls_sum_of_60=sum(v["counted_falls_of_10"] for v in per.values()),
                              walk_floor_applied_in=[c for c, v in per.items() if v["walk_floor_applied"]],
                              whole_episode_falls_sum=sum(res[f"{save}__{c}"]["falls_whole_episode"] for c in SCREEN_CELLS)))
        best = min(table, key=lambda r: (r["window_falls_sum_of_60"], r["iteration"]))
        ties = [r["save"] for r in table if r["window_falls_sum_of_60"] == best["window_falls_sum_of_60"]]
        out["arms"][arm] = dict(run=ARMS[arm]["run"], saves=table, lowest_sum=best["window_falls_sum_of_60"], saves_at_lowest_sum=ties,
                                tie_broken_to_earlier=len(ties) > 1)
        out["chosen"][arm] = dict(save=best["save"], iteration=best["iteration"], onnx_sha256_16=best["onnx_sha256_16"],
                                  window_falls_sum_of_60=best["window_falls_sum_of_60"],
                                  raw_window_falls_sum_of_60=best["raw_window_falls_sum_of_60"],
                                  walk_floor_applied_in=best["walk_floor_applied_in"])
    SCREEN.write_text(json.dumps(out, indent=1))
    for arm, c in out["chosen"].items():
        a = out["arms"][arm]
        hb(f"SELECT arm {arm} ({a['run']}): {c['save']} with {c['window_falls_sum_of_60']} window falls of 60 in the six gain400 "
           f"with-pack cells; saves at that sum {a['saves_at_lowest_sum']}; sums " +
           json.dumps({r["save"]: r["window_falls_sum_of_60"] for r in a["saves"]}))


def verdict():
    info, h, stage = frozen_contract()
    rows, res = load_cells("final")
    ch, _ = chosen_saves(False)
    C = b1.cell_specs()
    ref = {c: res[f"{b1.REF}__none_nominal_{c}"] for c in b1.CASES}
    need = round(b1.SPEED_FRACTION * ref["walk"]["speed_mean_upright"], 4) if ref["walk"]["speed_mean_upright"] is not None else None
    view = {f"{b1.REF}__none_nominal_{c}": ref[c] for c in b1.CASES}
    arms = {}
    for arm in ARMS:
        save = ch[arm][0]
        cells = {c: res[f"{save}__{c}"] for c in FINAL_CELLS}
        falls = {c: v["falls_in_window"] for c, v in cells.items()}
        over_fall = {c: k for c, k in falls.items() if k > b1.FALL_MAX}
        jumps = {}
        for c in FINAL_CELLS:
            if C[c]["cond"] != "nominal":
                continue
            lim = b1.jump_limit(ref[C[c]["case"]]["jumps_per_10s_median"])
            jumps[c] = dict(median=cells[c]["jumps_per_10s_median"], limit=lim, walk61_cell=f"none_nominal_{C[c]['case']}",
                            ok=cells[c]["jumps_per_10s_median"] <= lim)
        over_jump = [c for c, j in jumps.items() if not j["ok"]]
        v = cells[SPEED_CELL]["speed_mean_upright"]
        speed = dict(cell=SPEED_CELL, value=v, walk61_cell="none_nominal_walk", walk61=ref["walk"]["speed_mean_upright"],
                     fraction=b1.SPEED_FRACTION, need=need, ok=None if need is None else (v is not None and v >= need))
        # cross-check: b1k_rescore.group_reading on the same results gives the same fall and jump lines
        vw = dict(view, **{f"{save}__{c}": cells[c] for c in FINAL_CELLS})
        gr = b1k.group_reading(vw, save, C)["with_pack_50_75_full"]
        assert gr["falls_in_window"] == falls and sorted(gr["cells_over_the_jump_line"]) == sorted(over_jump) \
            and gr["cells_over_the_fall_line"] == over_fall, f"arm {arm}: b1k_rescore.group_reading disagrees: {gr}"
        # walking floor (pass.threshold): mean speed over upright episodes at least 0.03 m/s in each walking cell; a cell
        # with no upright episode (speed_mean_upright None) fails it
        floor = {}
        for c in FINAL_CELLS:
            if C[c]["case"] != "walk":
                continue
            u = cells[c]["speed_mean_upright"]
            floor[c] = dict(speed_mean_upright=u, floor=FINAL_WALK_FLOOR, ok=u is not None and u >= FINAL_WALK_FLOOR,
                            why=None if u is not None else "no upright episode")
        under_floor = [c for c, x in floor.items() if not x["ok"]]
        g400 = {c: falls[c] for c in FINAL_CELLS if C[c]["cond"] == "gain400"}
        passes = not over_fall and not over_jump and speed["ok"] is True and not under_floor
        failing = sorted(set(over_fall) | set(over_jump) | set(under_floor) | ({SPEED_CELL} if speed["ok"] is not True else set()))
        arms[arm] = dict(run=ARMS[arm]["run"], save=save, onnx_sha256_16=ch[arm][1],
                         cells={c: dict(window_falls_of_60=falls[c], whole_episode_falls=cells[c]["falls_whole_episode"],
                                        speed_mean_upright=cells[c]["speed_mean_upright"], jumps_per_10s_median=cells[c]["jumps_per_10s_median"],
                                        jumps_per_10s_quartiles=cells[c]["jumps_per_10s_quartiles"], walk_gain=cells[c]["kp_rl"],
                                        fall_line_ok=falls[c] <= b1.FALL_MAX, jump_line=jumps.get(c)) for c in FINAL_CELLS},
                         fall_line=dict(max=b1.FALL_MAX, of=FINAL_SEEDS, ok=not over_fall, cells_over=over_fall),
                         speed_line=speed, walk_floor_line=dict(ok=not under_floor, cells_under=under_floor, per_walking_cell=floor),
                         jump_line=dict(ok=not over_jump, cells_over=over_jump, per_cell=jumps),
                         gain400_cells_all_at_most_6=all(k <= b1.FALL_MAX for k in g400.values()), gain400_window_falls=g400,
                         verdict="PASS" if passes else "FAIL", failing_cells=failing,
                         b1k_group_reading_agrees=True)
    a, b = arms["A"], arms["B"]
    holds = {arm: x["gain400_cells_all_at_most_6"] for arm, x in arms.items()}
    n, mx = info["attempt_n"], info["max_attempts"]
    kill = dict(condition=stage["kill"]["condition"], attempt=n, max_attempts=mx,
                scored_saves={arm: arms[arm]["save"] for arm in ARMS}, gain400_cells_hold_per_arm=holds,
                this_attempt_has_a_save_holding_every_gain400_cell=any(holds.values()),
                kill_condition_met=(not any(holds.values())) and n >= mx,
                reading=("'no save of either arm' is read from the two scored saves: only the chosen save of each arm has 60 "
                         "episodes; the other saves have 10-episode screens, which cannot show at most 6 of 60"),
                then=stage["kill"]["then"] if (not any(holds.values())) and n >= mx else None)
    if a["verdict"] == "PASS":
        note = "arm A meets the line: the stage passes"
    elif b["verdict"] == "PASS":
        note = "arm A misses the line; arm B meets it alone: a finding, its recipe becomes the next sheet (pass.threshold)"
    else:
        note = "neither arm meets the line"
    SUMMARY.write_text(json.dumps(dict(
        stage=STAGE, attempt=n, contract_sha256_16=h, written=now(), rule=dict(
            metric=stage["pass"]["metric"], threshold=stage["pass"]["threshold"], cells=FINAL_CELLS, seeds=[FINAL_SEED0, FINAL_SEED0 + FINAL_SEEDS - 1],
            windows_s=b1.WINDOW, code="b1_rescore.cell_specs / one / summarise / jump_limit; falls and jumps cross-checked with b1k_rescore.group_reading"),
        selection=json.loads(SCREEN.read_text())["chosen"],
        reference=dict(save=b1.REF, files=b1.REF_SHA, cells={c: dict(window_falls_of_60=ref[c]["falls_in_window"], speed_mean_upright=ref[c]["speed_mean_upright"],
                                                                      jumps_per_10s_median=ref[c]["jumps_per_10s_median"]) for c in b1.CASES},
                       b1k_value_for_comparison="0.0894 m/s walking, 1.0 jumps per 10 s (out/rescore_b1k/summary.json)"),
        arms=arms, stage_verdict=dict(verdict=a["verdict"], decided_by="arm A", failing_cells_arm_A=a["failing_cells"],
                                      arm_B_verdict=b["verdict"], failing_cells_arm_B=b["failing_cells"], note=note),
        kill_check=kill), indent=1, default=str))
    for arm, x in arms.items():
        hb(f"VERDICT arm {arm} {x['save']}: {x['verdict']}; over the fall line {x['fall_line']['cells_over']}; speed {x['speed_line']['value']} "
           f"against {x['speed_line']['need']}; walking cells under {FINAL_WALK_FLOOR} m/s {x['walk_floor_line']['cells_under']}; "
           f"over the jump line {x['jump_line']['cells_over']}")
    hb(f"STAGE {STAGE}: {a['verdict']} (arm A); arm B {b['verdict']}; kill check: a save holding every gain400 cell "
       f"{kill['this_attempt_has_a_save_holding_every_gain400_cell']}, kill met {kill['kill_condition_met']}")


def lock_holder():
    try:
        h = int(LOCK.read_text().strip())
        os.kill(h, 0)
        return h
    except (OSError, ValueError):
        return None


def drive(step):
    """on the mini, the whole job of one step (or both): chunks under mini_lock.sh, select, verdict; status after each"""
    py = sys.executable
    steps = ["screen", "final"] if step == "chain" else [step]
    status_write(stage=f"{step} starting", started=now(), state="RUNNING", last_exit=None, pid=os.getpid())
    hb(f"DRIVE {step} pid {os.getpid()}")
    try:
        frozen_contract()
        for st in steps:
            n = len(chunks(cells_for(st)[0]))
            for k in range(1, n + 1):
                for attempt in range(1, 4):
                    t0 = time.time()
                    while lock_holder() is not None:  # another job of the mirror: wait without taking anything
                        if time.time() - t0 > WAIT_H * 3600:
                            raise RuntimeError(f"the mirror's lock was held by pid {lock_holder()} for {WAIT_H} h")
                        time.sleep(60)
                    status_write(stage=st, chunk=f"{k}/{n}", state="RUNNING")
                    rc = subprocess.run(["zsh", str(HERE / "mini_lock.sh"), "run", py, str(Path(__file__).resolve()), "_run", st, str(k)],
                                        cwd=EFF).returncode
                    status_write(stage=st, chunk=f"{k}/{n}", last_exit=rc, state="RUNNING")
                    if rc not in (3, 4):  # 3: lock not taken in 90 min, 4: machine loaded; both start nothing
                        break
                    hb(f"{st} chunk {k}/{n}: mini_lock.sh exit {rc} (nothing started), retry {attempt} of 3 in 5 min")
                    time.sleep(300)
                if rc:
                    raise RuntimeError(f"{st} chunk {k}/{n} exited {rc}")
            if st == "screen":
                select()
            else:
                verdict()
        status_write(stage=step, state="DONE", last_exit=0, result=str((SUMMARY if "final" in steps else SCREEN).relative_to(HERE)))
        hb(f"DONE {step}")
    except BaseException as e:
        status_write(stage=step, state="FAILED", error=f"{type(e).__name__}: {e}")
        hb(f"FAILED {step}: {type(e).__name__}: {e}")
        raise


# ------------------------------------------------------------------------------------------- MacBook: launch, status
def ssh(cmd, timeout=120):
    return subprocess.run(["ssh", "-o", "ConnectTimeout=15", "-o", "ServerAliveInterval=15", "mac-mini", cmd],
                          capture_output=True, text=True, timeout=timeout)


def launch(step, dry):
    info, h = freeze_contract() if not dry else (assert_contract(b2_block()[0]), b2_block()[1])
    print(f"contract {CONTRACT} sha256 {h}: cells, seeds, thresholds and run names match (attempt {info['attempt_n']}, "
          f"{info['attempt_verdict']}, at most {info['max_attempts']} attempts)")
    print(f"arms: A {ARMS['A']['run']} -> train/ckpt/{ARMS['A']['tag']}_<N>, B {ARMS['B']['run']} -> train/ckpt/{ARMS['B']['tag']}_<N>")
    print(f"screen cells (gain400, with pack): {SCREEN_CELLS}")
    print(f"final cells (12): {FINAL_CELLS}; reference {b1.REF} in {REF_CELLS}")
    print(f"selection: {SELECTION_RULE}")
    for st in (["screen", "final"] if step == "chain" else [step]):
        # chain: step 2's saves come from step 1 on the mini, so its plan line uses the placeholder (as in --dry)
        for line in describe_plan(st, allow=dry or (step == "chain" and st == "final")):
            print(line)
    remote = f"~/{MIRROR}"
    cmds = [f"zsh {HERE / 'mini.sh'} push",
            f"ssh mac-mini 'cd {remote} && nohup zsh train/b2_score.sh {step} > /dev/null 2>&1 < /dev/null & echo $!'",
            "ssh mac-mini 'ps -o ppid= -p <pid>'   (must be 1)"]
    if dry:
        print("[dry] would run:\n  " + "\n  ".join(cmds))
        print(f"[dry] heartbeat on the mini: {remote}/train/logs/b2_score_heartbeat.txt, status {remote}/train/logs/b2_score_status.json")
        return
    saves_by_arm(False)
    if step == "final":
        assert ssh(f"test -f {remote}/train/out/b2_score/screen.json").returncode == 0, "screen.json is not on the mini: run screen first"
    r = subprocess.run(["zsh", str(HERE / "mini.sh"), "push"], capture_output=True, text=True)
    if r.returncode:
        sys.exit(f"mini.sh push failed: {r.stderr[-800:]}")
    r = ssh(f"cd {remote} && nohup zsh train/b2_score.sh {step} > /dev/null 2>&1 < /dev/null & echo $!")
    pid = r.stdout.strip().splitlines()[-1] if r.stdout.strip() else ""
    assert pid.isdigit(), f"no pid from the mini: {r.stdout!r} {r.stderr!r}"
    time.sleep(3)
    pp = ssh(f"ps -o ppid= -p {pid}").stdout.strip()
    print(f"started {step} on the mac mini: pid {pid}, parent {pp or 'gone'}" + ("" if pp == "1" else "  (EXPECTED PARENT 1)"))
    print(f"heartbeat: mac-mini:{remote}/train/logs/b2_score_heartbeat.txt; status: mac-mini:{remote}/train/logs/b2_score_status.json")
    print("one-line status: python3 train/b2_score.py status")


def status():
    remote = f"~/{MIRROR}/train/logs"
    r = ssh(f"cat {remote}/b2_score_status.json; echo ===; tail -n 1 {remote}/b2_score_heartbeat.txt")
    js, _, last = r.stdout.partition("===")
    try:
        s = json.loads(js)
    except ValueError:
        print(f"no status file on the mini ({r.stderr.strip() or 'empty'})")
        return
    print(f"B2 {s.get('state')}: stage {s.get('stage')} chunk {s.get('chunk', '-')}, started {s.get('started')}, updated "
          f"{s.get('updated')}, last exit {s.get('last_exit')}" + (f", error {s['error']}" if s.get("error") else "")
          + f" | last heartbeat: {last.strip()[:200]}")


def pull():
    OUT.mkdir(parents=True, exist_ok=True)
    r = subprocess.run(["rsync", "-a", f"mac-mini:{MIRROR}/train/out/b2_score/", f"{OUT}/"], capture_output=True, text=True)
    print(r.stdout, r.stderr, f"exit {r.returncode}; {OUT}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=["fetch", "screen", "final", "chain", "status", "pull", "_drive", "_run", "_select", "_verdict"])
    ap.add_argument("args", nargs="*")
    ap.add_argument("--dry", action="store_true", help="print the plan; no Kaggle, no ssh job, no simulation")
    a = ap.parse_args()
    if a.cmd == "fetch":
        fetch(a.dry)
    elif a.cmd in ("screen", "final", "chain"):
        launch(a.cmd, a.dry)
    elif a.cmd == "status":
        status()
    elif a.cmd == "pull":
        pull()
    elif a.cmd == "_drive":
        drive(a.args[0])
    elif a.cmd == "_run":
        try:
            run_chunk(a.args[0], int(a.args[1]))
        except Exception as e:
            hb(f"FAILED chunk {a.args}: {type(e).__name__}: {e}")
            raise
    elif a.cmd == "_select":
        select()
    else:
        verdict()


if __name__ == "__main__":
    main()
