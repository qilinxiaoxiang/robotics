"""Stage B2F of ../TRAIN-CONTRACT.json: fit the runtime simulation's servo friction, in one of two declared families,
to the robot's 2026-10-15 small-step probes, replayed on that day's build. No training, Mac mini only, 0 USD.

  python3 train/b2f_fit.py chain [--dry]   MacBook: contract check, push, start train/b2f_fit.sh chain detached on the
                                           Mac mini (parent pid 1); --dry prints the plan and starts nothing
  python3 train/b2f_fit.py status          MacBook: one line from the mini's status file and heartbeat
  python3 train/b2f_fit.py pull            MacBook: copy train/out/b2f_fit/ back
  $PY train/b2f_fit.py _drive              Mac mini (b2f_fit.sh, inside train/mini_lock.sh run): the whole attempt

The replay is b2i_score.replay, unchanged (model asbuilt-20261015 with its own manifest and the historical-model reason,
STAND = 8a1f1434 NEUTRAL_POSE, stance_poses_small.json, one-tick goal delay, 1 s settle, lifted variant 0.10 m up with
the free joint held, upright = tilt gain under 8 deg, method.step_fraction over 0.3 s windows). Its own knobs stay at
fs 1, lfs 1, hard off (they then change nothing); the friction of B2F comes from train/b2f_friction.py (the scales sb,
sl, hard on each model load, and the F1 term on every physics substep).

Order of the attempt (HANDOVER 0, step 2; method.attempt_is, at most 90 wall minutes):
 (a) validity, method.replay_is_valid_when: knobs off at 7.4 V upright at P 400, 800, 1200, loaded P 400 out-steps of
     hips, knees, ankles within 0.02 of 1.08/1.10, 0.25/0.23, 1.12/1.14; the replay with the module installed at zero
     (F0 sb = sl = 1, and F1m and F1f with both coefficients 0) equal, number for number, to B2I attempt 2's six
     replays (train/out/b2i_score/A_check_first.json); the scene fills cfrc_int itself and it is nonzero standing.
     Invalid: stop, nothing else runs.
 (b) method.first_look -> first_look.json: per leg joint, standing and lifted (P 400, 7.1 V, knobs off, mean over the
     last 0.3 s of the 1 s settle in STAND): motor torque, carried force, perpendicular moment, axis moment, BAM
     frictionloss; and a constant friction 0.01 to 0.10 N m in 8 steps on both hip pitch joints and the left ankle,
     replayed loaded at P 400 and P 1200. The coefficient bound of each F1 variant: 0.10 N m / N of the left ankle
     standing (F1f: N = force, F1m: N = perpendicular moment).
 (c) F0 grid, (d) F1f and F1m grids, (e) refinement around the best members of each family while time remains, (f) the
     choice -> chosen.json (or best.json when no member meets every band).

Each setting is first replayed loaded at P 400, loaded at P 1200 and lifted at P 400 (7.1 V; the bands of method.search
on these three, the robot upright through the two loaded sequences); a setting that meets all of them is then replayed
loaded at P 800 and lifted at P 200 for the probe checks (and the P 800 sequence upright). A member "meets every band"
when all of it holds. Every replay is appended to replays.jsonl with its setting and per-joint fractions. Distance =
sum over the fit out-steps of |fraction - robot range midpoint| (b2i_score.FIT_RULES). Ranking of members that miss:
number of missed bands, then the summed shortfall beyond the bands, then the distance.
"""
import argparse
import itertools
import json
import math
import os
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
EFF = HERE.parent
sys.path.insert(0, str(HERE))
import b2i_score as bi  # noqa: E402  (the replay, the fraction, the bands, the paths)
import b2f_friction as bf  # noqa: E402

y = bi.y
CONTRACT = EFF / "TRAIN-CONTRACT.json"
STAGE = "B2F"
ATTEMPT = 1
OUT = HERE / "out" / "b2f_fit"
FROZEN = OUT / "contract_frozen.json"
REPLAYS_LOG = OUT / "replays.jsonl"
HB = HERE / "logs" / "b2f_fit_heartbeat.txt"
STATUS = HERE / "logs" / "b2f_fit_status.json"
B2I_REF = HERE / "out" / "b2i_score" / "A_check_first.json"
MIRROR = y.MIRROR
WALL_MIN = 90.0
STOP_NEW_MIN = 82.0  # no new batch after this many minutes; the choice is written before 90
FIRST_LOOK_MIN = 15.0
F0_END_MIN = 35.0  # no new F0 grid batch after this minute
F1_END_MIN = 62.0  # no new F1 grid batch after this minute; refinement has the rest up to STOP_NEW_MIN
WORKERS = 7
VOLT_FIT = bi.VOLT_A  # 7.1
VOLT_VALID = 7.4
CORE = ("loaded400", "loaded1200", "lifted400")
PROBE = ("loaded800", "lifted200")
VALID_REF = {"left_hip_pitch": 1.08, "right_hip_pitch": 1.10, "left_knee": 0.25, "right_knee": 0.23,
             "left_ankle": 1.12, "right_ankle": 1.14}
VALID_TOL = 0.02
C_BOUND_NM = 0.10
CONST_STEPS = [round(0.01 + i * (0.10 - 0.01) / 7, 4) for i in range(8)]
SB_RANGE, SL_RANGE = (0.1, 3.0), (1.0, 16.0)
ROBOT = {  # method.search, the robot's recorded ranges beside each band
    ("loaded400", "right_knee"): "0", ("loaded400", "left_ankle"): "0 to 0.15", ("loaded400", "hips"): "0.08 to 0.19",
    ("loaded400", "head"): "0.73 to 1.06", ("loaded1200", "fit joints"): "0.92 to 1.07",
    ("lifted400", "hips"): "0.96 to 1.00", ("lifted400", "right_knee"): "0.83 to 0.92", ("lifted400", "left_ankle"): "0.97",
    ("loaded800", "hips"): "0.65 to 0.92", ("loaded800", "left_ankle"): "ankles 0 to 0.26", ("lifted200", "hips"): "0.69 to 0.81",
    ("loaded800", "knees, reported"): "0.06 to 0.61", ("lifted200", "knees, reported"): "0.40 to 0.86"}
RULE_QUOTES = {  # verbatim pieces of the B2F block; every one must be found or nothing runs
    ("method", "model_and_pose"): ["cmu/whole/dynamics/asbuilt-20261015/asbuilt.config.json with its own asbuilt-mass-manifest.json",
                                   "B2I step A replays the 2026-10-15 probe on the build it was taken on",
                                   "commit 8a1f1434 stand_pose.py: NEUTRAL with neck_pitch 0.3491"],
    ("method", "step_fraction"): ["(encoder mean over the last 0.3 s of the hold minus encoder mean over the last 0.3 s before the step) "
                                  "divided by the goal step", "Bands apply to these out-steps; the return steps are reported"],
    ("method", "replay_is_valid_when"): ["Knobs off, 7.4 V: the robot stays upright at P 400, 800 and 1200 (tilt from start under 8 deg)",
                                         "hips 1.08 and 1.10, knees 0.25 and 0.23, ankles 1.12 and 1.14, each within 0.02"],
    ("method", "families"): ["sb multiplies friction_base and friction_stribeck",
                             "sl multiplies every parameter of bam/params/xl330/m6.json whose name starts with load_friction_ (the two quad terms included)",
                             "F0: sb from 0.1 to 3, sl from 1 to 16, --stiction-hard off or 10",
                             "N x (c_slide + c_stick x S)", "BAM's own Stribeck factor",
                             "F1f, the magnitude of the force its child body passes to its parent",
                             "F1m, the magnitude of the moment passed across the joint about the axes perpendicular to the joint axis",
                             "c_stick at least c_slide at least 0",
                             "standing in STAND at P 400 and 7.1 V, an added friction of 0.10 N m"],
    ("method", "implementation"): ["after the original call on every substep, adds the term to each leg dof",
                                   "d.cfrc_int of the child body (moment in the first three components, force in the last three)",
                                   "With every coefficient at 0 and sb = sl = 1 the module must reproduce the validity numbers exactly"],
    ("method", "first_look"): ["motor torque, carried force, carried perpendicular moment and BAM friction torque",
                               "add a constant friction of 0.01 to 0.10 N m in 8 steps to hips and left ankle and replay P 400 and P 1200"],
    ("method", "search"): ["coarse grid first, then refinement around the best cells; every replay is logged with its setting and per-joint fractions",
                           "loaded P 400 right knee at most 0.20, left ankle at most 0.30, hips at most 0.35",
                           "loaded P 1200 each at least 0.80",
                           "lifted P 400 hips at least 0.80, right knee at least 0.70, left ankle at least 0.80",
                           "head at least 0.60 standing", "the robot stays up through the standing sequences", "Fit at 7.1 V",
                           "loaded P 800 hips at least 0.45", "and left ankle at most 0.50", "lifted P 200 hips at least 0.50"],
    ("method", "choice"): ["If a member of F0 meets every band it is preferred over F1",
                           "between F1f and F1m, the one whose best member is closer to the midpoints",
                           "the setting with the smallest summed distance to the robot's range midpoints",
                           "train/out/b2f_fit/chosen.json"],
    ("method", "attempt_is"): ["at most 90 wall minutes"],
    ("method", "left_out_joints"): ["right ankle and left knee"],
}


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


def wj(path, obj):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(obj, indent=1, default=str))


# --------------------------------------------------------------------------------------------- contract assertion
def block():
    c = json.loads(CONTRACT.read_text())
    for line in c["lines"]:
        for s in line.get("stages", []):
            if s.get("id") == STAGE:
                return s, bi.sha16(CONTRACT)
    sys.exit(f"{CONTRACT}: no stage {STAGE}")


def assert_contract(s, need_open):
    bad = []
    for (a, b), quotes in RULE_QUOTES.items():
        text = s[a][b] if isinstance(s[a][b], str) else json.dumps(s[a][b], ensure_ascii=False)
        bad += [f"{a}.{b}: {q!r}" for q in quotes if q not in text]
    for joints, rule in ((("right_knee",), "<= 0.2"), (("left_ankle",), "<= 0.3"), (bi.HIPS, "<= 0.35"), (bi.HEAD, ">= 0.6")):
        if not any(r[0] == "loaded400" and tuple(r[1]) == joints and f"{r[2]} {r[3]}" == rule for r in bi.FIT_RULES):
            bad.append(f"b2i_score.FIT_RULES lacks loaded400 {joints} {rule}")
    bu = s["budget"]
    if bu.get("usd") != 0 or bu.get("gpu_hours") != 0 or bu.get("wall_hours") != 3 or bu.get("max_attempts") != 2:
        bad.append(f"budget {bu} is not 0 USD, 0 GPU hours, 3 wall hours, 2 attempts")
    att = s.get("attempts", [])
    if need_open:
        if len(att) != ATTEMPT:
            bad.append(f"this script runs attempt {ATTEMPT}; {len(att)} attempts written")
        if s.get("status") != "running" or not att or att[-1].get("verdict") != "running":
            bad.append(f"no open attempt (status {s.get('status')}, attempts {len(att)})")
        elif not any("b2f_fit" in m for m in att[-1].get("launch_match", [])):
            bad.append("the open attempt's launch_match does not name b2f_fit")
    if bad:
        print("REFUSED: the contract's B2F block does not say what this script runs:\n  " + "\n  ".join(bad), file=sys.stderr)
        sys.exit(2)
    return dict(attempt_n=len(att), attempt_verdict=att[-1].get("verdict") if att else None)


def frozen_contract():
    if CONTRACT.is_file():
        s, h = block()
    else:
        f = json.loads(FROZEN.read_text())
        s, h = f["stage"], f["sha256_16"]
    return assert_contract(s, need_open=True), h


# ------------------------------------------------------------------------------------------------- settings
def setting(family, sb=1.0, sl=1.0, hard=None, c_slide=0.0, c_stick=0.0, c_const=0.0):
    r4 = lambda v: float(f"{v:.4g}")  # noqa: E731
    return dict(family=family, sb=r4(sb), sl=r4(sl), hard=hard, c_slide=r4(c_slide), c_stick=r4(c_stick), c_const=r4(c_const))


def sname(s):
    base = f"{s['family']}_sb{s['sb']:g}_sl{s['sl']:g}_h{s['hard'] or 'off'}"
    if s["family"] in ("F1f", "F1m"):
        base += f"_cs{s['c_slide']:g}_ck{s['c_stick']:g}"
    if s["family"] == "C":
        base = f"C_{s['c_const']:g}"
    return base


def in_family(s, cmax):
    ok = SB_RANGE[0] - 1e-9 <= s["sb"] <= SB_RANGE[1] + 1e-9 and SL_RANGE[0] - 1e-9 <= s["sl"] <= SL_RANGE[1] + 1e-9 \
        and s["hard"] in (None, 10)
    if s["family"] in ("F1f", "F1m"):
        c = cmax[s["family"]]
        ok &= 0.0 <= s["c_slide"] <= s["c_stick"] <= c * (1 + 1e-6)
    return ok


# ------------------------------------------------------------------------------------------------- one replay
def rp(job):
    """(setting, replay name, volt, trace n) -> (name, replay, result): b2i_score.replay with b2f_friction installed"""
    s, rname, volt, trace_n = job
    bi.bsc()
    bf.install()
    bf.set_setting(s)
    if trace_n:
        bf.start_trace(trace_n)
    else:
        bf.STATE.update(trace=None, trace_n=0)
    t0 = time.time()
    _, _, res = bi.replay((sname(s), rname, bi.OFF, volt))
    assert res["knobs"] == bi.OFF and set(res["bam_terms"]) <= set(bi.FRICTION_ALL)
    res["b2f_setting"] = dict(s)
    res["b2f_terms"] = bf.STATE["applied"]
    res["b2f_rne_calls"] = bf.STATE["rne_calls"]
    res["b2f_updates"] = bf.STATE["updates"]
    res["wall_s"] = round(time.time() - t0, 2)
    res["leg_names"] = bf.STATE.get("leg_names")
    if trace_n:
        res["trace"] = bf.STATE["trace"]
    return sname(s), rname, res


def compact(res):
    return dict(out={j: bi.fracs(res, (j,)) for j in bi.LEG_STEPPING + bi.HEAD},
                back={j: bi.fracs(res, (j,), out=False) for j in bi.LEG_STEPPING + bi.HEAD},
                upright=res["upright"], max_tilt_gain_deg=res["max_tilt_gain_deg"], wall_s=res.get("wall_s"))


POOL = []
CHUNK = 70  # replays per batch; the deadline is looked at between batches


def pool():
    from concurrent.futures import ProcessPoolExecutor
    if not POOL:
        POOL.append(ProcessPoolExecutor(WORKERS))
    return POOL[0]


def run_jobs(jobs, label):
    """jobs [(setting, replay, volt, trace_n)] in the pool; every replay appended to replays.jsonl; {(name, replay, volt): res}"""
    got, t0 = {}, time.time()
    if not jobs:
        return got
    with open(REPLAYS_LOG, "a") as log:
        for (s, rname, volt, _), (kn, rn, res) in zip(jobs, pool().map(rp, jobs)):
            got[(kn, rn, volt)] = res
            log.write(json.dumps(dict(t=now(), batch=label, setting=s, name=kn, replay=rn, volt=volt, **compact(res)), default=str) + "\n")
    hb(f"{label}: {len(jobs)} replays in {time.time() - t0:.0f} s")
    return got


# ------------------------------------------------------------------------------------------------- judging
def rule_check(rs, rname, joints, op, bound):
    v = bi.fracs(rs[rname], joints)
    met = bool(v) and bi.holds(v, op, bound)
    short = 1.0 if not v else sum(max(0.0, x - bound) if op == "<=" else max(0.0, bound - x) for x in v)
    return v, met, short


def judge(rs):
    """the bands of method.search on the replays a setting has; probes only when all three core replays are in"""
    rules, dist, short, missed = [], 0.0, 0.0, []
    for rname, joints, op, bound, mid in bi.FIT_RULES:
        v, met, sh = rule_check(rs, rname, joints, op, bound)
        dist += sum(abs(x - mid) for x in v)
        short += 0.0 if met else sh
        if not met:
            missed.append(f"{rname} {','.join(joints)} {op} {bound}")
        rules.append(dict(replay=rname, joints=list(joints), rule=f"{op} {bound}", midpoint=mid, values=v, met=met))
    for r in bi.STAY_UP_FIT:
        if not rs[r]["upright"]:
            missed.append(f"{r} not upright (tilt gain {rs[r]['max_tilt_gain_deg']} deg)")
            short += 1.0
    core_ok = not missed
    probes = None
    if all(p in rs for p in PROBE):
        probes = []
        for rname, joints, op, bound in bi.PROBE_RULES:
            v, met, sh = rule_check(rs, rname, joints, op, bound)
            probes.append(dict(replay=rname, joints=list(joints), rule=f"{op} {bound}", values=v, met=met))
            if not met:
                missed.append(f"probe {rname} {','.join(joints)} {op} {bound}")
                short += sh
        if not rs["loaded800"]["upright"]:
            missed.append(f"probe loaded800 not upright (tilt gain {rs['loaded800']['max_tilt_gain_deg']} deg)")
            short += 1.0
    every = core_ok and probes is not None and not missed
    return dict(core_ok=core_ok, meets_every_band=every, missed=missed, n_missed=len(missed), shortfall=round(short, 4),
                distance=round(dist, 4), rules=rules, probe_checks=probes)


def rank_key(j):
    return (0 if j["meets_every_band"] else 1, j["n_missed"], j["shortfall"], j["distance"])


# ------------------------------------------------------------------------------------------------- the store
class Store:
    def __init__(self):
        self.settings, self.replays = {}, {}

    def add(self, got, settings):
        for s in settings:
            self.settings[sname(s)] = s
        for (kn, rn, volt), res in got.items():
            assert volt == VOLT_FIT
            self.replays.setdefault(kn, {})[rn] = res

    def judged(self, kn):
        rs = self.replays.get(kn, {})
        return judge(rs) if all(c in rs for c in CORE) else None

    def family(self, fam):
        out = []
        for kn, s in self.settings.items():
            if s["family"] == fam:
                j = self.judged(kn)
                if j is not None:
                    out.append((kn, j))
        return sorted(out, key=lambda x: rank_key(x[1]))


def evaluate(store, settings, label, deadline):
    """core replays of new settings in batches (no new batch after the deadline), then the probe replays of those that
    meet the core bands; returns the number of settings replayed"""
    seen, uniq = set(store.settings), []
    for s in settings:
        if sname(s) not in seen:
            seen.add(sname(s))
            uniq.append(s)
    per = max(1, CHUNK // len(CORE))
    done = 0
    for i in range(0, len(uniq), per):
        if time.time() > deadline:
            hb(f"{label}: deadline reached, {len(uniq) - i} of {len(uniq)} settings not replayed")
            break
        part = uniq[i:i + per]
        got = run_jobs([(s, r, VOLT_FIT, 0) for s in part for r in CORE], f"{label} core {i + len(part)}/{len(uniq)}")
        store.add(got, part)
        done += len(part)
        need_probe = [s for s in part if store.judged(sname(s))["core_ok"]]
        if need_probe:
            got = run_jobs([(s, r, VOLT_FIT, 0) for s in need_probe for r in PROBE], f"{label} probes ({len(need_probe)} settings)")
            store.add(got, need_probe)
    for fam in ("F0", "F1f", "F1m"):
        fm = store.family(fam)
        if fm:
            kn, j = fm[0]
            hb(f"  best {fam} so far {kn}: every band {j['meets_every_band']}, missed {j['n_missed']} "
               f"(shortfall {j['shortfall']}, distance {j['distance']}) {j['missed'][:4]}")
    return done


def probe_best(store, deadline):
    """probe replays for the best member of each family, so best.json can say which probe bands it misses"""
    todo = []
    for fam in ("F0", "F1f", "F1m"):
        fm = store.family(fam)
        if fm:
            kn = fm[0][0]
            if not all(p in store.replays[kn] for p in PROBE):
                todo.append(store.settings[kn])
    if todo and time.time() < deadline:
        store.add(run_jobs([(s, r, VOLT_FIT, 0) for s in todo for r in PROBE], "probes of the best members"), todo)


# ------------------------------------------------------------------------------------------------- (a) validity
def norm(x):
    return json.loads(json.dumps(x, default=str))


def validity():
    ref = json.loads(B2I_REF.read_text())["replays"]
    assert all(r["model"] == "asbuilt-20261015" and r["knobs"] == bi.OFF for r in ref.values()), "B2I reference is not attempt 2"
    jobs = []
    for fam in ("F0", "F1m", "F1f"):
        for v in bi.VOLT_CHECK:
            for rn in ("loaded400", "loaded800", "loaded1200"):
                if fam == "F1f" and not (v == VOLT_VALID and rn == "loaded400"):
                    continue
                jobs.append((setting(fam), rn, v, 400 if (fam == "F1m" and rn == "loaded400" and v == VOLT_VALID) else 0))
    got = run_jobs(jobs, "validity")
    keys = ("steps", "max_tilt_deg", "max_tilt_gain_deg", "tilt_start_deg", "tilt_before_settle_deg", "tilt_at_pose_starts",
            "first_tilt_gain_5_10_30_deg", "upright")
    same, diffs = True, []
    for (s, rn, v, _) in jobs:
        r, rf = got[(sname(s), rn, v)], ref[f"{rn}@{v}V"]
        for k in keys:
            if norm(r[k]) != norm(rf[k]):
                same = False
                diffs.append(f"{sname(s)} {rn}@{v}V {k}: {norm(r[k])} vs attempt 2 {norm(rf[k])}")
    off = sname(setting("F0"))
    up = {rn: dict(upright=got[(off, rn, VOLT_VALID)]["upright"], tilt_gain=got[(off, rn, VOLT_VALID)]["max_tilt_gain_deg"])
          for rn in ("loaded400", "loaded800", "loaded1200")}
    up_ok = all(x["upright"] and x["tilt_gain"] < bi.UPRIGHT_DEG for x in up.values())
    fr = {j: bi.fracs(got[(off, "loaded400", VOLT_VALID)], (j,)) for j in VALID_REF}
    fr_ok = all(fr[j] and all(abs(x - rv) <= VALID_TOL for x in fr[j]) for j, rv in VALID_REF.items())
    tr = got[(sname(setting("F1m")), "loaded400", VOLT_VALID)]["trace"]
    cf_ok = bool(tr) and all(any(abs(x) > 0 for x in e["force"]) for e in tr)
    rne = {f"{sname(s)}|{rn}@{v}V": got[(sname(s), rn, v)]["b2f_rne_calls"] for (s, rn, v, _) in jobs if s["family"] != "F0"}
    scene_fills = all(n == 0 for n in rne.values())
    wall = sorted(got[(sname(s), rn, v)]["wall_s"] for (s, rn, v, _) in jobs)
    out = dict(met=same and up_ok and fr_ok and cf_ok and scene_fills, module_at_zero_equals_attempt_2=same, diffs=diffs[:40],
               upright_7_4V=dict(met=up_ok, replays=up), fractions_7_4V=dict(met=fr_ok, ref=VALID_REF, tol=VALID_TOL, values=fr),
               cfrc_int_nonzero_standing=cf_ok, scene_fills_cfrc_int=scene_fills, rne_calls=rne, replay_wall_s=wall,
               replays={f"{sname(s)}|{rn}@{v}V": compact(got[(sname(s), rn, v)]) for (s, rn, v, _) in jobs})
    wj(OUT / "validity.json", out)
    hb(f"VALIDITY {'met' if out['met'] else 'FAILED'}: module at zero = attempt 2 {same}; upright 7.4 V {up_ok} "
       + " ".join(f"{k} {x['tilt_gain']}" for k, x in up.items()) + f"; P 400 7.4 V {fr_ok} "
       + " ".join(f"{j} {fr.get(j)}" for j in VALID_REF) + f"; cfrc_int nonzero {cf_ok}, filled by the scene {scene_fills}; "
       f"replay wall {wall[0]} to {wall[-1]} s")
    return out


# ------------------------------------------------------------------------------------------------- (b) first look
def mean_last(tr, key, t_from=0.7, t_to=1.0):
    t0 = tr[0]["t"]
    rows = [e[key] for e in tr if t_from <= e["t"] - t0 < t_to]
    assert len(rows) >= 50, f"{len(rows)} trace rows in the last 0.3 s of the settle"
    n = len(rows[0])
    return [sum(r[i] for r in rows) / len(rows) for i in range(n)]


def first_look(deadline):
    jobs = [(setting("F0"), "loaded400", VOLT_FIT, 400), (setting("F0"), "lifted400", VOLT_FIT, 400)]
    jobs += [(setting("C", c_const=c), rn, VOLT_FIT, 0) for c in CONST_STEPS for rn in ("loaded400", "loaded1200")]
    got = run_jobs(jobs, "first look")
    look, leg = {}, None
    for rn in ("loaded400", "lifted400"):
        r = got[(sname(setting("F0")), rn, VOLT_FIT)]
        leg = r["leg_names"]
        look[rn] = {k: mean_last(r["trace"], k) for k in ("motor", "force", "moment", "axis_moment", "qfrc_sum", "frictionloss", "S")}
    tab = {rn: {n: {k: round(v[i], 5) for k, v in look[rn].items()} for i, n in enumerate(leg)} for rn in look}
    la = leg.index("left_ankle")
    cmax = {"F1f": C_BOUND_NM / look["loaded400"]["force"][la], "F1m": C_BOUND_NM / look["loaded400"]["moment"][la]}
    const = {}
    for c in CONST_STEPS:
        const[str(c)] = {rn: dict(fractions={j: bi.fracs(got[(sname(setting("C", c_const=c)), rn, VOLT_FIT)], (j,))
                                             for j in bi.FIT_JOINTS + bi.LEFT_OUT},
                                  upright=got[(sname(setting("C", c_const=c)), rn, VOLT_FIT)]["upright"])
                         for rn in ("loaded400", "loaded1200")}
    window = [c for c in CONST_STEPS
              if all(x <= b for j, b in (("left_hip_pitch", 0.35), ("right_hip_pitch", 0.35), ("left_ankle", 0.30))
                     for x in const[str(c)]["loaded400"]["fractions"][j])
              and all(x >= 0.80 for j in ("left_hip_pitch", "right_hip_pitch", "left_ankle")
                      for x in const[str(c)]["loaded1200"]["fractions"][j])]
    out = dict(note="information for the search, not a gate (method.first_look)", volt=VOLT_FIT, kp=400,
               window="mean over the last 0.3 s of the 1 s settle in STAND, knobs off",
               columns=dict(motor="qfrc_actuator (N m)", force="|force| child to parent (N)",
                            moment="|moment perpendicular to the axis at the anchor| (N m)",
                            axis_moment="moment along the axis at the anchor (N m); should match qfrc_sum",
                            qfrc_sum="qfrc_actuator + qfrc_passive + qfrc_constraint (N m)", frictionloss="BAM frictionloss (N m)",
                            S="BAM Stribeck factor"),
               standing=tab["loaded400"], lifted=tab["lifted400"], c_max=cmax,
               c_max_rule="0.10 N m / N of the left ankle standing in STAND at P 400, 7.1 V (method.families)",
               constant_friction=dict(joints=list(bf.CONST_JOINTS), steps_nm=CONST_STEPS, results=const,
                                      hold_at_400_and_follow_at_1200=window))
    wj(OUT / "first_look.json", out)
    s, l_ = tab["loaded400"], tab["lifted400"]
    hb("FIRST LOOK standing: " + "; ".join(f"{n} motor {s[n]['motor']:.4f} F {s[n]['force']:.2f} M {s[n]['moment']:.4f} "
                                          f"ax {s[n]['axis_moment']:.4f}/{s[n]['qfrc_sum']:.4f} fl {s[n]['frictionloss']:.4f}"
                                          for n in ("left_hip_pitch", "right_knee", "left_ankle")))
    hb("FIRST LOOK lifted: " + "; ".join(f"{n} F {l_[n]['force']:.3f} M {l_[n]['moment']:.4f} fl {l_[n]['frictionloss']:.4f}"
                                        for n in ("left_hip_pitch", "right_knee", "left_ankle"))
       + f"; c_max F1f {cmax['F1f']:.5f} F1m {cmax['F1m']:.5f}; constant window {window}")
    return out


# ------------------------------------------------------------------------------------------------- (c-e) grids
def shuffled(xs):
    """a fixed shuffle, so a grid cut short by its deadline is an even sample of it"""
    import random
    xs = list(xs)
    random.Random(0).shuffle(xs)
    return xs


def f0_grid():
    return shuffled(setting("F0", sb, sl, h) for sb in (0.1, 0.25, 0.5, 1.0, 1.5, 2.0, 3.0) for sl in (1, 2, 4, 8, 12, 16)
                    for h in (None, 10))


def f1_grid(fam, cmax):
    out = []
    for fr, ratio, sb, sl in itertools.product((0.05, 0.1, 0.2, 0.35, 0.5, 0.75, 1.0), (0.0, 0.2, 0.5, 1.0), (0.25, 1.0), (1, 4)):
        ck = fr * cmax[fam]
        out.append(setting(fam, sb, sl, None, ratio * ck, ck))
    return shuffled(out)


def f1_grids(cmax):
    a, b = f1_grid("F1f", cmax), f1_grid("F1m", cmax)
    return [x for pair in zip(a, b) for x in pair]


def neighbours(s, cmax, step):
    """one-coordinate moves around a setting: sb and sl by a log factor, hardness flipped, c_stick by a log factor and the
    slide/stick ratio by a step, all kept inside the family"""
    f = math.exp(step)
    out = [dict(s, sb=s["sb"] * f), dict(s, sb=s["sb"] / f), dict(s, sl=s["sl"] * f), dict(s, sl=s["sl"] / f),
           dict(s, hard=None if s["hard"] else 10)]
    if s["family"] in ("F1f", "F1m"):
        r = s["c_slide"] / s["c_stick"] if s["c_stick"] else 0.0
        for ck in (s["c_stick"] * f, s["c_stick"] / f):
            out.append(dict(s, c_stick=ck, c_slide=r * ck))
        for r2 in (r - step / 2, r + step / 2):
            r2 = min(1.0, max(0.0, r2))
            out.append(dict(s, c_slide=r2 * s["c_stick"]))
    res = []
    for x in out:
        x = dict(x)
        x["sb"] = min(SB_RANGE[1], max(SB_RANGE[0], x["sb"]))
        x["sl"] = min(SL_RANGE[1], max(SL_RANGE[0], x["sl"]))
        if x["family"] in ("F1f", "F1m"):
            x["c_stick"] = min(cmax[x["family"]], x["c_stick"])
            x["c_slide"] = min(x["c_slide"], x["c_stick"])
        x = setting(x["family"], x["sb"], x["sl"], x["hard"], x["c_slide"], x["c_stick"])
        if in_family(x, cmax):
            res.append(x)
    return res


# ------------------------------------------------------------------------------------------------- (f) choice
def band_table(store, kn):
    rs = store.replays[kn]
    rows = []
    for rname, joints, op, bound, mid in bi.FIT_RULES:
        key = "hips" if tuple(joints) == bi.HIPS else "head" if tuple(joints) == bi.HEAD else "fit joints" if len(joints) == 4 else joints[0]
        rows.append(dict(replay=rname, joints={j: bi.fracs(rs[rname], (j,)) for j in joints}, band=f"{op} {bound}", midpoint=mid,
                         robot=ROBOT.get((rname, key)), met=bool(bi.fracs(rs[rname], joints)) and bi.holds(bi.fracs(rs[rname], joints), op, bound)))
    for rname, joints, op, bound in bi.PROBE_RULES:
        if rname in rs:
            key = "hips" if tuple(joints) == bi.HIPS else joints[0]
            v = bi.fracs(rs[rname], joints)
            rows.append(dict(replay=rname, probe=True, joints={j: bi.fracs(rs[rname], (j,)) for j in joints}, band=f"{op} {bound}",
                             robot=ROBOT.get((rname, key)), met=bool(v) and bi.holds(v, op, bound)))
    reported = {rn: {j: bi.fracs(rs[rn], (j,)) for j in ("left_knee", "right_knee")} for rn in ("loaded800", "lifted200") if rn in rs}
    left_out = {rn: {j: bi.fracs(rs[rn], (j,)) for j in bi.LEFT_OUT} for rn in rs}
    tilt = {rn: dict(upright=rs[rn]["upright"], max_tilt_gain_deg=rs[rn]["max_tilt_gain_deg"], tilt_at_pose_starts=rs[rn]["tilt_at_pose_starts"],
                     first_tilt_gain_5_10_30_deg=rs[rn]["first_tilt_gain_5_10_30_deg"]) for rn in rs}
    back = {rn: {j: bi.fracs(rs[rn], (j,), out=False) for j in bi.LEG_STEPPING + bi.HEAD} for rn in rs}
    return dict(bands=rows, knees_reported=dict(values=reported, robot=dict(loaded800="0.06 to 0.61", lifted200="0.40 to 0.86")),
                left_out_joints=dict(joints=list(bi.LEFT_OUT), note="right ankle and left knee: reported, not fitted", values=left_out),
                tilt=tilt, return_steps=back, bam_terms=rs["loaded400"]["b2f_terms"])


def choose(store, cmax, fl, val, t_used):
    fams = {f: store.family(f) for f in ("F0", "F1f", "F1m")}
    every = {f: [(kn, j) for kn, j in fm if j["meets_every_band"]] for f, fm in fams.items()}
    common = dict(stage=STAGE, attempt=ATTEMPT, written=now(), wall_min=round(t_used, 1), volt=VOLT_FIT, c_max=cmax,
                  model="asbuilt-20261015, historical: " + bi.HIST_REASON, poses=bi.POSES.name, poses_sha256_16=bi.sha16(bi.POSES),
                  members_tried={f: len(fm) for f, fm in fams.items()},
                  members_meeting_every_band={f: [kn for kn, _ in e] for f, e in every.items()},
                  replays_logged=sum(1 for _ in open(REPLAYS_LOG)) if REPLAYS_LOG.is_file() else 0,
                  first_look_window=fl["constant_friction"]["hold_at_400_and_follow_at_1200"])
    best = {f: dict(name=fm[0][0], setting=store.settings[fm[0][0]], meets_every_band=fm[0][1]["meets_every_band"],
                    missed=fm[0][1]["missed"], shortfall=fm[0][1]["shortfall"], distance=fm[0][1]["distance"],
                    table=band_table(store, fm[0][0])) for f, fm in fams.items() if fm}
    pick = None
    if every["F0"]:
        pick = ("F0", min(every["F0"], key=lambda x: x[1]["distance"]))
    else:
        cand = [(f, min(every[f], key=lambda x: x[1]["distance"])) for f in ("F1f", "F1m") if every[f]]
        if cand:
            pick = min(cand, key=lambda x: x[1][1]["distance"])
    if pick is None:
        wj(OUT / "best.json", dict(common, verdict="NO_MEMBER_MEETS_EVERY_BAND", best_per_family=best))
        return dict(verdict="NO_FIT", best={f: dict(name=b["name"], missed=b["missed"]) for f, b in best.items()})
    fam, (kn, j) = pick
    ch = dict(common, verdict="CHOSEN", family=fam, name=kn, setting=store.settings[kn], distance=j["distance"],
              table=band_table(store, kn), judged=j, best_per_family={f: dict(name=b["name"], meets_every_band=b["meets_every_band"],
                                                                             missed=b["missed"], distance=b["distance"]) for f, b in best.items()},
              frozen="B2H reads this file; nothing in B2F reads B2H (method.choice)")
    wj(OUT / "chosen.json", ch)
    return dict(verdict="CHOSEN", family=fam, name=kn, distance=j["distance"])


# ------------------------------------------------------------------------------------------------- the attempt
def drive():
    T0 = time.time()
    deadline_new = T0 + STOP_NEW_MIN * 60
    status_write(stage="starting", started=now(), state="RUNNING", pid=os.getpid(), verdict=None, error=None)
    hb(f"DRIVE chain pid {os.getpid()} (attempt {ATTEMPT}, at most {WALL_MIN:g} wall minutes)")
    try:
        frozen_contract()
        OUT.mkdir(parents=True, exist_ok=True)
        for f in ("chosen.json", "best.json", "replays.jsonl"):
            assert not (OUT / f).exists(), f"{OUT / f} exists from an earlier run; this attempt writes it fresh"
        status_write(stage="(a) validity")
        val = validity()
        if not val["met"]:
            status_write(stage="(a) validity", state="DONE", verdict="INVALID", wall_min=round((time.time() - T0) / 60, 1))
            hb("DONE chain: INVALID at the validity step; nothing else ran")
            return
        status_write(stage="(b) first look")
        fl = first_look(T0 + FIRST_LOOK_MIN * 60)
        cmax = fl["c_max"]
        store = Store()
        status_write(stage="(c) F0 grid")
        evaluate(store, f0_grid(), "F0 grid", min(deadline_new, T0 + F0_END_MIN * 60))
        status_write(stage="(d) F1f and F1m grids")
        evaluate(store, f1_grids(cmax), "F1 grids", min(deadline_new, T0 + F1_END_MIN * 60))
        rnd, step = 0, math.log(1.5)
        while time.time() < deadline_new:
            rnd += 1
            status_write(stage=f"(e) refinement round {rnd}")
            seeds = []
            for fam in ("F0", "F1f", "F1m"):
                seeds += [store.settings[kn] for kn, _ in store.family(fam)[:4]]
            cand = [n for s in seeds for n in neighbours(s, cmax, step)]
            before = {f: rank_key(store.family(f)[0][1]) for f in ("F0", "F1f", "F1m") if store.family(f)}
            n = evaluate(store, cand, f"refine {rnd} (step {math.exp(step):.3f})", deadline_new)
            after = {f: rank_key(store.family(f)[0][1]) for f in ("F0", "F1f", "F1m") if store.family(f)}
            if n == 0 or after == before:
                step /= 2
                if step < math.log(1.02):
                    hb(f"refinement ends: no better member at step {math.exp(step * 2):.3f}")
                    break
        probe_best(store, T0 + (WALL_MIN - 5) * 60)
        status_write(stage="(f) choice")
        res = choose(store, cmax, fl, val, (time.time() - T0) / 60)
        hb(f"CHOICE {res}")
        status_write(stage="chain", state="DONE", verdict=res["verdict"], result=res, wall_min=round((time.time() - T0) / 60, 1))
        hb("DONE chain")
    except BaseException as e:
        status_write(stage="chain", state="FAILED", error=f"{type(e).__name__}: {e}")
        hb(f"FAILED chain: {type(e).__name__}: {e}")
        raise


# ------------------------------------------------------------------------------------------- MacBook: launch, status
def launch(dry):
    s, h = block()
    info = assert_contract(s, need_open=not dry)
    assert bi.sha16(bi.POSES) == bi.sha16(bi.POSES_GUIDE), f"{bi.POSES} differs from {bi.POSES_GUIDE}"
    assert B2I_REF.is_file(), B2I_REF
    if not dry:
        OUT.mkdir(parents=True, exist_ok=True)
        wj(FROZEN, dict(source="TRAIN-CONTRACT.json", sha256_16=h, frozen=now(), stage=s))
    print(f"contract {CONTRACT} sha256 {h}: B2F method and bands match (attempt {info['attempt_n']}, {info['attempt_verdict']})")
    print(f"(a) validity: F0 off at 7.4 and 7.1 V x loaded P 400/800/1200, F1m at zero the same, F1f at zero loaded P 400 7.4 V; "
          f"against {B2I_REF.relative_to(HERE)}")
    print(f"(b) first look: traces standing and lifted; constant friction {CONST_STEPS} N m on {bf.CONST_JOINTS} at P 400 and 1200")
    print(f"(c) F0 grid {len(f0_grid())} settings; (d) F1f and F1m grids {2 * len(f1_grid('F1f', dict(F1f=1, F1m=1)))} settings; "
          f"each {CORE} at {VOLT_FIT} V, probes {PROBE} when the core bands hold; (e) refinement until minute {STOP_NEW_MIN:g}; "
          f"(f) chosen.json or best.json; {WORKERS} workers; outputs {OUT}")
    remote = f"~/{MIRROR}"
    sh_cmd = "nohup zsh train/b2f_fit.sh chain > /dev/null 2>&1 < /dev/null & echo $!"
    if dry:
        print(f"[dry] would run: zsh {HERE / 'mini.sh'} push; ssh mac-mini 'cd {remote} && {sh_cmd}'; parent pid must be 1")
        return
    r = subprocess.run(["zsh", str(HERE / "mini.sh"), "push"], capture_output=True, text=True)
    if r.returncode:
        sys.exit(f"mini.sh push failed: {r.stderr[-800:]}")
    r = y.ssh(f"cd {remote} && {sh_cmd}")
    pid = r.stdout.strip().splitlines()[-1] if r.stdout.strip() else ""
    assert pid.isdigit(), f"no pid from the mini: {r.stdout!r} {r.stderr!r}"
    time.sleep(3)
    pp = y.ssh(f"ps -o ppid= -p {pid}").stdout.strip()
    print(f"started chain on the mac mini: pid {pid}, parent {pp or 'gone'}" + ("" if pp == "1" else "  (EXPECTED PARENT 1)"))
    print(f"heartbeat: mac-mini:{remote}/{HB.relative_to(EFF)}; status: mac-mini:{remote}/{STATUS.relative_to(EFF)}")


def status():
    remote = f"~/{MIRROR}"
    r = y.ssh(f"cat {remote}/{STATUS.relative_to(EFF)}; echo ===; tail -n 1 {remote}/{HB.relative_to(EFF)}")
    js, _, last = r.stdout.partition("===")
    try:
        s = json.loads(js)
    except ValueError:
        print(f"no status file on the mini ({r.stderr.strip() or 'empty'})")
        return
    print(f"B2F {s.get('state')}: stage {s.get('stage')}, started {s.get('started')}, updated {s.get('updated')}"
          + (f", verdict {s['verdict']}" if s.get("verdict") else "") + (f", error {s['error']}" if s.get("error") else "")
          + f" | last heartbeat: {last.strip()[:300]}")


def pull():
    OUT.mkdir(parents=True, exist_ok=True)
    r = subprocess.run(["rsync", "-a", f"mac-mini:{MIRROR}/{OUT.relative_to(EFF)}/", f"{OUT}/"], capture_output=True, text=True)
    r2 = subprocess.run(["rsync", "-a", f"mac-mini:{MIRROR}/{HB.relative_to(EFF)}", f"{HB}"], capture_output=True, text=True)
    print(r.stdout, r.stderr, r2.stderr, f"exit {r.returncode}/{r2.returncode}; {OUT}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=["chain", "status", "pull", "_drive"])
    ap.add_argument("--dry", action="store_true", help="print the plan; no ssh job, no simulation")
    a = ap.parse_args()
    if a.cmd == "chain":
        launch(a.dry)
    elif a.cmd == "status":
        status()
    elif a.cmd == "pull":
        pull()
    else:
        drive()


if __name__ == "__main__":
    main()
