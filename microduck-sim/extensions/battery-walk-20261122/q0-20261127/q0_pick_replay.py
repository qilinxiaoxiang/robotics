#!/usr/bin/env python3
"""Stage Q0 of battery-walk-20261122/TRAIN-CONTRACT.json (line Q, pick-up on the 918 g body): replay frozen seepick61 and
frozen groundpick61 through a whole pick in the brain sim, with no training, at fixed IMU pitch trims and one ankle lean,
on the current 918 g model and on the 650 mAh control body, with S3 (bw-s3-wh2-skills) as the stand slot.

Harness (reused, not rewritten):
  microduck_rl/cmu/simcheck/noisy_check.py -> cmu/mac/brain_sim_check.py, the seeing-pick replay of
  extensions/flight-20261110/train/accept_seepick.py (walk mode at zero command from 1 s, the pick switched in, wired
  guards, elliptic cone, impratio 10, 12 mm ball), with the robot-condition flags of cmu/simcheck/sim_suite.py
  (base_flags + variant_flags: volt, servo-read drops, sensor noise, BAM friction from cmu/robot-condition.json).
  The fixed pitch trim is skill_yardstick.pitch_trim (KT): the skill policy's inputs 0:3 and 3:6 rotated about y by the
  trim, the stand slot untouched. Positive trim = the policy reads the trunk that much less nose-down.
Per episode (one brain_sim_check run):
  S3 (walk61 = stand61 = bw-s3-wh2-skills, sha fae3bfae) at zero command from 0 to --sp-at 3 s; then the brain's
  seepick mode: phase 0 -> 1 at 1/4 per s, the trained jaw timeline (open 0.02-0.10, close 0.34-0.40, then grip at
  150 mA), the ball (diameter 12 mm, mass and friction drawn per seed from the training ranges) placed at x 0.085 m
  (SP_LANDING_XY 0.087 + dx -0.002) and y uniform in [-0.03, 0.03] per seed; hand-back to walk mode at zero command
  (S3) at phase 0.9 (walk_wired SP_DONE_PHASE); 5 s simulated after the hand-back.
  groundpick61 runs in the same slot and on the same clock and jaw timeline; its body slots 55:61 are zeroed (it was
  trained with them zero, without a jaw or an object).
  Ankle lean: +LEAN rad on the right ankle, -LEAN on the left (model sign, + = body leans forward; bend_feasibility.py),
  added to the skill's goals and hidden from it (its ankle readings and last actions minus the lean, as walk_brain
  hides yaw_off), with the matching IMU offset: trim + degrees(LEAN), so the policy reads the stance it was trained in.
Episode classes (exclusive, in this order): fell_before_skill, fell_back, fell_forward, fell_side (trunk tilt over
60 deg, the KY fall line, after the switch; direction from trunk pitch / roll at that tick), brain_stop (wired guard,
no fall), head_strike (a head geom other than the two beak boxes against the floor over 1 N), no_handback, dropped
(ball not between the beak halves at the end: brain_sim_check held = jaw and upper beak both touching, off the floor,
lifted over 1 cm), unsteady (no 1 s window within 2 deg of the pre-switch stance tilt and |gyro| < 0.3 after the
hand-back), completed.

  python3 q0_pick_replay.py --smoke                 2 episodes, groundpick61 on 918 g, trim 0 (check: KY's backward fall)
  python3 q0_pick_replay.py --sweep [--workers 8]   14 cells x 32 episodes, then the combine
  python3 q0_pick_replay.py --combine out/<run>     the table (q0_result.txt / .json beside this file)
"""
import argparse
import contextlib
import io
import json
import math
import os
import shutil
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
SIM = HERE.parents[2]  # microduck-sim
REPO = Path(os.environ.get("Q0_REPO", SIM / "microduck_rl")).resolve()  # AWS: the unpacked team repo
CMU = REPO / "cmu"
MAC = CMU / "mac"
S3_DIR = Path(os.environ.get("Q0_S3_DIR", CMU / "deploy/runs/bw-s3-wh2-skills/models"))
OVERLAY = CMU / "whole/runtime-overlay/models"
CONTROL_VARIANT = "battery-20261104-w-20261124"
LEAN = 0.11
TRIMS = (0, 2, 6, 10, 14)
EPISODES = 32
SEED0 = 1000
SP_AT = 3.0
SP_AFTER = 5.0
BALL_X = 0.085
Y_JITTER = 0.03
FALL_DEG = 60.0
HEAD_FORCE_N = 1.0
BEAK_R = 0.03  # m from the mouth_tip site: head-mesh floor contacts nearer than this are the beak, not a head strike
SP_FLAGS = ["--stand-s", "0", "--walk-at", "1", "--walk-s", "0", "--wired-guards", "--sp-at", str(SP_AT),
            "--sp-cone", "elliptic", "--sp-impratio", "10", "--sp-shape", "ball", "--sp-size", "0.012",
            "--sp-after", str(SP_AFTER)]
CLASSES = ("fell_before_skill", "fell_back", "fell_forward", "fell_side", "brain_stop", "head_strike", "no_handback",
           "dropped", "unsteady", "completed")


PLACES = ("near", "far")  # near: x 0.085, |y| <= 0.03; far: approach.py's real stops, x U[0.11, 0.15], y U[-0.04, 0.04]
FAR_X, FAR_Y = (0.11, 0.15), 0.04  # 2026-11-27 live arrivals x 0.113-0.149, y -0.037..+0.028 (approach_stops_20261127.json)


def cells():
    out = []
    for place in PLACES:
        sfx = "" if place == "near" else "_far"
        for pol in ("groundpick61", "seepick61"):
            for t in TRIMS:
                out.append(dict(name=f"{pol}_w918_t{t}{sfx}", policy=pol, body="w918", trim=float(t), lean=0.0,
                                place=place))
            out.append(dict(name=f"{pol}_w918_lean011{sfx}", policy=pol, body="w918",
                            trim=round(math.degrees(LEAN), 3), lean=LEAN, place=place))
            out.append(dict(name=f"{pol}_b650_t0{sfx}", policy=pol, body="b650", trim=0.0, lean=0.0, place=place))
    return out


# ------------------------------------------------------------------------------------------------------ worker side
def worker(job):
    """One episode in this process: patch the brain's skill call and add the per-tick probe, then run noisy_check."""
    import numpy as np
    try:  # walk_wired imports pyserial for the robot's port; the sim never opens one (the AWS venv lacks it)
        if os.environ.get("Q0_STUB_SERIAL"):
            raise ImportError
        import serial  # noqa: F401
    except ImportError:
        import types
        sys.modules["serial"] = types.ModuleType("serial")
    sys.path.insert(0, str(MAC))
    import walk_brain
    import brain_sim_check as bsc
    sys.path.insert(0, str(CMU / "simcheck"))
    import noisy_check

    order = walk_brain.OBSERVATION_DOF_ORDER
    ra, la = order.index("right_ankle"), order.index("left_ankle")
    c, s = math.cos(math.radians(job["trim"])), math.sin(math.radians(job["trim"]))
    lean, zero_body = job["lean"], job["policy"] == "groundpick61"
    orig = walk_brain.Brain.run_policy

    def run_policy(self, policy, obs):
        if policy != "seepick":
            return orig(self, policy, obs)
        o = np.array(obs, dtype=np.float32).copy()
        if zero_body:
            o[55:61] = 0.0
        if job["trim"]:
            for i in (0, 3):
                x, z = float(o[i]), float(o[i + 2])
                o[i], o[i + 2] = c * x + s * z, -s * x + c * z
        if lean:
            o[6 + ra] -= lean
            o[6 + la] += lean
            o[34 + ra] -= lean
            o[34 + la] += lean
        a = np.array(orig(self, policy, o), dtype=np.float32).copy()
        if lean:
            a[ra] += lean
            a[la] -= lean
        return a

    walk_brain.Brain.run_policy = run_policy

    class Probe:
        done = False

        def setup(self, m, d, sp, args, trunk):
            import mujoco
            self.m, self.d, self.trunk, self.sp = m, d, trunk, sp
            self.floor = m.geom("floor").id
            beak = {m.geom("jaw_plate_collision").id, m.geom("upper_beak_collision").id}
            self.head = set(sp.head_geoms) - beak
            self.head_names = sorted({m.geom(g).name or f"g{g}" for g in self.head})
            self.f6 = np.zeros(6)
            self.mj = mujoco
            self.t60 = self.dir60 = self.pitch60 = None
            self.strike_t, self.strike_geom, self.strike_n = None, None, 0.0
            self.max_tilt_skill = 0.0
            self.pitch_min = 99.0
            self.tip = m.site("mouth_tip").id
            self.min_tip_r, self.strike_tip_mm = 9.9, None

        def want(self, t, want, brain):
            return want

        def after(self, t, brain, info, tilt):
            if t < SP_AT - 1e-9:
                if tilt > FALL_DEG and self.t60 is None:
                    self.t60, self.dir60 = round(t - SP_AT, 2), "before_skill"
                return
            R = self.d.xmat[self.trunk].reshape(3, 3)
            pitch = -math.degrees(math.asin(max(-1.0, min(1.0, float(R[2, 0])))))
            roll = math.degrees(math.atan2(float(R[2, 1]), float(R[2, 2])))
            if self.t60 is None:
                self.max_tilt_skill = max(self.max_tilt_skill, tilt)
                self.pitch_min = min(self.pitch_min, pitch)
                if tilt > FALL_DEG:
                    self.t60, self.pitch60 = round(t - SP_AT, 2), round(pitch, 1)
                    self.dir60 = "side" if abs(roll) > abs(pitch) else ("backward" if pitch < 0 else "forward")
                    self.mode60 = brain.mode
            if self.t60 is None and self.strike_t is None:
                d = self.d
                for i in range(d.ncon):
                    g1, g2 = d.contact[i].geom1, d.contact[i].geom2
                    if (g1 == self.floor and g2 in self.head) or (g2 == self.floor and g1 in self.head):
                        self.mj.mj_contactForce(self.m, d, i, self.f6)
                        # the head mesh's own front is the beak: a contact within BEAK_R of the mouth tip is the beak
                        # scooping the ball, not a strike (forehead / head shell is farther back)
                        tip_r = float(np.linalg.norm(d.contact[i].pos - d.site_xpos[self.tip]))
                        self.min_tip_r = min(self.min_tip_r, tip_r)
                        if float(self.f6[0]) > HEAD_FORCE_N and tip_r > BEAK_R:
                            g = g2 if g1 == self.floor else g1
                            self.strike_tip_mm = round(tip_r * 1000, 1)
                            self.strike_t = round(t - SP_AT, 2)
                            self.strike_geom = (f"{self.m.geom(g).name or 'g%d' % g}@"
                                                f"{self.m.body(int(self.m.geom_bodyid[g])).name}")
                            self.strike_n = round(float(self.f6[0]), 2)
                            break

    probe = Probe()
    bsc.STORY = probe
    rng = np.random.default_rng(job["seed"])
    if job.get("place", "near") == "far":
        bx, dy = float(rng.uniform(*FAR_X)), float(rng.uniform(-FAR_Y, FAR_Y))
    else:
        bx, dy = BALL_X, float(rng.uniform(-Y_JITTER, Y_JITTER))
    sys.argv = [str(CMU / "simcheck/noisy_check.py")] + job["flags"] + [
        "--models", job["models"], "--seed", str(job["seed"]), "--sp-offset", f"{bx - 0.087:.4f}", f"{dy:.4f}"]
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        noisy_check.main()
    row = json.loads([x for x in buf.getvalue().splitlines() if x.strip()][-1])
    sp = row.get("seepick") or {}
    post = sp.get("post_handback") or {}
    end = sp.get("at_end") or {}
    hb_t = sp.get("handback_from_switch_s")
    fell_t = row.get("fell_at")
    e = dict(seed=job["seed"], ball_x=round(bx, 4), dy=round(dy, 4), t60=probe.t60, dir60=probe.dir60, pitch60=probe.pitch60,
             mode60=getattr(probe, "mode60", None), sim_fell_at=fell_t, sim_fall_dir=row.get("fall_dir"),
             guard_stop=row.get("guard_stop_at"), guard_why=row.get("guard_why"), handback_s=hb_t,
             held_handback=bool((sp.get("at_handback") or {}).get("held")), held_end=bool(end.get("held")),
             end_lift_m=end.get("lift_m"), stable_after_s=post.get("stable_after_s"), peak_tilt_post=post.get("peak_tilt"),
             max_tilt_skill=round(probe.max_tilt_skill, 1), pitch_min=round(probe.pitch_min, 1),
             head_strike_t=probe.strike_t, head_strike_geom=probe.strike_geom, head_strike_n=probe.strike_n, head_strike_tip_mm=probe.strike_tip_mm,
             head_floor_min_tip_mm=round(probe.min_tip_r * 1000, 1) if probe.min_tip_r < 9 else None,
             first_pinched_t=(sp.get("events") or {}).get("first_pinched_t"),
             beak_floor_max_n=(sp.get("events") or {}).get("beak_floor_force_max_n"),
             body=row.get("model"), head_geoms=probe.head_names)
    if e["t60"] is None and fell_t is not None:  # down by trunk height without passing 60 deg
        e["t60"], e["dir60"] = round(fell_t - SP_AT, 2), {"backward": "backward", "forward": "forward"}.get(
            row.get("fall_dir"), "side")
    if e["dir60"] == "before_skill" or (e["t60"] is not None and e["t60"] < 0):
        cls = "fell_before_skill"
    elif e["t60"] is not None:
        cls = {"backward": "fell_back", "forward": "fell_forward"}.get(e["dir60"], "fell_side")
    elif e["guard_stop"] is not None:
        cls = "brain_stop"
    elif e["head_strike_t"] is not None:
        cls = "head_strike"
    elif hb_t is None:
        cls = "no_handback"
    elif not e["held_end"]:
        cls = "dropped"
    elif e["stable_after_s"] is None:
        cls = "unsteady"
    else:
        cls = "completed"
    e["cls"] = cls
    # the same test with head contact left out (the head-mesh floor contacts sit 43-51 mm behind the mouth tip at the
    # pinch, smoke 2026-11-27: chin or forehead, not resolved), reported beside the strict count
    e["completed_no_head_rule"] = cls == "completed" or (cls == "head_strike" and hb_t is not None and e["held_end"]
                                                          and e["stable_after_s"] is not None)
    e["fall_in_skill"] = e["t60"] is not None and e["t60"] >= 0 and (hb_t is None or e["t60"] <= hb_t)
    print(json.dumps(e))


# ------------------------------------------------------------------------------------------------------ driver side
def flags_for(body, out):
    sys.path.insert(0, str(CMU / "simcheck"))
    import sim_suite
    base = sim_suite.base_flags(str(CMU / "robot-condition.json"))
    var = sim_suite.variant_flags("current" if body == "w918" else CONTROL_VARIANT)
    if body != "w918":
        # the KY rebuilt 650 mAh manifest carries no visual_variant; its pack is the 2026-11-04 650 mAh backpack, so a
        # copy with visual_variant battery-20261104 (masses unchanged) goes to the run folder
        i = var.index("--manifest")
        man = json.loads(Path(var[i + 1]).read_text())
        man["visual_variant"] = "battery-20261104"
        cp = out / "manifests" / f"{CONTROL_VARIANT}.json"
        cp.parent.mkdir(parents=True, exist_ok=True)
        cp.write_text(json.dumps(man, indent=1))
        var[i + 1] = str(cp)
        i = var.index("--historical-model")
        var[i + 1] = "Q0 control cell: the 650 mAh body the robot held its bend and pick on (2026-11-02..11-17)"
    return ["--model", "asbuilt"] + var + base + SP_FLAGS


def models_dir(out, policy):
    d = out / "models" / policy
    d.mkdir(parents=True, exist_ok=True)
    for slot in ("walk61.onnx", "stand61.onnx"):
        shutil.copyfile(S3_DIR / "walk61.onnx", d / slot)
    shutil.copyfile(OVERLAY / f"{policy}.onnx", d / "seepick61.onnx")
    return d


def summarise(eps):
    s = {k: sum(e["cls"] == k for e in eps) for k in CLASSES}
    back = sorted(e["t60"] for e in eps if e["cls"] == "fell_back")
    back_skill = [e for e in eps if e["cls"] == "fell_back" and e["fall_in_skill"]]
    s.update(n=len(eps), backward_falls=len(back), backward_skill_falls=len(back_skill),
             backward_fall_t_median=back[len(back) // 2] if back else None,
             backward_fall_t_range=[back[0], back[-1]] if back else None,
             held_at_handback=sum(e["held_handback"] for e in eps), held_at_end=sum(e["held_end"] for e in eps),
             head_strikes=sum(e["head_strike_t"] is not None for e in eps),
             completed_no_head_rule=sum(e["completed_no_head_rule"] for e in eps),
             handback_s_median=sorted(e["handback_s"] for e in eps if e["handback_s"] is not None)[
                 sum(e["handback_s"] is not None for e in eps) // 2] if any(e["handback_s"] is not None for e in eps)
             else None)
    return s


def heartbeat(out, state, done, total, note):
    (out / "heartbeat.json").write_text(json.dumps(dict(state=state, cells_done=done, cells_total=total, note=note,
                                                        updated=time.strftime("%Y-%m-%dT%H:%M:%S%z"))))


def run_cells(a, todo, out):
    py = sys.executable
    env = dict(os.environ, MICRODUCK_IMU_PITCH_TRIM="4.0", PYTHONUNBUFFERED="1")
    (out / "cells").mkdir(parents=True, exist_ok=True)
    (out / "logs").mkdir(parents=True, exist_ok=True)
    mdirs = {p: models_dir(out, p) for p in {c["policy"] for c in todo}}
    heartbeat(out, "RUNNING", 0, len(todo), "started")
    t_all = time.time()
    for k, c in enumerate(todo):
        path = out / "cells" / f"{c['name']}.json"
        if path.exists() and not a.redo:
            continue
        flags = flags_for(c["body"], out)
        jobs = [dict(c, seed=SEED0 + i, flags=flags, models=str(mdirs[c["policy"]])) for i in range(a.episodes)]
        t0 = time.time()

        def one(job):
            r = subprocess.run([py, str(Path(__file__).resolve()), "--worker", json.dumps(job)], capture_output=True,
                               text=True, env=env, cwd=str(REPO))
            with open(out / "logs" / f"{c['name']}_s{job['seed']}.err", "w") as f:
                f.write(r.stderr[-4000:])
            try:
                return json.loads(r.stdout.strip().splitlines()[-1])
            except (IndexError, ValueError):
                return dict(seed=job["seed"], cls="error", error=(r.stderr or r.stdout)[-800:])

        with ThreadPoolExecutor(a.workers) as ex:
            eps = list(ex.map(one, jobs))
        bad = [e for e in eps if e.get("cls") == "error"]
        if bad:
            heartbeat(out, "FAILED", k, len(todo), f"{c['name']}: {len(bad)} episodes failed: {bad[0]['error'][-300:]}")
            print(f"FAILED {c['name']}: {bad[0]['error']}", flush=True)
            return 1
        rec = dict(cell=c, flags=flags, sp_at=SP_AT, sp_after=SP_AFTER, seeds=[SEED0, SEED0 + a.episodes - 1],
                   episodes=eps, summary=summarise(eps), wall_s=round(time.time() - t0, 1),
                   time=time.strftime("%Y-%m-%dT%H:%M:%S"))
        path.write_text(json.dumps(rec, indent=1))
        s = rec["summary"]
        print(f"{time.strftime('%H:%M:%S')} {c['name']}: completed {s['completed']}/{s['n']}, backward falls "
              f"{s['backward_falls']} (median {s['backward_fall_t_median']} s), classes "
              f"{ {x: s[x] for x in CLASSES if s[x]} } ({rec['wall_s']} s)", flush=True)
        heartbeat(out, "RUNNING", k + 1, len(todo), f"{c['name']} done")
    heartbeat(out, "DONE", len(todo), len(todo), f"all cells, {round(time.time() - t_all)} s")
    return 0


def combine(d, out_txt, out_json):
    recs = {json.loads(p.read_text())["cell"]["name"]: json.loads(p.read_text()) for p in sorted(Path(d).glob(
        "cells/*.json"))}
    lines = [f"Q0 pick replay ({time.strftime('%Y-%m-%d %H:%M')}), {d}: frozen pick policies, brain sim (noisy_check -> "
             f"brain_sim_check seepick mode), robot conditions, S3 stand slot, ball x {BALL_X} |y| <= {Y_JITTER}, "
             f"{SP_AFTER} s under S3 after the hand-back; classes in order: {', '.join(CLASSES)}"]
    rows = []
    for c in cells():
        r = recs.get(c["name"])
        if r is None:
            lines.append(f"{c['name']:26s} MISSING")
            continue
        s = r["summary"]
        rows.append(dict(name=c["name"], cell=c, summary=s))
        cls = " ".join(f"{x}={s[x]}" for x in CLASSES if s[x])
        lines.append(f"{c['name']:26s} trim {c['trim']:+5.2f} lean {c['lean']:.2f}: completed {s['completed']:2d}/"
                     f"{s['n']}, backward falls {s['backward_falls']:2d}/{s['n']} (in skill {s['backward_skill_falls']}),"
                     f" median {s['backward_fall_t_median']} s range {s['backward_fall_t_range']}; held at hand-back "
                     f"{s['held_at_handback']}, at end {s['held_at_end']}; head strikes {s['head_strikes']} (completed without the head "
                     f"rule {s['completed_no_head_rule']}); {cls}")
    get = lambda n: (recs.get(n) or {}).get("summary")  # noqa: E731
    gk, g650, s650 = get("groundpick61_w918_t0"), get("groundpick61_b650_t0"), get("seepick61_b650_t0")
    verdict = dict()
    if gk and g650 and s650:
        ky = gk["backward_falls"] >= 19
        ctl = g650["completed"] >= 24 and s650["completed"] >= 24
        verdict.update(ky_repeat=ky, controls_complete=ctl, usable=ky and ctl)
        lines.append(f"yardstick: 918 g groundpick61 trim 0 backward falls {gk['backward_falls']}/32 (need >= 19) -> "
                     f"{'yes' if ky else 'NO'}; 650 mAh controls completed groundpick61 {g650['completed']}/32, seepick61 "
                     f"{s650['completed']}/32 (need >= 24 each) -> {'yes' if ctl else 'NO'}; "
                     f"{'USABLE' if ky and ctl else 'KILL (controls do not repeat the robot rankings)'}")
        starts = []
        for pol in ("groundpick61", "seepick61"):
            ctrl = get(f"{pol}_w918_t0")
            for r in rows:
                if r["cell"]["policy"] == pol and r["cell"]["body"] == "w918" and r["name"] != f"{pol}_w918_t0" \
                        and r["cell"].get("place", "near") == "near":
                    if r["summary"]["backward_falls"] <= 16:
                        starts.append(dict(name=r["name"], backward=r["summary"]["backward_falls"],
                                           completed=r["summary"]["completed"],
                                           control_backward=ctrl["backward_falls"] if ctrl else None))
        best = {}
        for place in PLACES:
            b = max((r for r in rows if r["cell"]["body"] == "w918" and r["cell"].get("place", "near") == place),
                    key=lambda r: (r["summary"]["completed"], -r["summary"]["backward_falls"]), default=None)
            best[place] = None if b is None else dict(name=b["name"], completed=b["summary"]["completed"],
                                                      backward=b["summary"]["backward_falls"])
        verdict.update(q1_starts=starts, best_cell=best)
        lines.append(f"near-ball offset cells with backward falls <= 16/32: {[x['name'] for x in starts] or 'none'}; "
                     f"best 918 g cell by completed then fewest backward falls: {best}")
    Path(out_txt).write_text("\n".join(lines) + "\n")
    Path(out_json).write_text(json.dumps(dict(dir=str(d), verdict=verdict, rows=rows), indent=1))
    print("\n".join(lines))
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--worker", default=None, help=argparse.SUPPRESS)
    ap.add_argument("--smoke", action="store_true")
    ap.add_argument("--sweep", action="store_true")
    ap.add_argument("--combine", default=None)
    ap.add_argument("--only", default="", help="comma-separated cell names")
    ap.add_argument("--episodes", type=int, default=EPISODES)
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--run", default="bw-q0-1")
    ap.add_argument("--redo", action="store_true")
    ap.add_argument("--out-root", default=str(HERE / "out"), help="where out/<run> goes (AWS: $OUT)")
    a = ap.parse_args()
    if a.worker:
        return worker(json.loads(a.worker))
    if a.combine:
        return combine(Path(a.combine), Path(a.combine) / "q0_result.txt", Path(a.combine) / "q0_result.json")
    if a.smoke:
        out = Path(a.out_root) / f"{a.run}-smoke"
        a.episodes = 2
        rc = run_cells(a, [c for c in cells() if c["name"] == "groundpick61_w918_t0"], out)
        r = json.loads((out / "cells/groundpick61_w918_t0.json").read_text()) if rc == 0 else None
        if r:
            print(json.dumps(r["summary"]))
            for e in r["episodes"]:
                print({k: e[k] for k in ("seed", "dy", "cls", "t60", "dir60", "pitch60", "mode60", "guard_stop",
                                         "handback_s", "held_end", "head_strike_geom", "body")})
        return rc
    if a.sweep:
        out = Path(a.out_root) / a.run
        todo = [c for c in cells() if not a.only or c["name"] in a.only.split(",")]
        rc = run_cells(a, todo, out)
        if rc == 0:
            combine(out, out / "q0_result.txt", out / "q0_result.json")
        return rc
    ap.error("one of --smoke, --sweep, --combine")


if __name__ == "__main__":
    sys.exit(main() or 0)
