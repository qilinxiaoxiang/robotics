"""Fixed (open-loop) stand for the new battery backpack (2026-11-22). Shawn: "那你调一下fix stand呗".

The fixed stand is pi/stand_pose.py STAND_POSE: NEUTRAL legs, neck 0.25, both ankles tilt the body back by ANKLE_BACK.
ANKLE_BACK 0.060 was tuned on the robot on 2026-11-21 with the charger backpack (stood level, gravity x -0.01; at 0 it
leaned about 8 deg forward and tipped forward). On the new backpack (2S 3000 mAh, 177.5 g behind the hips) the sim's
current model tips backward at 0.7 s at 0.060.

Stages (each case starts from stand61's measured pose, ramps 2 s to the candidate as walk_brain does, holds T s at
KP 400 with the whole-robot COM moved dx mm by the comsim mass pair):
  cal   charger backpack (cmu plugged manifest): ANKLE_BACK 0 and 0.060 over dx, to find the COM offset at which the sim
        reproduces the robot's 11-21 readings (0 tips forward, 0.060 rests level).
  new   new backpack (cmu battery-v2m5-20261121 manifest): ANKLE_BACK sweep over the calibrated dx band.
  direct / caldirect  as new / cal, but the robot is set down already in the candidate pose (feet flat, no ramp
        from stand61): the new backpack falls backward out of stand61 during the ramp at every ankle value.
  grid-<model>-<entry>  model charger | battery (2026-11-04 robot, 650 mAh pack: Fixed stand at ankle 0 read gravity x
        -0.01 to -0.11 on 11-02/11-04) | new; entry ramp | direct | switch (8 s of balanced stand, stand61 at zero
        command, then the switch to Fixed stand, as the robot does it).
  push  new backpack: the chosen values with 0.1 m/s pushes both ways and friction 0.4.
  walk  new backpack: walk mode at zero command (stand61) takes over after 8 s of fixed stand.

  ~/.venvs/microduck-dyn/bin/python ankle_search.py <stage> [--dx -1,0,1] [--ankle 0.0,0.03] [--workers N]
Sim only; results/<stage>.jsonl.
"""
import argparse, json, multiprocessing as mp, os, sys

SIM_PYTHON = os.path.expanduser("~/.venvs/microduck-dyn/bin/python")
if os.path.realpath(sys.prefix) != os.path.realpath(os.path.dirname(os.path.dirname(SIM_PYTHON))):
    os.execv(SIM_PYTHON, [SIM_PYTHON, os.path.abspath(__file__)] + sys.argv[1:])
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "stand-gap-20261021"))
RES = os.path.join(HERE, "results")
MANIFESTS = os.path.join(HERE, "..", "..", "..", "..", "microduck_rl", "cmu", "model", "manifests")
MODEL = {"charger": "plugged.json", "battery": "battery-20261104.json", "new": "battery-v2m5-20261121.json"}
S61 = json.load(open(os.path.join(HERE, "..", "stand-saddle-20261026", "stand61_real_1026.json")))
NECK = 0.25


def pose(ankle_back):
    import comsim
    p = dict(comsim.S.NEUTRAL, neck_pitch=NECK)
    p["right_ankle"] = comsim.S.NEUTRAL["right_ankle"] - ankle_back
    p["left_ankle"] = comsim.S.NEUTRAL["left_ankle"] + ankle_back
    return p


def job(spec):
    import comsim
    model, label, ankle, dx, kw = spec
    comsim.S.MANIFEST = os.path.abspath(os.path.join(MANIFESTS, MODEL[model]))
    kw = dict(kw)
    start = pose(ankle) if kw.pop("direct", False) else dict(S61)
    if kw.pop("switch", False):   # balanced stand (stand61, walk mode at zero command) from t=0, then Fixed stand
        kw.update(walk_at=0.1, walk_s=8.0)   # stand_sim needs one stand tick before walk mode (p_hold)
    r = comsim.run(pose(ankle), dx, start=start, **kw)
    tr = r.pop("trace") or []
    r.update(model=model, label=label, ankle_back=ankle, dx_mm=dx,
             pitch_trace=[(round(t, 2), round(p, 2)) for t, _, p, _ in tr[::10]])
    r.pop("start", None)
    return r


def floats(s, default):
    return [float(x) for x in s.split(",")] if s else default


def specs(stage, dxs, ankles):
    if stage == "cal":
        return [("charger", f"cal a{a:+.3f}", a, dx, dict(T=20)) for a in floats(ankles, [0.0, 0.06])
                for dx in floats(dxs, [-3.0, -2.0, -1.0, 0.0, 1.0, 2.0, 3.0, 4.0, 5.0])]
    if stage == "new":
        return [("new", f"new a{a:+.3f}", a, dx, dict(T=20)) for a in floats(ankles, [-0.06, -0.03, 0.0, 0.02, 0.04, 0.06])
                for dx in floats(dxs, [0.0, 1.0, 2.0])]
    if stage in ("direct", "caldirect"):
        model = "new" if stage == "direct" else "charger"
        return [(model, f"{stage} a{a:+.3f}", a, dx, dict(T=20, direct=True))
                for a in floats(ankles, [-0.12, -0.10, -0.08, -0.06, -0.04, -0.02, 0.0])
                for dx in floats(dxs, [0.0, 0.5, 1.0, 1.5])]
    if stage.startswith("grid-"):   # grid-<model>-<entry>, entry ramp (from stand61 at rest) | direct | switch
        _, model, entry = stage.split("-")
        kw = dict(T=30) if entry == "switch" else dict(T=20)
        if entry != "ramp":
            kw[entry] = True
        return [(model, f"{model}-{entry} a{a:+.3f}", a, dx, kw)
                for a in floats(ankles, [-0.06, -0.04, -0.02, 0.0, 0.03, 0.06])
                for dx in floats(dxs, [-1.0, 0.0, 1.0])]
    if stage == "push":
        out = []
        for a in floats(ankles, [0.0]):
            for dx in floats(dxs, [1.0]):
                out += [("new", f"push{dv:+.2f} a{a:+.3f}", a, dx, dict(T=30, push=(15.0, dv), direct=True))
                        for dv in (0.1, -0.1, 0.05, -0.05)]
                out.append(("new", f"mu0.4 a{a:+.3f}", a, dx, dict(T=30, friction=0.4, direct=True)))
        return out
    if stage == "walk":
        return [("new", f"walk a{a:+.3f}", a, dx, dict(T=20, walk_at=8.0, walk_s=12.0))
                for a in floats(ankles, [0.0]) for dx in floats(dxs, [1.0])]
    raise SystemExit(f"unknown stage {stage}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("stage")
    ap.add_argument("--dx", default="")
    ap.add_argument("--ankle", default="")
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--tag", default="")
    a = ap.parse_args()
    os.makedirs(RES, exist_ok=True)
    out = os.path.join(RES, a.stage + (f"-{a.tag}" if a.tag else "") + ".jsonl")
    with mp.get_context("spawn").Pool(a.workers) as pool, open(out, "w") as f:
        for r in pool.imap_unordered(job, specs(a.stage, a.dx, a.ankle)):
            f.write(json.dumps(r) + "\n"); f.flush()
            print(r["label"], "dx", r["dx_mm"], "fell", r.get("fell_at"), "end", r.get("end_pitch"),
                  "max5", r.get("max_tilt_after_5s"), flush=True)
