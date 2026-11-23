"""Robot attempt vs its sim replays (gap_run.sh), metric by metric, and the ranking of mismatches.

Per attempt: robot value, sim median and range over the seeds. Per metric: share of attempts whose robot value lies
outside the sim seeds' range (min..max) and the median z = (robot - sim mean) / sim seed sd (floor: 5 % of |sim mean|
or a small absolute floor). Ranked by the outside share, then |z|. Sim fall = first walk-mode tick with tilt > 30 deg
after the first press; fall time from the first press; direction from brain_sim_check's final line.
Usage: python3 compare.py [VARIANT ...]   (default base; several variants print a fall/metric line per variant)
"""
import glob
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from gap_metrics import attempt_metrics, sim_yaw  # noqa: E402

WALK_AT = 6.0
METRICS = ["leg_rms", "jumps_s", "pitch_mean", "pitch_sd", "roll_mean", "roll_sd", "drift_dps", "turn_dps",
           "turn_ratio", "turn_eff", "hy_rms", "step_hz"]
FLOOR = dict(leg_rms=0.05, jumps_s=0.5, pitch_mean=1.0, pitch_sd=0.3, roll_mean=1.0, roll_sd=0.3, drift_dps=1.0,
             turn_dps=2.0, turn_ratio=0.05, turn_eff=0.02, hy_rms=0.05, step_hz=0.1)


def replay_cmd(rep):
    def f(r):
        s, c = r["t"] - WALK_AT, {}
        for rt, rc in rep:
            if s >= rt:
                c = rc
        if c.get("mode") != "walk":
            return (0.0, 0.0, 0.0)
        return (float(c.get("vx") or 0), float(c.get("vy") or 0), float(c.get("vtheta") or 0))
    return f


def sim_run(path, rep, first_press, end_s, metric_end):
    rows = []
    with open(path) as fh:
        for line in fh:
            try:
                rows.append(json.loads(line))
            except ValueError:
                pass
    fall = None
    out = path[:-6] + ".out"
    fin = {}
    for line in open(out):
        if line.startswith("{\"model\""):
            fin = json.loads(line)
    seg = []
    for r in rows:
        if r["t"] < WALK_AT or r["t"] > WALK_AT + end_s:
            continue
        gb = r.get("gb")
        if not gb:
            continue
        p, ro = math.degrees(math.atan2(gb[0], -gb[2])), math.degrees(math.atan2(gb[1], -gb[2]))
        if math.hypot(p, ro) > 30:
            fall = dict(t=round(r["t"] - WALK_AT - first_press, 2), dir=fin.get("fall_dir"))
            break
        if r.get("mode") == "walk" and r["t"] - WALK_AT <= metric_end:
            seg.append(r)
    m = attempt_metrics(seg, sim_yaw(seg), t_base=WALK_AT, cmd_of=replay_cmd(rep)) if seg else {}
    if fall is None and fin.get("fell_at") is not None and fin["fell_at"] < WALK_AT + end_s:
        fall = dict(t=round(fin["fell_at"] - WALK_AT - first_press, 2), dir=fin.get("fall_dir"))
    m["fall"] = fall
    return m


def load_variant(var, robot):
    res = {}
    for a in robot:
        if a["kind"] != "walk":
            continue
        rep = json.load(open(os.path.join(HERE, a["replay"])))
        runs = []
        for p in sorted(glob.glob(os.path.join(HERE, "sim", var, a["id"] + "_s*.jsonl"))):
            runs.append(sim_run(p, rep, a["first_press_s"], a["replay_s"], a["metric_end_s"]))
        res[a["id"]] = runs
    return res


def group(a):
    if a["cls"] == "straight":
        return "paused straight" if a.get("pause_s", 0) > 0.5 else "direct straight"
    return a["cls"]


def stats(robot, res):
    rows = {}
    for k in METRICS:
        out_n = n = 0
        zs, rv, sv = [], [], []
        for a in robot:
            if a["kind"] != "walk" or not res.get(a["id"]):
                continue
            r = (a.get("m") or {}).get(k)
            s = [x.get(k) for x in res[a["id"]] if x.get(k) is not None]
            if r is None or len(s) < 2:
                continue
            s = np.array(s, float)
            n += 1
            out_n += int(r < s.min() or r > s.max())
            sd = max(s.std(), FLOOR[k], 0.05 * abs(s.mean()))
            zs.append((r - s.mean()) / sd)
            rv.append(r)
            sv.append(float(np.median(s)))
        if n:
            rows[k] = dict(n=n, outside=out_n / n, z=float(np.median(zs)), robot=float(np.median(rv)),
                           sim=float(np.median(sv)))
    return rows


def main():
    variants = sys.argv[1:] or ["base"]
    robot = json.load(open(os.path.join(HERE, "robot_attempts.json")))
    walks = [a for a in robot if a["kind"] == "walk"]
    for var in variants:
        res = load_variant(var, robot)
        print(f"=== variant {var}")
        nf_r = nf_s = ns = 0
        for a in walks:
            runs = res.get(a["id"]) or []
            sf = [x["fall"] for x in runs if x.get("fall")]
            nf_r += a["outcome"] == "fell"
            nf_s += len(sf)
            ns += len(runs)
            rm = a.get("m") or {}
            sm = lambda k: (np.median([x[k] for x in runs if x.get(k) is not None])  # noqa: E731
                            if any(x.get(k) is not None for x in runs) else None)
            fmt = lambda v: "-" if v is None else f"{v:.2f}"  # noqa: E731
            print(f"{a['id']:16s} {a['set']} {a['clamp']:4s} {a['cls']:8s} robot {a['outcome']:6s} "
                  f"t {a['fall']['t'] if a.get('fall') else '-'} {a['fall']['dir'] if a.get('fall') else ''} | "
                  f"sim fell {len(sf)}/{len(runs)} t {[x['t'] for x in sf]} {sorted({x['dir'] for x in sf if x['dir']})} | "
                  f"yaw/press r {rm.get('yaw_per_press')} s {[x.get('yaw_per_press') for x in runs][:2]} | "
                  f"leg {fmt(rm.get('leg_rms'))}/{fmt(sm('leg_rms'))} jumps {fmt(rm.get('jumps_s'))}/{fmt(sm('jumps_s'))} "
                  f"slip s {fmt(sm('slip_mm_s'))} mm/s {fmt(sm('slip_yaw_dps'))} dps")
        print(f"falls: robot {nf_r}/{len(walks)} attempts, sim {nf_s}/{ns} runs")
        for g in ("direct straight", "paused straight", "left", "right", "mixed"):
            A = [a for a in walks if group(a) == g]
            if not A:
                continue
            runs = [x for a in A for x in (res.get(a["id"]) or [])]
            line = (f"  [{g}] n {len(A)}  falls robot {sum(a['outcome'] == 'fell' for a in A)}/{len(A)} "
                    f"sim {sum(bool(x.get('fall')) for x in runs)}/{len(runs)}")
            for k in ("leg_rms", "jumps_s", "pitch_sd", "roll_sd", "roll_mean", "drift_dps", "turn_ratio", "step_hz",
                      "hy_rms", "slip_mm_s", "slip_yaw_dps"):
                rv = [a["m"][k] for a in A if (a.get("m") or {}).get(k) is not None]
                sv = [x[k] for x in runs if x.get(k) is not None]
                if sv:
                    line += f"  {k} {np.median(rv):.2f}/{np.median(sv):.2f}" if rv else f"  {k} -/{np.median(sv):.2f}"
            print(line)
        print("  ranking over the direct-start attempts (paused straight starts excluded: the sim freezes there)")
        st = stats([a for a in robot if a["kind"] != "walk" or group(a) != "paused straight"], res)
        for k, v in sorted(st.items(), key=lambda kv: (-kv[1]["outside"], -abs(kv[1]["z"]))):
            print(f"  {k:11s} outside {v['outside']:.2f} (n {v['n']})  z {v['z']:+6.1f}  robot med {v['robot']:.2f}  "
                  f"sim med {v['sim']:.2f}")
        cur = [a["m"] for a in walks if a.get("m") and a["m"].get("cur_knee") is not None]
        tau = [x for a in walks for x in (res.get(a["id"]) or []) if x.get("tau_knee") is not None]
        if cur and tau:
            print(f"  current robot ankle {np.median([c['cur_ankle'] for c in cur]):.0f} mA knee "
                  f"{np.median([c['cur_knee'] for c in cur]):.0f} mA | sim torque rms ankle "
                  f"{np.median([x['tau_ankle'] for x in tau]):.3f} knee {np.median([x['tau_knee'] for x in tau]):.3f} N m")
        sl = [x for a in walks for x in (res.get(a["id"]) or []) if x.get("slip_mm_s") is not None]
        if sl:
            for c in ("straight", "left", "right"):
                xs = [x for a in walks if a["cls"] == c for x in (res.get(a["id"]) or []) if x.get("slip_mm_s") is not None]
                if xs:
                    print(f"  sim foot slip {c}: {np.median([x['slip_mm_s'] for x in xs]):.1f} mm/s, foot yaw "
                          f"{np.median([x['slip_yaw_dps'] for x in xs]):.1f} deg/s in contact")


if __name__ == "__main__":
    main()
