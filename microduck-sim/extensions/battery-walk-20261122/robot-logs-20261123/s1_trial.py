"""S1 (bw-s1-cur-s1) first robot trial, 2026-11-23: per-attempt rows and summary.

Reuses c1_robot_vs_sim.attempts (IMU tilt > 30 deg decides a fall) and fall-anatomy-20261123/fall_anatomy.py
(per-fall window metrics, failure type, first-seconds metrics). Read-only, streamed. Runs on the Mac mini.
Usage: python s1_trial.py LOG.jsonl OUT.out
Writes s1_trial_rows.jsonl and s1_trial_summary.txt beside this file.
"""
import json
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
W = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(W, "fall-anatomy-20261123"))
import fall_anatomy as fa  # noqa: E402

c1, ra = fa.c1, fa.ra
LOG, OUT = sys.argv[1], sys.argv[2]


def hms(t):
    return time.strftime("%H:%M:%S", time.localtime(t))


def press_runs(rows):
    """[(t_start, t_end, cmd)] runs of nonzero walk commands; a gap > 0.1 s or a command change splits a run."""
    runs, cur = [], None
    for r in rows:
        c = r.get("cmd") or {}
        if r.get("mode") == "walk" and ra.nz(c):
            key = (round(float(c.get("vx") or 0), 3), round(float(c.get("vy") or 0), 3),
                   round(float(c.get("vtheta") or 0), 3))
            if cur and r["t"] - cur[1] <= 0.1 and key == cur[2]:
                cur[1] = r["t"]
            else:
                if cur:
                    runs.append(tuple(cur))
                cur = [r["t"], r["t"], key]
    if cur:
        runs.append(tuple(cur))
    return runs


def main():
    A = list(c1.attempts(LOG))
    spans, data = fa.stream_spans(LOG, [(a["t0"] - fa.WIN - 0.5, a["t1"] + 0.1) for a in A])
    span_rows = {s: d for s, d in zip(spans, data)}
    # first nonzero command in the brain session (walk slot rule: before it, zero command runs stand61)
    first_step = None
    with open(LOG, "rb") as f:
        for raw in f:
            try:
                r = json.loads(raw)
            except ValueError:
                continue
            if r.get("mode") == "walk" and ra.nz(r.get("cmd")):
                first_step = r["t"]
                break
    rows = []
    for k, a in enumerate(A):
        S = span_rows[(a["t0"] - fa.WIN - 0.5, a["t1"] + 0.1)]
        fall_t = a["t0"] + a["fall"]["t"] if a.get("fall") else None
        win = [r for r in S if r["mode"] == "walk" and r.get("torque") and r.get("gb") and a["t0"] <= r["t"]
               and (fall_t is None or r["t"] < fall_t) and r["t"] <= a["t1"]]
        pressed = [r for r in win if ra.nz(r["cmd"])]
        if a["kind"] == "stand":
            kind = "stand_s1" if (first_step is not None and a["t0"] > first_step) else "stand_stand61"
        else:
            kind = ra.klass([r["cmd"] for r in pressed]) if pressed else "walk(no press rows)"
        runs = press_runs(win)
        cmds = sorted({(rn[2][0], rn[2][2]) for rn in runs})
        last_nz = pressed[-1]["t"] if pressed else None
        rec = dict(idx=k, t0=hms(a["t0"]), t0_epoch=round(a["t0"], 2), t1=hms(a["t1"]), kind=kind,
                   cmds_vx_vtheta=cmds, presses=len(runs), dur=a["dur"], outcome=a["outcome"],
                   policy_field=a.get("policy"), max_tilt=round(a.get("max_tilt", 0), 1),
                   pressed_s=round(sum(rn[1] - rn[0] + 0.02 for rn in runs), 2))
        # zero-command time on the walk slot after the last press (S1 at zero command)
        if last_nz is not None:
            end = fall_t if fall_t is not None else a["t1"]
            rec["zero_cmd_after_last_press_s"] = round(end - last_nz, 2)
        if fall_t is not None:
            pre = [r for r in S if r["t"] < fall_t]
            pr_ = [r for r in pre if ra.nz(r.get("cmd")) and r["t"] >= a["t0"]]
            ps = None
            if pr_:
                ps = pr_[-1]["t"]
                for r in reversed(pr_):
                    if ps - r["t"] > 0.1:
                        break
                    ps = r["t"]
            at = [r for r in S if r["t"] >= fall_t][:1]
            cmd_at = at[0].get("cmd") if at else None
            rec["fall"] = dict(t=hms(fall_t), t_from_start=a["fall"]["t"], dir=a["fall"]["dir"],
                               in_break=a["fall"]["in_break"],
                               t_from_last_press_start=None if ps is None else round(fall_t - ps, 2),
                               t_after_last_nonzero=None if last_nz is None else round(fall_t - last_nz, 2),
                               released=not ra.nz(cmd_at), cmd_at_fall=cmd_at,
                               mode_at_fall=at[0].get("mode") if at else None)
            rec["pre"] = fa.window_metrics(S, fall_t, True)
            rec["ftype"] = fa.ftype(rec)
        # per press, first <= 3 s
        rec["press_first"] = []
        for rn in runs:
            lim = (fall_t - fa.LEAD_END) if fall_t else rn[1] + 0.02
            m = fa.first_metrics(win, rn[0], min(lim, rn[1] + 0.02), True)
            m.update(t0=hms(rn[0]), vx=rn[2][0], vtheta=rn[2][2], len_s=round(rn[1] - rn[0] + 0.02, 2))
            rec["press_first"].append(m)
        bv = [r["battery_dv"] for r in win if r.get("battery_dv")]
        rec["supply_v"] = round(float(np.median(bv)) / 10, 2) if bv else None
        lm = [r for r in S if a["t0"] <= r["t"] <= a["t1"]]
        rows.append(rec)
    # left-turn attempts: second-to-last is hand-assisted (Shawn's note)
    lefts = [r for r in rows if r["kind"] == "left"]
    if len(lefts) >= 2:
        lefts[-2]["hand_assisted"] = True
        lefts[-2]["note"] = "Shawn: second-to-last left turn steadied by hand at the end"
    with open(os.path.join(HERE, "s1_trial_rows.jsonl"), "w") as f:
        for r in rows:
            f.write(json.dumps(r) + "\n")
    # whole-log stats: loop time, imu age, mode counts, battery
    loop, ages, modes, bat, ts = [], [], {}, [], []
    with open(LOG, "rb") as f:
        for raw in f:
            try:
                r = json.loads(raw)
            except ValueError:
                continue
            ts.append(r["t"])
            modes[r.get("mode")] = modes.get(r.get("mode"), 0) + 1
            if r.get("mode") == "walk":
                if r.get("loop_ms") is not None:
                    loop.append(r["loop_ms"])
                if r.get("imu_age") is not None:
                    ages.append(r["imu_age"])
                if r.get("battery_dv"):
                    bat.append(r["battery_dv"] / 10)
    gaps = np.diff(ts)
    info = dict(first_step=hms(first_step) if first_step else None, log_start=hms(ts[0]), log_end=hms(ts[-1]),
                modes=modes, walk_loop_ms_med=round(float(np.median(loop)), 1) if loop else None,
                walk_loop_ms_p99=round(float(np.percentile(loop, 99)), 1) if loop else None,
                walk_imu_age_max=round(max(ages), 3) if ages else None,
                walk_imu_age_gt01=int(sum(x > 0.1 for x in ages)),
                tick_gaps_gt05=[(hms(ts[i]), round(float(g), 2)) for i, g in enumerate(gaps) if g > 0.5],
                battery_walk=(round(max(bat), 1), round(min(bat), 1)) if bat else None)
    lines = [ln.rstrip("\n") for ln in open(OUT, errors="replace")]
    info["out_events"] = [ln for ln in lines if any(s in ln for s in ("LOST", "IMU back", "STOP", "Warning", "Traceback",
                                                                       "Error", "battery low", "restart"))]
    with open(os.path.join(HERE, "s1_trial_info.json"), "w") as f:
        json.dump(info, f, indent=1)
    print(json.dumps(info, indent=1))
    for r in rows:
        print(json.dumps({k: v for k, v in r.items() if k not in ("pre", "press_first")}))
        if r.get("pre"):
            p = r["pre"]
            print("   pre:", r.get("ftype"), "jumps", p.get("jumps_s"), "leg", p.get("leg_rms"), "imu_age",
                  p.get("max_imu_age"), "stall", p.get("imu_stall"), "V", p.get("supply_v"),
                  "pitch", p.get("pitch"), "roll", p.get("roll"))
        for m in r["press_first"]:
            print("   press:", {k: m.get(k) for k in ("t0", "vx", "vtheta", "len_s", "first_s", "jumps_s", "leg_rms",
                                                       "pitch_mean", "roll_mean")},
                  "roll_sd", fa.g(m, "roll", "sd"), "pitch_sd", fa.g(m, "pitch", "sd"))


if __name__ == "__main__":
    main()
