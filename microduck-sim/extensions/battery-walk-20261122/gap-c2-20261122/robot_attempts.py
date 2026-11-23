"""C2 robot attempts on 2026-11-22, per attempt: the command sequence to replay in the sim and the robot's metrics.

Attempts come from c1_robot_vs_sim.attempts (tick by tick, IMU tilt > 30 deg = fall). For each walk attempt the replay
starts at the walk-mode entry before the first press (the robot comes from open-loop stand mode, KP 400), so a
zero-command pause before the first press is replayed too, and runs to the attempt end + 1 s. Output:
  robot_attempts.json        attempts with class, replay path, yaw trim and supply at the start, robot metrics
  replays/<id>.json          [[s after walk-mode entry, control-file command], ...] for brain_sim_check --cmd-replay
Metrics (gap_metrics.py, same code for sim tick logs) are taken over the pressed ticks (nonzero command) up to the
fall. Usage: python3 robot_attempts.py
"""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
W = os.path.dirname(HERE)
sys.path.insert(0, W)
sys.path.insert(0, HERE)
import c1_robot_vs_sim as c1  # noqa: E402
from gap_metrics import attempt_metrics, robot_yaw  # noqa: E402

LOGS = [  # (set, clamp, path relative to the battery-walk folder)
    ("s1b", "pre", "c1-robot/duck_wired_log_c2s1b-1122.slice.jsonl"),
    ("s1b", "post", "robot-logs-20261122/duck_wired_log_hdg1122.jsonl"),
    ("s1b", "post", "robot-logs-20261122/duck_wired_log_bat1122c.jsonl"),
    ("s2b", "post", "robot-logs-20261122/duck_wired_log_c2s2b1122.jsonl"),
]
KEEP = ("t", "mode", "cmd", "gb", "gyro_body", "quat", "q", "dq", "action", "cur_ma", "fresh", "torque", "imu_valid",
        "battery_dv", "yaw_trim", "turn", "hold", "policy", "kp")


def load(path):
    rows = []
    with open(path, "rb") as f:
        for raw in f:
            try:
                r = json.loads(raw)
            except ValueError:
                continue
            if r.get("t") is None:
                continue
            rows.append({k: r.get(k) for k in KEEP})
    return rows


def nz(c):
    c = c or {}
    return bool((c.get("vx") or 0) or (c.get("vy") or 0) or (c.get("vtheta") or 0))


def klass(cmds):
    vx = {round(float(c.get("vx") or 0), 3) for c in cmds}
    vt = {round(float(c.get("vtheta") or 0), 3) for c in cmds}
    vy = {round(float(c.get("vy") or 0), 3) for c in cmds}
    if vy != {0.0}:
        return "mixed"
    if all(v > 0 for v in vx) and vt == {0.0}:
        return "straight"
    if vx == {0.0} and all(v > 0 for v in vt):
        return "left"
    if vx == {0.0} and all(v < 0 for v in vt):
        return "right"
    return "mixed"


def main():
    os.makedirs(os.path.join(HERE, "replays"), exist_ok=True)
    out = []
    for pset, clamp, rel in LOGS:
        path = os.path.join(W, rel)
        rows = load(path)
        T = [r["t"] for r in rows]
        name = os.path.basename(rel).split(".")[0].replace("duck_wired_log_", "")
        for k, a in enumerate(c1.attempts(path)):
            i0 = next(i for i, t in enumerate(T) if t >= a["t0"])
            i1 = next((i for i, t in enumerate(T) if t > a["t1"]), len(T))
            rec = dict(id=f"{name}_{k:02d}", set=pset, clamp=clamp, log=rel, kind=a["kind"], outcome=a["outcome"],
                       t0=round(a["t0"] - T[0], 2), dur=a["dur"], presses=a.get("presses"), fall=a.get("fall"),
                       policy=a.get("policy"))
            if a["kind"] == "walk":
                cmds = [r["cmd"] for r in rows[i0:i1] if r["mode"] == "walk" and nz(r["cmd"])]
                rec["cls"] = klass(cmds)
                rec["cmds"] = sorted({(round(float(c.get("vx") or 0), 3), round(float(c.get("vtheta") or 0), 3))
                                      for c in cmds})
                # walk-mode entry: back from the first press through contiguous walk-mode rows (no gap > 0.5 s)
                j = i0
                while j > 0 and rows[j - 1]["mode"] == "walk" and T[j] - T[j - 1] < 0.5:
                    j -= 1
                tw = T[j]
                rec["pause_s"] = round(a["t0"] - tw, 2)
                prev_mode = rows[j - 1]["mode"] if j > 0 else None
                s = j
                while s > 0 and rows[s - 1]["mode"] == prev_mode and T[s] - T[s - 1] < 0.5:
                    s -= 1
                rec["before"] = dict(mode=prev_mode, s=round(tw - T[s], 2) if j > 0 else None)
                rec["yaw_trim"] = rows[j].get("yaw_trim")
                bd = [r["battery_dv"] for r in rows[j:i1] if r.get("battery_dv")]
                rec["volt"] = round(sorted(bd)[len(bd) // 2] / 10, 2) if bd else 7.6
                end_t = a["t1"] + 1.0
                fall_t = a["t0"] + a["fall"]["t"] if a.get("fall") else None
                rep, last = [], None
                for r in rows[j:]:
                    if r["t"] > end_t or (fall_t is not None and r["t"] >= fall_t):
                        break
                    c = r["cmd"] or {}
                    c = {kk: c[kk] for kk in ("mode", "vx", "vy", "vtheta", "spin_max") if kk in c}
                    if c.get("mode") != "walk" and r["t"] >= a["t0"]:
                        # the stand switch at a fall (the brain's fall reaction or the remote, 0.02-0.15 s around
                        # the 30 deg onset) is not replayed: in the sim an open-loop stand switch mid-step is its
                        # own fall cause. The sim keeps the last walk command and is judged on its own tilt.
                        break
                    if c != last:
                        rep.append([round(r["t"] - tw, 3), c])
                        last = c
                rp = os.path.join("replays", rec["id"] + ".json")
                json.dump(rep, open(os.path.join(HERE, rp), "w"))
                rec["replay"] = rp
                rec["replay_s"] = round(end_t - tw, 2)
                rec["first_press_s"] = round(a["t0"] - tw, 3)
                rec["metric_end_s"] = round((fall_t if fall_t is not None else a["t1"]) - tw, 3)
                seg = [r for r in rows[j:i1 + 1] if r["mode"] == "walk" and r.get("torque") and r.get("gb")
                       and (fall_t is None or r["t"] < fall_t)]
                yaw = robot_yaw(seg)
                rec["m"] = attempt_metrics(seg, yaw, t_base=tw)
            out.append(rec)
    json.dump(out, open(os.path.join(HERE, "robot_attempts.json"), "w"), indent=1)
    for r in out:
        m = r.get("m") or {}
        print(f"{r['id']:22s} {r['set']} {r['clamp']:4s} {r['kind']:5s} {r.get('cls', ''):8s} {r['outcome']:8s} "
              f"dur {r['dur']:5.1f} fall {r['fall']} pause {r.get('pause_s')} before {r.get('before')} "
              f"trim {r.get('yaw_trim')} V {r.get('volt')} cmds {r.get('cmds')} "
              f"yaw/press {m.get('yaw_per_press')} legrms {m.get('leg_rms')}")


if __name__ == "__main__":
    main()
