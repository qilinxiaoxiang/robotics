"""IMU mount pitch, stage 1 (2026-11-27): find long quiet stands in every brain log and reduce each to one record.
Read-only, streaming (one line at a time, never a whole file), no MuJoCo.

A stand is a run of rows with torque on, mode walk or stand, a valid fresh IMU sample, |gyro| < 0.15 rad/s and every
leg encoder within 3 ticks of the run's first row; a new run starts when any of these breaks or the time gap exceeds
0.15 s. A run of at least 3.0 s keeps its rows after the first 1.0 s. Per stand: median joint angles (pos_tick through
the repository's base MOTOR_OFFSET/MOTOR_SIGN, i.e. the physical angle whatever ~/duck-zero-offset.json held on the A7Z),
the raw sensor trunk pitch (logged raw BNO085 quaternion through MOUNT_FIX and IMU_MOUNT_QUAT with pitch trim 0), the
pitch the brain fed the policy (logged gb), hence the trim actually applied (raw minus gb pitch), gyro, currents, kp,
command. Output: stands.jsonl beside this file (one line per stand), appended per log, logs already done are skipped.

  python3 extract_stands.py LOG.jsonl [LOG.jsonl ...]
"""
import json
import math
import os
import statistics as st
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
MS = os.path.normpath(os.path.join(HERE, "..", "..", "..", ".."))
sys.path.insert(0, os.path.join(MS, "guide", "firmware", "pi"))
sys.path.insert(0, os.path.join(MS, "guide", "firmware", "mac"))
from joint_signs import MOTOR_OFFSET, MOTOR_SIGN  # noqa: E402
import duck_posture as dp  # noqa: E402

OUT = os.path.join(HERE, "stands.jsonl")
IDS_NAMES = ["right_ankle", "right_knee", "right_hip_pitch", "right_hip_roll", "right_hip_yaw", "left_ankle", "left_knee",
             "left_hip_pitch", "left_hip_roll", "left_hip_yaw", "head_pitch", "neck_pitch", "head_yaw", "head_roll"]
LEG = list(range(10))
TICK = 2 * math.pi / 4096
GYRO_MAX, TICK_TOL, GAP_S, MIN_S, DROP_S, MAX_ROWS = 0.15, 3, 0.15, 3.0, 1.0, 6000

assert not os.path.exists(os.path.expanduser("~/duck-zero-offset.json")), "a zero-offset file on this Mac would shift to_model"


def to_model(i, tick):
    n = IDS_NAMES[i]
    return ((tick - 2048) * TICK - MOTOR_OFFSET[n]) * MOTOR_SIGN[n]


def pitch_roll(gb):
    return math.degrees(math.atan2(gb[0], -gb[2])), math.degrees(math.atan2(-gb[1], -gb[2]))


def cmd_zero(c):
    if not isinstance(c, dict):
        return None
    return all(abs(float(c.get(k) or 0)) < 1e-9 for k in ("vx", "vy", "vtheta"))


def reduce(log, rows):
    t0 = rows[0]["t"]
    keep = [r for r in rows if r["t"] >= t0 + DROP_S]
    if len(keep) < 20:
        return None
    raw = [pitch_roll(dp.gb_from_quat(r["quat"], 0.0)) for r in keep]
    seen = [pitch_roll(r["gb"]) for r in keep if r.get("gb")]
    rp = [p for p, _ in raw]
    q = [st.median(to_model(i, r["pos_tick"][i]) for r in keep) for i in range(14)]
    cur = [st.median(r["cur_ma"][i] for r in keep if r.get("cur_ma")) if any(r.get("cur_ma") for r in keep) else None
           for i in range(14)]
    gyro = [math.sqrt(sum(g * g for g in r["gyro"])) for r in keep]
    cz = [cmd_zero(r.get("cmd")) for r in keep]
    return dict(log=os.path.basename(log), t0=keep[0]["t"], dur=keep[-1]["t"] - keep[0]["t"], n=len(keep),
                mode=keep[0]["mode"], policy=keep[0].get("policy"), kp=keep[0].get("kp"),
                cmd_zero_frac=sum(1 for c in cz if c) / len(cz), cmd=keep[-1].get("cmd"),
                raw_pitch=st.median(rp), raw_pitch_p2p=max(rp) - min(rp), raw_roll=st.median(r for _, r in raw),
                seen_pitch=st.median(p for p, _ in seen) if seen else None,
                applied_trim=(st.median(rp) - st.median(p for p, _ in seen)) if seen else None,
                gyro_med=st.median(gyro), gyro_max=max(gyro),
                q=dict(zip(IDS_NAMES, q)), cur_ma=dict(zip(IDS_NAMES, cur)),
                battery_dv=keep[-1].get("battery_dv"))


def ok(r):
    if not (r.get("torque") and r.get("mode") in ("walk", "stand") and r.get("imu_valid") and r.get("fresh")):
        return False
    qt, pt, g = r.get("quat"), r.get("pos_tick"), r.get("gyro")
    if not qt or not pt or not g or len(pt) != 14 or None in pt or qt == [1.0, 0.0, 0.0, 0.0]:
        return False
    if math.sqrt(sum(x * x for x in g)) >= GYRO_MAX:
        return False
    p, rr = pitch_roll(dp.gb_from_quat(qt, 0.0))
    return abs(p) < 25 and abs(rr) < 15


def scan(log):
    out, run = [], []

    def close():
        if run and run[-1]["t"] - run[0]["t"] >= MIN_S:
            s = reduce(log, run)
            if s:
                out.append(s)
        run.clear()

    with open(log, "rb") as f:
        for line in f:
            if b'"torque": true' not in line:
                if run:
                    close()
                continue
            try:
                r = json.loads(line)
            except ValueError:
                continue
            if not ok(r):
                close()
                continue
            if run and (r["t"] - run[-1]["t"] > GAP_S or r["mode"] != run[0]["mode"]
                        or any(abs(r["pos_tick"][i] - run[0]["pos_tick"][i]) > TICK_TOL for i in LEG)
                        or len(run) >= MAX_ROWS):
                close()
            run.append({k: r.get(k) for k in ("t", "mode", "policy", "kp", "quat", "gb", "gyro", "pos_tick", "cur_ma",
                                               "cmd", "battery_dv")})
    close()
    return out


def main():
    done = set()
    if os.path.exists(OUT):
        for line in open(OUT):
            done.add(json.loads(line)["log"])
    donef = os.path.join(HERE, "logs_done.txt")
    if os.path.exists(donef):
        done |= set(open(donef).read().split())
    for log in sys.argv[1:]:
        b = os.path.basename(log)
        if b in done:
            continue
        S = scan(log)
        with open(OUT, "a") as f:
            for s in S:
                f.write(json.dumps(s) + "\n")
        with open(donef, "a") as f:
            f.write(b + "\n")
        print(f"{b}: {len(S)} stands, {sum(s['dur'] for s in S):.0f} s", flush=True)


if __name__ == "__main__":
    main()
