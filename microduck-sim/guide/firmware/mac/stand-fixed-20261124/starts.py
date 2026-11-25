"""Every entry into the brain's fixed stand ({"mode": "stand"}) in the three robot logs of the night 2026-11-23/24
(918 g robot, 3000 mAh backpack), with the pose the ramp started from and what happened in the next 4 s.

Read-only: reads the copies under extensions/battery-walk-20261122/robot-logs-20261123/s2-night on the Mac mini mirror.
Per entry: q (model rad, walk_brain.NAMES order) at the last tick before the switch; for an entry from a policy mode the
ramp start the brain uses (q + (goal - q) * KP_RL / KP_DEFAULT, goal from goal_tick); logged trunk pitch (trimmed gb)
before and its maximum over the next 4 s; fell = max |pitch| over 45 deg within 4 s with torque on.
Run: ~/.venvs/flight-sim/bin/python starts.py [LOGDIR... OUT.json]   (default: the s2-night copies -> starts.json)
"""
import json, math, os, sys
from datetime import datetime
from zoneinfo import ZoneInfo

ROOT = os.environ.get("MICRODUCK_SIM", os.path.expanduser("~/code/flight-train-mirror/robotics/microduck-sim"))
sys.path.insert(0, os.path.join(ROOT, "microduck_rl/cmu/pi"))
sys.path.insert(0, os.path.join(ROOT, "microduck_rl/cmu/pi/microduck_rt"))
from joint_signs import MOTOR_SIGN  # noqa
from constants import MOTOR_TO_ID  # noqa

LOGS = os.path.join(ROOT, "extensions/battery-walk-20261122/robot-logs-20261123/s2-night")
TZ = ZoneInfo("America/New_York")
ID_TO_NAME = {v: k for k, v in MOTOR_TO_ID.items()}
NAMES = [ID_TO_NAME[i] for i in range(1, 15)]
POLICY = {"walk", "kick", "groundpick", "seepick", "sit"}
TICK = 2 * math.pi / 4096


def pitch(r):
    g = r.get("gb") or [0, 0, -1]
    return math.degrees(math.atan2(g[0], -g[2]))


DIRS = sys.argv[1:-1] or [LOGS]
OUTF = sys.argv[-1] if len(sys.argv) > 1 else "starts.json"
out = []
for log in sorted(os.path.join(dd, f) for dd in DIRS for f in os.listdir(dd) if f.endswith(".jsonl") and "meta" not in f):
    prev = None
    pend = []
    with open(log) as fh:
        for line in fh:
            if '"mode": ' not in line:
                continue
            r = json.loads(line)
            mode, t = r.get("mode"), r["t"]
            for p in pend:
                if t - p["t"] <= 4.0 and r.get("torque"):
                    p["max_abs_pitch"] = max(p["max_abs_pitch"], abs(pitch(r)))
                    p["trace"].append(round(pitch(r), 1)) if len(p["trace"]) < 200 and int((t - p["t"]) / 0.1) >= len(p["trace"]) else None
            if mode == "stand" and prev is not None and prev["mode"] != "stand":
                q = {n: float(v) for n, v in zip(NAMES, prev["q"])}
                start = dict(q)
                if prev["mode"] in POLICY and prev.get("goal_tick") and prev.get("pos_tick"):
                    gt = prev["goal_tick"]
                    for i, n in enumerate(NAMES):
                        g = gt.get(str(i + 1)) if isinstance(gt, dict) else gt[i]
                        if g is not None:
                            lead = (g - prev["pos_tick"][i]) * TICK * MOTOR_SIGN[n]
                            start[n] = q[n] + lead * 200 / 400
                pend.append(dict(log=os.path.basename(log), t=t, hms=datetime.fromtimestamp(t, TZ).strftime("%H:%M:%S.%f")[:-4],
                                 frm=prev["mode"], torque_before=prev.get("torque"), pitch_before=round(pitch(prev), 2),
                                 q=q, start=start, max_abs_pitch=0.0, trace=[], supply=prev.get("servo_v")))
            prev = r
    out += pend
for p in out:
    p["fell"] = p["max_abs_pitch"] > 45
    print(p["log"][-22:-6], p["hms"], p["frm"], "->stand pitch", p["pitch_before"], "max4s", round(p["max_abs_pitch"], 1),
          "FELL" if p["fell"] else "stood", "supply", p["supply"])
json.dump(out, open(OUTF, "w"), indent=1)
