"""Compact trace of a sit or bend window from a walk_wired brain log (Mac only).

    python3 trace.py LOG.jsonl T_START T_END [STEP_S]      times in s from the log's first row

Columns: time, brain mode, sit phase/flag or bend phase, trunk pitch (deg, + = nose down) and roll from the body
gravity vector, pitch rate (rad/s), knees R/L, hip pitch R/L, ankles R/L, neck pitch, head pitch (model rad),
largest |action| of the tick, summed leg current (mA), grip/hold coverage (hand on the head pads).
q is in servo-ID order 1..14 (constants.MOTOR_TO_ID).
"""
import json
import math
import sys

Q = ["r_ankle", "r_knee", "r_hip_p", "r_hip_r", "r_hip_y", "l_ankle", "l_knee", "l_hip_p", "l_hip_r", "l_hip_y",
     "head_p", "neck_p", "head_y", "head_r"]


def main():
    path, a, b = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
    step = float(sys.argv[4]) if len(sys.argv) > 4 else 0.25
    t0, nxt = None, a
    peak = {"pitch": (0, 0), "act": (0, 0)}
    print("    t  mode       phase        pitch  roll  prate | kneeR kneeL | hipR  hipL | ankR  ankL | neck  head | "
          "|a|max legs_mA grip cmd")
    with open(path) as f:
        for line in f:
            try:
                r = json.loads(line)
            except ValueError:
                continue
            if t0 is None:
                t0 = r["t"]
            t = r["t"] - t0
            if t < a:
                continue
            if t > b:
                break
            x, y, z = r["gb"]
            pitch = math.degrees(math.atan2(x, -z))
            roll = math.degrees(math.atan2(y, -z))
            act = r.get("action_raw") or r.get("action") or []
            amax = max((abs(v) for v in act), default=0.0)
            if abs(pitch) > abs(peak["pitch"][0]):
                peak["pitch"] = (pitch, t)
            if amax > peak["act"][0]:
                peak["act"] = (amax, t)
            if t < nxt:
                continue
            nxt = t + step
            q = dict(zip(Q, r["q"]))
            ph = (f"{r.get('sit_phase')}/{r.get('sit_flag'):.0f}" if r.get("sit_phase") else
                  f"gp {r['gp_phase']:.2f}" if r.get("gp_phase") is not None else "-")
            gy = (r.get("gyro_body") or [0, 0, 0])[1]
            cmd = r.get("cmd") or {}
            c = cmd.get("mode", "?") + (f" {cmd.get('phase')}" if "phase" in cmd else "")
            print(f"{t:6.2f} {r.get('mode'):<10} {ph:<11} {pitch:+6.1f} {roll:+5.1f} {gy:+5.2f} | {q['r_knee']:+5.2f} "
                  f"{q['l_knee']:+5.2f} | {q['r_hip_p']:+5.2f} {q['l_hip_p']:+5.2f} | {q['r_ankle']:+5.2f} "
                  f"{q['l_ankle']:+5.2f} | {q['neck_p']:+5.2f} {q['head_p']:+5.2f} | {amax:5.2f} "
                  f"{r.get('legs_ma') or 0:6.0f} {(r.get('hold') or {}).get('cov', 0):4.2f} {c}")
    print(f"peak pitch {peak['pitch'][0]:+.1f} deg at {peak['pitch'][1]:.2f} s; peak |action| {peak['act'][0]:.2f} at "
          f"{peak['act'][1]:.2f} s")


main()
