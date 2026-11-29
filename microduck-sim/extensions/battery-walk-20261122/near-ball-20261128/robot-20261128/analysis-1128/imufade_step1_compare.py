"""Step 1: lean only (bw-q-leanonly, 4623bc3d) vs lean + IMU offset (bw-q-lean-imu, 3eb59064) on the robot,
2026-11-28 15:00-15:15, plus tonight's 18:41-19:25 picks (bw-q-lean-imu). Per pick: trunk pitch by phase (duck_posture),
leg joint speed by phase (when the rise really stops), quiet-stretch pitch, pitch at the hand-back, hand-back class
(handback.analyse), and for a pick that leaves seepick early, the phase and pitch path when it tipped.
Output: <analysis-1128>/imufade_step1.json"""
import gzip
import json
import math
import os
import sys

import numpy as np

AN = "/Users/xiangzheng/code/robotics/microduck-sim/extensions/battery-walk-20261122/near-ball-20261128/robot-20261128/analysis-1128"
Q0R = "/Users/xiangzheng/code/robotics/microduck-sim/extensions/battery-walk-20261122/q1-20261127/out/q0r-robot-20261128"
sys.path.insert(0, AN)
import handback  # noqa: E402
from handback import duck_posture, DuckKin, NAMES  # noqa: E402

LEGS = [i for i, n in enumerate(NAMES) if any(k in n for k in ("hip", "knee", "ankle"))]
BINS = [round(0.30 + 0.05 * k, 2) for k in range(13)]  # 0.30 .. 0.90


def rows_gz(path):
    with gzip.open(path, "rt") as f:
        return [json.loads(ln) for ln in f if ln.strip()]


def picks_from_rows(rows):
    """Split rows into picks: each run of seepick rows plus 8 s before and 7 s after."""
    out, i, n = [], 0, len(rows)
    while i < n:
        if rows[i].get("mode") == "seepick":
            j = i
            while j + 1 < n and rows[j + 1].get("mode") == "seepick":
                j += 1
            out.append((rows[i]["t"], rows[j]["t"]))
            i = j + 1
        else:
            i += 1
    return out


def profile(rows, t0, t1):
    sp = [r for r in rows if t0 <= r["t"] <= t1 and r.get("mode") == "seepick"]
    res = {}
    for a, b in zip(BINS, BINS[1:]):
        w = [r for r in sp if a <= (r.get("sp_phase") or 0) < b]
        if not w:
            continue
        p = [duck_posture.classify(r["gb"], r["q"])[1]["pitch_deg"] for r in w]
        v = [math.sqrt(sum(r["dq"][k] ** 2 for k in LEGS)) for r in w]
        res[f"{a:.2f}"] = dict(pitch=round(float(np.mean(p)), 1), pmin=round(min(p), 1), pmax=round(max(p), 1),
                               leg_speed=round(float(np.mean(v)), 2))
    quiet = [duck_posture.classify(r["gb"], r["q"])[1]["pitch_deg"] for r in sp if 0.70 <= (r.get("sp_phase") or 0) < 0.90]
    last = sp[-1] if sp else None
    return res, (round(float(np.mean(quiet)), 1) if quiet else None), last


def main():
    kin = DuckKin()
    default = handback.walk_default()
    sets = {"leanonly": rows_gz(os.path.join(Q0R, "brain_slice_leanonly_deploy1128-150008.jsonl.gz")),
            "leanimu": rows_gz(os.path.join(Q0R, "brain_slice_leanimu_deploy1128-151031.jsonl.gz"))}
    out = {}
    for name, rows in sets.items():
        rows = sorted([r for r in rows if "q" in r and isinstance(r.get("t"), (int, float))], key=lambda r: r["t"])
        res = []
        for k, (ta, tb) in enumerate(picks_from_rows(rows)):
            win = [r for r in rows if ta - 8 <= r["t"] <= tb + 7]
            prof, quiet, last = profile(rows, ta, tb)
            e = dict(n=k + 1, t_start=round(ta, 2), seepick_s=round(tb - ta, 2), last_phase=last.get("sp_phase"),
                     quiet_pitch_070_090=quiet, profile=prof,
                     jaw_holding_end=last.get("jaw_holding"), sp_holding_slot=(last.get("sp_body") or [None] * 6)[4])
            try:
                summ, tl = handback.analyse(dict(stamp=f"{name}-{k + 1}", result=None, held=None, sent=None,
                                                 rows=win, source="q0r slice"), default, kin)
                e.update(cls=summ["cls"], steps_3s=summ["steps_3s"], pitch_at_handback=summ["at_handback"]["pitch"],
                         handback_mode=summ["handback_mode"], peak_tilt_after=summ["peak_tilt"],
                         pitch_last_0_5s=summ["at_handback"]["pitch_mean_last_0_5s"])
            except Exception as ex:  # noqa: BLE001
                e["analyse_error"] = repr(ex)
            if (last.get("sp_phase") or 0) < 0.89:  # left seepick before the hand-back phase: trace the tip
                tr = []
                for r in win:
                    if r["t"] < ta + 0.5 * (tb - ta):
                        continue
                    n = duck_posture.classify(r["gb"], r["q"])[1]
                    tr.append(dict(dt=round(r["t"] - ta, 2), mode=r.get("mode"), ph=r.get("sp_phase"),
                                   pitch=n["pitch_deg"], tilt=n["tilt_deg"], gyro=r.get("gyro_body")))
                e["tip_trace"] = tr[::3][:60]
            res.append(e)
        out[name] = res
    with open(os.path.join(AN, "imufade_step1.json"), "w") as f:
        json.dump(out, f, indent=1)
    for name, res in out.items():
        for e in res:
            print(name, e["n"], "s=%.2f" % e["seepick_s"], "lastph", e["last_phase"], "quiet", e["quiet_pitch_070_090"],
                  "hb", e.get("pitch_at_handback"), e.get("cls"), "steps", e.get("steps_3s"), "hold", e["jaw_holding_end"],
                  e["sp_holding_slot"], e.get("analyse_error", ""))
            print("   ", {k: (v["pitch"], v["leg_speed"]) for k, v in e["profile"].items()})


if __name__ == "__main__":
    main()
