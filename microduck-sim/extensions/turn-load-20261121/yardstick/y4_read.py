"""Stage Y4: read a fwd_repro.py summary by the stage's fit rule and check lines.

  python y4_read.py SUMMARY.json [FITTED_CELL]

Fit rule (TRAIN-CONTRACT.json stage Y4): fitted value = the grid value whose pitch seen in turns without lead, weighted
12 right to 7 left as the robot's 19 hard-floor turns of 2026-11-21 evening, is closest to +0.17 deg. With FITTED_CELL
given (the repeat batch on other read-drop patterns) that cell is used and nothing is fitted.
Lines: (a) forward 1.7 to 4.5 cm/s in both turn directions, (b) zero command under 0.65 cm/s and under 0.2 steps/s,
(c) 2.84 to 3.84 steps/s in both turn directions, all on the fitted cell without lead; (d) on each lead cell at the
fitted value: right turn within 20 deg, left turn at least 90 deg, at least 1.7 cm/s forward in the right turn. (d)
holds if at least one of the listed lead cells meets it. No run of a judged cell may fall.
"""
import json
import sys

ROBOT_PITCH, W_R, W_L = 0.17, 12, 7
s = json.load(open(sys.argv[1]))


def wpitch(v):
    return (W_R * v["R"]["pitch_seen"] + W_L * v["L"]["pitch_seen"]) / (W_R + W_L)


def clean(v):
    return v["R"]["falls"] + v["L"]["falls"] + v["Z"]["falls"] == 0 and v["errors"] == 0


def show(name, v):
    print(f"  {name}: right fwd {v['R']['fwd_cm_s']} head {v['R']['heading']} steps {v['R']['steps_per_s']} pitch {v['R']['pitch_seen']} | "
          f"left fwd {v['L']['fwd_cm_s']} head {v['L']['heading']} steps {v['L']['steps_per_s']} pitch {v['L']['pitch_seen']} | "
          f"zero fwd {v['Z']['fwd_cm_s']} steps {v['Z']['steps_per_s']} pitch {v['Z']['pitch_seen']} head {v['Z']['heading']} | "
          f"falls {v['R']['falls'] + v['L']['falls'] + v['Z']['falls']} errors {v['errors']}")


plain = {k: v for k, v in s.items() if v["lead"] is None and v["mass_list"] == "charger"}
for k, v in plain.items():
    show(k, v)
    print(f"    weighted pitch in turns {wpitch(v):+.2f} (robot {ROBOT_PITCH:+.2f}), off by {abs(wpitch(v) - ROBOT_PITCH):.2f}")
best = sys.argv[2] if len(sys.argv) > 2 else min(plain, key=lambda k: abs(wpitch(plain[k]) - ROBOT_PITCH))
v = plain[best]
print("FITTED", best, "com_x", v["com_x_mm"], "real mm", round(v["com_x_mm"] * 0.76 / 0.926, 2))
res = {"a": clean(v) and all(1.7 <= v[d]["fwd_cm_s"] <= 4.5 for d in "RL"),
       "b": clean(v) and abs(v["Z"]["fwd_cm_s"]) < 0.65 and v["Z"]["steps_per_s"] < 0.2,
       "c": clean(v) and all(2.84 <= v[d]["steps_per_s"] <= 3.84 for d in "RL")}
d_cells = {}
for k, w in s.items():
    if w["lead"] is not None and k.startswith(best + "_"):
        show(k, w)
        d_cells[k] = clean(w) and abs(w["R"]["heading"]) <= 20 and w["L"]["heading"] >= 90 and w["R"]["fwd_cm_s"] >= 1.7
res["d"] = any(d_cells.values())
print("LINE d per lead cell", {k: ("pass" if x else "FAIL") for k, x in d_cells.items()})
print("LINES", {k: ("pass" if x else "FAIL") for k, x in sorted(res.items())})
for k, w in s.items():
    if not k.startswith(best) and k not in plain:
        show(k + " (reported)", w)
