"""Area 3, static stance (2026-11-27): kinematics only (model compile + mj_forward, no stepping).

For each of the 10 robot groundpick61 bends: the quiet stand before the bend (last 0.3 s before the first groundpick row)
and the quiet hold at the bottom (gp_phase 0.33 rows before the rise command with legs still, else the last 0.2 s before
the command): median logged joint angles (walk_brain.to_model of pos_tick, all 14 joints) and the IMU pitch the policy
read (walk_brain body_gravity, 4.0 deg pitch trim, roll trim as logged code had it ignored for pitch). The same joint
angles go into the 650 mAh body model the Q1 judge uses for _b650_ cells (asbuilt config + the run's manifest copy
out/bw-q0c-1/manifests/battery-20261104-w-20261124.json, no --zero flags), the trunk is turned so the mean sole normal
points down (static_gap.report: feet flat, lowest sole point on the floor), and the model's trunk pitch and whole-robot
COM x against the heel / toe of the sole points within 1.5 mm of the floor are reported. + pitch = nose down.

  microduck_rl/.venv/bin/python stance_read.py
"""
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
Q1 = os.path.dirname(HERE)
CMU = os.path.normpath(os.path.join(Q1, "..", "..", "..", "microduck_rl", "cmu"))
for p in (os.path.join(CMU, "mac"), os.path.join(CMU, "pi"), os.path.join(CMU, "whole", "dynamics", "realgap-20261014"),
          os.path.join(CMU, "whole", "delay-repair-20260912")):
    sys.path.insert(0, p)
import trace_read as tr  # noqa: E402
import evaluate_delay as ev  # noqa: E402
import static_gap as sg  # noqa: E402

MANIFEST = os.path.join(Q1, "out", "bw-q0c-1", "manifests", "battery-20261104-w-20261124.json")


def robot_poses():
    out = []
    wb = tr.wb
    for b in tr.load_robot():
        t, gp = b["t"], np.nan_to_num(b["gp"], nan=-1)
        t0 = t[int(np.argmax(gp >= 0))]
        st = (t > t0 - 0.3) & (t < t0) & b["fresh"]
        hold = (gp >= 0.329) & (t < b["t_rise"]) & b["fresh"]
        if hold.sum() >= 5:  # legs still: drop rows where any leg joint moved over 0.01 rad from the hold median
            med = np.median(b["qfull"][hold][:, :10], 0)
            hold &= np.all(np.abs(b["qfull"][:, :10] - med) < 0.02, axis=1)
        if hold.sum() < 5:
            hold = (t >= b["t_rise"] - 0.2) & (t < b["t_rise"]) & b["fresh"]
        P = {}
        for lab, w in (("stand", st), ("hold", hold)):
            q = np.median(b["qfull"][w], 0)
            P[lab] = dict(q={n: float(v) for n, v in zip(wb.NAMES, q)}, pitch_seen=float(np.median(b["pitch"][w])),
                          n=int(w.sum()))
        out.append((b["name"], P))
    return out


def main():
    c0 = sg.cfg(0.09, model="asbuilt", kp=200, voltage=7.2)
    c0["mass_manifest"] = MANIFEST
    m, d, c, names, bam = ev.load(c0)
    rng = {n: [float(x) for x in m.jnt_range[m.actuator(n).trnid[0]]] for n in names if "hip_pitch" in n or "ankle" in n or "knee" in n}
    lines = [f"model: asbuilt + {os.path.basename(MANIFEST)}, mass {m.body_mass.sum() * 1000:.0f} g; leg joint ranges (model rad): "
             + json.dumps({k: [round(v[0], 2), round(v[1], 2)] for k, v in rng.items()})]
    J = dict(manifest=MANIFEST, mass_g=float(m.body_mass.sum() * 1000), ranges=rng, bends=[])
    res = {"stand": [], "hold": []}
    for name, P in robot_poses():
        row = dict(bend=name)
        for lab in ("stand", "hold"):
            r = sg.report(m, d, names, P[lab]["q"])
            row[lab] = dict(robot_pitch_seen=P[lab]["pitch_seen"], n_rows=P[lab]["n"], model=r,
                            joints={k: round(v, 3) for k, v in P[lab]["q"].items()})
            res[lab].append((P[lab]["pitch_seen"], r["trunk_pitch_deg"], r["com_margin_back_mm"], r["com_margin_front_mm"],
                             r["sole_x_mm"][1] - r["sole_x_mm"][0]))
            lines.append(f"  {name} {lab:5s}: robot pitch seen {P[lab]['pitch_seen']:6.2f} | model pitch {r['trunk_pitch_deg']:6.2f} | "
                         f"COM {r['com_margin_back_mm']:6.1f} mm ahead of heel, {r['com_margin_front_mm']:6.1f} mm behind toe "
                         f"(sole contact length {r['sole_x_mm'][1] - r['sole_x_mm'][0]:.1f} mm) | hip/knee/ankle R "
                         f"{P[lab]['q']['right_hip_pitch']:.2f}/{P[lab]['q']['right_knee']:.2f}/{P[lab]['q']['right_ankle']:.2f}")
        J["bends"].append(row)
    lines.append("\nsummary (median [min,max] over the 10 bends):")
    J["summary"] = {}
    for lab, A in res.items():
        A = np.array(A)
        cols = ("robot_pitch_seen", "model_pitch", "com_ahead_of_heel_mm", "com_behind_toe_mm", "sole_contact_len_mm")
        s = {k: [float(np.median(A[:, i])), float(A[:, i].min()), float(A[:, i].max())] for i, k in enumerate(cols)}
        dif = A[:, 1] - A[:, 0]
        s["model_minus_robot_deg"] = [float(np.median(dif)), float(dif.min()), float(dif.max())]
        J["summary"][lab] = s
        lines.append(f"  {lab}: " + "; ".join(f"{k} {v[0]:.1f} [{v[1]:.1f},{v[2]:.1f}]" for k, v in s.items()))
    # the sim's own poses: does the sim trunk sit where feet-flat kinematics puts it for the sim's joint angles?
    # (trace has only the six leg pitch joints: hip roll / yaw and head from walk_brain STAND; true pitch from the trace)
    lines.append("\nsim poses (legs from pos_true, other joints at the brain stand pose): model feet-flat pitch vs the sim's true "
                 "trunk pitch; residual = true - flat (negative = trunk less nose-down than flat feet allow: heels down, toes up)")
    J["sim"] = {}
    stand = dict(tr.wb.STAND)
    for cell in ("groundpick61_b650_t0", "seepick61_b650_t0"):
        J["sim"][cell] = []
        for e in tr.load_sim(cell):
            rows, t = e["rows"], e["t"]
            k0 = int(np.argmax(e["sk"]))
            ka = int(np.argmax(e["sk"] & (e["goal"][:, 0] > 0.8)))
            picks = [("stand", k0 - 1)] + [(f"+{x:.2f}", int(np.argmin(np.abs(t - (t[ka] + x))))) for x in (0.10, 0.22, 0.34, 0.46)]
            w = np.where(e["sk"] & (e["ph"] >= 0.33) & (e["ph"] < 0.40))[0]
            picks.append(("bottom", int(w[len(w) // 2])))
            out = []
            for lab, k in picks:
                pose = dict(stand)
                pose.update({n: v for n, v in zip(rows[k]["joints"], rows[k]["pos_true"])})
                r = sg.report(m, d, names, pose)
                out.append(dict(at=lab, t=float(t[k]), flat=r["trunk_pitch_deg"], true=rows[k]["trunk_pitch_deg"],
                                residual=round(rows[k]["trunk_pitch_deg"] - r["trunk_pitch_deg"], 2)))
            J["sim"][cell].append(out)
            lines.append(f"  {cell} {os.path.basename(e['path'])[-10:-6]}: " + "; ".join(
                f"{o['at']} flat {o['flat']:.1f} true {o['true']:.1f} ({o['residual']:+.1f})" for o in out))
    txt = "\n".join(lines)
    print(txt)
    open(os.path.join(HERE, "stance_read.txt"), "w").write(txt + "\n")
    json.dump(J, open(os.path.join(HERE, "stance_read.json"), "w"), indent=1)


if __name__ == "__main__":
    main()
