"""BAM friction-scale fit by joint tracking (never by falls): window b (rise from the last bent frame, robot goals open
loop), feet-flat start, Q0 conditions except the friction scale. Per scale and bend: RMS of sim minus robot measured angle
for ankle, knee and hip pitch (both legs pooled), over 0 to 1.2 s after the rise command or up to the sim fall (trunk tilt
over 60 deg) if earlier; the bend values' median per scale; summed = ankle + knee + hip. Beside it (not used to choose):
hip lead in 0.6-0.9 s (deg, + = sim hip nearer its goal than the robot's), trunk pitch error at 0.9 s (sim - robot, + =
sim nose-down), backward falls of 10. Hold cross-check (window h, goals frozen at the bent frame): |sim sag - robot sag|
at 1-3 s, where sag = goal - measured, median over bends and both legs, and whether the sim kept the bent pose.
  python3 fit_table.py -> fit_table.txt / fit_table.json
"""
import glob
import json
import math
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
G = {"ankle": (0, 5), "knee": (1, 6), "hip_pitch": (2, 7)}
DIRS = {1.0: "results_fric10", 1.25: "results", 1.3: "results_fitf13", 1.4: "results_fitf14", 1.5: "results_fitf15",
        1.6: "results_fitf16", 1.7: "results_fitf17", 1.8: "results_fitf18", 2.0: "results_fric20"}


def one(p):
    D = json.load(open(p))
    d, r = D["trace"], D["res"]
    tt, rel = np.array(d["tt"]), np.array(d["rel"])
    t_rise = r["t_rise_rel"]
    end = min(t_rise + 1.2, r["sim_fall_t"]) if r["sim_fall_t"] is not None else t_rise + 1.2
    sel = (tt >= t_rise) & (tt <= end)
    err = np.degrees(np.array(d["err"]))
    lag = np.degrees(np.array(d["lag_r"]))
    out = {g: float(np.sqrt(np.mean(err[sel][:, list(ix)] ** 2))) for g, ix in G.items()}
    b = (tt >= 0.6) & (tt < 0.9)
    out["hip_lead"] = float(np.median((err * np.sign(lag))[b][:, [2, 7]]))
    k9 = int(np.argmin(np.abs(tt - 0.9)))
    out["pitch_err_0.9"] = float(d["p_s"][k9] - d["p_r"][k9])
    out["fell_back"] = r["sim_fall_t"] is not None and r["sim_fall_dir"] == "backward"
    out["fit_span_s"] = float(end - t_rise)
    return out


def hold(p):
    d = json.load(open(p))["trace"]
    tt = np.array(d["tt"])
    err = np.degrees(np.array(d["err"]))
    lag = np.degrees(np.array(d["lag_r"]))
    sel = (tt >= 1.0) & (tt <= 3.0)
    lag_s = (lag - err)[sel]
    res = {g: float(np.median(np.abs(np.median(lag_s[:, list(ix)], 0) - lag[0, list(ix)]))) for g, ix in G.items()}
    k3 = int(np.argmin(np.abs(tt - 3.0)))
    res["pitch0"], res["pitch3"] = d["p_s"][0], d["p_s"][k3]
    res["kept"] = abs(d["p_s"][k3] - d["p_s"][0]) < 8.0 and not any(f > 0.2 for o in d["other"] for f in o.values())
    return res


def main():
    rows = {}
    for v, dd in DIRS.items():
        P = sorted(glob.glob(os.path.join(HERE, dd, "gp*_b_ff.json")))
        if len(P) != 10:
            continue
        R = [one(p) for p in P]
        row = {g: float(np.median([x[g] for x in R])) for g in G}
        row["summed"] = sum(row[g] for g in G)
        row.update(hip_lead=float(np.median([x["hip_lead"] for x in R])),
                   pitch_err_09=float(np.median([x["pitch_err_0.9"] for x in R])),
                   falls=sum(x["fell_back"] for x in R), fit_span_s=float(np.median([x["fit_span_s"] for x in R])))
        H = sorted(glob.glob(os.path.join(HERE, dd, "gp*_h_ff.json")))
        if len(H) == 10:
            hh = [hold(p) for p in H]
            row["hold"] = {g: float(np.median([x[g] for x in hh])) for g in G}
            row["hold_kept"] = sum(x["kept"] for x in hh)
        rows[v] = row
    fitted = {v: r for v, r in rows.items() if 1.3 <= v <= 1.8}
    best = min(fitted, key=lambda v: fitted[v]["summed"]) if fitted else None
    lines = ["BAM friction fit by joint tracking, window b (10 official 650 mAh bends, rise from the last bent frame), "
             "feet-flat start, Q0 conditions; RMS deg sim - robot measured, 0-1.2 s after the rise command or to the sim "
             "fall; medians over bends. Chosen among 1.3-1.8 by the lowest summed RMS; 1.0, 1.25, 2.0 shown for context."]
    for v, r in sorted(rows.items()):
        h = r.get("hold")
        lines.append(f"x{v:<4g} RMS ankle {r['ankle']:5.2f} knee {r['knee']:5.2f} hip {r['hip_pitch']:5.2f} summed "
                     f"{r['summed']:6.2f} (span {r['fit_span_s']:.2f} s) | hip lead 0.6-0.9 {r['hip_lead']:+5.1f} | pitch "
                     f"err 0.9 s {r['pitch_err_09']:+6.1f} | falls {r['falls']}/10"
                     + (f" | hold |sag diff| ankle {h['ankle']:.1f} knee {h['knee']:.1f} hip {h['hip_pitch']:.1f}, kept "
                        f"{r['hold_kept']}/10" if h else "") + (" <- chosen" if v == best else ""))
    if best is not None:
        lim = 1.1 * fitted[best]["summed"]
        within = [v for v in sorted(fitted) if fitted[v]["summed"] <= lim]
        lines.append(f"chosen x{best:g} (summed RMS {fitted[best]['summed']:.2f}); within 10 % ({lim:.2f}): "
                     f"{', '.join(f'x{v:g}' for v in within)}")
    txt = "\n".join(lines)
    print(txt)
    open(os.path.join(HERE, "fit_table.txt"), "w").write(txt + "\n")
    json.dump(dict(rows={str(k): v for k, v in rows.items()}, best=best), open(os.path.join(HERE, "fit_table.json"), "w"),
              indent=1)


if __name__ == "__main__":
    main()
