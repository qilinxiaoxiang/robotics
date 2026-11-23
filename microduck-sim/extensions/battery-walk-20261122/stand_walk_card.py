"""Usage: python3 stand_walk_card.py TAG... (repro_cand_fit/<tag> tick logs). Per-seed stand steadiness and walk numbers from fitted-cell tick logs, using gapcheck.py's sim_runs/steady."""
import sys
import numpy as np
sys.path.insert(0, "/Users/xiangzheng/code/robotics/microduck-sim/extensions/battery-walk-20261122")
import gapcheck as G  # noqa: E402
C, Y = G.C, G.Y
# windows pinned to repro_cand_fit.sh's stand (0-15 s) and walk (1-26 s) schedule, independent of gapcheck edits
G.SIMK = dict(G.SIMK, stand=(0.0, 15.0, "walk"), walk=(1.0, 25.0, "walk"))

tags = sys.argv[1:] or ["deployed", "c1s1b", "c2s1b", "c2s2b"]
GR = G.GROUPS


def grp_rms(R):
    dq = np.array([r["dq"][:10] for r in R], float)
    return {g: float(np.sqrt(np.mean(dq[:, [i, j]] ** 2))) for g, (i, j) in GR.items()}


def stand(tag):
    rows = []
    for s, run in enumerate(G.sim_runs(tag, "stand")):
        R = run["rows"]
        if len(R) < 60:
            rows.append(dict(seed=s, fall=run["fall"], short=True)); continue
        m = C.metrics(R); st = G.steady(R); g = grp_rms(R)
        rows.append(dict(seed=s, fall=run["fall"], jumps=m["jumps_s"] or 0.0, leg=st["leg_rms"], **{"dq_" + k: v for k, v in g.items()},
                         pm=m["pitch_mean"], psd=m["pitch_sd"], rm=m["roll_mean"], rsd=m["roll_sd"],
                         settle=st["settle_s"], still=st["still_frac"] or 0.0, dur=st["dur"]))
    return rows


def walk(tag):
    rows = []
    for s, run in enumerate(G.sim_runs(tag, "walk")):
        R = run["rows"]
        fin = G.final_json(f"{G.sim_dir(tag)}/walk_s{s}.out") or {}
        if len(R) < 20:
            rows.append(dict(seed=s, fall=run["fall"], dx=fin.get("dist_x"))); continue
        m = C.metrics(R)
        yaw2, _, _, _ = Y.summ(R)
        P, _ = C.angles(R)
        t = np.array([r["rel"] for r in R])
        early = P[t < 3.0].mean(); late = P[t >= t[-1] - 3.0].mean()
        drift = float(late - early) if t[-1] >= 6.0 else None
        rows.append(dict(seed=s, fall=run["fall"], jumps=m["jumps_s"] or 0.0, pm=m["pitch_mean"], drift=drift, yaw2=yaw2,
                         dur=t[-1], dx=fin.get("dist_x")))
    return rows


def med(rs, k):
    v = [r[k] for r in rs if r.get(k) is not None]
    return float(np.median(v)) if v else float("nan")


for tag in tags:
    S, Wk = stand(tag), walk(tag)
    nf = sum(r["fall"] is not None for r in S)
    print(f"== {tag}  STAND falls {nf}/{len(S)}")
    for r in S:
        if r.get("short"):
            print(f"  s{r['seed']} fell {r['fall']} (too short)"); continue
        print(f"  s{r['seed']} fall {r['fall']!s:>5} jumps/s {r['jumps']:5.2f} leg {r['leg']:.2f} dq hp/hr/knee/ank "
              f"{r['dq_hp']:.2f}/{r['dq_hr']:.2f}/{r['dq_knee']:.2f}/{r['dq_ank']:.2f} pitch {r['pm']:+5.1f}±{r['psd']:.1f} "
              f"roll {r['rm']:+5.1f}±{r['rsd']:.1f} settle {r['settle']} still {r['still']*100:3.0f}%")
    ok = [r for r in S if not r.get("short")]
    print("  MED jumps/s %.2f leg %.2f dq hp/hr/knee/ank %.2f/%.2f/%.2f/%.2f pitch %+.1f±%.1f roll %+.1f±%.1f settle %.1f still %.0f%%" % (
        med(ok, "jumps"), med(ok, "leg"), med(ok, "dq_hp"), med(ok, "dq_hr"), med(ok, "dq_knee"), med(ok, "dq_ank"),
        med(ok, "pm"), med(ok, "psd"), med(ok, "rm"), med(ok, "rsd"),
        float(np.median([r["settle"] if r["settle"] is not None else r["dur"] for r in ok])) if ok else float("nan"),
        med(ok, "still") * 100))
    nf = sum(r["fall"] is not None for r in Wk)
    ft = [r["fall"] for r in Wk if r["fall"] is not None]
    print(f"   WALK falls {nf}/{len(Wk)} fall times {sorted(ft)}")
    for r in Wk:
        if "jumps" in r:
            print(f"  s{r['seed']} fall {r['fall']!s:>5} jumps/s {r['jumps']:5.2f} pitch {r['pm']:+5.1f} drift {r['drift'] if r['drift'] is None else round(r['drift'], 1)!s:>5} yaw2s {r['yaw2']:+6.1f} dist_x {r['dx']}")
    wk = [r for r in Wk if "jumps" in r]
    print("  MED jumps/s %.2f pitch %+.1f drift %+.1f yaw2s %+.1f" % (med(wk, "jumps"), med(wk, "pm"), med(wk, "drift"), med(wk, "yaw2")))
