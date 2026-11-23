"""Stand steadiness reference for gapcheck.py: stand61 balance-stand segments (zero command, walk mode, unheld) in
walk61/stand61 logs on the 650 mAh pack (11-04..11-17, steady on the robot) against tonight's 3000 mAh stands.
Per segment: gapcheck.steady() numbers; per 1 s window (step 0.1 s): largest tick-to-tick action change and mean leg
rms speed, so the still thresholds and the steady verdict can be read off both distributions.
Heavy (about 1 GB of logs): run on the Mac mini over stand-ref-logs/{ref650,new3000} (gitignored copies of
~/Backups/a7z-duck-logs-local and tonight's logs):
  ~/.venvs/flight-sim/bin/python stand_reference.py > stand_reference.txt   (writes stand_reference.json)"""
import glob
import json
import os
import sys

import numpy as np

W = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, W)
import gapcheck as G  # noqa: E402

GROUPS = {"ref650": "650 mAh pack, walk61/stand61 (steady)", "new3000": "3000 mAh pack, tonight"}


def windows(R):
    A = [r.get("action") for r in R]
    da, last = np.zeros(len(R)), None
    for i, a in enumerate(A):
        if a is not None and last is not None:
            da[i] = float(np.max(np.abs(np.array(a, float) - last)))
        if a is not None:
            last = np.array(a, float)
    dq = np.array([r["dq"][:10] for r in R], float)
    sp = np.sqrt(np.mean(dq ** 2, axis=1))
    return [(float(da[s + 1:s + 50].max(initial=0.0)), float(sp[s:s + 50].mean())) for s in range(0, len(R) - 50, 5)]


def main():
    res = {}
    for g, lab in GROUPS.items():
        segs, win = [], []
        for p in sorted(glob.glob(os.path.join(W, "stand-ref-logs", g, "*.jsonl"))):
            cl, _, _ = G.robot_classes(p)
            for s in cl["stand"]:
                if s["dur"] < 3.0:
                    continue
                st = G.steady(s["rows"])
                m = G.C.metrics(s["rows"])
                st.update(jumps_s=m["jumps_s"] or 0.0, log=os.path.basename(p), fall=s.get("fall"))
                segs.append(st)
                win += windows(s["rows"])
        w = np.array(win) if win else np.zeros((0, 2))
        res[g] = dict(label=lab, segments=segs,
                      win_da_pct={q: float(np.percentile(w[:, 0], q)) for q in (10, 25, 50, 75, 90)} if len(w) else {},
                      win_sp_pct={q: float(np.percentile(w[:, 1], q)) for q in (10, 25, 50, 75, 90)} if len(w) else {})
        print(f"== {g}: {lab}: {len(segs)} stand segments >= 3 s")
        for s in segs:
            print(G.steady_line(s["log"][15:40], s))
        for k in ("jumps_s", "leg_rms", "still_frac", "settle_s", "pitch_sd", "roll_sd", "sway_hz", "p2p_hp", "p2p_hr",
                  "p2p_ank", "p2p_knee"):
            v = [s[k] if s[k] is not None else (s["dur"] if k == "settle_s" else None) for s in segs]
            v = [x for x in v if x is not None]
            if v:
                print(f"   {k:10s} median {np.median(v):.3f}  p10 {np.percentile(v, 10):.3f}  p90 {np.percentile(v, 90):.3f}")
        print(f"   window max action change pct {res[g]['win_da_pct']}")
        print(f"   window mean leg rms speed pct {res[g]['win_sp_pct']}")
        v = G.steady_verdict(segs)
        print(f"   steady verdict with gapcheck.STEADY: {v}")
    json.dump(res, open(os.path.join(W, "stand_reference.json"), "w"), indent=1)


if __name__ == "__main__":
    main()
