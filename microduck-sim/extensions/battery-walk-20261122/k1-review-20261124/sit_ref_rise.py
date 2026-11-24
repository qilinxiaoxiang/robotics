"""Rise-window (flag 0 from 6 s) falls of the sitstand61 sit reads: the trunk pitch the rise starts from (at 6.0 s) and
the lowest pitch in the sit window, for rise fallers against seated envs that did not fall. Read-only on reads-j/."""
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent / "reads-j"
DT = 0.02
K6 = int(round(6.0 / DT)) - 1
K4 = int(round(3.96 / DT)) - 1
for stem in ("sit_ref_official_offcond", "sit_ref_official"):
    z = np.load(HERE / f"{stem}_ticks.npz")
    names = [str(x) for x in z["joint_names"]]
    q = z["q"].astype(np.float32)
    knee = 0.5 * (np.abs(q[:, :, names.index("left_knee")]) + np.abs(q[:, :, names.index("right_knee")]))
    pitch = z["pitch"].astype(np.float32)
    tilt = z["tilt"].astype(np.float32)
    fell, ft = z["fell"].astype(bool), z["fall_t"]
    seated6 = (knee[K6] >= 1.0) & ~(fell & (ft <= 6.0))
    rf = fell & (ft > 6.0)
    ok = ~fell & seated6
    print(f"== {stem}: rise fallers {rf.sum()} (seated at 6 s: {(rf & seated6).sum()}), seated non-fallers {ok.sum()}")
    for lab, m in (("rise fallers", rf), ("seated non-fallers", ok)):
        p6 = pitch[K6, m]
        pmin = pitch[K4:K6 + 1, m].min(0)
        print(f"  {lab}: pitch at 6.0 s median {np.median(p6):+.1f} [{p6.min():+.1f},{p6.max():+.1f}], share < -15 deg:"
              f" {np.mean(p6 < -15):.2f}; min pitch 3.96-6 s median {np.median(pmin):+.1f}, share < -20: {np.mean(pmin < -20):.2f}")
    # rise timing of fallers relative to the flag flip
    d = ft[rf] - 6.0
    print(f"  rise fallers' fall time after the flag flip: median {np.median(d):.2f} s, within 2 s: {(d <= 2.0).sum()}, "
          f"later: {(d > 2.0).sum()}")
    # backward falls of seated non-leaned starters during the rise: pitch path
    for i in np.where(rf)[0]:
        k = int(round(float(ft[i]) / DT)) - 1
        print(f"   env {i:3d} fall {ft[i]:.2f} s pitch@6 {pitch[K6, i]:+6.1f} knee@6 {knee[K6, i]:.2f} "
              f"max pitch 6 s..fall {pitch[K6:k + 1, i].max():+6.1f} min {pitch[K6:k + 1, i].min():+6.1f}")
