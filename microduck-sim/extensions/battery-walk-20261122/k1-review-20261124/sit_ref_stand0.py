"""First-stand-window (flag 0, 0-2 s) look at sitstand61 sit reads: does the start pitch or the early knee fold separate
the envs that fall before the sit flag from the rest? Read-only on reads-j/*_ticks.npz."""
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent / "reads-j"
DT = 0.02
for stem in ("sit_ref_official_offcond", "sit_ref_official", "sit_ref_current"):
    z = np.load(HERE / f"{stem}_ticks.npz")
    names = [str(x) for x in z["joint_names"]]
    q = z["q"].astype(np.float32)
    qt = z["q_target"].astype(np.float32)
    kl, kr = names.index("left_knee"), names.index("right_knee")
    hl, hr = names.index("left_hip_pitch"), names.index("right_hip_pitch")
    knee = 0.5 * (np.abs(q[:, :, kl]) + np.abs(q[:, :, kr]))
    kt = 0.5 * (np.abs(qt[:, :, kl]) + np.abs(qt[:, :, kr]))
    pitch = z["pitch"].astype(np.float32)
    fell, ft = z["fell"].astype(bool), z["fall_t"]
    early = fell & (ft <= 2.0)
    rest = ~(fell & (ft <= 2.0))
    print(f"== {stem}: {early.sum()} fall in 0-2 s")
    for lab, m in (("early fallers", early), ("others", rest)):
        if not m.any():
            continue
        p0 = pitch[0, m]
        p10 = pitch[9, m]
        kmax = knee[:100, m].max(0)
        ktmax = kt[:25, m].max(0)
        t_fold = []
        for i in np.where(m)[0]:
            idx = np.where(knee[:100, i] > 0.6)[0]
            t_fold.append((idx[0] + 1) * DT if len(idx) else np.nan)
        t_fold = np.array(t_fold)
        print(f"  {lab} (n={m.sum()}): pitch at 0.02 s median {np.median(p0):+.1f} [{p0.min():+.1f},{p0.max():+.1f}],"
              f" at 0.2 s median {np.median(p10):+.1f} [{p10.min():+.1f},{p10.max():+.1f}];"
              f" max mean|knee| in 0-2 s median {np.median(kmax):.2f}, share > 0.6: {np.mean(kmax > 0.6):.2f};"
              f" max knee target in first 0.5 s median {np.median(ktmax):.2f};"
              f" first knee > 0.6 at median {np.nanmedian(t_fold) if np.isfinite(t_fold).any() else float('nan'):.2f} s")
    # do any non-fallers fold the knees past 0.6 rad under the stand flag?
    nf = ~fell
    print(f"  non-fallers folding knees > 0.6 rad in 0-2 s: {int((knee[:100, nf].max(0) > 0.6).sum())} of {nf.sum()}")
    print(f"  all envs folding knees > 0.6 rad in 0-2 s: {int((knee[:100].max(0) > 0.6).sum())}; of them fell by 2 s:"
          f" {int(((knee[:100].max(0) > 0.6) & early).sum())}, fell later: "
          f"{int(((knee[:100].max(0) > 0.6) & fell & (ft > 2.0)).sum())}")
