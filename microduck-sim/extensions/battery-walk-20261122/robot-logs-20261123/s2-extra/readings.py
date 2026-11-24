"""Readings 1 (head at stand) and 2 (start delay) from the extract.py caches. Mac mini. Usage: python readings.py
q order = joint IDs 1..14 (walk_brain NAMES): 0 R ankle, 1 R knee, 2 R hip pitch, 3 R hip roll, 4 R hip yaw,
5 L ankle, 6 L knee, 7 L hip pitch, 8 L hip roll, 9 L hip yaw, 10 head_pitch, 11 neck_pitch, 12 head_yaw, 13 head_roll.
Pitch = atan2(gb_x, -gb_z) in deg (fall_anatomy.pr), + = trunk leaning forward (nose down).
Run: contiguous rows (gap <= 0.1 s), same mode, same command key (vx, vy, vtheta rounded to 3), same policy slot.
Stand: walk mode, zero command, >= 3 s, tilt < 30 deg throughout, first 1 s dropped; mean per stand, then mean of stands.
Press: walk-mode nonzero-command run whose previous row (<= 0.1 s before) is a walk-mode zero-command row.
Zero-before = length of that preceding zero run (any slot). Settled = zero run >= 1 s and the largest per-tick change of
any leg joint (q[0:10]) over its last 1 s < 0.002 rad. Presses shorter than 1.0 s are left out of reading 2 (counted).
Onset, turn (vx = vy = 0, vtheta != 0): yaw rate = -gyro_body . gb/|gb| (world-up, + left, odo2.py), 5-tick trailing
mean, signed by the command; press mean = mean signed rate over the press; onset = first tick where the smoothed signed
rate >= 25 % of the press mean; a press whose mean is under 5 deg/s, or with no such tick, never started.
Onset, other presses (straight, backward, mixed): first tick where any leg joint is more than 0.05 rad from its mean over
the last 0.1 s before the press; none within the press = never started."""
import glob, os
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
CACHE = os.path.join(HERE, "cache")
GROUPS = ["walk61", "b2", "a1", "a2", "b1"]
HEAD = {"head_pitch": 10, "neck_pitch": 11, "head_yaw": 12, "head_roll": 13}


def runs(d, by_slot=True):
    t, mode, cmd, pol = d["t"], d["mode"], np.round(d["cmd"], 3), d["policy"]
    out, a = [], 0
    for i in range(1, len(t) + 1):
        if i == len(t) or t[i] - t[i - 1] > 0.1 or mode[i] != mode[a] or (by_slot and pol[i] != pol[a]) or \
                not np.array_equal(cmd[i], cmd[a], equal_nan=True):
            out.append((a, i - 1))
            a = i
    return out


def tilt(gb):
    n = np.linalg.norm(gb, axis=1)
    return np.degrees(np.arccos(np.clip(-gb[:, 2] / n, -1, 1)))


def load(g):
    L = []
    for f in sorted(glob.glob(os.path.join(CACHE, g + "__*.npz"))):
        d = dict(np.load(f))
        pol = d["policy"].copy()   # a few rows log policy None mid-run: carry the previous slot
        for i in range(1, len(pol)):
            if pol[i] == "None":
                pol[i] = pol[i - 1]
        d["policy"] = pol
        L.append((os.path.basename(f).split("__", 1)[1], d))
    return L


def reading1():
    print("== 1. head at stand: walk mode, zero command, >= 3 s, first 1 s dropped (mean of per-stand means)")
    ref = {}
    for g in GROUPS:
        S, STILL = {}, {}
        for name, d in load(g):
            t, cmd = d["t"], np.round(d["cmd"], 3)
            for a, b in runs(d):
                if d["mode"][a] != "walk" or np.any(cmd[a] != 0) or t[b] - t[a] < 3.0:
                    continue
                if tilt(d["gb"][a:b + 1]).max() >= 30:
                    continue
                k = np.arange(a, b + 1)[t[a:b + 1] >= t[a] + 1.0]
                gb = d["gb"][k]
                pitch = np.degrees(np.arctan2(gb[:, 0], -gb[:, 2])).mean()
                S.setdefault(d["policy"][a], []).append([pitch] + [np.degrees(d["q"][k, j]).mean() for j in HEAD.values()]
                                                        + [t[b] - t[a]])
                # still-only ticks: every leg joint changed < 0.002 rad per tick over the trailing 1 s (50 ticks)
                dq = np.r_[np.inf, np.abs(np.diff(d["q"][a:b + 1, :10], axis=0)).max(1)]
                mx = np.array([dq[max(0, i - 49):i + 1].max() for i in range(len(dq))])
                ks = np.arange(a, b + 1)[(mx < 0.002) & (t[a:b + 1] >= t[a] + 1.0)]
                if len(ks):
                    gs = d["gb"][ks]
                    STILL.setdefault(d["policy"][a], []).append((len(ks), np.degrees(np.arctan2(gs[:, 0], -gs[:, 2])).sum(),
                                                                 np.degrees(d["q"][ks][:, 11]).sum(), np.degrees(d["q"][ks][:, 10]).sum()))
        for slot, v in sorted(STILL.items()):
            v = np.array(v); n = v[:, 0].sum()
            print(f"{g:7s} slot {slot:5s} still-only ticks {int(n)} ({n * 0.021:.0f} s): pitch {v[:, 1].sum() / n:+.2f} "
                  f"neck_pitch {v[:, 2].sum() / n:+.1f} head_pitch {v[:, 3].sum() / n:+.1f}")
        for slot, v in sorted(S.items()):
            v = np.array(v); m = v[:, :5].mean(0)
            line = f"{g:7s} slot {slot:5s} n {len(v):3d} stands ({v[:, 5].sum():.0f} s): pitch {m[0]:+.2f}  " + \
                "  ".join(f"{n} {x:+.1f}" for n, x in zip(HEAD, m[1:]))
            if g == "walk61":
                ref[slot] = m
            else:
                for rs, rm in sorted(ref.items()):
                    dd = m - rm
                    line += f" | vs walk61 {rs}: pitch {dd[0]:+.2f} " + " ".join(f"{n.split('_')[0][0]}{n.split('_')[1][0]} {x:+.1f}" for n, x in zip(HEAD, dd[1:]))
            print(line)


def reading2():
    print("== 2. start delay (presses >= 1.0 s that follow a walk-mode zero command)")
    for g in GROUPS:
        R, short, listing = [], 0, []
        for name, d in load(g):
            t, cmd, q, gb, gy, mode = d["t"], np.round(d["cmd"], 3), d["q"], d["gb"], d["gyro"], d["mode"]
            walk_i = np.where(mode == "walk")[0]
            t0 = t[walk_i[0]] if len(walk_i) else t[0]
            yr = np.degrees(-np.sum(gy * gb, 1) / np.linalg.norm(gb, axis=1))
            RU = runs(d, by_slot=False)
            for n, (a, b) in enumerate(RU):
                if n == 0 or mode[a] != "walk" or np.all(cmd[a] == 0) or np.any(np.isnan(cmd[a])):
                    continue
                pa, pb = RU[n - 1]
                if mode[pa] != "walk" or np.any(cmd[pa] != 0) or t[a] - t[pb] > 0.1:
                    continue
                # zero run may span slot changes: extend back over adjacent zero walk runs
                za, m = pa, n - 1
                while m > 0:
                    qa, qb = RU[m - 1]
                    if mode[qa] == "walk" and np.all(cmd[qa] == 0) and t[za] - t[qb] <= 0.1:
                        za, m = qa, m - 1
                    else:
                        break
                zero_s = t[pb] - t[za] + 0.02
                dur = t[b] - t[a] + 0.02
                if dur < 1.0:
                    short += 1
                    continue
                last = np.arange(za, pb + 1)[t[za:pb + 1] >= t[a] - 1.0]
                dq = np.abs(np.diff(q[last][:, :10], axis=0)).max() if len(last) > 1 else np.inf
                settled = zero_s >= 1.0 and dq < 0.002
                vx, vy, vt = cmd[a]
                k = np.arange(a, b + 1)
                if vx == 0 and vy == 0 and vt != 0:
                    kind = "turn"
                    s = np.sign(vt) * yr[k]
                    sm = np.convolve(s, np.ones(5) / 5)[:len(s)]
                    sm[:4] = np.cumsum(s[:4]) / np.arange(1, 5)
                    mean = s.mean()
                    hit = np.where(sm >= 0.25 * mean)[0] if mean >= 5 else []
                else:
                    kind = "back" if vx < 0 else ("straight" if vx > 0 and vy == 0 and vt == 0 else "mixed")
                    pre = np.arange(za, pb + 1)[t[za:pb + 1] >= t[a] - 0.1]
                    ref = q[pre][:, :10].mean(0)
                    hit = np.where(np.abs(q[k][:, :10] - ref).max(1) > 0.05)[0]
                delay = float(t[k[hit[0]]] - t[a]) if len(hit) else None
                R.append(dict(settled=settled, delay=delay, kind=kind))
                if delay is None or delay > 1.0:
                    listing.append(f"   {name} t {t[a] - t0:7.1f} s {kind:8s} cmd {vx:+.2f},{vy:+.2f},{vt:+.2f} dur {dur:4.1f} zero {zero_s:5.1f} s "
                                   f"settled {settled} maxdq {dq:.4f} delay {'never' if delay is None else f'{delay:.2f}'}")
        for st in (True, False):
            P = [r for r in R if r["settled"] == st]
            D = [r["delay"] for r in P if r["delay"] is not None]
            by = {}
            for r in P:
                by.setdefault(r["kind"], []).append(r)
            kinds = " ".join(f"{k}:{len(v)}/med {np.median([x['delay'] for x in v if x['delay'] is not None]) if any(x['delay'] is not None for x in v) else float('nan'):.2f}"
                             for k, v in sorted(by.items()))
            print(f"{g:7s} {'settled' if st else 'not settled'}: n {len(P)}, median delay {np.median(D) if D else float('nan'):.2f} s, "
                  f">1.0 s {sum(x > 1.0 for x in D)}, never {len(P) - len(D)}  [{kinds}]")
        print(f"{g:7s} presses < 1.0 s left out: {short}; slow or never ({len(listing)}):")
        for l in listing[:25]:
            print(l)


if __name__ == "__main__":
    reading1()
    reading2()
