"""Is the MicroDuck's walking gyro spread sensor noise or real trunk motion? (2026-11-23, sim/robot logs only)

Usage (Mac mini): python gyro_signal.py OUT.json  (paths below are relative to battery-walk-20261122/)
Streams every log line by line. Walking stretch = consecutive ticks in walk mode with a non-zero command (robot) or
inside the sim's walk window, upright (gravity z < -0.85), IMU valid, gaps < 0.08 s, constant command; first 1 s and
last 0.5 s dropped; >= 3 s kept.

Per stretch, per gyro axis (gyro_body, body frame, what the policy sees):
  rms, sd, diff_sd, ratio = diff_sd / leg_rms (leg_rms = rms over ticks and the 10 leg joints of logged dq)
  autocorrelation of the gyro and of its first difference at lags 1..5
  step-locked fraction: gyro folded on the gait phase (Hilbert phase of the band-passed right hip pitch, 20 bins);
      var(phase average) / var(gyro), finite-sample bias removed; same for the first difference
  kinematic R2 (cross-validated, pooled per group): gyro predicted from encoder joint rates (diff of q / dt, the
      10 leg joints at lags -1, 0, +1, each also times the stance-half sign); share of gyro variance that the legs'
      own motion explains, with no IMU input. Also for the 5-25 Hz part (both sides high-passed).
  gravity coherence (pooled cross spectra): coherence between the gyro roll/pitch rate and the rate implied by the
      change of the logged gravity vector (gdot = -w x g), by band. On the robot the gravity comes from the BNO085's
      own fusion of the same gyro, so this cannot separate a gyro-chip error from motion; in the sim gravity is true.
  spectrum (Welch 128 ticks, pooled): share of variance in harmonic bands k*f0 +- 0.25 f0 (k >= 1), below 0.75 f0,
      and 8-25 Hz, each with the share a white signal would put there.
Timing (robot): imu_age percentiles, share of ticks whose imu_seq did not change, frames per tick, loop dt.
"""
import glob
import json
import math
import os
import sys

import numpy as np
from scipy import signal

BASE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RHP = 2  # right_hip_pitch slot in walk_brain NAMES (ids 1..14: r ankle, r knee, r hip pitch, ...)
NB = 20
NPS = 128

SOURCES = []
for f in sorted(glob.glob(os.path.join(BASE, "robot-logs-20261122", "duck_wired_log_*.jsonl"))):
    SOURCES.append(("robot_new3000", f, None))
for f in sorted(glob.glob(os.path.join(BASE, "stability-scorecard-20261122", "ref650", "duck_wired_log_*.jsonl"))):
    SOURCES.append(("robot_old650", f, None))
for f in sorted(glob.glob(os.path.join(BASE, "s1-sim-screen-20261123", "ga_ticks", "*.jsonl"))):
    n = os.path.basename(f)[:-6]
    pol, kind, _ = n.rsplit("_", 2)
    if kind in ("A1gate", "A2gyro", "A4none", "A3vel"):
        SOURCES.append((f"sim_{pol}_{kind}", f, (7.0, 16.0)))
for f in sorted(glob.glob(os.path.join(BASE, "s1-sim-screen-20261123", "ticks", "bw-s1-ref-walk61_walk_s*.jsonl"))):
    SOURCES.append(("sim_bw-s1-ref-walk61_nonoise_fric1", f, (7.0, 21.0)))


def robot_stretches(path):
    cur, last_t, key = [], None, None
    with open(path, "rb") as fh:
        for raw in fh:
            if b'"mode": "walk"' not in raw:
                if cur:
                    yield cur
                cur, last_t, key = [], None, None
                continue
            try:
                r = json.loads(raw)
            except ValueError:
                continue
            c = r.get("cmd") or {}
            k = (c.get("vx") or 0, c.get("vy") or 0, c.get("vtheta") or 0)
            gb, g = r.get("gb"), r.get("gyro_body")
            ok = (r.get("mode") == "walk" and any(k) and r.get("imu_valid") and g and gb and gb[2] < -0.85
                  and r.get("q") and r.get("dq"))
            if not ok or (last_t is not None and r["t"] - last_t > 0.08) or (key is not None and k != key):
                if cur:
                    yield cur
                cur, key = [], None
            if ok:
                cur.append(dict(t=r["t"], g=g, gb=gb, q=r["q"][:10], dq=r["dq"][:10], age=r.get("imu_age"),
                                seq=r.get("imu_seq"), cmd=k, pol=r.get("policy")))
                last_t, key = r["t"], k
            else:
                last_t = None
    if cur:
        yield cur


def sim_stretches(path, win):
    cur, last_t = [], None
    with open(path) as fh:
        for line in fh:
            r = json.loads(line)
            gb, g = r.get("gb"), r.get("gyro_body")
            ok = (win[0] <= r["t"] < win[1] and r.get("mode") == "walk" and g and gb and gb[2] < -0.85)
            if not ok or (last_t is not None and r["t"] - last_t > 0.08):
                if cur:
                    yield cur
                cur = []
            if ok:
                cur.append(dict(t=r["t"], g=g, gb=gb, q=r["q"][:10], dq=r["dq"][:10], age=None, seq=None,
                                cmd=(0.25, 0, 0), pol=r.get("policy")))
                last_t = r["t"]
            else:
                last_t = None
    if cur:
        yield cur


def acf(x, lags=5):
    x = x - x.mean()
    v = float(np.dot(x, x))
    return [float(np.dot(x[:-k], x[k:]) / v) if v > 0 else None for k in range(1, lags + 1)]


def locked_frac(x, ph):
    b = np.minimum((ph / (2 * np.pi) * NB).astype(int), NB - 1)
    tot = float(np.var(x))
    if tot <= 0:
        return None
    tmpl = np.array([x[b == i].mean() if np.any(b == i) else x.mean() for i in range(NB)])
    fit = tmpl[b]
    res = float(np.var(x - fit))
    return float(max(0.0, (np.var(fit) - res * NB / len(x)) / tot))


def analyse(S):
    t = np.array([s["t"] for s in S], float)
    keep = (t - t[0] >= 1.0) & (t[-1] - t >= 0.5)
    S = [s for s, k in zip(S, keep) if k]
    if len(S) < 150:
        return None
    t = np.array([s["t"] for s in S], float)
    g = np.array([s["g"] for s in S], float)
    gb = np.array([s["gb"] for s in S], float)
    q = np.array([s["q"] for s in S], float)
    dq = np.array([s["dq"] for s in S], float)
    dt = np.diff(t)
    dtm = float(np.median(dt))
    fs = 1.0 / dtm
    leg = float(np.sqrt(np.mean(dq ** 2)))
    d = np.diff(g, axis=0)
    out = dict(n=len(S), dur=float(t[-1] - t[0]), dt_med=dtm, fs=fs, leg_rms=leg, cmd=S[0]["cmd"],
               pol=sorted({str(s["pol"]) for s in S}))
    out["rms"] = np.sqrt((g ** 2).mean(0)).tolist()
    out["sd"] = g.std(0).tolist()
    out["mean"] = g.mean(0).tolist()
    out["diff_sd"] = d.std(0).tolist()
    out["ratio"] = (d.std(0) / leg).tolist()
    out["acf_g"] = [acf(g[:, a]) for a in range(3)]
    out["acf_d"] = [acf(d[:, a]) for a in range(3)]
    # gait phase from right hip pitch
    f, P = signal.welch(q[:, RHP] - q[:, RHP].mean(), fs=fs, nperseg=min(NPS, len(S)))
    m = (f > 0.4) & (f < 4.0)
    i = int(np.argmax(np.where(m, P, 0)))
    if 0 < i < len(f) - 1:
        a_, b_, c_ = np.log(P[i - 1] + 1e-30), np.log(P[i] + 1e-30), np.log(P[i + 1] + 1e-30)
        off = 0.5 * (a_ - c_) / (a_ - 2 * b_ + c_) if (a_ - 2 * b_ + c_) != 0 else 0.0
        f0 = float(f[i] + off * (f[1] - f[0]))
    else:
        f0 = float(f[i])
    sos = signal.butter(2, [0.6 * f0, 1.6 * f0], btype="band", fs=fs, output="sos")
    hp = signal.sosfiltfilt(sos, q[:, RHP] - q[:, RHP].mean())
    ph = np.mod(np.angle(signal.hilbert(hp)), 2 * np.pi)
    cycles = float((np.unwrap(np.angle(signal.hilbert(hp)))[-1] - np.unwrap(np.angle(signal.hilbert(hp)))[0]) / (2 * np.pi))
    out["f0"] = f0
    out["cycles"] = cycles
    out["f0_from_cycles"] = cycles / out["dur"]
    out["locked_g"] = [locked_frac(g[:, a], ph) for a in range(3)]
    out["locked_d"] = [locked_frac(d[:, a], ph[1:]) for a in range(3)]
    # features for the kinematic regression: encoder joint rates at lags -1, 0, +1 (x stance-half sign)
    w = np.vstack([np.zeros((1, 10)), np.diff(q, axis=0) / np.maximum(dt, 1e-3)[:, None]])
    h = np.where(ph < np.pi, 1.0, -1.0)[:, None]
    lag = [np.roll(w, s, axis=0) for s in (-1, 0, 1)]
    X = np.hstack(lag + [x * h for x in lag] + [h, np.ones_like(h)])
    sl = slice(2, len(S) - 2)
    out["_X"] = X[sl]
    out["_g"] = g[sl]
    hpf = signal.butter(2, 5.0, btype="high", fs=fs, output="sos")
    Xh = signal.sosfiltfilt(hpf, X[:, :60], axis=0)
    out["_Xh"] = Xh[sl]
    out["_gh"] = signal.sosfiltfilt(hpf, g, axis=0)[sl]
    # spectra: gyro PSD and cross spectra with the gravity-implied rate
    gdot = np.gradient(gb, t, axis=0)
    # gdot = -w x g  ->  least-squares w_perp per tick; roll/pitch components only (yaw is unobservable from gravity)
    wg = np.cross(gb, gdot) / np.sum(gb ** 2, axis=1, keepdims=True)  # w_perp = g x gdot / |g|^2
    out["_psd"], out["_csd"] = [], []
    nps = min(NPS, len(S))
    for a in range(3):
        fa, Pg = signal.welch(g[:, a] - g[:, a].mean(), fs=fs, nperseg=nps)
        out["_psd"].append((fa, Pg))
    for a in range(2):
        fa, Pxx = signal.welch(g[:, a], fs=fs, nperseg=nps)
        _, Pyy = signal.welch(wg[:, a], fs=fs, nperseg=nps)
        _, Pxy = signal.csd(g[:, a], wg[:, a], fs=fs, nperseg=nps)
        out["_csd"].append((fa, Pxx, Pyy, Pxy))
    # integral test over windows: integral of -w x g vs actual gravity change, x/y components
    integ = {}
    pred = -np.cross(g, gb) * np.concatenate([[dtm], dt])[:, None]
    cs = np.cumsum(pred, axis=0)
    for W in (10, 25, 50):
        idx = np.arange(0, len(S) - W, max(1, W // 2))
        if len(idx) < 4:
            continue
        P_ = cs[idx + W, :2] - cs[idx, :2]
        A_ = gb[idx + W, :2] - gb[idx, :2]
        integ[W] = (P_, A_)
    out["_integ"] = integ
    if S[0]["age"] is not None:
        ages = np.array([s["age"] for s in S if s["age"] is not None], float)
        seq = np.array([s["seq"] for s in S if s["seq"] is not None], float)
        ds = np.diff(seq)
        out["timing"] = dict(age_p50=float(np.percentile(ages, 50)), age_p90=float(np.percentile(ages, 90)),
                             age_p99=float(np.percentile(ages, 99)), age_max=float(ages.max()),
                             seq_repeat_frac=float(np.mean(ds == 0)) if len(ds) else None,
                             frames_per_tick_med=float(np.median(ds)) if len(ds) else None,
                             dt_p50=float(np.percentile(dt, 50)), dt_p99=float(np.percentile(dt, 99)),
                             dt_gt30ms_frac=float(np.mean(dt > 0.030)))
    return out


def r2_cv(Xs, gs):
    """2-fold (alternate stretches; first/second half if one stretch) ridge regression, per axis R2 on held-out."""
    if not Xs:
        return None
    folds = [([], []), ([], [])]
    if len(Xs) == 1:
        n = len(Xs[0]) // 2
        folds[0][0].append(Xs[0][:n]); folds[0][1].append(gs[0][:n])
        folds[1][0].append(Xs[0][n:]); folds[1][1].append(gs[0][n:])
    else:
        for k, (X, g) in enumerate(zip(Xs, gs)):
            folds[k % 2][0].append(X); folds[k % 2][1].append(g)
    res = []
    for tr, te in ((0, 1), (1, 0)):
        Xtr, gtr = np.vstack(folds[tr][0]), np.vstack(folds[tr][1])
        Xte, gte = np.vstack(folds[te][0]), np.vstack(folds[te][1])
        lam = 1e-3 * np.trace(Xtr.T @ Xtr) / Xtr.shape[1]
        B = np.linalg.solve(Xtr.T @ Xtr + lam * np.eye(Xtr.shape[1]), Xtr.T @ gtr)
        e = gte - Xte @ B
        res.append((np.sum(e ** 2, 0), np.sum((gte - gte.mean(0)) ** 2, 0)))
    se = res[0][0] + res[1][0]
    st = res[0][1] + res[1][1]
    return (1 - se / st).tolist()


def wmean(vals, wts):
    v = [(x, w) for x, w in zip(vals, wts) if x is not None]
    if not v:
        return None
    return float(sum(x * w for x, w in v) / sum(w for _, w in v))


def spread(vals):
    v = [x for x in vals if x is not None]
    return [float(min(v)), float(max(v))] if v else None


def aggregate(rows):
    W = [r["dur"] for r in rows]
    A = {"seconds": float(sum(W)), "stretches": len(rows), "files": sorted({r["file"] for r in rows}),
         "policies": sorted({p for r in rows for p in r["pol"]})}
    A["leg_rms"] = wmean([r["leg_rms"] for r in rows], W)
    A["f0_hz"] = wmean([r["f0"] for r in rows], W)
    A["f0_spread"] = spread([r["f0"] for r in rows])
    for k in ("rms", "sd", "diff_sd", "ratio", "locked_g", "locked_d"):
        A[k] = [wmean([r[k][a] for r in rows], W) for a in range(3)]
        A[k + "_spread"] = [spread([r[k][a] for r in rows]) for a in range(3)]
    for k in ("acf_g", "acf_d"):
        A[k] = [[wmean([r[k][a][l] for r in rows], W) for l in range(5)] for a in range(3)]
    A["kin_r2"] = r2_cv([r["_X"] for r in rows], [r["_g"] for r in rows])
    A["kin_r2_hp5"] = r2_cv([r["_Xh"] for r in rows], [r["_gh"] for r in rows])
    # random part not explained by the legs' kinematics, as K = sd / leg_rms (lower bound of real motion)
    A["unexplained_sd"] = [float(math.sqrt(max(0.0, 1 - A["kin_r2"][a])) * A["sd"][a]) for a in range(3)]
    A["unexplained_K"] = [x / A["leg_rms"] for x in A["unexplained_sd"]]
    A["white_K_from_diff"] = [x / math.sqrt(2) for x in A["ratio"]]
    # pooled spectra (interpolate onto a common grid 0..25 Hz)
    grid = np.linspace(0, 25, 201)
    bands = {}
    for a in range(3):
        tot = np.zeros_like(grid); harm = 0.0; low = 0.0; hi = 0.0; harm_w = 0.0; low_w = 0.0; hi_w = 0.0; tw = 0.0
        for r in rows:
            fa, Pg = r["_psd"][a]
            f0 = r["f0"]
            df = fa[1] - fa[0]
            var = np.sum(Pg) * df
            if var <= 0:
                continue
            fr = Pg * df / var
            hm = np.zeros_like(fa, bool)
            k = 1
            while k * f0 < fa[-1]:
                hm |= np.abs(fa - k * f0) <= 0.25 * f0
                k += 1
            lm = fa < 0.75 * f0
            him = fa >= 8.0
            w = r["dur"]
            harm += w * fr[hm].sum(); low += w * fr[lm].sum(); hi += w * fr[him].sum()
            harm_w += w * hm.mean(); low_w += w * lm.mean(); hi_w += w * him.mean(); tw += w
            tot += w * np.interp(grid, fa, Pg)
        bands[a] = dict(harmonic=harm / tw, harmonic_if_white=harm_w / tw, below_0p75f0=low / tw,
                        below_if_white=low_w / tw, f8_25=hi / tw, f8_25_if_white=hi_w / tw)
    A["spectrum_bands"] = [bands[a] for a in range(3)]
    # gravity coherence by band, pooled cross spectra (axes x=roll rate, y=pitch rate)
    coh = []
    for a in range(2):
        acc = None
        for r in rows:
            fa, Pxx, Pyy, Pxy = r["_csd"][a]
            vals = [np.interp(grid, fa, Pxx), np.interp(grid, fa, Pyy), np.interp(grid, fa, Pxy.real),
                    np.interp(grid, fa, Pxy.imag)]
            vals = [v * r["dur"] for v in vals]
            acc = vals if acc is None else [x + y for x, y in zip(acc, vals)]
        Pxx, Pyy, Pxy = acc[0], acc[1], acc[2] + 1j * acc[3]
        c = {}
        for lo, hi_ in ((0.3, 5.0), (5.0, 12.0), (12.0, 25.0)):
            m = (grid >= lo) & (grid < hi_)
            # power-weighted coherence: share of gyro power in the band that is coherent with the gravity rate
            c[f"{lo:g}-{hi_:g}Hz"] = float(np.sum(np.abs(Pxy[m]) ** 2 / np.maximum(Pyy[m], 1e-30)) / np.sum(Pxx[m]))
        coh.append(c)
    A["gravity_coherent_share"] = coh
    # integral test: correlation and residual ratio between integrated gyro and gravity change
    integ = {}
    for W_ in (10, 25, 50):
        Ps = [r["_integ"][W_][0] for r in rows if W_ in r["_integ"]]
        As = [r["_integ"][W_][1] for r in rows if W_ in r["_integ"]]
        if not Ps:
            continue
        P_, A_ = np.vstack(Ps), np.vstack(As)
        integ[f"{W_ * 0.02:.1f}s"] = dict(
            n=len(P_),
            corr=[float(np.corrcoef(P_[:, a], A_[:, a])[0, 1]) for a in range(2)],
            resid_over_actual=[float(np.std(P_[:, a] - A_[:, a]) / np.std(A_[:, a])) for a in range(2)],
            slope=[float(np.dot(P_[:, a], A_[:, a]) / np.dot(P_[:, a], P_[:, a])) for a in range(2)])
    A["integral_test_gravity_xy"] = integ
    tim = [r["timing"] for r in rows if r.get("timing")]
    if tim:
        A["timing"] = {k: wmean([x[k] for x in tim], [r["dur"] for r in rows if r.get("timing")])
                       for k in tim[0] if tim[0][k] is not None}
        A["timing_spread"] = {k: spread([x[k] for x in tim]) for k in tim[0] if tim[0][k] is not None}
    return A


def main():
    rows = []
    for grp, path, win in SOURCES:
        it = robot_stretches(path) if win is None else sim_stretches(path, win)
        nst = 0
        for S in it:
            r = analyse(S)
            if r is None:
                continue
            c = r["cmd"]
            cls = "vx0.25" if (abs(c[0] - 0.25) < 1e-6 and not c[1] and not c[2]) else "other"
            # the log's "policy" field only says walk/stand; the walk set per log is from HANDOVER/gap-c2 records:
            # new pack 184800 and 192008 walk61, bat1122c s1b, c2s2b1122 bw-c2-s2b; ref650 logs walk61
            fb = os.path.basename(path)
            pol = ("s1b" if "bat1122c" in fb else "c2s2b" if "c2s2b1122" in fb else "walk61")
            r["file"] = os.path.basename(path)
            r["group"] = f"{grp}|{pol}|{cls}" if grp.startswith("robot") else grp
            rows.append(r)
            nst += 1
        print(f"{grp} {os.path.basename(path)} stretches={nst}", flush=True)
    groups = sorted({r["group"] for r in rows})
    res = {"groups": {}, "per_file": []}
    for gname in groups:
        rr = [r for r in rows if r["group"] == gname]
        res["groups"][gname] = aggregate(rr)
        print("done", gname, round(res["groups"][gname]["seconds"], 1), "s", flush=True)
    for r in rows:
        res["per_file"].append({k: v for k, v in r.items() if not k.startswith("_")})
    # robot + sim pooled supersets
    for name, pref in (("robot_new3000_ALL", "robot_new3000|"), ("robot_old650_ALL", "robot_old650|")):
        rr = [r for r in rows if r["group"].startswith(pref)]
        if rr:
            res["groups"][name] = aggregate(rr)
    with open(sys.argv[1], "w") as fh:
        json.dump(res, fh, indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))


main()
