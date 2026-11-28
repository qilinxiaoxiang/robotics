"""Slow gyro error in the 10 robot groundpick61 bends (2026-11-27): the logged BNO085 gyro against the body rate
differentiated from the logged BNO085 quaternion, per phase (descent, hold, rise) and axis, both low-passed alike
(centred 5-sample mean, and a centred 0.5 s = 25-sample mean). Feeds: whether the skill gyro table
(skill_gyro_table.json, white noise from a high-pass estimator that removes slow errors) leaves the replay cleaner than
the real sensor.

Frames: the log holds the raw sensor-frame quat (w, x, y, z) and gyro. Quaternion rate in the sensor frame is
w_s = 2 log(conj(q_k-1) q_k+1) / (t_k+1 - t_k-1) (central difference, real tick times t). Both are then mapped to the
body frame the policy sees with the brain's own chain (walk_brain: MOUNT_FIX, IMU_MOUNT_QUAT, IMU_PITCH_TRIM;
gyro_body = apply_inverse(K, gyro), K = MOUNT_FIX * IMU_MOUNT_QUAT * trim^-1). A free 3x3 least-squares fit of gyro on
quat rate checks that both outputs share one frame.

Ticks used: fresh and IMU-valid with a fresh, valid neighbour each side (as bend_conditions.py); a low-passed value
needs its whole window of usable ticks. Log analysis only.

  /Users/xiangzheng/code/robotics/microduck-sim/microduck_rl/.venv/bin/python gyro_slow_error.py
"""
import glob
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import bend_conditions as bc  # noqa: E402  (load, phase_of, RR; it also puts walk_brain on the path)

wb = bc.wb
PHASES = ("descent", "hold", "rise")
AX = ("x", "y", "z")
LAGS = list(range(-6, 7))  # ticks; positive = gyro behind the quaternion rate
K = wb.qmul(wb.qmul(wb.MOUNT_FIX, wb.IMU_MOUNT_QUAT),
            (wb.IMU_PITCH_TRIM[0], -wb.IMU_PITCH_TRIM[1], -wb.IMU_PITCH_TRIM[2], -wb.IMU_PITCH_TRIM[3]))
SKILL = json.load(open(os.path.join(HERE, "skill_gyro_table.json")))


def qconj(q):
    return np.array([q[0], -q[1], -q[2], -q[3]])


def qmul(a, b):
    return np.array(wb.qmul(tuple(a), tuple(b)))


def qlog_rate(qa, qb, dt):
    d = qmul(qconj(qa), qb)
    if d[0] < 0:
        d = -d
    s = np.linalg.norm(d[1:])
    ang = 2 * math.atan2(s, d[0])
    return (d[1:] / s * ang / dt) if s > 1e-12 else np.zeros(3)


def to_body(v):
    return np.array(wb.apply_inverse(K, tuple(v)))


def smooth(x, ok, w):
    """Centred w-sample mean; NaN unless all w samples are usable."""
    n = len(x)
    out = np.full_like(x, np.nan)
    h = w // 2
    for k in range(h, n - h):
        s = slice(k - h, k + h + 1)
        if ok[s].all():
            out[k] = x[s].mean(0)
    return out


def bend_series(raw, rows, time_key="t"):
    n = len(rows)
    t = np.array([r["t"] - (r.get("imu_age") or 0.0) if time_key == "sample" else r["t"] for r in rows])
    fresh = np.array([bool(r.get("fresh")) for r in rows])
    iv = np.array([bool(r.get("imu_valid")) and bool(r.get("quat")) and bool(r.get("gyro")) for r in rows])
    use = fresh & iv
    quat = np.array([r["quat"] if r.get("quat") else [np.nan] * 4 for r in rows], float)
    gs = np.array([r["gyro"] if r.get("gyro") else [np.nan] * 3 for r in rows], float)
    ws = np.full((n, 3), np.nan)
    ok = np.zeros(n, bool)
    for k in range(1, n - 1):
        if use[k - 1] and use[k] and use[k + 1] and t[k + 1] > t[k - 1]:
            ws[k] = qlog_rate(quat[k - 1], quat[k + 1], t[k + 1] - t[k - 1])
            ok[k] = True
    gb = np.array([to_body(g) if np.isfinite(g).all() else [np.nan] * 3 for g in gs])
    wbd = np.array([to_body(w) if np.isfinite(w).all() else [np.nan] * 3 for w in ws])
    ph = np.array([bc.phase_of(r, raw["t_rise"]) or "" for r in rows])
    return dict(t=t, ok=ok, gs=gs, ws=ws, gb=gb, wb=wbd, ph=ph, use=use,
                g5=smooth(gb, ok, 5), w5=smooth(wbd, ok, 5), g25=smooth(gb, ok, 25), w25=smooth(wbd, ok, 25))


def stats(G, W):
    """Per axis: bias, slope of G on W, rms(G - W), rms(W), n."""
    out = []
    for a in range(3):
        g, w = G[:, a], W[:, a]
        m = np.isfinite(g) & np.isfinite(w)
        g, w = g[m], w[m]
        if len(g) < 10:
            out.append(None)
            continue
        vw = np.var(w)
        slope = float(np.cov(g, w, bias=True)[0, 1] / vw) if vw > 1e-10 else float("nan")
        out.append(dict(n=int(m.sum()), bias=float(np.mean(g - w)), slope=slope,
                        rms_diff=float(np.sqrt(np.mean((g - w) ** 2))), rms_true=float(np.sqrt(np.mean(w ** 2))),
                        corr=float(np.corrcoef(g, w)[0, 1]) if np.std(g) > 0 and vw > 0 else float("nan")))
    return out


def lag_ms(series, phase, a, tick):
    """Lag (ms) maximising the pooled correlation of g5[k+L] with w5[k], k in the phase; parabolic refinement."""
    cs = []
    for L in LAGS:
        gg, ww = [], []
        for S in series:
            n = len(S["ph"])
            for k in range(max(0, -L), min(n, n - L)):
                if S["ph"][k] == phase and np.isfinite(S["w5"][k, a]) and np.isfinite(S["g5"][k + L, a]):
                    gg.append(S["g5"][k + L, a])
                    ww.append(S["w5"][k, a])
        gg, ww = np.array(gg), np.array(ww)
        cs.append(float(np.corrcoef(gg, ww)[0, 1]) if len(gg) > 10 and gg.std() > 0 and ww.std() > 0 else np.nan)
    cs = np.array(cs)
    if not np.isfinite(cs).any():
        return float("nan"), cs.tolist()
    i = int(np.nanargmax(cs))
    d = 0.0
    if 0 < i < len(cs) - 1 and np.isfinite(cs[i - 1]) and np.isfinite(cs[i + 1]):
        den = cs[i - 1] - 2 * cs[i] + cs[i + 1]
        d = 0.5 * (cs[i - 1] - cs[i + 1]) / den if den < 0 else 0.0
    return float((LAGS[i] + d) * tick * 1000), cs.tolist()


def frame_fit(series):
    """Least-squares 3x3 M with g_s ~ M w_s (sensor frame, 5-sample low-passed, all phases)."""
    G, Wm = [], []
    for S in series:
        g5 = smooth(S["gs"], S["ok"], 5)
        w5 = smooth(S["ws"], S["ok"], 5)
        m = np.isfinite(g5).all(1) & np.isfinite(w5).all(1)
        G.append(g5[m])
        Wm.append(w5[m])
    G, Wm = np.concatenate(G), np.concatenate(Wm)
    M, *_ = np.linalg.lstsq(Wm, G, rcond=None)
    return M.T


def main():
    paths = sorted(glob.glob(os.path.join(bc.RR, "windows", "raw_gp11*.json.gz")))
    names, series, series_s = [], [], []
    for p in paths:
        raw, rows = bc.load(p)
        names.append(raw["name"])
        series.append(bend_series(raw, rows))
        series_s.append(bend_series(raw, rows, "sample"))
    tick = float(np.nanmedian(np.concatenate([np.diff(S["t"]) for S in series])))
    J = dict(bends=names, tick_s=tick, mount_K=list(K), report="BNO085 'game' mode: Game Rotation Vector 0x08 + "
             "Gyroscope Calibrated 0x02 (imu_reader.py default; logged gyro is quantised to 1/512 rad/s = the 0x02 Q9 "
             "scale, 0x2A would be Q10)", phases={}, per_bend={})
    lines = []
    pr = lines.append
    pr(f"Gyro slow error: {len(names)} robot bends, gyro vs quaternion rate (body frame), tick median {tick * 1000:.1f} ms")
    M = frame_fit(series)
    J["frame_fit_sensor"] = M.tolist()
    pr("Frame: free fit g_sensor = M w_sensor (5-sample low-pass, all phases):")
    for row in M:
        pr("   [" + ", ".join(f"{x:+.3f}" for x in row) + "]")
    # which body axis carries the bend: rms of 25-sample quat rate per axis in descent
    for phase in PHASES:
        W = np.concatenate([S["w25"][S["ph"] == phase] for S in series])
        pr(f"  {phase}: rms 0.5 s body rate per axis x/y/z " + " / ".join(f"{np.sqrt(np.nanmean(W[:, a] ** 2)):.3f}"
                                                                         for a in range(3)) +
           f"; mean y {np.nanmean(W[:, 1]):+.3f} rad/s")
    for phase in PHASES:
        P = {}
        pr(f"\n== {phase}")
        for lp in ("5", "25"):
            G = np.concatenate([S["g" + lp][S["ph"] == phase] for S in series])
            W = np.concatenate([S["w" + lp][S["ph"] == phase] for S in series])
            st = stats(G, W)
            P["lp" + lp] = dict(zip(AX, st))
            for a, s in zip(AX, st):
                if s is None:
                    continue
                pr(f"  lp {lp:>2} {a}: n {s['n']:4d} bias {s['bias']:+.4f} slope {s['slope']:.3f} corr {s['corr']:.3f} "
                   f"rms diff {s['rms_diff']:.4f} / rms true {s['rms_true']:.4f}")
        P["lag_ms"], P["lag_corr"] = {}, {}
        P["lag_ms_sample_time"] = {}
        for a, an in enumerate(AX):
            L, cs = lag_ms(series, phase, a, tick)
            Ls, _ = lag_ms(series_s, phase, a, tick)
            P["lag_ms"][an], P["lag_corr"][an], P["lag_ms_sample_time"][an] = L, cs, Ls
        pr("  lag (gyro behind quat rate, ms) x/y/z: " + " / ".join(f"{P['lag_ms'][a]:+.0f}" for a in AX) +
           "  (with IMU sample times t - imu_age: " + " / ".join(f"{P['lag_ms_sample_time'][a]:+.0f}" for a in AX) + ")")
        if phase == "hold":
            G = np.concatenate([S["gb"][(S["ph"] == "hold") & S["use"]] for S in series])
            P["gyro_mean_hold"] = np.nanmean(G, 0).tolist()
            P["gyro_mean_hold_per_bend"] = {n: np.mean(S["gb"][(S["ph"] == "hold") & S["use"]], 0).tolist()
                                            for n, S in zip(names, series) if ((S["ph"] == "hold") & S["use"]).sum()}
            pb = np.array(list(P["gyro_mean_hold_per_bend"].values()))
            pr("  hold raw gyro mean (body) x/y/z " + " / ".join(f"{x:+.4f}" for x in P["gyro_mean_hold"]) +
               f"; per-bend range ({len(pb)} bends with a hold) " +
               " / ".join(f"[{pb[:, a].min():+.4f},{pb[:, a].max():+.4f}]" for a in range(3)))
            # quiet hold: 0.5 s quat rate under 0.02 rad/s on every axis
            Gq = np.concatenate([S["gb"][(S["ph"] == "hold") & S["use"] & (np.abs(S["w25"]) < 0.02).all(1)]
                                 for S in series])
            P["gyro_mean_quiet_hold"] = np.mean(Gq, 0).tolist()
            P["gyro_sd_quiet_hold"] = np.std(Gq, 0).tolist()
            P["n_quiet_hold"] = int(len(Gq))
            pr(f"  quiet hold (|0.5 s quat rate| < 0.02 all axes, n {len(Gq)}): raw gyro mean x/y/z " +
               " / ".join(f"{x:+.4f}" for x in P["gyro_mean_quiet_hold"]) + "  sd " +
               " / ".join(f"{x:.4f}" for x in P["gyro_sd_quiet_hold"]))
        P["skill_sd"] = SKILL["sd"][phase]
        J["phases"][phase] = P
    pr("\n== per bend, pitch (body y), 0.5 s low-pass: bias / slope / rms diff / rms true per phase")
    for n, S in zip(names, series):
        D = {}
        parts = []
        for phase in PHASES:
            m = S["ph"] == phase
            st = stats(S["g25"][m], S["w25"][m])
            D[phase] = dict(zip(AX, st))
            s = st[1]
            parts.append(f"{phase[:4]} " + (f"{s['bias']:+.3f}/{s['slope']:.2f}/{s['rms_diff']:.3f}/{s['rms_true']:.3f}"
                                            if s else "n/a"))
        J["per_bend"][n] = D
        pr(f"  {n}: " + "; ".join(parts))
    txt = "\n".join(lines)
    print(txt)
    open(os.path.join(HERE, "gyro_slow_error.txt"), "w").write(txt + "\n")
    json.dump(J, open(os.path.join(HERE, "gyro_slow_error.json"), "w"), indent=1)


if __name__ == "__main__":
    main()
