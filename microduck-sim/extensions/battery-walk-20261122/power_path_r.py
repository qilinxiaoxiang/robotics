#!/usr/bin/env python3
"""Pack-to-servo power path resistance from walk_wired brain logs (a7z-power-loss, 2026-11-22).

Usage: python3 power_path_r.py LOG.jsonl[.gz] [LOG ...]

What the fields are (walk_wired.py, pi/battery.py):
- servo_v = [id, volts]: Present Input Voltage of ONE servo per tick, round robin over the 14 body servos, read
  right after the goal write (50 Hz, 0.1 V steps, no filtering). Measured at the servo, so it includes the whole
  pack -> switch -> XT30s -> OpenRB -> servo-cable chain.
- battery_dv: BatteryGuard.dv, the median of all servos' Present Input Voltage read once a second, held between reads.
- cur_ma: Present Current of the 14 body servos (motor current, signed, mA) in the same tick.

Current I = sum |cur_ma| (A). Motor current is not supply current (PWM duty < 1, regen), so sum |cur| over-states
the supply current and R = dV/dI from it is a LOWER bound of the real path resistance. The A7Z's own ~1 A is not
in I and only moves V0.

Fit per log: V(servo_v) = V0_id - R * I with a per-servo intercept (each servo sits at a different point of the
daisy chain), torque-on rows only. Also printed: the drop from the standing level at each stand->walk start and
whether IMU faults (imu_valid false or imu_age > 0.1 s) come within 0.5 s of a servo_v dip under 7.0 V.
"""
import bisect
import gzip
import json
import sys
from collections import defaultdict


def rows(path):
    op = gzip.open if path.endswith(".gz") else open
    with op(path, "rt") as fh:
        for line in fh:
            line = line.strip()
            if not line.startswith("{"):
                continue
            try:
                r = json.loads(line)
            except ValueError:
                continue
            if r.get("cur_ma") is None or "t" not in r:
                continue
            yield r


def fit(samples):
    """OLS of V on I with per-id intercepts: demean V and I within each servo id."""
    by = defaultdict(list)
    for vid, v, i in samples:
        by[vid].append((v, i))
    sxy = sxx = 0.0
    n = 0
    for pts in by.values():
        if len(pts) < 5:
            continue
        mv = sum(p[0] for p in pts) / len(pts)
        mi = sum(p[1] for p in pts) / len(pts)
        for v, i in pts:
            sxy += (i - mi) * (v - mv)
            sxx += (i - mi) ** 2
            n += 1
    return (-sxy / sxx if sxx > 0 else float("nan")), n


def binned(samples):
    """Median servo_v (per-id offset removed) in current bins: shows whether the drop is linear in I."""
    base = defaultdict(list)
    for vid, v, i in samples:
        if i < 0.5:
            base[vid].append(v)
    off = {k: sorted(x)[len(x) // 2] for k, x in base.items() if x}
    top = max(off.values()) if off else 0
    bins = defaultdict(list)
    for vid, v, i in samples:
        if vid in off:
            bins[min(int(i), 6)].append(v - off[vid] + top)
    return {b: (round(sorted(x)[len(x) // 2], 2), len(x)) for b, x in sorted(bins.items())}


def local_r(rs):
    """R through the origin of dV on dI, where dV/dI are taken against the same servo's low-current readings within
    5 s, so the pack's slow discharge and per-servo offsets drop out."""
    pts = []
    for r in rs:
        sv = r.get("servo_v") or [None, None]
        if r.get("torque") and sv[1] is not None:
            pts.append((r["t"], sv[0], sv[1], sum(abs(c) for c in r["cur_ma"]) / 1000.0))
    ts = [p[0] for p in pts]
    sxy = sxx = 0.0
    n = 0
    for t, vid, v, i in pts:
        if i < 1.5:
            continue
        lo, hi = bisect.bisect_left(ts, t - 5), bisect.bisect_right(ts, t + 5)
        base = [(q[2], q[3]) for q in pts[lo:hi] if q[1] == vid and q[3] < 0.5]
        if len(base) < 3:
            continue
        bv = sorted(b[0] for b in base)[len(base) // 2]
        bi = sum(b[1] for b in base) / len(base)
        sxy += (i - bi) * (bv - v)
        sxx += (i - bi) ** 2
        n += 1
    return (sxy / sxx if sxx else float("nan")), n


def main():
    for path in sys.argv[1:]:
        rs = list(rows(path))
        if not rs:
            print(path, "no rows with cur_ma")
            continue
        samples, walk_starts, dips, imu_bad = [], [], [], []
        prev_mode = None
        stand_dv = []
        for r in rs:
            i_a = sum(abs(c) for c in r["cur_ma"]) / 1000.0
            sv = r.get("servo_v") or [None, None]
            if r.get("torque") and sv[1] is not None:
                samples.append((sv[0], sv[1], i_a))
                if sv[1] < 7.0:
                    dips.append(r["t"])
            if r.get("mode") == "stand" and r.get("battery_dv"):
                stand_dv.append(r["battery_dv"])
            if r.get("mode") == "walk" and prev_mode == "stand":
                walk_starts.append(r["t"])
            if r.get("imu_valid") is False or (r.get("imu_age") or 0) > 0.1:
                imu_bad.append(r["t"])
            prev_mode = r.get("mode")
        r_ohm, n = fit(samples)
        ipk = max(s[2] for s in samples) if samples else 0
        vmin = min(s[1] for s in samples) if samples else None
        print(f"\n{path.split('/')[-1]}: {len(rs)} rows, fit n={n}  R = {r_ohm:.3f} ohm (lower bound)  "
              f"peak sum|I| {ipk:.2f} A  min servo_v {vmin}")
        print("  servo_v by current bin [A: (V, n)]:", binned(samples))
        rl, nl = local_r(rs)
        print(f"  local R (drift-free: each >=1.5 A row against the same servo's <0.5 A median within 5 s): "
              f"{rl:.3f} ohm from {nl} rows")
        t_all = [r["t"] for r in rs]
        for ts in walk_starts[:12]:
            win = [r for r in rs if ts - 2 <= r["t"] <= ts + 2.5]
            pre = [r["battery_dv"] for r in win if r["t"] < ts and r.get("battery_dv")]
            post = [r["battery_dv"] for r in win if r["t"] >= ts and r.get("battery_dv")]
            svs = [(r["servo_v"][1], sum(abs(c) for c in r["cur_ma"]) / 1000) for r in win
                   if r["t"] >= ts and r.get("servo_v") and r["servo_v"][1] is not None]
            ip = max((s[1] for s in svs), default=0)
            vm = min(svs, default=(None, 0))
            print(f"  walk start +{ts - t_all[0]:7.1f}s: battery_dv {pre[-1] if pre else None} -> "
                  f"min {min(post) if post else None}; servo_v min {vm[0]} at {vm[1]:.2f} A; peak {ip:.2f} A")
        # IMU faults near dips
        dips.sort()
        near = 0
        for t in imu_bad:
            k = bisect.bisect_left(dips, t - 0.5)
            near += k < len(dips) and dips[k] <= t + 0.5
        print(f"  IMU-bad rows {len(imu_bad)}, of which within 0.5 s of a servo_v < 7.0 V row: {near}; "
              f"rows with servo_v < 7.0 V: {len(dips)}")


if __name__ == "__main__":
    main()
