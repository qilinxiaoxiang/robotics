"""Gyro tick-to-tick spread vs leg joint speed in robot walking at vx 0.25 (vy 0, vtheta 0).
Usage: gyro_spread.py LOG...  (duck_wired_log jsonl; prefilters lines by substring, streams, low memory)
Per stretch (consecutive walk ticks, gap < 0.08 s, first 1 s dropped, >= 2 s kept):
  dg_sd   = sqrt(mean over x,y,z of var(diff(gyro)))   rad/s, also per axis
  leg_rms = rms over ticks of rms over the 10 leg joints of dq (rad/s)
  ratio   = dg_sd / leg_rms  (the sim wrapper adds gyro noise sd = K x leg_rms per axis; a white noise of sd s
            gives diff sd s*sqrt(2), so K_equiv = ratio / sqrt(2) if the spread were all white noise)
Prints one line per stretch and a per-file median."""
import json, os, sys
import numpy as np

KEY = '"mode": "walk"'


def stretches(path):
    cur, last_t = [], None
    with open(path, "rb") as f:
        for raw in f:
            if b'"vx": 0.25' not in raw or b'"mode": "walk"' not in raw:
                if cur:
                    yield cur
                    cur = []
                last_t = None
                continue
            r = json.loads(raw)
            c = r.get("cmd") or {}
            ok = (r.get("mode") == "walk" and c.get("vx") == 0.25 and not c.get("vy") and not c.get("vtheta")
                  and r.get("imu_valid") and r.get("gyro") and r.get("dq"))
            if not ok or (last_t is not None and r["t"] - last_t > 0.08):
                if cur:
                    yield cur
                cur = []
            if ok:
                cur.append((r["t"], r["gyro"], r.get("gyro_body"), r["dq"][:10]))
                last_t = r["t"]
            else:
                last_t = None
    if cur:
        yield cur


def main():
    for p in sys.argv[1:]:
        res = []
        for S in stretches(p):
            t0 = S[0][0]
            S = [s for s in S if s[0] - t0 >= 1.0]
            if len(S) < 100:
                continue
            g = np.array([s[1] for s in S], float)
            gb = np.array([s[2] for s in S if s[2]], float)
            dq = np.array([s[3] for s in S], float)
            d = np.diff(g, axis=0)
            ax = d.std(0)
            dg = float(np.sqrt(np.mean(ax ** 2)))
            dgb = float(np.sqrt(np.mean(np.diff(gb, axis=0).std(0) ** 2))) if len(gb) == len(S) else None
            leg = float(np.sqrt(np.mean(dq ** 2)))
            same = float(np.mean(np.all(d == 0, axis=1)))
            res.append((dg, leg, dg / leg if leg else None))
            print(f"{os.path.basename(p)} t={S[0][0] - t0 + 1:.0f}..{S[-1][0] - t0:.0f}s dur={S[-1][0] - S[0][0]:.1f} "
                  f"dg_sd={dg:.3f} (x/y/z {ax[0]:.2f}/{ax[1]:.2f}/{ax[2]:.2f}) dgb_sd={dgb if dgb is None else round(dgb, 3)} "
                  f"leg_rms={leg:.3f} ratio={dg / leg:.3f} zero_diff={same:.2f} g_sd={float(np.sqrt(np.mean(g.std(0) ** 2))):.3f}")
        if res:
            a = np.array(res, float)
            print(f"MEDIAN {os.path.basename(p)} n={len(a)} dg_sd={np.median(a[:, 0]):.3f} leg_rms={np.median(a[:, 1]):.3f} "
                  f"ratio={np.median(a[:, 2]):.3f}")
        else:
            print(f"MEDIAN {os.path.basename(p)} n=0 (no vx 0.25 walking stretch >= 3 s)")
        sys.stdout.flush()


main()
