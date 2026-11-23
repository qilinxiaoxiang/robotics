"""Mode timeline of brain tick logs: runs of constant (mode, torque, kp, command kind), with duration, pitch, leg
speed and ankle PD error. Read-only. Usage: python3 timeline.py LOG..."""
import json, math, sys, datetime
import numpy as np


def kind(cmd):
    if not isinstance(cmd, dict):
        return str(cmd)
    m = cmd.get("mode")
    if m == "walk":
        z = all(abs(float(cmd.get(k, 0) or 0)) < 1e-6 for k in ("vx", "vy", "vtheta"))
        return "walk0" if z else "walkcmd"
    return str(m)


def rows(p):
    for l in open(p):
        if l.startswith("{"):
            try:
                yield json.loads(l)
            except ValueError:
                pass


def main():
    for p in sys.argv[1:]:
        print("==", p.split("/")[-1])
        runs, cur = [], None
        for r in rows(p):
            key = (r.get("mode"), r.get("torque"), json.dumps(r.get("kp")) if not isinstance(r.get("kp"), dict) else "dict", kind(r.get("cmd")))
            if cur is None or cur[0] != key:
                cur = [key, []]
                runs.append(cur)
            cur[1].append(r)
        for key, R in runs:
            t0, t1 = R[0]["t"], R[-1]["t"]
            if t1 - t0 < 1.5:
                continue
            gb = np.array([r["gb"] for r in R if r.get("gb")], float)
            P = np.degrees(np.arctan2(gb[:, 0], -gb[:, 2])) if len(gb) else np.array([np.nan])
            dq = np.array([r["dq"][:10] for r in R if r.get("dq")], float)
            sp = np.sqrt((dq ** 2).mean()) if len(dq) else np.nan
            e = [[(r["goal_tick"].get("1", np.nan) - r["pos_tick"][0]), (r["goal_tick"].get("6", np.nan) - r["pos_tick"][5])]
                 for r in R if r.get("goal_tick") and r.get("pos_tick")]
            e = np.array(e, float).mean(0) if e else [np.nan, np.nan]
            hold = np.mean([r.get("hold_on") or 0 for r in R])
            print(f"{datetime.datetime.fromtimestamp(t0).strftime('%H:%M:%S')} {t1 - t0:7.1f}s {str(key):55s} n={len(R):5d} "
                  f"pitch {np.nanmean(P):+.2f} sd {np.nanstd(P):.2f} legspd {sp:.3f} ankerr {e[0]:+.0f}/{e[1]:+.0f} hold {hold:.2f}")


if __name__ == "__main__":
    main()
