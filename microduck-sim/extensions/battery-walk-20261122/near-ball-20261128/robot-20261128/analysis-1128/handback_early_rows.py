"""The replay fixture for test_handback_early.py: the brain rows of the 19 seeing picks of 2026-11-28 (full brain log, from
the pick command to the clock hand-back), only the fields seepick.EarlyHandback reads, with each pick's labels from
handback_early.py (hold, rise end, start of the second bow).

Run after handback_early.py: <venv python> handback_early_rows.py [--cache eps.pkl]. Output: handback_early_rows.json.
"""
import argparse
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import handback as hb  # noqa: E402
import handback_early as he  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cache", default=None)
    a = ap.parse_args()
    kin = hb.DuckKin()
    eps = he.load_episodes(a.cache)
    trials = {x["stamp"]: x for x in hb.trials()}
    out = []
    for e in eps:
        stamp = next((k for k, x in trials.items() if x["t0"] <= e["t0"] <= x["t1"]), None) or f"untracked-{e['t0']:.1f}"
        ser = he.series(e, kin)
        s = ser["s"]
        rows = e["rows"][ser["k0"]:ser["khb"] + 1]
        out.append(dict(
            stamp=stamp, t0=ser["t0"], hold=sum(x["hold"] for x in s[-10:]) >= 5, held_once=any(x["hold"] for x in s),
            rise_s=round(s[ser["rise"]]["dt"], 3) if ser["rise"] is not None else None,
            rebow_s=round(s[ser["rebow"]]["dt"], 3) if ser["rebow"] is not None else None,
            clock_s=round(s[-1]["dt"], 3),
            rows=[dict(t=r["t"], mode=r.get("mode"), gb=r["gb"], gyro=r.get("gyro_body"), jaw_deg=r.get("jaw_deg"),
                       sp_phase=r.get("sp_phase"), jaw_holding=bool(r.get("jaw_holding"))) for r in rows]))
    with open(os.path.join(HERE, "handback_early_rows.json"), "w") as f:
        json.dump(dict(source=hb.FULL_LOG, rebow_rule=f"pitch > {he.REBOW_CROSS_DEG} deg at > {he.REBOW_RATE} deg/s, "
                       f"dated back to the last row at <= {he.REBOW_START_RATE} deg/s", picks=out), f)
    print(len(out), "picks", sum(len(p["rows"]) for p in out), "rows")


if __name__ == "__main__":
    main()
