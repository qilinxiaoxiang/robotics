"""Per press of a brain log: does an action-shaking burst (ducklog.py bursts) start during it or within 1 s after its
release? Grouped by whether the press is inside what rcn030_w918's correction was trained on (recipe.md: forward
pulses of 0.2 to 1.0 s at 0.25 m/s, turn rates to 0.3 rad/s, no backward).

Run: ~/.venvs/microduck-dyn/bin/python burst_by_press.py LOG
"""
import sys

sys.path.insert(0, "/Users/xiangzheng/code/robotics/microduck-sim/guide/firmware/mac/ducklog")
import ducklog as D  # noqa: E402

SHORT_S = 1.35  # a press up to this long counts as a trained-length forward pulse (1.0 s plus app latency)


def main(path):
    d = D.load(path)
    B = D.burst_list(d)["bursts"]
    P = D.press_records(d)
    rows = []
    for p in P:
        a, b = p["log_s"], p["log_s"] + p["dur_s"]
        if p["press"].get("swings_per_s_foot") in (0, 0.0):
            grp = "frozen (no step)"
        elif p["cmd"][0] < 0:
            grp = "backward (never trained)"
        elif abs(p["cmd"][2]) > 0.3 + 1e-6:
            grp = "turn over 0.3 (trained to 0.3)"
        elif p["cmd"][0] > 0:
            grp = "forward, trained length" if p["dur_s"] <= SHORT_S else "forward, longer than 1.35 s"
        else:
            grp = "turn in place up to 0.3"
        running = [x for x in B if x["log_s"] < a - 0.05 and x["log_s"] + x["dur_s"] > a]
        started = [x for x in B if a - 0.05 <= x["log_s"] <= b + 1.0]
        rows.append((grp, p, running, started))
    print(f"{path.split('/')[-1]}: {len(P)} presses, {len(B)} bursts; a burst counts for a press when it starts during it or within 1.0 s after its release")
    for grp, p, running, started in rows:
        s = "; ".join(f"burst at +{x['log_s'] - p['log_s']:.2f} s ({x['ended']})" for x in started) or "no burst"
        if running:
            s = "burst already running at the press start; " + s
        print(f"  {p['log_s']:7.2f} s {p['kind']:5s} {p['dur_s']:5.2f} s  {grp:30s} {s}")
    print("Totals (presses that begin with a burst already running are left out):")
    for grp in sorted({r[0] for r in rows}):
        clean = [r for r in rows if r[0] == grp and not r[2]]
        hit = [r for r in clean if r[3]]
        fall = [r for r in clean if any(x["ended"] == "fall" for x in r[3])]
        print(f"  {grp:30s} {len(hit)} of {len(clean)} presses with a burst, {len(fall)} ending in a fall")


if __name__ == "__main__":
    main(sys.argv[1])
