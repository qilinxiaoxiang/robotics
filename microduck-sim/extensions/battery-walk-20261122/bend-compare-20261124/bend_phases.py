"""List each groundpick run in a brain log: commands seen and gp_phase every 0.5 s (read-only).

    python3 bend_phases.py LOG.jsonl
"""
import json
import sys


def main():
    t0, run, last_mode = None, None, None
    with open(sys.argv[1]) as f:
        for line in f:
            try:
                r = json.loads(line)
            except ValueError:
                continue
            if t0 is None:
                t0 = r["t"]
            t = r["t"] - t0
            mode = r.get("mode")
            if mode == "groundpick" and last_mode != "groundpick":
                run = {"start": t, "cmds": [], "ph": [], "next": t, "prev": last_mode}
            if mode == "groundpick":
                c = json.dumps(r.get("cmd"), sort_keys=True)
                if not run["cmds"] or run["cmds"][-1][1] != c:
                    run["cmds"].append((round(t - run["start"], 2), c))
                if t >= run["next"]:
                    run["ph"].append((round(t - run["start"], 1), r.get("gp_phase")))
                    run["next"] = t + 0.5
            if mode != "groundpick" and last_mode == "groundpick":
                print(f"run {run['start']:.2f}-{t:.2f} s ({t - run['start']:.1f} s) from {run['prev']} to {mode}")
                print("  cmds:", run["cmds"][:8])
                print("  gp_phase:", " ".join(f"{a}:{b}" for a, b in run["ph"][:60]))
            last_mode = mode


main()
