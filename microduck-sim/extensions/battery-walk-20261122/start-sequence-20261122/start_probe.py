"""Run cmu/simcheck/noisy_check.py unchanged and also report, on stderr, what the Brain sees at the walk command:
gravity in the body frame (policy's view, brain trim applied), leg joints, kp, and the same at the first policy tick.
Usage: python start_probe.py NOISY_CHECK.py <noisy_check arguments>"""
import json
import os
import runpy
import sys

NC = os.path.abspath(sys.argv[1])
rest = sys.argv[2:]
sys.argv = [NC] + rest
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(NC)), "mac"))
import walk_brain  # noqa: E402


def arg(name, default):
    return float(rest[rest.index(name) + 1]) if name in rest else default


walk_at, stand_s = arg("--walk-at", 4.0), arg("--stand-s", 1.0)
orig = walk_brain.Brain.tick
seen = {}


def tick(self, want, t, *a):
    goal, kp, info = orig(self, want, t, *a)
    for k, when in (("first_policy", stand_s), ("walk_cmd", walk_at)):
        if k not in seen and t >= when - 1e-9 and info.get("action") is not None:
            seen[k] = dict(t=round(float(t), 2), gb=info.get("gb"), q=info.get("q"), kp=kp if isinstance(kp, int) else None,
                           vx=want.get("vx"))
    return goal, kp, info


walk_brain.Brain.tick = tick
try:
    runpy.run_path(NC, run_name="__main__")
finally:
    sys.stderr.write("START_PROBE " + json.dumps(seen) + "\n")
