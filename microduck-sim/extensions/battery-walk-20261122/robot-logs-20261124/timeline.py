"""Command and mode timeline of a walk_wired brain log (run on the Mac, never on the A7Z).

    python3 timeline.py LOG.jsonl [--keys]

Prints one line whenever the command, the brain mode, the torque flag or a stop/guard field changes, with the
body pitch and roll (from gb, the gravity direction in the body frame) at that moment.
"""
import json
import math
import sys


def tilt(gb):
    # gb = gravity direction in body frame; upright = [0, 0, -1]
    x, y, z = gb
    pitch = math.degrees(math.atan2(-x, -z))  # + = nose down (forward)
    roll = math.degrees(math.atan2(y, -z))
    tot = math.degrees(math.acos(max(-1.0, min(1.0, -z / (math.sqrt(x * x + y * y + z * z) or 1)))))
    return pitch, roll, tot


def main():
    path = sys.argv[1]
    keys = set()
    last = None
    t0 = None
    n = 0
    with open(path) as f:
        for line in f:
            try:
                r = json.loads(line)
            except ValueError:
                continue
            n += 1
            keys.update(r.keys())
            if t0 is None:
                t0 = r["t"]
            cmd = r.get("cmd") or {}
            cmd_key = {k: v for k, v in cmd.items() if k not in ("quack", "head", "t", "for_s", "jaw")}
            sig = (json.dumps(cmd_key, sort_keys=True), r.get("mode"), r.get("torque"), r.get("stopped"),
                   r.get("stop_reason"), r.get("guard"), r.get("sit_state"))
            if sig != last:
                p, ro, tot = tilt(r["gb"]) if r.get("gb") else (0, 0, 0)
                extra = {k: r.get(k) for k in ("stopped", "stop_reason", "guard", "sit_state", "policy", "note") if r.get(k) is not None}
                print(f"{r['t'] - t0:8.2f} s  mode={r.get('mode'):<12} torque={r.get('torque')!s:<5} "
                      f"pitch={p:+6.1f} roll={ro:+6.1f} tilt={tot:5.1f}  cmd={json.dumps(cmd_key, sort_keys=True)} {extra or ''}")
                last = sig
    print(f"rows {n}, span {r['t'] - t0:.1f} s, t0 {t0}")
    if "--keys" in sys.argv:
        print(sorted(keys))


main()
