#!/usr/bin/env python3
"""Stage Q0r robot attempts without a chat message per attempt (2026-11-28). Runs on the A7Z beside walk_wired.py.

Per attempt: if the jaw holds a ball, wait until Shawn has taken it (jaw_holding goes false in the brain log), wait
PLACE_S for him to put it back at the trained spot, then run seepick.py --pick-here once and print its result line.
Reads only the last line of the brain log (never the whole file).

  ~/.venvs/duck-policy/bin/python q0r_robot_loop.py TAG FIRST LAST     e.g. lean 2 5 -> traces seepick_q0r_lean_a2..a5
"""
import glob
import json
import os
import subprocess
import sys
import time

MAC = os.path.expanduser("~/rt/microduck-sim/guide/firmware/mac")
PY = os.path.expanduser("~/.venvs/duck-policy/bin/python")
PLACE_S, TAKE_MAX_S = 10.0, 180.0


def last_row():
    logs = sorted(glob.glob(os.path.expanduser("~/duck-logs/duck_wired_log_*.jsonl")), key=os.path.getmtime)
    out = subprocess.run(["tail", "-n", "1", logs[-1]], capture_output=True, text=True).stdout.strip()
    try:
        return json.loads(out)
    except ValueError:
        return {}


def main():
    tag, first, last = sys.argv[1], int(sys.argv[2]), int(sys.argv[3])
    for n in range(first, last + 1):
        t0 = time.time()
        while last_row().get("jaw_holding") and time.time() - t0 < TAKE_MAX_S:
            time.sleep(0.3)
        if last_row().get("jaw_holding"):
            print(f"attempt {n}: the ball was not taken from the beak in {TAKE_MAX_S:.0f} s; stopping", flush=True)
            return
        r = last_row()
        if r.get("mode") != "walk" or (r.get("cmd") or {}).get("mode") != "walk":
            print(f"attempt {n}: the brain is not in walk mode ({r.get('mode')}, cmd {r.get('cmd')}); stopping", flush=True)
            return
        print(f"attempt {n}: beak empty at {time.strftime('%H:%M:%S')}, picking in {PLACE_S:.0f} s", flush=True)
        time.sleep(PLACE_S)
        subprocess.Popen(["nice", "-n", "10", PY, "cam_record.py", f"q0r_{tag}_a{n}", "--max-s", "45"], cwd=MAC,
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, stdin=subprocess.DEVNULL)
        p = subprocess.run([PY, "seepick.py", "--color", "orange", "--pick-here", "0.087", "0", "--no-back", "--tries", "1",
                            "--max-s", "60", "--trace", os.path.expanduser(f"~/duck-logs/seepick_q0r_{tag}_a{n}.jsonl")]
                           + sys.argv[4:],   # extra seepick options, e.g. --track-gate 0
                           cwd=MAC, capture_output=True, text=True)
        res = [x for x in p.stdout.splitlines() if x.startswith("{")]
        time.sleep(5.0)   # 5 s after the hand-back: still standing and still holding?
        r = last_row()
        gb = r.get("gb") or [0, 0, 0]
        print(f"attempt {n}: {res[-1] if res else p.stdout[-200:]} | 5 s later: jaw_holding {r.get('jaw_holding')}, "
              f"jaw {r.get('jaw_deg')} deg, mode {r.get('mode')}, gb {gb}", flush=True)
        if r.get("mode") != "walk" or gb[2] > -0.8:
            print(f"attempt {n}: the robot is not standing in walk mode after the pick; stopping for Shawn's word", flush=True)
            return
    print("all attempts done", flush=True)


if __name__ == "__main__":
    main()
