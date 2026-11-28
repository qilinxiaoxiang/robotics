#!/usr/bin/env python3
"""Repeated seeing picks without a chat message per attempt (from q0r_robot_loop.py, 2026-11-28). Runs on the A7Z
beside walk_wired.py; the step back stays on (no --no-back).

Per attempt: if the jaw holds a ball, wait until Shawn has taken it (jaw_holding goes false in the brain log), wait
PLACE_S for him to put it down again, then run seepick.py --pick-here X Y once and print its result line.
Reads only the last line of the brain log (never the whole file).

  ~/.venvs/duck-policy/bin/python pick_loop.py TAG FIRST LAST X Y [seepick options]   e.g. back 1 3 0.07 0
  X = search (Y ignored): the whole run, search, walk to the ball, adjust, pick (3 tries)   e.g. e2e 1 2 search 0
  -> traces ~/duck-logs/seepick_TAG_aN.jsonl, frames ~/duck-video/TAG_aN/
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
    tag, first, last, px, py = sys.argv[1], int(sys.argv[2]), int(sys.argv[3]), sys.argv[4], sys.argv[5]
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
        subprocess.Popen(["nice", "-n", "10", PY, "cam_record.py", f"{tag}_a{n}", "--max-s", "175" if px == "search" else "75"], cwd=MAC,
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, stdin=subprocess.DEVNULL)
        where = ["--tries", "3", "--max-s", "170"] if px == "search" else ["--pick-here", px, py, "--tries", "1", "--max-s", "70"]
        p = subprocess.run([PY, "seepick.py", "--color", "orange"] + where + [ "--trace", os.path.expanduser(f"~/duck-logs/seepick_{tag}_a{n}.jsonl")]
                           + sys.argv[6:],   # extra seepick options
                           cwd=MAC, capture_output=True, text=True)
        res = [x for x in p.stdout.splitlines() if x.startswith("{")]
        for x in p.stdout.splitlines():
            if "->" in x or x.startswith("  object") or "measured" in x:
                print("   " + x, flush=True)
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
