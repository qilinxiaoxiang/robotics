"""Read-only. Waits until the brain's IMU reads upright (tilt under 8 deg) on 3 reads 3 s apart; exit 0 then,
exit 3 after TIMEOUT s (default 240). Sends nothing to the robot."""
import json, math, subprocess, sys, time
limit = float(sys.argv[1]) if len(sys.argv) > 1 else 240.0
t0, ok = time.time(), 0
while time.time() - t0 < limit:
    try:
        out = subprocess.run(["ssh", "a7z", "tail -c 6000 ~/duck-logs/$(ls -t ~/duck-logs | grep jsonl | head -1)"],
                             capture_output=True, text=True, timeout=15).stdout
        r = next(json.loads(l) for l in out.splitlines()[::-1][1:] if l.startswith("{") and '"gb"' in l)
        tilt = math.degrees(math.acos(max(-1, min(1, -r["gb"][2]))))
        ok = ok + 1 if tilt < 8 and time.time() - r["t"] < 5 else 0
    except Exception:
        ok = 0
    if ok >= 3:
        print(f"upright after {time.time() - t0:.0f} s"); sys.exit(0)
    time.sleep(3)
print("still down"); sys.exit(3)
