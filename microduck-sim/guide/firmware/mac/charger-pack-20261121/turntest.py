"""Drive the duck: turn right / left in place for_s seconds, report yaw turned (gyro z integrated) and tilt."""
import json, subprocess, sys, time
def sh(c): return subprocess.run(c, shell=True, capture_output=True, text=True, timeout=60).stdout
def send(cmd):
    j = json.dumps(cmd).replace('"', '\\"')
    sh(f"ssh a7z 'echo \"{j}\" > /tmp/duck_cmd.json.tmp && mv /tmp/duck_cmd.json.tmp /tmp/duck_cmd.json'")
def log():
    f = sh("ssh a7z 'ls -t /home/radxa/duck-logs/duck_wired_log_*.jsonl | head -1'").strip()
    return [json.loads(l) for l in sh(f"ssh a7z 'tail -n 700 {f}'").splitlines() if l.startswith('{')]
def trial(vt, dur=3.0):
    send({"mode": "walk", "vx": 0, "vy": 0, "vtheta": 0}); time.sleep(1.5)
    t0 = time.time(); send({"mode": "walk", "vx": 0, "vy": 0, "vtheta": vt, "for_s": dur}); time.sleep(dur + 1.5)
    rows = log(); s = [r for r in rows if (r.get("cmd") or {}).get("vtheta") == vt and r.get("mode") == "walk"]
    yaw = 0.0
    for a, b in zip(s, s[1:]):
        if b["t"] - a["t"] < 0.1: yaw += (b.get("gyro_body") or [0, 0, 0])[2] * (b["t"] - a["t"])
    tilt = max(abs(r["gb"][0]) for r in s) if s else None
    stops = [r.get("mode") for r in rows[-60:]]
    print(f"vtheta {vt:+.2f}: {len(s)} ticks, turned {yaw*57.3:+.1f} deg in {dur}s, max |gx| {tilt}, now {stops[-1]}", flush=True)
for vt in [float(x) for x in sys.argv[1:]]:
    trial(vt)
send({"mode": "walk", "vx": 0, "vy": 0, "vtheta": 0})
