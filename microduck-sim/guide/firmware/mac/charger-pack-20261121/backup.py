"""Walk the duck backward (lead slack again): python3 backup.py [vx=-0.1] [seconds=2.5]. Prints tilt, yaw and mode."""
import json, math, subprocess, sys, time
def sh(c): return subprocess.run(c, shell=True, capture_output=True, text=True, timeout=60).stdout
def send(cmd):
    j = json.dumps(cmd).replace('"', '\\"')
    sh(f"ssh a7z 'echo \"{j}\" > /tmp/duck_cmd.json.tmp && mv /tmp/duck_cmd.json.tmp /tmp/duck_cmd.json'")
vx = float(sys.argv[1]) if len(sys.argv) > 1 else -0.1
dur = float(sys.argv[2]) if len(sys.argv) > 2 else 2.5
send({"mode": "walk", "vx": 0, "vy": 0, "vtheta": 0}); time.sleep(1.0)
send({"mode": "walk", "vx": vx, "vy": 0, "vtheta": 0, "for_s": dur}); time.sleep(dur + 2.0)
f = sh("ssh a7z 'ls -t /home/radxa/duck-logs/duck_wired_log_*.jsonl | head -1'").strip()
rows = [json.loads(l) for l in sh(f"ssh a7z 'tail -n {int((dur + 4) * 50)} {f}'").splitlines() if l.startswith("{") and l.rstrip().endswith("}")]
seg = [r for r in rows if (r.get("cmd") or {}).get("vx") == vx and r.get("mode") == "walk"]
yaw = sum(-math.degrees(sum(g * b for g, b in zip(y["gyro_body"], y["gb"]))) * (y["t"] - x["t"]) for x, y in zip(seg, seg[1:]) if y["t"] - x["t"] < 0.1)
tilt = max(math.degrees(math.acos(max(-1.0, min(1.0, -r["gb"][2])))) for r in rows)
gx = sum(r["gb"][0] for r in seg) / max(len(seg), 1)
print(f"back vx {vx} {dur}s: {len(seg)} ticks, yaw {yaw:+.0f} deg, mean lean gx {gx:+.3f}, max tilt {tilt:.0f} deg, mean turn input {sum(r.get('turn') or 0 for r in seg) / max(len(seg), 1):+.2f}, mode now {rows[-1].get('mode')}")
