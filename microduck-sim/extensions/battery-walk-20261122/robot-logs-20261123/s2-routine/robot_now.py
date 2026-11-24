"""Read-only: the brain's last tick (mode, tilt, battery) and the command file. Sends nothing."""
import json, math, subprocess
out = subprocess.run(["ssh", "a7z", "tail -c 6000 ~/duck-logs/$(ls -t ~/duck-logs | grep jsonl | head -1); echo; cat /tmp/duck_cmd.json"],
                     capture_output=True, text=True, timeout=20).stdout
lines = [l for l in out.splitlines() if l.startswith("{")]
r = None
for l in lines[:-1][::-1]:
    try:
        r = json.loads(l)
        if "gb" in r: break
    except Exception: pass
g = r["gb"]
print(f"mode {r.get('mode')} policy {r.get('policy')} tilt {math.degrees(math.acos(max(-1, min(1, -g[2])))):.1f} deg "
      f"battery_dv {r.get('battery_dv')} torque {r.get('torque')} age {__import__('time').time() - r['t']:.1f} s; cmd file: {lines[-1][:120]}")
