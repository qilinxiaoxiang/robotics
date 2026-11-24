"""Poll the bw-s3-ceil-ab status.json on the Mac mini every 60 s; print one line per change, exit on done/failed."""
import json
import subprocess
import time

PATH = "~/code/microduck-train-aws/bw-s3-ceil-ab/out/runs/bw-s3-ceil-ab/status.json"
last = None
for _ in range(60):
    p = subprocess.run(["ssh", "mac-mini", "cat " + PATH], capture_output=True, text=True, timeout=60)
    try:
        s = json.loads(p.stdout)
    except Exception:
        s = {"stage": "no-status-yet"}
    line = json.dumps({k: s.get(k) for k in ("stage", "counts", "updated")})
    if line != last:
        print(line, flush=True)
        last = line
    if s.get("stage") in ("done", "failed"):
        break
    time.sleep(60)
