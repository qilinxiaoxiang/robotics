"""Keep the brain-log rows with T_FROM <= t <= T_TO. Usage: python slice_by_time.py LOG T_FROM T_TO OUT"""
import re
import sys

log, t0, t1, out = sys.argv[1], float(sys.argv[2]), float(sys.argv[3]), sys.argv[4]
pat = re.compile(r'"t": ([0-9.]+)')
n = 0
with open(log, errors="ignore") as f, open(out, "w") as g:
    for line in f:
        m = pat.search(line)
        if m and t0 <= float(m.group(1)) <= t1 and line.endswith("\n"):
            g.write(line)
            n += 1
print(f"{n} rows kept in {out}")
