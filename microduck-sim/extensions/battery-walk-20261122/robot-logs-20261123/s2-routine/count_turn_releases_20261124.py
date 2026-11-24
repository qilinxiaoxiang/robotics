"""Count turns over 30 deg in run_*.txt and which ones ended in a fall stop (analysis only)."""
import re
from pathlib import Path

D = Path(__file__).resolve().parent
step_re = re.compile(r"^>> (\S+)：(\{.*\})，")
res_re = re.compile(r"转了 ([+-]?\d+) 度.*倾倒停止：([^；]+)；")
pol_re = re.compile(r"策略 (\S+)，")
tally = {"right": [0, []], "left": [0, []]}
for f in sorted(D.glob("run_*.txt")):
    pol = None
    name = cmd = None
    for line in f.read_text().splitlines():
        m = pol_re.search(line)
        if m and pol is None:
            pol = m.group(1)
        m = step_re.match(line)
        if m:
            name, cmd = m.group(1), m.group(2)
            continue
        m = res_re.search(line)
        if m and name and '"vtheta": 0}' not in cmd and '"vx": 0,' in cmd:
            deg = int(m.group(1))
            fell = m.group(2).startswith("有")
            if abs(deg) > 30:
                side = "right" if deg < 0 else "left"
                tally[side][0] += 1
                if fell:
                    tally[side][1].append(f"{f.name}:{name} ({pol}, {deg} deg)")
            elif fell:
                print("fall on a turn under 30 deg:", f.name, name, deg)
            name = None
for side, (n, falls) in tally.items():
    print(f"{side}: turns over 30 deg {n}, followed by a fall {len(falls)}: {falls}")
