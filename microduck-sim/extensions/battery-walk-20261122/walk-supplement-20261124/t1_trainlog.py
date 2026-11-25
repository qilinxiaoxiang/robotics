"""Print chosen iteration blocks of an rsl_rl console log side by side (ANSI stripped).
usage: log_blocks.py TRAIN_LOG ITER [ITER ...]"""
import re
import sys

path = sys.argv[1]
want = [int(x) for x in sys.argv[2:]]
ansi = re.compile(r"\x1b\[[0-9;]*m")
head = re.compile(r"Learning iteration (\d+)/")
blocks = {}
cur = None
with open(path, errors="replace") as f:
    for raw in f:
        line = ansi.sub("", raw).rstrip()
        m = head.search(line)
        if m:
            cur = int(m.group(1))
            if cur in want:
                blocks[cur] = {}
            continue
        if cur in blocks and ":" in line:
            k, _, v = line.partition(":")
            k = k.strip()
            v = v.strip()
            if k and v and len(k) < 60:
                blocks[cur].setdefault(k, v)
keys = []
for it in want:
    for k in blocks.get(it, {}):
        if k not in keys:
            keys.append(k)
print("key | " + " | ".join(str(i) for i in want))
for k in keys:
    print(k + " | " + " | ".join(blocks.get(i, {}).get(k, "-") for i in want))
