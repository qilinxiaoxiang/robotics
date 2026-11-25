"""Heartbeat for y4_chain.sh: python y4_hb.py FILE INDEX TOTAL CELL CHAIN_START LAST_EXIT STATE NOTE [FAILED_CELL]"""
import json
import os
import sys
import time

path, idx, total, cell, start, last, state, note = sys.argv[1:9]
failed = []
if os.path.exists(path):
    try:
        failed = json.load(open(path)).get("failed_cells", [])
    except ValueError:
        pass
if len(sys.argv) > 9 and sys.argv[9]:
    failed.append(sys.argv[9])
tmp = path + ".tmp"
with open(tmp, "w") as f:
    json.dump(dict(cell_index=int(idx), cells_total=int(total), cell=cell, chain_start=start,
                   last_update=time.strftime("%Y-%m-%dT%H:%M:%S%z"), last_exit=last, state=state, note=note,
                   failed_cells=failed, pid=os.getppid()), f, indent=1)
os.replace(tmp, path)
