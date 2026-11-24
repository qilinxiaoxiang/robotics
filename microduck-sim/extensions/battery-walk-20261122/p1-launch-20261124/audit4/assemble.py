#!/usr/bin/env python3
"""Build ../incentive_audit4.txt from header.txt, tables.txt, fall_cost_estimate.txt and footer.txt (this folder)."""
from pathlib import Path

d = Path(__file__).resolve().parent
tables = [x for x in (d / "tables.txt").read_text().splitlines() if not x.startswith("VERDICT ")]
foot = (d / "footer.txt").read_text().replace("FALL_COST_TABLE", (d / "fall_cost_estimate.txt").read_text().rstrip())
(d.parent / "incentive_audit4.txt").write_text((d / "header.txt").read_text() + "\n".join(tables) + "\n" + foot)
print("written", d.parent / "incentive_audit4.txt")
