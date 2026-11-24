"""Adds the main session's tick check of the spin_max turns to the S2 key (2026-11-24)."""
import json, pathlib
p = pathlib.Path(__file__).resolve().parents[2] / "TRAIN-CONTRACT.json"
c = json.loads(p.read_text())
s2 = next(s for s in c["lines"][0]["stages"] if s["id"] == "S2")
s2["robot_turn_input_test_b1_20261124"]["input_held_check"] = (
    "tick rows of seq6 and seq14 (slices/v_cyzqzh): while the right turn was commanded with spin_max 1.0 the logged "
    "turn input sat at -1.0 and the logged spin_max was 1.0, so the cap was in force; turn_start_table.py prints "
    "input_max 1.25 for these turns because it also scans the 0.6 s after the release, where the key is gone and the "
    "input decays from the default 1.25 clamp. The straight-walk count in the main session's chat and Discord text was "
    "3 of 25; the count from the run files is 3 of 26.")
p.write_text(json.dumps(c, indent=1, ensure_ascii=False) + "\n")
