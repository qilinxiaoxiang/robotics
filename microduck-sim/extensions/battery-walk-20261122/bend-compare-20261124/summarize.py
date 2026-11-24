"""Side-by-side medians and ranges of bend_metrics.json: official groundpick61 (gp11xx, 650 mAh body) against
today's retrained bend (ours1124*). Flags a measure when the two ranges do not overlap.

    python3 summarize.py bend_metrics.json > summary.txt
"""
import json
import statistics
import sys

KEYS = ["descent_s", "trunk_stand_mm", "trunk_min_mm", "peak_pitch_down_deg", "peak_prate_down", "hold_pitch_deg",
        "hold_knee", "hold_hip_pitch", "hold_ankle", "hold_neck", "hold_head_pitch", "fore_min_desc_mm",
        "fore_min_rise_mm", "fore_hold_mm", "beak_min_desc_mm", "beak_min_rise_mm", "beak_hold_mm", "fore_min_gp",
        "second_dip_prate", "neck_at_gp09", "max_action_desc", "max_action"]


def main():
    d = json.load(open(sys.argv[1]))
    off = [b for b in d["bends"] if b["label"].startswith("gp11") and b["rise_cmd_s"] is not None]
    ours = [b for b in d["bends"] if b["label"].startswith("ours")]
    print(f"model {d['variant']}; official n={len(off)}, ours n={len(ours)}")
    for k in KEYS:
        a = [b[k] for b in off if b[k] is not None]
        o = [b[k] for b in ours if b[k] is not None]
        sep = "DIFFERS" if a and o and (max(a) < min(o) or max(o) < min(a)) else ""
        print(f"{k:20s} official {statistics.median(a):+8.3f} [{min(a):+.3f}..{max(a):+.3f}]   ours "
              f"{statistics.median(o):+8.3f} [{min(o):+.3f}..{max(o):+.3f}]  {sep}")
    print("second dip > 1 rad/s: official", sum(b["second_dip"] for b in off), "of", len(off), "; ours",
          sum(b["second_dip"] for b in ours), "of", len(ours))
    print("lowest forehead in rise: official", sum(b["fore_min_in"] == "rise" for b in off), "of", len(off),
          "; ours", sum(b["fore_min_in"] == "rise" for b in ours), "of", len(ours))


main()
