"""KT chain gates (reads one cell JSON, prints a one-line reason, exit 0 = pass, 1 = stop the chain).
  smoke <json>   classes filled (they sum to the episode count) and stand-phase falls at most 1
  ky <json>      the trim-0 bend control under the KY cycle repeats KY: backward skill falls at least 19 of 32
  entry <json>   the stander holds the stand phase: stand-phase falls at most 1 of 32
  heartbeat <path> <index> <total> <cell> <chain_start> <last_exit> <state> [note]   write the heartbeat JSON
"""
import json
import sys
import time
from pathlib import Path


def main(argv):
    mode = argv[1]
    if mode == "heartbeat":
        p, idx, tot, cell, start, ex, state = argv[2:9]
        note = argv[9] if len(argv) > 9 else ""
        hb = Path(p)
        old = json.loads(hb.read_text()) if hb.exists() else {}
        failed = old.get("failed_cells", [])
        if ex not in ("", "0", "-") and cell and cell not in failed:
            failed.append(f"{cell} exit {ex}")
        hb.write_text(json.dumps(dict(cell_index=int(idx), cells_total=int(tot), cell=cell, chain_start=start,
                                      last_update=time.strftime("%Y-%m-%dT%H:%M:%S%z"), last_exit=ex, state=state,
                                      note=note, failed_cells=failed), indent=1))
        return 0
    c = json.loads(Path(argv[2]).read_text())
    s = c["summary"]
    if mode == "smoke":
        k = c.get("kt") or {}
        tot = sum(k.get(x, 0) for x in ("fell_before_skill", "fell_back", "fell_forward", "fell_side", "brain_stop",
                                         "head_contact", "refused", "no_return", "completed"))
        ok = tot == c["episodes"] and s["fell_in_stand"] <= 1
        print(f"smoke: classes {k} sum {tot}/{c['episodes']}, stand-phase falls {s['fell_in_stand']} -> "
              f"{'PASS' if ok else 'STOP'}")
    elif mode == "ky":
        ok = s["backward_in_skill"] >= 19
        print(f"ky control: backward skill falls {s['backward_in_skill']}/{c['episodes']} (need >= 19), median "
              f"{s['fall_t_s_median']} s -> {'PASS' if ok else 'STOP: the tool changed behaviour'}")
    elif mode == "entry":
        ok = s["fell_in_stand"] <= 1
        print(f"entry: stand-phase falls {s['fell_in_stand']}/{c['episodes']} (need <= 1) -> {'PASS' if ok else 'STOP'}")
    else:
        raise SystemExit(f"unknown mode {mode}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv))
