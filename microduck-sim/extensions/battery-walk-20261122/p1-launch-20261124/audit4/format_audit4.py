#!/usr/bin/env python3
"""Format p1-launch-20261124/audit4/incentive_w4.json (pack_frozen_screen.py --incentive rows, gate modes off, on4,
on) into the audit3-style tables plus the first-episode value table and the pre-set decision rule.

  python3 format_audit4.py incentive_w4.json > tables.txt
"""
import json
import sys

WALKER = "off1_5250"
LABEL = {"off1_5250": "walker (off-1 5250)", "off1_6000": "stander (off-1 6000)",
         "off1_5250 fed vx 0.04": "creep (fed vx 0.04)", "off1_5250 fed vx 0.6": "lunge (fed vx 0.6)",
         "off1_5250 fed vx 1": "lunge (fed vx 1.0)", "b2": "b2 (no-pack walker)"}
SHORTCUTS = ["off1_6000", "off1_5250 fed vx 0.04", "off1_5250 fed vx 0.6", "off1_5250 fed vx 1"]
DECIDING = ["off1_6000", "off1_5250 fed vx 0.04", "off1_5250 fed vx 0.6"]
WS = (0, 2, 3, 4)
LINE = 0.85


def horizon(r, w):
    return r["horizon_return_mean"] + w * r["horizon_progress_return_mean"]


def value(r, w):
    return r["first_episode_value"][f"W{w}"]


def block(rows, mode):
    by = {r["policy"]: r for r in rows if r.get("gate_mode") == mode}
    out = [f"== gate {mode} ==" + ("" if not by[WALKER]["upright_gate"] else
                                  "  gated terms: " + ", ".join(t["term"] for t in by[WALKER]["upright_gate"]["terms"]))]
    out.append(" Table A, 20 s return with credit continuing after resets (falls included):")
    for p, r in by.items():
        out.append(f"  {LABEL.get(p, p):22s} " + " ".join(f"W{w} {horizon(r, w):7.1f}" for w in WS)
                   + f" | falls {r['horizon_falls']} /{r['envs']} envs, speed {r['speed_during_fwd_mps']:+.3f} m/s, "
                     f"upright travel {r['upright_travel_fwd_m_mean']:+.2f} m")
    out.append("  Share of the walker's 20 s return:")
    for p in SHORTCUTS:
        out.append(f"    {LABEL[p]:22s} " + " ".join(f"W{w} {horizon(by[p], w) / horizon(by[WALKER], w):.3f}"
                                                   for w in WS))
    out.append(" Table B, value along the first episode (gamma %.2f per step, offsets 0..14 s every 0.5 s while "
               "alive, to the first fall or 20 s, nothing after):" % by[WALKER]["first_episode_value_gamma"])
    for p, r in by.items():
        out.append(f"  {LABEL.get(p, p):22s} " + " ".join(f"W{w} {value(r, w):7.2f}" for w in WS)
                   + f" | first-episode falls {r['falls_first_episode']}/{r['envs']}, alive share "
                     f"{r['alive_share']:.3f}, pairs {r['first_episode_value_pairs']}")
    out.append("  Share of the walker's first-episode value:")
    for p in SHORTCUTS:
        out.append(f"    {LABEL[p]:22s} " + " ".join(f"W{w} {value(by[p], w) / value(by[WALKER], w):.3f}" for w in WS))
    return out, by


def main():
    rows = [json.loads(x) for x in open(sys.argv[1]) if x.strip()]
    modes = [m for m in ("off", "on", "on4") if any(r.get("gate_mode") == m for r in rows)]
    lines, bys = [], {}
    for m in modes:
        b, by = block(rows, m)
        lines += b + [""]
        bys[m] = by
    verdict = {}
    if "off" in bys:
        s = value(bys["off"]["off1_6000"], 0) / value(bys["off"][WALKER], 0)
        verdict["instrument_stander_share_off_W0"] = round(s, 3)
        verdict["instrument_ok"] = s > 1.0
        lines.append(f"Instrument check (gate off, stander share of first-episode value W0 > 1.0): {s:.3f} -> "
                     + ("credible" if s > 1.0 else "measure not credible"))
    if "on4" in bys and verdict.get("instrument_ok"):
        sh = {p: value(bys["on4"][p], 0) / value(bys["on4"][WALKER], 0) for p in DECIDING}
        ok = all(v <= LINE for v in sh.values())
        verdict["on4_shares_W0"] = {LABEL[p]: round(v, 3) for p, v in sh.items()}
        verdict["launch_line_pass"] = ok
        lines.append("Launch line (on4, first-episode value W0, stander / creep / lunge 0.6 each <= 0.85): "
                     + ", ".join(f"{LABEL[p]} {v:.3f}" for p, v in sh.items()) + (" -> PASS" if ok else " -> FAIL"))
        hz = {p: horizon(bys["on4"][p], 0) / horizon(bys["on4"][WALKER], 0) for p in DECIDING}
        lines.append("  beside it, not deciding (20 s with resets, W0): "
                     + ", ".join(f"{LABEL[p]} {v:.3f}" for p, v in hz.items()))
    if "on4" in bys:
        wk, st = bys["on4"][WALKER]["terms_per_s_all"], bys["on4"]["off1_6000"]["terms_per_s_all"]
        lines.append("Per alive second by term under on4 (first episode, raw x weight): term walker stander")
        for t in wk:
            lines.append(f"  {t:24s} {wk[t]:+8.4f} {st[t]:+8.4f}")
        lines.append(f"  {'total':24s} {sum(wk.values()):+8.4f} {sum(st.values()):+8.4f}")
    print("\n".join(lines))
    print("VERDICT " + json.dumps(verdict))


if __name__ == "__main__":
    main()
