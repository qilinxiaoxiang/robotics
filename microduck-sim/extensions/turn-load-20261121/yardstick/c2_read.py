"""Stage C2: read a fwd_repro.py summary of control or trained policies by the stage's exam lines.

  python3 c2_read.py SUMMARY.json [REFERENCE_SUMMARY.json] [--kill-right DEG] [--yardstick NAME ...]

Cells are named <policy>_nolead and <policy>_lead_b<bearing> (c2-run1/cells_ctl.json). The reference policy is walk61,
from SUMMARY or, when SUMMARY has no walk61 cells, from REFERENCE_SUMMARY. Headings are raw sign (right turn negative),
medians over eval seeds as the summary gives them. Forward travel in a command = fwd_cm_s / 100 * command seconds
(R 7 s, L 6 s, Z 6 s, W 12 s).
Lines per policy:
  (a) lead_b150 and lead_b160: R heading <= -100 deg and L heading >= +90 deg
  (b) no fall (and no errored run) in any run of the policy's cells
  (c) nolead: R heading <= -175 deg and L heading >= +150 deg
  (d) nolead W: no fall and median dist_x >= 0.9 x walk61's median dist_x
  (e) forward travel in nolead, b150, b160 R and L <= walk61's travel in the same cell-command + 0.03 m;
      nolead Z |fwd_cm_s| < 0.65
PASS when (a) to (e) all hold. A missing cell or command fails the line that needs it, named as missing.
Reported only (decide nothing): b135 headings and travel, each turn's absolute travel beside 0.05 m, steps per second,
the b150 R heading beside --kill-right (default 60), and --yardstick verdicts (REACHES when R heading <= -100 in b150 or
b160: the cells are too easy to accept or reject on). Writes c2_read.json next to SUMMARY.

  python3 c2_read.py SUMMARY.json [REFERENCE_SUMMARY.json ...] --c3
Stage C3 lines s2 to s5 on cells <policy>_nolead (R, L, Z) and <policy>_walk (W); see c3_main. Writes c3_read.json.
"""
import argparse
import json
import os
import re

SECS = {"R": 7.0, "L": 6.0, "Z": 6.0, "W": 12.0}
EXPECTED = {"nolead": "RLZW", "lead_b135": "RL", "lead_b150": "RL", "lead_b160": "RL"}
TURN_CELLS = ("nolead", "lead_b150", "lead_b160")
REF = "walk61"
NAME = re.compile(r"^(.+)_(nolead|lead_b\d+)$")

NAME_C3 = re.compile(r"^(.+)_(nolead|walk|lead_b\d+)$")

ap = argparse.ArgumentParser()
ap.add_argument("summary")
ap.add_argument("reference", nargs="*", help="reference summaries holding walk61 cells (C2 uses the first that has any)")
ap.add_argument("--kill-right", type=float, default=60.0)
ap.add_argument("--yardstick", action="append", default=[])
ap.add_argument("--c3", action="store_true", help="stage C3 lines s2 to s5 (cells _nolead and _walk; lead cells reported only)")
A = ap.parse_args()


def group(summary, name_re=NAME):
    g = {}
    for name, v in summary.items():
        m = name_re.match(name)
        if m:
            g.setdefault(m.group(1), {})[m.group(2)] = v
    return g


def c3_main():
    """Stage C3. Per policy:
      (s2) no fall and no errored run in any of the policy's cells
      (s3) <policy>_nolead: R heading <= -175 deg and L heading >= +150 deg
      (s4) <policy>_walk (W): no fall and median dist_x >= 0.9 x walk61_walk's
      (s5) <policy>_nolead: R and L forward travel each <= walk61_nolead's in the same command + 0.03 m; Z |fwd_cm_s| < 0.65
    Lead cells are reported only. Each walk61 cell is taken from SUMMARY, else from the first REFERENCE that has it."""
    pol = group(json.load(open(A.summary)), NAME_C3)
    refs = [(f, group(json.load(open(f)), NAME_C3).get(REF, {})) for f in A.reference]
    ref, ref_src = {}, {}
    for cell in ("nolead", "walk"):
        for f, g in [(A.summary, pol.get(REF, {}))] + refs:
            if cell in g:
                ref[cell], ref_src[cell] = g[cell], f
                break

    def get(p, cell, k, key):
        v = p.get(cell, {}).get(k)
        return None if v is None else v.get(key)

    def travel(p, cell, k):
        f = get(p, cell, k, "fwd_cm_s")
        return None if f is None else round(f / 100 * SECS[k], 4)

    text = [f"C3 reference {REF}_{c} from {ref_src.get(c, 'NOWHERE (missing)')}" for c in ("nolead", "walk")]
    report = dict(summary=A.summary, reference_source=ref_src, policies={})
    for name in sorted(pol, key=lambda x: (x != REF, x)):
        p, fails = pol[name], {}

        def need(line, val, what):
            if val is None:
                fails.setdefault(line, []).append(f"missing {what}")
                return False
            return True

        # (s2): every cell the policy has, every command in it; the two required cells must exist
        for cell in ("nolead", "walk"):
            if cell not in p:
                fails.setdefault("s2", []).append(f"missing cell {cell}")
        for cell, v in sorted(p.items()):
            if v.get("errors"):
                fails.setdefault("s2", []).append(f"{cell} errored runs {v['errors']}")
            for k in SECS:
                if isinstance(v.get(k), dict) and v[k].get("falls"):
                    fails.setdefault("s2", []).append(f"{cell} {k} falls {v[k]['falls']}")
        for cell, ks in (("nolead", "RLZ"), ("walk", "W")):
            for k in ks:
                if cell in p and k not in p[cell]:
                    fails.setdefault("s2", []).append(f"missing {cell} {k}")
        # (s3)
        for k, ok, lim in (("R", lambda h: h <= -175, "-175"), ("L", lambda h: h >= 150, "+150")):
            h = get(p, "nolead", k, "heading")
            if need("s3", h, f"nolead {k} heading") and not ok(h):
                fails.setdefault("s3", []).append(f"nolead {k} heading {h:+.1f} (needs {lim})")
        # (s4)
        fl, dx, rdx = get(p, "walk", "W", "falls"), get(p, "walk", "W", "dist_x"), get(ref, "walk", "W", "dist_x")
        if need("s4", fl, "walk W") and fl:
            fails.setdefault("s4", []).append(f"walk W falls {fl}")
        if need("s4", dx, "walk W dist_x") & need("s4", rdx, f"{REF}_walk W dist_x (reference)") and dx < 0.9 * rdx:
            fails.setdefault("s4", []).append(f"walk W dist_x {dx:.3f} < 0.9 x {rdx:.3f}")
        # (s5)
        for k in "RL":
            t, rt = travel(p, "nolead", k), travel(ref, "nolead", k)
            if need("s5", t, f"nolead {k} travel") & need("s5", rt, f"{REF}_nolead {k} travel (reference)") and t > rt + 0.03:
                fails.setdefault("s5", []).append(f"nolead {k} travel {t:.3f} m > {REF} {rt:.3f} + 0.03")
        z = get(p, "nolead", "Z", "fwd_cm_s")
        if need("s5", z, "nolead Z fwd_cm_s") and abs(z) >= 0.65:
            fails.setdefault("s5", []).append(f"nolead Z fwd {z:+.3f} cm/s (needs |.| < 0.65)")

        lines = {L: ("FAIL" if L in fails else "pass") for L in ("s2", "s3", "s4", "s5")}
        pdir = next((v.get("policy_dir") for v in p.values() if "policy_dir" in v), "?")
        text.append(f"{name}  policy_dir {pdir}")
        for L in lines:
            text.append(f"  ({L}) {lines[L]}" + (": " + "; ".join(fails[L]) if L in fails else ""))
        rep = {}
        for cell in sorted(c for c in p if c.startswith("lead_b")):
            for k in "RL":
                rep[f"{cell}_{k}"] = dict(heading=get(p, cell, k, "heading"), travel_m=travel(p, cell, k), falls=get(p, cell, k, "falls"))
                text.append(f"  reported {cell} {k}: heading {rep[f'{cell}_{k}']['heading']} travel {rep[f'{cell}_{k}']['travel_m']} m")
        text.append(f"  reported nolead steps/s R {get(p, 'nolead', 'R', 'steps_per_s')} L {get(p, 'nolead', 'L', 'steps_per_s')}; "
                    f"walk W dist_x {dx} (walk61 {rdx}) steps/s {get(p, 'walk', 'W', 'steps_per_s')}")
        report["policies"][name] = dict(verdict="PASS" if not fails else "FAIL", lines=lines, fails=fails, reported=rep)
    last = "C3 READ: " + " ".join(f"{n}={r['verdict']}" + ("" if r["verdict"] == "PASS" else "(" + ",".join(sorted(r["fails"])) + ")")
                                  for n, r in report["policies"].items())
    text.append(last)
    report["last_line"] = last
    print("\n".join(text))
    json.dump(report, open(os.path.join(os.path.dirname(os.path.abspath(A.summary)), "c3_read.json"), "w"), indent=1)


if A.c3:
    c3_main()
    raise SystemExit(0)

POL = group(json.load(open(A.summary)))
REF_FILE = next((f for f in A.reference if REF in group(json.load(open(f)))), A.reference[0] if A.reference else None)
if REF in POL:
    ref_src = A.summary
    REFP = POL[REF]
elif REF_FILE:
    ref_src = REF_FILE
    REFP = group(json.load(open(REF_FILE))).get(REF, {})
else:
    ref_src = None
    REFP = {}


def get(p, cell, k, key):
    """Value or None; None means missing (cell, command or a median with no upright run)."""
    v = p.get(cell, {}).get(k)
    return None if v is None else v.get(key)


def travel(p, cell, k):
    f = get(p, cell, k, "fwd_cm_s")
    return None if f is None else round(f / 100 * SECS[k], 4)


def read(pol, p):
    fails, out = {}, []

    def need(line, val, what):
        if val is None:
            fails.setdefault(line, []).append(f"missing {what}")
            return False
        return True

    # (a)
    for cell in ("lead_b150", "lead_b160"):
        for k, ok in (("R", lambda h: h <= -100), ("L", lambda h: h >= 90)):
            h = get(p, cell, k, "heading")
            if need("a", h, f"{cell} {k} heading") and not ok(h):
                fails.setdefault("a", []).append(f"{cell} {k} heading {h:+.1f}")
    # (b)
    for cell, ks in EXPECTED.items():
        if cell not in p:
            fails.setdefault("b", []).append(f"missing cell {cell}")
            continue
        if p[cell].get("errors"):
            fails.setdefault("b", []).append(f"{cell} errored runs {p[cell]['errors']}")
        for k in ks:
            fl = get(p, cell, k, "falls")
            if need("b", fl, f"{cell} {k}") and fl:
                fails.setdefault("b", []).append(f"{cell} {k} falls {fl}")
    # (c)
    for k, ok, lim in (("R", lambda h: h <= -175, "-175"), ("L", lambda h: h >= 150, "+150")):
        h = get(p, "nolead", k, "heading")
        if need("c", h, f"nolead {k} heading") and not ok(h):
            fails.setdefault("c", []).append(f"nolead {k} heading {h:+.1f} (needs {lim})")
    # (d)
    dx, fl, rdx = get(p, "nolead", "W", "dist_x"), get(p, "nolead", "W", "falls"), get(REFP, "nolead", "W", "dist_x")
    if need("d", fl, "nolead W") and fl:
        fails.setdefault("d", []).append(f"nolead W falls {fl}")
    if need("d", dx, "nolead W dist_x") & need("d", rdx, f"{REF} nolead W dist_x (reference)") and dx < 0.9 * rdx:
        fails.setdefault("d", []).append(f"W dist_x {dx:.3f} < 0.9 x {rdx:.3f}")
    # (e)
    for cell in TURN_CELLS:
        for k in "RL":
            t, rt = travel(p, cell, k), travel(REFP, cell, k)
            if need("e", t, f"{cell} {k} travel") & need("e", rt, f"{REF} {cell} {k} travel (reference)") and t > rt + 0.03:
                fails.setdefault("e", []).append(f"{cell} {k} travel {t:.3f} m > {REF} {rt:.3f} + 0.03")
    z = get(p, "nolead", "Z", "fwd_cm_s")
    if need("e", z, "nolead Z fwd_cm_s") and abs(z) >= 0.65:
        fails.setdefault("e", []).append(f"nolead Z fwd {z:+.3f} cm/s (needs |.| < 0.65)")

    lines = {L: ("FAIL" if L in fails else "pass") for L in "abcde"}
    out.append(f"{pol}  policy_dir {p.get('nolead', {}).get('policy_dir', '?')}")
    for L in "abcde":
        out.append(f"  ({L}) {lines[L]}" + (": " + "; ".join(fails[L]) if L in fails else ""))
    rep = {}
    for cell in ("nolead", "lead_b135", "lead_b150", "lead_b160"):
        for k in "RL":
            t, h, sp = travel(p, cell, k), get(p, cell, k, "heading"), get(p, cell, k, "steps_per_s")
            rep[f"{cell}_{k}"] = dict(heading=h, travel_m=t, steps_per_s=sp, abs_travel_over_005=None if t is None else abs(t) > 0.05)
            out.append(f"  reported {cell} {k}: heading {h} travel {t} m (|travel| {'>' if t is not None and abs(t) > 0.05 else '<='} 0.05 m"
                       f"{'' if t is not None else ', missing'}) steps/s {sp}")
    for k in ("Z", "W"):
        out.append(f"  reported nolead {k}: fwd {get(p, 'nolead', k, 'fwd_cm_s')} cm/s steps/s {get(p, 'nolead', k, 'steps_per_s')}"
                   + (f" dist_x {get(p, 'nolead', 'W', 'dist_x')} (walk61 {rdx})" if k == "W" else ""))
    h150 = get(p, "lead_b150", "R", "heading")
    under = None if h150 is None else h150 > -A.kill_right
    out.append(f"  reported b150 R heading {h150} vs kill {-A.kill_right:+.0f}: "
               + ("missing" if under is None else ("under " if under else "not under ") + f"{A.kill_right:g} deg"))
    res = dict(verdict="PASS" if not fails else "FAIL", lines=lines, fails=fails, reported=rep,
               b150_R_heading=h150, kill_right_deg=A.kill_right, under_kill=under)
    if pol in A.yardstick:
        reach = any((h := get(p, c, "R", "heading")) is not None and h <= -100 for c in ("lead_b150", "lead_b160"))
        res["yardstick"] = "REACHES" if reach else "HELD"
        out.append(f"YARDSTICK {pol}: {res['yardstick']}")
    return res, out


report = dict(summary=A.summary, reference_source=ref_src, kill_right_deg=A.kill_right, policies={})
text = [f"reference {REF} from {ref_src or 'NOWHERE (lines d and e will read missing)'}"]
for y in A.yardstick:
    if y not in POL:
        text.append(f"YARDSTICK {y}: missing (no cells)")
for pol in sorted(POL, key=lambda x: (x != REF, x)):
    r, o = read(pol, POL[pol])
    report["policies"][pol] = r
    text += o
last = "C2 READ: " + " ".join(f"{pol}={r['verdict']}" + ("" if r["verdict"] == "PASS" else "(" + ",".join(sorted(r["fails"])) + ")")
                              for pol, r in report["policies"].items())
text.append(last)
report["last_line"] = last
print("\n".join(text))
json.dump(report, open(os.path.join(os.path.dirname(os.path.abspath(A.summary)), "c2_read.json"), "w"), indent=1)
