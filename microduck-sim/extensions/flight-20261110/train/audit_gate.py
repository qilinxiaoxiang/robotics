"""Incentive-audit gate for the flight-pack Kaggle launches (the Kaggle twin of finetune.py::run's require_audit).

  python3 audit_gate.py record universal2 out/audit2_chosen_full.json out/audit2_chosen_nobatt.json out/audit2_chosen_none.json
  python3 audit_gate.py record bend out/bend_audit_full.json ...     (bend_audit.py output, same verdict layout)
  python3 audit_gate.py check universal2                               (exit 1 unless every recorded load passed)
  python3 audit_gate.py record-one packwalk_tq_gain full "<reason>" out/audit_b2a_full.json
        (2026-11-20, stage B2: a delta whose every env carries one load is audited at that load only; the reason and
        the load are written into the gate entry. record still needs all three loads.)

record reads each audit file's verdict (flight_audit.py universal2 layout: results.<job>.verdict.verdict, or a top-level
"verdict" for bend_audit.py) and writes out/audit_gate.json: delta -> {verdict, loads, files, sha256, time}.
kaggle_flight.py push calls check for every --delta it launches and refuses one without a PASS on every load.
"""
import hashlib
import json
import sys
import time
from pathlib import Path

GATE = Path(__file__).resolve().parent / "out/audit_gate.json"
NEED_LOADS = {"full", "nobatt", "none"}


def verdict_of(d):
    if "verdict" in d and isinstance(d["verdict"], str):
        return d["verdict"], d.get("load")
    for job in d.get("results", {}).values():
        v = job.get("verdict", {})
        loads = {k.split(":")[0] for k in v.get("checks", {})}
        return v.get("verdict"), (loads.pop() if len(loads) == 1 else None)
    return None, None


def record(delta, files, only_load=None, reason=None):
    gate = json.loads(GATE.read_text()) if GATE.exists() else {}
    loads, ok, shas = {}, True, {}
    for f in files:
        p = Path(f)
        d = json.loads(p.read_text())
        v, ld = verdict_of(d)
        if only_load:  # the delta trains at one load only; a file that names another load is refused
            ok &= ld in (None, only_load)
            ld = only_load
        loads[ld] = v if loads.get(ld) in (None, v) else "FAIL"  # several files at one load: any FAIL stays FAIL
        ok &= v == "PASS"
        shas[p.name] = hashlib.sha256(p.read_bytes()).hexdigest()[:16]
    need = {only_load} if only_load else NEED_LOADS
    ok &= need <= set(loads)
    gate[delta] = dict(verdict="PASS" if ok else "FAIL", loads=loads, files=shas, time=time.strftime("%Y-%m-%dT%H:%M:%S"))
    if only_load:
        gate[delta].update(need_loads=[only_load], need_loads_reason=reason)
    GATE.write_text(json.dumps(gate, indent=1))
    print(delta, gate[delta])
    return ok


def check(delta):
    gate = json.loads(GATE.read_text()) if GATE.exists() else {}
    g = gate.get(delta)
    if not g or g["verdict"] != "PASS":
        print(f"audit gate: no PASS for delta {delta!r} in {GATE} ({g}); run the incentive audit first")
        return False
    out = GATE.parent
    for name, sha in g["files"].items():
        p = out / name
        if not p.exists() or hashlib.sha256(p.read_bytes()).hexdigest()[:16] != sha:
            print(f"audit gate: {name} changed or missing since the gate was recorded")
            return False
    print(f"audit gate: {delta} PASS at {sorted(g['loads'])} ({g['time']})")
    return True


if __name__ == "__main__":
    cmd, delta, *files = sys.argv[1:]
    if cmd == "record-one":  # record-one <delta> <load> <reason> <audit.json>...: a delta whose every env carries one load
        # several files at that one load (2026-11-21, B2 attempt 2: the case set split into two runs, each under the
        # mini lock's 590 s); every file must PASS and name no other load, and every file's hash is checked at push
        load, why, *files = files
        assert load in NEED_LOADS and len(why) >= 20 and len(files) >= 1, "record-one <delta> <load> <reason> <audit.json>..."
        sys.exit(0 if record(delta, files, only_load=load, reason=why) else 1)
    sys.exit(0 if (record(delta, files) if cmd == "record" else check(delta)) else 1)
