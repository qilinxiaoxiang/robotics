"""Per-second battery series from brain logs: t, battery_dv, servo_v min/max, servo current sum, mode, torque, moving.
Usage: python3 extract.py OUT.csv LOG.jsonl... (streams; run on the Mac mini, never on the A7Z)."""
import csv, json, sys

def moving(cmd):
    if not isinstance(cmd, dict):
        return 0
    v = [cmd.get(k) or 0 for k in ("vx", "vy", "vtheta")]
    return int(any(abs(float(x)) > 1e-3 for x in v if isinstance(x, (int, float))))

out = csv.writer(open(sys.argv[1], "w", newline=""))
out.writerow(["log", "t", "battery_dv", "sv_min", "sv_max", "cur_sum_ma", "legs_ma", "mode", "torque", "moving", "n"])
for path in sys.argv[2:]:
    name = path.rsplit("/", 1)[-1].replace("duck_wired_log_", "").replace(".jsonl", "")
    sec, acc = None, None
    def flush():
        if acc and acc["n"]:
            out.writerow([name, f"{acc['t']:.1f}", acc["dv"], acc["vmin"], acc["vmax"], round(acc["cur"] / acc["n"]),
                          round(acc["legs"] / acc["n"]), acc["mode"], int(bool(acc["torque"])), int(acc["mov"] > 0), acc["n"]])
    with open(path, "rb") as fh:
        for line in fh:
            try:
                d = json.loads(line)
            except Exception:
                continue
            t = d.get("t")
            if not isinstance(t, (int, float)) or "mode" not in d:
                continue
            s = int(t)
            if s != sec:
                flush()
                sec, acc = s, {"t": t, "dv": None, "vmin": None, "vmax": None, "cur": 0, "legs": 0, "n": 0, "mode": None, "torque": None, "mov": 0}
            sv = d.get("servo_v") or []
            sv = [x for x in sv if isinstance(x, (int, float))]
            if sv:
                acc["vmin"] = min(sv) if acc["vmin"] is None else min(acc["vmin"], min(sv))
                acc["vmax"] = max(sv) if acc["vmax"] is None else max(acc["vmax"], max(sv))
            if d.get("battery_dv") is not None:
                acc["dv"] = d["battery_dv"]
            cm = [abs(x) for x in (d.get("cur_ma") or []) if isinstance(x, (int, float))]
            j = d.get("jaw_cur_ma")
            acc["cur"] += sum(cm) + (abs(j) if isinstance(j, (int, float)) else 0)
            acc["legs"] += d.get("legs_ma") or 0
            acc["n"] += 1
            acc["mode"], acc["torque"] = d.get("mode"), d.get("torque")
            acc["mov"] += moving(d.get("cmd"))
    flush()
