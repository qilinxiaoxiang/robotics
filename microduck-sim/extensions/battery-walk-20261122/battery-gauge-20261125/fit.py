"""Fit a 2S LiPo loaded-discharge curve to the five Crazepony 3000 mAh cycles (series.csv from extract.py).
x = torque-on minutes since the cycle start, y = 60 s median of battery_dv. Model: reading = 2*cell(SoC) - delta,
SoC = 1 - (shift_k + x)/T_full, cell() = a generic LiPo curve at about 0.3-0.5C. Prints the fit and the table for the page."""
import csv, statistics as st, datetime as dt, itertools, json
# generic LiPo loaded curve, per cell, SoC -> V (0.5C class curves; e.g. RC-community discharge plots)
CELL = [(1.00, 4.15), (0.90, 4.02), (0.80, 3.94), (0.70, 3.87), (0.60, 3.82), (0.50, 3.78), (0.40, 3.74),
        (0.30, 3.70), (0.20, 3.65), (0.15, 3.61), (0.10, 3.55), (0.05, 3.45), (0.00, 3.30)]
def cell(s):
    s = min(1, max(0, s))
    for (s0, v0), (s1, v1) in zip(CELL, CELL[1:]):
        if s >= s1:
            return v1 + (v0 - v1) * (s - s1) / (s0 - s1)
    return CELL[-1][1]
rows = [r for r in csv.DictReader(open('series.csv')) if r['battery_dv'] not in ('', 'None')]
rows.sort(key=lambda r: float(r['t']))
CYC = {'A': ((2026,11,22,18,40), (2026,11,22,21,52)), 'B': ((2026,11,23,14,40), (2026,11,23,17,54)),
       'C': ((2026,11,23,22,50), (2026,11,24,0,39)), 'D': ((2026,11,24,12,50), (2026,11,24,19,58)),
       'E': ((2026,11,24,21,10), (2026,11,24,22,42))}
pts = {}
for k, (a, b) in CYC.items():
    a, b = dt.datetime(*a).timestamp(), dt.datetime(*b).timestamp()
    g = [r for r in rows if a <= float(r['t']) <= b]
    tq, prev, p = 0, float(g[0]['t']), []
    for i, r in enumerate(g):
        t = float(r['t']); tq += int(r['torque']) * min(t - prev, 2) / 60; prev = t
        if r['torque'] == '1' and i % 60 == 0 and i >= 60:
            w = sorted(int(x['battery_dv']) for x in g[i-60:i+1] if x['torque'] == '1')
            if len(w) > 30:
                p.append((tq, w[len(w)//2]))
    pts[k] = p
best = None
for delta in [x / 100 for x in range(0, 60, 2)]:
    for T in range(90, 260, 5):
        err, shifts = 0, {}
        for k, p in pts.items():
            e_best = None
            for sh in range(0, 60, 2):
                e = sum((2 * cell(1 - (sh + x) / T) - delta - y / 10) ** 2 for x, y in p)
                if e_best is None or e < e_best[0]:
                    e_best = (e, sh)
            err += e_best[0]; shifts[k] = e_best[1]
        n = sum(len(p) for p in pts.values())
        if best is None or err < best[0]:
            best = (err, delta, T, shifts, (err / n) ** .5)
err, delta, T, shifts, rms = best
print(f"delta {delta:.2f} V, T_full {T} torque-min, shifts {shifts}, rms {rms:.3f} V over {sum(len(p) for p in pts.values())} points")
for k, p in pts.items():
    print(k, ' '.join(f"{x:.0f}:{y/10:.1f}/{2*cell(1-(shifts[k]+x)/T)-delta:.2f}" for x, y in p[::8]))
# table reading (0.1 V) -> SoC %, minutes left to the 6.8 V stop
def soc_of(dv):
    lo, hi = 0.0, 1.0
    for _ in range(40):
        m = (lo + hi) / 2
        if 2 * cell(m) - delta < dv / 10: lo = m
        else: hi = m
    return (lo + hi) / 2
stop = soc_of(68)
table = [[dv, round(100 * soc_of(dv)), round((soc_of(dv) - stop) * T)] for dv in range(66, 85)]
print('stop SoC', round(stop * 100), '%'); print(json.dumps(table))
json.dump({"delta_v": delta, "t_full_torque_min": T, "shifts": shifts, "rms_v": rms, "stop_soc": stop, "table_dv_soc_minleft": table},
          open('fit.json', 'w'), indent=1)
