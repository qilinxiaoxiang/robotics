"""Print cache rows in a window (s after the first walk row). Usage: python inspect_window.py CACHE_GLOB T_FROM T_TO [EVERY]"""
import glob, sys
import numpy as np

f = glob.glob(sys.argv[1])[0]
a, b = float(sys.argv[2]), float(sys.argv[3])
ev = int(sys.argv[4]) if len(sys.argv) > 4 else 1
d = dict(np.load(f)); t = d["t"]
w = np.where(d["mode"] == "walk")[0]; t0 = t[w[0]]
prev = None
for i in np.where((t - t0 >= a) & (t - t0 <= b))[0]:
    q = d["q"][i]
    dq = np.abs(q[:10] - prev) if prev is not None else np.zeros(10)
    prev = q[:10]
    if (i % ev) == 0:
        gb = d["gb"][i]; yr = np.degrees(-np.dot(d["gyro"][i], gb) / np.linalg.norm(gb))
        print(f"{t[i] - t0:7.2f} {d['mode'][i]:6s} {d['policy'][i]:5s} cmd {np.round(d['cmd'][i], 3)} maxdq {dq.max():.4f} j{dq.argmax()} yawrate {yr:+6.1f}")
