"""Gyro resolution during zero-command torque-on stands: share of exact zeros and smallest non-zero step per axis."""
import json, sys
import numpy as np
for path in sys.argv[1:]:
    G = []
    with open(path, "rb") as fh:
        for raw in fh:
            if b'"torque": true' not in raw:
                continue
            r = json.loads(raw)
            c = r.get("cmd") or {}
            if any((c.get("vx") or 0, c.get("vy") or 0, c.get("vtheta") or 0)) or r.get("mode") not in ("stand", "walk"):
                continue
            if r.get("mode") == "walk" and r.get("policy") != "stand":
                continue
            if r.get("gyro") and r.get("gyro_body"):
                G.append(r["gyro"] + r["gyro_body"])
    G = np.array(G, float)
    raw, body = G[:, :3], G[:, 3:]
    nz = np.abs(raw[raw != 0])
    print(path.split("/")[-1], "ticks", len(G), "zero share raw", np.mean(raw == 0, 0).round(3).tolist(),
          "body", np.mean(body == 0, 0).round(3).tolist(), "min |nonzero| raw", round(float(nz.min()), 4) if len(nz) else None,
          "p50 |nonzero|", round(float(np.median(nz)), 4) if len(nz) else None, "sd body", body.std(0).round(4).tolist())
