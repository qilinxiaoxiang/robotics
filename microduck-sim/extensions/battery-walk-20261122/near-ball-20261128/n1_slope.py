"""N1 near_pose reward as a function of how much of the target the robot follows (f = 0 stands, f = 1 follows),
same press draws as n1_audit.py (fwd). Also a constant lean of L cm with no stepping, and a wider kernel for comparison."""
import numpy as np
rng = np.random.default_rng(0)
N, DT, TAU = 20000, 0.02, 0.09

def draws():
    out = []
    for _ in range(N):
        h = rng.uniform(0.4, 1.6); dw = rng.uniform(0.5, 2.0); v = rng.uniform(0.04, 0.12)
        t = np.arange(0, h + dw, DT)
        want = np.where(t < h, v, 0.0)
        d = np.zeros_like(t)
        for i in range(1, len(t)):
            d[i] = d[i - 1] + (DT / TAU) * (want[i] - d[i - 1])
        out.append(np.cumsum(d) * DT)
    return out

D = draws()
T = sum(len(x) for x in D) * DT
def per_s(pos_of_tgt, sp, heavy=False):
    tot = 0.0
    for tgt in D:
        e = tgt - pos_of_tgt(tgt)
        tot += np.sum(1.0 / (1.0 + (e / sp) ** 2) if heavy else np.exp(-e ** 2 / sp ** 2)) * DT
    return 2.0 * tot / T
print("position term only, weight 2.0, per second of near press cycle")
for sp, heavy, name in ((0.03, False, "N1 kernel exp(-d^2/0.03^2)"), (0.08, False, "exp(-d^2/0.08^2)"), (0.03, True, "1/(1+(d/0.03)^2) (Rudin form)")):
    row = [per_s(lambda tgt, f=f: f * tgt, sp, heavy) for f in (0, 0.1, 0.2, 0.3, 0.5, 0.75, 1.0)]
    print(f"{name:32s} follow fraction 0/.1/.2/.3/.5/.75/1: " + " ".join(f"{r:.3f}" for r in row))
    lean = [per_s(lambda tgt, L=L: np.minimum(tgt, L), sp, heavy) for L in (0.0, 0.01, 0.02, 0.03)]
    print(f"{'':32s} lean without stepping 0/1/2/3 cm: " + " ".join(f"{r:.3f}" for r in lean))
