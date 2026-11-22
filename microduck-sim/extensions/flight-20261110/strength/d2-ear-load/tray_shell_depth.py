"""Which voxels of a printed part fall outside 6 walls (2.7 mm in-layer) and 5 top/bottom layers (1.0 mm)?
Usage: shell_depth.py STL [--wall 2.7] [--skin_layers 5] [--layer 0.2] [--px 0.1]
Part must be in its print pose (z up from the bed)."""
import sys, json, argparse
import numpy as np, trimesh
from scipy import ndimage
from matplotlib.path import Path

ap = argparse.ArgumentParser()
ap.add_argument("stl"); ap.add_argument("--wall", type=float, default=2.7)
ap.add_argument("--skin_layers", type=int, default=5); ap.add_argument("--layer", type=float, default=0.2)
ap.add_argument("--px", type=float, default=0.1); ap.add_argument("--out")
a = ap.parse_args()
m = trimesh.load(a.stl)
(x0, y0, z0), (x1, y1, z1) = m.bounds
xs = np.arange(x0 - 0.5, x1 + 0.5, a.px) + a.px / 2
ys = np.arange(y0 - 0.5, y1 + 0.5, a.px) + a.px / 2
zs = np.arange(z0, z1, a.layer) + a.layer / 2
X, Y = np.meshgrid(xs, ys, indexing="ij")
pts = np.c_[X.ravel(), Y.ravel()]
inside = np.zeros((len(zs), len(xs), len(ys)), bool)
for k, z in enumerate(zs):
    sec = m.section(plane_origin=[0, 0, z], plane_normal=[0, 0, 1])
    if sec is None:
        continue
    p2, T = sec.to_2D(to_2D=np.eye(4))   # identity: keep world xy
    mask = np.zeros(len(pts), bool)
    for poly in p2.polygons_full:
        ext = Path(np.asarray(poly.exterior.coords)[:, :2])
        mm = ext.contains_points(pts)
        for h in poly.interiors:
            mm &= ~Path(np.asarray(h.coords)[:, :2]).contains_points(pts)
        mask |= mm
    inside[k] = mask.reshape(X.shape)
dist = np.stack([ndimage.distance_transform_edt(s) * a.px for s in inside])
wall = inside & (dist <= a.wall)
n = a.skin_layers
pad = np.pad(inside, ((n, n), (0, 0), (0, 0)), constant_values=False)
skin = np.zeros_like(inside)
for i in range(1, n + 1):
    skin |= ~pad[n + i:n + i + len(zs)] | ~pad[n - i:n - i + len(zs)]
skin &= inside
sparse = inside & ~wall & ~skin
vox = a.px * a.px * a.layer / 1000.0   # cm3
V, Vs = inside.sum() * vox, sparse.sum() * vox
res = dict(stl=a.stl, volume_cm3=round(V, 2), sparse_cm3=round(Vs, 2), sparse_frac=round(Vs / V, 3),
           grams_solid=round(V * 1.24, 1), grams_40pct=round((V - Vs + 0.4 * Vs) * 1.24, 1),
           max_inlayer_depth_mm=round(float(dist.max()), 2))
idx = np.argwhere(sparse)
if len(idx):
    P = np.c_[xs[idx[:, 1]], ys[idx[:, 2]], zs[idx[:, 0]]]
    res["sparse_bbox"] = [P.min(0).round(1).tolist(), P.max(0).round(1).tolist()]
    np.save(a.out or "/dev/null", P) if a.out else None
print(json.dumps(res))
