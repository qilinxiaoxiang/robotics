"""Section depth on the D2 nacelle inner half (printed upright, layers z = const, 6 walls ~2.67 mm).
For each x-cut: (a) max distance from the cut outline inside the cut plane (the README's claim), and
(b) max in-layer depth: for each point of the cut, its xy distance to the outline of its own z layer (what decides
wall vs sparse gyroid). Also the in-layer depth at given points (FEA peaks), from argv as x,y,z triples.
    /tmp/microduck-cad-venv/bin/python depth_d2.py [x,y,z ...]
"""
import sys

import numpy as np
import trimesh
from shapely import contains_xy
from shapely.geometry import Point, Polygon
from shapely.ops import unary_union

STL = "/Users/xiangzheng/code/robotics/microduck-sim/extensions/flight-20261110/cad/build/nacelle_inner_L-world.stl"
WALL = 0.42 + 5 * 0.45      # 6 walls
m = trimesh.load(STL, force="mesh")


def poly(sec, axes):
    ps = [Polygon(e[:, axes]).buffer(0) for e in sec.discrete if len(e) > 3]
    shape = None
    for p in sorted([p for p in ps if p.area > 0.05], key=lambda p: -p.area):
        shape = p if shape is None else shape.symmetric_difference(p)
    return shape


_layers = {}


def layer(z):
    k = round(z, 2)
    if k not in _layers:
        s = m.section(plane_origin=[0, 0, z], plane_normal=[0, 0, 1])
        _layers[k] = poly(s, [0, 1]) if s is not None else None
    return _layers[k]


def inlayer_depth(x, y, z):
    L = layer(z)
    if L is None or not L.contains(Point(x, y)):
        return None
    return L.boundary.distance(Point(x, y))


def cut(x0, step=0.15):
    s = m.section(plane_origin=[x0, 0, 0], plane_normal=[1, 0, 0])
    P = poly(s, [1, 2])                       # (y, z)
    y0, z0, y1, z1 = P.bounds
    Y, Zg = np.meshgrid(np.arange(y0, y1, step) + step / 2, np.arange(z0, z1, step) + step / 2, indexing="ij")
    inside = contains_xy(P, Y, Zg)
    pts = np.c_[Y[inside], Zg[inside]]
    bnd = P.boundary
    d_plane = np.array([bnd.distance(Point(p)) for p in pts])
    d_layer = np.array([inlayer_depth(x0, p[0], p[1]) or 0.0 for p in pts])
    i, j = int(np.argmax(d_plane)), int(np.argmax(d_layer))
    sparse = d_layer > WALL
    return dict(x=x0, area=round(P.area, 1), max_depth_in_cut=round(float(d_plane[i]), 2), at=np.round(pts[i], 1).tolist(),
                max_inlayer_depth=round(float(d_layer[j]), 2), inlayer_at=np.round(pts[j], 1).tolist(),
                sparse_area_mm2=round(float(sparse.sum() * step * step), 1))


for x0 in (-36.0, -25.0, -12.0, 0.0, 10.0):
    print(cut(x0))
for a in sys.argv[1:]:
    x, y, z = map(float, a.split(","))
    d = inlayer_depth(x, y, z)
    print("point", (x, y, z), "in-layer depth", None if d is None else round(d, 2), "sparse" if d and d > WALL else "wall")
