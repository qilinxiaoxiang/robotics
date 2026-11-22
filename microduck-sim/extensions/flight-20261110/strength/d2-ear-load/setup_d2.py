"""Scratch copy of the nacelle_inner FEA inputs for D2 (fans bolted by their ears). Repo files are only read.
Writes <scratch>/d2/run/strength/out/fea_inputs.json and copies fea_run.py + the STL beside it.
    /tmp/microduck-cad-venv/bin/python setup_d2.py
"""
import hashlib
import json
import shutil
import sys
from pathlib import Path

import numpy as np

REPO_S = Path("/Users/xiangzheng/code/robotics/microduck-sim/extensions/flight-20261110/strength")
sys.path.insert(0, str(REPO_S))
import hand_calcs as hc  # noqa: E402
from common import BUILD, Pm, thrust_dir, FAN_MASS_F, FAN_MASS_R  # noqa: E402
import trimesh  # noqa: E402

HERE = Path(__file__).resolve().parent
RUN = HERE / "run" / "strength"
(RUN / "out" / "geometry").mkdir(parents=True, exist_ok=True)
shutil.copy(REPO_S / "fea_run.py", RUN / "fea_run.py")
src = BUILD / "nacelle_inner_L-world.stl"
shutil.copy(src, RUN / "out" / "geometry" / src.name)
sha = hashlib.sha256(src.read_bytes()).hexdigest()[:16]

J = lambda v: np.round(np.asarray(v, float), 4).tolist()  # noqa: E731
N = Pm.NAC
es = N["ear_screw"]
fin_w = Pm.FAN["ear_w"]
PAD_Y = Pm.FAN_Y - fin_w / 2          # pad face (inner side of the split plane, fin sits on it)
S, C = Pm.S, Pm.C


def axis(which):
    return np.array(thrust_dir(which)) * -1 * -1   # unit vector along +t? computed below instead


def ear_frame(which):
    d = Pm.DIR[which]
    A = np.array(Pm.fan_point(which, es["t"]))           # axis point in the ear plane
    a = np.array([d * S, 0.0, -C])                       # +t direction (down the axis)
    e = np.array([C, 0.0, d * S])                        # in the split plane, perpendicular to the axis (+x side)
    return A, a, e


def ear_points(which):
    A, a, e = ear_frame(which)
    return A + es["r"] * e, A - es["r"] * e


# check against the screw records
scr = {s["id"]: s for s in json.loads((BUILD / "screws.json").read_text())}
for which, ids in (("front", ("nac-ear-L-0", "nac-ear-L-1")), ("rear", ("nac-ear-L-2", "nac-ear-L-3"))):
    P1, P2 = ear_points(which)
    got = sorted([tuple(np.round([scr[i]["seat"][0], scr[i]["seat"][2]], 2)) for i in ids])
    want = sorted([tuple(np.round([P[0], P[2]], 2)) for P in (P1, P2)])
    print(which, "ears xz", want, "screws.json", got)


def split_to_ears(which, loads):
    """Rigid fan on two bolted ears: forces (F, P) -> per ear (F_i, M_i about the ear centre).
    Each ear takes F/2; the moment about the ear midpoint A, minus its component along the ear line e, is a couple
    of forces +-f at the two ears; the e-component (only from F_y) is split as a local moment on each pad."""
    A, a, e = ear_frame(which)
    F = sum(np.asarray(f, float) for f, _ in loads)
    M = sum(np.cross(np.asarray(p, float) - A, np.asarray(f, float)) for f, p in loads)
    Me = (M @ e) * e
    Mp = M - Me
    f = np.cross(Mp, e) / (2 * es["r"])
    E1, E2 = ear_points(which)
    out = [(E1, F / 2 + f, Me / 2), (E2, F / 2 - f, Me / 2)]
    # equilibrium check
    Ft = sum(o[1] for o in out)
    Mt = sum(np.cross(o[0] - A, o[1]) + o[2] for o in out)
    assert np.allclose(Ft, F) and np.allclose(Mt, M), (Ft, F, Mt, M)
    return out


HW = 2.5     # washer radius: the clamped footprint on the pad


def pad_patch(name, E, F, M):
    return dict(name=name, sel=dict(box=dict(x=[E[0] - HW, E[0] + HW], y=[PAD_Y - 0.35, PAD_Y + 0.35], z=[E[2] - HW, E[2] + HW]),
                                    normal=[0, 1, 0]), normal=[0, 1, 0], F=J(F), M=J(M))


def ear_case(fan_loads):
    ps, rec = [], {}
    for which, loads in fan_loads.items():
        for k, (E, F, M) in enumerate(split_to_ears(which, loads)):
            nm = f"ear_{which}_{'outer' if k == 0 and which == 'front' or k == 1 and which == 'rear' else 'inner'}"
            ps.append(pad_patch(nm, E, F, M))
            rec[nm] = dict(at=J(E), F=J(F), M=J(M), F_abs=round(float(np.linalg.norm(F)), 2))
    return ps, rec


# old bore placement (repo fea_setup.py), kept as a like-for-like reference on the D2 geometry
bore_r = N["bore"] / 2


def bore_load(which, F):
    a0 = Pm.fan_point(which, 0.0)
    return dict(name=f"bore_{which}", sel=dict(cyl=[J(a0), J(thrust_dir(which)), [bore_r - 0.7, bore_r + 0.7]],
                                               box=dict(z=[Pm.LIP_Z - N["t1"] * Pm.C - 2, Pm.LIP_Z - N["t0"] * Pm.C + 2])),
                t_resultant=J(F))


T = hc.PEAK * hc.THRUST_N
g_fan = hc.SIDE["fan_g"] / 1000 * hc.G
Z = np.array([0, 0, 1.0])
MASS = {"front": np.asarray(FAN_MASS_F, float), "rear": np.asarray(FAN_MASS_R, float)}
for w in MASS:   # confirm the mass centre is on the axis
    A, a, e = ear_frame(w)
    d = MASS[w] - A
    print(w, "fan mass centre off-axis mm", round(float(np.linalg.norm(d - (d @ a) * a)), 2), "t", round(float(d @ a + es["t"]), 1))

thrust = {w: [(T * np.array(thrust_dir(w)), MASS[w]), (-g_fan * Z, MASS[w])] for w in ("front", "rear")}
lift = {"front": [(hc.HANDLING_N * Z, MASS["front"])]}
cases, ear_forces = {}, {}
cases["thrust_1.5x_on_ground"], ear_forces["thrust_1.5x_on_ground"] = ear_case(thrust)
cases["handling_lift_by_nacelle"], ear_forces["handling_lift_by_nacelle"] = ear_case(lift)
# hand under the front collar of the printed half (the fan is not touched): +z on the downward faces of the front collar
cases["handling_lift_hand_under_front_collar"] = [dict(name="hand_front_collar", sel=dict(box=dict(x=[-6.0, 52.0], z=[30.0, 44.0]),
                                                       normal=[0, 0, -1], cos=0.7), normal=[0, 0, -1], F=J(hc.HANDLING_N * Z), M=[0, 0, 0])]
cases["OLD_bore_thrust_1.5x_on_ground"] = [bore_load(w, T * thrust_dir(w) - g_fan * Z) for w in ("front", "rear")]
cases["OLD_bore_handling_lift_by_nacelle"] = [bore_load("front", hc.HANDLING_N * Z)]

regions = dict(lug_root=dict(x=[-46.0, -30.0], y=[69.0, 92.0]), rear_collar=dict(x=[-80.0, -30.0], y=[92.0, 109.0]),
               middle_web=dict(x=[-21.0, -3.0]), front_collar=dict(x=[-10.0, 52.0]), front_block=dict(x=[52.0, 66.0]),
               skirts_lead_slots=dict(z=[37.0, 42.0]))
for w in ("front", "rear"):
    for k, E in enumerate(ear_points(w)):
        nm = f"ear_{w}_{'outer' if (k == 0) == (w == 'front') else 'inner'}"
        regions[f"pad_{nm}"] = dict(x=[E[0] - 7, E[0] + 7], y=[95.0, 110.0], z=[E[2] - 8, E[2] + 8])

cfg = dict(stl=f"out/geometry/{src.name}", stl_sha256=sha, cases=cases, exclude_mm=2.0, grid_origin=[-45.0, 108.5, 37.63],
           fixed=[dict(box=dict(x=[-45.35, -44.65], y=[69.9, 82.1], z=[37.0, 58.5]), normal=[-1, 0, 0])],
           regions=regions, probes=dict(front_end=[64.0, 104.0, 50.0], front_fan_centre_wall=[21.9, 84.0, 53.0]),
           views=[[25, -60], [25, 120]],
           sections=[dict(axis="x", at=[-36.0, -25.0, -12.0, 0.0, 10.0]),
                     dict(axis="y", at=[80.5], box=dict(x=[-45.0, -30.8], z=[30.0, 70.0]))])
(RUN / "out" / "fea_inputs.json").write_text(json.dumps(dict(nacelle_inner_d2=cfg), indent=1))
(HERE / "ear_forces.json").write_text(json.dumps(dict(pad_y=PAD_Y, ear_screw=es, ear_forces=ear_forces), indent=1))
print(json.dumps(ear_forces, indent=1))

# pad faces present in the STL?
m = trimesh.load(src, force="mesh")
fc, fn, fa = m.triangles_center, m.face_normals, m.area_faces
for w in ("front", "rear"):
    for E in ear_points(w):
        ok = (np.abs(fc[:, 1] - PAD_Y) < 0.05) & (fn[:, 1] > 0.9) & (np.abs(fc[:, 0] - E[0]) < 6) & (np.abs(fc[:, 2] - E[2]) < 8)
        if ok.any():
            print(w, "pad at", J(E), "area within (6, 8) mm", round(float(fa[ok].sum()), 1),
                  "x", J([fc[ok, 0].min(), fc[ok, 0].max()]), "z", J([fc[ok, 2].min(), fc[ok, 2].max()]))
        else:
            print(w, "NO pad face at", J(E))
print("pad_y", PAD_Y, "stl", sha)
