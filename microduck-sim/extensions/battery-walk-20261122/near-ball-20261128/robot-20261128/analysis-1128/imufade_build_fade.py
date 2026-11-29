"""Build the three phase-faded pickup ONNX files from the deployed bw-q-lean-imu seepick61.onnx (sha 3eb59064), with no
training: the same initializers, plus a few graph nodes that read the pick clock (obs slots 48 = cos, 49 = sin of
2*pi*phase) and scale the baked constants by k(phase) = 1 - smoothstep((phase - P0) / (P1 - P0)).

  imu    : the base's 6.303 deg pitch rotation of gyro and gravity goes to 0 deg (exact rotation by k * 6.303 deg)
  ankle  : the 0.11 rad hidden ankle lean (obs_shift on joint pos / last action, act_shift on the action) goes to 0
  both   : both

phase = acos(cos)/(2 pi) when sin >= 0, 1 - acos(cos)/(2 pi) when sin < 0 (ONNX has no Atan2). For phase in [0, 0.5]
this gives <= 0.5 < P0, so the fade cannot fire at the pick's start (phase 0: cos 1, sin 0 -> 0). Endpoints are exact:
k == 1 keeps the deployed MatMul output and shifts * 1.0; k == 0 selects the unrotated obs and shifts * 0.0.

Offline checks on tonight's logged seepick ticks (analysis-1128/slices), observations rebuilt from the brain rows:
 (a) every candidate == deployed for phase < P0 (max abs diff)
 (b) for phase > P1: imu == lean-only file (4623bc3d), ankle == deployed with shifts zeroed, both == the base
     seepick61 (bw-s3-wh2-skills) and == lean-only with shifts zeroed
 (c) input/output names, shapes, dtypes and metadata keys equal to the deployed file
Usage: <venv python> build_fade.py [P0 P1]"""
import copy
import glob
import hashlib
import json
import math
import os
import sys

import numpy as np
import onnx
import onnxruntime as ort
from onnx import TensorProto, helper, numpy_helper

REPO = "/Users/xiangzheng/code/robotics/microduck-sim"
DEPLOYED = f"{REPO}/microduck_rl/cmu/deploy/runs/bw-q-lean-imu/models/seepick61.onnx"
LEANONLY = f"{REPO}/microduck_rl/cmu/deploy/runs/bw-q-leanonly/models/seepick61.onnx"
BASE = f"{REPO}/microduck_rl/cmu/deploy/runs/bw-s3-wh2-skills/models/seepick61.onnx"
AN = f"{REPO}/extensions/battery-walk-20261122/near-ball-20261128/robot-20261128/analysis-1128"
OUT = f"{AN}/imufade_candidates"
TRIM_DEG = 6.303
MAC = f"{REPO}/guide/firmware/mac"


def sha(p):
    return hashlib.sha256(open(p, "rb").read()).hexdigest()


def const(name, arr):
    return numpy_helper.from_array(np.asarray(arr, dtype=np.float32), name)


def build(src, p0, p1, imu, ankle, tag):
    m = onnx.load(src)
    g = m.graph
    mm = next(n for n in g.node if n.op_type == "MatMul" and n.input[0] == "obs")
    sub_shift = next(n for n in g.node if n.op_type == "Sub" and n.input[1] == "base.obs_shift")
    add_shift = next(n for n in g.node if n.op_type == "Add" and n.input[1] == "base.act_shift")
    ints = [numpy_helper.from_array(np.asarray([v], np.int64), n)
            for n, v in (("fd_i48", 48), ("fd_i49", 49), ("fd_i50", 50), ("fd_ax1", 1))]
    inits = ints + [const("fd_m1", -1.0), const("fd_p1", 1.0), const("fd_0", 0.0), const("fd_1", 1.0),
             const("fd_2pi", 2 * math.pi), const("fd_P0", p0), const("fd_inv", 1.0 / (p1 - p0)),
             const("fd_3", 3.0), const("fd_2", 2.0)]
    N = helper.make_node
    nodes = [
        N("Slice", ["obs", "fd_i48", "fd_i49", "fd_ax1"], ["fd_c"]),
        N("Slice", ["obs", "fd_i49", "fd_i50", "fd_ax1"], ["fd_s"]),
        N("Clip", ["fd_c", "fd_m1", "fd_p1"], ["fd_cc"]),
        N("Acos", ["fd_cc"], ["fd_ac"]),
        N("Div", ["fd_ac", "fd_2pi"], ["fd_f"]),
        N("Sub", ["fd_1", "fd_f"], ["fd_f2"]),
        N("Less", ["fd_s", "fd_0"], ["fd_neg"]),
        N("Where", ["fd_neg", "fd_f2", "fd_f"], ["fd_phase"]),
        N("Sub", ["fd_phase", "fd_P0"], ["fd_d"]),
        N("Mul", ["fd_d", "fd_inv"], ["fd_u0"]),
        N("Clip", ["fd_u0", "fd_0", "fd_1"], ["fd_u"]),
        N("Mul", ["fd_u", "fd_u"], ["fd_uu"]),
        N("Mul", ["fd_2", "fd_u"], ["fd_2u"]),
        N("Sub", ["fd_3", "fd_2u"], ["fd_3m"]),
        N("Mul", ["fd_uu", "fd_3m"], ["fd_w"]),
        N("Sub", ["fd_1", "fd_w"], ["fd_k"]),       # remaining share of each baked constant, shape [1, 1]
    ]
    if imu:
        mask = np.zeros(61, np.float32)
        mask[[0, 2, 3, 5]] = 1.0
        P = np.zeros((61, 61), np.float32)
        for i in (0, 3):  # x = obs @ P: x_i = o_{i+2}, x_{i+2} = -o_i (the rotation's sine part, pitch_trim_matrix)
            P[i + 2, i], P[i, i + 2] = 1.0, -1.0
        inits += [const("fd_mask", mask[None]), const("fd_P", P), const("fd_th0", math.radians(TRIM_DEG))]
        X = mm.output[0]
        nodes += [
            N("Mul", ["fd_k", "fd_th0"], ["fd_th"]),
            N("Cos", ["fd_th"], ["fd_cth"]),
            N("Sin", ["fd_th"], ["fd_sth"]),
            N("Sub", ["fd_cth", "fd_1"], ["fd_cm1"]),
            N("Mul", ["obs", "fd_mask"], ["fd_om"]),
            N("Mul", ["fd_cm1", "fd_om"], ["fd_r1"]),
            N("MatMul", ["obs", "fd_P"], ["fd_op"]),
            N("Mul", ["fd_sth", "fd_op"], ["fd_r2"]),
            N("Add", ["obs", "fd_r1"], ["fd_y1"]),
            N("Add", ["fd_y1", "fd_r2"], ["fd_y"]),
            N("GreaterOrEqual", ["fd_w", "fd_1"], ["fd_wfull"]),
            N("Where", ["fd_wfull", "obs", "fd_y"], ["fd_x1"]),
            N("LessOrEqual", ["fd_w", "fd_0"], ["fd_wzero"]),
            N("Where", ["fd_wzero", X, "fd_x1"], ["fd_x"]),
        ]
        for n in g.node:
            if n is not mm:
                for j, s in enumerate(n.input):
                    if s == X:
                        n.input[j] = "fd_x"
    if ankle:
        nodes += [N("Mul", ["base.obs_shift", "fd_k"], ["fd_obs_shift"]),
                  N("Mul", ["base.act_shift", "fd_k"], ["fd_act_shift"])]
        sub_shift.input[1] = "fd_obs_shift"
        add_shift.input[1] = "fd_act_shift"
    # fade nodes right after the base's trim MatMul (they read obs, initializers and that output), the rest in order
    old = list(g.node)
    k = next(i for i, n in enumerate(old) if n.op_type == "MatMul" and n.input[0] == "obs")
    del g.node[:]
    g.node.extend(old[:k + 1] + nodes + old[k + 1:])
    g.initializer.extend(inits)
    meta = {p.key: p.value for p in m.metadata_props}
    meta["source"] = (meta.get("source", "") + f" | phase fade {tag}: baked {'IMU offset ' if imu else ''}"
                      f"{'ankle lean ' if ankle else ''}x (1 - smoothstep(phase {p0}..{p1})), built from sha256 "
                      f"{sha(src)[:16]} by analysis-1128 imufade build_fade.py, no training")
    del m.metadata_props[:]
    for k, v in meta.items():
        m.metadata_props.add(key=k, value=v)
    onnx.checker.check_model(m)
    return m


def zero_shifts(src):
    m = onnx.load(src)
    for t in m.graph.initializer:
        if t.name in ("base.obs_shift", "base.act_shift"):
            t.CopyFrom(const(t.name, np.zeros_like(numpy_helper.to_array(t))))
    return m


def sess(m):
    return ort.InferenceSession(m.SerializeToString() if isinstance(m, onnx.ModelProto) else m)


def logged_obs():
    """(phase, obs, logged action) per seepick tick, rebuilt like walk_brain: gyro_body, gb, q - default, dq (no delay
    compensation), last action (the previous row's action), cos/sin/0, head 0, sp_body."""
    sys.path.insert(0, MAC)
    import walk_brain
    OBS = walk_brain.OBSERVATION_DOF_ORDER
    names = walk_brain.NAMES
    meta = {p.key: p.value for p in onnx.load(DEPLOYED).metadata_props}
    jn = meta["joint_names"].split(",")
    dflt = dict(zip(jn, [float(v) for v in meta["default_joint_pos"].split(",")]))
    assert jn == list(OBS), (jn, OBS)
    out = []
    for fn in sorted(glob.glob(os.path.join(AN, "slices", "*.jsonl"))):
        rows = sorted((json.loads(l) for l in open(fn) if l.strip()), key=lambda r: r["t"])
        prev = None
        for r in rows:
            if r.get("mode") == "seepick" and r.get("policy") == "seepick" and r.get("action") and prev is not None \
                    and prev.get("action"):
                q = dict(zip(names, r["q"]))
                dq = dict(zip(names, r["dq"]))
                a = 2 * math.pi * r["sp_phase"]
                o = (list(r["gyro_body"]) + list(r["gb"]) + [q[n] - dflt[n] for n in OBS] + [dq[n] for n in OBS]
                     + list(prev["action"]) + [math.cos(a), math.sin(a), 0.0] + [0.0] * 4 + list(r["sp_body"]))
                out.append((r["sp_phase"], np.asarray(o, np.float32), np.asarray(r["action"], np.float32)))
            prev = r
    return out


def main():
    p0, p1 = (float(sys.argv[1]), float(sys.argv[2])) if len(sys.argv) > 2 else (0.55, 0.65)
    assert sha(DEPLOYED).startswith("3eb59064") and sha(LEANONLY).startswith("4623bc3d")
    os.makedirs(OUT, exist_ok=True)
    cands = {}
    for tag, imu, ankle in (("imu", True, False), ("ankle", False, True), ("both", True, True)):
        m = build(DEPLOYED, p0, p1, imu, ankle, tag)
        path = os.path.join(OUT, f"seepick61_fade_{tag}.onnx")
        onnx.save(m, path)
        cands[tag] = path
    dep, lo, base = sess(DEPLOYED), sess(LEANONLY), sess(BASE)
    ref_ankle, ref_both = sess(zero_shifts(DEPLOYED)), sess(zero_shifts(LEANONLY))
    refs = {"imu": [("leanonly_4623bc3d", lo)], "ankle": [("deployed_shifts_zeroed", ref_ankle)],
            "both": [("base_seepick61_bw-s3-wh2-skills", base), ("leanonly_shifts_zeroed", ref_both)]}
    data = logged_obs()
    run = lambda s, o: s.run(None, {"obs": o[None]})[0][0]  # noqa: E731
    report = dict(P0=p0, P1=p1, deployed=DEPLOYED, deployed_sha256=sha(DEPLOYED), n_ticks=len(data),
                  n_below_P0=sum(1 for d in data if d[0] < p0), n_above_P1=sum(1 for d in data if d[0] > p1),
                  candidates={})
    # sanity: does the rebuilt observation reproduce the logged action through the deployed file?
    rec = [float(np.abs(run(dep, o) - a).max()) for _, o, a in data]
    report["rebuilt_obs_vs_logged_action_max_abs"] = dict(median=round(float(np.median(rec)), 4),
                                                         p95=round(float(np.percentile(rec, 95)), 4),
                                                         max=round(max(rec), 4))
    ref_d = sess(DEPLOYED)
    D = onnx.load(DEPLOYED)
    io = lambda m: ([(i.name, [d.dim_value for d in i.type.tensor_type.shape.dim], i.type.tensor_type.elem_type)  # noqa: E731
                     for i in m.graph.input], [(o.name, [d.dim_value for d in o.type.tensor_type.shape.dim],
                                                o.type.tensor_type.elem_type) for o in m.graph.output])
    for tag, path in cands.items():
        s = sess(path)
        M = onnx.load(path)
        below = [float(np.abs(run(s, o) - run(ref_d, o)).max()) for ph, o, _ in data if ph < p0]
        above = {n: max(float(np.abs(run(s, o) - run(r, o)).max()) for ph, o, _ in data if ph > p1) for n, r in refs[tag]}
        mid = [(ph, float(np.abs(run(s, o) - run(ref_d, o)).max())) for ph, o, _ in data if p0 <= ph <= p1]
        # the action change the fade asks for once complete (ankles and every joint), on logged quiet ticks
        late = [run(s, o) - run(ref_d, o) for ph, o, _ in data if ph > p1]
        # synthetic sweep: phase 0..0.9 on one logged obs; k must be 1 below P0, 0 above P1, monotone between
        o0 = data[len(data) // 2][1].copy()
        sweep = []
        for ph in np.linspace(0.0, 0.9, 181):
            o = o0.copy()
            o[48], o[49] = math.cos(2 * math.pi * ph), math.sin(2 * math.pi * ph)
            sweep.append((round(float(ph), 3), float(np.abs(run(s, o) - run(ref_d, o)).max())))
        report["candidates"][tag] = dict(
            path=path, sha256=sha(path),
            a_below_P0_max_abs_vs_deployed=max(below), a_n=len(below),
            b_above_P1_max_abs=above, b_n=sum(1 for d in data if d[0] > p1),
            mid_window_max_abs_vs_deployed=round(max(d for _, d in mid), 4) if mid else None,
            above_P1_change_vs_deployed_mean_abs_per_joint=np.round(np.mean(np.abs(late), axis=0), 4).tolist(),
            sweep_nonzero_from_phase=next((ph for ph, d in sweep if d > 0), None),
            sweep_zero_below_P0=all(d == 0 for ph, d in sweep if ph < p0),
            c_io_equal=io(M) == io(D), io=io(M),
            c_metadata_keys_equal=sorted(p.key for p in M.metadata_props) == sorted(p.key for p in D.metadata_props),
            c_metadata_equal_except_source={p.key: p.value for p in M.metadata_props if p.key != "source"}
            == {p.key: p.value for p in D.metadata_props if p.key != "source"},
            opset=[(o.domain, o.version) for o in M.opset_import])
    with open(os.path.join(AN, "imufade_offline_check.json"), "w") as f:
        json.dump(report, f, indent=1)
    print(json.dumps({k: v for k, v in report.items() if k != "candidates"}, indent=1))
    for tag, c in report["candidates"].items():
        print(tag, c["sha256"][:8], "a", c["a_below_P0_max_abs_vs_deployed"], "n", c["a_n"], "b", c["b_above_P1_max_abs"],
              "n", c["b_n"], "mid", c["mid_window_max_abs_vs_deployed"], "sweep from", c["sweep_nonzero_from_phase"],
              "zero<P0", c["sweep_zero_below_P0"], "io", c["c_io_equal"], "meta", c["c_metadata_equal_except_source"])
        print("   change after P1 per joint", c["above_P1_change_vs_deployed_mean_abs_per_joint"])


if __name__ == "__main__":
    main()
