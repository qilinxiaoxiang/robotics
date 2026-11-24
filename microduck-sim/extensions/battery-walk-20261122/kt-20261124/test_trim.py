"""KT self-test (CPU, seconds). Run from the microduck_rl root:  python <this file> <kt-20261124 dir>
1. skill_yardstick.pitch_trim(obs, 6) equals Michael Lin's residual_model.pitch_trim_matrix(6) applied as obs @ M.T
   (his function is taken verbatim from ref/residual_model_pick-and-rise.py, git show origin/pick-and-rise 4f3e695f).
2. pitch_trim(obs, 0) returns obs itself (the default path is untouched).
3. skill_yardstick.load_policy on rcn030_w918.onnx equals onnxruntime on the same graph (when onnxruntime exists).
"""
import ast
import math
import sys
from pathlib import Path

import torch

KT = Path(sys.argv[1]).resolve()
sys.path.insert(0, str(Path("cmu/finetune/kaggle").resolve()))
import skill_yardstick as sy  # noqa: E402

src = (KT / "ref/residual_model_pick-and-rise.py").read_text()
fn = next(n for n in ast.parse(src).body if isinstance(n, ast.FunctionDef) and n.name == "pitch_trim_matrix")
ns = {"math": math, "torch": torch}
exec(compile(ast.Module(body=[fn], type_ignores=[]), "residual_model.py", "exec"), ns)
torch.manual_seed(0)
obs = torch.randn(64, 61)
ref = obs @ ns["pitch_trim_matrix"](6.0).T
mine = sy.pitch_trim(obs, 6.0)
d1 = float((ref - mine).abs().max())
print(f"trim 6: max |mine - Michael| = {d1:.3e}; slots 6: unchanged {bool(torch.equal(mine[:, 6:], obs[:, 6:]))}")
ok = d1 < 1e-6 and torch.equal(mine[:, 6:], obs[:, 6:])
for deg in (-4.0, 18.0):
    dd = float((obs @ ns["pitch_trim_matrix"](deg).T - sy.pitch_trim(obs, deg)).abs().max())
    print(f"trim {deg}: max diff {dd:.3e}")
    ok &= dd < 1e-6
same = sy.pitch_trim(obs, 0.0) is obs
print(f"trim 0 returns the input object: {same}")
ok &= same
onnx_path = KT / "models/rcn030_w918.onnx"
pol = sy.load_policy(str(onnx_path), "cpu")
print(f"rcn030 base trim {getattr(pol, 'base_trim_deg', None)} deg")
try:
    import onnxruntime as ort
    s = ort.InferenceSession(str(onnx_path))
    inp = s.get_inputs()[0]
    o32 = (torch.randn(16, 61) * 0.3).numpy().astype("float32")
    import numpy as np
    r = np.concatenate([s.run(None, {inp.name: o32[i:i + 1]})[0] for i in range(len(o32))])
    t = pol(torch.tensor(o32)).numpy()
    d3 = float(abs(r - t).max())
    print(f"rcn030 torch vs onnxruntime: input {inp.name} {inp.shape}, output {r.shape}, max diff {d3:.3e}")
    ok &= d3 < 1e-4 and r.shape[1] == 14
except ImportError:
    print("onnxruntime missing: rcn030 check skipped")
print("SELF-TEST", "PASS" if ok else "FAIL")
sys.exit(0 if ok else 1)
