"""Preflight, no training: arm B command law with the S1 seed 2 actor, CPU, 64 envs. Share of hold ticks at the clamp."""
import sys, json
from pathlib import Path
import numpy as np, torch, onnxruntime as ort
T = Path("/Users/xiangzheng/code/robotics/microduck-sim/microduck_rl")
sys.path.insert(0, str(T / "cmu/finetune/kaggle"))
import mjlab_microduck.tasks  # noqa
import scratch_worker as sw
from mjlab.envs import ManagerBasedRlEnv
n, steps = 64, int(sys.argv[1]) if len(sys.argv) > 1 else 400
cfg = sw.make_env_cfg("current", conditions="robot", heading_hold=1.0, heading_hold_gain=(3.0, 4.5),
                      heading_hold_law="brain", heading_hold_trim=0.35, press_speed_share=0.5)
cfg.scene.num_envs = n; cfg.seed = 1
env = ManagerBasedRlEnv(cfg=cfg, device="cpu")
sess = ort.InferenceSession(str(T / "cmu/finetune/kaggle/out/bw-s1-cur-s1/runs/bw-s1-cur-s2/model_3999.onnx"))
inp = sess.get_inputs()[0]
print("onnx input", inp.name, inp.shape)
term = env.command_manager.get_term("twist")
obs, _ = env.reset()
def act(o):
    x = o["actor"]
    x = x.numpy().astype(np.float32)
    if inp.shape[0] == 1:
        return torch.tensor(np.concatenate([sess.run(None, {inp.name: x[i:i+1]})[0] for i in range(n)]))
    return torch.tensor(sess.run(None, {inp.name: x})[0])
hold_ticks = clamp = 0; absw = []; resets = 0; first = []
for t in range(steps):
    obs, rew, term_, trunc, info = env.step(act(obs))
    resets += int((term_ | trunc).sum())
    h = term.is_heading_hold_env
    wz = term.vel_command_b[h, 2]
    hold_ticks += int(h.sum()); clamp += int((wz.abs() >= 1.0 - 1e-6).sum()); absw += wz.abs().tolist()
    new = h & (env.episode_length_buf == 0)
    first += (term.vel_command_b[new, 2] - term.heading_hold_trim[new]).abs().tolist()
print(json.dumps(dict(steps=steps, envs=n, resets=resets, hold_share=round(hold_ticks / (n * steps), 3),
      hold_clamp_share=round(clamp / max(hold_ticks, 1), 3), hold_abs_wz=round(float(np.mean(absw)), 3),
      wz_minus_trim_on_reset_tick_max=round(max(first), 5) if first else None, reset_ticks_seen=len(first))))
env.close()
