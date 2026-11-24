"""Recorded frozen-policy screen for battery-walk stage P1 (no training): frozen policies on a body, 20 envs with
different random draws, robot conditions on, pushes off. Each env stands 10 s at a zero command, then walks 5 s at
vx 0.25 m/s (vy 0, wz 0). Counts falls (terminations other than time-out) per test and forward distance per env in the
walk (displacement along the env's heading at walk start, up to its fall).

Runs on the Mac mini CPU inside a team-repo tree (PYTHONPATH=src, cwd = repo root):
  python pack_frozen_screen.py --repo . --out DIR [--b2d-onnx PATH] [--n 20]
Writes DIR/frozen_screen.json and DIR/frozen_screen.txt (15 lines)."""
import argparse
import dataclasses
import importlib.util
import json
import math
import time
from pathlib import Path

import torch

PACK = "flightpack-v1-w918-20261124"
B2_PT = "cmu/whole/runtime-overlay/models-bw-s2c/checkpoints/bw-s2c-b2_model_4999.pt"
DT = 0.02
STAND_S, WALK_S, VX = 10.0, 5.0, 0.25
BODIES = [("current", "current", None), ("pack_full", PACK, None), ("pack_ramp0.5", PACK, 0.5)]


def load_sw(root: Path):
    spec = importlib.util.spec_from_file_location("sw", root / "cmu/finetune/kaggle/scratch_worker.py")
    sw = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(sw)
    return sw


def build_env(sw, model, ramp_fraction, n, seed):
    from mjlab.envs import ManagerBasedRlEnv
    from mjlab_microduck.tasks.cmu_asbuilt import apply_pack_options
    cfg = sw.make_env_cfg(model, conditions="robot")
    cfg.events.pop("push_robot", None)
    if ramp_fraction is not None:
        apply_pack_options(cfg, model, ramp_steps=1)
    cfg.episode_length_s = STAND_S + WALK_S + 10.0
    tw = cfg.commands["twist"]
    tw.resampling_time_range = (1e6, 1e6)
    tw.rel_standing_envs = 0.0
    if hasattr(tw, "rel_turn_in_place_envs"):
        tw.rel_turn_in_place_envs = 0.0
    if hasattr(tw, "heading_command"):
        tw.heading_command = False
        if hasattr(tw.ranges, "heading"):
            tw.ranges.heading = None
    for name in ("head_pose", "body_pose"):
        if name in cfg.commands:
            cfg.commands[name].resampling_time_range = (1e6, 1e6)
    cfg.scene.num_envs = n
    cfg.seed = seed
    env = ManagerBasedRlEnv(cfg=cfg, device="cpu")
    if ramp_fraction is not None:
        env.event_manager.get_term_cfg("pack_mass_ramp").func.fraction = lambda env_, s: ramp_fraction
    return env


def set_current_limit(env, amps):
    """Set the BAM firmware current limit (VoltageControlledActuator.max_current, bam/actuator.py:258-264) of every
    BAM actuator of the built env when amps is given; return what the built env holds afterwards, read back per
    actuator: max_current and the torque ceiling kt * max_current (N m)."""
    seen = []
    for act in env.scene["robot"].actuators:
        bm = getattr(act, "_bam_model", None)
        if bm is None:
            continue
        if amps is not None:
            bm.actuator.max_current = float(amps)
        mc = bm.actuator.max_current
        seen.append(dict(actuator=type(act).__name__, joints=len(getattr(act, "target_names", []) or []),
                         max_current_a=None if mc is None else float(mc), kt=float(bm.kt.value),
                         ceiling_nm=None if mc is None else round(float(bm.kt.value) * float(mc), 4)))
    assert seen, "no BAM actuator in the built env"
    return seen


def set_commands(env, vx):
    cm = env.command_manager
    t = cm.get_term("twist")
    t.vel_command_b[:] = 0.0
    t.vel_command_b[:, 0] = vx
    if hasattr(t, "is_standing_env"):
        t.is_standing_env[:] = False
    if hasattr(t, "vel_command_w"):
        t.vel_command_w[:] = t.vel_command_b
    for name in ("head_pose", "body_pose"):
        try:
            p = cm.get_term(name)
        except Exception:  # noqa: BLE001
            continue
        if hasattr(p, "_command"):
            p._command[:] = 0.0


def yaw_of(q):
    w, x, y, z = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    return torch.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def make_policy(sw, root, w, env, kind, onnx_path):
    if kind == "pt":
        from mjlab_microduck.tasks import MicroduckOnPolicyRunner
        agent = sw.make_agent_cfg("screen", 1, 1, 1)
        runner = MicroduckOnPolicyRunner(w, dataclasses.asdict(agent), None, "cpu")
        runner.load(str(root / B2_PT), map_location="cpu")
        pol = runner.get_inference_policy("cpu")
        return lambda obs: pol(obs)
    import numpy as np
    import onnxruntime as ort
    s = ort.InferenceSession(str(onnx_path), providers=["CPUExecutionProvider"])
    inp = s.get_inputs()[0]
    fixed1 = isinstance(inp.shape[0], int) and inp.shape[0] == 1

    def run(obs):
        x = (obs["actor"] if not torch.is_tensor(obs) else obs)
        x = x.detach().cpu().numpy().astype(np.float32)
        if fixed1:
            out = np.concatenate([s.run(None, {inp.name: x[i:i + 1]})[0] for i in range(x.shape[0])], 0)
        else:
            out = s.run(None, {inp.name: x})[0]
        return torch.from_numpy(out)
    return run


def onnx_shape(path):
    import onnxruntime as ort
    s = ort.InferenceSession(str(path), providers=["CPUExecutionProvider"])
    return [list(s.get_inputs()[0].shape), list(s.get_outputs()[0].shape)]


GROUPS = ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle")


def resolve_bodies(spec):
    """comma list of BODIES names, plus pack_rampF for any fixed fraction F of the pack (pack_ramp1 = the ramp event
    at fraction 1, kept apart from pack_full which has no ramp event)."""
    if not spec:
        return list(BODIES)
    out = []
    for name in spec.split(","):
        hit = [b for b in BODIES if b[0] == name]
        if hit:
            out += hit
        elif name.startswith("pack_ramp"):
            out.append((name, PACK, float(name[len("pack_ramp"):])))
        else:
            raise SystemExit(f"unknown body {name}")
    return out


class TorqueLog:
    """Torque read for one phase: per leg joint group, share of ticks with |actuator force| >= 0.95 of the actuator's
    forcerange in the built env model, share at or above each absolute threshold (N m), peak and the 95th/99th
    percentile of |force|, mean (target - actual) position error. Force is the actuator force after the last physics
    substep of each policy step. Only ticks of envs that have not fallen in the phase (the tick of a fall is left
    out)."""

    def __init__(self, env, a, thresholds=()):
        self.thresholds = [float(t) for t in thresholds]
        self.samples = {g: [] for g in GROUPS}
        import mujoco
        m = env.sim.mj_model
        names = [m.actuator(i).name for i in range(m.nu)]
        jn = list(a.joint_names)
        fr = getattr(env.sim.model, "actuator_forcerange", None)
        self.src = "env.sim.model.actuator_forcerange (built env, per env)" if fr is not None else \
            "env.sim.mj_model.actuator_forcerange"
        self.fr = (fr if fr is not None else torch.tensor(m.actuator_forcerange)).float()
        self.limited = [bool(m.actuator_forcelimited[i]) or m.actuator_forcerange[i, 1] > 0 for i in range(m.nu)]
        self.act = {g: [i for i, s in enumerate(names) if g in s] for g in GROUPS}
        self.jnt = {g: [i for i, s in enumerate(jn) if g in s] for g in GROUPS}
        self.names = names
        self.stat = {g: dict(sat=0, ticks=0, peak=0.0, err=0.0, err_n=0, lim=[]) for g in GROUPS}
        _ = mujoco

    def add(self, a, ok):
        f = a.data.actuator_force.abs()
        lim = self.fr[..., 1].abs()
        if lim.dim() == 1:
            lim = lim.unsqueeze(0).expand_as(f)
        err = (a.data.joint_pos_target - a.data.joint_pos)
        for g in GROUPS:
            ia, ij = self.act[g], self.jnt[g]
            if not ia or not ok.any():
                continue
            fa, la = f[ok][:, ia], lim[ok][:, ia]
            s = self.stat[g]
            s["sat"] += int((fa >= 0.95 * la).sum())
            self.samples[g].append(fa.flatten().float().cpu())
            s["ticks"] += fa.numel()
            s["peak"] = max(s["peak"], float(fa.max()))
            if not s["lim"]:
                s["lim"] = sorted({round(float(x), 3) for x in la[0]})
            e = err[ok][:, ij]
            s["err"] += float(e.sum())
            s["aerr"] = s.get("aerr", 0.0) + float(e.abs().sum())
            s["err_n"] += e.numel()

    def _extra(self, g):
        if not self.samples[g]:
            return dict(share_ge={f"{t:g}": None for t in self.thresholds}, p95_nm=None, p99_nm=None)
        x = torch.cat(self.samples[g])
        q = torch.quantile(x, torch.tensor([0.95, 0.99]))
        return dict(share_ge={f"{t:g}": round(float((x >= t).float().mean()), 4) for t in self.thresholds},
                    p95_nm=round(float(q[0]), 3), p99_nm=round(float(q[1]), 3))

    def result(self):
        return dict(limit_source=self.src, actuators=self.names, thresholds_nm=self.thresholds, groups={
            g: dict(limit_nm=s["lim"], sat_share=round(s["sat"] / max(1, s["ticks"]), 4), peak_nm=round(s["peak"], 3),
                    mean_pos_err_rad=round(s["err"] / max(1, s["err_n"]), 4),
                    mean_abs_pos_err_rad=round(s.get("aerr", 0.0) / max(1, s["err_n"]), 4), ticks=s["ticks"],
                    **self._extra(g))
            for g, s in self.stat.items()})


def cell(sw, root, policy, kind, onnx_path, body, model, ramp, n, seed, torque=False, thresholds=(), max_current=None):
    from mjlab.rl import RslRlVecEnvWrapper
    t0 = time.time()
    env = build_env(sw, model, ramp, n, seed)
    limit = set_current_limit(env, max_current)
    ceils = sorted({x["ceiling_nm"] for x in limit if x["ceiling_nm"] is not None})
    print(f"[ceiling] {policy} {body}: max_current {sorted({x['max_current_a'] for x in limit}, key=str)} A, "
          f"ceiling {ceils} N m (read back from the built env)", flush=True)
    thresholds = list(thresholds) + [round(0.95 * c, 4) for c in ceils if round(0.95 * c, 4) not in thresholds]
    agent = sw.make_agent_cfg("screen", 1, 1, 1)
    w = RslRlVecEnvWrapper(env, clip_actions=agent.clip_actions)
    pol = make_policy(sw, root, w, env, kind, onnx_path)
    a = env.scene["robot"]
    m = env.sim.model.body_mass
    masses = (m.sum(-1) * 1000).flatten().tolist() if m.dim() > 1 else [float(m.sum()) * 1000] * n
    set_commands(env, 0.0)
    obs = w.get_observations()
    n_stand, n_walk = int(round(STAND_S / DT)), int(round(WALK_S / DT))
    stand_fall_t = [None] * n
    walk_fall_t = [None] * n
    dist = [0.0] * n
    ts = TorqueLog(env, a, thresholds) if torque else None
    with torch.no_grad():
        for k in range(n_stand):
            set_commands(env, 0.0)
            obs, _, _, _ = w.step(pol(obs))
            term = env.termination_manager.terminated
            if ts is not None:
                ts.add(a, torch.tensor([stand_fall_t[i] is None for i in range(n)]) & ~term.cpu())
            for i in term.nonzero().flatten().tolist():
                if stand_fall_t[i] is None:
                    stand_fall_t[i] = round((k + 1) * DT, 2)
        p0 = a.data.root_link_pos_w[:, :2].clone()
        yaw0 = yaw_of(a.data.root_link_quat_w)
        fwd = torch.stack([torch.cos(yaw0), torch.sin(yaw0)], 1)
        last = p0.clone()
        tl = TorqueLog(env, a, thresholds) if torque else None
        for k in range(n_walk):
            set_commands(env, VX)
            prev = a.data.root_link_pos_w[:, :2].clone()
            obs, _, _, _ = w.step(pol(obs))
            term = env.termination_manager.terminated
            cur = a.data.root_link_pos_w[:, :2].clone()
            if tl is not None:
                alive = torch.tensor([walk_fall_t[i] is None for i in range(n)]) & ~term.cpu()
                tl.add(a, alive)
            for i in range(n):
                if walk_fall_t[i] is not None:
                    continue
                if bool(term[i]):
                    walk_fall_t[i] = round((k + 1) * DT, 2)
                    last[i] = prev[i]
                else:
                    last[i] = cur[i]
        d = ((last - p0) * fwd).sum(1)
        dist = [round(float(x), 3) for x in d]
    env.close()
    stand_falls = sum(t is not None for t in stand_fall_t)
    walk_falls = sum(t is not None for t in walk_fall_t)
    walk_ok = sum(1 for i in range(n) if walk_fall_t[i] is None and dist[i] >= 0.25)
    srt = sorted(dist)
    extra = dict(torque=tl.result(), torque_stand=ts.result()) if tl is not None else {}
    return dict(**extra, current_limit=limit, ceiling_nm=ceils, policy=policy, body=body, model=model,
                ramp_fraction=ramp, envs=n, seed=seed,
                mass_g_min=round(min(masses), 1), mass_g_max=round(max(masses), 1),
                stand_falls=stand_falls, stand_fall_times_s=stand_fall_t,
                walk_falls=walk_falls, walk_fall_times_s=walk_fall_t, walk_dist_m=dist,
                walk_dist_median_m=srt[n // 2], walk_upright_and_ge_0p25m=walk_ok,
                wall_s=round(time.time() - t0, 1))


HORIZON_S = 20.0


def probe_vx(env, asset_cfg=None):
    """incentive probe term: body-frame forward speed (m/s), scored by the reward manager on the reward's own tick"""
    return env.scene["robot"].data.root_link_lin_vel_b[:, 0]


P1_CMD = dict(heading_hold=1.0, heading_hold_gain=(3.0, 4.5), heading_hold_law="brain", heading_hold_trim=0.35,
              press_speed_share=0.5, press_speed=0.25)


CAND_WINDOW = 25  # ticks (0.5 s) of the candidate's sustained-progress gate
# gate modes of --gate-modes: the reward terms each wraps in mdp.upright_progress_gate (window 1.0 s, v_ref 0.10)
GATE_MODES = {"off": (), "on": ("upright",),
              "on4": ("upright", "track_angular_velocity", "pose", "head_pose_tracking")}
VALUE_OFFSETS_S = [0.5 * i for i in range(29)]  # first-episode value start offsets, 0 to 14 s
PROGRESS_WEIGHTS = (0, 2, 3, 4)  # W columns: reward at cmd_progress weight W = W0 reward + W x progress


def first_episode_value(r_dt, end, gamma, offsets):
    """r_dt [n, T] per-tick reward of each env's first episode (reward x dt), end [n] last tick of that episode
    (the falling tick or the time-out, inclusive). Per (env, offset tick s <= end): sum over t in s..end of
    gamma^(t - s) r_t (nothing after the end). Returns (mean over alive (env, offset) pairs, pair count)."""
    n, T = r_dt.shape
    ticks = torch.arange(T, device=r_dt.device)
    r = torch.where(ticks[None, :] <= end[:, None], r_dt, torch.zeros_like(r_dt))
    v = torch.zeros_like(r)
    nxt = torch.zeros(n, device=r.device)
    for t in range(T - 1, -1, -1):
        nxt = r[:, t] + gamma * nxt
        v[:, t] = nxt
    vals = []
    for s in offsets:
        if s >= T:
            continue
        ok = end >= s
        vals.append(v[ok, s])
    allv = torch.cat(vals) if vals else torch.zeros(0)
    return (float(allv.mean()) if allv.numel() else float("nan")), int(allv.numel())


def incentive(sw, root, specs, n, seed, fraction=None, device="cpu", fixed_cmd=None, gate="off"):
    """The P1 training env itself (pack body, robot conditions, P1's heading-hold and press flags, pushes and the
    env's own command sampling kept), built once per pack fraction (None = full pack; else the pack_mass_ramp term at
    that fixed fraction); for each policy one whole episode per env from a fresh reset. Per reward term: mean rate per
    second (the manager's unscaled raw*weight) over ticks of each env's first episode, over all such ticks and over
    ticks with a forward command (vx >= 0.15), and the whole first-episode return (sum of rate*dt). Also the raw
    command-progress value (mdp.cmd_progress, weight 1) on the same ticks: with frozen policies the term changes no
    action, so the reward at weight W is the W = 0 reward plus W times these numbers. specs: (name, path, zero_cmd);
    a zero_cmd policy sees a zero twist (obs 48:51) while the env keeps scoring its own commands. ONNX actors are
    loaded into the runner's actor (finetune_worker.load_walk61_into_actor, normalizer included); .pt through the
    runner. zero_cmd may instead be a number V: the actor sees twist (V, 0, 0) (a creep or lunge made from a walker).
    fixed_cmd V: the env's twist is held at (V, 0, 0) on every tick for every env (identical forward commands).
    Candidate reward (scored offline from the same ticks, no training): each tick's negative term contributions plus
    its positive contributions times g, g = mean of cmd_progress over the last CAND_WINDOW ticks of the episode on
    forward-command ticks (vx >= 0.15), g = 1 otherwise (standing credit kept at zero command)."""
    import dataclasses as _dc
    import sys as _sys
    from mjlab.envs import ManagerBasedRlEnv
    from mjlab.rl import MjlabOnPolicyRunner, RslRlVecEnvWrapper
    from mjlab.tasks.registry import load_runner_cls
    from mjlab_microduck.tasks import mdp
    from mjlab_microduck.tasks.cmu_asbuilt import apply_pack_options
    _sys.path.insert(0, str(root / "cmu/finetune/modal"))
    import finetune_worker as fw
    from mjlab.managers import RewardTermCfg
    from mjlab_microduck.tasks.cmu_asbuilt import apply_cmd_progress
    t0 = time.time()
    cfg = sw.make_env_cfg(PACK, conditions="robot", **P1_CMD)
    if fraction is not None:
        apply_pack_options(cfg, PACK, ramp_steps=1)
    # probes scored by the reward manager itself (same tick, same command and state as every other term); left out of
    # the reward sums below
    apply_cmd_progress(cfg, 1.0)
    cfg.rewards["probe_vx"] = RewardTermCfg(func=probe_vx, weight=1.0, params={})
    gate_rec = None
    gate = {True: "on", False: "off"}.get(gate, gate)
    if GATE_MODES[gate]:  # the training option itself (scratch_worker --upright-progress-gate / --progress-gate-terms,
        # defaults window 1.0 s, v_ref 0.10)
        from mjlab_microduck.tasks.cmu_asbuilt import apply_upright_progress_gate
        gate_rec = apply_upright_progress_gate(cfg, terms=GATE_MODES[gate])
    cfg.scene.num_envs = n
    cfg.seed = seed
    env = ManagerBasedRlEnv(cfg=cfg, device=device)
    if fraction is not None:
        env.event_manager.get_term_cfg("pack_mass_ramp").func.fraction = lambda env_, s: float(fraction)
    agent = sw.make_agent_cfg("screen", 1, 1, 1)
    gamma = float(agent.algorithm.gamma)  # the training runner's discount per policy step
    w = RslRlVecEnvWrapper(env, clip_actions=agent.clip_actions)
    runner = (load_runner_cls(sw.TASK) or MjlabOnPolicyRunner)(w, _dc.asdict(agent), None, device)
    rm = env.reward_manager
    all_names = list(rm.active_terms)
    i_prog, i_vx = all_names.index("cmd_progress"), all_names.index("probe_vx")
    keep = [i for i in range(len(all_names)) if i not in (i_prog, i_vx)]
    names = [all_names[i] for i in keep]
    dt = env.step_dt
    steps = int(round(cfg.episode_length_s / dt))
    steps_h = int(round(HORIZON_S / dt))
    rows = []
    for pname, path, zero_cmd in specs:
        t1 = time.time()
        if path.endswith(".pt"):
            runner.load(path, map_location=device)
        else:
            fw.load_walk61_into_actor(runner.alg.actor, path, 1.0)
        runner.alg.eval_mode()
        actor = runner.alg.actor
        env.common_step_counter = 6000 * 24  # curricula at the stage the P1 runs train at
        env.reset()
        obs = w.get_observations()
        masses = (env.sim.model.body_mass.sum(-1) * 1000).flatten()
        alive = torch.ones(n, dtype=torch.bool, device=device)
        sum_all = torch.zeros(len(names), device=device)
        sum_fwd = torch.zeros(len(names), device=device)
        prog_all = prog_fwd = 0.0
        n_all = n_fwd = 0
        ret = torch.zeros(n, device=device)
        prog_ret = torch.zeros(n, device=device)
        falls = 0
        falls_h = 0
        dist_fwd = 0.0
        travel = torch.zeros(n, device=device)
        ret_h = torch.zeros(n, device=device)
        prog_h = torch.zeros(n, device=device)
        cand_h = torch.zeros(n, device=device)
        buf = torch.zeros(n, CAND_WINDOW, device=device)
        nbuf = torch.zeros(n, device=device)
        ep_r = torch.zeros(n, steps, device=device)  # first episode per-tick total reward x dt (W 0)
        ep_p = torch.zeros(n, steps, device=device)  # first episode per-tick cmd_progress x dt
        ep_end = torch.full((n,), steps - 1, dtype=torch.long, device=device)  # last tick of the first episode
        ep_fell = torch.zeros(n, dtype=torch.bool, device=device)  # first episode ended by a fall (not a time-out)
        feed = None if zero_cmd is False or zero_cmd is None else (0.0 if zero_cmd is True else float(zero_cmd))
        c0 = env.command_manager.get_term("twist").command[0]  # obs twist slot against the env command, at reset
        obs_check = dict(obs=[round(float(obs["actor"][0, 48 + j]), 4) for j in range(3)],
                         env_cmd=[round(float(c0[j]), 4) for j in range(3)])
        with torch.no_grad():
            for k in range(max(steps, steps_h)):
                if fixed_cmd is not None:
                    set_commands(env, float(fixed_cmd))  # the command the reward of this step scores
                o = obs.clone()
                f_ = feed if feed is not None else (None if fixed_cmd is None else float(fixed_cmd))
                if f_ is not None:  # obs was computed before set_commands: write the twist slot directly
                    o["actor"][:, 48:51] = 0.0
                    o["actor"][:, 48] = f_
                vx = env.command_manager.get_term("twist").command[:, 0].clone()
                obs, rew, dones, extras = w.step(actor(o).to(device))
                rr = rm._step_reward.detach()
                r = rr[:, keep]
                pg = rr[:, i_prog]
                v = rr[:, i_vx]
                d = dones.to(device).bool()
                to = extras.get("time_outs", torch.zeros_like(d)).to(device).bool()
                buf = torch.roll(buf, 1, dims=1)
                buf[:, 0] = pg
                nbuf = (nbuf + 1).clamp(max=CAND_WINDOW)
                g = torch.where(vx >= 0.15, buf.sum(1) / CAND_WINDOW, torch.ones_like(pg))
                cand = r.clamp(max=0.0).sum(1) + r.clamp(min=0.0).sum(1) * g
                buf[d] = 0.0
                nbuf[d] = 0.0
                if k < steps_h:  # fixed horizon: every tick of every env, falls and resets included
                    ret_h += r.sum(1) * dt
                    prog_h += pg * dt
                    cand_h += cand * dt
                    falls_h += int((d & ~to).sum())
                if k >= steps:
                    continue
                m = alive.clone()
                fwd = m & (vx >= 0.15)
                sum_all += r[m].sum(0)
                sum_fwd += r[fwd].sum(0)
                prog_all += float(pg[m].sum())
                prog_fwd += float(pg[fwd].sum())
                n_all += int(m.sum())
                n_fwd += int(fwd.sum())
                ret[m] += r[m].sum(1) * dt
                prog_ret[m] += pg[m] * dt
                ep_r[m, k] = r[m].sum(1) * dt
                ep_p[m, k] = pg[m] * dt
                ep_end[m & d] = k
                ep_fell[m & d & ~to] = True
                dist_fwd += float(v[fwd].sum()) * dt
                travel[fwd] += v[fwd] * dt
                falls += int((d & ~to & alive).sum())
                alive &= ~d
        per_all = {nm: round(float(x) / max(1, n_all), 4) for nm, x in zip(names, sum_all)}
        per_fwd = {nm: round(float(x) / max(1, n_fwd), 4) for nm, x in zip(names, sum_fwd)}
        offs = [int(round(s_ / dt)) for s_ in VALUE_OFFSETS_S]
        v_r, n_pairs = first_episode_value(ep_r, ep_end, gamma, offs)
        v_p, _ = first_episode_value(ep_p, ep_end, gamma, offs)
        fe_value = {f"W{wt}": round(v_r + wt * v_p, 4) for wt in PROGRESS_WEIGHTS}
        # exact fall-cost term: mean over the same pairs of gamma^(end - s) for envs whose first episode ended in a
        # fall; the first-episode value with a one-off cost c per fall is value - c x this
        hit = torch.zeros_like(ep_r)
        hit[torch.arange(n, device=device)[ep_fell], ep_end[ep_fell]] = 1.0
        fall_disc, _ = first_episode_value(hit, ep_end, gamma, offs)
        first_fall_ticks = [int(x) if bool(f) else None for x, f in zip(ep_end.tolist(), ep_fell.tolist())]
        tag_ = "" if feed is None else (" zero-command" if feed == 0.0 else f" fed vx {feed:g}")
        row = dict(policy=pname + tag_, path=path, envs=n, seed=seed, fixed_cmd=fixed_cmd, actor_obs_twist_t0=obs_check,
                   gate_mode=gate, upright_gate=gate_rec,
                   first_episode_value=fe_value, first_episode_value_gamma=gamma,
                   first_episode_value_offsets_s=[VALUE_OFFSETS_S[0], VALUE_OFFSETS_S[-1], 0.5],
                   first_episode_value_pairs=n_pairs,
                   first_episode_fall_discount=round(fall_disc, 6), first_fall_ticks=first_fall_ticks,
                   first_episode_value_rule="per env, first episode only (to the first fall or the 20 s time-out, "
                                            "nothing after); per start offset every 0.5 s in 0..14 s at which the env "
                                            "is alive: sum gamma^(t-s) r_t dt to the episode end; mean over pairs",
                   candidate_horizon_return_mean=round(float(cand_h.mean()), 3), candidate_window_ticks=CAND_WINDOW,
                   pack_fraction=1.0 if fraction is None else float(fraction),
                   mass_g_mean=round(float(masses.mean()), 1), episode_s=cfg.episode_length_s,
                   falls_first_episode=falls, alive_share=round(n_all / (n * steps), 4),
                   fwd_tick_share=round(n_fwd / max(1, n_all), 4),
                   speed_during_fwd_mps=round(dist_fwd / max(1e-9, n_fwd * dt), 4),
                   reward_per_s_all=round(sum(per_all.values()), 4), reward_per_s_fwd=round(sum(per_fwd.values()), 4),
                   episode_return_mean=round(float(ret.mean()), 3),
                   progress_per_s_all=round(prog_all / max(1, n_all), 4),
                   progress_per_s_fwd=round(prog_fwd / max(1, n_fwd), 4),
                   progress_return_mean=round(float(prog_ret.mean()), 3),
                   horizon_s=HORIZON_S, horizon_return_mean=round(float(ret_h.mean()), 3),
                   horizon_progress_return_mean=round(float(prog_h.mean()), 3), horizon_falls=falls_h,
                   upright_travel_fwd_m_mean=round(float(travel.mean()), 3),
                   probes="cmd_progress and probe_vx scored by the reward manager (same tick as the reward)",
                   terms_per_s_all=per_all, terms_per_s_fwd=per_fwd, wall_s=round(time.time() - t1, 1))
        rows.append(row)
        print(json.dumps({k: v for k, v in row.items() if not isinstance(v, dict)}), flush=True)
    env.close()
    print(f"[incentive] fraction {fraction} done in {time.time() - t0:.0f} s", flush=True)
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--repo", default=".")
    ap.add_argument("--out", required=True)
    ap.add_argument("--b2d-onnx", default=None)
    ap.add_argument("--n", type=int, default=20)
    ap.add_argument("--seed", type=int, default=11)
    ap.add_argument("--policy", action="append", default=[],
                    help="NAME=PATH.onnx (repeatable): score these saves instead of the screen's two policies")
    ap.add_argument("--bodies", default=None, help="comma list of current,pack_full,pack_ramp0.5 (default all)")
    ap.add_argument("--tag", default=None, help="with --policy: write DIR/reads_<tag>.json (one JSON line per cell)")
    ap.add_argument("--incentive", action="store_true",
                    help="with --policy NAME[+zero]=PATH: per-term reward per second in the P1 training env at full "
                         "pack (one episode per env); +zero feeds the actor a zero twist")
    ap.add_argument("--pack-fractions", default=None,
                    help="with --incentive: comma list of fixed pack fractions (default: the full pack only)")
    ap.add_argument("--device", default="cpu", help="with --incentive: torch/warp device (cpu or cuda:0)")
    ap.add_argument("--torque", action="store_true",
                    help="with --policy: also log walk-phase actuator force saturation and position error per group; "
                         "a --policy path ending in .pt is run through the runner (bw-s2c-b2 checkpoint)")
    ap.add_argument("--torque-thresholds", default="0.538,0.6085",
                    help="with --torque: comma list of |force| thresholds in N m for the share-of-ticks columns "
                         "(default the real-robot 0.538 and 0.95 x the sim's 0.6405 current-limit ceiling)")
    ap.add_argument("--max-current", default=None,
                    help="with --policy: comma list of BAM current limits in A (e.g. 1.47,1.75); every cell runs at "
                         "each, same seeds; default: the actuator's own limit")
    ap.add_argument("--fixed-cmd", type=float, default=None,
                    help="with --incentive: hold the env's twist at (V, 0, 0) on every tick (identical forward "
                         "commands); fraction 1.0 then means pack_full (no ramp event)")
    ap.add_argument("--gate-modes", default="off",
                    help="with --incentive: comma list of off,on,on4: score each cell without the gate, with the "
                         "upright progress gate, or with the same gate on upright, track_angular_velocity, pose and "
                         "head_pose_tracking (cmu_asbuilt.apply_upright_progress_gate, the training option)")
    a = ap.parse_args()
    currents = [None] if not a.max_current else [float(x) for x in a.max_current.split(",")]
    thresholds = [float(x) for x in a.torque_thresholds.split(",") if x]
    root = Path(a.repo).resolve()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    sw = load_sw(root)
    body = sw.body_manifest(PACK)
    bodies = resolve_bodies(a.bodies)
    if a.incentive:
        specs = []
        for spec in a.policy:
            pname, path = spec.split("=", 1)
            if pname.endswith("+zero"):
                specs.append((pname[:-5], path, True))
            elif "+cmd" in pname:  # NAME+cmdV: the actor sees twist (V, 0, 0)
                base, v = pname.split("+cmd", 1)
                specs.append((base, path, float(v)))
            else:
                specs.append((pname, path, False))
        fracs = [None] if not a.pack_fractions else [float(x) for x in a.pack_fractions.split(",")]
        fracs = [None if f == 1.0 and a.fixed_cmd is not None else f for f in fracs]
        rows = []
        for fr in fracs:
          for gm in a.gate_modes.split(","):
            if gm not in GATE_MODES:
                raise SystemExit(f"--gate-modes: {gm!r} is not one of {sorted(GATE_MODES)}")
            rows += incentive(sw, root, specs, a.n, a.seed, fraction=fr, device=a.device, fixed_cmd=a.fixed_cmd,
                              gate=gm)
            (out / f"incentive_{a.tag or 'x'}.json").write_text("\n".join(json.dumps(r) for r in rows) + "\n")
        return
    if a.policy:
        rows = []
        for spec in a.policy:
            pname, path = spec.split("=", 1)
            kind = "pt" if path.endswith(".pt") else "onnx"
            shp = onnx_shape(path) if kind == "onnx" else None
            pb = bodies
            if "@" in pname:  # NAME@body1+body2: per-policy bodies
                pname, bl = pname.split("@", 1)
                pb = resolve_bodies(bl.replace("+", ","))
            for bname, model, ramp in pb:
                for amps in currents:
                    c = cell(sw, root, pname, kind, path, bname, model, ramp, a.n, a.seed, torque=a.torque,
                             thresholds=thresholds, max_current=amps)
                    c["max_current_set_a"] = amps
                    c["onnx"] = path
                    c["onnx_shape"] = shp
                    c["walk_speed_median_mps"] = round(c["walk_dist_median_m"] / WALK_S, 4)
                    c["pack_manifest_sha256"] = body["mass_manifest_sha256"]
                    rows.append(c)
                    print(json.dumps({k: v for k, v in c.items() if not isinstance(v, (list, dict))}), flush=True)
                    (out / f"reads_{a.tag or 'x'}.json").write_text("\n".join(json.dumps(r) for r in rows) + "\n")
        (out / f"reads_{a.tag or 'x'}.json").write_text("\n".join(json.dumps(r) for r in rows) + "\n")
        return
    policies = [("bw-s2c-b2", "pt", None)]
    notes = []
    if a.b2d_onnx and Path(a.b2d_onnx).is_file():
        shp = onnx_shape(a.b2d_onnx)
        notes.append(f"b2d_250 onnx {a.b2d_onnx} input {shp[0]} output {shp[1]}")
        policies.append(("b2d_250", "onnx", a.b2d_onnx))
    else:
        notes.append("b2d_250 onnx not given or missing: skipped")
    cells = []
    for pname, kind, path in policies:
        for bname, model, ramp in bodies:
            c = cell(sw, root, pname, kind, path, bname, model, ramp, a.n, a.seed)
            cells.append(c)
            print(json.dumps({k: v for k, v in c.items() if not isinstance(v, list)}), flush=True)
    full = next(c for c in cells if c["policy"] == "bw-s2c-b2" and c["body"] == "pack_full")
    skip = full["stand_falls"] == 0 and full["walk_upright_and_ge_0p25m"] == a.n
    rule = dict(rule="ramp skipped only if frozen b2 stands 10 s in 20 of 20 and walks >= 0.25 m in 5 s in 20 of 20 "
                     "without a fall at full load",
                b2_full_stand_ok=a.n - full["stand_falls"], b2_full_walk_ok=full["walk_upright_and_ge_0p25m"],
                met=skip, result="ramp skipped" if skip else "not met: ramp stays (--pack-ramp-iters 500)")
    rec = dict(date=time.strftime("%Y-%m-%d %H:%M:%S"), script="pack_frozen_screen.py", repo=str(root),
               pack_manifest=body, conditions="robot", pushes="off", stand_s=STAND_S, walk_s=WALK_S, walk_vx=VX,
               commands="twist fixed (resampling off, standing/turn envs off, heading off); head/body pose 0",
               fall="termination other than time-out", distance="displacement along heading at walk start, to fall",
               envs_note="one env per seed: 20 parallel envs, one cfg seed, each env its own random draws",
               notes=notes, cells=cells, ramp_rule=rule)
    (out / "frozen_screen.json").write_text(json.dumps(rec, indent=1))
    lines = [f"P1 frozen screen {rec['date']} (Mac mini CPU, {a.n} envs per cell, robot conditions, pushes off)",
             f"pack manifest {body['mass_manifest']} sha256 {body['mass_manifest_sha256'][:12]}",
             "test: stand 10 s at zero command, then walk 5 s at vx 0.25; fall = termination (not time-out)"]
    for c in cells:
        lines.append(f"{c['policy']:10s} {c['body']:13s} {c['mass_g_min']:.0f}-{c['mass_g_max']:.0f} g: stand falls "
                     f"{c['stand_falls']}/{c['envs']}, walk falls {c['walk_falls']}/{c['envs']}, walk median "
                     f"{c['walk_dist_median_m']:+.3f} m, upright and >=0.25 m {c['walk_upright_and_ge_0p25m']}/{c['envs']}")
    lines += notes
    lines.append(f"ramp rule: {rule['result']} (b2 full load: stood {rule['b2_full_stand_ok']}/{a.n}, "
                 f"walked {rule['b2_full_walk_ok']}/{a.n})")
    lines = lines[:15]
    (out / "frozen_screen.txt").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
