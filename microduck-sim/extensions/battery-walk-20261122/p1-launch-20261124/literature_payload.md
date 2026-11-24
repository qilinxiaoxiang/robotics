# Literature pass: RL locomotion under large payloads (2026-11-24, ~15 min, web only)

## Q1. How published works train under large payloads
- RMA, Kumar, Fu, Pathak, Malik, 2021, https://arxiv.org/html/2107.04034v1 . Payload randomized per episode over the whole range from the start, trained from scratch (PPO 15,000 iterations), adaptation module reads 0.5 s of history. Table I: payload training range 0 to 6 kg; A1 "weighs about 12 kg", so up to 50 % of body mass. History: last 50 steps, "corresponds to 0.5s".
- Dao, Green, Kim, Fern, Hurst, 2022, "Sim-to-Real Learning for Bipedal Locomotion Under Unsensed Dynamic Loads", https://arxiv.org/abs/2204.04340 . Cassie, LSTM policy ("LSTM neural network ... with two 128-dimensional recurrent hidden layers"), loads of 5 kg box and pole with "hanging 5 kg weights on each end" (fraction of Cassie mass is inference: about 15 to 30 % for ~31 kg Cassie, mass not stated in the pages read). Three recipes compared: per-load from scratch, per-load "bootstrapping from the base policy", and a general policy where each iteration's "50000 timesteps sampled are split evenly between each of the 5 models" (unloaded included). Bootstrapping worked "without catastrophic unlearning" and needed "on the order of 100 million less samples".
- Walk These Ways, Margolis & Agrawal, 2022, https://arxiv.org/html/2212.03238 , and Rapid Locomotion, Margolis et al., 2022, https://arxiv.org/html/2205.02824 . Go1/Mini Cheetah: Table "payload mass -1.0 kg to 3.0 kg" randomized per episode from scratch (about 25 % of a ~12 kg Go1, inference); WTW uses a 30-step observation history.
- legged_gym, Rudin et al. 2021, https://github.com/leggedrobotics/legged_gym (base config): `added_mass_range = [-1., 1.]`, `randomize_base_mass = False` by default. Small range only.
- Supernumerary-limb humanoid (arXiv 2512.00077, 2025): search snippet says payload mass "was gradually increased" in stages; full text not readable, gating rule not verified.
- HALO (arXiv 2603.15084, 2026), search snippet only: "excessive randomization typically leads to overly conservative behaviors" on heavy payloads. Not verified in full text.
- Finding: no source found that reaches 100 % of body mass. The standard recipe is per-episode randomization over the full range, from scratch, with history or memory; Dao shows bootstrapping from a walking policy also works when loads are mixed or trained with a walking reward that does not favour survival.

## Q2. Mechanisms against "stand still under a nonzero command"
- Dao 2022 observed the same drift: load policies were slower than the base policy; "We hypothesize that this is because of the termination conditions which greatly emphasizes staying alive over strictly following the speed command."
- Walk These Ways: when penalties dominate "the robot might abandon its task or choose an early termination"; fix: "we force the total reward to be a positive linear function of the task reward", r = r_task * exp(c_aux * r_aux), c_aux = 0.02. Standing earns ~0 task reward and therefore ~0 total.
- legged_gym defaults: `termination = -0.0` (no fall penalty), `only_positive_rewards = True # ... (avoids early termination problems)`, `tracking_sigma = 0.25 # tracking reward = exp(-error^2/sigma)`, `tracking_lin_vel = 1.0`, `feet_air_time = 1.0`, `stand_still = -0.` (stand_still penalizes motion at zero command only).
- Terrain curriculum demotes robots that do not move: `move_down = (distance < norm(commands)*max_episode_length_s*0.5) * ~move_up`, i.e. a robot that covers under half the commanded distance is pushed back to easier conditions.
- Rapid Locomotion: without a curriculum the policy ends "jittering in place"; Grid Adaptive curriculum fixes it (threshold value not in extracted text).

## Q3. Curriculum advanced by iteration count or by performance
- Performance, in the locomotion curricula read:
  - legged_gym terrain: `move_up = distance > self.terrain.env_length / 2` (per robot, per episode).
  - legged_gym command curriculum: expand range by 0.5 m/s if mean `tracking_lin_vel` per step "> 0.8 * self.reward_scales["tracking_lin_vel"]".
  - Walk These Ways: "the curriculum is updated if the episodic reward meets the thresholds given in Table 7" (0.8 lin vel, 0.7 yaw, 0.95 contact).
- Iteration count is used for reward-penalty weights, not task difficulty: RMA "exponentially increase these coefficients using a fixed curriculum", k_{t+1} = k_t^0.997.

## Q4. Continuing a trained policy onto a heavier body
- Dao 2022: bootstrapping from the unloaded policy kept or improved tracking vs scratch (Table III, e.g. Carry Pole pass rate .9834 bootstrap vs .9578 scratch); the general policy mixed unloaded and loaded models evenly each iteration. Learning rate and critic handling: not stated in pages read.
- PPF/PreCi, Digit humanoid, 2025, https://arxiv.org/html/2504.09833v2 : fine-tuning drifts from pre-trained behaviour; they add a regularizer toward a model-based controller (search summary, not read in full).
- Critic re-warm-up, learning-rate rules for load transfer: not found. Searches: "legged robot RL fine-tuning pretrained locomotion policy new dynamics catastrophic forgetting mix environments learning rate critic warm-up".

## Inference for our run (marked inference)
- Our ramp was advanced by iteration, not by tracking; our reward let standing beat walking with a 1-in-3 fall; the heavy-only end state dropped light/half-load environments that still walked. Each of these is the opposite of the read recipes.
