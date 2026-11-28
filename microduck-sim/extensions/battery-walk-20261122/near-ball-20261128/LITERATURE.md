# Near-ball phase: what published practice does

Literature pass, 2026-11-28. Scope: how small legged robots get to a precise pose next to a ball, and what that means for MicroDuck's last 20 cm (stop with a 15 mm ball 0 to 5 cm ahead of the toes, within about 3 cm sideways). The robot symptoms come from the brief for this pass, not from a fresh read of the robot logs. Claims carry a source; lines marked **Inference** are mine.

## Summary

- Nobody in the sources positions a small biped at a ball by double-integrating the IMU. The IMU gives orientation and heading. Position comes from step odometry (kinematics plus contact sensing), corrected by vision.
- The RoboCup kid-size champion (Rhoban) plans **footsteps toward a target pose with a tolerance of 0.05 m and 5 degrees**. It does not nudge velocity and look again. Close positioning was its hardest part, and it fixed that with a learned model of where steps actually land.
- Two RL papers say velocity-command walking is the wrong interface for stopping precisely. Velocity tracking "can accumulate positional error over time". Low-speed commands cause "stepping in place, overshoot, or unresponsiveness". Both use position or footstep commands instead.
- The standard velocity-task defaults explain several of the symptoms. legged_gym zeroes any command under 0.2 m/s. Open Duck Playground does not penalise lateral velocity error under 0.1 m/s. **Inference**: check whether the MicroDuck training inherited either.

## 1. RoboCup humanoid soccer: how teams line up on a ball

**Rhoban (Sigmaban, kid-size champion 2016 to 2019 and 2023)**
- Odometry is footstep kinematics plus foot pressure sensors, corrected by a learned linear model. Odometry "is firstly computed from a complete kinematics model of the robot integrating each footstep using foot pressure sensors and servos feedback position". A linear model then corrects in real time for "ground contact slippery and unknown mechanical backslash" (Rhoban 2017 TDP, sec. 3). Source: https://humanoid.robocup.org/qualification/2017/22ee18648e39f3f656609d932ab6ccaa70a66929/Rhoban_Fooball_Club_Humanoid_KidSize_regularanddrop_in_2017_TDP.pdf
- The ball is kept in an egocentric filter that odometry propagates. "The first filter maintain up to date the ball position with respect to the egocentric robot frame" (same TDP, sec. 3). **Inference**: this is how they keep the ball when it is out of view under the body. The filter carries the last sighting forward through the robot's own measured steps.
- Close positioning was the hard part. The far approach was fine, "but the robot often takes too mush time at close distance from the ball" (sic). The reason: "walk displacements are noisy due to the grass unevenness, potential balance perturbations and the robot's mechanical and control inaccuracies" (same TDP, sec. 4.1). The fix was an MDP planner over a step-displacement model "learned from an odometry calibration process".
- The 2023 walk engine plans footsteps with RL. Actions are step tuples (dx, dy, dtheta), and the parameters include "tolerances for reaching the target" (Rhoban 2023 champion paper, sec. 3.1). Odometry still comes from "pressure sensors and the robot kinematics model" (sec. 2.3). The camera pose comes from forward kinematics, and they adjusted the optical centre "to ensure proper positioning when the ball is close to the robot" (sec. 2.2). The only stability feedback is "a detection of the support using the pressure sensors of the feet" (sec. 3). Source: https://arxiv.org/pdf/2402.00612
- FootstepNet (Rhoban, RoboCup 2023) gives the numbers: reaching tolerances of 0.05 m and 5 degrees (sec. V-A1); maximum steps of 0.08 m forward and 0.03 m backward, ±0.04 m sideways and ±20 degrees (sec. V-A1); and replanning "periodically with an horizon of H=5 footsteps" (sec. V-D). An upstream strategy module picks the kick target. Source: https://arxiv.org/html/2403.12589v1
- Hofer and Rouxel (ICAPS 2017) treat "reach a desired kick position and orientation without colliding with the ball" as a control problem over a learned predictive walk model. The result beat the hand-tuned expert policy of the 2016 champion (abstract, via https://ojs.aaai.org/index.php/ICAPS/article/view/13861; the full text was blocked to automated fetch).

**NimbRo (Bonn)**: localization fuses vision with "dead-reckoning odometry data", and ball approach uses point-mass force-field trajectories (2014 team description, from the search snippet only). Source: https://www.ais.uni-bonn.de/~pallgeuer/papers/RoboCup_2014_teamdescription.pdf

**B-Human (NAO, SPL)**: the search found no B-Human text on approach accuracy; the 2013 team report is named as their reference. This is a gap. Source: https://b-human.de/downloads/publications/2015/CodeRelease2015.pdf

**Inference (question 1)**: the mature pattern has five parts:
- an omnidirectional step generator;
- a target pose behind the ball in the robot frame;
- an egocentric ball estimate, updated by vision and carried forward by step odometry;
- planning a few discrete steps into a tolerance box of about 5 cm and 5 degrees;
- calibrating step odometry against ground truth once.

None of the sources uses the IMU for translation.

## 2. RL with position goals instead of velocity commands

**Rudin et al. 2022 (ANYmal)**, https://arxiv.org/pdf/2209.12827
- Command: "the three-dimensional location of the target expressed in the base frame and the remaining time" (sec. II-A). There is no heading in this paper.
- Task reward: 1/(1+|x - x*|^2), paid only in the last Tr seconds of the episode; Tr = 1 s (sec. II-B, III). Why Tr matters: "Tr needs to be long enough to force the policy to stop at the target in a stable configuration". Otherwise the policy learns "to jump or lean towards the target at the last moment" (sec. I).
- Two shaping terms are needed:
  - an exploration bias toward the target, removed once the task reward reaches 50 %;
  - a stalling penalty when speed is under 0.1 m/s and the robot is more than 0.5 m from the target. Without it, PPO's discounting makes the policy "wait until the last moment when it suddenly runs fast" (sec. II-B4).
- Success radius: "within 0.5 m of the target" (sec. III). Real-robot limit: "A motion capture system was required to successfully deploy the climbing policy" (sec. III), and "the reliance on state estimation and perception has to be reduced" (sec. IV).

**ANYmal Parkour (Hoeller et al. 2024)**, https://arxiv.org/html/2306.14874
- This paper adds heading: "we add a heading target, specifying the yaw orientation the robot must adopt by the end" (sec. IV-B2). Position and heading rewards are active only when less than 1 s remains (Table S2).
- Success thresholds are 0.25 m and 0.5 rad (Table S1). On state estimation it warns: "prone to heavy drift due to high-impact forces" (sec. I).

**REFINE-DP (Booster T1, 2026)**, https://arxiv.org/pdf/2603.13707
- The authors say velocity-tracking objectives are built "for long-distance periodic walking rather than for the frequent start-stop transitions" (sec. III-A). They replace them with a foot-placement policy. Its command has three parts: a swing-foot flag, a countdown, and the target swing-foot pose (x, y, z, yaw) in the stance-foot frame (appendix A).
- Ablation (appendix B): "low-speed velocity commands can lead to stepping in place, overshoot, or unresponsiveness to small commands when a dead zone is used". With the same PD torso-position loop, the foot-placement policy had lower position and yaw error across 10 trials (Fig. 8; numbers only in the figure).

**DeepMind OP3 soccer (2023/24)**, https://arxiv.org/html/2304.13653v2
- Ball and robot positions came from motion capture: "obtained via a motion capture setup in the real environment". Velocities were "obtained via finite differentiation".
- The policy runs at 40 Hz, and the robot is 51 cm and 3.5 kg. The paper reports no ball-placement accuracy. **Inference**: it is no evidence for cm-level positioning without mocap.

**Booster T1 striker (2025)**, https://arxiv.org/html/2512.06571
- The ball comes from YOLO plus depth. Robot motion comes from a learned legged-inertial odometry (gravity, angular velocity, leg kinematics). Its error is 0.14 ± 0.09 m over four kick cycles (sec. IV-C).
- The approach is learned as velocity along the robot-to-ball vector, with a head-tracks-ball reward. The ball input is zeroed when out of view, and a 50-step history covers the gaps (sec. III).
- There is no explicit positioning reward. **Inference**: this odometry is 14 cm-class, too coarse on its own for a 3 cm box.

**Inference (question 2)**: published position-goal policies reach 0.25 to 0.5 m success radii, or better only with mocap. None reports cm-level stopping from onboard sensing. The design rules that carry over are: a target in the base frame, a remaining-time input, reward only in the final window, a stalling penalty and a heading target. The cm-precise examples are the footstep-command ones (REFINE-DP, Rhoban).

## 3. Low-speed tracking, standing and stepping in RL walking

**Open Duck Playground** (the policy MicroDuck derives from), https://github.com/apirrone/Open_Duck_Playground, files `playground/open_duck_mini_v2/joystick.py` and `playground/common/rewards.py`, read 2026-11-28:
- Command ranges: lin_vel_x [-0.15, 0.15], lin_vel_y [-0.2, 0.2], ang_vel_yaw [-1.0, 1.0]. Commands are sampled uniformly, all set to zero "With 10% chance", and resampled after 500 steps (10 s at 50 Hz).
- Tracking reward: exp(-err^2/0.01). The lateral error has a free band: `y_tol = 0.1`, so lateral velocity errors under 0.1 m/s cost nothing. The yaw rate is tracked from the gyro.
- `stand_still` cost (scale -0.2) applies only when the command norm is under 0.01. It penalises the deviation of joint pose and velocity from the default pose.
- **Inference**: the 0.1 m/s lateral free band allows up to about 4 cm of sideways drift per 0.4 s without penalty. Nothing in the reward measures position, so coasting after a stop and translation during a turn are unpenalised whenever the velocity error stays inside sigma.

**legged_gym defaults**, https://github.com/leggedrobotics/legged_gym/blob/master/legged_gym/envs/base/legged_robot.py:
- Line 351, commented "set small commands to zero": linear commands with norm at or under 0.2 m/s are zeroed.
- The default `heading_command = True` computes the yaw rate from a heading error, and the default `stand_still` scale is 0.
- **Inference**: a policy trained with that line has never seen a small nonzero command. That matches "only starts stepping at a large command". This needs checking in the MicroDuck training code.

**mjlab velocity task**, https://github.com/mujocolab/mjlab, `src/mjlab/tasks/velocity/velocity_env_cfg.py` and `mdp/`, read 2026-11-28:
- Commands: `rel_standing_envs=0.1`; `rel_heading_envs=0.3`, a heading-hold mode with `heading_control_stiffness=0.5`; optional world-frame envs whose "command direction stays fixed in the world".
- Rewards: `feet_slip` penalises foot xy velocity in contact, and `variable_posture` uses a tighter `std_standing` below the walking threshold.
- **Inference**: heading-hold training plus IMU yaw at deploy is the stock remedy for yaw drift during a commanded straight or backward walk.

**Disney bipedal character (2025)**, https://arxiv.org/html/2501.05204v1
- It uses separate standing and walking policies: "one perpetual policy for standing" and "one periodic policy for walking" (sec. V). Walk-to-stand is switched at a gait event: "the policy switch is delayed until the start of the next double support phase" (sec. VII-A).
- The first step is chosen by direction: "when turning left, we start the phase at a left step" (sec. VII-A). The policy runs at 50 Hz.
- The paper reports no stopping-distance or drift numbers.

**Inference**: Disney's precedent supports the owner's idea of a separate slow near-ball policy, but as a command-conditioned stepper, not a velocity walker with smaller numbers.

**Booster Gym, Berkeley Humanoid Lite, van Marum et al. (Digit standing and walking)**: the abstracts found say nothing on low-speed drift or turn-in-place translation. Gap: no source found that reports yaw drift when walking backward or translation during in-place turns. Sources: https://arxiv.org/html/2506.15132v1, https://arxiv.org/abs/2404.19173

## 4. Can the IMU alone measure 3 to 10 cm over 1 to 2 s?

- Gravity leak dominates. "A tilt error ε will cause a component of the acceleration due to gravity with magnitude g·sin(ε)" to stay in the horizontal channels. A 0.05 degree tilt error gives 7.7 m of drift after 30 s (Woodman, Cambridge TR-696, sec. 6, "Propagation of Errors"). Source: https://www.cl.cam.ac.uk/techreports/UCAM-CL-TR-696.pdf
- BNO080/085-family datasheet, Game Rotation Vector: dynamic non-heading (tilt) error 2.5 degrees, static 1.5 degrees, heading drift 0.5 degrees/min (BNO080 datasheet sec. 6, performance table). Source: https://cdn.sparkfun.com/assets/b/e/e/7/4/BNO080.pdf. The table is for the BNO080; **inference**: the BNO085 shares the SH-2 fusion.
- **Inference (calculation, s = ½·b·t²)**:
  - A 2.5 degree tilt error leaves 9.81·sin(2.5°) ≈ 0.43 m/s² in the horizontal channels: about 21 cm of error after 1 s and 86 cm after 2 s.
  - Even a 0.5 degree tilt error leaves about 0.086 m/s²: about 4 cm after 1 s and 17 cm after 2 s.

  Walking shakes the trunk, so the tilt error stays at walking-dynamic levels. The IMU alone cannot resolve 3 to 10 cm of translation. Over 2 s it can resolve heading: 0.5 degrees/min of drift is under 0.02 degrees.
- The ZUPT (zero-velocity update) fixes double integration only when the sensor itself is still. It comes from foot-mounted pedestrian tracking: Foxlin 2005 NavShoe, reviewed in Wahlström and Skog 2020, https://arxiv.org/abs/2008.09208. The review notes yaw stays unobservable under ZUPT. **Inference**: MicroDuck's IMU sits in the torso, which keeps moving during stance, so ZUPT does not apply except when the whole robot stands still.
- What legged robots use is leg kinematics plus contact, fused with the IMU. Bloesch et al. (RSS 2012) fuse leg kinematics and the IMU in an EKF, https://roboticsproceedings.org/rss08/p03.html. Without contact sensors, contact is learned from encoders and the IMU (Lin et al. CoRL 2021, https://arxiv.org/abs/2106.15713) or learned end to end. On humanoids, the Booster T1 legged-inertial odometry gives 0.14 ± 0.09 m over four kick cycles (above). Rhoban needs foot pressure sensors plus a learned correction.
- **Inference**: MicroDuck has no foot sensors. The usable self-motion signal is per-step kinematic displacement, with the stance foot taken from the gait phase or from servo load. It should be calibrated once against floor truth (the project's scan route or camera) and closed by the head camera on the ball.

## 5. Visual servoing for the last centimetres with one head camera

- The walking-humanoid servoing line (HRP-2, LAAS/AIST) found that gait sway disturbs a camera-driven velocity loop. Dune et al. (IROS 2010, DOI 10.1109/IROS.2010.5649126, "Cancelling the sway motion of dynamic walking in visual servoing") add a sway-aware law. Garcia et al. (IJRR 2015) put the visual error inside the walking MPC instead of feeding a velocity reference, https://homepages.laas.fr/ostasse/hugo/publication/journals/garcia-ijrr-2015/garcia-ijrr-2015.pdf. Both papers were blocked to automated fetch, so these details come from abstracts in search results.
- Teams handle a ball that leaves view under the body with memory, not live vision:
  - Rhoban propagates an egocentric ball filter with odometry (sec. 1).
  - The Booster striker feeds a 50-step history and zeroes the ball when unseen (sec. 2).
  - DeepMind's egocentric-vision soccer saw "object tracking and ball seeking" emerge from training. Source: https://arxiv.org/abs/2405.02425
- Rhoban corrected camera reprojection specifically for a close ball (sec. 1).
- Rate: the Booster ball input updates about every 0.1 s (10 Hz) under a 50 Hz policy (sec. 2). The Booster pipeline also rewards the head for tracking the ball.
- **Inference**: a 5 to 10 Hz ball fix, applied only at a stationary moment (between steps or at double support), avoids the sway problem. That makes the loop step-by-step: look while still, take one or two planned steps, look again. A continuous image-based servo while walking is not needed. Head pitch must keep the ball in view down to the 0 to 5 cm stop zone. If it cannot, the last 5 cm runs on the egocentric memory alone.

## What the mature practice says for this robot (inference)

**Route A: keep the velocity walker and close the loop at step level (RoboCup style)**
- How it works:
  - Heading is held by IMU yaw, using heading-hold commands.
  - Position comes from the camera ball fix while still, carried through 1 to 3 steps by a calibrated per-step displacement model ("this command for one step moves x cm").
  - The controller stops inside a box of about 5 cm and 5 degrees.
- Needs: a policy that answers small commands without a dead zone or coasting. A retrain with small commands sampled, no zeroing, heading-hold envs and a stand-still term may be needed. Also one calibration session of step displacement against floor truth.
- Ruled out if: at the slowest usable command, the logged per-step displacement spread (σ) or the yaw change per step is larger than the box. For example, σ over about 1.5 cm forward or 1.5 cm sideways, or a turn-in-place that moves the body more than 2 cm. Then no outer loop can settle inside 3 cm in a few steps.

**Route B: footstep-command policy for the near-ball phase (REFINE-DP, Rhoban FootstepNet)**
- How it works:
  - A new slow policy takes "next swing foot pose relative to the stance foot, plus a countdown".
  - A tiny planner turns the camera-measured ball pose into 1 to 5 footsteps.
  - Odometry is the commanded footsteps themselves, checked against kinematics.
  - Handover to the stand/pick posture happens at double support (Disney's switch rule).
- Needs: training, with step-level reference motions. The Open Duck reference generator is per-velocity, so it would need extending. Also contact timing from the phase, because there are no foot sensors. This is the route with the most direct published evidence of better position and yaw error than velocity tracking at start and stop.
- Ruled out if: a sim study on the current model shows foot-placement error per step above about 1 cm, or yaw error per step above about 3 degrees, at MicroDuck's step size. Or if the robot cannot hold the new stance long enough to bend.

**Route C: position-plus-heading-plus-time goal policy (Rudin / ANYmal Parkour)**
- How it works:
  - The policy observes the target (x, y, yaw) in the base frame and the time remaining.
  - The task reward applies only in the final Tr (≥ 1 s, so it must stand still at the end), with a stalling penalty and an exploration bias.
  - The target is updated from the camera ball fix and odometry.
- Needs: training, plus a reliable target estimate at policy rate.
- Published accuracy is 0.25 to 0.5 m success radii, and it is more prone to training instabilities (Rudin sec. IV). No source shows cm-level stops.
- Ruled out if: a sim run on the current model cannot reach a median final error under 2 cm and 5 degrees with standing still for Tr, before any robot test.

Order this suggests (inference): measure Route A's rule-out numbers from existing robot logs first. It needs no training, and the same numbers say whether Route B is needed. If A fails on per-step spread or turn translation, Route B has the strongest published support for precise start and stop. Route C has the weakest evidence at this scale.
