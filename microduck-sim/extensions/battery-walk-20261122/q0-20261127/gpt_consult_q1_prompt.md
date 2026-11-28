You are reviewing a training plan for a small bipedal robot (14 position-controlled hobby-class servos, 22 cm tall,
918 g, MuJoCo/mjlab PPO, 4096 envs, 50 Hz policy, measured action lag 35-45 ms). Be critical and specific. Answer in
at most 60 lines. Do not restate the problem.

Task: after a scripted approach stops with a 12 mm ball on the floor in front of the feet, a "pick" policy bends, closes
the beak on the ball, rises and hands back to the walking/standing policy.

What exists
- seepick61: a PPO policy (61 inputs incl. ball x, y in the foot frame from a simulated 10 fps camera with delay/dropout;
  14 joint outputs; scripted jaw on a 4 s phase clock). Trained on the previous body (about 840 g, centre of mass 7 mm
  further forward than now). On that body the real robot held the ball 3 times with the ball at x 0.087-0.100 m and
  closed on nothing 4 of 4 times at x 0.110-0.125. Its full checkpoint (actor, critic, optimizer) exists.
- The body changed (heavier battery on the back: 918 g, COM 7.2 mm further back in every pose). The older fixed-spot
  bend policy falls backward on the real robot at 0.8-0.9 s (2 of 2); in sim 30 of 32 at 0.94 s.
- A no-training replay in the deployed control loop (32 episodes per cell, same seeds), counting "held at the end and
  standing steady 5 s after hand-back":
    seepick61, old body, ball at trained spot: 21/32, 0 backward falls
    seepick61, old body, ball 2.5-6 cm further: 6/32
    seepick61, new body, no offset: 1/32, 13 backward + 9 sideways falls
    seepick61, new body, fixed IMU pitch trim 2/6/10/14 deg: 4/6/7/4 held; backward falls 7/10/5/2, forward 2/2/12/21
    seepick61, new body, fixed ankle lean +0.11 rad (hidden from the policy, IMU offset to match): held at hand-back 17,
      at the end 13, completed 9; backward falls 5, forward falls 5
- Known sim gap: the older bend policy's rise on the OLD body falls backward in sim (24/32) but the real robot did it
  10 of 10. Unexplained. The sim reproduces the new-body backward fall time and the near/far ordering above.
- Static kinematics: with feet still, the beak tip reaches a floor ball only in a strip about 3 cm long and under 3 cm to
  either side. The approach's real stop positions spread 3.6-6.3 cm in x and 9 cm in y (plus a removable 4 cm bias).
  The walking policy cannot do fine steps: smallest forward move 5-10 cm, coast after stop 1-7 cm, in-place turns
  overshoot by 8-24 deg. A teammate's separately trained "nudge" small-step policy failed on the real robot
  (7 cm travelled for a 2.5 cm target, falls).
- Earlier failures on this robot: unbounded fine-tunes of a walking policy under new conditions learned to stand still
  or jitter; a from-scratch bend on the new body became a squat (reward named only beak height) and struck the head;
  a walking fix that worked was "frozen base policy + learned correction capped at 0.30 rad per joint with an L1 cost,
  last layer initialised to zero, 1500 iterations".

Plan under review
A. Pick on the new body at the trained spot: arm 1 = frozen seepick61 + hidden ankle lean 0.11 + capped correction
   (0.30 rad, L1), arm 2 = fine-tune from the full checkpoint (critic warm-up 50 iterations with the actor frozen,
   lr 1e-4), both under the measured robot conditions (servo read drops 4 %, joint friction 1.0-1.5x, gyro noise
   proportional to leg speed, one-tick joint position lag, loop timing of the deployed controller), two seeds each,
   in-job stop on fall share and held rate, judged in the replay above; first save with no backward falls goes to a
   real-robot trial because no good bend exists on the new body to anchor the sim.
B. Positioning without a new skill first: remove the approach's stop bias, measure the stop spread on the robot, retry
   the approach when the standing measurement is outside the pick window. A trained small-step skill only if the
   retry rate is too high.

Questions
1. Arm 1 vs arm 2: which is more likely to transfer, and what would you change (cap size, which joints the correction
   may touch, whether the lean should be learned instead of fixed, a curriculum from the old body to the new one)?
2. The unexplained sim gap (old-body rise falls in sim, not on the robot): which 2-3 causes would you test first, and
   does it threaten plan A (training in a sim that is too tippy backward)?
3. Reward/termination pitfalls specific to this fine-tune: what degenerate behaviours should the incentive audit
   include besides "stand still" and "squat"?
4. Is B sound, or is there a better-established way to get centimetre positioning from a coarse walking policy
   (e.g. train the pick policy with feet free to shuffle, a learned stepping residual, visual servo of the stop)?
5. What is the smallest experiment that would falsify plan A before spending GPU hours?
