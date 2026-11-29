# Ball fusion for the approach (2026-11-28)

Problem N (near-ball approach). `ball_fusion.py` tracks the ball's floor position in the foot frame. It is an EKF that fuses every motion source the robot has, each with the noise measured on the 2026-11-28 robot record, with the camera's ground-plane sightings. Running it on that record cuts the error of a blind move from 5.7 cm (approach.py's carry) to 2.0 cm. Across 0.5 to 2 s camera gaps it cuts the median error by roughly half.

## Standard design and sources

These sources were cited from memory and were not re-fetched on 2026-11-28.

- **Egocentric ball filter.** The ball is tracked in the robot frame and moved by the robot's own odometry between sightings. This is the RoboCup humanoid practice (Rhoban team description papers; see `extensions/battery-walk-20261122/near-ball-20261128/LITERATURE.md`).
- **EKF target tracking.** The filter uses Mahalanobis gating and out-of-sequence measurements: a sighting stamped at frame capture is moved through the stored pose history. Sources are Bar-Shalom, Li and Kirubarajan, *Estimation with Applications to Tracking and Navigation*, and Thrun, Burgard and Fox, *Probabilistic Robotics*.
- **Legged-robot motion fusion.** IMU rotation, stance-foot leg kinematics as a velocity measurement, and zero-velocity updates follow Bloesch et al. 2012 (RSS, "State estimation for legged robots"), Pronto (Camurri et al. 2020, Frontiers) and the contact-aided invariant EKF (Hartley et al. 2020, IJRR). The fitted walk-command speed is the process prior here, because this duck's feet slip and the command response is slow.

## Each source and its measured noise

- **IMU heading.** It turns the ball by minus the yaw change. It holds 0.002 rad/s standing, 0.03 rad/s stepping, 3 % scale, and a 25 ms delay (`imu_added_delay_ms` 0 in CURRENT-STATE plus the pipeline). It agrees with the camera within 1.5 deg over moves (FINDINGS.md).
- **Walk command times speed.** The speed is u = c + e. c follows the fitted mean with a 0.4 s lag, which is the median first foot lift (n 16, 0.36 to 0.58 s). e is the move's own error, held as a 3 s Gauss-Markov bias, so the camera learns it. Fit (`fit_speed.py`, `speed_fit.json`):
  - Forward vx 0.25: 0.099 ± 0.049 m/s (n 3).
  - Back vx -0.4: -0.005 ± 0.015 m/s (n 7). Only 1 of 7 step backs moved.
  - Turn in place: 0.028 ± 0.015 m/s forward (n 2).
  - Sideways: 0.015 m/s sd.
  - CURRENT-STATE `walk_speed_vx025` (0.15, 2026-10-24) is stale. This fit replaces it for the 918 g body, and approach.py's V_REAL 0.15 overestimates.
- **Accelerometer.** The raw BNO085 accel is rotated by its own quaternion and gravity is removed. Its 0.4 s horizontal spread is 0.02 to 0.03 m/s² standing and 1.9 m/s² stepping, which classifies still (<0.1) or stepping (>0.6). Three uses follow from that:
  - Zero-velocity updates while still (sd 0.005 m/s).
  - The stall rule: a moving command with a still body for 0.8 s drops the speed prior to standing. A quarter of the command ticks were stalls.
  - Coast: stepping after the command ended.
  - Integrating the acceleration into velocity is weighted 0 (ACC_GAIN) by measured drift. Over 18 rest-to-rest moves it ended at 0.014 to 0.60 m/s (median 0.13, where it should be 0), and with gain 1 and a 0.1 to 0.5 s leak the truth error rose from 2.3 to 4.0 to 8.4 cm. Bias is an EMA learned during still spells; it is kept for a nonzero gain. No log field is missing: the brain log carries raw `acc` and `quat`, but the a1/a2 frame files do not.
- **Leg kinematics.** The lower sole is the stance foot (back-odom/odom.py rule) and the trunk displacement comes from DuckKin. It enters as a velocity measurement at 0.025 m/s, with information capped at one reading per second. Servo read drops (3.6 %, CURRENT-STATE) are held at the last value.
  - Verdict: usable for forward and turning moves. Per-move errors were 1.0 to 2.4 cm, and the legs are the best single translation source; they see the forward carry of a turn in place and the creep onset.
  - Unreliable for step backs. The legs read 0 to +3 cm forward when the body went back (the truth move k2 went 3.4 cm back), because the soles slide. Under a backward command they get 0.05 m/s, not removed.
  - This corrects the earlier "0.6 vs 4.1 cm, unusable" reading, which came from step backs only.
- **Camera.** Range-bearing noise is range sd 0.005 + 0.5 deg × (h² + r²)/h, plus head-rate, walking and rocking terms, with large range sd for cut blobs. The 0.06 s frame lag is compensated through `t_frame` and the pose history. The gate is χ² 9.21; two agreeing gated sightings re-seed the track; 3 s without an accepted sighting starts a new one. The ball itself drifts 0.003 m/√s. Kick inflation (0.1 m/s) applies only under a forward command or coast with the ball in front of the toes.

## Ablation on the 2026-11-28 record

Replay at 50 Hz (`replay_fusion.py`, run on the Mac mini, output in `replay_fusion.json` and `replay_fusion.out`).

**Truth moves.** These are the five moves whose translation the standing camera measured. Each is run blind, with a leave-one-out speed prior. Mean error, with p90 in brackets:
- Heading only: 5.1 cm (9.7).
- Plus command: 2.8 cm (5.4).
- Plus accelerometer: 2.9 cm (5.4). Move k20 rose from 0.5 to 1.1 cm.
- Plus legs: 2.0 cm (3.9).
- approach.py's carry: 5.7 cm (10.8).
- Every fusion variant covers 5 of 5 moves within 2 sd.

**Camera-gap hold-outs.** Sightings are withheld for the gap and the next one is predicted. These numbers count moving windows only, where the previous sighting was 1 s old or less. Median error, by gap (heading, +cmd, +acc, +legs, then approach):
- Next frame: 0.82, 0.95, 0.97, 0.95; approach 0.82 cm.
- 0.5 s: 1.28, 1.17, 0.99, 0.89; approach 2.20 cm.
- 1 s: 2.09, 1.27, 1.32, 1.17; approach 2.39 cm.
- 2 s: 7.6, 3.56, 3.74, 3.62; approach 7.05 cm.

Mean errors at 2 s: 8.7, 6.7, 6.7, 7.3; approach 9.5 cm. 2σ coverage is 0.89 to 0.91 for +acc and +legs, against 0.57 to 0.89 for +cmd alone.

Two residuals are still not monotone; neither is hidden:
- Adding the accelerometer raises one truth move (k20) by 0.6 cm.
- Adding the legs raises the 1 s and 2 s gap means (not the medians) by 0.1 to 0.5 cm.

Both come from windows where the ball was kicked or rolled (a1 around 84 s, a2 around 14 s) and from step backs with sole slide. The next noise-model fix is a slide term for the legs tied to commanded backward motion and a ball-contact term tied to the toe zone, checked against the same replay.

## Interface for approach.py

```python
from ball_fusion import BallFusion, LegOdometry, linear_accel_heading
bf = BallFusion()
legs = LegOdometry()
# per brain tick
bf.predict(t, imu_yaw, gyro=gyro, cmd=cmd,
           acc_h=linear_accel_heading(acc_raw, quat_raw, imu_yaw),
           odo_dxy=legs.step(q, gb, imu_yaw))
# per detection, stamped at frame capture
r = bf.update(t_frame, ball_xy_foot, quality)   # dict(accepted, d2, why)
x, y, cov = bf.estimate(t)
s = bf.status(t)          # sigma, age, blind, uncertain, stop_and_look, motion
bf.sigma_after(walk_s, cmd)   # predicted sd after walking blind; stop and look when too large
bf.reset(xy, cov)
BallFusion(static=True)   # a target that cannot move (start spot, standing person): no drift, no kick term
```

Tests are in `test_ball_fusion.py` (8 pass). Run them from `guide/firmware/mac` with `~/.venvs/microduck-dyn/bin/python -m pytest -q ball-fusion-20261128/test_ball_fusion.py`. The replay input `data/ticks.npz` is cut by `extract_ticks.py`.
