# Ball fusion for the approach (2026-11-28)

Problem N (near-ball approach). `ball_fusion.py` tracks the ball's floor position in the foot frame. It is an EKF that fuses every motion source the robot has, each with the noise measured on the 2026-11-28 robot record, with the camera's ground-plane sightings. Running it on that record cuts the error of a blind move from 5.7 cm (approach.py's carry) to 1.9 cm. Across 0.5 to 2 s camera gaps without ball contact its mean error is 29 to 58 % of approach's. At the very next frame approach's heavy blend toward the newest sighting is slightly better on the mean (1.28 against 1.35 cm).

## Standard design and sources

These sources were cited from memory and were not re-fetched on 2026-11-28.

- **Egocentric ball filter.** The ball is tracked in the robot frame and moved by the robot's own odometry between sightings. This is the RoboCup humanoid practice (Rhoban team description papers; see `extensions/battery-walk-20261122/near-ball-20261128/LITERATURE.md`).
- **EKF target tracking.** The filter uses Mahalanobis gating and out-of-sequence measurements: a sighting stamped at frame capture is moved through the stored pose history. Sources are Bar-Shalom, Li and Kirubarajan, *Estimation with Applications to Tracking and Navigation*, and Thrun, Burgard and Fox, *Probabilistic Robotics*.
- **Legged-robot motion fusion.** IMU rotation, stance-foot leg kinematics as a velocity measurement, and zero-velocity updates follow Bloesch et al. 2012 (RSS, "State estimation for legged robots"), Pronto (Camurri et al. 2020, Frontiers) and the contact-aided invariant EKF (Hartley et al. 2020, IJRR). The fitted walk-command speed is the process prior here, because this duck's feet slip and the command response is slow.

## Each source and its measured noise

- **IMU heading.** It turns the ball by minus the yaw change. It holds 0.002 rad/s standing, 0.03 rad/s stepping, 3 % scale, and a 25 ms delay (`imu_added_delay_ms` 0 in CURRENT-STATE plus the pipeline). It agrees with the camera within 1.5 deg over moves (FINDINGS.md).
- **Walk command times speed.** The speed is u = c + e. c follows the fitted mean with a 0.4 s lag, which is the median first foot lift (n 16, 0.36 to 0.58 s). e is the move's own error, held as a 3 s Gauss-Markov bias while stepping, so the camera learns it; once the prior says standing it decays with the 0.4 s gait lag, so a move's error does not outlive the move. Fit (`fit_speed.py`, `speed_fit.json`):
  - Forward vx 0.25: 0.099 ± 0.049 m/s (n 3).
  - Back vx -0.4: -0.005 ± 0.015 m/s (n 7). Only 1 of 7 step backs moved.
  - Turn in place: 0.028 ± 0.015 m/s forward (n 2).
  - Sideways: 0.015 m/s sd.
  - These are averages over short near-ball moves (0.37 to 1.4 s), first foot lift included. The steady stepping speed of the same walking policy is about 0.14 m/s (0.13 to 0.15), and a whole 2.3 s burst averages 0.114 m/s (S3 runs of 2026-11-27, camera range before and after each burst). Both are in CURRENT-STATE `walk_speed_vx025` (updated 2026-11-28). approach.py's V_REAL 0.15 is the top of the steady range and overestimates short moves.
- **Accelerometer.** The raw BNO085 accel is rotated by its own quaternion and gravity is removed. Its 0.4 s horizontal spread is 0.02 to 0.03 m/s² standing and 1.9 m/s² stepping, which classifies still (<0.1) or stepping (>0.6). Three uses follow from that:
  - Zero-velocity updates while still (sd 0.005 m/s), applied only once the 0.4 s window has seen nothing but the current command. At a command start the window still holds the standstill before it: an update there pulled u below the command response, and the 3 s bias then carried the deficit past the end of the move (truth move k20: u -0.011 m/s, the ball drifted back 2 cm while standing).
  - The stall rule: a moving command with a still body for 0.8 s drops the speed prior to standing. A quarter of the command ticks were stalls.
  - Coast: stepping after the command ended.
  - Integrating the acceleration into velocity is weighted 0 (ACC_GAIN) by measured drift. Over 18 rest-to-rest moves it ended at 0.014 to 0.60 m/s (median 0.13, where it should be 0), and with gain 1 and a 0.1 to 0.5 s leak the truth error rose from 2.3 to 4.0 to 8.4 cm. Bias is an EMA learned during still spells; it is kept for a nonzero gain. No log field is missing: the brain log carries raw `acc` and `quat`, but the a1/a2 frame files do not.
- **Leg kinematics.** The lower sole is the stance foot (back-odom/odom.py rule) and the trunk displacement comes from DuckKin. It enters as a velocity measurement at 0.025 m/s, with information capped at one reading per second. Servo read drops (3.6 %, CURRENT-STATE) are held at the last value.
  - Verdict: usable for forward and turning moves. Per-move errors were 1.0 to 2.4 cm, and the legs are the best single translation source; they see the forward carry of a turn in place and the creep onset.
  - Unreliable for step backs. The legs read 0 to +3 cm forward when the body went back (the truth move k2 went 3.4 cm back), because the soles slide. Sole-slide term: under a backward command and for 1.5 s after it (the coast; e2ec a1 176.0 to 177.0 s read +3 cm/s forward) they get 0.05 m/s, not removed.
  - Stance-switch jumps. Per-tick leg speeds have a heavy tail (walking median 0.005, p99 0.26, p99.9 0.46 m/s; 0.5 % of ticks above 0.3 m/s, against a top body speed near 0.15 m/s). A reading above 0.3 m/s is dropped as an outlier (one of 0.85 m/s at a2 258.5 s had pulled the estimate 3 cm).
  - This corrects the earlier "0.6 vs 4.1 cm, unusable" reading, which came from step backs only.
- **Camera.** Range-bearing noise is range sd 0.005 + 0.5 deg × (h² + r²)/h, plus head-rate, walking and rocking terms, with large range sd for cut blobs. The 0.06 s frame lag is compensated through `t_frame` and the pose history. The gate is χ² 9.21; two agreeing gated sightings re-seed the track; 3 s without an accepted sighting starts a new one. The ball itself drifts 0.003 m/√s. Ball-contact term: when the body moves toward a ball at the toes (x -0.02 to 0.07 m, |y| < 0.05 m; a forward command, a coast, or a forward speed state above 0.02 m/s, and not still), the ball's sd grows at 0.43 m/s. That rate is the kick at e2ec a1 95.8 to 96.1 s, which rolled the ball 13 cm in 0.3 s. Without it the gate rejected the rolled ball. `static=True` turns drift and contact off for targets that cannot move.

## Ablation on the 2026-11-28 record

Replay at 50 Hz (`replay_fusion.py`, run on the Mac mini, output in `replay_fusion.json`; per-sample errors in `replay_fusion_samples.json`). Each step adds one source to the previous one.

**Truth moves.** These are the five moves whose translation the standing camera measured. Each is run blind with a leave-one-out speed prior. Mean error (median, p90):
- Heading only: 5.10 cm (3.8, 9.7).
- Plus command: 2.78 cm (2.9, 5.4).
- Plus accelerometer: 2.76 cm (2.9, 5.4).
- Plus legs: 1.86 cm (1.1, 3.7).
- approach.py's carry: 5.74 cm (6.0, 10.8).
- Every fusion variant covers 5 of 5 moves within 2 sd.

**Camera-gap hold-outs.** The sightings captured in the gap before sighting k are withheld and k is predicted. Moving windows only, previous sighting at most 1 s older. A sample is a contact sample when a sighting from the last one before the window through k puts the ball within 8 cm × 6 cm of the toes while the robot steps. There the ball may have been touched and rolled, which no robot motion source predicts.

Contact-free samples (n 28, 22, 20, 14 for next, 0.5, 1, 2 s). Mean / median in cm, for heading, +cmd, +acc and +legs, then approach:
- Next frame: 1.56/0.65, 1.45/0.69, 1.36/0.69, 1.35/0.60; approach 1.28/0.74.
- 0.5 s: 1.69/1.18, 0.98/0.76, 0.98/0.76, 0.88/0.61; approach 3.06/1.67.
- 1 s: 2.20/1.45, 1.08/1.09, 1.07/1.09, 1.05/0.91; approach 3.53/1.99.
- 2 s: 4.83/4.75, 2.11/1.80, 2.10/1.80, 2.18/2.21; approach 3.73/2.92.

All moving samples, contact included (n 33, 28, 25, 28):
- Next frame: 1.91/0.82, 1.80/0.84, 1.72/0.95, 1.71/0.94; approach 1.81/0.82.
- 0.5 s: 3.22/1.28, 2.54/1.09, 2.58/1.09, 2.56/0.87; approach 4.67/2.20.
- 1 s: 4.05/2.07, 2.93/1.37, 2.94/1.27, 3.11/1.11; approach 5.18/2.39.
- 2 s: 8.74/7.60, 6.54/3.51, 6.71/3.52, 7.02/3.66; approach 9.45/7.05.

2σ coverage is 0.81 to 0.87 for +cmd alone, against 0.89 to 0.95 for +acc and +legs.

**Where an added source still raises error.**
- Contact-free, 2 s gap, +acc to +legs: 2.10 to 2.18 cm mean and 1.80 to 2.21 cm median, over 14 samples from four windows. The rise comes from a1 k24 to k26 (95.4 to 95.6 s): the walk into the ball just before the kick, sightings at 9 to 10 cm from the toes. There the legs read 0.10 to 0.12 m/s while the cmd prior says 0.10. The same windows' k21 to k23 improve with the legs (1.15 to 0.53 cm). Raising LEG_SD to 0.035 left the 2 s residual (2.15/2.15) and raised the truth-move mean to 1.98, so 0.025 stays.
- Next frame, heading to +cmd median: 0.65 to 0.69 cm, below the walking camera's own 1.5 cm error.
- Contact samples (a1 95.8 to 96.1 s kick, a1 175.4 to 177.8 s and a2 155.5 to 158.3 s rolls after step backs into the ball) make every source look worse, because the ball moved. The contact term widens the filter there, so the gate accepts the rolled ball, but it cannot move the prediction.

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
bf.clear()                # drop the track; the next sighting seeds a new one
BallFusion(static=True)   # a target that cannot move (start spot, standing person): no drift, no kick term
```

Tests are in `test_ball_fusion.py` (9 pass). Run them from `guide/firmware/mac` with `~/.venvs/microduck-dyn/bin/python -m pytest -q ball-fusion-20261128/test_ball_fusion.py`. The replay input `data/ticks.npz` (git-ignored binary, 19467 ticks, sha256 f1cac426c2bc89d641f3b4cf5bf827fef0dfe11ea83de56651a57be02b85f7db) is cut by `extract_ticks.py` from `~/duck-logs/a7z-20261128/merged.npz` (sha256 24840fbc06906be33af8004c77bc75f2901de6c1ad04660c225c46adc18d9b22, the near-ball move-scatter merge of brain-tick slices copied off the A7Z). Rerunning it reproduces `ticks.npz` byte for byte.
