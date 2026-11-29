# R20 return leg: where the distance comes from

Problem: after the pick, the duck must get back to within about 25 cm of its start spot and face this round's caller.
Distance from walk command x step speed is rejected (Shawn 2026-11-28: a walking robot's step length varies and its
feet slip). IMU heading stays usable for turns. The robot: one head camera (U20CAM fisheye, 640 x 360 at 10 frames/s
from a7z_cam.py, joints of every frame in the brain log, camera delay 0 s against the log), a BNO085 at 50 Hz, an
A7Z whose CPU throttles to 416 MHz in the closed head and already carries the brain, the camera daemon, the black box
and a detector. Facts from `microduck-sim/CURRENT-STATE.json` (imu_rate_hz, camera_delay_vs_brain_log_s,
camera_floor_view_standing, a7z_closed_head_thermal_and_resets, a7z_background_processes).

## Standard routes

**Snapshot (visual) homing.** Store a view at the goal; later move so the current view matches it (Cartwright and
Collett 1983, J Comp Physiol A 151; Franz, Schoelkopf, Mallot and Buelthoff 1998, Biol Cybern 79; Moeller and Vardy
2006, Biol Cybern 95, matched-filter descent). Cheap (one stored image, one comparison per frame) and needs no map.
Weak points: the catchment area is set by scene depth, and plain image distance gives a direction but no metres.
Fit: good, if the comparison is done on the floor. With the joints of each frame the floor part of the picture can be
warped to a top view in metres (camera height and pose are known), so matching the stored floor patch gives the duck's
offset from the start in metres, not only "closer/farther". The duck returns facing the other way, so the stored
patch must be one it sees again on the way back: the floor at and just ahead of the start spot, which lies in front of
it for the last 0.3 to 0.8 m of the return.

**Visual teach and repeat** (Furgale and Barfoot 2010, J Field Robotics 27(5)). Record keyframes along the outbound
path, then repeat the path by matching them. Strong on long routes. Fit: poor here. The return runs the path in reverse,
so the outbound views (facing the ball) are not the views seen coming back (facing the start); the outbound head is
also owned by seepick (aimed at the ball). Its idea that is used: localise against stored keyframes, not a map.

**Monocular visual-inertial odometry** (VINS-Mono: Qin, Li and Shen 2018, IEEE T-RO 34(4); ORB-SLAM3 mono-inertial:
Campos et al. 2021, IEEE T-RO 37(6); OpenVINS: Geneva et al. 2020, ICRA). Metric 6-DoF pose from a camera and an IMU.
Fit: poor on the A7Z and doubtful streamed. They expect raw IMU at 100 to 400 Hz with hardware time stamps, a
calibrated camera-IMU extrinsic, global-shutter or rolling-shutter models, and a few Cortex-A76-class cores; the duck
has a fused 50 Hz quaternion, a head camera on a 3-joint neck (the camera-IMU extrinsic changes every frame), 10 frames/s
and a throttled CPU already near its limit. Streaming 10 frames/s to the Mac mini over Wi-Fi adds latency and a link
the duck must not depend on to stop. Scale initialisation also needs excitation the duck does not have in a straight
walk.

**Legged kinematic-inertial estimation** (Bloesch et al. 2012, RSS, "State estimation for legged robots: consistent
fusion of leg kinematics and IMU"; Hartley et al. 2020, IJRR 39(4), contact-aided invariant EKF). Velocity from the
stance foot through the joint encoders. Fit: not as the distance source. It needs contact detection and assumes the
stance foot does not slip; the duck's feet slip (Shawn's point), its servo reads drop about 4 % of ticks, and drift
grows with path length. Usable later as the prediction step of a filter, corrected by the camera.

**Ground-plane visual odometry** (Scaramuzza 2011, IJCV 95, 1-point RANSAC with a planar constraint; Honegger et al.
2013, ICRA, PX4Flow: metric optical flow from a down-looking camera and a known height). Metric motion from floor
features with the camera height known. Fit: good, and it shares the top-view warp with the homing above. Cost is one
warp and one feature match per frame.

## Chosen

No single source sets the position: the camera's fixes and floor odometry are measurements inside ball_fusion's
filter, which predicts between them with walk command x step speed, IMU heading and acceleration and leg kinematics,
each with its measured noise.

1. Caller in view: walk toward this round's caller seen by the person finder, range from the foot point on the floor
   (face size when the feet are cut off), stop at 0.4 m, centre on the face and hold the gaze.
2. Caller not in view: ground-plane snapshot homing. At `--mark-start` the duck stores top views of the floor at and
   ahead of the start spot (three head pitches). On the return it turns on IMU heading to the start bearing, walks in
   short bursts and after each burst registers its current floor top view against the stored ones (ORB + RANSAC rigid
   fit, rotation prior from the IMU); a fit gives its offset from the start in metres, and it walks the rest of the
   way on repeated fits. Between fits, floor VO on consecutive frames tracks the distance walked. The camera-measured
   start-to-ball vector of the first sighting is the first guess. No command x speed anywhere.
