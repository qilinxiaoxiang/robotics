"""Multi-frame ball tracking for the near-ball code: tracking by detection with a constant-velocity Kalman filter.

Every camera frame gives the detector's answer: the ball's floor point in the foot frame (x forward, y left, m; the
frame of approach.py and seepick.py) or nothing. BallTrack keeps the state [x, y, vx, vy] with its covariance, takes a
sighting only when it fits the track (Mahalanobis gate), and when the ball is no longer seen it extrapolates where the
ball rolls to: the last velocity, slowed by a rolling deceleration until it stops (the speed never reverses), with an
uncertainty that grows with the time since the last sighting. search_hint() turns that into where to look.

The velocity a lost ball leaves with: a ball kicked from a stand is in a look-down picture (10 to 11 cm of floor) for
only 3 to 5 frames at the camera's 10 frames/s, and a filter that was holding a still ball follows the new speed late
(its low process noise keeps the still ball steady). When the ball is lost, the taken sightings of the last
FIT_WINDOW_S are therefore fitted again as "still, then rolling from one of the sightings on" (a change-point
least-squares fit, the model chosen by BIC over: still throughout, rolling throughout, still then rolling); the fitted
rolling segment, when chosen and at least FIT_MIN_ROLL sightings long, gives the leaving position and velocity. This is
the fixed-interval estimate of the same constant-velocity model restarted at the kick; otherwise the filter's state
is used.

What it cannot know:
  - The duck's own displacement during a move is not measured here. The track lives in the MOVING foot frame: while the
    duck steps, a still ball appears to move (the process noise covers the duck's own stepping), and an extrapolation
    made over a move is wrong by whatever the duck itself walked or turned in that time.
  - A ball in the picture for one or two frames gives no usable velocity; a ball that leaves faster than the gate
    allows is re-acquired only from two sightings that agree with each other (REACQ_*).
  - The rolling deceleration is one constant for the floor (DECEL_M_S2); carpet, a slope or a wall are not modelled.
  - The detector decides what is a ball; the gate only keeps a box far from the track (a foot, another object) from
    moving it while the ball is being seen. If the ball is gone and a foot box is seen twice, it is re-acquired.

Pure numpy. Time s, lengths m, angles rad.
"""
import math

import numpy as np

# --- the filter's constants -------------------------------------------------------------------------------------------
MEAS_SD_M = 0.01          # m: one sighting's floor-position noise (camera projection of a still ball, standing)
MEAS_SD_CUT_M = 0.03      # m: a box cut by a picture edge: its centre is guessed from a partial box
ACCEL_SD = 0.3            # m/s^2 per sqrt(s): white-acceleration process noise of the filter (follows a still ball and
#                           the duck's own stepping, about 0.1 m/s of foot-frame motion, with a quiet velocity; a kick
#                           is followed through the gate with the manoeuvre fit below, or re-acquired)
VEL0_SD = 0.5             # m/s: velocity uncertainty of a new track (seeded from one sighting, speed unknown)
GATE_D2 = 9.21            # Mahalanobis distance squared: chi-square 2 dof at 99 %; a sighting further than this is not taken
REACQ_S = 0.5             # s: two rejected sightings this close in time ...
REACQ_MAX_SPEED = 1.5     # m/s: ... that imply a speed under this re-seed the track (a kicked ball), but only while the
#                           track itself has taken no sighting since the first of them
REINIT_S = 1.0            # s: a sighting this long after the last taken one starts a new track (the old one is stale)
LOST_S = 0.3              # s: no taken sighting for this long: the ball is lost (three frames at 10 frames/s)
FIT_WINDOW_S = 1.0        # s: the taken sightings this far back from the last one are refitted when the ball is lost
FIT_MIN_ROLL = 3          # sightings: a fitted rolling segment shorter than this is not used (two points fit exactly)
DECEL_M_S2 = 0.3          # m/s^2: rolling deceleration of the ball on the floor (speed never reverses)
DECEL_SD_M_S2 = 0.15      # m/s^2: how uncertain that deceleration is (floor to floor)
FRAME_DRIFT_M_S = 0.03    # m/s: growth of the lost track's uncertainty for the foot frame's own unmeasured motion
MOVING_MIN_M_S = 0.05     # m/s: under this the ball counts as still; the hint then has no leaving bearing


def _f(dt):
    f = np.eye(4)
    f[0, 2] = f[1, 3] = dt
    return f


def _q(dt):
    """Process noise of the white-acceleration model over dt (per axis: [dt^3/3, dt^2/2; dt^2/2, dt] * ACCEL_SD^2)."""
    a = ACCEL_SD ** 2
    q = np.zeros((4, 4))
    for i, j in ((0, 2), (1, 3)):
        q[i, i] = a * dt ** 3 / 3.0
        q[i, j] = q[j, i] = a * dt ** 2 / 2.0
        q[j, j] = a * dt
    return q


H = np.array([[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0]])


def _wls(ts, zs, w, order):
    """Weighted least squares per axis of z = a (+ b t). Returns (coef 2 x order, cov order x order, sse)."""
    a = np.ones((len(ts), order))
    if order == 2:
        a[:, 1] = ts
    aw = a * w[:, None]
    cov = np.linalg.inv(a.T @ aw)
    coef = cov @ aw.T @ zs              # order x 2 (x and y share the weights)
    res = zs - a @ coef
    return coef.T, cov, float(np.sum(w[:, None] * res ** 2))


class BallTrack:
    """One ball's track in the foot frame. update() per camera frame, predict()/search_hint() at any time after."""

    def __init__(self):
        self.reset()

    def reset(self):
        """Forget the track (the ball was put somewhere else by a person)."""
        self.m = None            # state [x, y, vx, vy] at self.t
        self.P = None
        self.t = None            # time of the last taken sighting (the state's time)
        self.n_taken = 0         # sightings taken since the track was seeded
        self.n_rejected = 0
        self.misses = 0          # frames without a box since the last taken sighting
        self.cand = None         # (t, xy, sd) of the last rejected sighting, for re-acquisition
        self.hist = []           # (t, x, y, sd) of the taken sightings of this track (last FIT_WINDOW_S + one)
        self._fit = None         # (self.t, fit) cache of leave_fit()

    # --- updates ---------------------------------------------------------------------------------------------------
    def _seed(self, t, xy, sd, v=(0.0, 0.0), vel_sd=VEL0_SD):
        self.m = np.array([xy[0], xy[1], v[0], v[1]], float)
        self.P = np.diag([sd ** 2, sd ** 2, vel_sd ** 2, vel_sd ** 2])
        self.t, self.n_taken, self.misses, self.cand = float(t), 1, 0, None
        self.hist = [(float(t), float(xy[0]), float(xy[1]), float(sd))]

    def update(self, t, xy, cut=False):
        """One camera frame at time t (the frame's capture time when there was a box). xy: the ball's floor point
        (x, y) in the foot frame, or None when the detector gave no box. cut: the box touches a picture edge.
        Returns dict(taken, why, d2)."""
        if xy is None:
            if self.m is not None:
                self.misses += 1
            return dict(taken=False, why="no box", d2=None)
        t, z = float(t), np.array([float(xy[0]), float(xy[1])])
        sd = MEAS_SD_CUT_M if cut else MEAS_SD_M
        if self.m is None or t - self.t > REINIT_S:
            self._seed(t, z, sd)
            return dict(taken=True, why="new track", d2=None)
        dt = t - self.t
        if dt <= 0:
            return dict(taken=False, why="not newer than the track", d2=None)
        f = _f(dt)
        mp = f @ self.m
        pp = f @ self.P @ f.T + _q(dt)
        r = np.eye(2) * sd ** 2
        s = H @ pp @ H.T + r
        nu = z - H @ mp
        d2 = float(nu @ np.linalg.solve(s, nu))
        if d2 > GATE_D2:
            self.n_rejected += 1
            c = self.cand
            if c is not None and 0 < t - c[0] <= REACQ_S and c[0] > self.t:
                v = (z - c[1]) / (t - c[0])
                if float(np.hypot(*v)) <= REACQ_MAX_SPEED:
                    self._seed(t, z, sd, v=v, vel_sd=math.sqrt(2.0) * sd / (t - c[0]) + ACCEL_SD * math.sqrt(t - c[0]))
                    self.hist.insert(0, (c[0], float(c[1][0]), float(c[1][1]), c[2]))
                    self.n_taken = 2
                    return dict(taken=True, why="re-acquired from two sightings", d2=d2)
            self.cand = (t, z, sd)
            return dict(taken=False, why="outside the gate", d2=d2)
        k = pp @ H.T @ np.linalg.inv(s)
        self.m = mp + k @ nu
        self.P = (np.eye(4) - k @ H) @ pp
        self.P = (self.P + self.P.T) / 2.0
        self.t, self.misses, self.cand = t, 0, None
        self.n_taken += 1
        self.hist.append((t, float(z[0]), float(z[1]), sd))
        while len(self.hist) > 2 and self.hist[1][0] < t - FIT_WINDOW_S:
            self.hist.pop(0)
        return dict(taken=True, why="in the gate", d2=d2)

    # --- the leaving velocity --------------------------------------------------------------------------------------
    def leave_fit(self):
        """The change-point fit of the last FIT_WINDOW_S of taken sightings (module docstring): dict(model, m, P,
        n_roll, t_kick) with m = [x, y, vx, vy] at the last sighting, or None when there are too few sightings or the
        "still throughout" model wins."""
        if self._fit is not None and self._fit[0] == self.t:
            return self._fit[1]
        pts = [h for h in self.hist if h[0] >= self.t - FIT_WINDOW_S]
        out = None
        n = len(pts)
        if n >= FIT_MIN_ROLL:
            ts = np.array([p[0] for p in pts])
            zs = np.array([[p[1], p[2]] for p in pts])
            w = np.array([1.0 / p[3] ** 2 for p in pts])
            _, _, sse_still = _wls(ts, zs, w, 1)
            best = (sse_still + 2 * 2 * math.log(n), None)           # BIC: 2 parameters per axis x 2 axes
            for c in range(0, n - FIT_MIN_ROLL + 1):
                sse = 0.0
                k = 4
                if c > 0:
                    sse += _wls(ts[:c], zs[:c], w[:c], 1)[2]
                    k += 2
                sse += _wls(ts[c:] - ts[c:].mean(), zs[c:], w[c:], 2)[2]
                bic = sse + 2 * k * math.log(n)
                if bic < best[0]:
                    best = (bic, c)
            c = best[1]
            if c is not None:
                tm = float(ts[c:].mean())
                coef, cov, _ = _wls(ts[c:] - tm, zs[c:], w[c:], 2)
                d = float(ts[-1]) - tm
                p_mid, v_mid = coef[:, 0], coef[:, 1]
                s = float(np.hypot(*v_mid))
                u = v_mid / s if s > 1e-9 else np.zeros(2)
                dd = min(d, s / DECEL_M_S2) if d > 0 else d                 # the roll slowed after the segment's middle
                p = p_mid + v_mid * dd - 0.5 * DECEL_M_S2 * dd * abs(dd) * u
                v = v_mid - DECEL_M_S2 * dd * u if s > DECEL_M_S2 * dd else np.zeros(2)
                cpp = cov[0, 0] + 2 * cov[0, 1] * d + cov[1, 1] * d * d
                cpv = cov[0, 1] + cov[1, 1] * d
                pm = np.zeros((4, 4))
                for i, j in ((0, 2), (1, 3)):
                    pm[i, i], pm[i, j], pm[j, i], pm[j, j] = cpp, cpv, cpv, cov[1, 1]
                out = dict(model="still then rolling" if c > 0 else "rolling", m=np.array([p[0], p[1], v[0], v[1]]),
                           P=pm, n_roll=n - c, t_kick=float(ts[c]))
        self._fit = (self.t, out)
        return out

    def _leaving(self, t):
        """(m, P, source) the extrapolation starts from: the refit once the ball is lost, else the filter."""
        if self.lost(t):
            f = self.leave_fit()
            if f is not None:
                return f["m"], f["P"], "refit " + f["model"]
            if len(self.hist) >= FIT_MIN_ROLL:   # the refit found it still: the filter's position, no velocity
                m, P = self.m.copy(), self.P.copy()
                m[2:] = 0.0
                P[2:, :] = 0.0
                P[:, 2:] = 0.0
                return m, P, "refit still"
        return self.m, self.P, "filter"

    # --- reading the track -----------------------------------------------------------------------------------------
    @staticmethod
    def _speed_sd(m, P):
        v, pv = m[2:], P[2:, 2:]
        s = float(np.hypot(*v))
        if s < 1e-9:
            return math.sqrt(float(np.max(np.linalg.eigvalsh(pv))))
        u = v / s
        return math.sqrt(float(u @ pv @ u))

    def predict(self, t):
        """(x, y, sigma_m) of the ball at time t: from the last taken sighting, the leaving velocity slowed by
        DECEL_M_S2 until the ball stops, never reversing. sigma_m (1 sigma, the larger axis) grows with the velocity's
        uncertainty over the rolling time, the deceleration's uncertainty and FRAME_DRIFT_M_S per second since the
        sighting. None before the first sighting."""
        if self.m is None:
            return None
        m, P, _ = self._leaving(t)
        dt = max(0.0, float(t) - self.t)
        x, y, vx, vy = (float(v) for v in m)
        s = math.hypot(vx, vy)
        tau = min(dt, s / DECEL_M_S2) if s > 0 else 0.0          # rolling time until it stops
        travel = s * tau - 0.5 * DECEL_M_S2 * tau ** 2
        if s > 0:
            x, y = x + vx / s * travel, y + vy / s * travel
        # how long the ball may still be rolling: its speed plus two sigma, on the slowest floor
        tau_u = min(dt, (s + 2.0 * self._speed_sd(m, P)) / max(DECEL_M_S2 - DECEL_SD_M_S2, 1e-3))
        f = _f(tau_u)
        var = float(np.max(np.linalg.eigvalsh((f @ P @ f.T)[:2, :2])))
        var += (0.5 * DECEL_SD_M_S2 * tau ** 2) ** 2 + (FRAME_DRIFT_M_S * dt) ** 2
        return x, y, math.sqrt(var)

    def lost(self, t):
        return self.m is not None and float(t) - self.t > LOST_S

    def state(self):
        """The filter at its last taken sighting: dict(t, x, y, vx, vy, speed, speed_sd, pos_sd, n, rejected, misses),
        or None before the first sighting."""
        if self.m is None:
            return None
        x, y, vx, vy = (float(v) for v in self.m)
        return dict(t=self.t, x=round(x, 4), y=round(y, 4), vx=round(vx, 4), vy=round(vy, 4),
                    speed=round(math.hypot(vx, vy), 4), speed_sd=round(self._speed_sd(self.m, self.P), 4),
                    pos_sd=round(math.sqrt(float(np.max(np.linalg.eigvalsh(self.P[:2, :2])))), 4),
                    n=self.n_taken, rejected=self.n_rejected, misses=self.misses)

    def search_hint(self, t):
        """Where to look for the ball at time t, or None when there has never been a sighting:
        dict(x, y, sigma_m: the predicted point and its 1-sigma radius; bearing_rad, bearing_deg: the direction it was
        moving in when last seen, None for a ball slower than MOVING_MIN_M_S; last: [x, y] where it was last seen;
        speed_m_s and speed_sd: its speed then; since_s: seconds since that sighting; lost: since_s > LOST_S;
        n: sightings in the track; source: the filter or the refit of the lost ball's last sightings)."""
        if self.m is None:
            return None
        px, py, sig = self.predict(t)
        m, P, source = self._leaving(t)
        x, y, vx, vy = (float(v) for v in m)
        s = math.hypot(vx, vy)
        b = math.atan2(vy, vx) if s >= MOVING_MIN_M_S else None
        since = max(0.0, float(t) - self.t)
        return dict(x=round(px, 4), y=round(py, 4), sigma_m=round(sig, 4),
                    bearing_rad=None if b is None else round(b, 4),
                    bearing_deg=None if b is None else round(math.degrees(b), 1),
                    last=[round(x, 4), round(y, 4)], speed_m_s=round(s, 4), speed_sd=round(self._speed_sd(m, P), 4),
                    since_s=round(since, 3), lost=since > LOST_S, n=self.n_taken, source=source)
