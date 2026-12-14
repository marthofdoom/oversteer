"""Forza Horizon through Countersteer's own chain (ffb_engine.ForzaRack): the parts that are not the chain.

Forza sends no tyre forces, so the front kingpin torque comes from Newton (analysis ~/.cache/ffb-fh6, capture
20261030-205514: 4 cars, 89,000 packets at ~60/s):

- front_lateral: Fy_f = m (b/L) (a_y + DI a rdot), the front axle's share of the lateral force plus the yaw
  acceleration's (a = L (1 - b/L), the CG-to-front-axle distance; DI 1.0, the whole rdot term). a_y is the lateral
  acceleration to the left (clipped to +-30), rdot the yaw acceleration (central difference of the yaw rate over the
  game's clock, clipped to +-15 rad/s^2). b/L is a prior per drivetrain (the weight on the front axle).
- kingpin: T = -(caster + tp(s)) Fy_f in front_torque's sign convention, caster 0.027 m, tp the pneumatic trail that
  fades with Forza's normalised combined slip s (the mean of the two fronts): tp(s) = 0.028 / (1 + (s / 1.4)^4).
- MassLearner: the car's mass from its own acceleration, per car ordinal, stored with ffb_carprops.STORE. Under power
  the wheels' force is P / v = m a + c0 + c2 v^2 (+ the engine's rotating inertia): with the clean samples (steady
  gear, no brake or clutch, little slip, on the springs, little lateral acceleration) the regression of P / v on a,
  after partialling out [1, v^2], gives m. Errors-in-variables: the geometric mean of the regression of y on a and
  of a on y.
- OutputFilter: Forza's packets come at the game's frame rate (a staircase at 60/s), the wheel plays every 1-2 ms. A
  critically damped second-order low-pass stepped every engine pass, its corner following the measured packet rate
  (a third of it, 15 to 60 Hz: 20 Hz at 60/s), then a slew limit proportional to the rate (0.15 of full scale per
  10 ms at 60/s). No extrapolation: it lags the packets by about a packet's interval and is smooth."""
import bisect
import collections
import math
import re

from . import ffb_carprops

G = 9.81
WHEELBASE = ffb_carprops.WHEELBASE       # m: ASSUMED (telemetry has none)
BL = {'fwd': 0.62, 'rwd': 0.53, 'awd': 0.58}     # b/L priors: the weight share on the front axle, by drivetrain
BL_DEFAULT = 0.58
DI = 1.0                                 # the yaw-acceleration term's weight
AY_MAX = 30.0                            # m/s^2
RDOT_MAX = 15.0                          # rad/s^2
CASTER = 0.027                           # m: the mechanical trail
# Newton's front force takes the tyres' side force as m (b/L) (a_y + DI a rdot), factor 1.0. ACR's tyres before the 2026-11-19 update gave the
# four tyres' side force over m a_y 0.69 + 0.23 mu (a loose-surface deficit: scripts/ffb-lateral-fit.py --until 20261105); since it they give
# 1.05 + 0.025 mu, flat in the grip (--since 20261119), the learnt moving mass brackets it at about 1.05 and the tyre loads' sum / g reads
# .93-1.01: no loose-surface deficit, so no grip-dependent factor.
TP0 = 0.042                              # m: the pneumatic trail at no slip (37 + 42 mm matched ACR once the wheel curve stopped over-delivering)
# The no-slip trail follows the grip (ACR's tyres since the game's 2026-11-19 tyre update: 40 mm at mu 1.34, 30 at .66; scripts/ffb_laws.json
# tp0 = 18.2 + 17.2 mu mm over the cars weighed equally (each stretch labelled by the car live at its time), mu the
# tyres' Fy/Fz top), mu from LimitGrip. TP0 stays the value until it has a limit sample.
TP0_FIT = (0.01817, 0.01721)            # m, m per unit of mu
TP_S_HALF = 0.7                          # normalised combined slip at which it has halved
TP_N = 4.0
# The pneumatic trail fades with the front AXLE's grip in use u = r / mu (r = Fy_f / Fz of the axle, mu its grip top) well before the slip
# peak, and past it with the slip over the peak slip x and, less, with u, as the two front tyres' summed Mz over their summed Fy does on ACR's
# tyres (the only game that sends them; scripts/ffb_laws.json 'axle' 'form' 'ux': per 60 s stretch, the median over the stretches of 7 drives
# of the game's update of 2026-11-19, each car weighing the same; the pre-update law is scripts/ffb_laws_pre_20261119.json, never pooled with
# it), over the no-slip line TP0_FIT. Before the peak the law is USE(u), past it AXLE_TP_PAST(u, x) (bilinear, held at the ends), a smoothstep
# weight of x over AXLE_X_BLEND between them (no step, no kink); never above USE(u). One function, axle_fade, for ForzaRack, RbrRack's trail
# and its aligning spring (the 1-D tables read as (x, y), held at the ends).
AXLE_TP_USE = ((0.0, 1.0), (0.25, 1.0), (0.575, 0.829), (0.725, 0.718), (0.85, 0.592), (0.95, 0.474))
AXLE_X_BLEND = (0.5, 0.7)
# Past the peak: rows (u, ((x, trail over the no-slip trail), ...)), ACR's (u, x) cells at their bin centres (u .65-.8 / .8-.9 / .9-1 / over 1;
# x .6-.8 / .8-1 / 1-1.3 / 1.3-1.7), a negative cell (ACR's: -0.06 at u .8-.9, x 1.3-1.7; -0.04..-0.09 past x 1.7) taken as 0 (only one published
# fit shows negative trail; no trail is resolved from zero), 0 from x 1.6. The cells over u 1 at x under 1 are not measured (the grip in use
# there is the over-1 tail of a slide): they repeat the u .9-1 row. Checked against published tyres: at the peak's grip use ACR's high-u cells
# keep 0.17 (u .9-1, at the spread's edge) and 0.13 (over 1) at x 1-1.3, against the 0.07-0.17 of a Magic Formula passenger tyre (MathWorks combinedslipwheelsti default
# 235/45R18: trail 0 at 7-8 deg, before the force's 8.7-9.1 deg peak; Pacejka, Tyre and Vehicle Dynamics ch. 3-4) and approaching Milliken's
# ~0 at the peak force (RCVD; Wikipedia "Pneumatic trail"); the lower-u cells (0.26-0.28: a slide met with grip to spare, gravel, transients) are
# ACR's own and above it. The pooled single curve of x (median over u, 0.225 at x 1.075) sat at the top of the high-u cells and below the low ones.
AXLE_TP_PAST = ((0.725, ((0.7, 0.602), (0.9, 0.441), (1.15, 0.283), (1.5, 0.049), (1.6, 0.0))),
                (0.85, ((0.7, 0.516), (0.9, 0.351), (1.15, 0.260), (1.5, 0.0), (1.6, 0.0))),
                (0.95, ((0.7, 0.390), (0.9, 0.263), (1.15, 0.174), (1.5, 0.0), (1.6, 0.0))),
                (1.05, ((0.7, 0.390), (0.9, 0.263), (1.15, 0.128), (1.5, 0.0), (1.6, 0.0))))
# the grip in use at the slip over the peak slip (the same stretches' median u by x): what the aligning spring's shape takes for u
AXLE_U_OF_X = ((0.0, 0.0), (0.1, 0.177), (0.3, 0.458), (0.5, 0.673), (0.7, 0.797), (0.9, 0.881), (1.15, 0.913), (1.65, 0.953))


def interp(table, x):
    """The piecewise-linear value of a ((x, y), ...) table at x, held at its ends."""
    if x <= table[0][0]:
        return table[0][1]
    for (x0, y0), (x1, y1) in zip(table, table[1:]):
        if x <= x1:
            return y0 + (y1 - y0) * (x - x0) / (x1 - x0)
    return table[-1][1]


def smoothstep(t):
    t = min(max(t, 0.0), 1.0)
    return t * t * (3.0 - 2.0 * t)


def power_index(sample):
    """The tune's PI from the packet's `car_class` ('class:5 pi:884 group:26'), None without one. A tune edit changes it."""
    m = re.search(r'\bpi:(\d+)', sample.car_class or '')
    return int(m.group(1)) if m else None


def finite(x):
    return x is not None and math.isfinite(x)


def trail_tp0(mu):
    """The pneumatic trail at no slip (m) at the grip mu (TP0_FIT, held in TP0_RANGE); TP0 without mu."""
    if not finite(mu):
        return TP0
    return min(max(TP0_FIT[0] + TP0_FIT[1] * mu, TP0_RANGE[0]), TP0_RANGE[1])


def trail(s, half=None, tp0=None):
    """The pneumatic trail (m) at the normalised slip s: tp0 (TP0 unless given) / (1 + (s / half)^TP_N), half TP_S_HALF unless given
    (read at the call, so a changed constant reaches it)."""
    return (TP0 if tp0 is None else tp0) / (1.0 + (abs(s) / (TP_S_HALF if half is None else half)) ** TP_N)


def front_share(drivetrain):
    """b/L, the weight share on the front axle, from the drivetrain."""
    return BL.get(drivetrain, BL_DEFAULT)


class GripScale:
    """The grip mu the car is being driven at: the p95 of 1 s maxima of |a_y| over the last WINDOW s, over g. None until HOLD s of
    maxima are held. Not fed under V_MIN; a gap over GAP s clears it."""

    WINDOW = 60.0                        # s
    HOLD = 20.0                          # s of maxima before mu() answers
    GAP = 2.0                            # s
    V_MIN = 8.0                          # m/s
    PCT = 95.0

    def __init__(self):
        self.reset()

    def reset(self):
        self._max = collections.deque()  # [second, max |a_y|], oldest first
        self._at = None

    def feed(self, t, ay, speed=None):
        if not (finite(t) and finite(ay)) or (speed is not None and (not finite(speed) or speed < self.V_MIN)):
            return
        if self._at is not None and (t - self._at > self.GAP or t < self._at):
            self._max.clear()
        self._at = t
        sec = math.floor(t)
        a = abs(ay)
        if self._max and self._max[-1][0] == sec:
            if a > self._max[-1][1]:
                self._max[-1][1] = a
        else:
            self._max.append([sec, a])
        while self._max and self._max[0][0] < sec - self.WINDOW:
            self._max.popleft()

    def mu(self):
        if len(self._max) < self.HOLD:
            return None
        v = sorted(m for _s, m in self._max)
        k = (len(v) - 1) * self.PCT / 100.0
        i = int(k)
        x = v[i] + (v[min(i + 1, len(v) - 1)] - v[i]) * (k - i)
        return x / G


# The grip in use against Forza's normalised front slip angle (mean |slip_angle| of the fronts: the axis LimitGrip reads it on; the replay
# tools take Forza's slip the same way), 1 at the top: the p80 of r = Fy_f / (m b/L g) over the stretch's top, median over 53 stretches of
# 4 FH drives (scripts/ffb-new-game.py --shape). It rises to its top at about 1.1 and holds 0.96-0.99 of it to 1.8: Newton's r follows the
# tyre. (Before 2026-11-16 it was read on the rack's kinematic slip, 0.2 rad per unit, and looked up on the normalised one.)
GRIP_USE = ((0.03, 0.1), (0.08, 0.22), (0.12, 0.33), (0.17, 0.41), (0.25, 0.56), (0.35, 0.7), (0.45, 0.8), (0.55, 0.86), (0.7, 0.94), (0.9, 0.99), (1.12, 1.0), (1.43, 0.99), (1.8, 0.96))


def grip_use(s):
    """u(s): GRIP_USE interpolated, held at its ends."""
    s = abs(s)
    if s <= GRIP_USE[0][0]:
        return GRIP_USE[0][1]
    for (s0, u0), (s1, u1) in zip(GRIP_USE, GRIP_USE[1:]):
        if s <= s1:
            return u0 + (u1 - u0) * (s - s0) / (s1 - s0)
    return GRIP_USE[-1][1]


class LimitGrip:
    """The grip mu (the top of the r = Fy_f / Fz envelope, as scripts/ffb_laws.py defines it) from every sample, not only the ones at the
    limit: r = |Fy_f| / (m b/L g) (Newton's force over the static front load) over the grip in use u(s) at the mean front |slip_angle|
    (grip_use), for s in SLIP, the car faster than V_MIN and u(s) at least U_MIN. mu is the PCT-th percentile of those readings over the
    last WINDOW s; held while they span under HOLD s; None until they first do."""

    SLIP = (0.3, 1.8)
    V_MIN = 8.0                          # m/s
    U_MIN = 0.5
    WINDOW = 10.0                        # s
    HOLD = 1.0                           # s
    PCT = 80.0                           # the law's grip top is the p80 envelope of r; the median of readings sat 16-28 % under the tops
    RANGE = (0.4, 1.8)

    def __init__(self):
        self.reset()

    TAU = 0.5                            # s: play() slews toward the reading with this time constant (no step when the window moves)
    BLEND_S = 2.0                        # s over which the fade comes in once there is a first reading (before it: no fade)

    def reset(self):
        self._buf = collections.deque()  # (t, reading), oldest first
        self._mu = None
        self._play = self._play_at = None
        self._blend = 0.0

    def feed(self, t, slip, speed, r):
        if not (finite(t) and finite(slip) and finite(speed) and finite(r)):
            return
        if self._buf and t <= self._buf[-1][0]:
            # (the force pass feeds it again on a clock read before the packet landed: a reading at or before the last
            # is dropped; only a clock that went back by more than a window starts it again)
            if t < self._buf[-1][0] - self.WINDOW:
                self._buf.clear()
            else:
                return
        u = grip_use(slip)
        if speed > self.V_MIN and self.SLIP[0] <= abs(slip) <= self.SLIP[1] and u >= self.U_MIN:
            self._buf.append((t, abs(r) / u))
        while self._buf and self._buf[0][0] < t - self.WINDOW:
            self._buf.popleft()
        if len(self._buf) > 1 and self._buf[-1][0] - self._buf[0][0] >= self.HOLD:
            v = sorted(x for _t, x in self._buf)
            k = (len(v) - 1) * self.PCT / 100.0
            i = int(k)
            top = v[i] + (v[min(i + 1, len(v) - 1)] - v[i]) * (k - i)
            self._mu = min(max(top, self.RANGE[0]), self.RANGE[1])

    def mu(self):
        return self._mu

    def play(self, t):
        """(mu, blend) the trail is read with at time t: the reading slewed (it starts at the first reading), and the weight 0..1 the fade has
        had since then, so the first reading does not drop the trail at once. (None, 0.0) before one."""
        if self._mu is None:
            return None, 0.0
        dt = 0.0 if self._play_at is None or not finite(t) else min(max(t - self._play_at, 0.0), 0.1)
        if finite(t):
            self._play_at = t
        self._play = self._mu if self._play is None else self._play + min(dt / self.TAU, 1.0) * (self._mu - self._play)
        self._blend = min(self._blend + dt / self.BLEND_S, 1.0)
        return self._play, self._blend


TP0_MU_RANGE = (0.659, 1.342)            # the grips the law was fitted over (scripts/ffb_laws.json mu_range): not extrapolated past them
TP0_RANGE = tuple(TP0_FIT[0] + TP0_FIT[1] * m for m in TP0_MU_RANGE)          # m: the law's trail there, 29.5-41.3 mm


def front_lateral(mass, bl, ay, rdot, wheelbase=WHEELBASE, di=DI, clip=True):
    """Fy_f (N, left positive): m (b/L) (a_y + di a rdot), a = wheelbase (1 - b/L); a_y and rdot clipped (`clip` False: as they are,
    for ImpactGate's test)."""
    if clip:
        ay = min(max(ay, -AY_MAX), AY_MAX)
        rdot = min(max(rdot, -RDOT_MAX), RDOT_MAX)
    return mass * bl * (ay + di * wheelbase * (1.0 - bl) * rdot)


# The front tyres' left-right longitudinal force difference under braking (Drive pull for a game that sends no tyre forces: RBR). Both fronts
# get the same brake command, so their forces differ only where the load saturates one: Fx_i = -min(c, mu Fz_i), the command c set so that
# the pair carries the front share of the braking force m |a_x| (water-filling). The front share is the front's share of the loads sent (the
# car's brake bias is not sent; a balanced brake lands on it at the limit: ACR's true front share 0.51-0.74 against this 0.54-0.71). The grip mu is
# the braking grip the car has shown: BRAKE_PULL_MU_SHARE of the p90 of its braking deceleration over g (the lateral grip the rack knows
# overshoots the tyre's longitudinal one by 10-50 % and cost the fit all of its r2). BRAKE_PULL_GAIN is the pooled best scale of the prediction
# on ACR's true Fx_FL - Fx_FR over braking, AMPLITUDE-MATCHED: the prediction's braking rms equals the true dFx rms (mean over cars 0.79, per car
# 0.47-1.25, scripts/ffb-pull-fit.py). Under 1 because the estimate's load split is noisy (load sensitivity: dFx follows the left-right load
# difference, and errors in it add rms); the least-squares shrink (0.6) is not the force's size. The friction circle (Fx_max = sqrt((mu Fz)^2 -
# Fy^2)) was tried: the scale stayed 0.54 and held r2 fell .48 -> .46.
BRAKE_PULL_GAIN = 0.8
BRAKE_PULL_MIN = 0.05                    # the pedal (0..1) over which the car is braking
BRAKE_PULL_AX = -1.0                     # m/s^2: and it is decelerating this much
BRAKE_PULL_MU0 = 0.9                     # the grip before enough braking has been seen
BRAKE_PULL_MU_SHARE = 0.9
BRAKE_PULL_MU_PCT = 90.0
BRAKE_PULL_MU_S = 120.0                  # s of braking decelerations the grip is read over
BRAKE_PULL_MU_N = 100                    # samples (of the ones kept, 20 Hz) before it counts
# Throttle side (torque steer from uneven drive force, FRONT-driven cars only): the front share of the drive force m (a_x + drag), shared by the
# same command and caps. NOT included: the half-shafts' angle (unequal lengths, joint angles: car geometry no game sends). Drag is the air's
# 1/2 rho CdA v^2 (CdA 0.65 m^2, an average road car) and the rolling resistance 0.012 m g, so the drive force is a_x alone plus them.
THROTTLE_PULL = False                    # OFF for every game, the code kept. An open differential gives both wheels the same torque, so the same drive
                                         # force and no pull: brake_split's "the heavier wheel drives more" holds only for a limited-slip or locked one,
                                         # and no game here sends the diff type (RBR's single wheels_speed cannot reveal it). Drive torque steer acts
                                         # through the kingpin offset at hub height, not the ground scrub the pull is played through, so a fitted gain
                                         # would hide the wrong lever; the half-shafts' angle part is impossible (no geometry). The gain below and
                                         # WHEEL_ROLL are left unfitted: the fit was ill-posed (a threshold where a cap binds).
THROTTLE_PULL_GAIN = 1.1                 # amplitude-matched on ACR's three all-wheel-drive cars at their true front share (0.71-1.66, scripts/ffb-pull-fit.py
                                         # --route throttle; true loads, r2 0.31-0.35 over all throttle samples, 0.09-0.49 near-straight): no front-driven car in ACR's captures
THROTTLE_PULL_MIN = 0.2                  # the throttle (0..1) over which the drive force counts
THROTTLE_PULL_AX = 0.3                   # m/s^2: and the car is accelerating this much
DRAG_CDA = 0.65 * 0.5 * 1.2              # N per (m/s)^2
ROLLING = 0.012                          # of the weight
BRAKE_PULL_MASS_TAU = 5.0                # s: the moving mass (sum of the loads / g), smoothed


def brake_split(total, cap_l, cap_r):
    """(f_l, f_r), the braking forces (N, positive) of two wheels with the same command and the caps `cap_l`, `cap_r`, carrying `total` together."""
    half = total / 2.0
    if cap_l < half:
        return cap_l, min(total - cap_l, cap_r)
    if cap_r < half:
        return min(total - cap_r, cap_l), cap_r
    return half, half


class BrakePull:
    """Fx_FL - Fx_FR (N) under braking from the pedal, the loads and the body's acceleration (the channels RBR sends); 0 off the brakes."""

    def __init__(self):
        self.brk = collections.deque()   # (t, deceleration / g) of braking samples, 20 Hz
        self._mu, self._mu_at = BRAKE_PULL_MU0, None
        self.mass = None                 # kg: sum of the loads / g, slowly smoothed
        self._at = None

    def mu(self):
        return self._mu

    def _learn(self, t, decel):
        if not self.brk or t - self.brk[-1][0] >= 0.05:
            self.brk.append((t, decel))
        while self.brk and t - self.brk[0][0] > BRAKE_PULL_MU_S:
            self.brk.popleft()
        if (self._mu_at is None or t - self._mu_at >= 1.0 or t < self._mu_at) and len(self.brk) >= BRAKE_PULL_MU_N:
            self._mu_at = t
            self._mu = BRAKE_PULL_MU_SHARE * _percentile_sorted(sorted(d for _t, d in self.brk), BRAKE_PULL_MU_PCT)

    def step(self, t, accel, speed, load, pedal, gain=BRAKE_PULL_GAIN, throttle=0.0, drive=0.0, tgain=THROTTLE_PULL_GAIN, learn=True):
        """The difference for one sample (None where an input is missing). `drive`: the share of the drive force the FRONT axle carries (1 for a
        front-driven car, 0 otherwise: no throttle side), `throttle` the pedal (0..1). `learn` False (an impact: the loads and the
        acceleration are not the tyres'): the mass and the grip keep their values."""
        if accel is None or len(accel) < 2 or load is None or len(load) < 4 or not all(finite(v) for v in (accel[0], accel[1], speed, pedal, *load[:4])):
            return None
        total = sum(load[:4])
        if total <= 0.0:
            return None
        dt = 0.0 if self._at is None else min(max(t - self._at, 0.0), 0.5)
        self._at = t
        k = 1.0 if self.mass is None else min(dt / BRAKE_PULL_MASS_TAU, 1.0)
        if learn or self.mass is None:
            self.mass = total / G if self.mass is None else self.mass + k * (total / G - self.mass)
        if speed < GripScale.V_MIN:
            return 0.0
        if THROTTLE_PULL and pedal < BRAKE_PULL_MIN and drive > 0.0 and finite(throttle) and throttle > THROTTLE_PULL_MIN and accel[0] > THROTTLE_PULL_AX:
            force = drive * (self.mass * accel[0] + DRAG_CDA * speed * speed + ROLLING * total)
            f_l, f_r = brake_split(force, self.mu() * max(load[0], 0.0), self.mu() * max(load[1], 0.0))
            return tgain * (f_l - f_r)        # the drive force is forward: Fx_FL - Fx_FR = f_l - f_r
        if pedal < BRAKE_PULL_MIN or accel[0] > BRAKE_PULL_AX:
            return 0.0
        if learn:
            self._learn(t, -accel[0] / G)
        share = (load[0] + load[1]) / total
        mu = self.mu()
        f_l, f_r = brake_split(share * self.mass * -accel[0], mu * max(load[0], 0.0), mu * max(load[1], 0.0))
        return gain * (f_r - f_l)             # Fx = -f, so Fx_FL - Fx_FR = f_r - f_l


# The four wheels' loads for a game that sends none (FH6): BrakePull's input, estimated from the car's mass, b/L, the body's acceleration and the
# suspension travel. The axle share moves with a_x by the height over the wheelbase (WHEEL_HL; ACR's true front axle load against a_x gave 0.04-0.22
# per car; the pull's r2 moves by .02 between 0 and .2, so the middle). The left-right difference of the FRONT axle (L - R, a_y > 0 = left force =
# the right wheel loaded) is the travel difference times a learnt spring rate: a_y alone predicts ACR's true difference with r2 0.05-0.79 (the
# transfer per kg and m/s^2 is 0.02-0.32 per car: roll stiffness, camber, aero), the travel difference 0.38-0.92. Without Fz to fit the rate on, it is
# fitted to the transfer a_y would make with the middle car (WHEEL_ROLL), over the cornering samples: the travel carries the car's own split
# and the bumps, the roll constant only its scale. Rear loads are the rest of the weight, evenly (the pull reads the axle share and the total only).
WHEEL_HL = 0.12                          # h / L, the front axle's load moving with a_x (m a_x h / L per m/s^2)
FH6_BRAKE_PULL = False                   # OFF, the code kept: held-out r2 0.13 on ACR (RBR's true loads 0.48) and a rim p99 of 0.006 Nm on the FH6 drive, below
                                         # what a G29 can resolve
WHEEL_PULL_GAIN = 0.6                    # FH6's brake pull: the least-squares scale of the estimated-load prediction on ACR (mean 0.58, 0.28-0.88). NOT the
                                         # amplitude match (1.6): at held r2 0.13 the match would play more noise than force
WHEEL_ROLL = 0.24                        # front transfer per kg and m/s^2 of a_y, the middle of ACR's cars (0.13-0.32; one 0.02, one 0.05 off it)
WHEEL_K_AY = 2.0                         # m/s^2: the rate is fitted on samples over this a_y
WHEEL_K_TAU = 60.0                       # s: the fit's memory (moments, exponentially weighted)
WHEEL_K_MIN = 5.0                        # s of cornering (weighted) before the rate counts
WHEEL_AY_MAX = 12.0                      # m/s^2: the a_y the fit and the fallback read at most


class WheelLoads:
    """[FL, FR, RL, RR] loads (N) from the mass, b/L, the acceleration and the front travel difference (None where an input is missing);
    `ds` (FL - FR travel, m, compression positive) is None when the game has none, then a_y's transfer stands in."""

    def __init__(self):
        self.sxy = self.sxx = self.sw = 0.0
        self._at = None

    def rate(self):
        """N per m of travel difference, None until the fit has enough."""
        if self.sw < WHEEL_K_MIN or self.sxx <= 0.0 or self.sxy <= 0.0:
            return None                  # (a spring rate is positive: a fit of the other sign is noise)
        return self.sxy / self.sxx

    def learn(self, t, accel, ds, mass, speed):
        """Feed one sample (the caller keeps impacts out): the moments of travel difference x the transfer a_y would make."""
        dt = 0.0 if self._at is None else min(max(t - self._at, 0.0), 0.5)
        self._at = t
        decay = math.exp(-dt / WHEEL_K_TAU)
        self.sxy, self.sxx, self.sw = self.sxy * decay, self.sxx * decay, self.sw * decay
        if finite(ds) and abs(accel[1]) > WHEEL_K_AY and speed > GripScale.V_MIN:
            ay = min(max(accel[1], -WHEEL_AY_MAX), WHEEL_AY_MAX)
            self.sxy += dt * ds * (-WHEEL_ROLL * mass * ay)
            self.sxx += dt * ds * ds
            self.sw += dt

    def step(self, accel, ds, mass, bl):
        if accel is None or len(accel) < 2 or not (finite(accel[0]) and finite(accel[1]) and finite(mass) and mass > 0.0):
            return None
        front = min(max(mass * (G * bl - accel[0] * WHEEL_HL), 0.1 * mass * G), 0.9 * mass * G)
        k = self.rate() if finite(ds) else None
        if k is not None:
            diff = k * ds
        else:
            diff = -WHEEL_ROLL * mass * min(max(accel[1], -WHEEL_AY_MAX), WHEEL_AY_MAX)
        diff = min(max(diff, -front), front)
        rear = 0.5 * (mass * G - front)
        return ((front + diff) / 2.0, (front - diff) / 2.0, rear, rear)


RELAX_LENGTH = 0.4                       # m: a car tyre's lateral relaxation length sigma (Pacejka, Tyre and Vehicle Dynamics: about 0.2-0.7 m; not in the
                                         # repo's data, taken as the middle): its force follows the slip and the load with the lag sigma / V
RELAX_V_MIN = 4.0                        # m/s: under it the lag is held at sigma / V_MIN (0.1 s)


def relaxation_s(speed):
    """The tyre's force lag sigma / V (s), V at least RELAX_V_MIN."""
    return RELAX_LENGTH / max(speed if finite(speed) else 0.0, RELAX_V_MIN)


LOAD_TAU_MAX = 0.020                     # s: the most lag the load's relaxation (LoadRelax) puts on a force, at any speed


def load_relaxation_s(speed):
    """The lag (s) of a tyre force behind its load: the rolling tyre's sigma / V (relaxation_s) where that is under LOAD_TAU_MAX, LOAD_TAU_MAX
    below. Relaxation is a distance, so the lag in time grows as the car slows (100 ms at 4 m/s), but that is the rolling tyre's limit: at a walking
    pace the force follows the load with the carcass's own response (the stationary end of Pacejka's stretched-string model, a time constant of
    the order of the damping over the stiffness, 10-20 ms), not with ever more lag. At speed nothing changes (13 ms at 30 m/s, 20 from 20 m/s
    down); what the cap takes out is the lag that delayed a brake dive or a landing at hairpin speeds by up to 230 ms (90 %). Jitter at the
    road mesh's 600 Hz and wheel hop's 15-25 Hz is still taken out by 20 ms (a 8 Hz first-order corner)."""
    return min(relaxation_s(speed), LOAD_TAU_MAX)


class LoadRelax:
    """The front tyres' forces with the load through the relaxation lag. ACR's Fy, Fx and Mz follow the contact load at once, so wheel hop and
    road-mesh jitter (0, 5118, 10849, 3836 N in consecutive packets on rough gravel, with the suspension travel smooth) reach the rim as one-sample
    spikes; a real tyre's force builds over its relaxation length. Per wheel the instantaneous force over the load is kept (the slip-driven part,
    which the game's own tyre model already relaxes, passes in the same sample) and multiplied by the load through a first-order lag
    (tau = load_relaxation_s: sigma / V, at most LOAD_TAU_MAX). The ratios are capped (no tyre makes more than RATIO_CAP of its load in Fy or Fx, nor MZ_CAP m of arm in Mz: ACR's p99.9
    are 1.5, 1.4 and 0.038) and, with the load under HOP_N (hop or airborne), held at the last valid one so the lagged load carries the force down."""

    RATIO_CAP = 2.0                      # |Fy / Fz|, |Fx / Fz|
    MZ_CAP = 0.1                         # m: |Mz / Fz|
    HOP_N = 100.0                        # N: under it the ratios are not read
    GAP = 0.1                            # s without a sample: the lag starts again

    def __init__(self):
        self.reset()

    def reset(self):
        self._t = None
        self._lag = [None, None]
        self._ratio = [(0.0, 0.0, 0.0), (0.0, 0.0, 0.0)]       # (Mz, Fy, Fx) over Fz, per front wheel
        self._sample = self._out = None

    def step(self, t, sample):
        """(Mz, Fy, Fx) of the two front wheels, each a pair (FL, FR), from the sample; its own forces where it has no usable loads. Once per sample."""
        if self._sample is sample:
            return self._out
        out = None
        load, mz, fy, fx = (getattr(sample, k, None) for k in ('tyre_load', 'tyre_mz', 'tyre_fy', 'tyre_fx'))
        try:
            ok = all(finite(v) for v in (load[0], load[1], mz[0], mz[1], fy[0], fy[1]))
        except (TypeError, IndexError):
            ok = False
        if ok and (self._t is None or not 0.0 <= t - self._t <= self.GAP):
            self._lag = [None, None]
        if not ok:
            self._lag = [None, None]
            self._t = None
        else:
            dt = 0.0 if self._t is None else t - self._t
            a = min(dt / load_relaxation_s(getattr(sample, 'speed', None)), 1.0)
            self._t = t
            fxs = fx if fx is not None and len(fx) > 1 and finite(fx[0]) and finite(fx[1]) else (0.0, 0.0)
            res = ([0.0, 0.0], [0.0, 0.0], [0.0, 0.0])
            for i in (0, 1):
                z = load[i]
                if z >= self.HOP_N:
                    r = (max(-self.MZ_CAP, min(self.MZ_CAP, mz[i] / z)), max(-self.RATIO_CAP, min(self.RATIO_CAP, fy[i] / z)),
                         max(-self.RATIO_CAP, min(self.RATIO_CAP, fxs[i] / z)))
                    self._ratio[i] = r
                lag = self._lag[i]
                self._lag[i] = lag = max(z, 0.0) if lag is None else lag + a * (max(z, 0.0) - lag)
                for k in range(3):
                    res[k][i] = self._ratio[i][k] * lag
            out = (tuple(res[0]), tuple(res[1]), tuple(res[2]) if fx is not None else None)
        self._sample, self._out = sample, out
        return out


class ImpactGate:
    """The Newton route reads the tyres' side force off the body's motion (front_lateral); in an impact the acceleration comes from a
    contact outside the tyres and the reading is not a tyre force. A tyre's side force is at most its grip times its load, so a reading
    the axles cannot have produced is not played: Newton's pair (Fy_f + Fy_r = m a_y, a Fy_f - b Fy_r = I rdot, I = m a b as front_lateral
    has it) gives both axles' forces from the same two accelerations, and the sample is an impact when either axle's |Fy| is over
    MARGIN x mu x its load (`caps`). MARGIN 1.4: the most the tyres' Fy/Fz ran over the grip top in ACR's post-update drives
    (20261120-163519, 20261121-192824, 20261120-215151: axle p99 1.08 / 1.29 / 1.08, max 1.31 / 1.76 / 1.35 over the front pair's Fz,
    max over p99 1.21 / 1.36 / 1.25). Not a filter: a sample that passes is untouched. An impact sample plays what the last good one
    played (HOLD) for the tyre's relaxation time sigma / V (relaxation_s: a tyre's force cannot follow a contact shorter than that, and a
    real reversal is slower); one that goes on longer is grip the estimate has not reached yet and is played bounded at the cap (CLIP).
    `ramp` (a packet with no tyre loads: the static load ignores downforce, and a car with aero really corners over the cap): over the cap is
    an impact only when an axle's force changed from the last good one faster than the tyre can follow, 2 mu Fz V / sigma = (2 / MARGIN) cap / tau
    (a full reversal under a first-order lag); real cornering gets over it by a ramp and is never held."""
    OK, HOLD, CLIP = 0, 1, 2
    MARGIN = 1.4
    PACKET_S = 1.0 / 236.0               # s: the fastest telemetry (RBR's): packets can be 0.1 ms apart in a capture, but the Newton reading is a difference over packets

    def __init__(self, ramp=False):
        self.since, self.ramp, self.good = None, ramp, None

    def reset(self):
        self.since, self.good = None, None

    def check(self, t, fy_f, fy_r, cap_f, cap_r, tau):
        """OK, HOLD or CLIP for this sample. fy_f, fy_r: the axles' forces from the unclipped accelerations; cap_f, cap_r: their limits
        (N, MARGIN x mu x Fz); tau: the tyre's relaxation time (relaxation_s)."""
        if not all(finite(v) for v in (fy_f, fy_r, cap_f, cap_r, t)):
            self.since, self.good = None, None
            return self.OK
        if abs(fy_f) <= cap_f and abs(fy_r) <= cap_r:
            self.since, self.good = None, (fy_f, t, fy_r)
            return self.OK
        if self.ramp and self.since is None and self.good is not None:
            room = 2.0 / self.MARGIN * max(t - self.good[1], self.PACKET_S) / tau       # (the reading resolves no finer than a packet, a full reversal under a first-order lag changes at 2 mu Fz / tau = 2 cap / MARGIN / tau)
            if abs(fy_f - self.good[0]) <= cap_f * room and abs(fy_r - self.good[2]) <= cap_r * room:
                self.good = (fy_f, t, fy_r)
                return self.OK
        if self.since is None:
            self.since = t
        return self.HOLD if t - self.since <= tau else self.CLIP


def past_at(table, use, x):
    """AXLE_TP_PAST at (u, x): bilinear, held at the ends; a 1-D ((x, y), ...) table (a fit's candidate) is read at x alone. `use` not
    finite (no grip yet): the grip in use the law has at that slip, AXLE_U_OF_X(x)."""
    if not isinstance(table[0][1], tuple):
        return interp(table, x)
    if not finite(use):
        use = interp(AXLE_U_OF_X, abs(x))
    return interp(tuple((u, interp(row, x)) for u, row in table), use)


def axle_fade(use, x, use_table=None, past=None, blend=None, weight=1.0):
    """The pneumatic trail's factor over its no-slip value: USE(u) (AXLE_TP_USE; 1.0 for `use` None: no fade yet) before the peak,
    AXLE_TP_PAST(u, x) past it, a smoothstep of x over AXLE_X_BLEND between them, and never above USE(u). Tables other than the shipped ones
    (the fit's candidates) by argument. `weight`: how far the grip in use counts, 0..1 (a first grip reading fades in: the fade by u is
    1 + weight (USE(u) - 1))."""
    use_table, past, blend = use_table or AXLE_TP_USE, past or AXLE_TP_PAST, blend or AXLE_X_BLEND
    x = abs(x)
    f_use = 1.0 if not finite(use) else 1.0 + weight * (interp(use_table, use) - 1.0)
    w = smoothstep((x - blend[0]) / (blend[1] - blend[0]))
    if w <= 0.0:
        return f_use
    return min((1.0 - w) * f_use + w * past_at(past, use, x), f_use)


def axle_fade_at(use_table, past, blend, u, x):
    """axle_fade over arrays u, x (the fit's)."""
    import numpy as np
    f_use = np.interp(u, [p[0] for p in use_table], [p[1] for p in use_table])
    w = np.clip((np.abs(x) - blend[0]) / (blend[1] - blend[0]), 0.0, 1.0)
    w = w * w * (3.0 - 2.0 * w)
    return np.minimum((1.0 - w) * f_use + w * np.interp(np.abs(x), [p[0] for p in past], [p[1] for p in past]), f_use)


def axle_trail(mu, use=None, x=0.0, weight=1.0):
    """The pneumatic trail (m) of the front axle: the no-slip trail at the grip mu (trail_tp0) times axle_fade(use, x). `weight`: how far a
    grip reading counts, 0..1 (TP0 and no fade by u at 0)."""
    tp0 = trail_tp0(mu) if weight >= 1.0 or not finite(mu) else TP0 + weight * (trail_tp0(mu) - TP0)
    return tp0 * axle_fade(use, x, weight=weight)


def kingpin(fy, s, tp_scale=1.0, caster=CASTER, mu=None, use=None, peak=None, blend=1.0):
    """The kingpin torque (Nm) in front_torque's sign: -(caster + tp_scale axle_trail) Fy_f. `tp_scale` scales the pneumatic part
    (0.5 with a puddle under both fronts); `mu`: the fronts' grip (LimitGrip); `use`: Fy_f / (m b/L g) over it; `s`: the front slip,
    over `peak` (FORZA_SLIP_PEAK unless given); `blend`: the weight of the grip reading (a first one fades in)."""
    return -(caster + tp_scale * axle_trail(mu, use, s / (FORZA_SLIP_PEAK if peak is None else peak), blend)) * fy


# -- the front axle's torque at parking speed (RbrRack, ForzaRack: the games send nothing of it) --
# A car's column carries two torques there that Newton's lateral force does not have.
# (a) The tyres' twist (scrub) torque: a contact patch turned on the spot sticks and slides, Mz = (2/3) mu Fz a for a circular patch of
# radius a = sqrt(Fz / (pi p)) (p the contact pressure), friction-like (Coulomb: it opposes the motion, whatever the rate), gone within a few
# km/h of rolling (the rolling tyre turns the spin into slip: exp(-v / SCRUB_V0)). It is played as the driver's own column FRICTION
# (ffb_dyn_friction: the driver works it from the wheel's measured velocity, so it can only resist, never push a released wheel), its
# coefficient `twist` (Nm at the kingpins) from here; never as a force from the telemetry's steer rate. ACR's tyres were checked for it (tyre_mz
# of the front pair at v < 2.5 m/s over 23 captures, 7 cars; r2 of -A Fz tanh(rate / eps) exp(-v / v0) per car -0.05 .. 0.19, Mz median 0 at
# any steer rate, where it is not 0 it is 1/5 of this law): its tyre has no twist torque, so the law is the real tyre's.
# (b) Jacking: kingpin inclination and caster lift the front as it steers, a restoring torque, present at any speed, so it fades only where
# the derived torque (which has the aligning torque the speed brings) fades in. As given in Gillespie (Fundamentals of Vehicle Dynamics, the
# steering system chapter; not re-checked against the book here) the vertical loads' moment about the steering axes is
#   M = -(Fz_L + Fz_R) d sin(KPI) sin(delta) + (Fz_L - Fz_R) d sin(caster) cos(delta),
# d the kingpin's lateral offset at the wheel (0.08 m: scrub radius ~0.02 m + wheel radius 0.3 m x tan KPI), so the kingpin term's lever is
# J_KPI = d sin(12 deg) = 0.017 m on the axle load, and the caster term's J_CASTER = d sin(5 deg) = 0.007 m on the left-right load difference
# (positive = left: it needs wheel loads: RBR sends them, FH6 does not, so FH6 has the kingpin term only).
# The patch pressure p is the game's own tyre pressure where it sends one (telemetry's tyre_pressure, kPa, the front pair's mean: RBR and the
# DiRT line do; ACR and FH6 send none), else a road tyre's 30 psi (SCRUB_PRESSURE, the usual cold inflation). ASSUMED: d, sigma, R, tau (typical
# values, no car's own).
SCRUB_K = 2.0 / 3.0
SCRUB_PRESSURE = 30.0 * 6894.757         # Pa: the contact patch's mean pressure where the game sends none: 30 psi (206.8 kPa)
SCRUB_PRESSURE_RANGE = (100e3, 500e3)    # Pa: a sent pressure outside this is not a tyre's (unit or sign wrong): the 30 psi stands
SCRUB_V0 = 0.5                           # m/s: the twist torque's fade with rolling speed
SCRUB_END = 2.5                          # m/s: it is 0 from here (RbrRack's derived torque starts here: no step at the crossover)
SCRUB_SLEW = 4.0                         # rad/s of road wheel: the angle the jacking reads follows the wheel's at most this fast (a reset or a
                                         # teleport is not steering; a hand's fastest is under 1: 600 deg/s over a ratio of 14)
SCRUB_GAP = 0.2                          # s: samples further apart than this restart the jacking's fade-in
JACK_FADE_IN = 0.2                       # s: the jacking fades in over this after the first sample, a gap or a missing reading
JACK_ARM = 0.08 * math.sin(math.radians(12.0))          # m: d sin(sigma), 0.017 (ASSUMED d, sigma)
JACK_CASTER = 0.0                        # m: the caster term's lever, off: two derivations disagree on its sign (Gillespie's +(FzL-FzR) d sin(caster) cos(delta), a virtual-work check
                                         # -(FzL-FzR)(r_s sin(nu) + t sin(lambda)) cos(delta)); ACR's fitted levers -0.003..-0.008 (Fabia), ~0 (S4), +0.007 (Abarth). Unresolved
JACK_FADE = (2.5, 5.0)                   # m/s: the jacking torque fades out over this speed (the derived torque comes in over it)


def _ramp(x, lo, hi):
    return min(max((x - lo) / (hi - lo), 0.0), 1.0)


def scrub_pressure(front_kpa):
    """The contact patch's pressure (Pa) from the game's front tyre pressures (kPa, a pair or None): their mean where both read inside
    SCRUB_PRESSURE_RANGE, else SCRUB_PRESSURE."""
    try:
        vals = [float(v) * 1000.0 for v in front_kpa]
    except (TypeError, ValueError):
        return SCRUB_PRESSURE
    if len(vals) < 2 or not all(finite(v) and SCRUB_PRESSURE_RANGE[0] <= v <= SCRUB_PRESSURE_RANGE[1] for v in vals[:2]):
        return SCRUB_PRESSURE
    return 0.5 * (vals[0] + vals[1])


class LowSpeedTorque:
    """The front axle's torque at parking speed (see above), one instance per rack, `step` once per telemetry sample. `twist` is the twist
    torque's coefficient (Nm at the kingpins, >= 0: the driver's friction plays it); the return value is the jacking torque (Nm at the
    kingpins, front_torque's sign: positive steer is left, it turns the wheel back), a force from the wheel's angle."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.at = self.prev = None       # (the time of the last sample; the road wheel angle followed)
        self.twist = self.jack = 0.0
        self.fade_in = 0.0

    def step(self, t, delta, speed, fz_axle, mu, dfz=0.0, pressure=None):
        """For the road wheel angle `delta` (rad), `speed` (m/s), the front axle's load `fz_axle` (N), the grip `mu` and the left-right load
        difference `dfz` = Fz_L - Fz_R (N; 0 where the game sends none), the front tyres' pressures `pressure` (kPa pair; None: SCRUB_PRESSURE). No speed: nothing, and the fade-in starts again."""
        last, self.at = self.at, t
        if not (finite(delta) and finite(speed) and finite(fz_axle) and finite(mu)):
            self.prev, self.twist, self.jack, self.fade_in = None, 0.0, 0.0, 0.0
            return 0.0
        dt = None if last is None or self.prev is None else t - last
        if dt is None or dt > SCRUB_GAP or dt < 0.0:
            self.prev, self.fade_in = delta, 0.0
        elif dt > 0.0:
            self.prev += min(max(delta - self.prev, -SCRUB_SLEW * dt), SCRUB_SLEW * dt)
            self.fade_in = min(self.fade_in + dt / JACK_FADE_IN, 1.0)
        fz = max(fz_axle, 0.0)
        a = math.sqrt(fz / 2.0 / (math.pi * scrub_pressure(pressure)))
        e0 = math.exp(-SCRUB_END / SCRUB_V0)
        self.twist = SCRUB_K * max(mu, 0.0) * fz * a * max((math.exp(-max(speed, 0.0) / SCRUB_V0) - e0) / (1.0 - e0), 0.0)
        lift = -JACK_ARM * fz * math.sin(self.prev) + JACK_CASTER * (dfz if finite(dfz) else 0.0) * math.cos(self.prev)
        self.jack = lift * self.fade_in * (1.0 - _ramp(speed, *JACK_FADE))
        return self.jack


class LowPass:
    """A causal low-pass at `hz`, first or second order (Butterworth), exact for an input held over each (irregular) step dt
    (the same closed form as RbrRack._low_pass). A gap over `gap` s (or time going back) starts it again at the input."""

    def __init__(self, hz, order=2, gap=0.1):
        self.hz, self.order, self.gap = float(hz), int(order), gap
        self.reset()

    def reset(self):
        self.y = self.v = self.at = None

    def step(self, t, u):
        last, self.at = self.at, t
        dt = 0.0 if last is None else t - last
        if self.y is None or dt < 0.0 or dt > self.gap:
            self.y, self.v = u, 0.0
            return u
        if dt == 0.0:
            return self.y
        w = 2.0 * math.pi * self.hz
        if self.order == 1:
            self.y += (1.0 - math.exp(-w * dt)) * (u - self.y)
            return self.y
        a = w / math.sqrt(2.0)                    # z w, and w_d: the same at z = 1/sqrt 2
        decay = math.exp(-a * dt)
        c, sn = math.cos(a * dt), math.sin(a * dt)
        e0, v0 = self.y - u, self.v
        b = (v0 + a * e0) / a
        self.y = u + decay * (e0 * c + b * sn)
        self.v = decay * (v0 * c - (w * w * e0 + a * v0) / a * sn)
        return self.y


class _Box:
    """A causal moving average over the last `width` s."""

    def __init__(self, width):
        self.width = width
        self.clear()

    def clear(self):
        self.items = collections.deque()
        self.sum = 0.0

    def add(self, t, x):
        self.items.append((t, x))
        self.sum += x
        while len(self.items) > 1 and t - self.items[0][0] > self.width:
            self.sum -= self.items.popleft()[1]

    def mean(self):
        return self.sum / len(self.items) if self.items else 0.0


def _solve2(a, b, c, rhs0, rhs1):
    """[[a, b], [b, c]]^-1 [rhs0, rhs1], None when singular."""
    det = a * c - b * b
    if abs(det) < 1e-18 * max(abs(a * c), 1e-300):
        return None
    return ((c * rhs0 - b * rhs1) / det, (a * rhs1 - b * rhs0) / det)


TRIM_R_MIN = 0.8                         # the fit's r over which its residuals are the trimming's yardstick


class MassLearner:
    """The car's mass from its own acceleration (see the module's docstring), updated with every sample and never held.

    Gates (a sample counts only when all hold, and its smoothing window of SMOOTH s is clean): speed over V_MIN;
    brake, clutch and handbrake 0; the gear unchanged within +-GEAR_WINDOW s (the samples wait that long before they
    count, so the future half is seen); every wheel's normalised slip angle under SLIP_ANGLE and slip ratio under
    SLIP_RATIO; every normalised suspension travel inside SUSP; |a_y| under AY_MAX_G; no gap over GAP s. P / v and
    a = dv/dt + g grade (grade from the height, clipped to +-0.3) are averaged causally over SMOOTH s. The moments
    are exponentially weighted over TAU s; [1, v^2] is partialled out, the engine's inertia J (w_e / v)^2 a taken
    off, and the estimate is eta sqrt(m_ols m_reverse), eta the driveline's efficiency (ETA: P is the engine's, the
    regression's slope is m / eta; the slope cannot give eta and m apart, so eta is a stated constant by drivetrain),
    clamped to LIMITS (a sanity bound, not a gate: light cars exist).
    The mass played slews (SLEW_REL of itself per second) toward `target`. The target is a posterior: the prior (the stored mass of
    the car, sd PRIOR_SD_OWN; else PRIOR, sd PRIOR_SD_GENERIC; widened to PRIOR_SD_SWAP when a swap changed the car; its sd grows with
    the qualified time, so a wrong prior is not held for ever) combined in the log domain with the regression's evidence, whose sd
    comes from its own residuals (sqrt((1 - r^2) / r^2) over the independent stretches, and MODEL_SD for what the regression does not
    see: a drafting or pushed stretch looks clean), and a departure of the evidence from the prior over its sd widens the evidence's sd
    in proportion (a big departure needs proportionally more). Samples whose residual from the last fit is over TRIM_SD of its rms,
    and a stretch after a contact (an acceleration or yaw jump between packets), are left out. The target follows the posterior at rate
    1 / TAU_M, ramped in over the qualified time (QUALIFY_FROM to QUALIFY_S s); no evidence (r under R_FLOOR, sd(a) under SD_FLOOR)
    pauses it, it never goes back to the prior. `known` once the evidence has weighed over half (or from a stored mass); `moved` then
    holds (prior, estimate, estimate) once, for the caller to log."""

    PRIOR = 1400.0
    LIMITS = (300.0, 4000.0)
    SLEW_REL = 0.04                      # of the mass per second: the played mass never steps
    TAU_M = 15.0                         # s: the target's time constant toward the estimate at full confidence
    # ASSUMED, not in the data (the slope is m / eta; the two cannot be told apart): P is the engine's, so the wheels get a share of it
    # (real drivelines: a front or rear drive, one gearbox and one diff, 0.88-0.92; AWD adds a transfer case and a second diff, 0.82-0.88).
    # FH6 may model no loss at all: then every mass here reads 10-15 % light (and the force with it, linearly).
    ETA = {'fwd': 0.90, 'rwd': 0.90, 'awd': 0.85}
    ETA_DEFAULT = 0.88
    PRIOR_SD_OWN, PRIOR_SD_GENERIC, PRIOR_SD_SWAP = 0.20, 0.50, 0.35     # relative sd of the prior: this car's own live mass, the generic one, after a swap
    PRIOR_SD_GROW_S = 90.0               # s of qualified time over which the prior's sd doubles
    MODEL_SD = 0.08                      # relative: what the regression's own residuals do not show (a draft, a push, a bias)
    # The cut share that restarts the fit (the car changed, not the data): judged over TRIM_FAST's (window s, share, least s seen) while the tune is
    # new or changed; with the fingerprint unchanged and verified (`trusted`) a weight change is not expected (a tune moves the PI and the
    # fingerprint), a long draft is, so the share must persist: TRIM_TRUSTED.
    TRIM_FAST, TRIM_TRUSTED = (30.0, 0.25, 10.0), (180.0, 0.5, 30.0)
    MODEL_SD_TRUSTED = 0.2               # the same on a verified tune: a stretch that reads far off its own mass is a draft before it is a change
    TRIM_SD = 5.0                        # a sample this many residual rms from the last fit is left out
    JUMP_A, JUMP_YAW, CONTACT_S = 6.0, 1.5, 0.5     # m/s^2 per packet, rad/s per packet, s left out after: a contact, not the road
    TAU = 120.0                          # s: the moments' memory
    SMOOTH = 0.15                        # s
    J = 0.3                              # kg m^2: the engine's inertia, a prior
    V_MIN = 8.0                          # m/s
    SLIP_ANGLE = 0.5
    SLIP_RATIO = 0.3                     # normalised (1 = the tyre's limit): wheelspin and lock are out well before the limit. 0.2 instead: masses -7..+9 % on 10 of 11
                                         # cars (3629 +29 %), but 2-5x less qualifying time (4090, 2470 and 323 would not qualify in a session): kept
    SUSP = (0.01, 0.99)
    AY_MAX_G = 6.0                       # m/s^2: (3 left 10 s of 20 qualifying in 215 s of 20261105-202640's car 2470 and 8 s of ACR's Fabia, 20261105-162134; the estimate is flat from 6 to 10: 2470 1417-1423 kg, ACR 925-940 kg on its tyre-force input with J 0.3, wrongly: tyre Fx is past the engine, and with J 0 three ACR drives read 1268-1314 kg against 1307 from the tyres' Fy over ay; 6 is the first to qualify both)
    GAP = 0.05                           # s
    GEAR_WINDOW = 0.15                   # s
    GRADE_MAX = 0.3
    R_FLOOR = 0.5                        # r of the fit under which the estimate says nothing (the light 3852's 0.64-0.89 fits are in; the old
                                         # gate was 0.75 as a switch, which left 3852 on 1400 kg for 440): above it the residuals set its weight
    SD_FLOOR = 0.2                       # m/s^2: the spread of a (partialled): without it the slope is nothing (the weak cars' 0.35-0.45 is in)
    QUALIFY_FROM, QUALIFY_S = 8.0, 20.0  # s of qualifying samples (weighted, not decayed): confidence ramps over them
    SOLVE_EVERY = 0.25                   # s

    def __init__(self, mass=None, sd=None):
        self.prior_sd = sd or (self.PRIOR_SD_OWN if mass else self.PRIOR_SD_GENERIC)
        self.mass = float(mass) if mass else self.PRIOR
        self.target = self.mass
        self.known = bool(mass)
        self._prior = self.mass
        self.moved = None                # (prior, target, estimate) when the car first becomes learnt, until the caller takes it
        self.r = self.sd = self.m_ols = self.m_rev = None
        self.estimate = None             # eta sqrt(m_ols m_rev) of the last solve, whatever its quality (diagnostic)
        self.qualified = 0.0             # s of qualifying samples seen (not decayed)
        self.conf = 0.0                  # the evidence's weight in the last posterior (0..1)
        self.trimmed = 0                 # samples left out as outliers of the fit
        self.trusted = False             # the tune's fingerprint is unchanged and verified (set by the caller)
        self._seen = self._cut = 0.0     # s checked / left out, over the last TRIM_WINDOW_S
        self._fit = None                 # (coefficients on a, 1, v^2 / 1000, rms) of the last solve, for the trimming
        self._contact_until = None
        self._last_motion = None
        self.accepted = False            # conf over 0.5 at the last solve
        self.live = False                # conf has been over 0.5: the target is the live estimate's, not the prior's
        self.eta = self.ETA_DEFAULT
        self._clock = None
        self.reset()

    def widen_prior(self, sd=None):
        """A swap changed the car (drivetrain, cylinders, class): the stored mass stays the prior (this car's own is the best guess)
        with a wider sd, until the live estimate has taken over."""
        if not self.live:
            self.prior_sd = max(self.prior_sd, sd or self.PRIOR_SD_SWAP)

    def reset(self):
        """The window starts again (a gap, a new car's samples); the mass stays."""
        self._boxes = (_Box(self.SMOOTH), _Box(self.SMOOTH), _Box(self.SMOOTH))     # dv/dt, dh/dt, P / v
        self._prev = None                # (t, v, height)
        self._clean_since = None
        self._gear = None
        self._gear_at = None
        self._pending = collections.deque()
        self._s = [[0.0] * 4 for _ in range(4)]      # sums of w z z^T, z = (a, 1, v^2 / 1000, y)
        self._w = 0.0
        self._last_solve = None
        self._moment_t = None

    def _clear_window(self, t):
        for b in self._boxes:
            b.clear()
        self._pending.clear()
        self._clean_since = t

    def _gates(self, sample, v):
        brake, clutch, hand = sample.brake, sample.clutch, sample.handbrake
        if not v > self.V_MIN or brake or clutch or hand:
            return False
        angles, ratios, susp = sample.slip_angle, sample.slip_ratio, sample.susp_norm
        if angles is None or ratios is None or susp is None or len(angles) < 4 or len(ratios) < 4 or len(susp) < 4:
            return False
        if max(abs(x) for x in angles[:4]) >= self.SLIP_ANGLE or max(abs(x) for x in ratios[:4]) >= self.SLIP_RATIO:
            return False
        if not all(self.SUSP[0] < x < self.SUSP[1] for x in susp[:4]):
            return False
        accel = sample.accel
        return accel is not None and len(accel) > 1 and abs(accel[1]) < self.AY_MAX_G

    def add(self, t, sample):
        """One telemetry sample at time t (the game's clock where it has one); True when the mass was re-solved."""
        gt = sample.game_time if finite(sample.game_time) else t
        self._slew(gt)
        self.eta = self.ETA.get(sample.drivetrain, self.ETA_DEFAULT)
        v, pos, power, rpm = sample.speed, sample.pos, sample.power, sample.rpm
        self._contact(gt, sample)
        if not (finite(v) and pos is not None and len(pos) > 1 and finite(pos[1]) and finite(power) and finite(rpm)):
            self._prev = None
            return False
        height = pos[1]
        prev, self._prev = self._prev, (gt, v, height)
        if prev is None or not 0.0 < gt - prev[0] <= self.GAP:
            self._clear_window(gt)       # a gap (or the first sample): the window starts again
            self._gear = sample.gear
            return False
        dt = gt - prev[0]
        if sample.gear != self._gear:
            self._gear, self._gear_at = sample.gear, gt
            self._pending.clear()        # the samples within GEAR_WINDOW before it do not count either
        if not self._gates(sample, v) or (self._contact_until is not None and gt < self._contact_until):
            self._clear_window(gt)
            return False
        boxes = self._boxes
        boxes[0].add(gt, (v - prev[1]) / dt)
        boxes[1].add(gt, (height - prev[2]) / dt)
        boxes[2].add(gt, power / max(v, 1.0))
        solved = False
        if gt - self._clean_since >= self.SMOOTH and (self._gear_at is None or gt - self._gear_at >= self.GEAR_WINDOW):
            grade = min(max(boxes[1].mean() / max(v, 1.0), -self.GRADE_MAX), self.GRADE_MAX)
            a = boxes[0].mean() + G * grade
            w_e = rpm * math.pi / 30.0
            y = boxes[2].mean() - self.J * (w_e / max(v, 1.0)) ** 2 * a
            self._pending.append((gt, dt, (a, 1.0, v * v / 1000.0, y)))
        while self._pending and self._pending[0][0] <= gt - self.GEAR_WINDOW:
            self._moments(*self._pending.popleft())
            solved = True
        if solved and (self._last_solve is None or gt - self._last_solve >= self.SOLVE_EVERY):
            self._solve(gt)
        return solved

    def _contact(self, gt, sample):
        """A jump of the acceleration or the yaw rate between two packets is a contact (a wall, a car, a kerb's edge): the stretch after
        it is left out for CONTACT_S."""
        accel, yaw = sample.accel, sample.yaw_rate
        if accel is None or len(accel) < 3 or not (finite(yaw) and all(finite(x) for x in accel[:3])):
            self._last_motion = None
            return
        last, self._last_motion = self._last_motion, (accel[0], accel[1], accel[2], yaw)
        if last is not None and (max(abs(accel[i] - last[i]) for i in range(3)) > self.JUMP_A or abs(yaw - last[3]) > self.JUMP_YAW):
            self._contact_until = gt + self.CONTACT_S
            self._clear_window(gt)

    def _slew(self, gt):
        """The played mass toward the target, SLEW_REL of itself per second at most."""
        last, self._clock = self._clock, gt
        if last is None or not 0.0 < gt - last <= 1.0:
            return
        step = self.SLEW_REL * self.mass * (gt - last)
        self.mass += min(max(self.target - self.mass, -step), step)

    def _moments(self, gt, dt, z):
        if self._fit is not None:
            c, rms = self._fit
            window, share, least = self.TRIM_TRUSTED if self.trusted else self.TRIM_FAST
            decay = math.exp(-dt / window)
            out = abs(z[3] - c[0] * z[0] - c[1] - c[2] * z[2]) > self.TRIM_SD * rms
            self._seen, self._cut = self._seen * decay + dt, self._cut * decay + (dt if out else 0.0)
            if self._seen >= least and self._cut > share * self._seen:
                # over the share of the window far from the fit: the fit is old (the car changed), not the data. Start again from all samples.
                self._fit, self._seen, self._cut = None, 0.0, 0.0
                self._s = [[0.0] * 4 for _ in range(4)]
                self._w, self.qualified = 0.0, 0.0
            elif out:
                self.trimmed += 1
                return
        last, self._moment_t = self._moment_t, gt
        decay = math.exp(-min(max(gt - last, 0.0), 1.0) / self.TAU) if last is not None else 1.0
        s = self._s
        for i in range(4):
            row = s[i]
            for j in range(4):
                row[j] = row[j] * decay + dt * z[i] * z[j]
        self._w = self._w * decay + dt
        self.qualified += dt

    def _partial(self, i, j):
        """The (i, j) moment with columns 1 and 2 (the constant and v^2) partialled out of both."""
        s = self._s
        ci = _solve2(s[1][1], s[1][2], s[2][2], s[1][i], s[2][i])
        if ci is None:
            return None
        return s[i][j] - ci[0] * s[1][j] - ci[1] * s[2][j]

    @staticmethod
    def _ramp(x, lo, hi):
        return min(max((x - lo) / (hi - lo), 0.0), 1.0)

    def _regress(self):
        """(coefficients of y on a, 1, v^2 / 1000, residual rms) from the moments, None when singular."""
        s = self._s
        m = [[s[i][j] for j in range(3)] + [s[i][3]] for i in range(3)]
        for k in range(3):
            piv = max(range(k, 3), key=lambda r: abs(m[r][k]))
            if abs(m[piv][k]) < 1e-12:
                return None
            m[k], m[piv] = m[piv], m[k]
            for r in range(3):
                if r != k:
                    f = m[r][k] / m[k][k]
                    m[r] = [x - f * y for x, y in zip(m[r], m[k])]
        c = [m[i][3] / m[i][i] for i in range(3)]
        sse = s[3][3] - sum(c[i] * s[i][3] for i in range(3))
        return c, math.sqrt(max(sse, 0.0) / max(self._w, 1e-9))

    def _solve(self, gt):
        last, self._last_solve = self._last_solve, gt
        elapsed = 0.0 if last is None else min(max(gt - last, 0.0), 1.0)
        self.accepted = False
        self.conf = 0.0
        if self.qualified < self.QUALIFY_FROM or self._w <= 0.0:
            return
        saa, say, syy = self._partial(0, 0), self._partial(0, 3), self._partial(3, 3)
        if saa is None or say is None or syy is None or saa <= 0.0 or syy <= 0.0:
            return
        self.r = say / math.sqrt(saa * syy)
        self.sd = math.sqrt(saa / self._w)
        self.m_ols, self.m_rev = say / saa, syy / say if say else None
        if not (self.m_ols > 0.0 and self.m_rev and self.m_rev > 0.0):
            return
        fit = self._regress() if self.r >= TRIM_R_MIN and self.qualified >= self.QUALIFY_S else None
        if fit is not None and fit[1] > 0.0:
            self._fit = fit
        self.estimate = self.eta * math.sqrt(self.m_ols * self.m_rev)
        if self.r < self.R_FLOOR or self.sd < self.SD_FLOOR:
            return
        live = min(max(self.estimate, self.LIMITS[0]), self.LIMITS[1])
        # evidence (log mass) against the prior, each with its sd
        n_eff = max(self._w / 2.0, 1.0)                  # independent stretches: a is correlated over about 2 s
        r2 = min(max(self.r * self.r, 0.05), 0.999)
        model_sd, grow = (self.MODEL_SD_TRUSTED, self.PRIOR_SD_GROW_S * 4.0) if self.trusted else (self.MODEL_SD, self.PRIOR_SD_GROW_S)
        se = math.sqrt((1.0 - r2) / r2 / n_eff + model_sd ** 2)
        prior_sd = self.prior_sd * (1.0 + self.qualified / grow)
        z = abs(math.log(live / self._prior)) / math.sqrt(se * se + prior_sd * prior_sd)
        se *= max(1.0, z / 2.0)
        w_e, w_p = 1.0 / (se * se), 1.0 / (prior_sd * prior_sd)
        post = math.exp((w_e * math.log(live) + w_p * math.log(self._prior)) / (w_e + w_p))
        self.conf = w_e / (w_e + w_p)
        self.accepted = self.conf > 0.5
        ramp = self._ramp(self.qualified, self.QUALIFY_FROM, self.QUALIFY_S)
        self.target += (post - self.target) * min(ramp * elapsed / self.TAU_M, 1.0)
        if self.accepted and not self.live:
            self.live = self.known = True
            self.moved = (self._prior, live, live)


class ForzaLock:
    """The road wheels' steering lock (rad per unit of the game's steer) from the car's own motion, for Forza (RatioLearner's
    through-the-origin Ackermann fit does not close on it: with the slip scale and the wheelbase assumed it reads 0.24-0.98 across
    sessions of one car). Kinematics: steer lock = alpha_f - alpha_r + L yaw / v, with Forza's normalised slip angles n = alpha / s:
    steer = a (n_f - n_r) + b (yaw / v), a = s / lock, b = L / lock. Regressed on both (the slip scale s is the car's own, not assumed;
    moments weighted over TAU s), lock = WHEELBASE / b: stable across the sessions of one car (4090 0.73-0.78, 3859 0.82-0.85, 615
    0.76, 2470 0.64-0.67) where it fits (r2 >= R2_MIN); the wheelbase is the one assumed number (lock moves with it 1:1, the force with
    lock). Gates: speed over V_MIN, both axles' mean slip under N_MAX, |yaw / v| under W_MAX, no brake or handbrake, steps under GAP s."""

    TAU = 120.0                          # s
    V_MIN = 10.0                         # m/s
    N_MAX = 1.0                          # normalised slip: outside it the tyre is sliding and the yaw rate is not the steer's
    W_MAX = 0.2                          # rad/m: |yaw / v|
    GAP = 0.1                            # s
    MIN_W = 30.0                         # s of gated samples before the fit is believed
    R2_MIN = 0.75                        # of the steer: 2430, 3629, 3827 (0.25-0.66) say nothing reliable
    A_RANGE = (-0.8, -0.05)              # s / lock: the slip's own scale (measured -0.14 to -0.40 per unit, over lock 0.75: Forza's slip is a tyre's)
    RANGE = (0.35, 1.3)                  # rad

    def __init__(self):
        self.reset()

    def reset(self):
        self._s = [0.0] * 6              # u u, u w, w w, u y, w y, y y
        self._w = 0.0
        self._last = None
        self.r2 = self.a = self.b = None

    def add(self, t, sample):
        last, self._last = self._last, t
        v, yaw, steer, sa = sample.speed, sample.yaw_rate, sample.steer, sample.slip_angle
        if last is None or not 0.0 < t - last <= self.GAP or not (finite(v) and finite(yaw) and finite(steer)):
            return
        if v < self.V_MIN or sa is None or len(sa) < 4 or not all(finite(x) for x in sa[:4]) or sample.brake > 0.2 or sample.handbrake:
            return
        nf, nr, w = 0.5 * (sa[0] + sa[1]), 0.5 * (sa[2] + sa[3]), yaw / v
        if abs(nf) > self.N_MAX or abs(nr) > self.N_MAX or abs(w) > self.W_MAX:
            return
        dt, u = t - last, nf - nr
        decay = math.exp(-dt / self.TAU)
        s = self._s
        for i, x in enumerate((u * u, u * w, w * w, u * steer, w * steer, steer * steer)):
            s[i] = s[i] * decay + dt * x
        self._w = self._w * decay + dt

    def lock(self):
        """The lock (rad per unit of steer), None until the fit is good."""
        suu, suw, sww, suy, swy, syy = self._s
        if self._w < self.MIN_W or syy <= 0.0:
            return None
        co = _solve2(suu, suw, sww, suy, swy)
        if co is None:
            return None
        self.a, self.b = co
        self.r2 = 1.0 - (syy - co[0] * suy - co[1] * swy) / syy
        if self.b <= 0.0 or not self.A_RANGE[0] <= self.a <= self.A_RANGE[1] or self.r2 < self.R2_MIN:
            return None
        lock = WHEELBASE / self.b
        return lock if self.RANGE[0] <= lock <= self.RANGE[1] else None


class TuneFingerprint:
    """What identifies a car's tune in the packets, beside its ordinal and PI: the class, drivetrain and cylinders (every packet), the
    tyre's rolling radius (speed over the wheels' mean speed, free-rolling) and each gear's engine-to-road ratio (rpm over speed). A swap or
    a tune moves them (a drivetrain or cylinder change at once; the radius and the ratios once seen): a stored mass or lock is then not
    this car's. The live values are medians over the last ~30 s of gated samples taken every SAMPLE_S."""

    SAMPLE_S = 0.1
    KEEP = 300                           # samples kept per quantity
    MIN_N = 50                           # samples (5 s) before the radius is compared / stored
    MIN_GEAR_N = 30                      # samples (3 s) before a gear's ratio is
    RADIUS_TOL = 0.05                    # the DB's tyre radius spread 0.3 % across sessions of a tune; a compound or size change is 3 % and over
    GEAR_TOL = 0.05                      # (shift_learner's RATIO_TOLERANCE is 4 % for a sample; a median is tighter)
    V_MIN = 8.0

    def __init__(self):
        self.radius = collections.deque(maxlen=self.KEEP)
        self.gears = {}
        self._at = None

    @staticmethod
    def static(sample):
        m = re.search(r'\bclass:(\d+)', sample.car_class or '')
        return {'cls': int(m.group(1)) if m else None, 'drv': sample.drivetrain, 'cyl': sample.cylinders}

    def add(self, t, sample):
        if self._at is not None and t - self._at < self.SAMPLE_S:
            return
        v, rot, ratios = sample.speed, sample.wheel_rot, sample.slip_ratio
        if not finite(v) or v < self.V_MIN or sample.brake > 0.05 or sample.clutch > 0.05 or rot is None or ratios is None \
                or len(rot) < 4 or len(ratios) < 4 or max(abs(x) for x in ratios[:4]) > 0.1:
            return
        omega = sum(abs(x) for x in rot[:4]) / 4.0
        if not omega > 1.0:
            return
        self._at = t
        self.radius.append(v / omega)
        if sample.gear and finite(sample.rpm) and sample.rpm > 500.0 and (sample.throttle or 0.0) > 0.5:
            self.gears.setdefault(sample.gear, collections.deque(maxlen=self.KEEP)).append(sample.rpm * math.pi / 30.0 / v)

    @staticmethod
    def _median(values):
        v = sorted(values)
        return v[len(v) // 2]

    def snapshot(self, sample):
        """{cls, drv, cyl, rad, gears: {gear: rpm-rad/s per m/s}} of what has been seen, None until the radius has MIN_N samples."""
        if len(self.radius) < self.MIN_N:
            return None
        snap = self.static(sample)
        snap['rad'] = round(self._median(self.radius), 4)
        snap['gears'] = {str(g): round(self._median(d), 2) for g, d in sorted(self.gears.items()) if len(d) >= self.MIN_GEAR_N}
        return snap

    @classmethod
    def compare(cls, stored, live):
        """None if the two agree (or share nothing to compare), else why not: 'drivetrain', 'cylinders', 'class', 'tyres' or 'gearing'.
        Either may lack the radius and gears (a static-only live check); a field that is None on either side is not compared."""
        if not stored or not live:
            return None
        for key, why in (('drv', 'drivetrain'), ('cyl', 'cylinders'), ('cls', 'class')):
            if stored.get(key) is not None and live.get(key) is not None and stored[key] != live[key]:
                return why
        a, b = stored.get('rad'), live.get('rad')
        if a and b and abs(b / a - 1.0) > cls.RADIUS_TOL:
            return 'tyres'
        for g, x in (stored.get('gears') or {}).items():
            y = (live.get('gears') or {}).get(g)
            if y and x and abs(y / x - 1.0) > cls.GEAR_TOL:
                return 'gearing'
        return None


class SlipLead:
    """The fast part of the front lateral force from the fronts' slip. Forza's Newton Fy_f (front_lateral) rises only when the car
    has answered; the front tyres' normalised slip angle moves with the steering at once. A complementary filter: Newton's
    force low-passed, plus the slip estimate (the slip through a saturating tyre curve, scaled online to agree with Newton's
    at low frequency) less its own low-pass: Fy = LP(Fy_N) + g (f(s) - LP(f(s))). Steady, f(s) = LP(f(s)) and the output
    is Newton's whatever g is (a step in the slip adds no level); without the slip (None), or g not yet known, plain Newton."""

    HZ = 6.0                             # the complement's corner (Hz): below it Newton's level, above it the slip's change
    FIT_TAU = 4.0                        # s: the gain's regression remembers this long (moving samples)
    PEAK = 1.0                           # normalised slip angle at the tyre's peak force
    SHAPE_C = 1.4                        # the curve sin(C atan(B x)), B so that the peak sits at PEAK
    G_MIN_SXX = 0.02                     # the slip curve's energy needed before g is trusted
    GAP = 0.1                            # s: a longer pause starts it again
    SIGN = -1.0                          # Forza's slip angle is positive for a car turned right of its travel: Newton's Fy_f is to the left

    def __init__(self):
        self.reset()

    def reset(self):
        self.y1 = self.y2 = self.at = None
        self.sxx = self.sxy = 0.0
        self.g = None

    def curve(self, x):
        b = math.tan(math.pi / (2.0 * self.SHAPE_C)) / self.PEAK
        return math.sin(self.SHAPE_C * math.atan(b * abs(x))) * math.copysign(1.0, x) * self.SIGN

    def step(self, t, fy, slip):
        """Fy_f (N) for Newton's `fy` and the fronts' normalised slip angle `slip` (None: not known)."""
        last, self.at = self.at, t
        if slip is None or not finite(slip):
            self.at = None
            return fy
        f = self.curve(slip)
        dt = 0.0 if last is None else t - last
        if self.y1 is None or dt < 0.0 or dt > self.GAP:
            self.y1, self.y2 = fy, f
            return fy
        a = 1.0 - math.exp(-2.0 * math.pi * self.HZ * dt)
        self.y1 += a * (fy - self.y1)
        self.y2 += a * (f - self.y2)
        decay = math.exp(-dt / self.FIT_TAU)
        self.sxx = self.sxx * decay + self.y2 * self.y2 * dt
        self.sxy = self.sxy * decay + self.y2 * self.y1 * dt
        if self.sxx >= self.G_MIN_SXX:
            self.g = max(self.sxy / self.sxx, 0.0)
        if not self.g:
            return fy
        return self.y1 + self.g * (f - self.y2)


class OutputFilter:
    """Forza's 60/s steps to what the wheel plays (see the module's docstring). `packet(t)` for each telemetry packet
    (its arrival time), `step(t, x)` every engine pass: x the steering force (ext_force units), returns the filtered,
    slew-limited value."""

    FC_RATIO = 2.5                       # the corner is the packet rate over this ...
    FC_MIN, FC_MAX = 15.0, 60.0          # ... within these (Hz)
    RATE_WINDOW = 2.0                    # s: the median interval is taken over this
    RATE_TAU = 0.5                       # s: the rate the corner follows is smoothed over this
    RATE_EVERY = 0.25                    # s between rate updates
    RATE_REF = 60.0                      # packets/s at which the slew is SLEW_FS per SLEW_S
    SLEW_FS = 0.15                       # of full scale ...
    SLEW_S = 0.010                       # ... per this long at RATE_REF, while two packets in a row moved the input the same way (a step) ...
    SLEW_SLOW_FS = 0.15                  # ... and this otherwise: a one-packet jump that comes back is noise, not a force step. Shipped equal
                                         # (the rule is inert): SLEW_FS 0.3 with ATTACK 1.5 gave 2 ms less FH6 lag for +0.003 of 15 Hz+ noise
    ATTACK = 1.0                         # the corner is this many times higher while a stage's input is larger in magnitude than its output (a
                                         # rising force is not smoothed as a falling one: the staircase's rises come at once, its releases ease); 1.0: off
    ZETA_TAU = 0.6436                    # omega_c tau of a critically damped pair of lags (-3 dB where omega tau = 0.6436)
    GAP = 0.1                            # s between passes past which it starts again at the input
    FULL = 32767.0

    def __init__(self, full=FULL):
        self.full = full
        self.reset()

    def reset(self):
        self._arrivals = collections.deque()
        self.rate = self.RATE_REF        # packets/s, smoothed (60 until measured)
        self._rate_at = None
        self._y1 = self._y2 = self._out = None
        self._last = None
        self._xa = None                  # the input's last value (a new packet when it changes) and the direction of its last two changes
        self._dir = self._dir_prev = 0
        self._xt = None

    def packet(self, t):
        a = self._arrivals
        if a and t < a[-1]:
            a.clear()
        a.append(t)
        while a and t - a[0] > self.RATE_WINDOW:
            a.popleft()

    def _update_rate(self, t):
        last, self._rate_at = self._rate_at, t
        a = self._arrivals
        if len(a) < 8:
            return
        gaps = sorted(b - c for b, c in zip(list(a)[1:], list(a)))
        median = gaps[len(gaps) // 2]
        if median <= 0.0:
            return
        measured = min(1.0 / median, 1000.0)
        dt = min(max(t - last, 0.0), 1.0) if last is not None else 1.0
        self.rate += (measured - self.rate) * dt / (self.RATE_TAU + dt)

    def corner(self):
        """The low-pass corner (Hz)."""
        return self.corner_at(self.rate)

    @classmethod
    def corner_at(cls, rate):
        """The low-pass corner (Hz) at a packet rate (packets/s)."""
        return min(max(rate / cls.FC_RATIO, cls.FC_MIN), cls.FC_MAX)

    @classmethod
    def delay_s(cls, rate):
        """The low-pass's group delay at low frequency (s) at a packet rate: the critically damped pair's two time constants
        (8.5 ms at 60/s). The slew limit adds nothing while it does not bind."""
        return 2.0 * cls.ZETA_TAU / (2.0 * math.pi * cls.corner_at(rate))

    def slew(self, steady=True):
        """The most the output moves per second (ext_force units): the fast limit while the input's last two changes went the same way
        (`steady`), the old slow one otherwise."""
        return (self.SLEW_FS if steady else self.SLEW_SLOW_FS) * self.full / self.SLEW_S * (self.rate / self.RATE_REF)

    def step(self, t, x):
        last, self._last = self._last, t
        if self._rate_at is None or t - self._rate_at >= self.RATE_EVERY or t < self._rate_at:
            self._update_rate(t)
        if self._out is None or last is None or not 0.0 <= t - last <= self.GAP:
            self._y1 = self._y2 = self._out = self._xa = x
            self._dir = self._dir_prev = 0
            self._xt = t
            return x
        dt = t - last
        if dt <= 0.0:
            return self._out
        tau = self.ZETA_TAU / (2.0 * math.pi * self.corner())
        a = 1.0 - math.exp(-dt / tau)
        fast = 1.0 - math.exp(-dt * self.ATTACK / tau)
        self._y1 += (fast if abs(x) > abs(self._y1) else a) * (x - self._y1)
        self._y2 += (fast if abs(self._y1) > abs(self._y2) else a) * (self._y1 - self._y2)
        if x != self._xa:
            self._dir_prev, self._dir = self._dir, (1 if x > self._xa else -1)
            self._xa, self._xt = x, t
        # (two changes the same way, or one that has held a packet interval: a step; an up and back down is not)
        steady = self._dir != 0 and (self._dir == self._dir_prev or t - self._xt >= 1.0 / max(self.rate, 1.0))
        limit = self.slew(steady) * dt
        self._out += min(max(self._y2 - self._out, -limit), limit)
        return self._out


# The grip a stretch of driving shows, one definition for the engine and for scripts/ffb_laws.py (the law's tops and peaks): the upper
# envelope (80th percentile of r = front force over load in each slip bin), its top is the grip mu, the first bin reaching 97 % of the top
# (between the bin centres) is the peak slip, and the limit counts as reached when the top bin holds time and is not a still-rising last bin.
ENV_BINS = (0.0, 0.005, 0.01, 0.02, 0.03, 0.05, 0.07, 0.1, 0.13, 0.17, 0.22, 0.3, 0.4, 0.6, 1.0)      # rad
ENV_PCT = 80.0
ENV_MIN_SAMPLES = 15                     # a bin's samples (and ENV_MIN_S seconds) before it counts
ENV_MIN_S = 0.25
ENV_REACHED_S = 0.5                      # s in the top bin
ENV_RISING = 1.03                        # a last bin this far over the one before it is still rising
ENV_SHARE = 0.97
ENV_MU_BANDS = (0.7, 1.0, 1.3)            # the grip bands the peak slip is pooled over (scripts/ffb_tools.MU_BANDS)
ENV_MU_MAX = 2.0                         # a top over this is noise, not grip


def mu_band(mu):
    """The grip band's index of mu."""
    return sum(mu >= b for b in ENV_MU_BANDS)


def _percentile(values, pct):
    """numpy.percentile's linear interpolation, for a non-empty list."""
    return _percentile_sorted(sorted(values), pct)


def _percentile_sorted(v, pct):
    """The same, for a sorted list."""
    k = (len(v) - 1) * pct / 100.0
    i = int(k)
    return v[i] + (v[min(i + 1, len(v) - 1)] - v[i]) * (k - i)


def envelope(slip, r, dt, bins=ENV_BINS, min_s=ENV_MIN_S, min_n=ENV_MIN_SAMPLES):
    """([bin centres], [p80 of r], [seconds]) over the slip bins holding at least min_n samples and min_s seconds (the
    samples dt apart); None under three bins. Non-finite pairs are skipped."""
    need = max(min_n, min_s / max(dt, 1e-6))
    per = [[] for _ in range(len(bins) - 1)]
    for a, y in zip(slip, r):
        if finite(a) and finite(y) and bins[0] <= a:
            j = bisect.bisect_right(bins, a) - 1
            if j < len(per):
                per[j].append(y)
    got = [(0.5 * (bins[j] + bins[j + 1]), _percentile(v, ENV_PCT), len(v) * dt) for j, v in enumerate(per) if len(v) >= need]
    if len(got) < 3:
        return None
    return [g[0] for g in got], [g[1] for g in got], [g[2] for g in got]


class EnvelopeWindow:
    """envelope() kept incrementally: each slip bin holds its r values sorted, add and remove cost one bisect and a list shift,
    and envelope() reads each bin's quantile in O(1), so the answer is the batch function's over the values held (exactly) at the cost
    of the bins, not of the samples. A sample is removed with the (slip, r) it was added with."""

    def __init__(self, dt, bins=ENV_BINS, min_s=ENV_MIN_S, min_n=ENV_MIN_SAMPLES):
        self.bins, self.dt = bins, dt
        self.need = max(min_n, min_s / max(dt, 1e-6))
        self.per = [[] for _ in range(len(bins) - 1)]

    def _bin(self, slip):
        if finite(slip) and self.bins[0] <= slip:
            j = bisect.bisect_right(self.bins, slip) - 1
            if j < len(self.per):
                return j
        return None

    def add(self, slip, r):
        j = self._bin(slip)
        if j is not None and finite(r):
            bisect.insort(self.per[j], r)

    def remove(self, slip, r):
        j = self._bin(slip)
        if j is not None and finite(r):
            v = self.per[j]
            del v[bisect.bisect_left(v, r)]

    def envelope(self):
        """envelope()'s answer over the samples held."""
        got = [(0.5 * (self.bins[j] + self.bins[j + 1]), _percentile_sorted(v, ENV_PCT), len(v) * self.dt)
               for j, v in enumerate(self.per) if len(v) >= self.need]
        if len(got) < 3:
            return None
        return [g[0] for g in got], [g[1] for g in got], [g[2] for g in got]


def envelope_top(top, secs):
    """(k, mu, reached): the index of the envelope's top bin, the top, and whether the limit was reached there. mu None over ENV_MU_MAX."""
    k = max(range(len(top)), key=top.__getitem__)
    if not top[k] <= ENV_MU_MAX:
        return k, None, False
    return k, top[k], secs[k] >= ENV_REACHED_S and not (k == len(top) - 1 and top[k] > ENV_RISING * top[k - 1])


ENV_PEAK_MIN_S = 1.0                     # s a bin holds before it can set the peak slip (a thin tail bin over a flat top moved the 97 % line far out)
ENV_SUPPORT = 0.97                       # a bin sets the top the peak is read against only when a neighbouring bin is this near it


def envelope_peak(cen, top, share=ENV_SHARE, secs=None):
    """The slip where the envelope first reaches `share` of its top: between the bin centres (the crossing, not the centre). The top here is the
    highest bin that a neighbouring bin supports (within ENV_SUPPORT of it), not the highest bin: on a flat noisy top (gravel) one bin a few
    percent over its neighbours moved the 97 % line from 0.13 to 0.325 rad in one 2 s recompute. With `secs` (each bin's seconds) only the bins
    holding ENV_PEAK_MIN_S of them count (with fewer than two such bins, all do)."""
    if secs is not None:
        keep = [i for i, v in enumerate(secs) if v >= ENV_PEAK_MIN_S]
        if len(keep) >= 2:
            cen, top = [cen[i] for i in keep], [top[i] for i in keep]
    n = len(top)
    held = [v for i, v in enumerate(top) if any(0 <= j < n and top[j] >= ENV_SUPPORT * v for j in (i - 1, i + 1))]
    want = share * max(held or top)
    k = next(i for i, v in enumerate(top) if v >= want)
    return cen[k] if k == 0 else cen[k - 1] + (cen[k] - cen[k - 1]) * (want - top[k - 1]) / (top[k] - top[k - 1])


# Forza's peak slip in its normalised slip angle, the x = 1 of AXLE_TP_PAST: where the grip-use shape first reaches ENV_SHARE of its top, as the
# law defines the peak slip (about 0.82; the drives' own envelopes give 0.81, 36 of 39 stretches of 20261105-204107).
FORZA_SLIP_PEAK = envelope_peak([s for s, _u in GRIP_USE], [u for _s, u in GRIP_USE])


def stretch_limit(slip, r, dt, min_n=ENV_MIN_SAMPLES):
    """(mu, peak, reached) of one stretch from its |slip| and r samples, dt apart: the top of the envelope of r, and the peak slip
    from the envelope of r / mu. None without an envelope or with a top over ENV_MU_MAX; reached False when it is a floor."""
    env = envelope(slip, r, dt, min_n=min_n)
    if env is None:
        return None
    k, mu, reached = envelope_top(env[1], env[2])
    if mu is None:
        return None
    if not reached:
        return mu, None, False
    pk = envelope(slip, [y / mu for y in r], dt, min_n=min_n)
    return mu, (envelope_peak(pk[0], pk[1], secs=pk[2]) if pk else None), True
