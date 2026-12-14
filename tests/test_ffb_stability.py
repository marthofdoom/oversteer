"""The steering loop's stability with the wheel released (FH6's straight-line oscillation, 2026-12-13), and the two derivation errors
found with it. A G29 with its calibrated inertia and damping turns under the whole force: ForzaRack's through the output filter
(the telemetry loop: the game reads the wheel 8.6 ms late and sends 60 packets a second) plus the driver's aligning spring (its own
~6 ms loop, ffb_spring.DriverSpring, k_limit 0.0514). The car is a linear bicycle model at 30 m/s whose front slip, a_y and yaw rate
make the packets. Nothing here touches a real wheel or /sys."""
import math

import numpy as np
import pytest

from oversteer import ffb_engine as fe, ffb_forza as fz, ffb_spring
from tests.test_ffb_forza import fsample
from tests.test_ffb_engine import _clean_log  # noqa: F401

CAR = 'forza-fh/4259'
J = 583e-7                               # FS per deg/s^2: the G29's calibrated inertia (ffb_dyn_wheel, 20261210-140114)
B = 925e-6                               # FS per deg/s: its calibrated damping
K_LIMIT = 0.051415                       # FS per deg: the driver's k_limit
RANGE = 900.0
GAME_LAG = 0.0086                        # s: FH6's steer channel behind the wheel
DRIVER_LAG = 0.006                       # s: the driver's spring reads the wheel this late
PEAK = 3.08


class Bicycle:
    """A linear single-track car (m 1400 kg, Iz = m a b, L = WHEELBASE, b/L of the drivetrain's prior), the front force through the tyre's
    relaxation lag; left positive. It sends the front slip the force is made of (fyf / cf), relaxed, as FH6's channel is."""

    def __init__(self, v=30.0, cf=110000.0, cr=130000.0, lock=0.75, dt_name='rwd'):
        self.v, self.cf, self.cr, self.lock = v, cf, cr, lock
        self.m = 1400.0
        bl = fz.front_share(dt_name)
        self.a, self.b = fz.WHEELBASE * (1.0 - bl), fz.WHEELBASE * bl
        self.iz = self.m * self.a * self.b
        self.vy = self.r = self.fyf = self.fyr = 0.0
        self.ay = self.alpha_f = 0.0

    def step(self, steer, h):
        delta = steer * self.lock
        self.alpha_f = delta - (self.vy + self.a * self.r) / self.v
        alpha_r = -(self.vy - self.b * self.r) / self.v
        k = 1.0 - math.exp(-h / fz.relaxation_s(self.v))
        self.fyf += k * (self.cf * self.alpha_f - self.fyf)
        self.fyr += k * (self.cr * alpha_r - self.fyr)
        self.ay = (self.fyf + self.fyr) / self.m
        self.vy += h * (self.ay - self.v * self.r)
        self.r += h * (self.a * self.fyf - self.b * self.fyr) / self.iz


def released(align=True, budget=True, hold=None, seconds=30.0, release_at=26.0, kick=6.0, measured=True):
    """The wheel under the force: the hands steer a slow weave (the slip gain is learnt), hold the wheel at `kick` degrees left, let go at
    `release_at`. Returns (times, wheel angle deg) after the release; `hold`: a function of time for the hands (None: the weave). The
    packets' steer has FH6's 255 steps; `measured`: the rack reads the wheel's position (RackForce.wheel_pos) as the engine gives it."""
    rack = fe.ForzaRack()
    rack.wheel_peak, rack.wheel_range, rack.wheel_slope = PEAK, RANGE, 1.0
    rack.align_on, rack.align_k_limit = align, K_LIMIT
    rack.wheel_damping = B if budget else None
    target = [0.0, 0.0, 0.0]

    def write(theta, k, tau):
        target[:] = [theta, k, tau]
    rack.align_writer = write
    car, of, spring = Bicycle(), fz.OutputFilter(fe.FULL), ffb_spring.DriverSpring()
    h, pkt = 0.001, 1.0 / 60.0
    hist = []                                    # (t, wheel angle)
    theta, omega, x, next_pkt = 0.0, 0.0, 0.0, 0.0
    out_t, out_th = [], []
    n = int(seconds / h)
    for i in range(n):
        t = i * h
        hist.append((t, theta))

        def seen(lag):
            j = max(0, len(hist) - 1 - int(round(lag / h)))
            return hist[j][1]
        car.step(seen(GAME_LAG) / (RANGE / 2.0), h)
        if t >= next_pkt:
            next_pkt += pkt
            rack.wheel_pos = seen if measured else None
            s = fsample(t, speed=car.v, ay=car.ay, yaw=car.r, cs=0.05, car=CAR,
                        steer=round(seen(GAME_LAG) / (RANGE / 2.0) * 127.0) / 127.0, slip_angle=(car.fyf / car.cf / fe.ForzaRack.SLIP_RAD,) * 2 + (0.0, 0.0))
            rack.feed(t, s, None)
            rack._now = t
            x = rack.force(s)
            of.packet(t)
        force = of.step(t, x) / fe.FULL
        force += spring.force(target[0], seen(DRIVER_LAG), target[1] if align else 0.0, target[2], K_LIMIT, h)
        if t < release_at:
            want = hold(t) if hold else (10.0 * math.sin(2.0 * math.pi * 0.4 * t) if t < release_at - 3.0 else kick)
            theta, omega = want, 0.0             # (the hands hold the wheel where they want it)
            continue
        omega += h * (force - B * omega) / J
        theta += h * omega
        out_t.append(t)
        out_th.append(theta)
    return np.array(out_t), np.array(out_th), rack


def band_rms(t, th, a, b):
    m = (t >= a) & (t < b)
    y = th[m] - th[m].mean()
    return float(np.sqrt(np.mean(y * y)))


def test_a_released_wheel_at_30_ms_settles_and_does_not_ring():
    t, th, rack = released()
    assert rack.ready and rack._fy_slip
    first, mid, last = band_rms(t, th, 26.1, 27.0), band_rms(t, th, 28.0, 29.0), band_rms(t, th, 29.0, 30.0)
    assert last < 0.05 and last < 0.05 * first and last < mid     # no sustained oscillation: 3 s after the release it has died away
    # (with the 255-step steer channel as the spring's angle instead of the measured position it was a 0.9-1.2 deg limit cycle, the 8-bit
    # channel's own)
    # (the car sends its relaxed front slip, as FH6 does: ForzaRack._lagged_slip; the 4 Hz band still dies away, halving each second)
    assert fault_band(t, th, 29.0, 30.0) < 0.01 and fault_band(t, th, 29.0, 30.0) < 0.6 * fault_band(t, th, 28.0, 29.0)


def test_the_same_loop_without_the_spring_or_the_budget_rings_the_fault_reproduced():
    # (the guard is about the fix: the loop the fault came from still rings here, at its 4 Hz, so the test above is not vacuous)
    t, th, _ = released(align=False, budget=False)
    assert band_rms(t, th, 29.0, 30.0) > 0.5
    m = t > 27.0
    f, p = np.fft.rfftfreq(m.sum(), 0.001), np.abs(np.fft.rfft(th[m] - th[m].mean()))
    assert 3.0 < f[np.argmax(p)] < 6.0


def fault_band(t, th, a, b):
    """rms (deg) of the wheel's 2.5-8 Hz motion over [a, b)."""
    from scipy.signal import butter, sosfiltfilt
    y = sosfiltfilt(butter(2, [2.5, 8.0], btype='band', fs=1000.0, output='sos'), th)
    m = (t >= a) & (t < b)
    return float(np.sqrt(np.mean(y[m] ** 2)))


def test_the_budget_alone_takes_most_of_the_ring_out_while_the_spring_is_held_off():
    # (the safety net, not the fix: with the spring held off, e.g. while the wheel position check waits, the whole stiffness is in the
    # loop; the budget's prediction leaves a small residue at 4 Hz, a sixth of the unprotected loop's)
    t, th, rack = released(align=False, budget=True)
    t0, th0, _ = released(align=False, budget=False)
    assert rack.pb_cut > 0.0
    assert fault_band(t, th, 29.0, 30.0) < 0.25 * fault_band(t0, th0, 29.0, 30.0)
    # and with the spring on the budget takes only what is over the driver's limit
    _t, _th, on = released(seconds=26.5)
    assert on.pb_cut < rack.pb_cut


def test_the_spring_carries_the_slip_laws_tangent():
    _t, _th, rack = released(seconds=26.5)
    s = rack._kp_at[0]
    torque, stiff = rack._align_law(s, rack._slip(s))
    # the slip law's own slope: m (b/L) gain sech^2 / (S SLIP_RAD) on the trail (caster + tp), at the straight ahead
    gain = min(max(rack._gain_xy / rack._gain_xx, -2.0 * abs(rack.SLIP_GAIN0)), 0.0)
    x = math.tanh(rack._sa_value / rack.SLIP_SCALE)
    dfy = rack.mass * fz.front_share('rwd') * gain * (1.0 - x * x) / (rack.SLIP_SCALE * rack.SLIP_RAD)
    assert dfy > 0.0
    mu, blend = rack._limit_grip.play(rack._now)
    trail = fz.CASTER + fz.axle_trail(mu, None, 0.0, blend)
    assert stiff == pytest.approx(trail * dfy, rel=0.1)


# -- the two derivation errors --

def test_the_yaw_term_is_not_counted_twice_in_the_fast_band():
    """Where _fast_ay's changes are the front slip's they are Fy_f / (m b/L) already: a yaw acceleration that comes with no slip change and no
    a_y change moves Newton's Fy_f only by its slow (AY_LEVEL_S) part, where without the slip channel it moves it by a rdot whole."""
    def run(slip):
        rack = fe.ForzaRack()
        rack.reset(CAR)
        t, out = 0.0, None
        for i in range(1800):                  # 30 s of a weave: the slip gain is learnt
            t = i / 60.0
            sa = -0.1 * math.sin(2.0 * math.pi * 0.5 * t)
            s = fsample(t, ay=13.5 * math.tanh(sa / 0.5) * -1.0, yaw=0.0, slip_angle=(sa, sa, 0.0, 0.0) if slip else None)
            rack.feed(t, s, None)
        base = rack._newton_fy(s, s.accel[1])
        # one packet later: the same slip and a_y, the yaw rate stepped (rdot 1.2 rad/s^2)
        t += 1.0 / 60.0
        s2 = fsample(t, ay=s.accel[1], yaw=0.02, slip_angle=s.slip_angle)
        rack.feed(t, s2, None)
        return rack, rack._newton_fy(s2, s2.accel[1]) - base
    rack, moved = run(True)
    a = fz.WHEELBASE * (1.0 - fz.front_share('rwd'))
    whole = rack.mass * fz.front_share('rwd') * a * rack.rdot_tyre
    assert rack._fy_slip
    assert abs(moved) < 0.1 * abs(whole)               # only the level's band of it: dt / AY_LEVEL_S of the step
    rack2, moved2 = run(False)
    assert not rack2._fy_slip
    # without the slip channel _fast_ay's changes are the yaw rate's (v r, a_y-like): the yaw term goes in whole
    assert abs(moved2) > 0.5 * abs(rack2.mass * fz.front_share('rwd') * a * rack2.rdot_tyre)


def test_fh6s_slip_is_played_without_a_second_relaxation():
    # (FH6's front slip channel already lags the kinematic slip by sigma / V and its own force follows it with none: ForzaRack._lagged_slip)
    rack = fe.ForzaRack()
    rack.reset(CAR)
    for i, (v, slip) in enumerate(((22.0, 0.0), (22.0, 1.0), (4.4, -0.3))):
        assert rack._lagged_slip(fsample(i * 0.017, speed=v), slip) == slip


def test_a_step_of_the_steer_channel_is_not_a_speed_the_measured_position_is():
    # (the budget's rate: the steer channel's over the last two samples, a step of its 255 is spread; the measured position's over one)
    def rates(fine):
        rack, out = fe.RackForce(), []
        for i, theta in enumerate((0.0, 0.0, 3.54, 3.54, 3.54)):
            rack._now = i / 60.0
            out.append(rack._track_angle(object(), theta, 0.0, 0.0, 0.0, fine)[2])
        return out
    assert rates(True)[2] == pytest.approx(3.54 * 60.0) and rates(True)[3] == 0.0
    assert rates(False)[2] == pytest.approx(3.54 * 30.0) and rates(False)[3] == pytest.approx(3.54 * 30.0)
    assert rates(False)[4] == 0.0
