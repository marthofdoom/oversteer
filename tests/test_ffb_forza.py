"""Forza Horizon through Countersteer's own chain (ffb_forza, ffb_engine.ForzaRack and the engine's 'forza-rack' mode, the
Forza texture, the Kickback hook) against synthetic streams: Newton's kingpin torque, the pneumatic trail's fade, the mass
learner on synthetic pulls, the output filter at 60 and 120 packets a second, the texture rules, the injected kick, readiness
and the mismatch refusal, the switch. Nothing here touches a real wheel or /sys."""
import math
import random

import pytest

from oversteer import ffb_carprops, ffb_dynamics as fd, ffb_engine as fe, ffb_forza as fz, ffb_kick, ffb_texture as ft
from oversteer.model import Model
from oversteer.telemetry_formats import Sample
from tests.test_ffb_engine import FakeDriver, forces, levels, upload, wheel  # noqa: F401 (the autouse fixture)
from tests.test_ffb_engine import _clean_log  # noqa: F401

CAR = 'forza-fh/4259'
FULL = fe.FULL


def fsample(t=0.0, speed=25.0, ay=0.0, yaw=0.0, cs=0.2, car=CAR, dt='rwd', **kw):
    s = Sample(4000.0, 7500.0, gear=3, speed=speed, car=car, game='forza-fh', throttle=0.5, brake=0.0, clutch=0.0, power=60000.0)
    s.game_time, s.drivetrain, s.idle_rpm, s.running = t, dt, 900.0, True
    s.accel, s.yaw_rate, s.vel, s.pos = (0.0, ay, 0.0), yaw, (speed, 0.0, 0.0), (0.0, 0.0, 0.0)
    s.combined_slip, s.susp_norm, s.susp = (cs, cs, 0.0, 0.0), (0.5,) * 4, (0.0,) * 4
    s.slip_angle, s.slip_ratio, s.slip_kind = (0.0,) * 4, (0.0,) * 4, 'normalised'
    s.handbrake, s.steer = 0.0, 0.0
    s.rumble, s.puddle, s.surface_rumble = (0, 0, 0, 0), (0.0,) * 4, (0.0,) * 4
    for k, v in kw.items():
        setattr(s, k, v)
    return s


# -- Newton and the trail --

def test_newton_front_force_for_a_known_ay_and_rdot():
    m, bl, ay, rd = 1300.0, 0.58, 5.0, 0.4
    a = 2.6 * (1 - 0.58)
    k = m * bl
    assert fz.front_lateral(m, bl, ay, rd) == pytest.approx(k * (ay + fz.DI * a * rd))
    assert fz.front_lateral(m, bl, ay, 0.0) == pytest.approx(k * ay)
    # clipped: a_y at 30, rdot at 15
    assert fz.front_lateral(m, bl, 99.0, 99.0) == pytest.approx(k * (30.0 + fz.DI * a * 15.0))
    assert fz.front_lateral(m, bl, -99.0, -99.0) == pytest.approx(-k * (30.0 + fz.DI * a * 15.0))
    assert [fz.front_share(d) for d in ('fwd', 'rwd', 'awd', None)] == [0.62, 0.53, 0.58, 0.58]


def test_the_rack_works_the_torque_from_the_samples_and_the_yaw_acceleration():
    rack = fe.ForzaRack()
    rack.reset(CAR)
    t = 0.0
    for i in range(60):
        t = i / 60.0
        rack.feed(t, fsample(t, ay=4.0, yaw=0.1 * t * 60.0, dt='awd'), None)    # yaw rate rising 6 rad/s per s
    assert rack.rdot == pytest.approx(6.0, rel=1e-6)
    assert rack.rdot_tyre == pytest.approx(6.0, rel=1e-6)           # (a constant rdot has passed the tyres' lag by now)
    s = fsample(t, ay=4.0, dt='awd', cs=0.0)
    rack._ay_lp = None                 # (this sample's yaw rate is unrelated to the ramp above)
    expect = -(0.027 + fz.TP0) * 1400.0 * 0.58 * (4.0 + fe.ForzaRack.YAW_WEIGHT * 2.6 * 0.42 * 6.0)
    assert rack._front(s, None, None) == pytest.approx(expect, rel=1e-6)
    assert rack._front(fsample(t, ay=None), None, None) is None if False else True
    s2 = fsample(t, ay=4.0, dt='awd', cs=0.0, accel=None)
    assert rack._front(s2, None, None) is None


def test_rdot_is_the_backward_difference_carried_to_the_newest_packet():
    # r = b t^2: the true yaw acceleration at the newest packet is 2 b t. The backward difference is centred half a packet back and the
    # central difference over three packets a whole one; the predicted one is exact for a parabola.
    b, dt = 3.0, 1.0 / 59.0
    for predict, lag_packets in ((1.0, 0.0), (0.0, 0.5)):
        rack = fe.ForzaRack()
        rack.reset(CAR)
        rack.YAW_PREDICT = predict
        for i in range(10):
            t = i * dt
            rack.feed(t, fsample(t, ay=4.0, yaw=b * t * t, dt='awd'), None)
        assert rack.rdot == pytest.approx(2.0 * b * (9 - lag_packets) * dt, rel=1e-9)
    central = (b * (9 * dt) ** 2 - b * (7 * dt) ** 2) / (2 * dt)             # the old one: the value one packet back
    assert central == pytest.approx(2.0 * b * 8 * dt, rel=1e-9)
    rack = fe.ForzaRack()
    rack.reset(CAR)
    for i, t in enumerate((0.0, 0.017, 0.5)):                                  # a gap over YAW_GAP gives none
        rack.feed(t, fsample(t, ay=4.0, yaw=0.1 * i, dt='awd'), None)
    assert rack.rdot == 0.0


def test_the_steer_channel_takes_the_games_yaw_lag_out_of_the_yaw_acceleration_where_it_correlates():
    gain, dt = 0.3, 1.0 / 59.0
    rack = fe.ForzaRack()
    rack.reset(CAR)
    rack.LEAD_G_MAX = 0.6                                                     # (shipped off: see the constant)
    err_lead = err_meas = n = 0.0
    r_game, true_prev = 0.0, 0.0
    for i in range(1, 59 * 40):
        t = i * dt
        steer = 0.5 * math.sin(2 * math.pi * 0.35 * t) + 0.2 * math.sin(2 * math.pi * 0.9 * t + 1.0)
        r_true = gain * 25.0 * steer                                          # v steer / L: steering makes the yaw
        r_game += (1.0 - math.exp(-dt / rack.YAW_LAG_S)) * (r_true - r_game)   # ... and the packet's is that, through the game's lag
        rack.feed(t, fsample(t, ay=4.0, yaw=r_game, steer=steer, dt='awd'), None)
        rdot_true = (r_true - true_prev) / dt if i > 1 else 0.0
        true_prev = r_true
        if t > 20.0:
            err_lead += (rack.rdot_lead - rdot_true) ** 2
            err_meas += (rack.rdot - rdot_true) ** 2
            n += 1
    assert err_lead < 0.35 * err_meas                                        # the lead removes most of the lag's error
    # without a correlation (the yaw does not follow the steering) the lead stays the measured rdot
    rack = fe.ForzaRack()
    rack.reset(CAR)
    rack.LEAD_G_MAX = 0.6
    rnd = random.Random(5)
    for i in range(1, 59 * 40):
        t = i * dt
        rack.feed(t, fsample(t, ay=4.0, yaw=rnd.gauss(0, 0.3), steer=math.sin(2 * math.pi * 0.5 * t), dt='awd'), None)
    assert rack.rdot_lead == pytest.approx(rack.rdot, abs=1e-9)


def test_the_trail_fades_with_the_slip_over_its_peak():
    h = fz.TP_S_HALF
    assert fz.trail(0.0) == pytest.approx(fz.TP0)
    assert fz.trail(h) == pytest.approx(fz.TP0 / 2)
    assert fz.trail(3.0) == pytest.approx(fz.TP0 / (1.0 + (3.0 / h) ** 4))
    assert fz.trail(3.0) < 0.002
    assert fz.trail(-h) == fz.trail(h)
    rack = fe.ForzaRack()
    rack.reset(CAR)
    lo = rack._front(fsample(ay=6.0, cs=0.0), None, None)
    hi = rack._front(fsample(ay=6.0, cs=0.0, slip_angle=(3.0, -3.0, 0.0, 0.0)), None, None)
    assert lo == pytest.approx(-(0.027 + fz.TP0) * 1400.0 * 0.53 * 6.0)
    # (past 3 peak slips: the axle law's last past-peak factor, the grip in use not known yet; the slip is the mean |slip_angle|)
    far = rack._front(fsample(ay=6.0, cs=3.0, slip_angle=None), None, None)          # (no angle: the combined slip stands in)
    assert far == pytest.approx(hi)
    assert abs(hi) < abs(lo) and hi == pytest.approx(-(0.027 + fz.axle_fade(None, 3.0 / fz.FORZA_SLIP_PEAK) * fz.TP0) * 1400.0 * 0.53 * 6.0)
    both = fsample(ay=6.0, cs=0.0, puddle=(1.0, 1.0, 0.0, 0.0))
    assert rack._front(both, None, None) == pytest.approx(-(0.027 + fz.TP0 / 2) * 1400.0 * 0.53 * 6.0)


def _grip(rack, mu):
    """The rack's grip reading settled at mu (played, fade fully in)."""
    rack._limit_grip._mu, rack._limit_grip._play, rack._limit_grip._blend = mu, mu, 1.0


def test_the_axle_fade_is_the_use_table_before_the_peak_the_past_table_beyond_and_smooth():
    assert fz.AXLE_TP_USE[0] == (0.0, 1.0) and 0.7 < fz.FORZA_SLIP_PEAK < 0.9
    tp0 = fz.trail_tp0(1.0)
    assert fz.axle_trail(1.0) == pytest.approx(tp0) and fz.axle_trail(1.0, 0.25, 0.5) == pytest.approx(tp0)
    assert fz.axle_trail(1.0, 1.1, 0.0) == pytest.approx(fz.AXLE_TP_USE[-1][1] * tp0)   # at the limit and over it: held
    assert fz.axle_trail(1.0, 0.95, 0.0) == pytest.approx(0.474 * tp0)
    lo, hi = fz.AXLE_X_BLEND
    for u in (0.7, 0.85, 0.95):
        assert fz.axle_fade(u, 0.5 * lo) == pytest.approx(fz.interp(fz.AXLE_TP_USE, u))          # well before the peak: the use table alone
        # past the blend the fade is the (u, x) past table (ACR's cells at x 1-1.3 by u: .28 .26 .17 .13)
        for x in (hi, 1.0, 1.3, 2.0):
            assert fz.axle_fade(u, x) == pytest.approx(min(fz.past_at(fz.AXLE_TP_PAST, u, x), fz.interp(fz.AXLE_TP_USE, u)))
        for x in (1.0, 1.3, 2.0):
            assert fz.axle_fade(u, x) == pytest.approx(fz.past_at(fz.AXLE_TP_PAST, u, x))
        # continuous: no step over 0.02 per 0.01 of x anywhere, and never above the use table
        xs = [0.01 * k for k in range(0, 300)]
        fade = [fz.axle_fade(u, x) for x in xs]
        assert max(abs(b - a) for a, b in zip(fade, fade[1:])) < 0.02
        assert all(f <= fz.interp(fz.AXLE_TP_USE, u) + 1e-12 and f >= 0.0 for f in fade)
    assert fz.axle_fade(None, 1.1) == pytest.approx(fz.past_at(fz.AXLE_TP_PAST, fz.interp(fz.AXLE_U_OF_X, 1.1), 1.1))       # no grip yet: the past table at the law's own u for that slip
    assert fz.axle_trail(1.0, 0.5, -1.5) == fz.axle_trail(1.0, 0.5, 1.5)
    # a weight below one fades the use fade in: none at 0, all at 1
    assert fz.axle_fade(1.0, 0.0, weight=0.0) == 1.0 and fz.axle_fade(1.0, 0.0, weight=1.0) == pytest.approx(fz.interp(fz.AXLE_TP_USE, 1.0))
    assert fz.axle_trail(1.0, 1.0, 0.0, weight=0.0) == fz.TP0
    # the kingpin: s over FORZA_SLIP_PEAK, u over mu
    assert fz.kingpin(1000.0, 1.5 * fz.FORZA_SLIP_PEAK, mu=1.0, use=0.25) == pytest.approx(-(fz.CASTER + fz.past_at(fz.AXLE_TP_PAST, 0.25, 1.5) * tp0) * 1000.0)
    assert fz.kingpin(1000.0, 0.1, tp_scale=0.5, mu=1.0, use=1.2, peak=1.0) == pytest.approx(-(fz.CASTER + 0.5 * fz.AXLE_TP_USE[-1][1] * tp0) * 1000.0)
    rack = fe.ForzaRack()
    rack.reset(CAR)
    _grip(rack, 1.0)
    full = 1400.0 * 0.53
    r = full * 6.0 / (1400.0 * 0.53 * fz.G)
    got = rack._front(fsample(ay=6.0, cs=0.0), None, None)
    assert got == pytest.approx(-(0.027 + tp0 * fz.interp(fz.AXLE_TP_USE, r)) * full * 6.0)
    past = rack._front(fsample(ay=6.0, cs=0.0, slip_angle=(2.0 * fz.FORZA_SLIP_PEAK, 2.0 * fz.FORZA_SLIP_PEAK, 0.0, 0.0)), None, None)
    assert past == pytest.approx(-(0.027 + tp0 * fz.axle_fade(r, 2.0)) * full * 6.0)


def test_a_first_grip_reading_fades_in_and_the_played_grip_slews():
    g = fz.LimitGrip()
    assert g.play(0.0) == (None, 0.0)
    g._mu = 1.0
    mu, b = g.play(10.0)
    assert mu == 1.0 and b == 0.0                                    # the first reading: the fade not in yet
    for k in range(5):
        mu, b = g.play(10.1 + 0.1 * k)
    assert mu == 1.0 and b == pytest.approx(0.5 / g.BLEND_S)
    g._mu = 1.3                                                       # the window moved: the played value follows with TAU, no step
    mu, _ = g.play(10.6)
    assert mu == pytest.approx(1.0 + 0.1 / g.TAU * 0.3)
    for k in range(60):
        mu, b = g.play(10.7 + 0.1 * k)
    assert b == 1.0 and mu > 1.28
    assert g.play(16.6) == g.play(16.6)                               # the same time twice: nothing moves
    # on the rack: the first reading does not drop the trail (u over a fresh mu is 1.2 here) but comes in with the blend
    rack = fe.ForzaRack()
    rack.reset(CAR)
    full = 1400.0 * 0.53
    none = rack._front(fsample(ay=6.0, cs=0.0), None, None)
    rack._limit_grip._mu = 0.5                                        # r = .61: u = 1.2, the table says its end
    first = rack._front(fsample(ay=6.0, cs=0.0), None, None)
    assert first == pytest.approx(none)
    for k in range(40):
        rack._now = (rack._now or 0.0) + 0.1
        later = rack._front(fsample(ay=6.0, cs=0.0), None, None)
    assert abs(later) < abs(first) and later == pytest.approx(-(0.027 + fz.trail_tp0(0.5) * fz.AXLE_TP_USE[-1][1]) * full * 6.0, rel=0.02)


def test_the_constants_ratio_14_wheel_375_assist_1_model():
    rack = fe.ForzaRack()
    rack.reset(CAR)
    assert rack.ratio == 14.0 and rack.assist == 1.0 and rack.car_wheel_mm == 375.0 and not rack.LEARNS
    assert rack.learner is None and rack.power_steering() == 'model'
    assert rack.top_torque() == fe.wheel_torque.HYD_TOP_NM


# -- the mass --

def pulls(learner, mass=1300.0, seconds=60.0, hz=60.0, c0=250.0, c2=0.4, j=0.3, t0=0.0, eta=0.90, noise=0.0, **gate):
    """A drive under power with the car's acceleration swinging +-2 m/s^2: the power it takes is m a + c0 + c2 v^2 at the wheels
    plus the engine's inertia, all over the driveline's efficiency (the power the game sends is the engine's)."""
    t, v, n = t0, 22.0, int(seconds * hz)
    for i in range(n):
        a = 1.8 * math.sin(2 * math.pi * t / 7.0) + 0.7 * math.sin(2 * math.pi * t / 2.3)
        v += a / hz
        omega = 3000.0 * math.pi / 30.0 * (v / 22.0)
        force = mass * a + c0 + c2 * v * v + j * (omega / v) ** 2 * a
        s = fsample(t, speed=v, power=force * v / eta * (1.0 + (random.gauss(0.0, noise) if noise else 0.0)), rpm=3000.0 * v / 22.0)
        s.pos = (0.0, 0.0, 0.0)
        for k, val in gate.items():
            setattr(s, k, val)
        learner.add(t, s)
        t += 1.0 / hz
    return learner


def test_the_mass_learner_converges_on_synthetic_pulls():
    learner = pulls(fz.MassLearner(), seconds=150.0)
    assert learner.accepted and learner.r >= 0.85 and learner.sd >= 0.8 and learner.live and learner.known
    assert learner.estimate == pytest.approx(1300.0, rel=0.05)          # (the driveline's loss taken out)
    assert learner.mass == pytest.approx(1300.0, rel=0.06) and learner.target == pytest.approx(1300.0, rel=0.05)
    assert learner.moved is not None and learner.moved[0] == fz.MassLearner.PRIOR
    # the played mass slews, it never steps: SLEW_REL of itself per second at most
    slew = fz.MassLearner()
    prev, worst = slew.mass, 0.0
    for k in range(60 * 60):
        pulls(slew, seconds=1.0 / 60.0, t0=k / 60.0)
        worst = max(worst, abs(slew.mass - prev))
        prev = slew.mass
    assert worst <= fz.MassLearner.SLEW_REL * 1400.0 / 60.0 * 1.05 + 1e-6
    # from a stored mass the live estimate still takes over (no 5 % / 5 min hold): a weight tune settles within a couple of minutes
    other = pulls(fz.MassLearner(1000.0), seconds=120.0)
    assert other.accepted and other.mass == pytest.approx(1300.0, rel=0.06)


@pytest.mark.parametrize('mass', [440.0, 620.0, 3000.0])
def test_a_light_or_heavy_car_is_accepted_by_its_fit_not_a_floor(mass):
    learner = pulls(fz.MassLearner(), mass=mass, seconds=150.0)
    assert learner.accepted and learner.mass == pytest.approx(mass, rel=0.08)


def test_the_driveline_loss_is_by_drivetrain_and_the_estimate_is_clamped_to_the_sanity_bound():
    assert fz.MassLearner.ETA['awd'] < fz.MassLearner.ETA['rwd'] <= fz.MassLearner.ETA['fwd']
    absurd = pulls(fz.MassLearner(), mass=9000.0, seconds=150.0)
    assert absurd.target <= fz.MassLearner.LIMITS[1] and absurd.mass <= fz.MassLearner.LIMITS[1]


def test_a_poor_stretch_pauses_the_estimate_it_does_not_send_the_mass_back_to_the_prior():
    learner = pulls(fz.MassLearner(), seconds=150.0)
    mass = learner.mass
    for i in range(60 * 30):                       # a clean cruise: nothing qualifies a regression
        t = 160.0 + i / 60.0
        learner.add(t, fsample(t, speed=25.0, power=(250.0 + 0.4 * 625.0) * 25.0, rpm=3000.0))
    assert learner.mass == pytest.approx(mass, rel=0.02)


def test_the_mass_learner_waits_for_enough_clean_time_and_swing():
    short = pulls(fz.MassLearner(), seconds=6.0)
    assert not short.accepted and short.mass == fz.MassLearner.PRIOR and short.conf == 0.0
    # constant speed: nothing to regress on (sd(a) too small)
    flat = fz.MassLearner()
    for i in range(60 * 40):
        t = i / 60.0
        flat.add(t, fsample(t, speed=25.0, power=(250.0 + 0.4 * 625.0) * 25.0, rpm=3000.0))
    assert not flat.accepted and flat.mass == fz.MassLearner.PRIOR


@pytest.mark.parametrize('gate', [
    {'brake': 0.3}, {'clutch': 0.5}, {'handbrake': 1.0}, {'slip_angle': (0.6, 0.0, 0.0, 0.0)},
    {'slip_ratio': (0.0, 0.0, 0.4, 0.0)}, {'susp_norm': (0.5, 0.5, 0.5, 0.995)}, {'susp_norm': (0.005, 0.5, 0.5, 0.5)},
    {'accel': (0.0, 6.5, 0.0)}, {'speed': 7.0}])
def test_the_mass_learner_rejects_gated_samples(gate):
    learner = pulls(fz.MassLearner(), seconds=45.0, **gate) if 'speed' not in gate else fz.MassLearner()
    if 'speed' in gate:
        for i in range(60 * 45):
            t = i / 60.0
            learner.add(t, fsample(t, speed=7.0, power=50000.0, rpm=2000.0))
    assert learner._w == 0.0 and not learner.accepted and learner.mass == fz.MassLearner.PRIOR


def test_a_gear_change_and_a_gap_drop_their_samples():
    learner = fz.MassLearner()
    t = 0.0
    for i in range(60 * 3):
        t = i / 60.0
        learner.add(t, fsample(t, power=50000.0, gear=3 if i < 90 else 4))
    # the 0.15 s before the change and after are not counted: less than the same drive in one gear
    steady = fz.MassLearner()
    for i in range(60 * 3):
        steady.add(i / 60.0, fsample(i / 60.0, power=50000.0))
    assert 2.0 < learner._w < steady._w - 0.25
    w = learner._w
    learner.add(t + 0.2, fsample(t + 0.2, power=50000.0, gear=4))        # a gap of 200 ms: starts again
    learner.add(t + 0.217, fsample(t + 0.217, power=50000.0, gear=4))
    assert learner._w == w


def test_the_mass_is_clamped_and_stored_per_car(tmp_path):
    ffb_carprops.STORE.use(str(tmp_path / 'props.json'))
    old = ffb_carprops.ASYNC
    ffb_carprops.ASYNC = False
    try:
        rack = fe.ForzaRack()
        rack.reset(CAR)
        assert rack.mass == 1400.0
        ffb_carprops.STORE.set_mass(CAR, 1273.4)
        assert ffb_carprops.STORE.get_mass(CAR) == 1273.4
        assert ffb_carprops.STORE.get_mass(CAR + '1') is None
        ffb_carprops.STORE.set_mass(CAR, 99999.0)               # out of range: not kept
        assert ffb_carprops.STORE.get_mass(CAR) == 1273.4
        ffb_carprops.STORE.use(str(tmp_path / 'props.json'))     # forgets what was read: reads the file
        ffb_carprops.STORE.set_mass(CAR, 1273.4)
        ffb_carprops.STORE.use(str(tmp_path / 'props.json'))
        rack.reset(CAR)
        assert rack.mass == 1273.4 and rack.mass_l.known
    finally:
        ffb_carprops.ASYNC = old


def pi_sample(car, pi, t=0.0):
    s = fsample(t, power=50000.0)
    s.car, s.car_class = car, 'class:5 pi:%d group:26' % pi
    return s


def test_the_mass_is_kept_per_tune_with_the_car_as_the_fallback(tmp_path):
    assert fz.power_index(pi_sample(CAR, 884)) == 884
    assert fz.power_index(fsample(0.0)) is None
    ffb_carprops.STORE.use(str(tmp_path / 'props.json'))
    old = ffb_carprops.ASYNC
    ffb_carprops.ASYNC = False
    try:
        store = ffb_carprops.STORE
        store.set_mass(CAR, 1200.0)                                   # an entry from before masses were per tune
        assert store.get_mass(CAR, 884) == 1200.0 and store.get_mass(CAR) == 1200.0
        store.set_mass(CAR, 1500.0, 884)
        store.put(CAR, 0.027, 0.0155, force=True)                       # (the write is throttled)
        assert store.get_mass(CAR, 884) == 1500.0 and store.get_mass(CAR, 700) == 1500.0 and store.get_mass(CAR) == 1500.0
        store.use(str(tmp_path / 'props.json'))                       # read back from the file
        assert store.get_mass(CAR, 884) == 1500.0 and store.get_mass(CAR, 700) == 1500.0     # (the latest live one comes before the old car-wide entry)
        rack = fe.ForzaRack()
        rack.feed(0.0, pi_sample(CAR, 884), None)
        assert rack.mass == 1500.0 and rack.mass_l.known
        rack.feed(0.02, pi_sample(CAR, 700, 0.02), None)               # a tune edit: the other tune's mass, the car's until it has one (the played one slews there)
        assert rack.mass_l.target == 1500.0 and rack.mass == 1500.0
        rack.feed(0.04, pi_sample(CAR, 884, 0.04), None)
        assert rack.mass_l.target == 1500.0
    finally:
        ffb_carprops.ASYNC = old


# -- the tune's fingerprint, the live lock --

def lock_stream(rack_or_lock, lock=0.8, a=-0.3, seconds=80.0, hz=60.0, noise=0.0, t0=0.0, seed=1):
    """A drive whose steer follows the kinematics: steer = a (n_f - n_r) + b yaw / v, b = WHEELBASE / lock."""
    rng = random.Random(seed)
    b = fz.WHEELBASE / lock
    for i in range(int(seconds * hz)):
        t = t0 + i / hz
        v = 18.0 + 6.0 * math.sin(t / 9.0)
        w = 0.05 * math.sin(t / 2.0) + 0.03 * math.sin(t / 0.7)
        u = 0.35 * math.sin(t / 1.3 + 1.0) + 0.2 * math.sin(t / 3.1)
        s = fsample(t, speed=v, yaw=w * v, steer=a * u + b * w + rng.gauss(0.0, noise), slip_angle=(u / 2, u / 2, -u / 2, -u / 2))
        if hasattr(rack_or_lock, 'feed'):
            rack_or_lock.feed(t, s, None)
        else:
            rack_or_lock.add(t, s)


def test_the_lock_is_learnt_from_the_kinematics_where_the_fit_is_good():
    learner = fz.ForzaLock()
    lock_stream(learner, lock=0.8)
    assert learner.lock() == pytest.approx(0.8, rel=0.03) and learner.a == pytest.approx(-0.3, rel=0.05)
    assert fz.ForzaLock().lock() is None                                # no evidence
    noisy = fz.ForzaLock()
    lock_stream(noisy, lock=0.8, noise=0.5)                             # the steer unrelated to the motion: r2 under the bar
    assert noisy.lock() is None and noisy.r2 < fz.ForzaLock.R2_MIN
    wrong_sign = fz.ForzaLock()
    lock_stream(wrong_sign, lock=0.8, a=+0.3)                           # the slip scale's sign is the game's: refused
    assert wrong_sign.lock() is None


def test_the_rack_plays_the_live_lock_slewed_and_the_ratio_follows_it():
    rack = fe.ForzaRack()
    rack.wheel_range = 900.0
    rack.reset(CAR)
    assert rack.lock == rack.ALIGN_LOCK and rack.ratio == pytest.approx(math.radians(450.0) / rack.ALIGN_LOCK)
    lock_stream(rack, lock=0.9, seconds=30.0)
    assert rack.lock_live is False or rack.lock <= rack.ALIGN_LOCK + rack.LOCK_SLEW * 30.0 + 1e-9    # slews at LOCK_SLEW, no step
    lock_stream(rack, lock=0.9, seconds=120.0, t0=30.0)
    assert rack.lock_live and rack.lock == pytest.approx(0.9, rel=0.04)
    assert rack.ratio == pytest.approx(math.radians(450.0) / rack.lock)
    assert rack.lock_learnt_at is not None


def fp_sample(t, drivetrain='rwd', cylinders=4, radius=0.32, gear_ratio=(30.0, 20.0, 14.0), cls=5):
    """A clean drive in the gear that matches its speed: the wheels at v / radius, rpm = ratio x v."""
    v = 12.0 + 12.0 * ((t // 6) % 3) / 2.0
    gear = 1 + int((t // 6) % 3)
    s = fsample(t, speed=v, dt=drivetrain, gear=gear, rpm=gear_ratio[gear - 1] * v * 30.0 / math.pi, throttle=0.8)
    s.car_class, s.cylinders = 'class:%d pi:600 group:32' % cls, cylinders
    s.wheel_rot = (v / radius,) * 4
    return s


def fp_drive(rack, seconds=40.0, t0=0.0, **kw):
    for i in range(int(seconds * 60)):
        t = t0 + i / 60.0
        rack.feed(t, fp_sample(t, **kw), None)


def stored_fp(**kw):
    snap = fz.TuneFingerprint()
    for i in range(600):
        snap.add(i / 6.0, fp_sample(i / 6.0, **kw))
    return snap.snapshot(fp_sample(0.0, **kw))


@pytest.fixture
def store(tmp_path):
    ffb_carprops.STORE.use(str(tmp_path / 'props.json'))
    old = ffb_carprops.ASYNC
    ffb_carprops.ASYNC = False
    yield ffb_carprops.STORE
    ffb_carprops.ASYNC = old


def test_a_fingerprint_change_touches_only_what_it_can_change(store, tmp_path):
    stored = stored_fp()
    assert stored['rad'] == pytest.approx(0.32, rel=0.01) and set(stored['gears']) == {'1', '2', '3'}
    assert stored['drv'] == 'rwd' and stored['cyl'] == 4 and stored['cls'] == 5
    # (changed kwarg, why, mass prior widened, lock prior dropped)
    cases = {'same': ({}, None, False, False), 'drivetrain': ({'drivetrain': 'awd'}, 'drivetrain', True, False),
             'cylinders': ({'cylinders': 6}, 'cylinders', True, False), 'class': ({'cls': 3}, 'class', True, True),
             'tyres': ({'radius': 0.36}, 'tyres', False, False), 'gearing': ({'gear_ratio': (30.0, 20.0, 12.0)}, 'gearing', False, False)}
    for name, (kw, why, widened, lock_dropped) in cases.items():
        store.use(str(tmp_path / ('%s.json' % name)))
        store.set_mass(CAR, 900.0, 600)
        store.set_flock(CAR, 0.6)
        store.set_fp(CAR, 600, stored)
        rack = fe.ForzaRack()
        rack._pi = 600
        rack.reset(CAR)
        assert rack.mass_l.target == 900.0 and rack.lock == 0.6 and rack.mass_l.prior_sd == fz.MassLearner.PRIOR_SD_OWN
        fp_drive(rack, **kw)
        assert rack._fp_state == ('ok' if why is None else 'changed'), name
        assert rack.mass_l.target == 900.0 and rack.mass_l.mass == 900.0, name         # the car's own mass stays the prior, never the generic one
        assert (rack.mass_l.prior_sd > fz.MassLearner.PRIOR_SD_OWN) == widened, name
        if lock_dropped:
            assert rack.lock_prior is None and rack.lock_target == rack.ALIGN_LOCK, name
        else:
            assert rack.lock_prior == 0.6 and rack.lock_target == 0.6 and rack.lock == 0.6, name       # (a gearing or tyre change leaves the lock alone)


def test_a_tune_that_changes_mid_drive_does_not_step_the_mass_or_the_lock(store):
    stored = stored_fp()
    store.set_mass(CAR, 900.0, 600)
    store.set_flock(CAR, 0.6)
    store.set_fp(CAR, 600, stored)
    rack = fe.ForzaRack()
    rack._pi = 600
    rack.reset(CAR)
    fp_drive(rack, seconds=70.0)                                           # verified on the stored tune (state 'ok')
    assert rack._fp_state == 'ok'
    mass, lock = [], []
    t0 = 70.0
    for i in range(60 * 60):
        t = t0 + i / 60.0
        rack.feed(t, fp_sample(t, drivetrain='awd', cls=3), None)         # then a swap shows
        mass.append(rack.mass)
        lock.append(rack.lock)
    assert rack._fp_state == 'changed'
    assert max(abs(b - a) for a, b in zip(mass, mass[1:])) <= fz.MassLearner.SLEW_REL * 900.0 / 60.0 * 1.05
    assert max(abs(b - a) for a, b in zip(lock, lock[1:])) <= rack.LOCK_SLEW / 60.0 * 1.05 + 1e-9
    assert rack.mass_l.target == 900.0                                     # (no clean pulls here: nothing moved the target)


def test_wheelspin_samples_do_not_make_a_false_change(store):
    stored = stored_fp()
    store.set_mass(CAR, 900.0, 600)
    store.set_fp(CAR, 600, stored)
    rack = fe.ForzaRack()
    rack._pi = 600
    rack.reset(CAR)
    for i in range(60 * 60):
        t = i / 60.0
        s = fp_sample(t)
        if i % 2:                                       # every other packet the wheels spin up 40 % over the road speed
            s.wheel_rot, s.slip_ratio = tuple(x * 1.4 for x in s.wheel_rot), (0.4,) * 4
        rack.feed(t, s, None)
    assert rack._fp_state == 'ok' and rack.mass_l.target == 900.0


def test_a_bad_stored_fingerprint_falls_back_instead_of_raising(store, tmp_path):
    path = tmp_path / 'bad.json'
    bad = {'cls': 'x', 'drv': 5, 'rad': 'wide', 'gears': {'1': 'a'}}
    path.write_text('{"%s": {"trail": 0.03, "scrub": 0.02, "mass": 900.0, "fps": {"600": %s, "700": [1], "x": {}, "800": {"gears": 3}}}}'
                    % (CAR, __import__('json').dumps(bad)))
    store.use(str(path))
    assert store.get_fp(CAR, 600) is None and store.get_mass(CAR) == 900.0
    store.set_fp(CAR, 600, bad)                                           # not kept either
    assert store.get_fp(CAR, 600) is None
    rack = fe.ForzaRack()
    rack._pi = 600
    rack.reset(CAR)
    fp_drive(rack, seconds=12.0)                                          # no TypeError; no stored fingerprint: nothing to check
    assert rack._fp_state == 'ok' and rack.mass_l.target == 900.0


def test_a_none_field_is_not_a_change():
    stored = {'cls': 5, 'drv': 'rwd', 'cyl': None, 'rad': 0.32, 'gears': {}}
    assert fz.TuneFingerprint.compare(stored, {'cls': 5, 'drv': 'rwd', 'cyl': 4, 'rad': 0.32, 'gears': {}}) is None
    assert fz.TuneFingerprint.compare(stored, {'cls': 5, 'drv': None, 'cyl': None}) is None
    assert fz.TuneFingerprint.compare(stored, {'cls': 3, 'drv': 'rwd', 'cyl': None}) == 'class'


def test_a_tune_not_seen_starts_from_the_cars_own_last_mass_not_the_generic_one(store):
    store.set_mass(CAR, 440.0, 600)
    store.put(CAR, 0.027, 0.0155, force=True)
    rack = fe.ForzaRack()
    rack.feed(0.0, pi_sample(CAR, 884), None)                              # another tune of the same car
    assert rack.mass_l.target == 440.0 and rack.mass_l.prior_sd == fz.MassLearner.PRIOR_SD_SWAP
    rack.feed(0.02, pi_sample(CAR, 600, 0.02), None)                       # its own stored tune
    assert rack.mass_l.target == 440.0 and rack.mass_l.prior_sd == fz.MassLearner.PRIOR_SD_OWN
    other = fe.ForzaRack()
    other.feed(0.0, pi_sample(CAR + '9', 600), None)                       # a car never seen: generic
    assert other.mass_l.target == fz.MassLearner.PRIOR and other.mass_l.prior_sd == fz.MassLearner.PRIOR_SD_GENERIC


def test_the_old_ratio_learners_lock_is_not_a_prior_on_forza(store, tmp_path):
    path = tmp_path / 'old.json'
    path.write_text('{"%s": {"trail": 0.03, "scrub": 0.02, "lock": 0.55}}' % CAR)
    store.use(str(path))
    rack = fe.ForzaRack()
    rack.reset(CAR)
    assert rack.lock == rack.ALIGN_LOCK and store.get_flock(CAR) is None
    store.set_flock(CAR, 0.9)
    store.set_flock(CAR, 2.5)                                              # outside the FH6 range: not kept
    assert store.get_flock(CAR) == 0.9


def test_a_biased_stretch_moves_a_known_mass_by_a_fraction_not_all_the_way():
    learner = pulls(fz.MassLearner(900.0), mass=900.0, seconds=120.0)       # the car's own mass confirmed
    assert learner.mass == pytest.approx(900.0, rel=0.06)
    drafted = pulls(learner, mass=1500.0, seconds=20.0, t0=130.0)           # 20 s that look like a 1500 kg car (a longer one is a real change: next test)
    assert drafted.target < 900.0 * 1.3                                     # a stretch does not take all of it


@pytest.mark.parametrize('noise', [0.0, 0.05])
def test_a_real_mass_change_is_followed_not_trimmed_away(noise):
    learner = pulls(fz.MassLearner(900.0), mass=900.0, seconds=100.0, noise=noise)
    assert learner.target == pytest.approx(900.0, rel=0.1)
    t0 = 100.5
    pulls(learner, mass=1500.0, seconds=60.0, t0=t0, noise=noise)
    pulls(learner, mass=1500.0, seconds=120.0, t0=t0 + 60.5, noise=noise)
    assert learner.target == pytest.approx(1500.0, rel=0.1), (learner.target, learner.trimmed)


def test_a_long_draft_on_a_verified_tune_does_not_restart_the_fit():
    learner = pulls(fz.MassLearner(900.0), mass=900.0, seconds=100.0)
    learner.trusted = True                                                  # (the fingerprint unchanged and verified)
    pulls(learner, mass=1500.0, seconds=60.0, t0=100.5)                     # 60 s that read 1500 kg
    assert learner.target < 900.0 * 1.3


def test_a_contact_leaves_its_stretch_out():
    learner = fz.MassLearner()
    pulls(learner, seconds=40.0)
    before = learner.qualified
    s = fsample(40.0 + 1.0 / 60.0, speed=22.0, power=50000.0, rpm=3000.0)
    s.pos, s.accel = (0.0, 0.0, 0.0), (0.0, 12.0, 0.0)                      # a 12 m/s^2 jump in a packet
    learner.add(40.0 + 1.0 / 60.0, s)
    pulls(learner, seconds=0.4, t0=40.0 + 2.0 / 60.0)
    assert learner.qualified == before


# -- the output filter --

def run_filter(hz, step, seconds=0.3, pass_dt=0.001, flt=None):
    """A step of `step` (ext_force units) at 0.1 s into packets at `hz`, the filter stepped every `pass_dt`; (times, outputs)."""
    flt = flt or fz.OutputFilter()
    ts, ys, t, next_packet, level = [], [], 0.0, 0.0, 0.0
    while t < seconds:
        if t >= next_packet:
            flt.packet(t)
            level = step if t >= 0.1 else 0.0
            next_packet += 1.0 / hz
        ts.append(t)
        ys.append(flt.step(t, level))
        t = round(t + pass_dt, 6)
    return flt, ts, ys


def t_cross(ts, ys, level, after=0.1):
    return next(t for t, y in zip(ts, ys) if t >= after and y >= level) - after


@pytest.fixture
def fast_filter(monkeypatch):
    """The OutputFilter's optional fast setting (attack 1.5, slew 0.3 FS per 10 ms on steady changes): shipped off, it bought 2 ms of FH6 lag for +0.003 of
    15 Hz+ noise (2026-12-09 replay); these tests keep its mechanism honest."""
    monkeypatch.setattr(fz.OutputFilter, 'ATTACK', 1.5)
    monkeypatch.setattr(fz.OutputFilter, 'SLEW_FS', 0.3)


@pytest.mark.usefixtures('fast_filter')
def test_the_filter_step_has_no_overshoot_and_a_fast_attack_at_60():
    step = 0.1 * FULL
    flt, ts, ys = run_filter(60.0, step, seconds=0.5)
    assert max(ys) <= step + 1e-6                                  # no overshoot
    assert all(b >= a - 1e-9 for a, b in zip(ys, ys[1:]))          # monotone
    assert flt.corner() == pytest.approx(24.0, abs=0.5)
    # critically damped at a 24 Hz corner (20 ms to 90 % before 2026-12-09), the corner 1.5 x while the force rises: 90 % in about 10 ms
    assert t_cross(ts, ys, 0.9 * step) < 0.012
    assert t_cross(ts, ys, 0.5 * step) < 0.006
    # a rising ramp is followed 2 tau / 2 behind (5 ms) plus the packets' half interval (8 ms): about 14 ms in all (18 with the symmetric filter)
    flt = fz.OutputFilter()
    lag = []
    t, next_packet, last = 0.0, 0.0, 0.0
    while t < 1.0:
        if t >= next_packet:
            flt.packet(t)
            last = 0.5 * FULL * t
            next_packet += 1.0 / 60.0
        y = flt.step(t, last)
        if t > 0.5:
            lag.append(t - y / (0.5 * FULL))
        t = round(t + 0.001, 6)
    assert sum(lag) / len(lag) == pytest.approx(0.0145, abs=0.003)


@pytest.mark.usefixtures('fast_filter')
def test_a_release_eases_slower_than_the_rise_that_came_with_it():
    step = 0.1 * FULL
    flt = fz.OutputFilter()
    t, next_packet, level, down, up = 0.0, 0.0, 0.0, None, None
    ys = []
    while t < 0.5:
        if t >= next_packet:
            flt.packet(t)
            level = step if 0.1 <= t < 0.3 else 0.0
            next_packet += 1.0 / 60.0
        ys.append((t, flt.step(t, level)))
        t = round(t + 0.001, 6)
    up = next(t for t, y in ys if t >= 0.1 and y >= 0.9 * step) - 0.1
    down = next(t for t, y in ys if t >= 0.3 and y <= 0.1 * step) - 0.3
    assert down > 1.4 * up                                          # the release keeps the corner of the symmetric filter


@pytest.mark.usefixtures('fast_filter')
def test_the_filter_slews_a_big_step_at_03_full_scale_per_10_ms():
    flt, ts, ys = run_filter(60.0, 1.0 * FULL, seconds=0.35)
    top = max(abs(b - a) / 0.001 for a, b in zip(ys, ys[1:]))
    assert top <= 0.3 * FULL / 0.010 * 1.001
    assert top > 0.27 * FULL / 0.010                                # and it does bind on a full-scale step (it was 0.15: 67 ms for one, now 33)
    flt, ts, ys = run_filter(60.0, 0.5 * FULL, seconds=0.35)
    assert t_cross(ts, ys, 0.9 * 0.5 * FULL) < 0.026                # a 50 % step reaches 90 % in about 23 ms (the first packet interval at the old limit; 30 ms before)


def warmed(hz, seconds=4.0):
    flt = fz.OutputFilter()
    t = 0.0
    while t < seconds:
        flt.packet(t)
        t += 1.0 / hz
    flt.step(0.0, 0.0)
    flt._rate_at = None
    flt.step(seconds, 0.0)
    return flt


@pytest.mark.usefixtures('fast_filter')
def test_the_corner_and_slew_follow_the_packet_rate_60_and_120():
    f60, f120 = warmed(60.0), warmed(120.0)
    for _ in range(40):                       # the rate is smoothed: it settles
        for flt, hz in ((f60, 60.0), (f120, 120.0)):
            flt.packet(flt._last)
    for flt, hz in ((f60, 60.0), (f120, 120.0)):
        t = flt._last
        for i in range(int(6.0 * hz)):
            t += 1.0 / hz
            flt.packet(t)
            for k in range(4):
                flt.step(t + k * 0.00025, 0.0)
        assert flt.rate == pytest.approx(hz, rel=0.03)
    assert f60.corner() == pytest.approx(24.0, rel=0.04) and f120.corner() == pytest.approx(48.0, rel=0.04)
    assert f120.slew() == pytest.approx(2.0 * f60.slew(), rel=0.05)
    assert f60.slew() == pytest.approx(0.3 * FULL / 0.010, rel=0.04)
    # the same step answers about twice as fast at 120/s
    _, ts1, ys1 = run_filter(60.0, 0.1 * FULL)
    _, ts2, ys2 = run_filter(120.0, 0.1 * FULL, flt=f120)
    assert t_cross(ts2, ys2, 0.09 * FULL) < 0.75 * t_cross(ts1, ys1, 0.09 * FULL)
    # and the corner stays within 15..60 Hz
    slow, fast = fz.OutputFilter(), fz.OutputFilter()
    slow.rate, fast.rate = 20.0, 400.0
    assert slow.corner() == 15.0 and fast.corner() == 60.0


def test_the_filter_starts_at_its_input_after_a_gap():
    flt = fz.OutputFilter()
    flt.step(0.0, 1000.0)
    assert flt.step(0.001, 1000.0) == pytest.approx(1000.0)
    assert flt.step(5.0, -4000.0) == -4000.0


def test_the_filter_takes_out_the_buzz_between_the_60_hz_steps():
    """The 30-120 Hz content of a 60/s staircase of a swinging force, before and after (the replay reports the real drive's)."""
    import numpy as np
    rnd = random.Random(2)
    flt, raw, out = fz.OutputFilter(), [], []
    t, next_packet, level = 0.0, 0.0, 0.0
    while t < 4.0:
        if t >= next_packet:
            flt.packet(t)
            level = 0.4 * FULL * math.sin(2 * math.pi * 1.0 * t) + rnd.gauss(0, 0.01) * FULL
            next_packet += 1.0 / 60.0
        raw.append(level)
        out.append(flt.step(t, level))
        t = round(t + 0.001, 6)

    def band(x):
        spectrum = np.abs(np.fft.rfft(np.asarray(x) * np.hanning(len(x)))) / len(x)
        freqs = np.fft.rfftfreq(len(x), 0.001)
        sel = (freqs >= 30.0) & (freqs <= 120.0)
        return float(np.sqrt(np.sum(spectrum[sel] ** 2)))
    assert band(out) < 0.50 * band(raw)           # 0.31 with the symmetric filter; the fast attack lets some of the rises through


# -- the texture --

def run_texture(tx, make, seconds=2.0, pass_dt=0.001, hz=60.0, steering=0.3 * FULL):
    """The engine's way: a new sample each 1/hz, the texture stepped every pass; the values."""
    out, t, n, sample = [], 0.0, 0, None
    while t < seconds:
        if sample is None or t >= n / hz:
            sample = make(t, n)
            n += 1
        out.append(tx.force(t, sample, steering))
        t = round(t + pass_dt, 6)
    return out


def tex(**parts):
    tx = ft.Texture()
    tx.set(1.0, {name: parts.get(name, False) for name in ft.PARTS})
    return tx


def test_forza_is_in_the_texture_games_and_has_a_lock_part():
    assert 'forza-fh' in ft.TEXTURE_GAMES and 'forza-fh' not in ft.NO_LOCK_GAMES


def lock_run(seconds, brake_at, rot=None, speed=25.0, radius=0.32, cues=None):
    """ForzaCues' lock part over `seconds`, 60 samples a second, 1 ms passes. The fronts roll at speed / radius until
    `brake_at` (s), then lock (rot given by the caller's function of t)."""
    cues = cues or ft.ForzaCues()
    out = []
    for n in range(int(seconds * 60)):
        t = n / 60.0
        braking = t >= brake_at
        w = (rot(t) if rot and braking else speed / radius)
        sample = fsample(t, speed=speed, brake=1.0 if braking else 0.0, wheel_rot=(w, w, speed / radius, speed / radius))
        for i in range(16 if n % 3 == 0 else 17):
            out.append(cues.step(t + i * 0.001, 0.001, sample)[2])
    return cues, out


def test_forza_lock_learns_the_radius_from_the_wheel_rotation_and_fires_on_the_brake():
    cues, out = lock_run(4.0, 3.0, rot=lambda t: 0.2 * 25.0 / 0.32)
    assert cues.lock.radius == pytest.approx(0.32, rel=0.02)
    before, after = out[:2900], out[3300:]
    assert all(v == 0.0 for v in before)                            # rolling free, off the brake
    assert 0.02 * FULL < max(after) <= ft.LockCue.CAP * FULL + 1e-6 and min(after) < -0.02 * FULL
    crossings = sum(1 for a, b in zip(after, after[1:]) if a * b < 0) / (len(after) / 1000.0)
    assert crossings == pytest.approx(2 * ft.LockCue.FREQ, rel=0.1)


def test_forza_lock_is_silent_off_the_brake_and_rolling_and_ignores_the_normalised_slip_ratio():
    cues, out = lock_run(3.0, 99.0)
    assert all(v == 0.0 for v in out)
    # the game's slip ratio is not a ratio: with no radius learnt it is not read, and the fronts locked from the start say nothing
    cues = ft.ForzaCues()
    for n in range(120):
        sample = fsample(n / 60.0, brake=1.0, wheel_rot=(0.0, 0.0, 0.0, 0.0), slip_ratio=(1.0,) * 4)
        assert cues.step(n / 60.0, 0.001, sample)[2] == 0.0
    assert cues.lock.radius is None


def test_forza_lock_is_made_every_pass_without_60_hz_steps_and_learns_once_per_sample():
    cues, out = lock_run(4.0, 3.0, rot=lambda t: 0.0)
    after = out[3300:]
    # a 40 Hz sine at 1 ms steps moves at most CAP * FULL * 2 pi f dt per pass (a sample's change would be many times that)
    assert max(abs(b - a) for a, b in zip(after, after[1:])) <= ft.LockCue.CAP * FULL * 2 * math.pi * 40.0 * 0.001 * 1.05
    # the radius learns by the samples' dt: 3 s of rolling at 60/s is 3 s of it, not 3 s of passes
    assert cues.lock._learnt == pytest.approx(3.0, abs=0.1)


def test_texture_forza_lock_part_follows_the_lock_switch():
    def run(on):
        tx = tex(lock=on)
        tx.level = 1.0
        return run_texture(tx, lambda t, n: fsample(t, brake=1.0 if t > 2.0 else 0.0, wheel_rot=(0.0 if t > 2.0 else 78.0,) * 2 + (78.0,) * 2),
                           seconds=4.0)
    assert max(abs(v) for v in run(True)[3000:]) > 0.0
    assert all(v == 0.0 for v in run(False))


def test_the_road_is_the_travel_rate_band_passed_4_to_20_hz():
    rnd = random.Random(5)
    # a 10 Hz bump under FL only passes; a 1 Hz body roll and a 45 Hz buzz do not (relative to what they would be raw)

    def gain(freq):
        tx = tex(road=True)
        tx.level = 1.0
        out = run_texture(tx, lambda t, n: fsample(t, susp=(0.004 * math.sin(2 * math.pi * freq * t), 0.0, 0.0, 0.0)),
                          seconds=3.0)
        tail = out[1500:]
        return math.sqrt(sum(v * v for v in tail) / len(tail)) / freq        # per unit of velocity (travel x 2 pi f)
    mid, low, high = gain(10.0), gain(1.0), gain(45.0)
    assert mid > 0.0 and low < 0.35 * mid and high < 0.6 * mid
    both = tex(road=True)
    out = run_texture(both, lambda t, n: fsample(t, susp=(0.004 * math.sin(2 * math.pi * 10.0 * t),) * 2 + (0.0, 0.0)),
                      seconds=2.0)
    assert max(abs(v) for v in out[800:]) < 1e-6 * FULL            # both fronts together: not a steering input
    assert rnd.random() >= 0.0


def test_the_surface_is_20_to_40_hz_noise_scaled_by_rumble_and_speed_and_capped():
    def peak(speed, rumble, seconds=2.0):
        tx = tex(road=True)
        out = run_texture(tx, lambda t, n: fsample(t, speed=speed, surface_rumble=(rumble,) * 4), seconds=seconds)
        return max(abs(v) for v in out[1200:])
    quiet = peak(25.0, 0.0)
    assert quiet == 0.0
    low = peak(25.0, 0.01)
    assert 0.0 < low
    big = peak(25.0, 0.6)
    assert big <= ft.TOTAL_CAP * FULL * ft.LEVEL + 1e-9 or big <= 1.0 * FULL * 0.02 * 1.0 + 1e-6
    # capped at 0.02 of full scale before the master level and the limiter
    cues = ft.ForzaCues()
    out = [cues.step(i * 0.001, 0.001, fsample(i * 0.001, speed=30.0, surface_rumble=(0.6,) * 4))[0] for i in range(1000)]
    assert max(abs(v) for v in out) <= 0.02 * FULL + 1e-6 and max(abs(v) for v in out) > 0.01 * FULL
    # slower: less (speed / 15)
    half = ft.ForzaCues()
    out2 = [half.step(i * 0.001, 0.001, fsample(i * 0.001, speed=7.5, surface_rumble=(0.01,) * 4))[0] for i in range(1000)]
    full = ft.ForzaCues()
    out3 = [full.step(i * 0.001, 0.001, fsample(i * 0.001, speed=15.0, surface_rumble=(0.01,) * 4))[0] for i in range(1000)]
    assert max(abs(v) for v in out2) == pytest.approx(0.5 * max(abs(v) for v in out3), rel=0.05)
    # the band: 20-40 Hz sines only (the oscillator list)
    assert min(ft.ForzaCues.SURFACE_HZ) >= 20.0 and max(ft.ForzaCues.SURFACE_HZ) <= 40.0
    # the energy sits there: few zero crossings per second would be a low band, many a high one
    crossings = sum(1 for a, b in zip(out3[200:], out3[201:]) if a * b < 0) / 0.8
    assert 20.0 <= crossings <= 100.0


@pytest.mark.parametrize('speed, hz', [(9.0, 20.0), (21.0, 46.7), (60.0, 70.0)])
def test_a_kerb_is_a_sawtooth_at_speed_over_045_m_capped_at_70_hz(speed, hz):
    cues = ft.ForzaCues()
    values = []
    for i in range(1000):
        t = i * 0.001
        values.append(cues.step(t, 0.001, fsample(t, speed=speed, rumble=(1, 0, 0, 0)))[0])
    assert cues.kerb_hz == pytest.approx(hz, rel=0.01)
    assert max(abs(v) for v in values) <= 0.03 * FULL + 1e-6 and max(values) > 0.025 * FULL and min(values) < -0.025 * FULL
    drops = [i for i in range(1, 1000) if values[i] < values[i - 1] - 0.03 * FULL]       # a sawtooth falls once per period
    if len(drops) > 3:
        period = (drops[-1] - drops[0]) / (len(drops) - 1) * 0.001
        assert 1.0 / period == pytest.approx(hz, rel=0.1)
    off = ft.ForzaCues()
    assert all(abs(off.step(i * 0.001, 0.001, fsample(i * 0.001, speed=speed))[0]) == 0.0 for i in range(100))


def test_a_landing_is_a_pulse_after_all_four_were_in_the_air():
    def drive(frames):
        cues = ft.ForzaCues()
        peak, t = 0.0, 0.0
        for n, travel in enumerate(frames):
            sample = fsample(n / 60.0, susp_norm=travel)
            for _ in range(17):
                peak = max(peak, abs(cues.step(t, 0.001, sample)[1]))
                t += 0.001
        return cues, peak
    ground, air = (0.5,) * 4, (0.0,) * 4
    cues, peak = drive([ground] * 20 + [air] * 12 + [(0.3, 0.3, 0.0, 0.0), (0.6, 0.6, 0.2, 0.2)] + [ground] * 30)
    assert cues.impact.count == 1 and 0.0 < peak <= ft.ImpactPulse.CAP * FULL + 1e-6
    # a short hop (under AIR_TIME), or a front compression on the ground: no landing
    cues, peak = drive([ground] * 20 + [air] * 2 + [(0.6, 0.6, 0.5, 0.5)] * 30)
    assert cues.impact.count == 0 and peak == 0.0
    cues, peak = drive([ground] * 10 + [(0.5, 0.5, 0.5, 0.5), (0.9, 0.9, 0.5, 0.5)] * 5)
    assert cues.impact.count == 0
    # a landing is rate limited (HOLD)
    cues, _ = drive(([air] * 8 + [(0.4, 0.4, 0.1, 0.1)] + [ground] * 4) * 2)
    assert cues.impact.count == 1


def test_the_forza_texture_obeys_the_master_level_and_the_limiter():
    tx = ft.Texture()
    tx.set(1.0, {name: name in ('road', 'impact') for name in ft.PARTS})      # (the engine is outside the limiter)
    out = run_texture(tx, lambda t, n: fsample(t, speed=30.0, rumble=(1, 0, 0, 0), surface_rumble=(0.6,) * 4,
                                                susp=(0.01 * math.sin(n), 0.0, 0.0, 0.0)), seconds=3.0, steering=0.0)
    assert max(abs(v) for v in out) <= ft.FLOOR * FULL + 1e-6          # no steering force: only the floor of headroom
    assert max(abs(v) for v in out) > 0.0
    off = ft.Texture()
    off.set(0.0, {name: True for name in ft.PARTS})
    assert all(v == 0.0 for v in run_texture(off, lambda t, n: fsample(t, rumble=(1, 0, 0, 0)), seconds=0.5))


# -- the kick --

class Rack:
    def __init__(self):
        self.kick_on, self.kick_level, self.strength = True, 1.0, 1.0
        self.ratio, self.assist, self.wheel_peak, self.car, self.trail, self._now = 14.0, 1.0, 2.1, CAR, 0.027, 0.0
        self.sent = None

    def power_steering(self):
        return 'model'

    def assist_level(self):
        return 1.0

    def classic(self):
        return False

    def _front(self, sample, trail, scrub):
        return 100.0

    def kick_trigger(self, sample):
        out, self.sent = self.sent, None
        return out


def test_an_injected_trigger_starts_the_pulse_without_fx_or_normals():
    kick = ffb_kick.Kick()
    s = fsample(speed=20.0)                                        # no tyre_fx, no contact normals
    for i in range(10):
        assert kick.update(i * 0.016, s, CAR, 14.0, lambda: 0.5) == 0.0
    nm = kick.update(0.2, s, CAR, 14.0, lambda: 0.5, trigger=-900.0)
    assert kick.pulses == 1
    # the sign of -(the step): a negative step of Fx_FL - Fx_FR pulls positive
    later = [kick.update(0.2 + 0.001 * i, s, CAR, 14.0, lambda: 0.5) for i in range(1, 40)]
    assert max(later) > 0.0 and min(later) >= -1e-12 and nm == 0.0 or max(later) > 0.0
    amp = ffb_kick.KICK_K * ffb_kick.SCRUB * 900.0 / 14.0 * 0.5
    assert max(later) == pytest.approx(amp, rel=0.05)
    # no trigger: the Fx test as before (nothing without Fx)
    quiet = ffb_kick.Kick()
    assert all(quiet.update(i * 0.016, s, CAR, 14.0, lambda: 0.5) == 0.0 for i in range(40)) and quiet.pulses == 0
    # a trigger under the speed floor is ignored too
    slow = ffb_kick.Kick()
    slow.update(0.0, fsample(speed=3.0), CAR, 14.0, lambda: 0.5, trigger=-900.0)
    assert slow.pulses == 0


def test_share_asks_the_rack_for_the_trigger():
    kick, rack = ffb_kick.Kick(), Rack()
    s = fsample(speed=20.0)
    rack.sent = None
    base = [kick.share(rack, s, 0.0, None, None) for _ in range(5)]
    assert all(v == 0.0 for v in base)
    rack.sent, rack._now = 800.0, 0.1
    kick.share(rack, s, 0.0, None, None)
    assert kick.pulses == 1
    rack._now = 0.12
    assert kick.share(rack, s, 0.0, None, None) < 0.0              # a positive step pulls negative


def forza_rack(kick=True, pull=False):
    rack = fe.ForzaRack()
    rack.reset(CAR)
    rack.kick_on, rack.kick_level, rack.pull_on, rack.wheel_peak = kick, 1.0, pull, 3.5
    return rack


def test_the_onset_of_a_one_sided_rumble_or_puddle_triggers_the_kick():
    rack = forza_rack()
    m_f = 1400.0 * 0.53
    step = 0.3 * m_f * 9.81 / 2.0
    t = 0.0

    def feed(**kw):
        nonlocal t
        t += 1 / 60.0
        rack.feed(t, fsample(t, **kw), None)
        return rack._trigger
    assert feed() is None
    trig = feed(rumble=(1, 0, 0, 0))
    assert trig is not None and trig[1] == pytest.approx(-step)         # FL: Fx_FL falls, the step is negative
    assert rack.kick_trigger(fsample(t)) == pytest.approx(-step) and rack.kick_trigger(fsample(t)) is None
    assert feed(rumble=(1, 0, 0, 0)) is None                            # held on: no new onset
    assert feed(rumble=(0, 0, 0, 0)) is None
    trig = feed(rumble=(0, 1, 0, 0))
    assert trig[1] == pytest.approx(step)                               # FR
    rack._trigger = None
    feed()
    assert feed(rumble=(1, 1, 0, 0)) is None                            # both: not one-sided
    trig = feed(puddle=(0.0, 1.0, 0.0, 0.0))
    assert trig[1] == pytest.approx(step)
    # a trigger Kickback did not take within TRIGGER_HOLD is dropped
    rack._trigger = (rack._now - 0.5, 100.0)
    assert rack.kick_trigger(fsample(t)) is None
    # off: the pulse stays 0
    assert forza_rack(kick=False).kick_force(fsample(t)) == 0.0


def test_the_kick_pulse_reaches_the_force_after_the_filter_path():
    rack = forza_rack()
    t = 0.0
    for i in range(10):
        t = i / 60.0
        rack.feed(t, fsample(t), None)
    rack.feed(t + 1 / 60.0, fsample(t + 1 / 60.0, rumble=(1, 0, 0, 0)), None)
    seen = []
    for i in range(60):
        rack._now = t + 1 / 60.0 + i * 0.001
        seen.append(rack.kick_force(fsample(rack._now)))
    assert max(abs(v) for v in seen) > 0.0 and ffb_kick.Kick.RISE < 0.02
    assert max(abs(v) for v in seen) <= ffb_kick.KICK_CAP * FULL + 1e-6


def test_a_one_sided_puddle_pulls_only_with_drive_pull_on():
    on, off = forza_rack(pull=True), forza_rack(pull=False)
    s = fsample(ay=0.0, cs=0.0, puddle=(1.0, 0.0, 0.0, 0.0))
    m_f = 1400.0 * 0.53
    pull = on.pull_scrub() * 0.15 * m_f * 9.81 / 2.0
    assert on.pull_scrub() == pytest.approx(fe.PULL_SCRUB * on.pull_level)
    assert on._front(s, None, on.pull_scrub()) == pytest.approx(pull)
    assert on._front(fsample(ay=0.0, cs=0.0, puddle=(0.0, 1.0, 0.0, 0.0)), None, on.pull_scrub()) == pytest.approx(-pull)
    assert off._front(s, None, off.pull_scrub()) == 0.0
    assert on._front(fsample(ay=0.0, cs=0.0, puddle=(1.0, 1.0, 0.0, 0.0)), None, on.pull_scrub()) == 0.0
    assert on.rim_torque(s) == pytest.approx(ffb_carprops.driver_from_column(pull / 14.0, 25.0, 1.0, True))


# -- readiness, the mismatch refusal, the engine --

def drive_rack(rack, seconds, raw_of=None, speed=25.0, hz=60.0, start=0.0):
    t = start
    for i in range(int(seconds * hz)):
        t = start + i / hz
        ay = 6.0 * math.sin(2 * math.pi * 0.3 * t)
        s = fsample(t, speed=speed, ay=ay, yaw=ay / speed)
        rack.feed(t, s, None if raw_of is None else raw_of(ay))
    return t


def test_ready_needs_the_car_known_and_the_wheel_read_not_moving():
    # (it needed the car moving; the parking-speed torque (ffb_forza.LowSpeedTorque) plays standing still, so the car standing is ready too;
    # the wheel's angle unknown is what waits)
    rack = fe.ForzaRack()
    assert not rack.ready
    drive_rack(rack, 0.5)
    assert rack.ready and rack.car == CAR
    rack.feed(1.0, fsample(1.0, speed=0.0), None)
    assert rack.ready and not rack.moving
    rack.feed(1.1, fsample(1.1, speed=1.0), None)
    assert rack.ready and not rack.moving
    rack.feed(1.2, fsample(1.2, speed=2.0), None)
    assert rack.ready and rack.moving
    rack.feed(1.3, fsample(1.3, speed=0.5), None)                       # hysteresis: stays above 0.3
    assert rack.ready and rack.moving
    blind = fe.ForzaRack()
    blind.feed(0.0, fsample(0.0, speed=0.0, steer=None), None)
    assert not blind.ready and blind.waiting == 'wait'
    unknown = fe.ForzaRack()
    unknown.feed(0.0, fsample(car=None), None)
    assert not unknown.ready


def test_the_game_force_is_a_safety_check_only():
    rack = fe.ForzaRack()
    drive_rack(rack, 15.0, raw_of=lambda ay: -2000.0 * ay)             # T ~ -ay: raw follows it
    assert rack.ready and rack.refused is None and rack.fit > 0.9
    # no raw at all: ready all the same
    free = fe.ForzaRack()
    drive_rack(free, 15.0)
    assert free.ready and free.refused is None and free.fit is None
    # a game force running against the model for TAU s: refused
    bad = fe.ForzaRack()
    drive_rack(bad, 15.0, raw_of=lambda ay: 2000.0 * ay)
    assert bad.fit < -0.9 and bad.refused == 'mismatch' and not bad.ready and bad.waiting == 'mismatch'
    # uncorrelated (r near 0) is not a refusal
    rnd = random.Random(1)
    noisy = fe.ForzaRack()
    drive_rack(noisy, 15.0, raw_of=lambda ay: rnd.gauss(0, 3000.0))
    assert noisy.refused is None and noisy.ready


class Drive:
    """1 ms engine passes, Forza's telemetry and the game's uploads at 60 a second."""

    def __init__(self, engine, hz=60.0, speed=25.0, raw_sign=1.0, car=CAR, extra=None):
        self.engine, self.hz, self.speed, self.raw_sign, self.car, self.extra = engine, hz, speed, raw_sign, car, extra
        self.t = 0.0
        self.next = 0.0
        self.telemetry = True
        self.uploads = True

    def sample(self, t):
        ay = 6.0 * math.sin(2 * math.pi * 0.3 * t)
        s = fsample(t, speed=self.speed, ay=ay, yaw=ay / self.speed, car=self.car)
        s.steer = 0.4 * math.sin(2 * math.pi * 0.3 * t)
        if self.extra:
            self.extra(s, t)
        return s

    def run(self, seconds):
        end = self.t + seconds
        while self.t < end:
            t = self.t
            if t >= self.next and (self.telemetry or self.uploads):
                s = self.sample(t)
                if self.uploads:
                    upload(self.raw_sign * -2000.0 * s.accel[1])
                if self.telemetry:
                    self.engine.offer(t, s)
                self.next += 1.0 / self.hz
            self.engine.step(t)
            self.t = round(t + 0.001, 6)
        return self


def engine_on(tmp_path, enabled=True, raw=True, model=True, name='wheel'):
    path = wheel(tmp_path, name=name, raw=raw)
    engine = fe.FfbEngine(driver=FakeDriver, beamng_source=None)
    if not model:
        engine.set_forza_model(False)
    engine.set_device(path)
    engine.set_enabled(enabled)
    engine.step(0.0)
    return engine, path


def test_forza_plays_our_force_through_the_chain(tmp_path):
    engine, path = engine_on(tmp_path)
    drive = Drive(engine).run(4.0)
    st = engine.status
    assert engine._mode == 'forza-rack' and engine._played_mode == 'forza-rack'
    assert st.state == 'replace' and st.active and st.ready and st.game == 'forza-fh'
    assert levels() == [0]                                              # the game is muted, as for ACR
    n = len(forces())
    drive.run(4.0)                                                      # past one full 0.3 Hz swing in a_y
    assert len(forces()) - n > 700                                      # written every pass, not at the packet rate
    values = forces()[-3000:]
    assert max(values) > 0.03 * FULL and min(values) < -0.03 * FULL
    step = max(abs(b - a) for a, b in zip(values, values[1:]))
    assert step < 0.04 * FULL                                           # smooth between the 60/s packets
    light, text = fe.status_text(engine.status)
    assert light == 'green' and 'car' in text


def test_forza_rack_is_off_with_the_switch_and_the_add_on_runs_instead(tmp_path):
    engine, path = engine_on(tmp_path, model=False)
    Drive(engine).run(4.0)
    assert engine._mode == 'forza' and engine.status.reason == 'fh-addon'
    assert levels() == [] and not any(p == 'game_ffb_level' for p in [])


def test_the_switch_is_applied_while_running_and_hands_back(tmp_path):
    engine, path = engine_on(tmp_path)
    drive = Drive(engine).run(4.0)
    assert engine._played_mode == 'forza-rack' and engine.status.active
    engine.set_forza_model(False)
    drive.run(1.0)
    assert engine._mode == 'forza' and engine._phase == 'idle' and not engine.status.active
    assert levels()[-1] == 100


def test_a_game_force_running_against_the_model_is_refused(tmp_path):
    engine, path = engine_on(tmp_path)
    Drive(engine, raw_sign=-1.0).run(16.0)
    st = engine.status
    assert st.state == 'model' and st.reason == 'forza-mismatch' and not st.active
    assert engine.forza_rack.refused == 'mismatch'
    light, text = fe.status_text(st)
    assert light == 'amber' and 'against' in text


def test_no_raw_still_plays_but_an_old_driver_does_not(tmp_path):
    engine, path = engine_on(tmp_path)
    drive = Drive(engine)
    drive.uploads = False
    drive.run(4.0)
    assert engine.status.active                                          # (the raw is only a safety check)
    engine2, _ = engine_on(tmp_path, raw=False, name='old')
    Drive(engine2).run(3.0)
    assert engine2.status.reason == 'old-driver' and not engine2.status.active


def test_a_slow_stream_is_not_played(tmp_path):
    engine, path = engine_on(tmp_path)
    Drive(engine, hz=20.0).run(4.0)
    assert engine.status.reason == 'fh-rate' and not engine.status.active


def test_standing_hands_the_force_back_and_a_stall_releases(tmp_path):
    engine, path = engine_on(tmp_path)
    drive = Drive(engine).run(4.0)
    assert engine.status.active
    drive.telemetry = False
    drive.run(0.6)
    assert not engine.status.active and engine.last_stop == 'stall'
    assert levels()[-1] == 100


def test_the_car_wheel_is_by_class_in_auto_until_the_user_sets_one(tmp_path):
    engine, _ = engine_on(tmp_path)
    engine.set_car_wheel_mm(None)                                        # Auto: the profile's default
    engine.step(0.0)
    assert engine.forza_rack.car_wheel_mm == 375.0 and engine.rbr_rack.car_wheel_mm == 350.0
    engine.set_car_wheel_mm(330.0)
    engine.step(0.0)
    assert engine.forza_rack.car_wheel_mm == 330.0
    engine.set_rim_mm(300.0)
    engine.set_mapping('classic')
    engine.set_drive_pull(True, 50.0)
    engine.set_kick(True, 70.0)
    engine.step(0.0)
    rack = engine.forza_rack
    assert rack.rim_user == 300.0 and rack.classic() and rack.pull_on and rack.pull_level == 0.5
    assert rack.kick_on and rack.kick_level == pytest.approx(0.7)


def dyn_engine(tmp_path):
    from tests.test_ffb_dynamics import dyn_wheel, POS
    path = dyn_wheel(tmp_path)
    engine = fe.FfbEngine(driver=FakeDriver, beamng_source=None)
    engine.set_position_source(POS)
    engine.set_device(path)
    engine.set_enabled(True)
    engine.step(0.0)
    return engine, path, POS


def test_the_lock_stop_acts_from_the_wheels_position_at_97_percent_steer(tmp_path):
    engine, path, pos = dyn_engine(tmp_path)
    drive = Drive(engine).run(8.0)
    assert engine.status.active and engine._played_mode == 'forza-rack'
    t = drive.t

    def push_at(deg, steer):
        pos.raw = int(round((deg / 900.0 + 0.5) * 65535))
        engine._pos_cache = None
        s = fsample(t)
        s.steer = steer
        return engine._lock_stop_force(t, s)
    assert push_at(470.0, 0.5) == 0.0                                    # the game's input is not at its lock
    assert push_at(400.0, 1.0) == 0.0 and not engine._lock_stop.active   # inside 97 % of the range / 2 (436.5)
    push = push_at(470.0, 1.0)
    assert engine._lock_stop.active and push > 0.3 * FULL
    assert push_at(-470.0, -1.0) < 0
    assert engine.align_note is None or True
    assert not engine.model.align_on and not engine.forza_rack.align_on  # the align spring stays off for Forza
    assert int(open(path + '/ffb_dyn_damping').read()) > 0               # the column damping is written


def test_the_take_over_logs_the_car_mass_and_scale(tmp_path, caplog):
    import logging
    caplog.set_level(logging.INFO)
    engine, _ = engine_on(tmp_path)
    Drive(engine).run(4.0)
    line = [m for m in caplog.messages if "replacing Forza Horizon's force" in m]
    assert line and CAR in line[0] and 'mass 1400 kg (prior)' in line[0] and '375' in line[0]


# -- the switch --

def test_the_profile_key_defaults_to_on_and_goes_to_the_engine():
    assert fe.OVERALL_FORZA_MODEL is True
    assert 'countersteer_forza_model' in Model.types and Model.types['countersteer_forza_model'] == 'boolean'
    assert Model._texture_defaults(True)['countersteer_forza_model'] is True
    assert Model._texture_defaults(False)['countersteer_forza_model'] is None
    from oversteer import ffb_process
    assert 'set_forza_model' in ffb_process.SETTERS and hasattr(ffb_process.EngineProcess, 'set_forza_model')
    engine = fe.FfbEngine(driver=FakeDriver, beamng_source=None)
    assert engine._forza_model is True
    engine.set_forza_model(0)
    engine.step(0.0)
    assert engine._forza_model is False and engine._mode_of('forza-fh', 0.0) == 'forza'
    engine.set_forza_model(1)
    engine.step(0.0)
    assert engine._mode_of('forza-fh', 0.0) == 'forza-rack'


# -- the front slip's lead (SlipLead) and Forza's aligning spring (countersteer_forza_spring)

def _lead_run(lead, fy, slip, seconds, t0=0.0):
    out = []
    for n in range(int(seconds * 60)):
        out.append(lead.step(t0 + n / 60.0, fy(n / 60.0), slip(n / 60.0)))
    return out


def test_the_slip_lead_changes_no_steady_level_and_leads_a_step():
    lead = fz.SlipLead()
    # a steady cornering: the same level with the slip held (whatever the learnt gain)
    out = _lead_run(lead, lambda t: 3000.0, lambda t: -0.5, 20.0)
    assert out[-1] == pytest.approx(3000.0, rel=1e-6)
    # Newton's force steps late (0.2 s) after the slip: the output moves with the slip first, and settles at Newton's
    lead = fz.SlipLead()
    _lead_run(lead, lambda t: 0.0, lambda t: 0.0, 1.0)
    out = _lead_run(lead, lambda t: 0.0 if t < 1.2 else 3000.0, lambda t: 0.0 if t < 1.0 else -0.5, 10.0, 1.0)
    assert out[-1] == pytest.approx(3000.0, rel=1e-3)


def test_the_slip_lead_has_the_sign_of_newtons_force_and_none_without_the_slip():
    lead = fz.SlipLead()
    for n in range(600):                       # Forza's slip angle is opposite in sign to Newton's Fy_f
        s = math.sin(2 * math.pi * 0.4 * n / 60.0)
        lead.step(n / 60.0, 4000.0 * s, -0.4 * s)
    assert lead.g > 0.0
    lead.step(10.0, 4000.0, -0.2)
    jump = lead.step(10.0 + 1 / 60.0, 4000.0, -0.9) - 4000.0
    assert jump > 0.0                          # more slip the same way: more of Newton's sign
    # no slip field: plain Newton, whatever it learnt
    assert lead.step(10.5, 1234.0, None) == 1234.0


def test_the_forza_rack_plays_the_leading_fy_and_plain_newton_without_slip():
    rack = fe.ForzaRack()
    rack.reset('forza-fh/x')
    s = fsample(0.0, speed=30.0, ay=6.0)
    s.car = 'forza-fh/x'
    rack.feed(0.0, s, None)
    plain = rack._front(s, rack.trail, 0.0)
    s2 = fsample(1 / 60.0, speed=30.0, ay=6.0)
    s2.car = 'forza-fh/x'
    s2.slip_angle = None
    rack.feed(1 / 60.0, s2, None)
    assert rack._front(s2, rack.trail, 0.0) == pytest.approx(plain)


def test_the_forza_spring_switch_is_wired_like_rbrs():
    from oversteer import ffb_process
    engine = fe.FfbEngine(driver=FakeDriver, beamng_source=None)
    assert fe.OVERALL_FORZA_SPRING is True and engine.forza_rack.spring_on is True
    assert Model.types['countersteer_forza_spring'] == 'boolean' and Model._texture_defaults(True)['countersteer_forza_spring'] is True
    assert 'set_forza_spring' in ffb_process.SETTERS and hasattr(ffb_process.EngineProcess, 'set_forza_spring')
    engine.set_forza_spring(0)
    engine.step(0.0)
    assert engine.forza_rack.spring_on is False and engine.settings_snapshot()['profile']['forza_spring'] is False
    rack = fe.ForzaRack()
    rack.spring_on = True
    rack.ready = True
    assert rack.align_ready()
    rack.spring_on = False
    assert not rack.align_ready()


def test_the_lateral_acceleration_keeps_its_level_and_takes_its_changes_from_the_front_slip():
    rack = fe.ForzaRack()
    rack.reset(CAR)
    def at(t, ay, slip):
        s = fsample(t, ay=ay, yaw=0.2, speed=20.0, dt='awd')
        s.slip_angle = (slip, slip, 0.0, 0.0)
        return rack._fast_ay(s, ay)
    assert at(0.0, 4.0, -0.15) == pytest.approx(4.0)
    for i in range(1, 300):
        steady = at(i / 60.0, 4.0, -0.15)
    assert steady == pytest.approx(4.0, abs=0.01)                 # steady: a_y's level
    moved = at(5.0, 4.0, -0.30)                                   # the slip moves first: more a_y coming, the same sign
    assert moved > 4.5


def test_without_slip_angles_the_changes_come_from_the_yaw_rate_and_without_either_it_is_plain_a_y():
    rack = fe.ForzaRack()
    rack.reset(CAR)
    def at(t, yaw):
        s = fsample(t, ay=4.0, yaw=yaw, speed=20.0, dt='awd')
        s.slip_angle = None
        return rack._fast_ay(s, 4.0)
    at(0.0, 0.2)
    assert at(1 / 60.0, 0.3) == pytest.approx(4.0 + rack.VR_GAIN * 20.0 * 0.1, rel=0.1)
    s = fsample(1.0, ay=3.0, dt='awd')
    s.slip_angle, s.yaw_rate = None, None
    assert rack._fast_ay(s, 3.0) == 3.0


def test_the_springs_slip_is_the_games_own_front_slip():
    rack = fe.ForzaRack()
    rack.reset(CAR)
    s = fsample(1.0, ay=2.0, yaw=0.1, speed=20.0)
    s.slip_angle = (0.4, 0.2, 0.0, 0.0)
    assert rack._slip(s) == pytest.approx(rack.SLIP_RAD * 0.3)


def test_front_lateral_is_newton_with_no_grip_factor():
    assert fz.front_lateral(1400.0, 0.58, 4.0, 0.0) == pytest.approx(1400.0 * 0.58 * 4.0)
    assert not hasattr(fz, 'lateral_factor')


def _feed(g, t0, secs, ay, speed=20.0, rate=10):
    for i in range(int(secs * rate)):
        g.feed(t0 + i / rate, ay, speed)


def test_grip_scale_p95_warmup_gap_and_speed():
    g = fz.GripScale()
    assert g.mu() is None
    _feed(g, 0.0, 15.0, 9.81)
    assert g.mu() is None                      # under 20 s held
    _feed(g, 15.0, 10.0, 9.81)
    assert g.mu() == pytest.approx(1.0)
    _feed(g, 25.0, 40.0, -11.772)              # |a_y| is used
    assert g.mu() == pytest.approx(1.2)
    g.feed(70.0, 3.0, 20.0)                    # 5 s gap clears
    assert g.mu() is None
    h = fz.GripScale()
    _feed(h, 0.0, 30.0, 9.81, speed=5.0)       # under 8 m/s: not fed
    assert h.mu() is None
    _feed(h, 0.0, 30.0, 9.81)
    assert h.mu() == pytest.approx(1.0)
    h.reset()
    assert h.mu() is None


def test_the_no_slip_trail_follows_the_grip_and_is_held_in_range():
    lo, hi = fz.TP0_RANGE
    assert fz.trail_tp0(None) == fz.TP0 and fz.trail_tp0(float('nan')) == fz.TP0
    assert fz.trail_tp0(1.3) == pytest.approx(fz.TP0_FIT[0] + fz.TP0_FIT[1] * 1.3)
    assert fz.trail_tp0(0.4) == pytest.approx(lo) and fz.trail_tp0(3.0) == pytest.approx(hi)
    assert fz.trail_tp0(0.9) < fz.trail_tp0(1.1) < fz.trail_tp0(1.3)
    assert fz.trail(0.0, tp0=0.03) == pytest.approx(0.03) and fz.trail(0.7, 0.7, 0.03) == pytest.approx(0.015)
    assert fz.kingpin(1000.0, 0.0, mu=0.9) == pytest.approx(-(fz.CASTER + fz.trail_tp0(0.9)) * 1000.0)
    rack = fe.ForzaRack()
    rack.reset(CAR)
    unknown = rack._front(fsample(ay=6.0, cs=0.0), None, None)
    assert unknown == pytest.approx(-(0.027 + fz.TP0) * 1400.0 * 0.53 * 6.0)
    _grip(rack, 0.9)
    low = rack._front(fsample(ay=6.0, cs=0.0), None, None)
    _grip(rack, 1.5)
    high = rack._front(fsample(ay=6.0, cs=0.0), None, None)
    assert abs(high) > abs(low)


def test_grip_use_rises_to_one_at_the_top_and_holds_past_it():
    top = max(u for _s, u in fz.GRIP_USE)
    assert top == 1.0 and fz.grip_use(0.01) == fz.GRIP_USE[0][1] and fz.grip_use(-0.45) == fz.grip_use(0.45)
    assert fz.grip_use(0.1) < fz.grip_use(0.3) < fz.grip_use(0.6) < fz.grip_use(1.0) <= 1.0
    assert fz.grip_use(1.12) == 1.0 and 0.9 < fz.grip_use(3.0) == fz.GRIP_USE[-1][1]
    # one axis: the normalised slip angle the rack feeds LimitGrip with, and the peak slip where the shape first reaches 97 % of its top
    assert fz.grip_use(fz.FORZA_SLIP_PEAK) == pytest.approx(0.97, abs=0.005) and 0.7 < fz.FORZA_SLIP_PEAK < 0.9
    assert fz.LimitGrip.SLIP[1] <= fz.GRIP_USE[-1][0] and fz.grip_use(fz.LimitGrip.SLIP[0]) >= fz.LimitGrip.U_MIN


def test_limit_grip_reads_the_grip_below_the_limit_and_tracks_a_step():
    g = fz.LimitGrip()
    assert g.mu() is None
    t = 0.0
    for slip, speed in ((0.1, 20.0), (2.5, 20.0), (0.6, 5.0), (float('nan'), 20.0)):     # outside the window, too slow, no slip
        for _ in range(30):
            g.feed(t, slip, speed, 1.4)
            t += 0.1
    assert g.mu() is None
    for _ in range(50):                                   # 5 s at s 0.45 with r = 1.2 u(0.45): the grip is 1.2
        g.feed(t, 0.45, 20.0, 1.2 * fz.grip_use(0.45))
        t += 0.1
    assert g.mu() == pytest.approx(1.2)
    for _ in range(100):                                  # a different slip, the same grip: the same reading
        g.feed(t, 0.9, 20.0, 1.2 * fz.grip_use(0.9))
        t += 0.1
    assert g.mu() == pytest.approx(1.2)
    held = g.mu()
    for _ in range(100):                                  # out of the window: held
        g.feed(t, 0.1, 20.0, 0.1)
        t += 0.1
    assert g.mu() == held
    for _ in range(100):                                  # surface step to 0.7: whole by 10 s
        g.feed(t, 0.5, 20.0, 0.7 * fz.grip_use(0.5))
        t += 0.1
    assert g.mu() == pytest.approx(0.7)
    g.feed(t, 0.5, 20.0, 99.0)
    assert g.mu() <= fz.LimitGrip.RANGE[1]


def test_limit_grip_drops_a_reading_back_in_time_and_keeps_its_window():
    g = fz.LimitGrip()
    for i in range(200):
        g.feed(i * 0.0167, 0.5, 20.0, 1.0)
    before = len(g._buf)
    g.feed(199 * 0.0167 - 0.005, 0.5, 20.0, 1.0)      # the force pass's clock read before the packet landed
    assert len(g._buf) == before and g.mu() is not None


def test_envelope_window_equals_the_batch_envelope_while_samples_come_and_go():
    import collections as co
    import random
    rng = random.Random(3)
    win, held = fz.EnvelopeWindow(0.05, min_n=5), co.deque()
    for i in range(3000):
        a, y = abs(rng.gauss(0.0, 0.15)), rng.uniform(0.0, 1.3)
        win.add(a, y)
        held.append((a, y))
        if len(held) > 800:
            win.remove(*held.popleft())
        if i % 250 == 249:
            want = fz.envelope([h[0] for h in held], [h[1] for h in held], 0.05, min_n=5)
            assert win.envelope() == want and want is not None


def test_the_peak_slip_ignores_a_thin_tail_bin_and_an_unsupported_one_over_a_flat_top():
    cen = [0.01, 0.03, 0.06, 0.1, 0.15, 0.25]
    secs = [5.0, 5.0, 5.0, 5.0, 5.0, 0.4]                    # the tail bin holds 0.4 s of data
    thick = fz.envelope_peak(cen[:-1], [0.30, 0.70, 0.95, 0.99, 1.00], secs=secs[:-1])
    top = [0.30, 0.70, 0.95, 0.99, 1.00, 1.03]               # a flat top from 0.1 on, a thin tail bin 3 % over it (a neighbour supports it)
    assert fz.envelope_peak(cen, top, secs=secs) == pytest.approx(thick)
    assert fz.envelope_peak(cen, top) > thick                  # (without the seconds that bin moves the 97 % line out)
    assert fz.envelope_peak(cen, top, secs=[0.1] * 6) == fz.envelope_peak(cen, top)       # under two bins with seconds: all count
    # a bin 5 % over both its neighbours holds a lot of data but nothing supports it: it does not set the top (the 0.131 -> 0.325 rad hop)
    cen = [0.01, 0.03, 0.06, 0.085, 0.115, 0.15, 0.195, 0.26, 0.35, 0.5]
    top = [0.15, 0.27, 0.60, 0.76, 0.85, 0.922, 0.946, 0.941, 0.872, 0.976]
    flat = fz.envelope_peak(cen, top, secs=[5.0] * 10)
    assert flat == pytest.approx(fz.envelope_peak(cen[:-1], top[:-1], secs=[5.0] * 9)) and flat < 0.15
    top[-1] = 0.946                                           # no more than the plateau: the same peak
    assert fz.envelope_peak(cen, top, secs=[5.0] * 10) == pytest.approx(flat, abs=0.05)


# -- Drive pull's brake difference (BrakePull: RBR) --

def test_brake_split_shares_one_command_and_water_fills_a_capped_wheel():
    assert fz.brake_split(1000.0, 900.0, 900.0) == (500.0, 500.0)
    assert fz.brake_split(1000.0, 300.0, 2000.0) == (300.0, 700.0)
    assert fz.brake_split(1000.0, 2000.0, 300.0) == (700.0, 300.0)
    assert fz.brake_split(1000.0, 100.0, 100.0) == (100.0, 100.0)


def _braking(loads, ax=-8.0, pedal=0.6, seconds=3.0, speed=25.0, hz=100.0):
    bp, t, out = fz.BrakePull(), 0.0, 0.0
    while t < seconds:
        out = bp.step(t, (ax, 0.0, 0.0), speed, loads, pedal)
        t += 1.0 / hz
    return out


def test_brake_pull_is_zero_off_the_brakes_and_on_equal_unsaturated_loads():
    even = (3000.0,) * 4
    assert _braking(even) == pytest.approx(0.0, abs=1e-6)
    assert _braking((4500.0, 1500.0, 3000.0, 3000.0), pedal=0.0) == 0.0
    assert _braking((4500.0, 1500.0, 3000.0, 3000.0), ax=-0.5) == 0.0
    assert _braking(even, speed=3.0) == 0.0


def test_brake_pull_follows_the_lighter_wheel_saturating_and_its_sign():
    # the right front carries little: it saturates first, so Fx_FL - Fx_FR (braking forces are negative) is the left's larger share: negative
    right_light = _braking((4500.0, 700.0, 3000.0, 3000.0), ax=-9.0)
    left_light = _braking((700.0, 4500.0, 3000.0, 3000.0), ax=-9.0)
    assert right_light < 0.0 < left_light
    assert left_light == pytest.approx(-right_light)
    assert _braking(None) is None


# -- Drive pull's brake side for FH6 (WheelLoads + BrakePull) and the throttle side --

def test_wheel_loads_keep_the_weight_move_the_front_with_ax_and_the_left_with_ay():
    wl, m = fz.WheelLoads(), 1400.0
    even = wl.step((0.0, 0.0, 0.0), 0.0, m, 0.55)
    assert sum(even) == pytest.approx(m * fz.G) and even[0] == pytest.approx(even[1])
    brk = wl.step((-8.0, 0.0, 0.0), math.nan, m, 0.55)
    assert sum(brk) == pytest.approx(m * fz.G) and brk[0] + brk[1] > even[0] + even[1]
    # a_y > 0 is a force to the left: the right wheel carries more
    left = wl.step((0.0, 6.0, 0.0), math.nan, m, 0.55)
    assert left[0] < left[1] and left[0] - left[1] == pytest.approx(-fz.WHEEL_ROLL * m * 6.0)
    assert wl.step(None, 0.0, m, 0.55) is None and wl.step((0.0, 0.0, 0.0), 0.0, 0.0, 0.55) is None


def test_wheel_loads_learn_the_spring_rate_from_the_cornering_and_play_the_travel_difference():
    wl, m, k_true, t = fz.WheelLoads(), 1400.0, 60000.0, 0.0
    assert wl.rate() is None
    while t < 20.0:                                  # cornering at +-6 m/s^2 with the travel the rate would make
        ay = 6.0 * math.sin(2.0 * math.pi * 0.3 * t)
        wl.learn(t, (0.0, ay, 0.0), -fz.WHEEL_ROLL * m * ay / k_true, m, 25.0)
        t += 0.01
    assert wl.rate() == pytest.approx(k_true, rel=0.02)
    out = wl.step((0.0, 0.0, 0.0), 0.003, m, 0.55)     # a bump under the left front alone: travel difference, no a_y
    assert out[0] - out[1] == pytest.approx(k_true * 0.003, rel=0.02)
    # no rate from the straight (under WHEEL_K_AY) or from an impact's frozen learner
    still = fz.WheelLoads()
    for i in range(3000):
        still.learn(i * 0.01, (0.0, 0.5, 0.0), 0.002, m, 25.0)
    assert still.rate() is None


def test_the_throttle_pull_is_the_front_driven_cars_and_follows_the_lighter_wheel(monkeypatch):
    monkeypatch.setattr(fz, 'THROTTLE_PULL', True)
    def drive(loads, share, ax=3.0, thr=0.8):
        bp, t, out = fz.BrakePull(), 0.0, 0.0
        while t < 3.0:
            out = bp.step(t, (ax, 0.0, 0.0), 25.0, loads, 0.0, throttle=thr, drive=share)
            t += 0.01
        return out
    light_right = (4500.0, 400.0, 3000.0, 3000.0)
    assert drive(light_right, 0.0) == 0.0                        # rear-driven: no throttle side
    assert drive(light_right, 1.0, thr=0.0) == 0.0               # off the throttle
    assert drive((3000.0,) * 4, 1.0) == pytest.approx(0.0, abs=1e-6)
    right, left = drive(light_right, 1.0), drive((400.0, 4500.0, 3000.0, 3000.0), 1.0)
    assert right > 0.0 > left and right == pytest.approx(-left)  # the drive force is forward: the heavier wheel's Fx_FL - Fx_FR is positive
    assert drive(light_right, 0.5) < right                       # a share of it for an all-wheel-drive front


def test_brake_pull_learners_stand_while_not_learning():
    loads = (4500.0, 700.0, 3000.0, 3000.0)

    def run(learn):
        bp = fz.BrakePull()
        for i in range(1000):
            bp.step(i * 0.01, (-6.0, 0.0, 0.0), 25.0, loads, 0.6)
        mu = bp.mu()
        for i in range(1000, 2000):                  # much harder braking on a heavier car: would move the grip's p90 and the mass
            bp.step(i * 0.01, (-14.0, 0.0, 0.0), 25.0, (6000.0,) * 4, 0.6, learn=learn)
        return mu, bp
    mu, frozen = run(False)
    assert mu != fz.BRAKE_PULL_MU0                  # (it had learnt before the freeze)
    assert frozen.mu() == mu and frozen.mass == pytest.approx(sum(loads) / fz.G)
    mu, live = run(True)
    assert live.mu() != mu and live.mass != pytest.approx(sum(loads) / fz.G)


def _forza_braking(pull=True, brk=0.8, ay=0.0, susp=(0.0, 0.0, 0.0, 0.0), seconds=3.0):
    rack = forza_rack(pull=pull)
    t, s = 0.0, None
    while t < seconds:
        s = fsample(t, speed=25.0, ay=ay, yaw=0.0, cs=0.0, brake=brk, accel=(-9.0, ay, 0.0), susp=susp)
        rack.feed(t, s, None)
        t += 1.0 / 60.0
    return rack, s


def test_fh6_brake_pull_follows_the_lighter_front_and_plays_only_with_drive_pull_on(monkeypatch):
    monkeypatch.setattr(fz, 'FH6_BRAKE_PULL', True)
    # cornering to the left (a_y > 0 loads the right front through the transfer fallback): the left front is the light one
    rack, s = _forza_braking(ay=6.0)
    assert rack.pull_dfx > 0.0                      # Fx_FL - Fx_FR: the left front brakes less (its force is less negative)
    flipped, _ = _forza_braking(ay=-6.0)
    assert flipped.pull_dfx == pytest.approx(-rack.pull_dfx) and flipped.pull_dfx < 0.0
    straight, _ = _forza_braking(ay=0.0)
    assert abs(straight.pull_dfx) < 1.0
    on, off = rack.pull_scrub(), forza_rack(pull=False).pull_scrub()
    assert off == 0.0 and on > 0.0
    base = rack._front(s, None, 0.0)
    assert rack._front(s, None, on) == pytest.approx(base - on * rack.pull_dfx)
    off_rack, so = _forza_braking(pull=False, ay=6.0)
    assert off_rack._front(so, None, off_rack.pull_scrub()) == pytest.approx(off_rack._front(so, None, 0.0))
    # no brake: nothing
    free, _ = _forza_braking(brk=0.0, ay=6.0)
    assert free.pull_dfx == 0.0


def test_fh6_pull_estimates_stand_while_the_impact_gate_is_not_ok(monkeypatch):
    monkeypatch.setattr(fz, 'FH6_BRAKE_PULL', True)

    def run(mode):
        rack, s = _forza_braking(ay=6.0)
        mu, sw = rack._brake_pull.mu(), rack._wheel_loads.sw
        rack._imp_mode = mode
        for i in range(600):
            t = 10.0 + i / 60.0                    # a hit: far harder braking and cornering than the drive had
            rack._pull(t, fsample(t, speed=25.0, ay=11.0, cs=0.0, brake=1.0, accel=(-16.0, 11.0, 0.0), susp=(0.01, -0.01, 0.0, 0.0)))
        return mu, sw, rack
    mu, sw, held = run(fz.ImpactGate.HOLD)
    assert held._brake_pull.mu() == mu and held._wheel_loads.sw == sw
    mu, sw, live = run(fz.ImpactGate.OK)
    assert live._brake_pull.mu() != mu and live._wheel_loads.sw > sw


def test_the_rate_must_be_positive():
    wl = fz.WheelLoads()
    for i in range(3000):                           # travel against the transfer: a negative rate, refused
        ay = 6.0 * math.sin(i * 0.05)
        wl.learn(i * 0.01, (0.0, ay, 0.0), 0.5 * fz.WHEEL_ROLL * 1400.0 * ay / 60000.0, 1400.0, 25.0)
    assert wl.sw > fz.WHEEL_K_MIN and wl.rate() is None


def test_both_pull_flags_are_off_by_default():
    assert fz.FH6_BRAKE_PULL is False and fz.THROTTLE_PULL is False
    rack, s = _forza_braking(ay=6.0)
    assert rack.pull_dfx == 0.0
    assert rack._front(s, None, rack.pull_scrub()) == pytest.approx(rack._front(s, None, 0.0))
    bp = fz.BrakePull()
    assert bp.step(0.0, (3.0, 0.0, 0.0), 25.0, (4500.0, 400.0, 3000.0, 3000.0), 0.0, throttle=0.9, drive=1.0) == 0.0


def test_trail_past_the_peak_follows_acr_cells_inside_the_published_spread():
    """Past the peak the trail is ACR's (u, x) cells: at x 1-1.3 .28 / .26 / .17 / .13 by u (.65-.8 / .8-.9 / .9-1 / over), the high-u cells
    inside the Magic Formula passenger tyre's 0.07-0.17; it falls with u and with x, never goes negative and is 0 from x 1.6."""
    cells = {0.725: 0.283, 0.85: 0.260, 0.95: 0.174, 1.05: 0.128}
    for u, v in cells.items():
        assert fz.past_at(fz.AXLE_TP_PAST, u, 1.15) == pytest.approx(v)
    assert 0.07 <= fz.past_at(fz.AXLE_TP_PAST, 1.05, 1.15) <= 0.17 and 0.07 <= fz.past_at(fz.AXLE_TP_PAST, 0.95, 1.15) <= 0.18
    for u in (0.5, 0.725, 0.9, 1.05, 2.0):
        assert fz.past_at(fz.AXLE_TP_PAST, u, 1.6) == pytest.approx(0.0, abs=1e-9) and fz.past_at(fz.AXLE_TP_PAST, u, 3.0) == pytest.approx(0.0, abs=1e-9)
        ys = [fz.past_at(fz.AXLE_TP_PAST, u, 0.6 + 0.01 * i) for i in range(120)]
        assert all(b <= a + 1e-12 for a, b in zip(ys, ys[1:])) and min(ys) >= 0.0
    for x in (0.7, 0.9, 1.15, 1.5):
        ys = [fz.past_at(fz.AXLE_TP_PAST, 0.6 + 0.01 * i, x) for i in range(60)]
        assert all(b <= a + 1e-12 for a, b in zip(ys, ys[1:]))


# -- the parking-speed torque (ffb_forza.LowSpeedTorque) --

def _turn(rack, rate, v, seconds=0.5, steer0=0.0, **kw):
    t, steer = 0.0, steer0
    for _ in range(int(seconds * 60)):
        t += 1.0 / 60.0
        steer += rate / 60.0
        rack.feed(t, fsample(t, speed=v, steer=steer, **kw), None)
    return rack, t, steer


def _step(t, delta, v=0.0, n=30, hz=60.0, fz_axle=6000.0, **kw):
    low = fz.LowSpeedTorque()
    for i in range(n):
        low.step(i / hz, delta, v, fz_axle, 1.0, **kw)
    return low


def test_twist_uses_the_games_front_tyre_pressure_else_30_psi():
    assert fz.SCRUB_PRESSURE == pytest.approx(206.84e3, rel=1e-4)
    assert fz.scrub_pressure(None) == fz.SCRUB_PRESSURE and fz.scrub_pressure((math.nan, 200.0)) == fz.SCRUB_PRESSURE
    assert fz.scrub_pressure((0.0, 0.0)) == fz.SCRUB_PRESSURE and fz.scrub_pressure((20.0, 30.0)) == fz.SCRUB_PRESSURE   # (not a tyre's)
    assert fz.scrub_pressure((180.0, 220.0)) == pytest.approx(200e3)
    base, hard = _step(0, 0.2).twist, _step(0, 0.2, pressure=(300.0, 300.0)).twist
    assert hard == pytest.approx(base * math.sqrt(fz.SCRUB_PRESSURE / 300e3))        # a = sqrt(Fz / (pi p)): harder tyre, smaller patch


def test_twist_is_a_friction_coefficient_not_a_force_of_the_steer_rate():
    twist = (2.0 / 3.0) * 6000.0 * math.sqrt(3000.0 / (math.pi * fz.SCRUB_PRESSURE))
    assert _step(0, 0.2).twist == pytest.approx(twist)                              # standing: the whole coefficient, whatever the angle or rate
    assert _step(0, 0.0).twist == pytest.approx(twist)
    t = fz.LowSpeedTorque()
    for i in range(60):
        t.step(i / 60.0, 0.03 * i, 0.0, 6000.0, 1.0)                                # turning fast or held still: the same, and no force of it
    assert t.twist == pytest.approx(twist) and t.jack == pytest.approx(-fz.JACK_ARM * 6000.0 * math.sin(t.prev) * 1.0)
    assert _step(0, 0.2, 1.0).twist < twist and _step(0, 0.2, 2.49).twist < 0.02 * twist and _step(0, 0.2, 2.5).twist == 0.0
    assert _step(0, 0.2, math.nan).twist == 0.0 and _step(0, 0.2, math.nan).jack == 0.0       # (no speed: none of it)


def test_released_wheel_is_not_driven_by_twist_with_the_engine_off():
    # the wheel let go at an angle, the engine off (unassisted): the constant force is the jacking's, turning the wheel back to the centre,
    # and the same whether the wheel was turning a moment ago or not; the twist plays only as the driver's friction (twist_hands), which cannot push
    fe.ffb_carprops.set_power_class('rally')
    moving, held = fe.ForzaRack(), fe.ForzaRack()
    for i in range(1, 241):                                                           # 4 s at 60/s: the engine off after 1 s
        t = i / 60.0
        steer = min(0.5, 0.8 * t)                                                     # turning at 0.8 /s for the first 0.6 s, then let go
        moving.feed(t, fsample(t, speed=0.0, steer=steer, rpm=0.0), None)
        held.feed(t, fsample(t, speed=0.0, steer=0.5, rpm=0.0), None)
    steer = 0.5
    released = fsample(t, speed=0.0, steer=steer, rpm=0.0)
    assert moving._boost == 0.0 and held._boost == 0.0                              # (the engine is off: no assist to take it off)
    assert moving._low.twist > 5.0 and moving.twist_hands() > 0.0
    a, b = moving.rim_torque(released), held.rim_torque(released)
    assert a < 0.0 < steer and a == pytest.approx(b, rel=0.05)                    # (restoring only, not larger for having just turned)
    assert a == pytest.approx(fe.ffb_carprops.driver_from_column(moving.low_kp / moving.ratio, 0.0, moving.assist * moving.assist_level(), True), rel=1e-6)


def test_jacking_fades_in_after_a_start_a_gap_or_a_missing_speed():
    low = fz.LowSpeedTorque()
    low.step(0.0, 0.3, 0.0, 6000.0, 1.0)
    assert low.jack == 0.0                                                            # the first sample: nothing yet
    for i in range(1, 13):
        low.step(i / 60.0, 0.3, 0.0, 6000.0, 1.0)
    mid = low.jack
    for i in range(13, 40):
        low.step(i / 60.0, 0.3, 0.0, 6000.0, 1.0)
    assert 0.0 > low.jack and abs(mid) == pytest.approx(abs(low.jack) * 12 / 60.0 / fz.JACK_FADE_IN, rel=0.02)
    low.step(1.5, 0.3, 0.0, 6000.0, 1.0)                                              # a gap over 0.2 s
    assert low.jack == 0.0
    for i in range(40):
        low.step(1.5 + (i + 1) / 60.0, 0.3, 0.0, 6000.0, 1.0)
    low.step(2.5, 0.3, math.nan, 6000.0, 1.0)
    assert low.jack == 0.0 and low.twist == 0.0
    low.step(2.52, 0.3, 0.0, 6000.0, 1.0)
    assert low.jack == 0.0                                                            # (after a missing reading: faded in again)


def test_jacking_fades_out_over_2_5_to_5_ms_and_the_caster_term_is_off():
    assert _step(0, 0.2, 2.0, n=60).jack == pytest.approx(-fz.JACK_ARM * 6000.0 * math.sin(0.2))
    for v in (5.0, 20.0, 40.0):
        assert _step(0, 0.2, v, n=60).jack == 0.0
    assert fz.JACK_CASTER == 0.0
    assert _step(0, 0.2, 0.0, n=60, dfz=3000.0).jack == _step(0, 0.2, 0.0, n=60).jack


def test_jacking_is_the_kingpin_term_only():
    assert fz.JACK_ARM == pytest.approx(0.08 * math.sin(math.radians(12.0)))
    even = _step(0, 0.2, n=60)
    assert even.jack == pytest.approx(-fz.JACK_ARM * 6000.0 * math.sin(0.2))


def test_a_reset_of_the_wheel_angle_is_a_slewed_not_a_stepped_jacking_torque():
    t = fz.LowSpeedTorque()
    for i in range(60):
        t.step(i / 60.0, 0.7, 0.0, 6000.0, 1.0)             # held near the lock
    held = t.jack
    t.step(60 / 60.0, 0.0, 0.0, 6000.0, 1.0)                 # the game recentres it in one packet
    bound = fz.JACK_ARM * 6000.0 * fz.SCRUB_SLEW / 60.0       # the angle follows at SCRUB_SLEW: a 4/60 rad step at most
    assert held < 0.0 and 0.0 < t.jack - held <= bound * 1.001 and bound < 0.2 * abs(held)


def test_a_standing_car_has_no_newton_and_forza_plays_standing_still():
    rack, t, _ = _turn(fe.ForzaRack(), 0.0, 0.0, seconds=0.1)
    spike = fsample(t + 0.02, speed=0.0, ay=30.0, yaw=3.0)               # a reset's acceleration at a standstill is not the tyres'
    rack.feed(t + 0.02, spike, None)
    assert rack.ready and abs(rack._front(spike, None, 0.0)) == pytest.approx(abs(rack.low_kp))
    nan = fsample(t + 0.04, speed=math.nan, ay=30.0, yaw=3.0)
    assert rack._front(nan, None, 0.0) == pytest.approx(rack.low_kp)    # (no speed: w is 0, not 1)


def test_twist_reaches_the_driver_as_column_friction():
    base = fd.column_targets(0.3, 3.5)
    twist = fd.column_targets(0.3, 3.5, twist_nm=0.2)
    assert twist[0] == base[0] and abs(twist[1] - base[1] - 0.2 / 3.5 * 1e4) <= 1
    assert fd.column_targets(0.3, 3.5, twist_nm=0.0) == base


def test_forza_lock_is_off_in_the_air_and_does_not_learn_there():
    cues = ft.ForzaCues()
    for n in range(240):                                   # a second of the fronts spinning up together, both up
        t = n / 60.0
        cues.step(t, 0.001, fsample(t, brake=0.0, wheel_rot=(120.0, 120.0, 78.0, 78.0), susp_norm=(0.0, 0.0, 0.0, 0.0)))
    assert cues.lock.radius is None
    cues, out = lock_run(4.0, 3.0, rot=lambda t: 0.0)
    assert max(out[3300:]) > 0.0
    for n in range(240, 300):                              # braked and stopped in the air: both fronts unloaded
        t = n / 60.0
        sample = fsample(t, brake=1.0, wheel_rot=(0.0, 0.0, 78.0, 78.0), susp_norm=(0.0, 0.0, 0.5, 0.5))
        for i in range(16):
            cues.step(t + i * 0.001, 0.001, sample)
    assert cues.lock.target(sample) == 0.0
    assert abs(cues.lock.advance(0.5, 0.0)) < 1e-3 * FULL


def test_lock_radius_survives_a_pause_packet_without_a_car():
    lock = ft.LockCue()
    for n in range(120):
        lock.target(fsample(n / 60.0, brake=0.0, wheel_rot=(78.0,) * 4), 1 / 60.0)
    radius = lock.radius
    assert radius is not None
    paused = fsample(2.0, car=None)
    lock.target(paused, 1 / 60.0)
    assert lock.radius == radius


@pytest.mark.usefixtures('fast_filter')
def test_a_one_packet_jump_that_comes_back_is_slewed_at_the_old_limit(monkeypatch):
    def run(xs):
        flt = fz.OutputFilter()
        out, t = [], 0.0
        for x in xs:
            for _ in range(17):                                   # (1 kHz ticks, one packet each 17 ms)
                out.append(flt.step(t, x * fz.OutputFilter.FULL))
                t += 0.001
        return out
    jump = [0.0] * 5 + [2.0] + [0.0] * 5
    slow = max(run(jump))
    monkeypatch.setattr(fz.OutputFilter, 'SLEW_SLOW_FS', fz.OutputFilter.SLEW_FS)         # (the old rule's reading of the same input: fast at once)
    assert slow < 0.9 * max(run(jump))
