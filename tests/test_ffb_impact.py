"""An impact's acceleration comes from a contact outside the tyres, so Newton's reading of the tyres' side force (ffb_forza.front_lateral)
is not a tyre force: ffb_forza.ImpactGate holds the last good one over a reading either axle's grip cannot have produced, in RbrRack and
ForzaRack alike; cornering at the grip limit passes untouched. Cases are those of captures 20261105-162733 (t+420 s: yaw rate +0.092
rad/s in a sample, then a_y -134.9 m/s^2) and of ACR's tyre data (Fy/Fz over the grip top, 20261120-163519 and others)."""
import math
import pytest

from oversteer import ffb_engine as fe, ffb_forza as fz
from tests.test_ffb_engine import FakeDriver, forces, levels, upload, wheel  # noqa: F401 (the autouse fixture)
from tests.test_ffb_engine import _clean_log  # noqa: F401
from tests.test_ffb_forza import fsample
from tests.test_ffb_rbr import derived_rack, physics_sample

GATE = fz.ImpactGate


def test_the_gate_passes_what_the_axles_can_carry_holds_a_spike_and_clips_what_lasts():
    gate, tau = GATE(), 0.05
    assert gate.check(0.0, 9000.0, -3000.0, 12000.0, 8000.0, tau) == GATE.OK            # inside both axles' caps
    assert gate.check(0.01, 22000.0, -9000.0, 12000.0, 8000.0, tau) == GATE.HOLD        # front and rear over: a contact outside the tyres
    assert gate.check(0.02, 0.0, 9000.0, 12000.0, 8000.0, tau) == GATE.HOLD             # the rear alone
    assert gate.check(0.01 + tau + 0.001, 22000.0, -9000.0, 12000.0, 8000.0, tau) == GATE.CLIP     # it lasts: grip the estimate lacks
    assert gate.check(0.2, 9000.0, -3000.0, 12000.0, 8000.0, tau) == GATE.OK and gate.since is None
    assert gate.check(0.3, float('nan'), 0.0, 1.0, 1.0, tau) == GATE.OK                 # no reading, no verdict


def test_a_real_reversal_is_not_held():
    gate, tau = GATE(), fz.relaxation_s(10.0)
    assert gate.check(0.0, 9000.0, -3000.0, 12000.0, 8000.0, tau) == GATE.OK
    assert gate.check(0.004, 40000.0, -3000.0, 12000.0, 8000.0, tau) == GATE.HOLD        # the spike
    assert gate.check(0.008, -9000.0, 3000.0, 12000.0, 8000.0, tau) == GATE.OK           # the next sample is a reading inside the cap, of the other sign: played as it is
    assert fz.relaxation_s(1.0) == fz.RELAX_LENGTH / fz.RELAX_V_MIN and fz.relaxation_s(40.0) < 0.011


def test_the_ramp_gate_holds_a_jump_faster_than_the_tyre_follows_and_not_a_ramp_over_the_cap():
    tau, cap = 0.02, 12000.0
    gate = GATE(ramp=True)
    gate.check(0.0, 11000.0, 0.0, cap, 9000.0, tau)
    assert gate.check(0.016, 12500.0, 0.0, cap, 9000.0, tau) == GATE.OK                  # over the cap by a ramp (aero car): cap x dt / tau allows 9600 N
    assert gate.check(0.032, 14500.0, 0.0, cap, 9000.0, tau) == GATE.OK
    assert gate.check(0.048, 30000.0, 0.0, cap, 9000.0, tau) == GATE.HOLD                # 15500 N in 16 ms: not a tyre
    plain = GATE()
    plain.check(0.0, 11000.0, 0.0, cap, 9000.0, tau)
    assert plain.check(0.016, 12500.0, 0.0, cap, 9000.0, tau) == GATE.HOLD


def test_the_margin_covers_the_tyres_own_top_in_acr_data():
    # axle Fy/Fz max over the p99 in the three post-update drives: 1.21, 1.36, 1.25
    assert GATE.MARGIN >= 1.36


def test_rbr_an_impact_sample_cannot_flip_the_derived_force():
    rack = derived_rack()
    t, dt = 0.0, 1.0 / 236.0
    for i in range(236):                                   # a corner held at ay 10 (r 1.02 on the static front load) with the yaw rate settled
        rack.feed(t, physics_sample(t, ay=10.0, yaw=0.5), None)
        t += dt
    before, fy = rack.derived, rack.fy_f
    assert before * fy < 0.0 and fy > 0.0
    # the capture's impact: the yaw rate steps in one sample (34 rad/s^2 there, over the 15 the formula clips at), then a_y -134.9
    for ay, yaw in ((10.0, 0.7), (-134.9, 0.702), (10.0, 0.5)):
        s = physics_sample(t, ay=ay, yaw=yaw)
        rack.feed(t, s, None)
        assert rack.fy_f * fy > 0.0 and rack.derived * before > 0.0, (ay, yaw)
        t += dt
    assert rack.derived == pytest.approx(before, rel=0.2)


def test_rbr_cornering_at_the_grip_limit_is_not_clipped():
    rack = derived_rack()
    t, dt = 0.0, 1.0 / 236.0
    for i in range(int(2.0 / dt)):                         # ay rising to 12.5 m/s^2 (r 1.27 on the static load) over 2 s, the grip learning with it
        ay = 12.5 * i * dt / 2.0
        rack.feed(t, physics_sample(t, ay=ay, yaw=0.0), None)
        assert rack._imp_mode == GATE.OK, (t, ay)
        t += dt
    mass = fe.car_data.entry(rack.car)['mass_kg']
    assert rack.fy_f == pytest.approx(fz.front_lateral(mass, fz.front_share('awd'), ay, 0.0), rel=0.01)    # (the a_y low-pass lags a ramp a little)


def test_forza_an_impact_sample_cannot_flip_the_force():
    rack = fe.ForzaRack()
    rack.reset('forza-fh/4259')
    t, dt = 0.0, 1.0 / 60.0
    for i in range(120):
        rack.feed(t, fsample(t, ay=9.0, yaw=0.5, dt='awd'), None)
        t += dt
    ok = rack._front(fsample(t, ay=9.0, yaw=0.5, dt='awd'), None, None)
    assert ok is not None and ok != 0.0
    for ay, yaw in ((9.0, 0.6), (-134.9, 0.6), (9.0, 0.5)):
        s = fsample(t, ay=ay, yaw=yaw, dt='awd')
        rack.feed(t, s, None)
        assert rack._front(s, None, None) * ok > 0.0, (ay, yaw)
        t += dt


def test_forza_cornering_at_the_grip_limit_is_not_clipped():
    rack = fe.ForzaRack()
    rack.reset('forza-fh/4259')
    t, dt = 0.0, 1.0 / 60.0
    for i in range(240):
        ay = 12.0 * i / 240.0                              # up to 1.22 g over four seconds, no yaw
        s = fsample(t, ay=ay, yaw=0.0, dt='awd')
        rack.feed(t, s, None)
        assert rack._imp_mode == GATE.OK, (t, ay)
        t += dt
    s = fsample(t, ay=12.0, yaw=0.0, dt='awd')
    rack.feed(t, s, None)
    assert rack._bounded(1000.0, 0) == 1000.0


def test_the_engine_fading_out_plays_no_step_at_the_end_of_the_fade():
    rack = fe.ForzaRack()
    rack.reset('forza-fh/4259')
    s = fsample(0.0, ay=12.0, dt='awd')
    rack.feed(0.0, s, None)
    out = []
    for boost in (1.0, 0.5, 0.1, 0.01, 0.0):
        rack._boost = boost
        out.append(rack.rim_torque(s))
    assert abs(out[-2] - out[-1]) < 0.1 * abs(out[-1])


def test_rbr_a_noisy_tyre_load_does_not_trip_a_real_turn_in():
    import random
    rng = random.Random(3)
    rack = derived_rack()
    t, dt = 0.0, 1.0 / 236.0
    static = fe.RbrRack.FLOOR_MASS * fz.front_share('awd') * fz.G
    modes = []
    for i in range(int(3.0 / dt)):
        ay = 10.0 * min(1.0, i * dt / 0.5)
        s = physics_sample(t, ay=ay, yaw=0.0, speed=11.0)
        half = 0.5 * static * (1.0 + 0.45 * rng.uniform(-1, 1))         # the load at 620 Hz: 45 % noise
        s.tyre_load = (half, half, 3000.0, 3000.0)
        rack.feed(t, s, None)
        modes.append(rack._imp_mode)
        t += dt
    assert set(modes) == {GATE.OK}


def test_the_assist_is_unchanged_at_full_boost_and_continuous_when_the_engine_starts():
    rack = fe.ForzaRack()
    rack.reset('forza-fh/4259')
    s = fsample(0.0, ay=12.0, dt='awd')
    rack.feed(0.0, s, None)
    rack._boost = 1.0
    mz = rack._front(s, rack.trail, 0.0)
    assert rack.rim_torque(s) == pytest.approx(fe.ffb_carprops.driver_from_column(mz / rack.ratio, s.speed, rack.assist * rack.assist_level(), True))
    out = []
    for boost in (0.0, 0.02, 0.05):                                      # the engine starting: the assist comes in from the column
        rack._boost = boost
        out.append(rack.rim_torque(s))
    assert abs(out[1] - out[0]) < 0.1 * abs(out[0]) and abs(out[2] - out[1]) < 0.1 * abs(out[0])


def test_a_one_packet_slip_step_at_low_speed_is_not_a_tyre_force():
    rack = fe.ForzaRack()
    rack.reset('forza-fh/4259')
    t, dt, out = 0.0, 1.0 / 60.0, []
    for i in range(60):
        sa = (-0.02, -0.01, -0.1, -0.1) if i < 40 else (0.09, 0.09, -0.1, -0.1)       # FH6 20261105-204107 t+3306.69: +0.11 rad on both fronts in one packet, 4.4 m/s
        s = fsample(t, speed=4.4, ay=0.5, yaw=0.0, dt='awd', slip_angle=sa)
        rack.feed(t, s, None)
        rack._gain_xx, rack._gain_xy = 0.5, -4.5              # (the lead alive, the car's learnt gain -9 m/s^2 per unit, as the capture's)
        out.append(rack._fast_ay(s, 0.5))
        t += dt
    jump = abs(out[40] - out[39])
    assert jump < 0.5                                         # (unlagged the lead moves a_y by gain x the tanh step, about 1.4 m/s^2 here; through the lag about a fifth of it in the first packet)


def _yawing(rack, t, dt, n, rate):
    """n samples at dt of a car at 30 m/s whose yaw rate is rate(i); returns rack.rdot_tyre after each."""
    out = []
    for i in range(n):
        rack.feed(t, fsample(t, ay=0.0, yaw=rate(i), dt='awd'), None)
        out.append(rack.rdot_tyre)
        t += dt
    return out


def test_forza_yaw_acceleration_follows_the_tyres_lag_not_a_single_sample():
    dt = 1.0 / 60.0
    rack = fe.ForzaRack()
    rack.reset('forza-fh/4259')
    tau = fz.relaxation_s(fsample(0.0, ay=0.0, yaw=0.0, dt='awd').speed)
    ramp = _yawing(rack, 0.0, dt, 60, lambda i: 0.5 * i * dt)             # a clean ramp, rdot = 0.5 rad/s^2
    assert ramp[-1] == pytest.approx(0.5, rel=0.02)                       # played undelayed once past a few tau (the lag is on the level, not a ramp's slope)
    assert tau < 3 * dt                                                    # (the lag at speed is less than three packets)
    rack = fe.ForzaRack()
    rack.reset('forza-fh/4259')
    still = _yawing(rack, 0.0, dt, 30, lambda i: 0.0)
    jit = _yawing(rack, 30 * dt, dt, 1, lambda i: 0.02)                   # one sample of yaw rate +0.02 rad/s (rdot raw +-1.2 rad/s^2)
    assert abs(jit[0]) < abs(rack.rdot) and abs(jit[0]) < 0.8 * 0.02 / dt  # the lagged reading is under the raw one
    after = _yawing(rack, 31 * dt, dt, 2, lambda i: 0.0)
    assert max(abs(x) for x in after) < abs(rack.rdot) + 1.0 and still[-1] == 0.0


def test_forza_a_held_impact_plays_the_tyres_own_force_from_their_slip_without_a_step():
    import math
    rack = fe.ForzaRack()
    rack.reset('forza-fh/4259')
    t, dt = 0.0, 1.0 / 60.0

    def sample(i, ay=None):
        slip = 0.4 * math.sin(i / 20.0)
        return fsample(t, speed=30.0, ay=-12.0 * slip / 0.4 if ay is None else ay, yaw=0.0, dt='awd', slip_angle=(slip,) * 4)
    for i in range(600):                                   # a slalom: the slip and Newton's force agree, the slope is learnt
        rack.feed(t, sample(i), None)
        t += dt
    assert rack._tyre.g and rack._xf == 0.0
    last = rack._front(sample(600), None, None)
    modes, outs = [], []
    for i in range(600, 606):                              # a wall: a_y -134.9 for six samples
        s = sample(i, ay=-134.9)
        rack.feed(t, s, None)
        modes.append(rack._imp_mode)
        outs.append(rack._front(s, None, None))
        t += dt
    assert any(m != GATE.OK for m in modes) and rack._xf > 0.0
    assert all(abs(b - a) < 0.5 * abs(last) + 50.0 for a, b in zip([last] + outs, outs))
    for i in range(606, 700):                              # and back to Newton: the share played falls to 0
        rack.feed(t, sample(i), None)
        t += dt
    assert rack._xf == 0.0


def _slalom_rack():
    import math
    rack = fe.ForzaRack()
    rack.reset('forza-fh/4259')
    t, dt = 0.0, 1.0 / 60.0

    def sample(t, slip, ay):
        return fsample(t, speed=30.0, ay=ay, yaw=0.0, dt='awd', slip_angle=(slip,) * 4)
    for i in range(600):                                   # the slip and Newton's force agree: the slope is learnt
        slip = 0.4 * math.sin(i / 20.0)
        rack.feed(t, sample(t, slip, -12.0 * slip / 0.4), None)
        t += dt
    assert rack._tyre.g
    return rack, sample, t, dt


def test_forza_newton_far_from_the_slip_route_is_not_a_tyre_force_but_a_reversal_of_both_is():
    rack, sample, t, dt = _slalom_rack()
    rack.feed(t, sample(t, 0.4, -12.0), None)               # steady slip, a_y agrees
    assert rack._imp_mode == GATE.OK
    t += dt
    rack.feed(t, sample(t, 0.4, 12.0), None)                # a_y flips against the same slip, Newton itself under the grip cap: a contact, not a tyre
    assert rack._imp_mode != GATE.OK
    rack, sample, t, dt = _slalom_rack()
    for i in range(200):                                   # a real reversal: slip and a_y flip together
        slip = 0.35 if i % 40 < 20 else -0.35
        rack.feed(t, sample(t, slip, -12.0 * slip / 0.4), None)
        assert rack._imp_mode == GATE.OK or i % 20 < 2, (i, rack._imp_mode)
        t += dt
