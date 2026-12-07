"""An impact's acceleration comes from a contact outside the tyres, so Newton's reading of the tyres' side force (ffb_forza.front_lateral)
is not a tyre force: ffb_forza.ImpactGate holds the last good one over a reading either axle's grip cannot have produced, in RbrRack and
ForzaRack alike; cornering at the grip limit passes untouched. Cases are those of captures 20261105-162733 (t+420 s: yaw rate +0.092
rad/s in a sample, then a_y -134.9 m/s^2) and of ACR's tyre data (Fy/Fz over the grip top, 20261120-163519 and others)."""
import pytest

from oversteer import ffb_engine as fe, ffb_forza as fz
from tests.test_ffb_engine import FakeDriver, forces, levels, upload, wheel  # noqa: F401 (the autouse fixture)
from tests.test_ffb_engine import _clean_log  # noqa: F401
from tests.test_ffb_forza import fsample
from tests.test_ffb_rbr import derived_rack, physics_sample

GATE = fz.ImpactGate


def test_the_gate_passes_what_the_axles_can_carry_holds_a_spike_and_clips_what_lasts():
    gate = GATE()
    assert gate.check(0.0, 9000.0, -3000.0, 12000.0, 8000.0) == GATE.OK            # inside both axles' caps
    assert gate.check(0.01, 22000.0, -9000.0, 12000.0, 8000.0) == GATE.HOLD        # front and rear over: a contact outside the tyres
    assert gate.check(0.02, 0.0, 9000.0, 12000.0, 8000.0) == GATE.HOLD             # the rear alone
    assert gate.check(0.01 + GATE.HOLD_S + 0.001, 22000.0, -9000.0, 12000.0, 8000.0) == GATE.CLIP     # it lasts: grip the estimate lacks
    assert gate.check(0.2, 9000.0, -3000.0, 12000.0, 8000.0) == GATE.OK and gate.since is None
    assert gate.check(0.3, float('nan'), 0.0, 1.0, 1.0) == GATE.OK                 # no reading, no verdict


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
