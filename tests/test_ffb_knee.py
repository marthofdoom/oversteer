"""The 1:1 mapping with a knee (wheel_torque.rim_share), the hydraulic top end (ffb_carprops) and the steering mapping's
modes (ffb_engine.RackForce). Nothing here touches a real wheel or /sys."""
import math
import random

import pytest

from oversteer import ffb_carprops as cp, ffb_engine as fe, wheel_torque as wt
from oversteer.telemetry_formats import Sample

NM = (0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 3.7)


def test_the_knee_plays_1_to_1_and_compresses_above_it():
    assert wt._gamma(0.5, 3.7, 2.1) == pytest.approx(0.413, abs=0.002)
    got = [wt.rim_share(x, 2.1, 1.0, 3.7, 0.5) for x in NM]
    assert got == pytest.approx([0.238, 0.476, 0.628, 0.713, 0.782, 0.844, 0.899, 0.920], abs=0.003)
    assert wt._gamma(0.4, 3.7, 2.1) == pytest.approx(0.490, abs=0.002)
    got = [wt.rim_share(x, 2.1, 1.0, 3.7, 0.4) for x in NM]
    assert got == pytest.approx([0.238, 0.463, 0.587, 0.679, 0.759, 0.830, 0.895, 0.920], abs=0.003)


def test_below_the_knee_it_is_a_straight_line_and_the_slope_is_continuous_at_it():
    for x in (0.0, 0.3, 1.0, 1.05):
        assert wt.rim_share(x, 2.1, 1.0, 3.7, 0.5) == pytest.approx(x / 2.1)
    eps = 1e-6
    below = wt.rim_share(1.05 - eps, 2.1, 1.0, 3.7, 0.5)
    above = wt.rim_share(1.05 + eps, 2.1, 1.0, 3.7, 0.5)
    assert (above - below) / (2 * eps) == pytest.approx(1.0 / 2.1, rel=1e-3)         # C1 at the knee
    assert wt.rim_share_slope(1.0, 2.1, 1.0, 3.7, 0.5) == 1.0
    assert wt.rim_share_slope(1.05 + eps, 2.1, 1.0, 3.7, 0.5) == pytest.approx(1.0, rel=1e-3)


def test_monotone_odd_clamped_and_the_slope_is_the_derivative():
    xs = [i * 0.01 for i in range(0, 1200)]
    shares = [wt.rim_share(x, 2.1, 1.0, 3.7, 0.5) for x in xs]
    assert all(b >= a for a, b in zip(shares, shares[1:])) and max(shares) == wt.TOP
    for x in (0.2, 1.4, 2.6, 3.4):
        assert wt.rim_share(-x, 2.1, 1.0, 3.7, 0.5) == -wt.rim_share(x, 2.1, 1.0, 3.7, 0.5)
        h = 1e-5
        d = (wt.rim_share(x + h, 2.1, 1.0, 3.7, 0.5) - wt.rim_share(x - h, 2.1, 1.0, 3.7, 0.5)) / (2 * h) * 2.1
        assert wt.rim_share_slope(x, 2.1, 1.0, 3.7, 0.5) == pytest.approx(d, rel=1e-3)
    assert wt.rim_share_slope(5.0, 2.1, 1.0, 3.7, 0.5) == 0.0


def test_a_car_within_the_budget_is_played_1_to_1_clamped_and_the_strength_acts_before_the_mapping():
    assert wt._gamma(0.5, None, 2.1) == 1.0 and wt._gamma(0.5, 1.5, 2.1) == 1.0
    assert wt.rim_share(1.2, 2.1, 1.0, 1.5, 0.5) == pytest.approx(1.2 / 2.1)
    assert wt.rim_share(9.0, 2.1) == wt.TOP
    half = wt.rim_share(1.5, 2.1, 0.5, 3.7, 0.5)
    assert half == pytest.approx(wt.rim_share(0.75, 2.1, 1.0, 3.7, 0.5))
    assert wt.rim_share(1.0, 2.1, 0.0, 3.7) == 0.0


def test_the_hydraulic_top_end(street):
    got = [cp.driver_from_column(x, 25.0, 0.0) for x in (2.0, 3.0)]
    assert got == [2.0, 3.0]                                                       # unassisted: untouched
    for x, want in ((0.5, 1.0), (2.0, 1.92), (3.0, 1.95), (4.0, 1.96), (6.0, 1.98), (9.0, 1.99)):
        assert cp._hyd(x) == pytest.approx(want, abs=0.01)
        assert cp._hyd(-x) == -cp._hyd(x)
        assert cp._hyd_inverse(cp._hyd(x)) == pytest.approx(x, rel=1e-6)
    assert cp._hyd(0.5) == 1.0 and cp._hyd(1e6) < wt.HYD_TOP_NM
    assert cp.HYD_K + cp.HYD_R == wt.HYD_TOP_NM
    assert cp._hyd_inverse(5.0) > 1e5                                              # past the asymptote: held just under it


def test_the_assisted_driver_torque_never_passes_the_top_and_round_trips():
    for speed in (0.0, 10.0, 30.0):
        prev = 0.0
        for tc in (0.5, 2.0, 8.0, 30.0, 100.0, 400.0, 3000.0):
            td = cp.driver_from_column(tc, speed, 1.0)
            assert prev <= td < wt.HYD_TOP_NM
            prev = td
            if td < 3.5:
                assert cp.column_from_driver(td, speed, 1.0) == pytest.approx(tc, rel=1e-4)
        # the slope is the derivative of the whole chain
        tc, h = 20.0, 1e-4
        d = (cp.driver_from_column(tc + h, speed, 1.0) - cp.driver_from_column(tc - h, speed, 1.0)) / (2 * h)
        assert cp.driver_slope(tc, speed, 1.0) == pytest.approx(d, rel=1e-3)


def test_the_rally_top_end_is_5_and_street_2_and_off_is_unassisted():
    # (rally fitted to a real rally car's hand torque, 2026-11-08: k 3, r 2, gain 0.9)
    assert cp.power_class() == 'rally' and cp.hyd_top() == 5.0 and wt.HYD_TOP_NM == 5.0
    assert (cp.HYD_K, cp.HYD_R) == (3.0, 2.0)
    top = cp.driver_from_column(1e6, 25.0, 1.0)
    assert top < 5.0 and top > 4.99
    assert cp._hyd(2.9) == pytest.approx(2.9 * cp.HYD_GAIN)                                               # the low and mid range are the road curve's
    rally_low = cp.driver_from_column(3.0, 25.0, 1.0)
    assert cp.set_power_class('street') == 'street' and cp.hyd_top() == 2.0 and wt.HYD_TOP_NM == 2.0
    assert cp.driver_from_column(1e6, 25.0, 1.0) < 2.0
    assert cp.driver_from_column(3.0, 25.0, 1.0) > rally_low                        # street's assist is done early: more on centre, a low top
    assert cp.set_power_class('off') == 'off'
    assert cp.power_settings()[0] == 'off'                                         # unassisted: the column torque is played
    assert cp.set_power_class('bogus') == 'rally'


def test_the_top_torque_follows_the_class():
    rack = fe.RackForce()
    rack.assist = 1.0
    rack._boost = 1.0
    assert rack.top_torque() == cp.hyd_top() == 5.0
    cp.set_power_class('street')
    assert rack.top_torque() == 2.0
    cp.set_power_class('off')
    assert rack.top_torque() != 2.0 and rack.top_torque() != 7.0                    # unassisted: its own p99-based top


# --- the 1:1 mapping ('real': wheel_torque.real_share) ---

def test_real_is_exactly_1_to_1_up_to_82_percent_of_the_usable_limit_and_tanh_above():
    peak = 3.08
    k = wt.real_knee_nm(peak)
    assert k == pytest.approx(0.82 * 0.92 * peak)
    for x in (0.0, 0.5, 1.5, 2.3, k):
        assert wt.real_share(x, peak) == pytest.approx(x / peak, abs=1e-12)
        assert wt.real_share(-x, peak) == pytest.approx(-x / peak, abs=1e-12)
    top = 0.92
    span = top - 0.82 * top
    for x in (2.5, 2.83, 3.0, 15.0):
        a = x / peak
        assert wt.real_share(x, peak) == pytest.approx(0.82 * top + span * math.tanh((a - 0.82 * top) / span))
        assert wt.real_share(x, peak) <= top                                            # (a float saturates far out)
    assert wt.real_share(4.0, peak) < top
    assert wt.real_share(1e6, peak) * peak == pytest.approx(2.83, abs=0.01)           # asymptote: 0.92 x peak
    assert wt.real_share(2.83, peak) * peak == pytest.approx(2.71, abs=0.01)


def test_real_is_the_same_for_every_car_monotone_with_a_continuous_slope_and_no_hard_clip():
    peak = 3.08
    k = wt.real_knee_nm(peak)
    xs = [i * 0.01 for i in range(0, 600)]
    shares = [wt.real_share(x, peak) for x in xs]
    assert all(b > a for a, b in zip(shares, shares[1:]))                              # strictly: no flat top
    eps = 1e-6
    assert (wt.real_share(k + eps, peak) - wt.real_share(k - eps, peak)) / (2 * eps) * peak == pytest.approx(1.0, rel=1e-3)
    for x in (0.4, 1.9, 2.6, 3.4):
        h = 1e-5
        d = (wt.real_share(x + h, peak) - wt.real_share(x - h, peak)) / (2 * h) * peak
        assert wt.real_share_slope(x, peak) == pytest.approx(d, rel=1e-3)
    assert wt.real_share_slope(1.0, peak) == 1.0 and wt.real_share_slope(20.0, peak) < 1e-6


def test_real_follows_the_usable_limit_and_the_strength_acts_before_the_mapping():
    assert wt.usable_limit(None) == wt.TOP and wt.usable_limit(0.5) == wt.LIMIT_FLOOR and wt.usable_limit(2.0) == wt.TOP
    assert wt.real_knee_nm(3.08, 0.8) == pytest.approx(0.82 * 0.8 * 3.08)
    assert wt.real_share(4.0, 3.08, 1.0, 0.8) < 0.8
    assert wt.real_share(1.0, 3.08, 0.5) == pytest.approx(0.5 / 3.08)


def test_the_usable_limit_is_read_off_the_calibrations_torque_curve():
    knots = [0.0, 0.06, 0.1, 0.25, 0.4, 0.6, 0.8, 0.9, 1.0]
    stored = {'knots': knots, 'curve': [0.0, 0.0006, 0.0444, 0.2453, 0.5504, 0.6696, 0.8546, 0.9396, 1.0]}
    assert wt.limit_from_result(stored) == pytest.approx(0.92, abs=0.011)
    early = {'knots': [0.0, 0.2, 0.4, 0.6, 0.8, 1.0], 'curve': [0.0, 0.2, 0.4, 0.6, 0.65, 0.7]}      # saturates past 0.6
    assert 0.7 <= wt.limit_from_result(early) < 0.92
    assert wt.limit_from_result({}) is None and wt.limit_from_result({'knots': [0, 1], 'curve': [0, 1]}) is None
    assert wt.pathway_of({'pathway': 'gear'}) == 'gear' and wt.pathway_of({'pathway': 'x'}) is None and wt.pathway_of(None) is None


def _rack(**kw):
    rack = fe.RackForce()
    rack.wheel_peak = 3.08
    for k, v in kw.items():
        setattr(rack, k, v)
    return rack


def test_the_rack_plays_the_real_mapping_by_default_with_rho_or_at_the_wheel_and_counts_the_exact_time():
    rack = _rack()
    assert rack.mapping == 'real' and rack.rho() == pytest.approx(279.0 / 350.0)
    rack.match = 'wheel'
    assert rack.rho() == 1.0
    rack = _rack()
    rack._now = 0.0
    for torque_h, t in ((1.0, 0.01), (1.5, 0.02), (9.0, 0.03), (9.0, 0.04)):
        rack._now = t
        share = rack.hand_share(torque_h, None)
        rack._note_exact(torque_h, share)
    assert rack.one_s == pytest.approx(0.01) and rack.eased_s == pytest.approx(0.02)
    assert rack.one_to_one_share() == pytest.approx(1.0 / 3.0)
    rack.mapping = 'knee'
    assert rack.hand_share(2.0, 5.0) == wt.rim_share(2.0, 3.08, 1.0, 5.0, rack.knee)


def test_the_engine_takes_the_limit_from_the_calibration_unless_overridden():
    engine = fe.FfbEngine()
    assert engine.usable_limit() == (None, 'default')
    engine.set_wheel_result({'knots': [0.0, 0.2, 0.4, 0.6, 0.8, 1.0], 'curve': [0.0, 0.2, 0.4, 0.6, 0.65, 0.7], 'pathway': 'gear'})
    lim, src = engine.usable_limit()
    assert src == 'calibration' and 0.7 <= lim < 0.92
    engine._requests(0.0)
    assert engine.model.limit == lim
    engine.set_usable_limit(0.8)
    assert engine.usable_limit() == (0.8, 'override')
    engine.set_usable_limit(0.0)
    assert engine.usable_limit()[1] == 'calibration'
    engine.set_match('wheel')
    engine._requests(0.0)
    assert engine.model.match == 'wheel' and engine.model.rho() == 1.0


def test_a_sample_without_its_channel_holds_the_last_force_and_eases_it_out_instead_of_dropping_to_0():
    rack = _rack()
    torque = [1.0]
    rack.rim_torque = lambda sample, *a, **k: torque[0]
    rack._now = 1.0
    good = rack.force(object())
    assert good != 0
    torque[0] = None
    for dt, frac in ((0.001, 1.0), (0.015, 1.0), (rack.MISSING_HOLD, 1.0), (rack.MISSING_HOLD + 0.015, 0.5)):
        rack._now = 1.0 + dt
        assert rack.force(object()) == pytest.approx(frac * good)
    rack._now = 1.0 + rack.MISSING_HOLD + rack.MISSING_DECAY + 0.001
    assert rack.force(object()) == 0
    torque[0] = 1.0
    rack._now = 2.0
    assert rack.force(object()) == good


def test_the_usable_limit_is_the_torque_share_the_linearised_wheel_reaches_there_not_the_command():
    knots = [0.0, 0.2, 0.4, 0.6, 0.8, 1.0]
    curve = [0.0, 0.1, 0.2, 0.3, 0.5, 1.0]              # a motor that is soft early and steepens: the command's 0.7 is torque 0.4
    soft = {'knots': knots, 'curve': [0.0, 0.1, 0.25, 0.4, 0.5, 0.52]}
    soft['curve'] = [v / 0.52 for v in soft['curve']]
    command = wt.limit_from_result({'knots': knots, 'curve': [0.0, 0.2, 0.4, 0.6, 0.65, 0.7]})         # (the same shape read as a linear then flat)
    assert wt.limit_from_result(soft) < 0.92
    assert wt.limit_from_result(soft) == pytest.approx(wt._interp(0.7, knots, soft['curve']), abs=0.2)
    assert command is not None
    # the engine reads it once per stored result
    from oversteer import ffb_engine as fe
    eng = fe.FfbEngine.__new__(fe.FfbEngine)
    eng._limit_req, eng._limit_cache, eng._wheel_req = None, None, soft
    first = eng.usable_limit()
    calls = []
    real = wt.limit_from_result
    wt.limit_from_result = lambda r: calls.append(r) or real(r)
    try:
        assert eng.usable_limit() == first and eng.usable_limit() == first and not calls
        eng._wheel_req = dict(soft)
        eng.usable_limit()
        assert len(calls) == 1
    finally:
        wt.limit_from_result = real


def test_with_the_correction_off_the_limit_is_read_in_the_command_domain():
    knots = [0.0, 0.2, 0.4, 0.6, 0.8, 1.0]
    result = {'knots': knots, 'curve': [0.0, 0.1, 0.25, 0.4, 0.5, 0.52]}
    result['curve'] = [v / 0.52 for v in result['curve']]
    on = wt.limit_from_result(dict(result, correction=True))
    off = wt.limit_from_result(dict(result, correction=False))
    assert off != on and off == wt.limit_from_result(result, linearised=False)
