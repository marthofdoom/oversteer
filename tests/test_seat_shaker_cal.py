"""The seat shaker's calibration from its controllers' motion sensors: the analysis on synthetic sensor streams
(folded frequencies, noise, a missing sensor), the whole run on a simulated chair, the stored file, what the live path
takes from it (starts, response curves, floors, the clunk's route, the crossover's default), the protection against
sustained high output, and the wear watch. No device: a simulated rig and pipes."""
import json
import math
import os
import re
import struct
import time
from types import SimpleNamespace

import numpy as np
import pytest

from oversteer import seat_shaker as ss
from oversteer import seat_shaker_cal as cal
from oversteer import seat_shaker_calrun as run
from oversteer import seat_shaker_hd as hd
from oversteer import seat_shaker_process as sp


def stream(rate, seconds, parts=(), noise=0.0, seed=1, t0=0.0, gravity=9.81):
    """A sensor's samples: each part (Hz, amplitude, axis) a sine, on gravity along z, with white noise."""
    rng = np.random.RandomState(seed)
    t = t0 + np.arange(int(seconds * rate)) / rate
    a = rng.normal(0.0, noise, (len(t), 3)) if noise else np.zeros((len(t), 3))
    a[:, 2] += gravity
    for hz, amp, axis in parts:
        a[:, axis] += amp * np.sin(2.0 * math.pi * hz * t + 0.4)
    return cal.Stream(t, a, np.zeros((len(t), 3)))


# -- the analysis --

def test_rms_takes_gravity_and_a_lean_out_and_keeps_a_folded_vibrations_power():
    assert cal.rms(stream(250.0, 1.0)) == pytest.approx(0.0, abs=1e-9)
    assert cal.rms(stream(250.0, 1.0, [(30.0, 2.0, 0)])) == pytest.approx(2.0 / math.sqrt(2.0), rel=0.02)
    # 160 Hz on a 200 Hz sensor shows at 40 Hz, on a 250 Hz one at 90 Hz: the power is the same
    assert cal.rms(stream(200.0, 1.0, [(160.0, 2.0, 0)])) == pytest.approx(2.0 / math.sqrt(2.0), rel=0.02)
    assert cal.rms(stream(250.0, 1.0, [(160.0, 2.0, 0)])) == pytest.approx(2.0 / math.sqrt(2.0), rel=0.02)
    leaning = stream(250.0, 1.0)
    leaning.a[:, 0] += 0.5 * leaning.t                                # a slow lean is not a vibration
    assert cal.rms(leaning) == pytest.approx(0.0, abs=1e-9)
    assert cal.rms(stream(250.0, 0.02)) is None and cal.rms(None) is None
    assert cal.sample_rate(stream(200.0, 1.0)) == pytest.approx(200.0) and cal.sample_rate(stream(200.0, 0.02)) is None


def test_tone_reads_a_known_frequency_through_the_fold_and_through_noise():
    for rate in (200.0, 250.0):
        for hz in (41.0, 80.0, 160.0, 320.0, 640.0):
            if min(cal.fold(hz, rate), rate / 2.0 - cal.fold(hz, rate)) < cal.BAD_ALIAS_HZ:
                continue
            s = stream(rate, 0.3, [(hz, 0.5, 2), (hz * 1.37, 0.4, 0)], noise=0.05)        # (another line and noise beside it)
            assert cal.tone(s, hz) == pytest.approx(0.5 / math.sqrt(2.0), rel=0.08), (rate, hz)
    quiet = stream(200.0, 0.3, noise=0.05)
    assert cal.tone(quiet, 160.0) < 0.02                              # the same fit on noise alone: far under the RMS (0.087)
    assert cal.tone(stream(200.0, 0.3, [(200.0, 1.0, 2)]), 200.0) is None      # folds onto 0 Hz: cannot be told from the mean
    assert cal.tone(stream(200.0, 0.3, [(100.0, 1.0, 2)]), 100.0) is None      # onto Nyquist: one phase only
    assert cal.tone(stream(200.0, 0.05), 50.0) is None


def test_fold_and_clear_frequency():
    assert cal.fold(160.0, 200.0) == pytest.approx(40.0) and cal.fold(160.0, 250.0) == pytest.approx(90.0)
    assert cal.fold(640.0, 200.0) == pytest.approx(40.0) and cal.fold(30.0, 200.0) == 30.0
    for hz in (41.0, 100.0, 126.0, 200.0, 250.0, 320.0, 640.0):
        moved = cal.clear_frequency(hz, [250.0, 200.0])
        assert abs(math.log2(moved / hz)) <= 6.0 / 32.0 + 1e-9
        for rate in (250.0, 200.0):
            assert cal.BAD_ALIAS_HZ <= cal.fold(moved, rate) <= rate / 2.0 - cal.BAD_ALIAS_HZ, (hz, moved, rate)
    assert cal.clear_frequency(70.0, [250.0, 200.0]) == 70.0          # already clear: not moved
    # a quarter or a third of a sample rate: the third or the second harmonic would fold onto the tone itself
    for hz in (50.0, 62.5, 66.7, 83.3, 150.0):
        moved = cal.clear_frequency(hz, [250.0, 200.0])
        assert moved != hz
        for rate in (250.0, 200.0):
            assert all(abs(cal.fold(k * moved, rate) - cal.fold(moved, rate)) >= cal.HARMONIC_HZ for k in (2, 3)), (hz, rate)
    assert cal.clear_frequency(100.0, []) == 100.0 and cal.clear_frequency(100.0, [None]) == 100.0


def test_a_motors_speed_is_told_from_two_sensors_of_different_rates():
    for real in (22.0, 38.0, 87.0, 131.0, 163.0, 210.0):
        lines = [(cal.peak_hz(stream(rate, 0.5, [(real, 1.0, 0), (real, 1.0, 1)], noise=0.02), rate), rate) for rate in (250.0, 200.0)]
        hz, sure = cal.resolve_hz(lines)
        assert sure and hz == pytest.approx(real, abs=2.5), (real, lines)
    assert cal.resolve_hz([(40.0, 200.0)]) == (40.0, False)           # one sensor: the line as seen, and not sure
    assert cal.resolve_hz([(None, 200.0), (40.0, None)]) == (None, False)
    assert cal.resolve_hz([(40.0, 200.0), (40.0, 200.0)]) == (40.0, False)       # the same rate twice tells nothing more
    assert cal.peak_hz(stream(200.0, 0.05), 200.0) is None


def test_noise_and_what_clears_it():
    rest = stream(200.0, 3.0, noise=0.01)
    noise = cal.noise_of(rest)
    assert noise['a'] == pytest.approx(0.01 * math.sqrt(3.0), rel=0.1) and noise['a'] <= noise['a_max'] < 1.3 * noise['a']
    assert noise['rate'] == pytest.approx(200.0) and noise['n'] == 600
    assert cal.noise_of(stream(200.0, 0.2)) is None and cal.noise_of(None) is None
    assert cal.above(0.05, 0.03) == pytest.approx(0.04) and cal.above(0.02, 0.03) == 0.0


def test_ratio_is_taken_on_the_same_sensors_and_says_what_it_could_not_do_cleanly():
    # a sensor on each controller: each one's gain cancels, and so does where it sits (near one output, far from the other)
    pad, switch = {'erm': 2.0, 'hd': 0.6}, {'erm': 0.3, 'hd': 1.0}    # each seen whole by its own sensor, at 0.3 by the other
    assert cal.ratio(pad, switch) == (pytest.approx(2.0), [])
    assert cal.ratio({'erm': 4.0, 'hd': 0.6}, {'erm': 0.6, 'hd': 1.0}) == (pytest.approx(2.0), [])     # a sensor reading double
    assert cal.ratio(pad, switch, band={'erm', 'hd'})[1] == []
    assert cal.ratio(pad, switch, band={'erm'}) == (pytest.approx(2.0), ['folded'])       # one of them saw it folded: said
    value, flags = cal.ratio({'erm': 2.0, 'hd': None}, switch)
    assert value == pytest.approx(2.0 / 0.3) and flags == ['one-sided']                  # the pad's sensor alone favours the pad
    assert cal.ratio({'erm': 2.0}, {'hd': 0.3}) == (None, [])
    assert cal.in_band(80.0, {'erm': 250.0, 'hd': 200.0}) == {'erm', 'hd'}
    assert cal.in_band(100.0, {'erm': 250.0, 'hd': 200.0}) == {'erm'} and cal.in_band(160.0, {'erm': 250.0, 'hd': 200.0}) == set()
    assert cal.in_band(None, {'erm': 250.0}) == set()


def test_crossing():
    assert cal.crossing([(40.0, 0.25), (80.0, 0.5), (160.0, 2.0)]) == (pytest.approx(113.1, abs=0.5), 'measured')
    assert cal.crossing([(41.0, 1.5), (80.0, 3.0)]) == (40.0, 'low')
    assert cal.crossing([(41.0, 0.1), (160.0, 0.5)]) == (200.0, 'high')
    assert cal.crossing([(220.0, 0.5), (300.0, 2.0)])[0] == 200.0     # held to the setting's range
    assert cal.crossing([]) == (None, 'none') and cal.crossing([(80.0, None)]) == (None, 'none')


@pytest.fixture(scope='module', autouse=True)
def small_chair():
    """The simulated chair shakes a tenth as much as the real one: its feel threshold is 10 mg here (the real figure
    has its own tests below)."""
    real, ss.FEEL_MG = ss.FEEL_MG, 10.0
    yield
    ss.FEEL_MG = real


FEEL = 10.0 / 1000.0 * cal.G                                          # the small chair's threshold, m/s2


def test_erm_motor_finds_the_start_and_a_rising_curve():
    noise = {'own': {'a': 0.002, 'a_max': 0.0025, 'g': 0.1, 'g_max': 0.12}, 'far': None}
    quiet, loud = 0.0021, lambda m: 0.02 + 3.0 * (m - 0.2) ** 2      # (a reading counts at 10 x the noise: 0.02)
    steps = [{'m': m, 'own': quiet if m < 0.35 else loud(m), 'own_g': 0.1, 'far': None, 'hz': None} for m in
             (0.1, 0.2, 0.3, 0.325, 0.35, 0.375, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0)]
    steps[1]['own'] = 0.2                                             # a knock at 0.2: not where it turns (0.3 is quiet again)
    motor = cal.erm_motor(steps, noise)
    net = lambda m: cal.above(loud(m), 0.002)                        # (the noise's power is taken off)
    assert motor['turns'] == 0.35 and motor['reached'] == 0.375       # it shows from 0.35 and is felt from 0.375
    assert net(0.35) < FEEL < net(0.375)
    assert motor['start'] == pytest.approx(0.35 + 0.025 * (FEEL - net(0.35)) / (net(0.375) - net(0.35)), abs=1e-3)
    curve = motor['curve']
    assert curve[0] == [motor['start'], 10.0] and curve[-1][0] == 1.0 and all(a[1] <= b[1] for a, b in zip(curve, curve[1:]))
    assert curve[-1][1] == pytest.approx(net(1.0) / cal.G * 1000.0) and motor['full']['seat'] == curve[-1][1]     # mg at the seat
    assert motor['sensors'] == ['own'] and motor['flags'] == []
    # the noise only says which steps count: a step that is over the threshold but does not show is not the start
    steps[1]['own'] = quiet
    steps[2]['own_g'] = steps[3]['own_g'] = 0.5                       # (the gyro alone is not a reading: only the acceleration is held to SNR_MIN)
    assert cal.erm_motor(steps, noise)['turns'] == 0.35 and cal.erm_motor(steps, noise)['reached'] == 0.375
    never = cal.erm_motor([dict(s, own=quiet, own_g=0.1) for s in steps], noise)
    assert never['start'] is None and never['turns'] is None and never['curve'] is None
    # no sensor of its own: the other controller's
    far = cal.erm_motor([dict(s, far=s['own'], own=None, own_g=None) for s in steps[3:]], {'own': None, 'far': noise['own']})
    assert far['start'] == motor['start'] and far['sensors'] == ['far'] and far['curve'][0][0] == far['start']


def test_the_start_is_where_the_seat_gets_100_mg_on_one_scale_for_both_sensors(monkeypatch):
    monkeypatch.setattr(ss, 'FEEL_MG', 100.0)
    # the two sensors as on the chair on 2026-12-08: the DualShock reads gravity 0.838 g, the Switch 1.023 g
    own = {'a': 0.002, 'a_max': 0.003, 'g': 0.1, 'g_max': 0.12, 'gravity': [-0.02, -0.81, -0.21]}
    far = {'a': 0.0005, 'a_max': 0.0008, 'g': 0.1, 'g_max': 0.12, 'gravity': [0.0, 0.0, 1.023]}
    assert cal.scale_of(own) == pytest.approx(1.0 / 0.837, rel=2e-3) and cal.scale_of(far) == pytest.approx(1.0 / 1.023)
    assert cal.scale_of(None) == 1.0 and cal.scale_of({'gravity': [0.0, 0.0, 0.3]}) == 1.0      # no sensor's scale: left alone
    mg = lambda v: v / 1000.0 * cal.G
    # the bursts of that day, as each sensor read them (mg): the strong motor at 0.45 and 0.70
    assert cal.seat({'own': mg(99.9), 'far': mg(88.1)}, {'own': 1.0 / 0.838, 'far': 1.0 / 1.023}) == pytest.approx(101.3, abs=0.5)
    assert cal.seat({'own': mg(251.1), 'far': mg(262.4)}, {'own': 1.0 / 0.838, 'far': 1.0 / 1.023}) == pytest.approx(277.0, abs=1.0)
    assert cal.seat({'own': mg(50.0), 'far': None}) is None and cal.seat({}) is None and cal.seat({'own': mg(50.0)}) == pytest.approx(50.0)
    reference = cal.feel_reference({'erm': 1.0 / 0.838, 'hd': 1.0 / 1.023})                  # 100 mg as each reads it
    assert reference['erm'] == pytest.approx(mg(83.8)) and reference['hd'] == pytest.approx(mg(102.3))
    # a sweep through those: read by the pad's sensor alone 100 mg would be passed at 0.45; at the seat it is earlier
    level = lambda m: (26.4 * (m - 0.069)) ** 2                       # mg at the seat (speed squared through the two bursts)
    steps = [{'m': m, 'own': mg(level(m) * 0.838 * 1.064), 'own_g': 0.1, 'far': mg(level(m) * 1.023 / 1.064), 'hz': None}
             for m in (0.3, 0.35, 0.4, 0.425, 0.45, 0.475, 0.5, 0.7, 1.0)]
    motor = cal.erm_motor(steps, {'own': own, 'far': far})
    assert motor['sensors'] == ['own', 'far'] and motor['turns'] == 0.3
    assert motor['start'] == pytest.approx(0.069 + 10.0 / 26.4, abs=0.005) and motor['reached'] == 0.45
    assert motor['curve'][0][1] == 100.0 and motor['curve'][-1][1] == pytest.approx(level(1.0), rel=0.01)
    assert cal.erm_starts({'motors': {'strong': motor}})[0] == motor['start']
    # a motor that is over the threshold when it first turns starts there; one that never gets there has no curve
    strong = cal.erm_motor([dict(s, own=4.0 * s['own'], far=4.0 * s['far']) for s in steps], {'own': own, 'far': far})
    assert strong['start'] == 0.3 and strong['curve'][0][1] > 100.0 and 'over the feel threshold from its first turn' in strong['flags']
    weak = cal.erm_motor([dict(s, own=0.1 * s['own'], far=0.1 * s['far']) for s in steps], {'own': own, 'far': far})
    # (held at its most it would run at full for any level: it plays from its first turn as an uncalibrated motor)
    assert weak['start'] == weak['turns'] == 0.3 and weak['reached'] is None and weak['curve'] is None
    assert weak['flags'] == ['under the feel threshold at its most: plays from its first turn, without the response curve']
    assert cal.erm_starts({'motors': {'strong': weak}})[0] == 0.3 and cal.erm_curves({'motors': {'strong': weak}})[0] is None
    assert ss.ErmMapper.magnitude(0.1, start=0.3) < ss.ErmMapper.magnitude(0.5, start=0.3) < 1.0
    lone = cal.erm_motor([dict(s, far=0.004) for s in steps], {'own': own, 'far': far})    # nothing reaches the other sensor
    assert lone['sensors'] == ['own'] and "seen by one sensor only: the seat's level is that sensor's" in lone['flags']


def test_hd_point_fits_the_ladder_and_says_from_where_it_shows():
    ladder = [(a, {'hd': 0.002 if a < 0.2 else 0.5 * a, 'erm': 0.001}) for a in (0.1, 0.2, 0.4, 0.7, 1.0)]
    point = cal.hd_point(ladder, {'hd': 0.002, 'erm': 0.002})
    assert point['gain']['hd'] == pytest.approx(0.5) and point['gain']['erm'] is None
    assert point['seen_from'] == 0.2
    assert point['detect']['hd'] == pytest.approx(cal.SNR_MIN * 0.002 / 0.5) and point['detect']['erm'] is None
    nothing = cal.hd_point([(a, {'hd': 0.001}) for a in (0.1, 1.0)], {'hd': 0.002})
    assert nothing['gain']['hd'] is None and nothing['seen_from'] is None


def test_floors_match_the_pads_start_and_a_folded_view_only_lowers_one():
    rates = {'erm': 250.0, 'hd': 200.0}

    def point(gain):                                                  # (seen whole by its own sensor, at 0.3 by the pad's)
        return {'gain': {'hd': gain, 'erm': 0.3 * gain if gain else None}, 'detect': {'hd': 0.02 if gain else None, 'erm': None},
                'seen_from': 0.1}
    reference = {'erm': 0.2, 'hd': 0.06}                              # the strong motor at its start, on both sensors
    points = {'low': [(50.0, point(0.1)),                             # weak down here: twice full would be needed
                      (80.0, point(4.0 / 3.0)),                       # 0.15 delivers the reference
                      (160.0, point(10.0 / 3.0)),                     # folded on both sensors, strong: 0.06
                      (250.0, point(0.05)),                           # folded and weak: would be over the shipped floor
                      (320.0, point(None))],                          # never showed
              'high': [(320.0, point(20.0))]}                         # the reference is under what clears the noise
    floors = cal.hd_floors_from(points, reference, rates, erm_hz=20.0)
    low = {hz: (a, flags) for hz, a, flags in floors['low']}
    assert low[50.0] == (hd.FLOOR_MAX, ['weak'])
    assert low[80.0] == (pytest.approx(0.15), [])
    assert low[160.0] == (pytest.approx(0.06), ['aliased', 'unanchored'])     # under the shipped 0.5: taken (over 100 Hz: relative only)
    assert low[250.0][0] == 0.5 and 'aliased' in low[250.0][1]        # over it, from a folded view: the shipped floor stays
    assert low[320.0] == (0.5, ['unseen'])
    assert floors['high'][0][1] == pytest.approx(0.02)                # never under what clears the noise
    # one sensor only: it favours its own controller, so the figure may only lower the shipped floor
    one = cal.hd_floors_from({'low': points['low'][:2]}, {'erm': 0.2, 'hd': None}, rates, erm_hz=20.0)
    assert [(a, flags) for _hz, a, flags in one['low']] == [(0.5, ['aliased', 'one-sided', 'weak']), (0.5, ['aliased', 'one-sided'])]
    # no pad to compare with: the amplitude that clears the noise
    alone = cal.hd_floors_from({'low': points['low'][:2]}, None, rates)
    assert [(a, flags) for _hz, a, flags in alone['low']] == [(0.02, ['detect']), (0.02, ['detect'])]
    table = hd.clean_floors({'low': [[hz, a] for hz, a, _f in floors['low']]})
    assert hd.feel_floor(80.0, table['low']) == pytest.approx(0.15)


def test_pair_crossover_and_strengths():
    rates = {'erm': 250.0, 'hd': 200.0}

    def point(gain, seen=0.2):
        return {'gain': {'hd': gain, 'erm': 0.3 * gain}, 'seen_from': seen}
    rows = [(41.0, point(0.05)), (50.0, point(0.1, 0.9)), (63.0, point(0.2, 0.9)), (80.0, point(0.4, 0.3)), (88.0, point(1.0)),
            (160.0, point(4.0))]
    pair = cal.pair_result({'erm': 0.5, 'hd': 0.15}, 42.0, rows, rates)       # (the Switch over the pad: twice its gain)
    assert [r[1] for r in pair['ratios']] == pytest.approx([0.1, 0.2, 0.4, 0.8, 2.0, 8.0])
    # the lowest ladder frequency over the strong motor's 42 Hz where the Switch is measurable (from 0.5 of its amplitude)
    assert pair['crossover_how'] == 'measured' and pair['crossover'] == 80
    assert '42' in pair['why'] and 'measurable' in pair['why']
    assert pair['strengths'] == {'erm': 100, 'hd': 100, 'ratio': pytest.approx(2.339, rel=0.01)}      # never one turned down to the other: ratio is said only
    assert pair['flags'] == []
    never = cal.pair_result({'erm': 50.0, 'hd': 15.0}, 42.0, [(f, point(g, 0.9)) for f, g in ((80.0, 0.4), (160.0, 4.0))], rates)
    assert never['crossover'] == 200 and never['crossover_how'] == 'high' and never['strengths']['erm'] == 100
    one = cal.pair_result({'erm': 0.5, 'hd': None}, 42.0, rows, rates)
    assert one['flags'][0] == 'one sensor only: it favours the controller it sits on'
    assert cal.pair_result({'erm': None, 'hd': None}, None, [], rates)['crossover'] is None


def test_the_phone_table_scales_the_switch_and_floors_become_anchored():
    assert cal.phone_factor('057e:2009', 160.0) == pytest.approx(28.96) and cal.phone_factor('057e:2009', 80.0) == pytest.approx(15.41)
    mid = cal.phone_factor('057e:2009', 120.0)
    assert 17.86 < mid < 18.88 or 17.0 < mid < 19.0
    assert cal.phone_factor('057e:2009', 40.0) is None and cal.phone_factor('057e:2009', 250.0) is None
    assert cal.phone_factor('1234:5678', 100.0) is None and cal.phone_factor(None, 100.0) is None
    point = cal.anchor_point({'gain': {'erm': 0.5, 'hd': 0.08}, 'detect': {}}, 160.0, {'erm': '054c:05c4', 'hd': '057e:2009'}, {'erm': 1.2, 'hd': 1.0})
    assert point['true']['hd'] == pytest.approx(0.08 * 28.96) and point['true']['erm'] == pytest.approx(0.5 * 1.2 * 1.11, rel=0.01)
    assert point['gain'] == {'erm': 0.5, 'hd': 0.08}                                     # (the raw gain is kept)
    floors = cal.hd_floors_from({'low': [(160.0, point)], 'high': []}, {'hd': 1.0}, {'erm': 250.0, 'hd': 200.0}, feel=None)
    row = floors['low'][0]
    assert 'anchored' in row[2] and 'unanchored' not in row[2]
    # the threshold (flat 100 mg) against 0.08 x 28.96 = 2.32 m/s2 per unit (never under the detection clear)
    assert row[1] >= min(cal.ss.FEEL_MG / 1000.0 * cal.G / (0.08 * 28.96), hd.FLOOR_MAX) * 0.98
    assert row[1] < 0.3


def test_envelope_times_and_the_clunk():
    rate, tau = 250.0, 0.08
    t = np.arange(int(3.0 * rate)) / rate
    level = np.where((t >= 1.0) & (t < 2.0), 1.0 - np.exp(-(t - 1.0) / tau), 0.0)
    level = np.where(t >= 2.0, np.exp(-(t - 2.0) / 0.15), level)
    a = np.zeros((len(t), 3))
    a[:, 0], a[:, 1] = level * np.cos(2 * math.pi * 40.0 * t), level * np.sin(2 * math.pi * 40.0 * t)
    s = cal.Stream(t, a, np.zeros((len(t), 3)))
    rise, fall = cal.envelope_times(s, 1.0, 2.0, 1.0)
    assert rise[0.63] == pytest.approx(tau, abs=0.04) and rise[0.1] < rise[0.63] < rise[0.9]
    assert fall == pytest.approx(0.15, abs=0.04)
    window, amplitude = cal.clunk_window()
    assert amplitude == pytest.approx(0.3 * 0.55) and window == pytest.approx(0.11 * math.log(0.165 / 0.056), rel=1e-3)
    share = cal.envelope_at(s, 1.0, window, 1.0)
    assert share == pytest.approx(1.0 - math.exp(-(window - 0.03) / tau), abs=0.12)
    assert cal.clunk_view(share, rise[0.63], fall)['on_erm'] is True
    slow = cal.clunk_view(0.2, 0.4, 0.5)
    assert slow['on_erm'] is False and '20%' in slow['why']
    assert cal.clunk_view(None, None, None)['on_erm'] is None
    assert cal.envelope_times(None, 0.0, 1.0, 1.0) == ({0.1: None, 0.63: None, 0.9: None}, None)


# -- the run, on a simulated chair --

class FakeRig:
    """Two controllers on a seat. The pad's motors stall under `stall`, then spin at a speed that rises with the
    magnitude, with a first-order spin-up (`tau`); the vibration grows with the square of the speed and its frequency
    with the speed (the weak motor's runs past both sensors' Nyquist frequency). The Switch's actuators are a
    resonance at 160 Hz. Each sensor sees its own controller whole and the other's through the seat (`through`);
    `lowpass` {sensor: Hz} is a sensor's own filter. hold() advances the simulated time and makes the samples."""

    def __init__(self, erm=True, hd_out=True, sensors=('erm', 'hd'), rates=None, noise=0.001, stall=(0.33, 0.22),
                 tau=(0.08, 0.04), full=(1.0, 3.0), top_hz=(40.0, 170.0), through=0.3, lowpass=None, seed=3, clip=None):
        self.clip = clip                                              # the actuators' travel: their vibration is cut off at this (m/s2)
        self._erm, self._hd, self.sensors = erm, hd_out, sensors
        self.rates = rates or {'erm': 250.0, 'hd': 200.0}
        self.noise, self.stall, self.tau, self.full, self.top_hz = noise, stall, tau, full, top_hz
        self.through, self.lowpass = through, lowpass or {}
        self.rng = np.random.RandomState(seed)
        self.now = 10.0
        self.speed, self.phase = [0.0, 0.0], [0.0, 0.0]
        self.samples = {s: ([], [], []) for s in sensors}
        self.next = {s: self.now for s in sensors}
        self.holds = []                                               # (seconds, strong, weak, side)

    def has(self, which):
        return self._erm if which == 'erm' else self._hd

    def stream(self, which):
        if which not in self.samples:
            return None
        t, a, g = self.samples[which]
        return cal.Stream(np.concatenate(t) if t else [], np.concatenate(a) if a else [], np.concatenate(g) if g else [])

    @staticmethod
    def lra(hz):
        r = hz / 160.0
        return 0.4 * r * r / math.sqrt((1.0 - r * r) ** 2 + (r / 5.0) ** 2)

    def _seen(self, sensor, hz):
        corner = self.lowpass.get(sensor)
        return 1.0 if not corner else 1.0 / np.sqrt(1.0 + (hz / corner) ** 2)

    def hold(self, seconds, strong=0.0, weak=0.0, side=None, pair=None):
        side = side or (pair and (pair[0] or pair[1]))               # (the sweep's actuators one at a time: one of them is as good as both here)
        if (strong or weak or side) and seconds > run.MAX_ON:
            raise ValueError("a test signal longer than MAX_ON")
        self.holds.append((seconds, strong, weak, side))
        start = self.now
        for sensor in self.sensors:
            rate = self.rates[sensor]
            t = np.arange(self.next[sensor], start + seconds, 1.0 / rate)
            self.next[sensor] = t[-1] + 1.0 / rate if len(t) else self.next[sensor]
            u = t - start
            a = self.rng.normal(0.0, self.noise, (len(t), 3))
            a[:, 2] += 9.81
            g = self.rng.normal(0.0, 0.05, (len(t), 3))
            for i, m in enumerate((strong, weak)):
                target = 0.0 if not self._erm or m < self.stall[i] else (m - 0.5 * self.stall[i]) / (1.0 - 0.5 * self.stall[i])
                speed = target + (self.speed[i] - target) * np.exp(-u / self.tau[i])
                phase = self.phase[i] + 2.0 * math.pi * self.top_hz[i] * (
                    target * u + (self.speed[i] - target) * self.tau[i] * (1.0 - np.exp(-u / self.tau[i])))
                size = self.full[i] * speed ** 2 * (1.0 if sensor == 'erm' else self.through) * self._seen(sensor, self.top_hz[i] * speed)
                a[:, 0] += size * np.cos(phase)
                a[:, 1] += size * np.sin(phase)
                g[:, 2] += 5.0 * size * np.cos(phase)
            if side is not None and self._hd:
                for hz, amp in ((side[0], side[1]), (side[2], side[3])):
                    wave = amp * self.lra(hz) * np.sin(2.0 * math.pi * hz * t)
                    if self.clip:
                        wave = np.clip(wave, -self.clip, self.clip)
                    a[:, 2] += wave * (1.0 if sensor == 'hd' else self.through) * self._seen(sensor, hz)
            for store, values in zip(self.samples[sensor], (t, a, g)):
                store.append(values)
        for i, m in enumerate((strong, weak)):                         # the motors' state at the end of the hold
            target = 0.0 if not self._erm or m < self.stall[i] else (m - 0.5 * self.stall[i]) / (1.0 - 0.5 * self.stall[i])
            decay = math.exp(-seconds / self.tau[i])
            self.phase[i] += 2.0 * math.pi * self.top_hz[i] * (target * seconds + (self.speed[i] - target) * self.tau[i] * (1.0 - decay))
            self.speed[i] = target + (self.speed[i] - target) * decay
        self.now = start + seconds
        return start


@pytest.fixture(scope='module')
def chair():
    rig = FakeRig()
    return rig, run.run(rig, out=lambda line: None)


QUIET = dict(out=lambda line: None)


def test_run_is_gentle_and_short(chair):
    rig, _result = chair
    driven = [(s, a, b, side) for s, a, b, side in rig.holds if a or b or side]
    assert max(s for s, *_rest in driven) <= run.MAX_ON
    assert sum(s for s, *_rest in rig.holds) < 230.0                  # about three minutes
    full = [s for s, a, b, _side in driven if max(a, b) >= 1.0]
    assert len(full) == 4 and sum(full) <= 4.0                        # each motor at full twice, a second each
    for (s, a, b, side), after in zip(rig.holds, rig.holds[1:]):
        if a or b:                                                    # an ERM burst: one motor, and a rest as long as it ran
            assert not (a and b) and after[1:] == (0.0, 0.0, None) and after[0] >= s
        elif side:
            assert after[1:] == (0.0, 0.0, None)
    strong = [a for _s, a, _b, _side in driven if a]
    assert strong[:10] == list(run.ERM_COARSE)                        # rising, from the smallest
    with pytest.raises(ValueError):
        run.Rig().hold(run.MAX_ON + 0.1, strong=0.5)


def test_run_finds_the_starts_the_curves_and_the_motors_speeds(chair):
    rig, (results, _pair, notes) = chair
    assert notes == []
    motors = results['erm']['motors']
    assert motors['strong']['turns'] == 0.4 and motors['weak']['turns'] == 0.3         # the stalls (0.33, 0.22) on the coarse steps
    for name, i in (('strong', 0), ('weak', 1)):
        motor = motors[name]
        curve = ss.clean_curve(motor['curve'])
        assert curve[0] == (motor['start'], 10.0) and curve[-1][0] == 1.0
        # the seat's level: the geometric mean of the two sensors (its own and the one that sees it through the seat)
        seat = lambda m: rig.full[i] * math.sqrt(rig.through) * ((m - 0.5 * rig.stall[i]) / (1.0 - 0.5 * rig.stall[i])) ** 2
        assert curve[-1][1] == pytest.approx(seat(1.0) / cal.G * 1000.0, rel=0.1)
        assert seat(motor['start']) == pytest.approx(FEEL, rel=0.12) and motor['start'] > motor['turns']     # where it delivers the threshold
        assert motor['reached'] - 0.1 < motor['start'] <= motor['reached'] and motor['flags'] == []
        assert motor['full']['hz'] == pytest.approx(rig.top_hz[i], abs=3.0)             # 170 Hz: over both sensors' Nyquist, told from the two
        assert motor['rise_63'] == pytest.approx(1.58 * rig.tau[i], abs=0.05)       # (63 % of the vibration: 79 % of the speed)
        assert len(motor['repeat']) == 2 and cal._spread(motor['repeat']) < 0.05
        # through the curve the delivered vibration follows the amplitude on the shared line up to the knee, then
        # bends to arrive at the motor's most
        top = ss.curve_top(curve, 10.0)
        slope = ss.feel_slope(top)
        got = [seat(ss.curve_magnitude(curve, x, slope, 10.0)) / FEEL for x in (0.0, 0.2, 0.4, 0.6, 0.8, 1.0)]
        steps = np.diff(got)
        assert steps[:3] == pytest.approx(0.2 * slope, rel=0.2) and steps[3] > steps[4] > 0.2 * steps[0]
        assert got[0] == pytest.approx(1.0, rel=0.12) and got[-1] == pytest.approx(top, rel=0.1)
    assert results['erm']['coupling']['strong'] == pytest.approx(rig.through, rel=0.15)
    assert 0.2 < results['erm']['clunk']['share'] < 0.5 and results['erm']['clunk']['on_erm'] is False     # 80 ms of spin-up: too slow


def test_run_measures_the_switch_ladder_the_floors_and_the_pair(chair):
    rig, (results, pair, _notes) = chair
    item = results['hd']
    response = dict(map(tuple, item['response']))
    for hz, gain in response.items():
        if gain is not None:
            assert gain == pytest.approx(rig.lra(hz) / math.sqrt(2.0), rel=0.12), hz
    assert sum(g is not None for g in response.values()) >= 8
    for hz in response:                                               # every frequency played is one both sensors can read
        for rate in rig.rates.values():
            assert cal.BAD_ALIAS_HZ <= cal.fold(hz, rate) <= rate / 2.0 - cal.BAD_ALIAS_HZ
    floors = hd.clean_floors(item['floors'])
    assert set(floors) == {'low', 'high'} and all(0.0 < a <= hd.FLOOR_MAX for band in floors.values() for _f, a in band)
    low = dict(floors['low'])
    in_band = [hz for hz in low if 60.0 < hz < 90.0]
    assert len(in_band) == 2
    for hz in in_band:                                                # the amplitude that delivers the threshold at the seat
        assert low[hz] == pytest.approx(min(FEEL / (rig.lra(hz) / math.sqrt(2.0) * math.sqrt(rig.through)), hd.FLOOR_MAX), rel=0.25), hz
    assert 0.02 < dict(floors['low'])[max(f for f in low if f <= 160.0)] < 0.2        # little of it at the resonance
    for hz, c in item['coupling']:
        if c is not None and hz > 60.0:
            assert c == pytest.approx(rig.through, rel=0.25)
    # the crossover: the lowest ladder frequency over the strong motor's where the Switch is measurable
    assert pair['crossover_how'] in ('measured', 'high') and 40 <= pair['crossover'] <= 200 and pair['why']
    assert pair['strengths']['hd'] == 100 and pair['strengths']['erm'] == 100          # each plays its own band: neither is turned down


def test_a_sensors_own_filter_never_raises_a_floor_over_the_shipped_one():
    plain = run.run(FakeRig(), out=lambda line: None)[0]['hd']
    filtered = run.run(FakeRig(lowpass={'erm': 60.0, 'hd': 50.0}), out=lambda line: None)[0]['hd']
    for band in ('low', 'high'):
        notes = dict(map(tuple, filtered['floor_notes'][band]))
        for (hz, a), (_hz, b) in zip(filtered['floors'][band], plain['floors'][band]):
            if hz > 125.0:
                assert a <= max(b, hd.feel_floor(hz, band=band)) + 1e-9 and ('aliased' in notes.get(hz, ()) or 'unseen' in notes.get(hz, ()))


def test_run_with_noise_a_missing_sensor_or_one_output():
    noisy = run.run(FakeRig(noise=0.003), out=lambda line: None)[0]
    quiet = run.run(FakeRig(), out=lambda line: None)[0]['erm']['motors']['strong']
    strong = noisy['erm']['motors']['strong']
    assert 0.4 <= strong['turns'] <= 0.5                              # the smallest steps drown: it shows later, never earlier
    assert strong['start'] == pytest.approx(quiet['start'], abs=0.03)  # the start is a level, not the noise's: it does not move
    only_far = run.run(FakeRig(sensors=('hd',)), out=lambda line: None)
    strong = only_far[0]['erm']['motors']['strong']
    assert strong['sensors'] == ['far'] and strong['start'] > quiet['start'] and strong['curve']     # (the far sensor alone reads less)
    assert only_far[1]['crossover'] is not None
    only_own = run.run(FakeRig(sensors=('erm',)), out=lambda line: None)
    strong = only_own[0]['erm']['motors']['strong']
    assert strong['sensors'] == ['own'] and strong['turns'] == 0.4 and strong['start'] < quiet['start'] and only_own[0]['hd']['floors']['low']
    pad_only = run.run(FakeRig(hd_out=False), out=lambda line: None)
    assert set(pad_only[0]) == {'erm'} and pad_only[1] is None
    hd_only = run.run(FakeRig(erm=False), out=lambda line: None)
    assert set(hd_only[0]) == {'hd'} and hd_only[1] is None
    # the Switch alone has the same threshold: its floors are the amplitude for it, not where it clears the noise
    assert not any('detect' in flags for _hz, flags in hd_only[0]['hd']['floor_notes']['low'])
    for (hz, alone), (_hz, paired) in zip(hd_only[0]['hd']['floors']['low'], run.run(FakeRig(), out=lambda line: None)[0]['hd']['floors']['low']):
        assert alone == pytest.approx(paired, abs=0.01), hz
    with pytest.raises(RuntimeError, match="no motion sensor"):
        run.run(FakeRig(sensors=()), out=lambda line: None)


def test_a_slow_motor_does_not_get_the_clunk():
    fast = run.run(FakeRig(tau=(0.02, 0.04), hd_out=False), out=lambda line: None)[0]['erm']
    assert fast['clunk']['on_erm'] is True and fast['clunk']['share'] > 0.8
    slow = run.run(FakeRig(tau=(0.35, 0.04), hd_out=False), out=lambda line: None)[0]['erm']
    assert slow['clunk']['on_erm'] is False and slow['clunk']['share'] < cal.CLUNK_SHARE
    lines = []
    run.report({'erm': slow}, None, ["a note"], lines.append)
    text = '\n'.join(lines)
    assert "too short for the pad's motor" in text and "Strong motor: delivers 10 mg at the seat" in text and "Note: a note" in text


def test_report_reads(chair):
    _rig, (results, pair, notes) = chair
    lines = []
    run.report(results, pair, notes, lines.append)
    text = '\n'.join(lines)
    for part in ("Strong motor: delivers 10 mg at the seat (the feel threshold) at 0.5", "first turns at 0.400", "Weak motor: delivers",
                 "Gear-change clunk", "Switch low band floors",
                 "Crossover: ", "Strengths: pad 100 %, Switch 100 %"):
        assert part in text, part


# -- the sensor's reader --

def _events(*frames):
    out = b''
    for stamp, values in frames:
        out += run.EVENT.pack(0, 0, run.EV_MSC, run.MSC_TIMESTAMP, stamp)
        for code, value in values.items():
            out += run.EVENT.pack(0, 0, run.EV_ABS, code, value)
        out += run.EVENT.pack(0, 0, run.EV_SYN, run.SYN_REPORT, 0)
    return out


def test_imu_reader_makes_samples_in_units_on_the_devices_own_clock():
    r, w = os.pipe()
    os.set_blocking(r, False)
    reader = run.ImuReader(r, vendor=0x057e)                          # (a pipe: no evdev ioctl answers; the kernel's units by vendor)
    try:
        # one report of three samples 5 ms apart, arriving together; an axis that did not change sends no event
        os.write(w, _events((1000000, {0: 4096, 2: -4096, 3: 14247}), (1005000, {0: 2048}), (1010000, {})))
        for _ in range(200):
            if len(reader.stream()) == 3:
                break
            import time
            time.sleep(0.005)
        s = reader.stream()
        assert len(s) == 3
        assert np.diff(s.t) == pytest.approx([0.005, 0.005])
        assert s.a[0] == pytest.approx([cal.G, 0.0, -cal.G]) and s.a[1][0] == pytest.approx(cal.G / 2.0) and s.a[2][0] == pytest.approx(cal.G / 2.0)
        assert s.g[0][0] == pytest.approx(1.0)
    finally:
        reader.close()
        os.close(w)
    assert struct.calcsize('llHHi') == run.EVENT.size


# -- the file --

def _entry(start=0.35, full=1.0, repeat=(1.0, 1.01)):
    curve = [[start, 0.05], [0.6, 0.3], [1.0, full]]
    return {'kind': 'erm', 'name': 'Pad', 'motors': {'strong': {'start': start, 'curve': curve, 'full': {'own': full}, 'repeat': list(repeat)},
                                                       'weak': {'start': 0.225, 'curve': None, 'full': {'own': 0.5}}},
            'clunk': {'on_erm': False}}


def test_store_keeps_each_controller_by_its_address_and_the_live_path_reads_it():
    key = cal.key_of(0x054c, 0x05c4, 'AC:FD:93:E8:4A:5F')
    assert key == '054c:05c4:ac:fd:93:e8:4a:5f' and cal.key_of(0x57e, 0x2009) == '057e:2009:'
    assert cal.load()['devices'] == {} and cal.crossover() is None and cal.take_pending() is None
    hd_key = cal.key_of(0x057e, 0x2009, '98:B6:E9:3F:DF:C8')
    cal.store({key: _entry(), hd_key: {'kind': 'hd', 'name': 'Pro', 'floors': {'low': [[41.0, 0.7], [80.0, 0.2]], 'high': [[320.0, 2.0]]}}},
              ((key, hd_key), {'crossover': 112, 'crossover_how': 'measured', 'strengths': {'erm': 100, 'hd': 40, 'ratio': 2.5}}))
    data = cal.load()
    item = cal.entry(data, 0x054c, 0x05c4, 'ac:fd:93:e8:4a:5f')
    assert item['date'] and item['history'][0]['strong']['start'] == 0.35 and item['wear'] == []
    assert cal.entry(data, 0x054c, 0x05c4) is item                    # the address unknown: the only one of the model
    assert cal.entry(data, 0x054c, 0x05c4, '00:00:00:00:00:01') is None              # another unit: not its calibration
    assert cal.entry(data, 0x045e, 0x028e) is None
    assert cal.erm_starts(item) == (0.35, 0.225)
    assert cal.erm_curves(item)[0] == ((0.35, 0.05), (0.6, 0.3), (1.0, 1.0)) and cal.erm_curves(item)[1] is None
    assert cal.clunk_on_erm(item) is False and cal.clunk_on_erm(None) is True
    floors = cal.hd_floors(cal.entry(data, 0x057e, 0x2009))
    assert floors == {'low': ((41.0, 0.7), (80.0, 0.2))}              # (a band with a floor out of range is left out)
    assert cal.crossover() == 112
    # (levelled by the response curve; strengths an older calibration set are taken back, by the first such run only)
    pending = cal.take_pending()
    assert pending == {'date': item['date'], 'crossover': 112, 'strengths': {}, 'reset': sorted(pending['reset'])}
    assert key in pending['reset'] and cal.load(fresh=True)['levelled'] is True
    assert cal.take_pending() is None and cal.crossover() == 112     # taken once; the calibration itself stays
    assert cal.erm_starts(None) == (None, None) and cal.erm_curves({'motors': {'strong': {'curve': 'x'}}}) == (None, None)


def test_a_file_that_is_not_a_calibration_is_the_shipped_defaults(caplog):
    with open(cal.path(), 'w') as f:
        f.write('{"version": 99}')
    assert cal.load() == {'version': cal.VERSION, 'devices': {}, 'pairs': {}}
    with open(cal.path(), 'w') as f:
        f.write('not json')
    assert cal.load(fresh=True)['devices'] == {}
    assert sp._calibration((0x054c, 0x05c4), 'x') is None and sp._calibration(None) is None


def test_wear_watch_flags_a_start_or_a_response_that_moved():
    key = cal.key_of(0x054c, 0x05c4, 'a')
    cal.store({key: _entry()}, now=1.0e9)
    assert cal.store({key: _entry(start=0.375, full=0.95)}, now=1.1e9)['devices'][key]['wear'] == []      # within a step and the repeat
    worn = cal.store({key: _entry(start=0.45, full=0.6)}, now=1.2e9)['devices'][key]
    assert len(worn['wear']) == 2 and 'now starts at 0.450 (was 0.375' in worn['wear'][0] and 'wear' in worn['wear'][0]
    assert '-37%' in worn['wear'][1]
    assert len(worn['history']) == 3 and [h['strong']['start'] for h in worn['history']] == [0.35, 0.375, 0.45]
    dead = dict(_entry())
    dead['motors'] = dict(dead['motors'], strong={'start': None, 'curve': None, 'full': {'own': None}})
    assert 'no longer shows' in cal.store({key: dead}, now=1.3e9)['devices'][key]['wear'][0]
    assert cal.drift({'date': 'd', 'response': [[80.0, 1.0], [160.0, 2.0]]}, {'response': [[80.0, 1.1], [160.0, 1.0]]}) == [
        "the actuators' vibration at 160 Hz is -50% against d"]
    # a noisy pair of runs (their own repeats 12 % apart) needs a larger change
    assert cal.drift(cal.summary(_entry(repeat=(1.0, 1.12))), cal.summary(_entry(full=0.75, repeat=(0.75, 0.76)))) == []


# -- what the live path does with it --

def test_curve_magnitude_and_clean_curve():
    curve = ss.clean_curve([[1.0, 1.0], [0.35, 0.04], [0.5, 0.2], [0.6, 0.15], [0.8, 0.5], [0.8, 0.9], [1.2, 3.0], [0.2, -1.0]])
    assert curve == ((0.35, 0.04), (0.5, 0.2), (0.6, 0.2), (0.8, 0.5), (1.0, 1.0))        # sorted, lifted, in range, once each
    assert ss.curve_magnitude(curve, 0.0) == 0.35 and ss.curve_magnitude(curve, 1.0) == 1.0
    assert ss.curve_magnitude(curve, -1.0) == 0.35 and ss.curve_magnitude(curve, 2.0) == 1.0
    # the shared response curve: the line to the knee (KNEE of the range, at the amplitude KNEE_AT), then the bend
    top = ss.curve_top(curve)
    assert top == pytest.approx(25.0) and ss.feel_slope(top) == pytest.approx(ss.KNEE * 24.0 / ss.KNEE_AT)
    knee = 0.04 * (1.0 + ss.KNEE * 24.0)
    assert ss.curve_response(curve, ss.curve_magnitude(curve, ss.KNEE_AT)) == pytest.approx(knee)
    assert ss.curve_response(curve, ss.curve_magnitude(curve, ss.KNEE_AT / 2.0)) == pytest.approx(0.04 + (knee - 0.04) / 2.0)
    values = [ss.curve_magnitude(curve, x / 20.0) for x in range(21)]
    assert all(a <= b for a, b in zip(values, values[1:]))
    for bad in (None, [], [[0.5, 1.0]], [[0.4, 1.0], [0.8, 1.0]], 'x', [[0.4, 'a'], [0.5, 1.0]], [[0.4, float('nan')], [1.0, 1.0]]):
        assert ss.clean_curve(bad) is None
    assert ss.ErmMapper.magnitude(0.5, start=0.45) == pytest.approx(0.71875)              # as before without a curve
    assert ss.ErmMapper.magnitude(0.5, start=0.45, curve=curve) == round(ss.curve_magnitude(curve, 0.5) * 32) / 32
    assert ss.ErmMapper.magnitude(0.05, start=0.45, curve=curve) == 0.0                   # the gate is the same
    assert ss.erm_start((0x054c, 0x05c4), 0) == 0.45 and ss.erm_start((0x054c, 0x05c4), 0, (0.35, None)) == 0.35
    assert ss.erm_start((0x054c, 0x05c4), 1, (0.35, None)) == 0.20 and ss.erm_start(None, 0, (0.3, 0.25)) == 0.3


def test_pad_output_plays_through_its_units_calibration(monkeypatch):
    from tests.test_seat_shaker import FakeDev
    from evdev import ecodes
    monkeypatch.setattr('oversteer.seat_shaker_hd.grab', lambda dev: False)

    def pad(uniq):
        dev = FakeDev('/dev/input/event28', 'pad', [ecodes.FF_RUMBLE])
        dev.info, dev.uniq = type('I', (), {'vendor': 0x054c, 'product': 0x05c4})(), uniq
        return sp.PadOutput('/dev/input/event28', opener=lambda path: dev)
    shipped = pad('ac:fd:93:e8:4a:5f')
    assert shipped.starts == (0.45, 0.20) and shipped.curves == (None, None) and shipped.clunk is True
    cal.store({cal.key_of(0x054c, 0x05c4, 'ac:fd:93:e8:4a:5f'): _entry()})
    mine = pad('AC:FD:93:E8:4A:5F')                                   # (a driver may spell the address in either case)
    assert mine.starts == (0.35, 0.225) and mine.curves[0][0] == (0.35, 0.05) and mine.clunk is False
    other = pad('00:11:22:33:44:55')                                  # another unit of the model: the shipped values
    assert other.starts == (0.45, 0.20) and other.curves == (None, None) and other.clunk is True


def test_the_clunk_goes_to_the_switch_whole_where_the_pad_cannot_play_it():
    parts = {'hz': 60.0, 'engine': 0.3, 'thump': 0.2, 'surge': 0.0}
    usual = ss.part_gains(parts, 80.0)
    assert usual['clunk'][0] == 1.0 and usual['clunk'][1] == 0.0      # 32 Hz under an 80 Hz crossover: the pad's
    moved = ss.part_gains(parts, 80.0, clunk_high=True)
    assert moved['clunk'] == (0.0, 1.0) and {k: v for k, v in moved.items() if k != 'clunk'} == {k: v for k, v in usual.items() if k != 'clunk'}
    quiet = {'hz': 30.0, 'engine': 0.0, 'thump': 0.3, 'surge': 0.0}   # only a clunk, the engine under the crossover
    usual_side = hd.HdMapper(compensate=True).bands(quiet, 0.0, 'high', 80.0)[0]
    assert usual_side is None or usual_side[1] == 0.0                 # nothing of it on the Switch
    side = hd.HdMapper(compensate=True, clunk_high=True).bands(quiet, 0.0, 'high', 80.0)[0]
    assert side[1] == pytest.approx(hd.feel(side[0], 0.3))            # at its own level: nothing added
    full = hd.HdMapper(compensate=True, clunk_high=True).bands(quiet, 0.0, 'full', 80.0)
    assert full == hd.HdMapper(compensate=True).bands(quiet, 0.0, 'full', 80.0)          # alone it plays everything anyway


def test_hd_mapper_uses_measured_floors_and_shipped_ones_elsewhere():
    parts = {'hz': 80.0, 'engine': 0.4, 'thump': 0.0}
    shipped = hd.HdMapper(compensate=True).bands(parts)[0]
    assert shipped[1] == pytest.approx(0.5 + 0.5 * 0.4)
    measured = hd.HdMapper(compensate=True, floors={'low': [[41.0, 0.6], [80.0, 0.2], [160.0, 0.1]]}).bands(parts)[0]
    # a measured floor is the threshold: the shared response curve from it to the top (4 thresholds over the floor here)
    assert measured[1] == pytest.approx(0.2 * ss.feel_curve(0.4, 1.0 / 0.2)) and measured[0] == shipped[0]   # the frequency is not calibrated
    assert measured[1] == pytest.approx(0.2 * (1.0 + ss.feel_slope(5.0) * 0.4))          # under the knee: the line
    paired = hd.HdMapper(compensate=True, floors={'low': [[41.0, 0.6], [80.0, 0.2], [160.0, 0.1]]}, slope=20.0)
    assert 0.2 * (1.0 + ss.KNEE * 4.0) < paired.bands(parts)[0][1] < 1.0                # a stronger pad's line: over its knee, under its top
    assert paired.bands(dict(parts, engine=1.0))[0][1] == pytest.approx(1.0)
    limited = hd.HdMapper(compensate=True, floors={'low': [[41.0, 0.6], [80.0, 0.2], [160.0, 0.1]]}, limits=[[80.0, 0.6], [160.0, None]])
    assert limited.bands(dict(parts, engine=1.0))[0][1] == pytest.approx(0.6) and limited.held == 0      # arrives at the limit, not held by it
    assert hd.HdMapper(compensate=True, floors={'low': [[80.0, 0.9]]}).bands(parts) == (shipped, shipped)   # out of range: ignored
    assert hd.HdMapper(compensate=False, floors={'low': [[80.0, 0.2]]}).bands(parts)[0][1] == pytest.approx(0.4)
    assert hd.clean_floors(None) == {} and hd.clean_floors({'low': 'x'}) == {} and hd.clean_floors({'low': [[80.0, 0.2], [80.0, 0.3]]}) == {}
    assert hd.amp_step(5.0) == hd.MAX_STEP and hd.AMPLITUDES[hd.MAX_STEP] <= 1000 * hd.AMP_CEILING < hd.AMPLITUDES[hd.MAX_STEP + 1]


def test_the_response_curve_is_one_line_for_every_actuator_and_bends_into_each_ones_range():
    top = 6.0                                                         # the rig's strongest: six thresholds at its most
    slope = ss.feel_slope(top)
    knee = 1.0 + ss.KNEE * (top - 1.0)
    assert ss.feel_curve(0.0, top) == 1.0 and ss.feel_curve(1.0, top) == top and ss.feel_curve(ss.KNEE_AT, top) == pytest.approx(knee)
    assert ss.feel_curve(0.3, top) == pytest.approx(1.0 + slope * 0.3)                      # the line
    values = [ss.feel_curve(x / 200.0, top) for x in range(201)]
    steps = np.diff(values)
    assert steps.min() > 0.0 and values[-1] == top                    # rising all the way: nothing clips, the largest still differ
    at = int(round(ss.KNEE_AT * 200))
    assert steps[at + 1] == pytest.approx(steps[at - 2], rel=0.03)    # the slope is continuous through the knee
    assert 0.25 * steps[0] < steps[-1] < 0.7 * steps[0] and all(a >= b - 1e-12 for a, b in zip(steps, steps[1:]))
    # a weaker actuator of the rig: the same vibration for the same amplitude up to its own knee, then its own most
    weak = 2.5
    own_knee = ss.KNEE * (weak - 1.0) / slope
    for x in (0.0, 0.05, own_knee):
        assert ss.feel_curve(x, weak, slope) == pytest.approx(ss.feel_curve(x, top, slope))
    assert ss.feel_curve(1.0, weak, slope) == weak and ss.feel_curve(0.5, weak, slope) < weak
    inside = [ss.feel_curve(x / 100.0, weak, slope) for x in range(101)]
    assert all(a < b for a, b in zip(inside, inside[1:]))
    # one so strong that the line never reaches its knee plays the line alone; one under the threshold its most
    assert ss.feel_curve(1.0, 40.0, slope) == pytest.approx(1.0 + slope) and ss.feel_curve(0.5, 40.0, slope) == pytest.approx(1.0 + 0.5 * slope)
    assert ss.feel_curve(0.3, 0.6, slope) == 0.6 and ss.feel_slope(0.9) is None and ss.feel_slope(None) is None
    # the motors' side: a calibration's curve is in mg at the seat, the threshold FEEL_MG
    curve = ss.clean_curve([[0.45, 10.0], [0.6, 20.0], [0.8, 40.0], [1.0, 60.0]])
    assert ss.curve_top(curve, 10.0) == 6.0 and ss.curve_top(curve) == 6.0
    for x in (0.0, 0.2, ss.KNEE_AT, 0.9, 1.0):
        assert ss.curve_response(curve, ss.curve_magnitude(curve, x, slope, 10.0)) == pytest.approx(10.0 * ss.feel_curve(x, 6.0, slope))
    hot = ss.clean_curve([[0.3, 25.0], [1.0, 60.0]])                  # over the threshold from its first turn: never under its start
    assert ss.curve_magnitude(hot, 0.0, slope, 10.0) == 0.3 and ss.curve_magnitude(hot, 1.0, slope, 10.0) == 1.0
    assert ss.curve_response(hot, ss.curve_magnitude(hot, 0.5, slope, 10.0)) == pytest.approx(10.0 * ss.feel_curve(0.5, 6.0, slope))


def test_one_line_for_the_whole_rig_from_its_strongest_motor():
    pads = [SimpleNamespace(top=3.0), SimpleNamespace(top=6.0), SimpleNamespace(top=0.0)]
    assert sp.rig_slope(pads) == ss.feel_slope(6.0) and sp.rig_slope(pads[::-1]) == ss.feel_slope(6.0)
    assert sp.rig_slope([]) is None and sp.rig_slope([SimpleNamespace(top=0.0), SimpleNamespace()]) is None
    # so the weaker pad and the stronger deliver the same for the same amplitude, up to the weaker one's knee
    slope = sp.rig_slope(pads)
    weak = ss.clean_curve([[0.3, 100.0], [1.0, 300.0]])
    strong = ss.clean_curve([[0.4, 100.0], [1.0, 600.0]])
    for x in (0.0, 0.1, 0.2):
        assert ss.curve_response(weak, ss.curve_magnitude(weak, x, slope, 100.0)) == pytest.approx(
            ss.curve_response(strong, ss.curve_magnitude(strong, x, slope, 100.0)))


# -- protection --

def test_duty_guard_leaves_events_alone_and_holds_only_a_sustained_high_level():
    guard = ss.DutyGuard()
    dt = 0.01
    # ten minutes of ordinary playing: the engine at 0.6 with a full clunk or lock-up of a second every ten
    for i in range(60000):
        level = 1.0 if i % 1000 < 100 else 0.6
        assert guard.feed(level, dt) == level
    assert guard.held == 0 and guard.heat < guard.limit * (1.0 - guard.BAND)
    # held at full (a jammed limiter, a wheel spinning on a jack): nothing for 18 s, then down slowly
    guard, out = ss.DutyGuard(), []
    for i in range(30000):
        out.append(guard.feed(1.0, dt))
    first = next(i for i, v in enumerate(out) if v < 1.0) * dt
    assert 17.0 < first < 19.0                                        # 0.6 TAU
    assert all(a >= b - 1e-12 for a, b in zip(out, out[1:]))          # no step, no chatter
    assert out[-1] == pytest.approx(math.sqrt(guard.limit), abs=0.03) and guard.heat <= guard.limit + 1e-9
    assert min(out) >= math.sqrt(guard.limit) - 1e-9                  # never under 0.71: a motor is never taken under its start
    assert guard.engaged and guard.held > 0
    # a quiet level passes while it is hot, and it lets go again
    assert guard.feed(0.7, dt) == 0.7 and not guard.engaged
    for _ in range(9000):
        guard.feed(0.3, dt)
    assert guard.ceiling() == 1.0 and guard.feed(1.0, dt) == 1.0


def test_guard_side_scales_both_bands_of_the_actuators():
    assert hd.DUTY_LIMIT is None and sp._hd_duty_limit() is None      # nothing sourced: the actuators have no duty guard
    limit = 0.75                                                      # (one that is set later works as the motors')
    guard = ss.DutyGuard(limit=limit)
    side = (160.0, 0.8, 320.0, 0.6)
    assert sp.guard_side(guard, side, 0.01) == side and sp.guard_side(guard, None, 0.01) is None
    for _ in range(20000):
        out = sp.guard_side(guard, side, 0.01)                        # both bands at a level of 1.0, held
    assert out[0] == 160.0 and out[2] == 320.0
    assert math.hypot(out[1], out[3]) == pytest.approx(math.sqrt(limit), abs=0.03)
    assert out[1] / out[3] == pytest.approx(0.8 / 0.6)
    assert sp.guard_side(guard, (160.0, 0.5, 320.0, 0.0), 0.01) == (160.0, 0.5, 320.0, 0.0)


def test_protection_engages_on_a_held_limiter_and_not_on_a_lap(monkeypatch):
    """The synth itself: three minutes with the throttle flat on the limiter and the wheels spinning hold the strong
    motor down; ordinary driving (part throttle, changing revs) never does."""
    def drive(frame_at, seconds):
        synth, mapper, guards = ss.Synth(), ss.ErmMapper(), (ss.DutyGuard(), ss.DutyGuard())
        for step in range(int(seconds * 50)):
            synth.update(ss.Frame(ss.frame_of(frame_at(step / 50.0))))
            m = mapper.magnitudes(*mapper.feed(synth.render(20)), (0.45, 0.20))
            for i in (0, 1):
                guards[i].feed(m[i], 0.02)
        return guards
    from tests.test_seat_shaker import frame
    monkeypatch.setattr(ss, 'felt_ratio', lambda *_: 20.0)      # (a pad driven as hard as a car at 10 x its power would: events are levelled in felt units, far under the guard's limit otherwise)
    abuse = drive(lambda t: frame(rpm=7000, max_rpm=7000, throttle=1.0, gear=1, speed=20.0, slip_ratio=(0, 0, 6.0, 6.0),
                                  slip_kind='normalised', drivetrain='rwd'), 180.0)
    assert max(g.held for g in abuse) > 0
    lap = drive(lambda t: frame(rpm=3000 + 2500 * math.sin(t / 3.0), max_rpm=7000, throttle=0.5 + 0.4 * math.sin(t / 2.0),
                                gear=3, speed=30.0), 180.0)
    assert all(g.held == 0 for g in lap)


# -- the app's side --

def test_the_app_sets_what_a_calibration_found_once_and_leaves_it_adjustable(monkeypatch):
    from types import SimpleNamespace
    from oversteer import gui
    pad_key, hd_key = cal.key_of(0x054c, 0x05c4, 'aa'), cal.key_of(0x057e, 0x2009, 'bb')
    state = {'outputs': ('pad:DS4', 'hd'), 'strengths': {}, 'crossover': None}
    model = SimpleNamespace(get_seat_shaker_outputs=lambda: state['outputs'],
                            set_seat_shaker_output_strengths=lambda new: state['strengths'].update(new),
                            set_seat_shaker_crossover=lambda hz: state.update(crossover=hz),
                            seat_shaker_crossover_source=lambda: ('calibration', 112))
    monkeypatch.setattr(sp, 'pad_ids', lambda *a, **kw: {'DS4': (0x054c, 0x05c4, 'aa'), 'Other': (0x045e, 0x028e, None)})
    monkeypatch.setattr(sp, 'node_ids', lambda path, *a: (0x057e, 0x2009, 'bb'))
    monkeypatch.setattr(hd, 'hd_candidates', lambda *a, **kw: [{'name': 'Pro', 'event': '/dev/input/event264', 'hidraw': '/dev/hidraw22', 'raw': True}])
    g = SimpleNamespace(model=model)
    gui.Gui.apply_shaker_calibration(g)
    assert state == {'outputs': ('pad:DS4', 'hd'), 'strengths': {}, 'crossover': None}       # nothing stored: nothing set
    cal.store({pad_key: _entry()}, ((pad_key, hd_key), {'crossover': 112, 'crossover_how': 'measured',
                                                         'strengths': {'erm': 60, 'hd': 100, 'ratio': 0.6}}))
    gui.Gui.apply_shaker_calibration(g)
    assert state['strengths'] == {'pad:DS4': 100} and state['crossover'] is None   # the curve levels the actuators: an older run's strength is taken back, once; the crossover is not written (the calibrated one is in effect while the user has none)
    state.update(crossover=90, strengths={'pad:DS4': 80})             # the user's own change afterwards
    cal.store({pad_key: _entry()}, ((pad_key, hd_key), {'crossover': 112, 'crossover_how': 'measured', 'strengths': {}}))
    assert 'reset' not in cal.load(fresh=True)['pending']             # a later calibration leaves the strengths alone
    cal.take_pending()
    gui.Gui.apply_shaker_calibration(g)
    assert state['crossover'] == 90 and state['strengths'] == {'pad:DS4': 80}                # not set again


def test_the_crossovers_default_is_the_measured_one_until_it_is_set():
    from oversteer.model import Model
    model = Model.__new__(Model)
    model.data = {}
    assert Model.get_seat_shaker_crossover(model) == 80
    cal.store({}, (('a', 'b'), {'crossover': 131, 'crossover_how': 'measured', 'strengths': {}}))
    assert Model.get_seat_shaker_crossover(model) == 131
    model.data.update(seat_shaker_crossover=95, seat_shaker_crossover_user=1)          # the user's setting comes first
    assert Model.get_seat_shaker_crossover(model) == 95
    assert Model.seat_shaker_crossover_source(model) == ('user', 95)
    del model.data['seat_shaker_crossover']
    assert Model.seat_shaker_crossover_source(model) == ('calibration', 131)


def test_the_window_stops_the_shaker_runs_the_calibration_and_starts_it_again(monkeypatch, tmp_path):
    from types import SimpleNamespace
    from oversteer import gui
    import subprocess
    calls, spawned = [], []

    class Proc:
        code = None

        def poll(self):
            return self.code
    proc = Proc()
    monkeypatch.setattr(subprocess, 'Popen', lambda argv, **kw: spawned.append(argv) or proc)
    monkeypatch.setattr(run, 'LOG', str(tmp_path / 'latest.log'))
    (tmp_path / 'latest.log').write_text("Rest: 3 s\nStrong motor: starts at 0.350\n  strong 0.1: ...\nCrossover: 112 Hz\n")
    model = SimpleNamespace(get_seat_shaker_outputs=lambda: ('pad:DS4',))
    g = SimpleNamespace(model=model, _shaker_cal=None, seat_shaker=SimpleNamespace(_proc=object()),
                        SHAKER_CAL_CODE=gui.Gui.SHAKER_CAL_CODE, SHAKER_CAL_LINES=gui.Gui.SHAKER_CAL_LINES)
    g.apply_seat_shaker = lambda: calls.append(g._shaker_cal is None)
    assert gui.Gui.calibrate_seat_shaker(g) is True and calls == [False]         # applied with the calibration pending: the shaker stops
    assert gui.Gui.calibrate_seat_shaker(g) is False                             # one at a time
    assert gui.Gui.seat_shaker_calibration_poll(g) is None and not spawned       # the shaker's process is still there
    g.seat_shaker._proc = None
    assert gui.Gui.seat_shaker_calibration_poll(g) is None
    assert spawned[0][-4:] == ['--pad', 'DS4', '--no-hd', '--check-first']                        # the ticked outputs, and only those
    assert gui.Gui.seat_shaker_calibration_poll(g) is None                       # running
    proc.code = 0
    assert gui.Gui.seat_shaker_calibration_poll(g) == (0, "Strong motor: starts at 0.350\nCrossover: 112 Hz")
    assert calls == [False, True] and g._shaker_cal is None                      # and the shaker is applied again, on


def test_protection_is_said_once_per_change(caplog):
    import logging
    logged = {}
    with caplog.at_level(logging.INFO):
        for short in (0.0, 0.01, 0.0, 0.2, 0.3, 0.0, None, None):
            logged = sp._share_log(logged, 'pad:DS4', short)
    assert [r.levelname for r in caplog.records] == ['INFO', 'WARNING', 'INFO']
    assert 'shares the load' in caplog.records[0].getMessage() and '20 % of its vibration is not delivered' in caplog.records[1].getMessage()
    assert 'released' in caplog.records[2].getMessage()


# -- sharing the load --

def _curve(start, full, points=9):
    return ss.clean_curve([[start + k * (1.0 - start) / (points - 1), full * ((k + 1.0) / points) ** 2] for k in range(points)])


def _delivered(curves, m):
    return math.hypot(*(ss.curve_response(c, v) for c, v in zip(curves, m)))


def test_a_curve_reads_both_ways():
    curve = _curve(0.4, 2.0)
    assert ss.curve_response(curve, 0.39) == 0.0 and ss.curve_response(curve, 1.0) == pytest.approx(2.0)
    assert ss.curve_response(curve, 2.0) == pytest.approx(2.0)
    for m in (0.4, 0.55, 0.9, 1.0):
        assert ss.response_magnitude(curve, ss.curve_response(curve, m)) == pytest.approx(m)
    assert ss.response_magnitude(curve, 0.5 * curve[0][1]) is None             # less than it delivers at its start
    assert ss.response_magnitude(curve, 9.0) == 1.0


def test_a_held_motors_load_goes_to_the_other_and_the_vibration_stays():
    curves = (_curve(0.45, 1.0), _curve(0.2, 1.0))
    guards = (ss.DutyGuard(), ss.DutyGuard())
    dt, asked = 0.01, (0.8, 0.3)
    whole = _delivered(curves, asked)
    out = []
    for _ in range(6000):                                             # a minute of the strong motor at 0.8 (a mean square of 0.64)
        m, info = ss.share_load(asked, guards, curves, dt)
        out.append((m, info))
        assert _delivered(curves, m) <= whole + 1e-9                  # never more than was asked for
        assert m[0] <= guards[0].ceiling() + 1 / 32 and m[1] <= 1.0
    cold, hot = out[0], out[-1]
    assert cold[0] == asked and not cold[1]['engaged'] and cold[1]['lost'] == 0.0
    assert hot[1]['engaged'] and hot[0][0] < 0.8 and hot[0][1] > 0.3              # the strong motor down, the weak one up
    assert guards[0].heat <= guards[0].limit + 1e-6 and guards[0].held > 0
    engaged = [_delivered(curves, m) for m, info in out if info['engaged']]
    assert engaged and all(d == pytest.approx(whole, rel=0.05) for d in engaged)          # the same vibration, within the motors' steps
    assert all(info['lost'] <= info['wanted'] for _m, info in out)


def test_sharing_adds_nothing_and_says_what_it_cannot_make_up():
    curves = (_curve(0.45, 1.0), _curve(0.2, 0.5))
    hot = ss.DutyGuard()
    hot.heat = hot.limit
    # the weak motor is off and what is missing is less than it delivers at its start: it is not started
    late = (curves[0], ss.clean_curve([[0.2, 0.4], [1.0, 0.5]]))
    m, info = ss.share_load((0.75, 0.0), (hot, ss.DutyGuard()), late, 0.01)
    assert m[0] < 0.75 and m[1] == 0.0 and info['engaged'] and 0.0 < info['lost'] < late[1][0][1] ** 2
    m, info = ss.share_load((1.0, 0.0), (hot, ss.DutyGuard()), late, 0.01)                 # enough missing: it starts, for no more than that
    assert m[1] >= 0.2 and _delivered(late, m) <= _delivered(late, (1.0, 0.0)) + 1e-9
    # both motors hot: nothing to give it to
    both = (ss.DutyGuard(), ss.DutyGuard())
    both[0].heat = both[1].heat = 0.5
    m, info = ss.share_load((1.0, 1.0), both, curves, 0.01)
    assert m == (0.6875, 0.6875) and info['lost'] > 0.0               # each at its own ceiling (0.707, on the motors' steps)
    # no measured response: the guard alone, and the loss is not known
    blind = ss.DutyGuard()
    blind.heat = 0.5
    m, info = ss.share_load((1.0, 0.3), (blind, ss.DutyGuard()), (None, None), 0.01)
    assert m == (0.6875, 0.3) and info['blind'] and info['lost'] == 0.0
    # a level under the ceiling is never touched, hot or not
    assert ss.share_load((0.6, 0.6), both, curves, 0.01)[0] == (0.6, 0.6)


def test_the_switch_takes_what_the_motors_cannot_make_up():
    ratios = ((41.0, 0.25), (80.0, 1.0), (160.0, 4.0))
    assert hd.transfer(ratios, 20.0) == 0.25 and hd.transfer(ratios, 80.0) == 1.0 and hd.transfer(ratios, 400.0) == 4.0
    assert hd.transfer(ratios, 113.137) == pytest.approx(2.0, rel=0.01)           # straight in log-log
    # the low band silent: the content at its own frequency, at the amplitude that delivers the share there
    side, left = hd.take_load(None, 0.3, ratios, 80.0)
    assert side[0] == 80.0 and side[1] == pytest.approx(0.3) and side[3] == 0.0 and left == pytest.approx(0.0)
    side, left = hd.take_load((160.0, 0.0, 320.0, 0.4), 0.1, ratios, 52.0)
    assert side[0] == 52.0 and side[1] == pytest.approx(0.1 / hd.transfer(ratios, 52.0)) and side[2:] == (320.0, 0.4)
    assert hd.take_load(None, 0.05, ratios, 32.0)[0][0] == hd.LOW_HZ[0]        # a clunk: at the band's lowest frequency
    # the low band playing a tone near it: added to that tone as power
    side, left = hd.take_load((90.0, 0.3, 320.0, 0.2), 0.4 * hd.transfer(ratios, 90.0), ratios, 70.0)
    assert side[0] == 90.0 and side[1] == pytest.approx(math.hypot(0.3, 0.4)) and side[2:] == (320.0, 0.2) and left == pytest.approx(0.0)
    # the low band playing another tone (the engine an octave up): nothing is merged into it, the share stays missing
    busy = (160.0, 0.3, 320.0, 0.2)
    assert hd.take_load(busy, 1.6, ratios, 52.0) == (busy, 1.6) and hd.take_load(busy, 1.6, ratios, 110.0) == (busy, 1.6)
    assert hd.take_load(busy, 1.6, ratios, 115.0)[0][1] > 0.3                  # within half an octave: its own tone
    # more than the band has: up to the top step, the rest stays missing
    side, left = hd.take_load(None, 2.0, ratios, 80.0)
    assert side[1] == pytest.approx(0.981) and left == pytest.approx(2.0 - 0.981)
    # a measured amplitude limit holds here too
    side, left = hd.take_load(None, 0.9, ratios, 80.0, limits=((41.0, 0.5), (160.0, 0.5)))
    assert side[1] == pytest.approx(0.5) and left == pytest.approx(0.4)
    # no transfer measured, nothing missing, nothing playing on the pad, or too little for a step: untouched
    assert hd.take_load(None, 0.3, None, 80.0) == (None, 0.3) and hd.take_load(None, 0.0, ratios, 80.0) == (None, 0.0)
    assert hd.take_load(None, 0.001, ratios, 80.0) == (None, 0.001) and hd.take_load(None, 0.3, ratios, None) == (None, 0.3)


def test_the_moved_content_keeps_the_frequency_the_telemetry_gives_it():
    quiet = {'hz': 0.0, 'engine': 0.0, 'thump': 0.0, 'surge': 0.0}
    assert ss.content_hz(quiet) is None
    assert ss.content_hz(dict(quiet, hz=52.0, engine=0.4)) == 52.0
    assert ss.content_hz(dict(quiet, hz=52.0, engine=0.4, thump=0.6)) == ss.CLUNK_HZ
    assert ss.content_hz(dict(quiet, hz=52.0, engine=0.2, spin=0.8)) == ss.TRACTION_HZ['spin']
    assert ss.content_hz(dict(quiet, hz=300.0, engine=0.9, lock=0.2)) == ss.TRACTION_HZ['lock']     # the engine is the Switch's


def test_pair_ratios_are_the_newest_pair_of_the_pad():
    data = {'pairs': {'a|x': {'date': '2026-01-01', 'ratios': [[80.0, 0.5, False], [41.0, 0.1, True]]},
                      'a|y': {'date': '2026-02-01', 'ratios': [[80.0, 0.7, False], [160.0, 2.0, False], [100.0, None, False]]},
                      'b|x': {'date': '2026-03-01', 'ratios': [[80.0, 9.0, False]]}}}
    assert cal.pair_ratios(data, 'a') == ((80.0, 0.7), (160.0, 2.0))          # the newest pair, a row without a figure left out
    assert cal.pair_ratios({'pairs': {'a|x': {'ratios': 'x'}}}, 'a') is None
    assert cal.pair_ratios(data, 'c') is None and cal.pair_ratios({}, 'a') is None


def test_the_live_lookup_and_the_calibration_name_a_unit_the_same_way():
    """The run keys a unit by node_ids (a filler serial is no address); the shaker must find it with its evdev uniq."""
    assert sp._unit_uniq('000000000001') is None and sp._unit_uniq('') is None and sp._unit_uniq(None) is None
    assert sp._unit_uniq('98:b6:e9:3f:df:c8') == '98:b6:e9:3f:df:c8'
    cal.store({cal.key_of(0x057e, 0x2009, None): {'kind': 'hd', 'floors': {}}, cal.key_of(0x054c, 0x05c4, 'ac:fd:93:e8:4a:5f'): _entry()})
    assert sp._calibration((0x057e, 0x2009), '000000000001')['kind'] == 'hd'
    assert sp._calibration((0x054c, 0x05c4), 'ac:fd:93:e8:4a:5f')['kind'] == 'erm'


# -- the Switch's protection --

def test_no_amplitude_over_the_ceiling_is_ever_encoded():
    assert hd.AMP_CEILING == 1.0 and hd.AMPLITUDES[hd.MAX_STEP] == 981
    for amp in (0.99, 1.0, 1.003, 1.5, 50.0):
        assert hd.amp_step(amp) == hd.MAX_STEP
        assert hd.encode_side(160.0, amp, 320.0, amp) == hd.encode_side(160.0, 0.981, 320.0, 0.981)


def test_measured_amplitude_limits_hold_in_the_mapper():
    limits = hd.clean_limits([[320.0, None], [80.0, None], [160.0, 0.56]])
    assert limits == ((80.0, 1.0), (160.0, 0.56), (320.0, 1.0))
    assert hd.amp_limit(limits, 40.0) == 1.0 and hd.amp_limit(limits, 160.0) == 0.56 and hd.amp_limit(limits, 900.0) == 1.0
    assert hd.amp_limit(limits, 113.137) == pytest.approx(0.78, abs=0.01) and hd.amp_limit((), 160.0) == 1.0
    assert hd.clean_limits([[80.0, None], [160.0, None]]) == () and hd.clean_limits('x') == () and hd.clean_limits([[80.0, 0.01]]) == ()
    parts = {'hz': 160.0, 'engine': 1.0, 'thump': 0.0}
    free = hd.HdMapper(compensate=True).bands(parts)[0]
    mapper = hd.HdMapper(compensate=True, limits=[[80.0, None], [160.0, 0.56], [320.0, None]])
    held = mapper.bands(parts)[0]
    assert free[1] > 0.56 and held[1] == pytest.approx(hd.amp_limit(limits, held[0])) and held[0] == free[0]
    assert mapper.held == 1 and mapper.passes == 1
    quiet = {'hz': 160.0, 'engine': 0.1, 'thump': 0.0}
    assert mapper.bands(quiet)[0] == hd.HdMapper(compensate=True).bands(quiet)[0] and mapper.held == 1     # under it: untouched


def test_onset_is_found_where_the_response_leaves_the_line_and_not_in_the_noise():
    line = [(a, 2.0 * a, 2.0 * a * 1.02) for a in run.HD_AMPS]
    assert cal.hd_onset(line, 0.01, 0.02) is None
    squashed = [(a, 2.0 * min(a, 0.6) + 0.2 * max(a - 0.6, 0.0)) for a in run.HD_AMPS]
    squashed = [(a, sine, 1.02 * sine) for a, sine in squashed]
    assert cal.hd_onset(squashed, 0.01, 0.02) == 0.7                  # the sine 13 % under the line
    knocking = [(a, 2.0 * a, math.hypot(2.0 * a, 0.0 if a < 0.7 else a)) for a in run.HD_AMPS]
    assert cal.hd_onset(knocking, 0.01, 0.02) == 0.7                  # the sine on the line, half of it beside it
    # a response that barely clears the noise is not judged by the noise on it
    rng = np.random.RandomState(1)
    for _ in range(200):
        faint = [(a, max(0.05 * a + rng.normal(0.0, 0.004), 0.0), 0.02 + abs(rng.normal(0.0, 0.004))) for a in run.HD_AMPS]
        assert cal.hd_onset(faint, 0.01, 0.02) is None
    assert cal.hd_onset(line[:2], 0.01, 0.02) is None and cal.hd_onset([], 0.01, 0.02) is None


def test_the_sweep_stops_at_the_first_step_that_is_not_linear_and_stores_the_limit():
    rig = FakeRig(clip=1.0)                                            # the moving mass reaches its travel near the resonance
    results, _pair, _notes = run.run(rig, out=lambda line: None)
    limits = {round(hz): (limit, onset) for hz, limit, onset in results['hd']['limits']}
    limit, onset = limits[160]
    assert 0.5 <= onset <= 0.8 and limit == pytest.approx(hd.LIMIT_MARGIN * onset, abs=0.001)     # (2.0 per unit: the travel is reached at 0.5)
    assert all(v == (None, None) for hz, v in limits.items() if hz < 130 or hz > 200)
    played = [side[1] for _s, _a, _b, side in rig.holds if side and side[0] == 160.0 and side[1] > 0.0 and side[3] == 0.0]
    assert played[:run.HD_REPEATS] == [run.HD_REPEAT_AMP] * run.HD_REPEATS                         # the repeat bursts come first
    ladder = played[run.HD_REPEATS:]
    assert max(played) <= onset + 1e-9 and ladder == sorted(ladder)                                # rising, and nothing over it
    assert ladder[-2:] == [onset, onset] and ladder.count(0.6) == 1                                # the step that failed, once more
    gain = dict(map(tuple, results['hd']['response']))[160.0]
    assert gain == pytest.approx(rig.lra(160.0) / math.sqrt(2.0), rel=0.12)                        # the line is from the linear steps
    assert hd.amp_limit(cal.hd_limits(results['hd']), 160.0) == limit
    assert cal.hd_own(results['hd']) is not None and cal.hd_spread(results['hd']) < 0.05
    # and the wear watch says when a limit comes down
    before = cal.summary(dict(results['hd'], date='2026-01-01', limits=[[160.0, None, None]]))
    assert any('160 Hz now stops being linear' in line for line in cal.drift(before, cal.summary(results['hd'])))
    assert cal.drift(cal.summary(results['hd']), cal.summary(results['hd'])) == []
    # one step of the ladder lower is the sweep's own grain, and so is a first limit at the top step
    at = lambda limit: {'date': 'x', 'limits': [[160.0, limit]]}     # noqa: E731
    assert cal.drift(at(0.49), at(0.42)) == [] and cal.drift(at(None), at(0.7)) == []
    assert len(cal.drift(at(0.49), at(0.35))) == 1 and len(cal.drift(at(None), at(0.63))) == 1


def test_one_noisy_step_does_not_cap_the_switch_and_a_poor_repeat_widens_the_line():
    """A burst that reads low once (a knock on the chair, a dropped report) is played again before it counts."""
    rig = FakeRig()
    hold, state = rig.hold, {'n': 0}

    def flaky(seconds, strong=0.0, weak=0.0, side=None):
        if side and side[0] == 160.0 and side[1] == 0.5 and side[3] == 0.0:
            state['n'] += 1
            if state['n'] == 1:                                       # the first 0.5 at 160 Hz comes out a third low
                side = (side[0], side[1] * 0.67, side[2], side[3])
        return hold(seconds, strong, weak, side)
    rig.hold = flaky
    results, _pair, _notes = run.run(rig, out=lambda line: None)
    assert state['n'] == 2 and all(onset is None for _hz, _limit, onset in results['hd']['limits'])
    rows = [(a, 2.0 * a * (0.8 if a >= 0.6 else 1.0), 2.04 * a * (0.8 if a >= 0.6 else 1.0)) for a in run.HD_AMPS]
    assert cal.hd_onset(rows, 0.01, 0.02) == 0.6 and cal.hd_onset(rows, 0.01, 0.02, spread=0.02) == 0.6
    assert cal.hd_onset(rows, 0.01, 0.02, spread=0.1) is None         # 20 % under, but the unit repeats within 10 %: 3 x that


def test_the_switch_noise_floor_is_that_of_a_steps_window():
    """Fitted over the whole rest the floor is several times too low for a 0.3 s window: noise would count as seen."""
    rng = np.random.RandomState(5)
    seen_whole = seen_pieces = total = 0
    for _ in range(12):
        t = np.arange(0.0, 6.0, 1.0 / 200.0)
        stream = cal.Stream(t, rng.normal(0.0, 0.02, (len(t), 3)), np.zeros((len(t), 3)))
        rest, later = stream.cut(0.0, 3.0), stream.cut(3.0, 6.0)
        whole, pieces = cal.tone(rest, 63.0), cal.tone_noise(rest, 63.0, run.HD_MEASURE_S)
        assert pieces > 1.5 * whole
        for i in range(10):
            fit = cal.tone(later.cut(3.0 + 0.3 * i, 3.3 + 0.3 * i), 63.0)
            total += 1
            seen_whole += fit > cal.TONE_DETECT * whole
            seen_pieces += fit > cal.TONE_DETECT * pieces
    assert seen_pieces == 0 and seen_whole > 0.02 * total
    assert cal.tone_noise(None, 63.0, 0.3) is None


def _sag_drive(watch, seconds, gain, t0=0.0, amp=0.5, hz=160.0, far=0.0, rate=200.0, noise=0.01, seed=0, wobble=0.0):
    """`seconds` of the actuators at (hz, amp) with the sensor seeing `gain` per unit (sampled under the frequency)."""
    rng = np.random.RandomState(seed)
    n = int(seconds * rate)
    t = t0 + np.arange(n) / rate
    size = amp * gain * math.sqrt(2.0) * (1.0 + wobble * np.sin(2.0 * math.pi * t / 7.0))
    z = 9.81 + 0.3 * np.sin(2.0 * math.pi * 0.5 * t) + size * np.sin(2.0 * math.pi * hz * t) + rng.normal(0.0, noise, n)
    scales = []
    for i in range(n):
        watch.sample(float(t[i]), (0.0, 0.0, float(z[i])))
        if i % 2 == 0:
            scales.append(watch.drive((hz, amp, 320.0, 0.0), 2.0 / rate, far))
    return scales, t0 + seconds


def test_the_watch_takes_a_lasting_sag_as_heating_and_lets_go_when_it_is_back():
    own = ((80.0, 0.1), (160.0, 1.4), (320.0, 0.4))
    watch = hd.SagWatch(own, spread=0.01, noise=0.01)
    assert watch.threshold == hd.SagWatch.SAG
    scales, t = _sag_drive(watch, 120.0, 0.9)                         # someone in the seat: not the empty chair's 1.4, but steady
    assert set(scales) == {1.0} and watch.counted > 50 and abs(watch.sag) < 0.03
    scales, t = _sag_drive(watch, 30.0, 0.9 * 0.95, t, seed=1)        # 5 % down: within what is let pass
    assert set(scales) == {1.0}
    scales, t = _sag_drive(watch, 90.0, 0.9 * 0.7, t, seed=2)         # 30 % down and staying there
    first = next(i for i, v in enumerate(scales) if v < 1.0) * 0.01
    assert 20.0 < first < 60.0 and scales[-1] <= hd.SagWatch.STEP and min(scales) >= hd.SagWatch.MIN_SCALE
    assert watch.steps >= 1 and watch.sag == pytest.approx(0.3, abs=0.04)
    scales, t = _sag_drive(watch, 120.0, 0.9, t, seed=3)              # cooled: step by step back to the whole
    assert scales[-1] == 1.0 and all(b >= a for a, b in zip(scales, scales[1:]))
    quiet = hd.SagWatch(own, spread=0.2)
    assert quiet.threshold == pytest.approx(0.6)                      # a controller that repeats badly is given more room
    assert hd.SagWatch(own, acts=False).drive(None, 2.0) == 1.0


def test_the_watch_is_not_moved_by_a_wobble_the_pads_motors_or_silence():
    own = ((80.0, 0.1), (160.0, 1.4), (320.0, 0.4))
    watch = hd.SagWatch(own, noise=0.01)
    scales, t = _sag_drive(watch, 200.0, 0.9, wobble=0.1)             # the driver shifting: 10 % either way, every 7 s
    assert set(scales) == {1.0} and watch.steps == 0
    counted = watch.counted
    scales, t = _sag_drive(watch, 60.0, 0.3, t, far=2.0)              # the pad's motors are most of what the sensor sees: not judged
    assert watch.counted == counted and set(scales) == {1.0}
    scales, t = _sag_drive(watch, 60.0, 0.0, t, amp=0.0)              # silence
    assert watch.counted == counted and set(scales) == {1.0}
    faint = hd.SagWatch(own, noise=0.5)
    _sag_drive(faint, 60.0, 0.9)                                      # a response that does not clear the sensor's noise
    assert faint.counted == 0 and faint.windows > 50


def test_the_live_watch_reads_the_sensor_without_waiting_and_costs_little(monkeypatch):
    import time as _time
    read_end, write_end = os.pipe()                                   # (blocking as made: the tap must not wait on it)
    item = {'kind': 'hd', 'own': [[80.0, 0.1], [160.0, 1.4], [320.0, 0.4]], 'repeat': [1.0, 1.01], 'imu': {'a': 0.01}}
    watch = sp.HdWatch(item, read_end)
    assert sp.HdWatch({'kind': 'hd'}, read_end).watch is None         # not calibrated: none
    assert sp.HdWatch(item).watch is None and sp.HdWatch(item, 987654).watch is None     # no sensor descriptor, or a dead one
    side = (160.0, 0.5, 320.0, 0.0)
    assert watch.feed(side, 0.005) == 1.0 and watch.tap is not None   # (nothing to read yet: no wait)
    # one second of a 200 Hz sensor as the kernel sends it: three axes, three gyro axes, a stamp and a report per sample
    packet = b''
    for i in range(200):
        z = int(4096 * (1.0 + 0.1 * math.sin(2.0 * math.pi * 160.0 * i / 200.0)))
        for kind, code, value in ((3, 0, 0), (3, 1, 0), (3, 2, z), (3, 3, i), (3, 4, i), (3, 5, i), (4, 5, 5000 * i), (0, 0, 0)):
            packet += run.EVENT.pack(0, 0, kind, code, value)
    spent = 0.0
    for chunk in range(200):                                          # a pass per sample
        os.write(write_end, packet[chunk * 8 * run.EVENT.size:(chunk + 1) * 8 * run.EVENT.size])
        start = _time.perf_counter()
        watch.feed(side, 0.005)
        spent += _time.perf_counter() - start
    assert watch.watch.windows == 1 or watch.watch._n >= 199          # every sample reached the watch
    assert spent < 0.05                                               # a second of sensor data: under 5 % of a core, far under in practice
    os.close(write_end)
    watch.close()
    assert not _closed(read_end)                                      # the output's descriptor: not the watch's to close
    os.close(read_end)


def test_the_watch_reads_the_descriptor_that_holds_the_sensors_grab():
    """The Switch output grabs the controller's motion-sensor node (silent to other programs), so a second descriptor
    to it gets no samples at all (seen on the hardware: a plain reader got 0 events in 13 s while the shaker held
    the controller). The watch therefore reads the output's own descriptor."""
    from types import SimpleNamespace
    out = hd.HdOutput.__new__(hd.HdOutput)
    out._others = [SimpleNamespace(fd=41), SimpleNamespace(fd=42)]
    assert out.motion_fd() == 41
    out._others = [SimpleNamespace()]
    assert out.motion_fd() is None
    out._others = []
    assert out.motion_fd() is None


def test_what_the_watch_takes_off_goes_back_to_the_pad_only_at_its_own_pitch():
    from types import SimpleNamespace
    speeds = ((0.45, 20.0), (1.0, 60.0))                              # the strong motor's measured speed per magnitude
    pad = SimpleNamespace(curves=(_curve(0.45, 1.0), None), speeds=speeds)
    m = sp.hand_back([0.6, 0.3], pad, 0.4, 41.0)                      # the Switch's 41 Hz: where the motor then turns
    have = ss.curve_response(pad.curves[0], 0.6)
    assert m[1] == 0.3 and m[0] > 0.6
    assert ss.curve_response(pad.curves[0], m[0]) <= math.hypot(have, 0.4) + 1e-9          # never more than was taken off
    assert ss.curve_response(pad.curves[0], m[0] + 1 / 32) > math.hypot(have, 0.4)         # and within a step of it
    assert abs(math.log2(ss.curve_response(speeds, m[0]) / 41.0)) <= hd.NEAR_OCTAVES
    assert sp.hand_back([0.6, 0.3], pad, 0.4, 120.0) == [0.6, 0.3]    # a 120 Hz tone is not the motor's to play: left missing
    assert sp.hand_back([0.0, 0.0], pad, 0.001, 41.0) == [0.0, 0.0]   # less than the motor delivers at its start: not started
    assert sp.hand_back([0.6, 0.3], pad, 0.0, 41.0) == [0.6, 0.3]
    assert sp.hand_back([0.6, 0.3], SimpleNamespace(curves=(None, None), speeds=speeds), 0.4, 41.0) == [0.6, 0.3]
    assert sp.hand_back([0.6, 0.3], SimpleNamespace(curves=pad.curves, speeds=None), 0.4, 41.0) == [0.6, 0.3]
    item = {'motors': {'strong': {'steps': [{'m': 0.4, 'hz': 11.5}, {'m': 1.0, 'hz': 40.0}, {'m': 0.3, 'hz': None}]}}}
    assert cal.erm_speeds(item) == ((0.4, 11.5), (1.0, 40.0)) and cal.erm_speeds({}) is None


def test_the_watch_is_not_fooled_by_a_tone_that_folds_under_its_high_pass():
    """At 200 samples a second a tone from 180 to 228 Hz folds to under 28 Hz, where the watch's own high-pass takes
    it off: an engine climbing through 200 Hz must not read as a sag."""
    own = ((80.0, 0.9), (160.0, 0.9), (320.0, 0.9))                   # (a flat response: only the fold changes)
    watch = hd.SagWatch(own, noise=0.01)
    scales, t = _sag_drive(watch, 60.0, 0.9, hz=170.0)
    assert watch.rate == pytest.approx(200.0, rel=0.01)
    assert watch.seen_gain(160.0) > 0.5 and watch.seen_gain(200.0) < 0.01 and watch.seen_gain(206.0) < hd.SagWatch.SEEN
    counted = watch.counted
    for i, hz in enumerate((185.0, 195.0, 200.0, 205.0, 212.0, 218.0, 224.0, 230.0, 240.0, 222.0, 216.0)):
        more, t = _sag_drive(watch, 40.0, 0.9, t, hz=hz, seed=10 + i)
        scales += more
        assert abs(watch.sag) < 0.08, hz
    assert set(scales) == {1.0} and watch.steps == 0 and watch.counted > counted
    hidden = hd.SagWatch(own, noise=0.01)
    _sag_drive(hidden, 60.0, 0.9, hz=170.0)
    counted = hidden.counted
    _sag_drive(hidden, 60.0, 0.9, 60.0, hz=202.0)                     # nearly all of it under the filter: not judged
    assert hidden.counted == counted


def _session(seconds, heats=0.0, tau=60.0, shift_at=None, shift=1.0, amp=0.9, rate=200.0, hz=160.0):
    """A drive with a real coil: its temperature follows the power in (first order, `tau` s), and the response falls
    with it, by `heats` at full amplitude held for ever; from `shift_at` s the seat passes `shift` of what it did.
    The watch's scale is applied to what is played. Returns (watch, [(scale, the coil's true sag)] per second)."""
    own = ((80.0, 0.1), (160.0, 1.4), (320.0, 0.4))
    watch, rng = hd.SagWatch(own, noise=0.01), np.random.RandomState(0)
    warm, scale, log = 0.0, 1.0, []
    for second in range(int(seconds)):
        a = amp * scale
        warm += (a * a - warm) * (1.0 - math.exp(-1.0 / tau))
        gain = 0.9 * (1.0 - heats * warm) * (shift if shift_at is not None and second >= shift_at else 1.0)
        t = second + np.arange(int(rate)) / rate
        z = 9.81 + 0.3 * np.sin(math.pi * t) + a * gain * math.sqrt(2.0) * np.sin(2.0 * math.pi * hz * t) + rng.normal(0.0, 0.01, len(t))
        for i in range(len(t)):
            watch.sample(float(t[i]), (0.0, 0.0, float(z[i])))
            if i % 2 == 0:
                scale = watch.drive((hz, a, 320.0, 0.0), 2.0 / rate)
        log.append((scale, heats * warm))
    return watch, log


def test_a_driver_who_shifts_for_good_is_not_taken_for_heat_twice():
    watch, log = _session(900, shift_at=150, shift=0.75)              # a quarter less coupling from here on
    scales = [v for v, _sag in log]
    assert watch.steps == 1 and watch.relearnt == 1 and min(scales) == hd.SagWatch.STEP         # one step, never further
    down = [i for i, v in enumerate(scales) if v < 1.0]
    assert down[-1] - down[0] == pytest.approx(hd.SagWatch.RELEARN_S, abs=3.0)                  # the step did not help: the seat
    assert scales[-1] == 1.0 and abs(watch.sag) < 0.03 and watch.total == pytest.approx(0.25, abs=0.03)
    # more than twice the threshold cannot be told from a coil in trouble: held at the step, said in the docs
    watch, log = _session(900, shift_at=150, shift=0.6)
    assert watch.relearnt == 0 and log[-1][0] == hd.SagWatch.STEP and watch.steps == 1


@pytest.mark.parametrize('heats', [0.27, 0.43, 0.74])
def test_a_coil_that_really_heats_is_held_and_never_learnt_away(heats):
    """Full amplitude 0.9 for 25 minutes on a coil whose response would settle 22, 35 or 60 % down: the step halves
    the heating; the hot coil is not taken for a new seat and let go to heat on."""
    watch, log = _session(1500, heats=heats)
    scales = [v for v, _sag in log]
    assert watch.steps >= 1 and min(scales) == hd.SagWatch.STEP                                 # no ratchet under the one step
    assert sum(1 for v, sag in log if v == 1.0 and sag > watch.cap + 0.05) < 90                 # never long at full past the bound
    assert max(sag for v, sag in log[600:] if v == 1.0) < watch.cap if 1.0 in scales[600:] else True
    if heats < 0.3:
        # a mild heater cools to half the threshold at the step and is let go again: a thermostat, well inside the bound
        assert watch.relearnt == 0 and max(sag for _v, sag in log) < watch.cap
    elif heats < 0.5:
        assert watch.relearnt == 0 and watch.steps == 1 and set(scales[600:]) == {hd.SagWatch.STEP}       # held while played hard
    else:
        # a severe one settles at the step where it was when stepped, and is taken for the seat once; then the
        # session's first figures hold it for good
        assert watch.relearnt <= 1 and set(scales[600:]) == {hd.SagWatch.STEP} and watch.total > watch.threshold


def test_a_sag_counts_only_after_energy_went_in():
    own = ((80.0, 0.1), (160.0, 1.4), (320.0, 0.4))
    watch = hd.SagWatch(own, noise=0.001)
    scales, t = _sag_drive(watch, 100.0, 0.9, amp=0.2)                # a mean square amplitude of 0.04: under the dose
    scales, t = _sag_drive(watch, 200.0, 0.9 * 0.7, t, amp=0.2, seed=6)
    assert watch.dose < hd.SagWatch.DOSE and watch.sag > 0.2 and set(scales) == {1.0} and watch.steps == 0
    scales, t = _sag_drive(watch, 120.0, 0.9 * 0.7, t, amp=0.6, seed=7)       # played hard, and still down
    assert watch.dose > hd.SagWatch.DOSE and watch.steps == 1


# -- the ways out --

class _Fuzz:
    """fcntl.ioctl for a sensor node: every axis has a fuzz of 16; what is set is kept."""

    def __init__(self):
        self.fuzz, self.sets = {}, []

    def __call__(self, fd, request, arg=0):
        axis = request & 0x3F
        if request == run._eviocgabs(axis):
            return run.ABSINFO.pack(0, -32768, 32767, self.fuzz.get(axis, 16), 0, 4096)
        if request == run._eviocsabs(axis):
            self.fuzz[axis] = run.ABSINFO.unpack(arg)[3]
            self.sets.append((axis, self.fuzz[axis]))
        return 0


def _closed(fd):
    try:
        os.fstat(fd)
    except OSError:
        return True
    return False


def test_a_sensors_fuzz_is_put_back_on_close_and_when_opening_fails(monkeypatch):
    ioctl = _Fuzz()
    monkeypatch.setattr(run.fcntl, 'ioctl', ioctl)
    fd, other = os.pipe()
    reader = run.ImuReader(fd, 0x054c)
    assert reader.fuzz == {a: 16 for a in range(6)} and ioctl.fuzz == {a: 0 for a in range(6)}
    reader.close()
    assert ioctl.fuzz == {a: 16 for a in range(6)} and _closed(fd)
    # the thread cannot be started after the fuzz was set: put back, the node let go
    fd, other2 = os.pipe()
    monkeypatch.setattr(run.threading.Thread, 'start', lambda self: (_ for _ in ()).throw(RuntimeError("can't start new thread")))
    ioctl.fuzz.clear()
    with pytest.raises(RuntimeError):
        run.ImuReader(fd, 0x054c)
    assert ioctl.fuzz == {a: 16 for a in range(6)} and _closed(fd)
    monkeypatch.undo()
    monkeypatch.setattr(run.fcntl, 'ioctl', ioctl)
    fd, other3 = os.pipe()
    os.set_blocking(fd, False)
    tap = run.ImuTap(fd, 0x057e)
    assert ioctl.fuzz[0] == 0 and tap.read() == []
    tap.close()
    assert ioctl.fuzz == {a: 16 for a in range(6)} and _closed(fd)
    fd, other4 = os.pipe()
    tap = run.ImuTap(fd, 0x057e, keep=True)                           # the shaker output's own descriptor
    assert ioctl.fuzz[0] == 0 and tap.read() == [] and not os.get_blocking(fd)
    tap.close()
    assert ioctl.fuzz == {a: 16 for a in range(6)} and not _closed(fd)
    os.close(fd)
    os.close(other4)
    for end in (other, other2, other3):
        os.close(end)


class _ExitRig:
    """A rig for main(): its hold does `then` on the first driven step; it keeps what it was told on the way out."""

    def __init__(self, then):
        self.then, self.calls, self.driven = then, [], 0
        self.imus = {'erm': None, 'hd': type('R', (), {'fuzz': {0: 16}, 'close': lambda r: self.calls.append('sensor closed')})()}
        self.gate = type('G', (), {'close': lambda g: self.calls.append('gate closed')})()

    def has(self, which):
        return True

    def stream(self, which):
        return None

    def hold(self, seconds, strong=0.0, weak=0.0, side=None):
        self.then()
        return 0.0

    def close(self):
        self.calls.append('silent')
        self.imus['hd'].close()


def _stored_phone(monkeypatch):
    """The app's stored phone address, and a phone that never answers (no network in a test): a calibration needs one."""
    monkeypatch.setattr(run, 'shaker_settings', lambda _dir: {'phone': 'http://192.168.1.20:8080'})
    monkeypatch.setattr(run.phone_module, 'Phone', lambda url, out=print: SimpleNamespace(
        start=lambda: False, ping=lambda: False, finish=lambda: None, base=url))


@pytest.mark.parametrize('how, code', [('ctrl-c', 130), ('sigterm', 130), ('lost', 1), ('busy', 2)])
def test_every_way_out_of_the_run_silences_the_motors_and_stores_nothing(monkeypatch, tmp_path, how, code):
    import signal

    def then():
        if how == 'ctrl-c':
            raise KeyboardInterrupt
        if how == 'sigterm':
            os.kill(os.getpid(), signal.SIGTERM)
            for _ in range(100):                                      # (the handler runs between two lines of this)
                pass
        if how == 'lost':
            raise OSError(19, 'No such device')
        raise run.Busy("the motion sensor is held by another program")
    rig = _ExitRig(then)
    target = {'name': 'Pad', 'event': '/dev/input/event17', 'imu': '/dev/input/event24', 'ids': (0x054c, 0x05c4, 'aa'), 'key': 'k'}
    monkeypatch.setattr(run, 'LOG', str(tmp_path / 'latest.log'))
    monkeypatch.setattr(run, 'find', lambda *a: {'erm': target, 'hd': None})
    monkeypatch.setattr(run, 'shaker_running', lambda: False)
    _stored_phone(monkeypatch)
    monkeypatch.setattr(run, 'open_rig', lambda found, **_kw: rig)
    monkeypatch.setattr(run, 'REBIND_SETTLE', 0.0)
    monkeypatch.setattr(run, 'CHECK_STAMP', str(tmp_path / 'check-passed'))
    before = signal.getsignal(signal.SIGTERM)
    assert run.main(['--empty']) == 3 and rig.calls == []                      # no check passed: not even opened
    assert 'no check passed' in (tmp_path / 'latest.log').read_text()
    (tmp_path / 'check-passed').write_text('x')
    assert run.check_passed() and not run.check_passed(now=os.stat(run.CHECK_STAMP).st_mtime + run.CHECK_VALID + 1.0)
    assert run.main(['--empty']) == code
    assert rig.calls == ['silent', 'sensor closed', 'gate closed'] * (2 if how == 'lost' else 1)       # (a lost node: once more, then given up)
    assert signal.getsignal(signal.SIGTERM) is before                 # the handler is ours only while it runs
    assert cal.load(fresh=True).get('devices') in (None, {})
    assert 'Stopped' in (tmp_path / 'latest.log').read_text()


def test_the_real_rig_goes_silent_and_closes_everything_even_when_a_device_is_gone():
    calls = []

    class Pad:
        def set(self, strong, weak, now):
            calls.append(('pad', strong, weak))
            raise OSError(19, 'No such device')

        def close(self):
            calls.append('pad closed')

    class Hd:
        def set(self, left, right, now):
            calls.append(('hd', left))

        def close(self, wait=False):
            calls.append('hd closed')
    reader = type('R', (), {'close': lambda r: calls.append('sensor closed')})()
    run.Rig(Pad(), Hd(), {'erm': reader, 'hd': None}).close()
    assert calls == [('pad', 0.0, 0.0), ('hd', None), 'pad closed', 'hd closed', 'sensor closed']


def test_the_shaker_shares_a_hot_motors_load_and_watches_the_switch(monkeypatch, capfd):
    """The whole loop with both controllers calibrated and the pad's motors at their duty limit: the strong motor is
    held, the Switch's sensor is read, everything is closed at the end."""
    from tests.test_seat_shaker_hd import FakeHd, FakePad, RAW, _run_child, sample
    low = ('s', ss.frame_of(sample(rpm=1550.0, throttle=1.0, max_rpm=1600.0, cylinders=4, gear=1, speed=3.0, drivetrain='rwd',
                                   slip_ratio=(0, 0, 3.0, 3.0), slip_kind='normalised')))        # wheelspin at 52 Hz: the pad's band, hard

    class Hot(ss.DutyGuard):
        def __init__(self, **kw):                     # (a limit the half-second of this test reaches: its ceiling is 0.45)
            super().__init__(limit=0.2, **kw)
            self.heat = self.limit
    monkeypatch.setattr(ss, 'DutyGuard', Hot)
    monkeypatch.setattr(sp.PadOutput, '_ids', lambda self, path: (0x054c, 0x05c4))
    monkeypatch.setattr(sp, 'node_ids', lambda path, *a: (0x057e, 0x2009, None))
    pad_key, hd_key = cal.key_of(0x054c, 0x05c4, None), cal.key_of(0x057e, 0x2009, None)
    motor = lambda start, full: {'start': start, 'curve': [list(p) for p in _curve(start, full)], 'full': {'own': full},   # noqa: E731
                                 'steps': [{'m': start, 'far_net': 0.01}, {'m': 1.0, 'far_net': 0.3 * full}]}
    cal.store({pad_key: {'kind': 'erm', 'motors': {'strong': motor(0.3, 1.0), 'weak': motor(0.2, 0.8)}, 'clunk': {'on_erm': True}},
               hd_key: {'kind': 'hd', 'own': [[80.0, 0.1], [160.0, 1.4], [320.0, 0.4]], 'repeat': [1.0, 1.01], 'imu': {'a': 0.01},
                        'limits': [[80.0, None, None], [160.0, 0.49, 0.7], [320.0, None, None]]}},
              ((pad_key, hd_key), {'crossover': 80, 'crossover_how': 'measured', 'strengths': {},
                                   'ratios': [[41.0, 0.2, False], [80.0, 1.0, False], [160.0, 3.0, False]]}))
    pads, hds = [], []
    read_end, write_end = os.pipe()
    os.set_blocking(read_end, False)

    def pad_opener(path):
        pads.append(FakePad(path))
        return pads[-1]

    def hd_opener(candidate, opener):
        hds.append(FakeHd(candidate))
        return hds[-1]
    cfg = ('cfg', True, None, 100, 100, 'controller', None, ('pad:', 'hd'))
    _run_child(monkeypatch, [(1.0, cfg, low)], opener=pad_opener, hd_opener=hd_opener, hd_finder=lambda device: RAW,
               motion_opener=lambda event: read_end)
    err = capfd.readouterr().err
    assert len(pads) == 1 and len(hds) == 1 and pads[0].closed and hds[0].closed
    strong = [a for a, _b in pads[0].uploads]
    assert strong and 0 < max(strong) <= int(0.4375 * 0xFFFF) + 1                 # held at its ceiling, on the motor's steps
    assert 'protection shares the load' in err or 'protection reduces' in err
    assert "watching the Switch actuators' response" in err
    played = [s[0] for s in hds[0].sets if s[0] is not None]
    assert played and all(low <= hd.amp_limit(hd.clean_limits([[80.0, None], [160.0, 0.49], [320.0, None]]), hz) + 1e-9
                          and high <= hd.amp_limit(hd.clean_limits([[80.0, None], [160.0, 0.49], [320.0, None]]), high_hz) + 1e-9
                          for hz, low, high_hz, high in played)                  # the measured limit holds, shared load or not
    assert not _closed(read_end)                                                  # the output's descriptor: closed by the output
    os.close(read_end)
    os.close(write_end)


# -- the mount --

def _turned(data, matrix):
    return cal.Stream(data.t, data.a @ np.array(matrix).T, data.g)


def test_how_the_controller_sits_does_not_change_what_is_measured():
    """Both pads hang under the seat, upside down and tilted: gravity is mostly on -y on one (-0.02, -0.81, -0.21 g).
    Nothing takes an axis for up."""
    upright = stream(200.0, 3.0, [(63.0, 0.4, 2)], noise=0.01)
    c, s_ = math.cos(math.radians(104.5)), math.sin(math.radians(104.5))
    for matrix in ([[1, 0, 0], [0, -1, 0], [0, 0, -1]], [[1, 0, 0], [0, c, -s_], [0, s_, c]], [[0, 0, 1], [1, 0, 0], [0, 1, 0]]):
        hung = _turned(upright, matrix)
        assert cal.rms(hung) == pytest.approx(cal.rms(upright), rel=1e-6)
        assert cal.tone(hung, 63.0) == pytest.approx(cal.tone(upright, 63.0), rel=1e-6)
        assert cal.noise_of(hung)['a_max'] == pytest.approx(cal.noise_of(upright)['a_max'], rel=1e-6)
    # the live watch: the same tone with gravity on -y and the vibration across two axes
    own = ((80.0, 0.9), (160.0, 0.9), (320.0, 0.9))
    sags = []
    for axis in ((0.0, 0.0, 1.0), (0.0, -0.6, 0.8), (-0.7, -0.7, -0.14)):
        watch, rng = hd.SagWatch(own, noise=0.01), np.random.RandomState(2)
        t = np.arange(0, 80.0, 1 / 200.0)
        for i in range(len(t)):
            gain = 0.9 if t[i] < 50.0 else 0.9 * 0.8                  # a fifth less from 50 s on
            wave = 0.5 * gain * math.sqrt(2.0) * math.sin(2.0 * math.pi * 160.0 * t[i])
            a = tuple(g * 9.81 + wave * k + rng.normal(0.0, 0.01) for g, k in zip((-0.02, -0.81, -0.21), axis))
            watch.sample(float(t[i]), a)
            if i % 2 == 0:
                watch.drive((160.0, 0.5, 320.0, 0.0), 0.01)
        sags.append(watch.sag)
    assert all(v == pytest.approx(sags[0], abs=0.03) for v in sags) and sags[0] > 0.1


def test_the_gravity_vector_is_kept_and_a_moved_mount_is_not_called_wear(caplog):
    rest = _turned(stream(250.0, 3.0, [], noise=0.01), [[1, 0, 0], [0, 0, -1], [0, 1, 0]])     # (the helper's gravity is +z: here -y)
    gravity = cal.noise_of(rest)['gravity']
    assert gravity == pytest.approx([0.0, -1.0, 0.0], abs=0.02)
    assert cal.tilt((0, -0.81, -0.21), (0, -0.81, -0.21)) == pytest.approx(0.0, abs=1e-3)
    assert cal.tilt((0, -1, 0), (0, -1, 0.1)) == pytest.approx(5.71, abs=0.01) and cal.tilt(None, (0, 1, 0)) is None
    assert cal.tilt((0, 0, 0), (0, 1, 0)) is None
    then = cal.summary(dict(_entry(start=0.35, full=1.0), date='2026-01-01', imu={'gravity': [-0.02, -0.81, -0.21]}))
    assert then['gravity'] == [-0.02, -0.81, -0.21]
    worn = cal.summary(dict(_entry(start=0.45, full=0.6), date='2026-06-01', imu={'gravity': [-0.02, -0.80, -0.23]}))
    assert len(cal.drift(then, worn)) == 2                            # the same mount (1.5 degrees): the start and the response moved
    moved = cal.summary(dict(_entry(start=0.45, full=0.6), date='2026-06-01', imu={'gravity': [-0.02, -0.70, -0.45]}))
    lines = cal.drift(then, moved)
    assert len(lines) == 1 and 'mount moved' in lines[0] and 'nothing about wear' in lines[0]
    # the live watch says once when the Switch sits differently than at its calibration
    import logging
    item = {'kind': 'hd', 'own': [[80.0, 0.1], [160.0, 1.4]], 'imu': {'a': 0.01, 'gravity': [0.0, -0.81, -0.21]}}
    for now, expected in (((0.0, -0.80 * 9.81, -0.22 * 9.81), 0), ((0.0, -0.5 * 9.81, -0.7 * 9.81), 1)):
        read_end, write_end = os.pipe()
        watch = sp.HdWatch(item, read_end)
        caplog.clear()
        with caplog.at_level(logging.WARNING):
            for _ in range(sp.HdWatch.MOUNT_SAMPLES + 5):
                watch._mount(now)
        assert sum('mount moved' in r.getMessage() for r in caplog.records) == expected
        watch.close()
        os.close(read_end)
        os.close(write_end)


def test_the_watch_owns_a_duplicate_of_the_outputs_sensor_descriptor(monkeypatch):
    """The output's writer thread closes its descriptors on a write error while the watch may still read: the watch
    must never touch a number that was closed and given to something else."""
    ioctl = _Fuzz()
    monkeypatch.setattr(run.fcntl, 'ioctl', ioctl)
    read_end, write_end = os.pipe()
    item = {'kind': 'hd', 'own': [[80.0, 0.1], [160.0, 1.4]], 'imu': {'a': 0.01}}
    watch = sp.HdWatch(item, read_end)
    own = watch.tap.fd
    assert own != read_end and os.path.sameopenfile(own, read_end) and ioctl.fuzz[0] == 0
    os.close(read_end)                                                # the output lets go first
    other = os.open(os.devnull, os.O_RDONLY)                          # ... and the number is taken by something else
    os.write(write_end, run.EVENT.pack(0, 0, 3, 2, 4096) + run.EVENT.pack(0, 0, 0, 0, 0))
    assert watch.feed((160.0, 0.5, 320.0, 0.0), 0.005) == 1.0 and watch.watch._last is not None     # still its own node
    watch.close()
    assert _closed(own) and ioctl.fuzz == {a: 16 for a in range(3)}   # the fuzz put back through its own descriptor
    assert not _closed(other)                                         # and nothing else's was closed
    os.close(other)
    os.close(write_end)


def test_the_tap_drops_a_batch_the_kernel_overran():
    read_end, write_end = os.pipe()
    tap = run.ImuTap(read_end, 0x057e)                                # (a pipe: resolution 4096 per g by the vendor)
    ev = lambda kind, code, value: run.EVENT.pack(0, 0, kind, code, value)      # noqa: E731
    sample = lambda z: ev(3, 2, z) + ev(0, 0, 0)                      # noqa: E731
    os.write(write_end, sample(4096) + ev(0, 3, 0) + ev(3, 2, 99999) + ev(3, 0, 5) + ev(0, 0, 0) + sample(2048))
    got = tap.read()
    assert [round(a[2] / cal.G, 3) for _t, a in got] == [1.0, 0.5] and tap.dropped == 1      # the overrun batch is no sample
    assert all(a[0] == 0.0 for _t, a in got)                          # and what it carried is not kept
    os.write(write_end, ev(0, 3, 0) + ev(3, 2, 7))                    # an overrun whose end comes with the next read
    assert tap.read() == []
    os.write(write_end, ev(3, 2, 8) + ev(0, 0, 0) + sample(1024))
    assert [round(a[2] / cal.G, 3) for _t, a in tap.read()] == [0.25] and tap.dropped == 2
    tap.close()
    os.close(write_end)


# -- the check before a calibration, and how the actuators act together --

def test_the_check_passes_on_a_healthy_chair_and_is_short_and_gentle():
    rig = FakeRig()
    lines = []
    items = run.check(rig, lines.append, lambda: ((True, "every node root-only"), (True, "all off")))
    assert [name for name, _ok, _text in items] == ["Sensors at rest", "ERM motors", "LRA tones (played path)", "LRA input reports",
                                                   "Sensor overruns", "Sensor timing", "Silent after each step", "Hidden from games", "Lights"]
    assert all(ok for _name, ok, _text in items), [i for i in items if not i[1]]
    assert all(line.startswith('PASS  ') for line in lines) and 'gravity 1.000 g' in lines[0] and 'mg at the seat' in lines[1]
    driven = [(s, a, b, side) for s, a, b, side in rig.holds if a or b or side]
    assert sum(s for s, *_r in rig.holds) < 40.0 and max(s for s, *_r in driven) == run.CHECK_ON
    assert [(a, b) for _s, a, b, side in driven if not side] == [(0.30, 0.0), (0.45, 0.0), (0.60, 0.0), (0.80, 0.0), (0.0, 0.45), (0.0, 0.60), (0.0, 0.80)]
    tones = [side for _s, _a, _b, side in driven if side]
    # the gentle tones first, then up to what a drive plays (0.9, under the 1.0 cap)
    assert len(tones) == 4 + len(run.CHECK_HD_UP) and all(side[3] == 0.0 for side in tones)
    assert all(side[1] == run.CHECK_HD_AMP <= 0.4 for side in tones[:4]) and max(side[1] for side in tones) == 0.9 < 1.0
    assert all(abs(side[0] - hz) < 15.0 for side, hz in zip(tones, run.CHECK_HD))    # (moved off the sensors' folds)
    for (s, a, b, side), after in zip(rig.holds, rig.holds[1:]):      # a rest as long as each step
        if a or b or side:
            assert after[1:] == (0.0, 0.0, None) and after[0] >= s


def test_the_check_fails_by_item():
    def failed(rig, state=None):
        return {name for name, ok, _text in run.check(rig, lambda line: None, state) if not ok}
    assert failed(FakeRig(sensors=('erm',))) == {"Sensors at rest", "LRA input reports"}       # the Switch's sensor silent: its reports are not seen
    assert "Sensors at rest" in failed(FakeRig(sensors=()))

    class Stuck(FakeRig):                                             # a motor that does not stop
        def hold(self, seconds, strong=0.0, weak=0.0, side=None):
            self.ran = getattr(self, 'ran', False) or bool(strong)
            return FakeRig.hold(self, seconds, strong or (0.6 if self.ran else 0.0), weak, side)
    assert "Silent after each step" in failed(Stuck())

    class Hung(FakeRig):                                              # its reports stop near the end: no gap between samples shows it
        def stream(self, which):
            whole = FakeRig.stream(self, which)
            return whole if which != 'hd' or not len(whole) else whole.cut(0.0, whole.t[-1] - (0.5 if len(self.holds) > 16 else 0.0))
    assert failed(Hung()) >= {"LRA input reports"}

    class Dead(FakeRig):                                              # the Switch's output fails (the relay ended)
        def hold(self, seconds, strong=0.0, weak=0.0, side=None):
            if side:
                raise OSError(32, 'Broken pipe')
            return FakeRig.hold(self, seconds, strong, weak, side)
    assert "LRA tones (played path)" in failed(Dead())
    assert failed(FakeRig(lowpass={'erm': 0.01, 'hd': 0.01})) >= {"ERM motors", "LRA tones (played path)"}      # nothing shows
    rig = FakeRig()
    rig.imus = {'erm': SimpleNamespace(dropped=2), 'hd': SimpleNamespace(dropped=0)}
    assert failed(rig, lambda: ((False, "open to others: Pad"), (False, "lit: Pro player-1"))) == {
        "Sensor overruns", "Hidden from games", "Lights"}
    seated = FakeRig()
    seated.imus = {'erm': SimpleNamespace(dropped=2), 'hd': SimpleNamespace(dropped=0)}
    seated.phone = SimpleNamespace(start=lambda: False)                # (the phone reads: a controller's overrun is a warning)
    items = run.check(seated, lambda _line: None, lambda: ((True, "every node root-only"), (True, "all off")), seated=True)
    assert [ok for name, ok, text in items if name == "Sensor overruns"] == [True] and "warning" in [t for n, _o, t in items if n == "Sensor overruns"][0]
    assert "Sensor overruns" in failed(rig)                                                 # (an empty chair's stays a failure)


def test_beat_and_the_summing_laws():
    rate = 250.0
    t = np.arange(int(2.0 * rate)) / rate
    def stream(*lines):
        a = np.zeros((len(t), 3))
        for hz, size in lines:
            a[:, 0] += size * np.cos(2 * math.pi * hz * t)
            a[:, 1] += size * np.sin(2 * math.pi * hz * t)
        return cal.Stream(t, a, np.zeros((len(t), 3)))
    hz, depth = cal.beat(stream((40.0, 1.0), (46.0, 1.0)), rate)     # two rotors 6 Hz apart, the same size: a full beat
    assert hz == pytest.approx(6.0, abs=0.5) and depth > 0.8
    assert cal.beat(stream((40.0, 1.0)), rate)[1] < 0.05 and cal.beat(None, rate) == (None, 0.0)
    assert cal.beat(stream((40.0, 1.0), (46.0, 0.2)), rate)[1] == pytest.approx(2 * 0.2 / 1.04, abs=0.08)
    assert cal.summing(1.0, 1.0, 2.0)[0] == 'amplitude' and cal.summing(1.0, 1.0, 1.41) == ('power', pytest.approx(1.0, abs=0.01))
    assert cal.summing(1.0, 1.0, 1.05)[0] == 'less' and cal.summing(1.0, 0.8, 0.5)[0] == 'cancel'
    assert cal.summing(1.0, 0.1, 1.0)[0] == 'unclear' and cal.summing(None, 1.0, 1.0) == (None, None)


def _gentle(holds, most=0.8):
    """Every run of driven holds is short, followed by a rest at least as long, and only a kick (or a full-drive spin-up) goes over `most`."""
    i = 0
    while i < len(holds):
        on = 0.0
        while i < len(holds) and any(holds[i][1:]):
            seconds, a, b, _side = holds[i]
            assert max(a, b) <= most or seconds <= run.KICK_ON + 1e-9
            on += seconds
            i += 1
        if on:
            assert on <= run.MAX_ON + 1e-9 and i < len(holds) and holds[i][0] >= on - 1e-9
        i += 1


def test_interact_measures_how_the_actuators_add_and_when_they_start(tmp_path):
    rig = FakeRig(tau=(0.16, 0.12), full=(2.0, 3.0))
    lines = []
    found = run.interact(rig, lines.append, record=str(tmp_path / 'raw.npz'), seed=7)
    text = '\n'.join(lines)
    assert set(found['sum']) == {'motors', 'near', 'pair', 'split', 'fill'}
    assert found['sum']['motors'][0] == 'power' and found['sum']['motors'][2] is False       # two rotors at different speeds: unrelated vibrations
    assert found['sum']['motors'][1] == pytest.approx(1.0, abs=0.1)
    delay = found['delay']
    assert delay['erm'][0] > delay['hd'][0] >= 0.0 and delay['gap'] > 0.015             # the rotor spins up; the actuator is there at once
    assert delay['running'] < cal.DELAY_MIN and cal.interaction_use(found)['delay'] == 0.0    # a motor that turns answers at once: nothing held
    assert "nothing is held back" in text and "+/-" in text
    assert found['fill']['gain'] > 1.1 and found['fill']['useful']
    head = next(l for l in lines if l.startswith("This pass takes about "))
    assert "gentle" not in text and "Keep the chair empty" in head and "seed 7" in head and '40 Hz (played' in text
    assert [l[:5] for l in lines if l.startswith('[')] == ['[1/5]', '[2/5]', '[3/5]', '[4/5]', '[5/5]'] and any(l.startswith("Done playing after") for l in lines)
    assert sum(line.startswith('  -> ') for line in lines) >= 7      # a verdict for each
    assert 300.0 <= found['seconds'] <= 420.0 and found['duty'] < run.DUTY_NEAR and found['repeats'] == 3
    _gentle(rig.holds)
    assert 0.7 <= max(side[1] for *_r, side in rig.holds if side) <= 0.9 < 1.0       # LRA at 0.7-0.9, under the cap
    assert max(a for _s, a, _b, _side in rig.holds if a < 1.0) <= 0.8 and any('Hz, 0.9 s' not in l and l.startswith('  ') and ' Hz (played ' in l for l in lines)       # the sweep
    # every condition three times, and not in blocks
    bursts = [(a, b, side) for s_, a, b, side in rig.holds if (a or b or side) and s_ == run.INTERACT_ON]
    assert bursts.count((run.INTERACT_STRONG, run.INTERACT_WEAK, None)) == 3
    order = [i for i, b in enumerate(bursts) if b == (run.INTERACT_STRONG, run.INTERACT_WEAK, None)]
    assert order[2] - order[0] > 2
    other = FakeRig(tau=(0.16, 0.12), full=(2.0, 3.0))
    run.interact(other, lambda line: None, seed=8)
    fixed = lambda holds: sorted(str(h) for h in holds if any(h[1:]) and h[0] in (run.INTERACT_ON, run.INTERACT_STEP, run.SWEEP_S))      # (the driven holds before the kick-starts, whose overdrive times are measured)
    assert other.holds != rig.holds and fixed(other.holds) == fixed(rig.holds)      # another order, the same bursts
    # the kick-start: every motor's rows and a verdict
    for motor in cal.MOTORS:
        kick = found['kick'][motor]
        target = run.KICK_TARGETS[motor][-1]
        assert all(r['n'] == 3 for r in kick['rows']) and kick['why'] and kick['spin']['full'] and kick['spin']['overdrive']
        assert len(kick['rows']) == len(run.KICK_TARGETS[motor]) * (1 + len(run.KICK_SECONDS)) + len([v for v in kick['spin']['overdrive'].values() if v not in run.KICK_SECONDS])
        plain = next(r for r in kick['rows'] if r['target'] == target and not r['level'])
        hard = next(r for r in kick['rows'] if r['target'] == target and r['level'] == 1.0 and r['seconds'] == 0.2)
        assert plain['started'] and hard['t63'] < plain['t63'] and hard['peak'] > plain['peak']       # sooner, and a bump
        od = next(r for r in kick['rows'] if r['overdrive'] and r['target'] == target)
        assert od['level'] == 1.0 and 0.02 <= od['seconds'] <= cal.KICK_MAX_S and od['overshoot'] is not None and od['t63'] < plain['t63']
        assert kick['start'] == min(r['target'] for r in kick['rows'] if not r['level'] and r['started'])
    # every kick burst holds the target long enough for the plain motor to settle (its settled level is the reference)
    assert sum(1 for h in rig.holds if h[0] == run.KICK_ON and (h[1] in (0.3, 0.45) or h[2] in (0.6, 0.8))) >= 3 * 6 * 2 and run.KICK_ON + max(run.KICK_SECONDS) <= run.MAX_ON + 1e-9 and run.KICK_ON >= 1.3
    assert all(r['overshoot'] is None or isinstance(r['overshoot'], float) for m in cal.MOTORS for r in found['kick'][m]['rows'])
    stall = next(r for r in found['kick']['strong']['rows'] if r['target'] == 0.30 and not r['level'])
    assert stall['ran'] == 0 and not stall['started']                 # (this chair's motor does not hold 0.30, kicked or not)
    assert {r['target'] for r in found['kick']['weak']['rows']} == {0.6, 0.8}      # the weak motor is tried where it runs
    # the raw samples, for looking again
    raw = np.load(str(tmp_path / 'raw.npz'))
    meta = json.loads(str(raw['meta']))
    assert len(raw['erm_t']) == len(raw['erm_a']) > 10000 and raw['hd_a'].shape[1] == 3
    assert meta['seed'] == 7 and len(meta['bursts']) == len(run.SWEEP_HZ) + 3 * (12 + 2 * 3 + sum(len(found['kick'][m]['rows']) for m in cal.MOTORS)) and meta['found']['sum']['motors'][0] == 'power'
    assert lines[-1].startswith("Raw samples of the whole pass: ") and lines[-2].startswith("For the synth: ")
    # a pad alone, or the LRA alone: what there is
    alone = run.interact(FakeRig(hd_out=False), lambda line: None, repeats=1)
    assert set(alone['sum']) == {'motors'} and set(alone['kick']) == set(cal.MOTORS) and not alone['delay']
    assert run.interact(FakeRig(erm=False), lambda line: None, repeats=1)['sum'] == {}
    assert run.interact(FakeRig(sensors=()), lambda line: None)['sum'] == {}


def test_the_overdrive_is_the_full_drive_crossing_of_the_targets_level_and_not_tried_past_the_longest_kick(monkeypatch):
    fast = run.interact(FakeRig(tau=(0.16, 0.12), full=(2.0, 3.0)), lambda line: None, repeats=2, seed=5)['kick']['weak']
    spin = fast['spin']
    # (each time is under the longest kick, grows with the target's level, and is not rounded up to a fixed kick's)
    times = [spin['overdrive'][k] for k in sorted(spin['overdrive'])]
    assert times and times == sorted(times) and all(0.01 <= t <= cal.KICK_MAX_S for t in times) and spin['latency'] is not None
    assert spin['latency_borrowed'] is True                             # (only the strong motor is stepped: the weak one takes its latency, and says so)
    assert {(r['target'], r['seconds']) for r in fast['rows'] if r['overdrive']} == {(float(k), v) for k, v in spin['overdrive'].items()}
    # a motor that takes longer than the longest kick to reach a level is not given an overdrive for it (nothing clamped)
    monkeypatch.setattr(cal, 'KICK_MAX_S', 0.012)
    slow = run.interact(FakeRig(tau=(0.16, 0.12), full=(2.0, 3.0)), lambda line: None, repeats=2, seed=5)['kick']['weak']
    assert slow['spin']['overdrive'] == {} and not any(r['overdrive'] for r in slow['rows'])
    assert all(r['seconds'] in run.KICK_SECONDS for r in slow['rows'] if r['level'])


def test_a_cool_down_where_the_motors_duty_nears_the_guard(monkeypatch):
    monkeypatch.setattr(run, 'DUTY_NEAR', 0.1)
    rig, lines = FakeRig(hd_out=False), []
    found = run.interact(rig, lines.append, repeats=1, seed=1)
    assert any("cooling down" in l for l in lines) and (run.COOL_S, 0.0, 0.0, None) in rig.holds and found['duty'] >= 0.1


def test_the_kick_verdict_needs_a_gain_beyond_the_spread_and_no_bump():
    def row(target, seconds, ran, settled, peak, t63, sd=0.0, od=False):
        return {'target': target, 'level': 1.0 if seconds else 0.0, 'seconds': seconds, 'overdrive': od, 'n': 3, 'ran': ran, 'started': ran == 3,
                'settled': settled, 'peak': peak, 't63': t63 if ran == 3 else None, 't63_sd': sd}
    plain = [row(0.30, 0.0, 0, 0.0, 1.0, None), row(0.45, 0.0, 3, 150.0, 155.0, 0.120, 0.005)]
    # it starts the low level and holds it, without a bump: taken, the shortest total, as a table of times
    use, why = cal.kick_verdict(plain + [row(0.30, 0.04, 3, 60.0, 70.0, 0.05), row(0.45, 0.04, 3, 150.0, 160.0, 0.110),
                                         row(0.30, 0.06, 3, 60.0, 90.0, 0.03), row(0.45, 0.06, 3, 150.0, 170.0, 0.060)], 100.0)
    assert use['times'] == {0.30: 0.06, 0.45: 0.06} and use['lowers'] and use['level'] == 1.0 and 'does not start by itself' in why     # (the one that helps most targets)
    # a target the kick does not help gets no kick (0 s), and the table keeps it as the point where the kick ends
    use, _why = cal.kick_verdict(plain + [row(0.30, 0.04, 3, 60.0, 70.0, 0.05), row(0.45, 0.04, 3, 150.0, 160.0, 0.110)], 100.0)
    assert use['times'] == {0.30: 0.04, 0.45: 0.0}
    # one that starts by itself and is only a little sooner, with +17 % at the peak (the weak motor's 0.8): 0, while 0.6 is started
    weak = [row(0.6, 0.0, 0, 33.0, 38.0, None), dict(row(0.8, 0.0, 3, 42.0, 46.0, 0.118, 0.005), peak_mid=46.0)]
    use, _why = cal.kick_verdict(weak + [row(0.6, 0.2, 3, 39.0, 45.0, 0.096), row(0.8, 0.2, 3, 49.0, 57.0, 0.108, 0.005)], 100.0)
    assert use['times'] == {0.6: 0.2, 0.8: 0.0}
    # sooner, but within the spread: not taken; clearly sooner: taken
    assert cal.kick_verdict(plain + [row(0.45, 0.04, 3, 150.0, 160.0, 0.090, 0.010)], 100.0)[0] is None
    use, why = cal.kick_verdict(plain + [row(0.45, 0.04, 3, 150.0, 160.0, 0.060, 0.010)], 100.0)
    assert use['sooner'] == pytest.approx(0.045) and not use['lowers'] and '45 ms sooner' in why
    # a bump over 15 % of the level (and over the feel threshold): never, however much sooner
    use, why = cal.kick_verdict(plain + [row(0.45, 0.06, 3, 150.0, 200.0, 0.020)], 100.0)
    assert use is None and '1 overshoot' in why
    # under the feel threshold a peak is not felt; a motor that ran only sometimes by itself was not 'lowered'
    assert cal.kick_verdict([row(0.30, 0.0, 3, 20.0, 21.0, 0.100), row(0.30, 0.02, 3, 20.0, 60.0, 0.040)], 100.0)[0] is not None
    assert cal.kick_verdict([row(0.30, 0.0, 1, 20.0, 21.0, None), row(0.30, 0.02, 3, 20.0, 22.0, 0.040)], 100.0)[0] is None
    assert cal.kick_verdict([], 100.0) == (None, "not measured")
    # the allowance goes by the plain starts' median peak: one noisy start does not loosen it
    noisy = dict(row(0.45, 0.0, 3, 150.0, 260.0, 0.120), peak_mid=152.0)
    assert cal.kick_verdict([noisy, row(0.45, 0.06, 3, 150.0, 250.0, 0.020)], 100.0)[0] is None
    assert cal.kick_verdict([dict(noisy, peak_mid=258.0), row(0.45, 0.06, 3, 150.0, 250.0, 0.020)], 100.0)[0] is not None
    # the overshoot is judged against the PLAIN level: a long kick that raises its own settled level does not hide a bump
    assert cal.kick_verdict(plain + [row(0.45, 0.2, 3, 300.0, 320.0, 0.020)], 100.0)[0] is None
    # overdrive: a table with its own time per target, judged at EVERY target: a bump at one rejects it
    two = [row(0.6, 0.0, 3, 100.0, 105.0, 0.200), row(0.8, 0.0, 3, 200.0, 205.0, 0.200)]
    good = [row(0.6, 0.07, 3, 100.0, 108.0, 0.100, od=True), row(0.8, 0.12, 3, 200.0, 210.0, 0.100, od=True)]
    use, _why = cal.kick_verdict(two + good, 100.0)
    assert use['kind'] == 'overdrive' and use['times'] == {0.6: 0.07, 0.8: 0.12}
    assert cal.kick_verdict(two + good[:1], 100.0)[0]['times'] == {0.6: 0.07, 0.8: 0.0}        # (no time for a target: no kick there)
    use, _why = cal.kick_verdict(two + [good[0], row(0.8, 0.12, 3, 200.0, 260.0, 0.100, od=True)], 100.0)
    assert use['times'] == {0.6: 0.07, 0.8: 0.0}                       # (a bump at 0.8: no kick there, and it is not read as one that helps)
    assert cal.kick_verdict(two[1:] + [row(0.8, 0.12, 3, 200.0, 260.0, 0.100, od=True)], 100.0)[0] is None
    # a kick that stops a target running is a failure, not a skipped row
    use, why = cal.kick_verdict(two[1:] + [row(0.8, 0.12, 0, 5.0, 8.0, None, od=True)], 100.0)
    assert use is None and '0 stop' not in why and 'stop a target running' in why
    assert cal.kick_verdict(two + [good[0], row(0.8, 0.12, 0, 5.0, 8.0, None, od=True)], 100.0)[0]['times'] == {0.6: 0.07, 0.8: 0.0}
    # why no start is held, for the log
    assert "motor already turning only +5 ms" in cal.delay_why({'delay': {'gap': 0.03, 'running': 0.005}})
    assert "was not measured" in cal.delay_why({'delay': {'gap': 0.03}})
    assert cal.delay_why({'delay': {'gap': 0.03, 'running': 0.03}}) is None and cal.delay_why({'delay': {'gap': 0.01}}) is None and cal.delay_why(None) is None


def test_a_step_of_a_turning_motor_and_what_clearly_adds_as_amplitudes():
    rate = 500.0
    t = np.arange(int(3.0 * rate)) / rate
    size = np.where(t < 1.0, 1.0, 1.0 + 2.0 * (1.0 - np.exp(-(t - 1.0 - 0.03).clip(0.0) / 0.05)))      # a step at 1 s, 30 ms late
    a = np.stack([size * np.cos(2 * math.pi * 40.0 * t), size * np.sin(2 * math.pi * 40.0 * t), np.zeros(len(t))], axis=1)
    stream = cal.Stream(t, a, np.zeros((len(t), 3)))
    assert cal.step_time(stream, 1.0, 2.5) == pytest.approx(0.035, abs=0.02)
    assert cal.step_time(stream, 0.4, 0.9) is None and cal.step_time(None, 1.0, 2.0) is None      # no step there
    assert cal.peak_level(stream, 1.0, 2.5) == pytest.approx(3.0, rel=0.05) and cal.peak_level(None, 0.0, 1.0) is None
    assert cal.clearly_amplitude(1.0, 1.0, 1.9) and not cal.clearly_amplitude(1.0, 1.0, 1.75)       # (summing calls 1.75 'amplitude')
    assert cal.summing(1.0, 1.0, 1.75)[0] == 'amplitude' and not cal.clearly_amplitude(None, 1.0, 2.0)


def test_the_interaction_is_stored_and_read_for_the_synth(tmp_path, monkeypatch):
    monkeypatch.setattr(cal, 'path', lambda: str(tmp_path / 'cal.json'))
    found = run.interact(FakeRig(tau=(0.08, 0.04), full=(2.0, 3.0)), lambda line: None, repeats=2, seed=3)
    json.dumps(found)                                                 # what is stored is plain data
    data = cal.store_interaction('pad', 'hd', found)
    entry = cal.interaction_of(cal.load(fresh=True), 'pad')
    assert entry['hd'] == 'hd' and entry['sum']['motors'][0] == 'power' and cal.interaction_of(data, 'other') is None
    use = cal.interaction_use(entry)
    assert use['motors'] == use['pair'] == 2.0 and use['fill'] is True and use['delay'] == 0.0
    assert use['kick'] == [tuple(sorted(k['use']['times'].items())) if k['use'] else None for k in (found['kick'][m] for m in cal.MOTORS)]
    # nothing measured, or not clearly: what the synth did before
    plain = {'motors': 2.0, 'pair': 2.0, 'delay': 0.0, 'fill': False, 'kick': [None, None]}
    assert cal.interaction_use(None) == plain and cal.interaction_use({'sum': 'x', 'delay': 3}) == plain
    assert cal.interaction_use({'sum': {'motors': ['cancel', 0.4], 'pair': ['unclear', 1.0]}, 'delay': {'gap': 0.01, 'running': 0.01}}) == plain
    # amplitudes only where confirmed over the repeats
    assert cal.interaction_use({'sum': {'motors': ['amplitude', 1.4], 'pair': ['amplitude', 1.4, False]}}) == plain
    assert cal.interaction_use({'sum': {'motors': ['amplitude', 1.4, True]}})['motors'] == 1.0
    # a start is held back only where the pad is the slower one from rest AND with its motor turning, beyond the spread
    held = lambda **timing: cal.interaction_use({'delay': timing})['delay']
    assert held(gap=0.03, running=0.03) == 0.03 and held(gap=0.5, running=0.5) == cal.DELAY_MAX
    assert held(gap=0.03) == 0.0 and held(gap=0.03, running=0.005) == 0.0 and held(gap=-0.03, running=-0.03) == 0.0
    assert held(gap=0.03, gap_sd=0.015, running=0.03) == 0.0 and held(gap=0.03, running=0.03, running_sd=0.015) == 0.0
    kick = lambda use: cal.interaction_use({'kick': {'strong': {'use': use}}})['kick']
    assert kick({'times': {'0.6': 0.04, '0.45': 0.02}}) == [((0.45, 0.02), (0.6, 0.04)), None]         # (stored keys are text)
    assert kick({'times': {'1.5': 0.04}}) == kick({'times': {'0.6': 2.0}}) == kick(None) == [None, None]
    assert kick({'level': 0.8, 'seconds': 0.04}) == [None, None]
    assert kick({'times': {'0.6': 0.04, '0.8': 2.0}}) == [((0.6, 0.04),), None]      # (an entry out of range drops itself)
    assert kick({'times': {'x': 0.04, '0.6': 0.05}}) == [((0.6, 0.05),), None] and kick({'times': {'x': 0.04}}) == [None, None]      # (a key that is no number drops only itself)       # (the old single kick is not read)
    # a calibration stored afterwards leaves it
    cal.store({'pad': {'erm': []}})
    assert cal.interaction_of(cal.load(fresh=True), 'pad')['sum'] == entry['sum']


def test_devices_are_data_and_an_unknown_pad_is_taken_by_what_it_plays():
    assert cal.device_info(0x054c, 0x05c4)['kind'] == 'erm' and cal.device_info(0x057e, 0x2009)['protocol'] == 'switch_hd'
    unknown = cal.device_info(0x045e, 0x0b12)                         # some pad with FF_RUMBLE
    assert unknown['kind'] == 'erm' and unknown['protocol'] == 'ff_rumble' and unknown['verified'] is None
    assert cal.imu_resolution(0x057e) == (4096, 14247) and cal.imu_resolution(0x054c, 0x0ce6) == (8192, 1024)
    assert cal.imu_resolution(0x1234) == cal.UNKNOWN_IMU
    assert {d['kind'] for d in cal.DEVICES.values()} == {'erm', 'lra'}


def test_the_synth_uses_the_measured_laws_delay_and_fill():
    curve = ((0.25, 1.0), (1.0, 4.0))
    class Guard:
        def __init__(self, top): self.top = top
        def ceiling(self): return self.top
        def account(self, *a): pass
    # the strong motor held at half: the weak one makes it up, by less where the two add as amplitudes
    by_power, info2 = ss.share_load((1.0, 0.25), [Guard(0.5), Guard(1.0)], (curve, curve), 0.01)
    by_amplitude, info1 = ss.share_load((1.0, 0.25), [Guard(0.5), Guard(1.0)], (curve, curve), 0.01, law=1.0)
    assert by_power[0] == by_amplitude[0] == 0.5 and by_power[1] > by_amplitude[1] > 0.25
    assert ss.add_by(3.0, 4.0) == pytest.approx(5.0) and ss.add_by(3.0, 4.0, 1.0) == pytest.approx(7.0)
    # what is still missing, for the other controller: the same with powers as before
    pad = SimpleNamespace(curves=(curve, curve), rig=None)
    info = {'wanted': 17.0, 'lost': 8.0, 'blind': False}
    assert sp._missing(pad, info) == pytest.approx(8.0 ** 0.5 / 4.0)
    assert sp._shortfall(pad, info, sp._missing(pad, info)) == pytest.approx(1.0 - (9.0 / 17.0) ** 0.5)
    pad.rig = {'motors': 1.0, 'pair': 1.0}
    assert sp._missing(pad, {'wanted': 5.0, 'lost': 2.0, 'blind': False}) == pytest.approx(2.0 / 4.0)
    assert sp._shortfall(pad, {'wanted': 5.0, 'lost': 2.0, 'blind': False}, 0.5) == pytest.approx(0.4)
    # (no hold: the Switch's onset is never delayed to match a pad's slower start)
    assert not hasattr(sp, 'OnsetHold') and not hasattr(sp, 'onset_hold')
    # the kick: at a start from off only, at least its level for its time; the guards see it (it is in the magnitude)
    kick = sp.Kick(((0.3, 0.04), (0.6, 0.12)))
    assert kick.rest == cal.KICK_REST
    assert [kick.step(m, t) for m, t in ((0.0, 0.0), (0.3, 0.01), (0.3, 0.03), (0.3, 0.05), (0.9, 0.06))] == [0.0, 1.0, 1.0, 0.3, 0.9]
    assert kick.step(0.3, 1.0) == 0.3                                 # (a motor that turns is never kicked)
    # a dropout shorter than the rotor's fall is no start: it still turns. Chatter about the floor is never kicked
    assert [kick.step(m, t) for m, t in ((0.0, 1.01), (0.3, 1.02), (0.0, 1.03), (0.3, 1.04))] == [0.0, 0.3, 0.0, 0.3]
    chatter = sp.Kick(((0.1, 0.06),), rest=0.2)
    out = [chatter.step(0.3 if i % 2 else 0.0, 0.01 * i) for i in range(1, 400)]
    assert sum(v == 1.0 for v in out) == 1                            # (the very first start, from rest; none after)
    assert chatter.step(0.0, 5.0) == 0.0 and chatter.step(0.3, 5.19) == 0.3 and chatter.step(0.0, 5.2) == 0.0
    assert chatter.step(0.3, 5.41) == 1.0                             # off for its fall time: a start again
    # the time follows the commanded magnitude at the start: between two targets linear, over the top its time, under the lowest none
    table = sp.Kick(((0.45, 0.06), (0.8, 0.13)))
    assert [table.seconds(m) for m in (0.3, 0.45, 0.625, 0.8, 1.0)] == pytest.approx([0.0, 0.06, 0.095, 0.13, 0.13])
    low = sp.Kick(((0.45, 0.06),))
    assert [low.step(m, t) for m, t in ((0.0, 0.0), (0.3, 0.01), (0.3, 0.03))] == [0.0, 0.3, 0.3]       # (under the lowest tested: no kick)
    rising = sp.Kick(((0.45, 0.06), (0.8, 0.13)))
    assert [rising.step(m, t) for m, t in ((0.0, 0.0), (0.45, 0.01), (0.8, 0.02), (0.8, 0.1), (0.8, 0.13), (0.8, 0.15))] == [0.0, 1.0, 1.0, 1.0, 1.0, 0.8]    # (the longest asked so far holds)
    assert rising.step(0.8, 0.25) == 0.8                              # (a later rise starts no kick)
    # a table that ends in 0 s (a target that needs no kick): the kick tapers between the points, and none from there up
    taper = sp.Kick(((0.6, 0.2), (0.8, 0.0)))
    assert [taper.seconds(m) for m in (0.5, 0.6, 0.7, 0.8, 0.9)] == pytest.approx([0.0, 0.2, 0.1, 0.0, 0.0])
    assert [sp.Kick(((0.6, 0.2), (0.8, 0.0))).step(m, 0.0) for m in (0.9,)] == [0.9]
    # a magnitude that falls ends the kick at the time for the magnitude then (now, if that is past)
    falling = sp.Kick(((0.45, 0.06), (0.8, 0.13)))
    assert [falling.step(m, t) for m, t in ((0.0, 0.0), (0.8, 0.01), (0.45, 0.03), (0.45, 0.05), (0.45, 0.07))] == [0.0, 1.0, 1.0, 1.0, 0.45]    # (till 0.06)
    shorter = sp.Kick(((0.45, 0.06), (0.8, 0.13)))
    assert [shorter.step(m, t) for m, t in ((0.0, 0.0), (0.8, 0.01), (0.45, 0.08), (0.8, 0.09))] == [0.0, 1.0, 0.45, 0.8]       # (the time for 0.45 is past: no kick, not resumed)
    again = sp.Kick(((0.45, 0.06), (0.8, 0.13)))
    assert [again.step(m, t) for m, t in ((0.0, 0.0), (0.8, 0.01), (0.3, 0.02), (0.8, 0.03), (0.8, 0.04))] == [0.0, 1.0, 0.3, 0.8, 0.8]       # (a kick that ended is not re-armed by a rise)
    dropped = sp.Kick(((0.45, 0.06), (0.8, 0.13)))
    assert [dropped.step(m, t) for m, t in ((0.0, 0.0), (0.8, 0.01), (0.3, 0.02))] == [0.0, 1.0, 0.3]       # (under the lowest: ends now)
    assert cal.erm_fall({'motors': {'strong': {'fall_37': 0.21}, 'weak': {'fall_37': 'x'}}}) == (0.21, None) and cal.erm_fall(None) == (None, None)
    # the fill: the weak motor takes what the other controller lost, only where measured useful and while it turns
    pad = SimpleNamespace(curves=(curve, curve), speeds=None, rig={'fill': True})
    assert sp.hand_back([0.5, 0.5], pad, 0.5, 100.0)[1] > 0.5 and sp.hand_back([0.5, 0.5], pad, 0.5, 100.0)[0] == 0.5
    assert sp.hand_back([0.5, 0.0], pad, 0.5, 100.0) == [0.5, 0.0]                # (not started for it)
    pad.rig = {'fill': False}
    assert sp.hand_back([0.5, 0.5], pad, 0.5, 100.0) == [0.5, 0.5]
    # a voice coil behind FF_RUMBLE has no speed bound to its magnitude: no speed test, the share goes to it
    pad.kind = 'lra'
    assert sp.hand_back([0.5, 0.5], pad, 0.5, 100.0)[0] > 0.5
    assert cal.device_info(0x054c, 0x0ce6)['kind'] == 'lra' and cal.device_info(0x054c, 0x0ce6)['protocol'] == 'ff_rumble'


def test_main_runs_the_check_alone_and_the_interaction_only_after_it(tmp_path, monkeypatch):
    class Rig(FakeRig):
        def __init__(self):
            FakeRig.__init__(self, tau=(0.08, 0.04), full=(2.0, 3.0))
            self.imus = {'erm': SimpleNamespace(dropped=0, fuzz=None), 'hd': SimpleNamespace(dropped=0, fuzz=None)}
            self.gate = SimpleNamespace(close=lambda: None)
        def close(self):
            pass
    target = lambda key, ids: {'name': key, 'event': '/dev/input/event17', 'imu': '/dev/input/event24', 'ids': ids, 'key': key}
    monkeypatch.setattr(cal, 'path', lambda: str(tmp_path / 'cal.json'))
    monkeypatch.setattr(run, 'LOG', str(tmp_path / 'latest.log'))
    monkeypatch.setattr(run, 'CHECK_STAMP', str(tmp_path / 'check-passed'))
    monkeypatch.setattr(run, 'find', lambda *a: {'erm': target('pad', (0x045e, 0x0b12, 'aa')), 'hd': target('hd', (0x057e, 0x2009, 'bb'))})
    monkeypatch.setattr(run, 'shaker_running', lambda: False)
    monkeypatch.setattr(run, 'open_rig', lambda found, **_kw: Rig())
    _stored_phone(monkeypatch)
    state = [((True, "every node root-only"), (False, "lit with the shaker off: hd player-1"))]
    monkeypatch.setattr(run, '_sysfs_state', lambda found: state[0])
    monkeypatch.setattr(run, 'INTERACT_REPEATS', 1)
    assert run.main(['--empty', '--interact']) == 3                              # no check passed yet
    assert run.main(['--empty', '--check']) == 3 and not run.check_passed()      # a light is on: FAIL, and no stamp
    log = (tmp_path / 'latest.log').read_text()
    assert 'FAIL  Lights: lit with the shaker off' in log and 'Check FAILED (Lights)' in log
    assert 'this model was never measured by us' in log and 'measured on this model over USB' in log
    state[0] = ((True, "every node root-only"), (True, "all off"))
    assert run.main(['--empty', '--check']) == 0 and run.check_passed()
    assert not os.path.exists(cal.path())                             # the check stores nothing in the calibration
    assert run.main(['--empty', '--interact']) == 0
    stored = cal.interaction_of(cal.load(fresh=True), 'pad')
    assert stored['hd'] == 'hd' and stored['sum']['motors'][0] == 'power' and not cal.load(fresh=True).get('devices')
    assert [f for f in os.listdir(str(tmp_path)) if f.startswith('interact-') and f.endswith('.npz')]      # the raw samples, beside the log


def test_the_check_reads_hiding_and_lights_from_sysfs_without_opening_a_node(tmp_path, monkeypatch):
    from oversteer.proxy import shaker_broker as sb
    files = {}
    for name, value in (('player-1', '0'), ('player-2', '1'), ('odd', '1')):
        (tmp_path / name).mkdir()
        files[name] = tmp_path / name / 'brightness'
        files[name].write_text(value + '\n')
    dev = SimpleNamespace(leds={n: (str(f), 1) for n, f in files.items()})
    monkeypatch.setattr(sb, 'device_of', lambda event: dev)
    monkeypatch.setattr(sb, 'nodes_hidden', lambda d: True)
    monkeypatch.setattr(sb, 'lights_values', lambda d, on: {str(files['player-1']): 0, str(files['player-2']): 0})
    found = {'erm': None, 'hd': {'name': 'Pro', 'event': '/dev/input/event9'}}
    (hidden, _text), (lights, text) = run._sysfs_state(found)
    assert hidden and not lights and text == "lit with the shaker off: Pro player-2"     # ('odd' is not ours: not judged)
    files['player-2'].write_text('0\n')
    assert run._sysfs_state(found)[1] == (True, "all off")
    monkeypatch.setattr(sb, 'nodes_hidden', lambda d: False)
    assert run._sysfs_state(found)[0] == (False, "open to others: Pro")


def test_the_check_measures_each_sensors_lag_and_fails_a_clock_out_of_step():
    def timing(rig):
        items = {name: (ok, text) for name, ok, text in run.check(rig, lambda line: None)}
        return items["Sensor timing"], items["Silent after each step"][0]
    (ok, text), silent = timing(FakeRig(full=(2.0, 3.0)))
    assert ok and silent and "erm sensor: motion " in text and "hd sensor: motion " in text and "moving before the command in 0 of" in text

    def lagged(lag):
        class Lagged(FakeRig):                                        # the sensors' samples placed `lag` s off the commands' clock
            def stream(self, which):
                whole = FakeRig.stream(self, which)
                return whole if whole is None or not len(whole) else cal.Stream(whole.t + lag, whole.a, whole.g)
        return timing(Lagged(full=(2.0, 3.0)))
    (ok, text), silent = lagged(0.45)                                 # late: the motion long after the command
    assert not ok and "NOT in step with the commands" in text
    assert 400 <= int(text.split("erm sensor: motion ")[1].split(" ms")[0]) <= 520
    (ok, text), _silent = lagged(-0.3)                                # ahead: the motion before its command
    assert not ok and re.search(r"erm sensor: .*moving before the command in (\d+) of \1", text)
    # a slow rotor and a seat that rings on (the hardware: about 0.6 s to settle) is no fault: silence is read from 0.9 s
    # after the off, and a faint step in the tail of a strong one does not time the sensor
    slow = {name: ok for name, ok, _text in run.check(FakeRig(full=(2.0, 3.0), tau=(0.2, 0.15)), lambda line: None)}
    assert slow["Silent after each step"] and slow["Sensor timing"] and slow["LRA tones (played path)"]
    (ok, text), _silent = timing(FakeRig(lowpass={'erm': 0.01, 'hd': 0.01}))
    assert not ok and text == "no step showed: not measured"


def test_imu_reader_times_samples_by_the_kernels_event_clock(monkeypatch):
    """Where the node stamps its events on our clock (EVIOCSCLOCKID), a report read late keeps the time it happened."""
    import time
    real = run.fcntl.ioctl
    asked = []

    def ioctl(fd, request, *args):
        if request == run.EVIOCSCLOCKID:
            asked.append(struct.unpack('i', args[0])[0])
            return 0
        return real(fd, request, *args)
    monkeypatch.setattr(run.fcntl, 'ioctl', ioctl)
    r, w = os.pipe()
    os.set_blocking(r, False)
    reader = run.ImuReader(r, vendor=0x054c)
    try:
        assert reader.kernel_clock and asked == [run.CLOCK_MONOTONIC]
        then = time.monotonic() - 0.4                                 # two reports that happened 0.4 s ago, read only now
        out = b''
        for i, stamp in enumerate((5000000, 5004000)):
            at = then + 0.004 * i
            sec, usec = int(at), int((at - int(at)) * 1e6)
            out += run.EVENT.pack(sec, usec, run.EV_MSC, run.MSC_TIMESTAMP, stamp)
            out += run.EVENT.pack(sec, usec, run.EV_ABS, 0, 100 + i)
            out += run.EVENT.pack(sec, usec, run.EV_SYN, run.SYN_REPORT, 0)
        os.write(w, out)
        for _ in range(200):
            if len(reader.stream()) == 2:
                break
            time.sleep(0.005)
        t = reader.stream().t
        assert len(t) == 2 and t[1] == pytest.approx(then + 0.004, abs=0.002) and t[1] - t[0] == pytest.approx(0.004, abs=1e-4)
    finally:
        reader.close()
        os.close(w)
    # changing the clock leaves a SYN_DROPPED in the descriptor's queue (the kernel empties it): that is no overrun,
    # and what waited before the reader started is not a sample
    r, w = os.pipe()
    os.set_blocking(r, False)
    os.write(w, run.EVENT.pack(0, 0, run.EV_SYN, run.SYN_DROPPED, 0) + run.EVENT.pack(0, 0, run.EV_ABS, 0, 7)
             + run.EVENT.pack(0, 0, run.EV_SYN, run.SYN_REPORT, 0))
    fresh = run.ImuReader(r, vendor=0x054c)
    try:
        time.sleep(0.05)
        assert fresh.kernel_clock and fresh.dropped == 0 and len(fresh.stream()) == 0
        os.write(w, run.EVENT.pack(0, 0, run.EV_SYN, run.SYN_DROPPED, 0))        # one while it reads is counted
        for _ in range(200):
            if fresh.dropped:
                break
            time.sleep(0.005)
        assert fresh.dropped == 1
    finally:
        fresh.close()
        os.close(w)
    # another clock than ours (a test's), or a node that does not take the request: the reading time, as before
    r, w = os.pipe()
    os.set_blocking(r, False)
    other = run.ImuReader(r, vendor=0x054c, clock=lambda: 5.0)
    assert not other.kernel_clock
    other.close()
    os.close(w)


def test_the_check_finds_a_gentle_tone_under_the_sensors_whole_noise_by_its_own_frequency():
    """An LRA at a gentle amplitude delivers a few mg: under the noise of the whole band (what the first hardware run
    called "none showed"), well over the noise at its own frequency."""
    def tones(rig):
        return {name: (ok, text) for name, ok, text in run.check(rig, lambda line: None)}["LRA tones (played path)"]
    ok, text = tones(FakeRig(full=(2.0, 3.0), noise=0.06))            # noisy sensors (6 mg): the tones' RMS does not clear them
    assert ok and "160 Hz at 0.40: erm" in text and "SNR 21" in text and "of 8 steps are measurable" in text
    assert "not measurable at this level" in text                     # (the weak steps are said, never used)

    class Mute(FakeRig):                                              # the path plays nothing at all
        def hold(self, seconds, strong=0.0, weak=0.0, side=None):
            return FakeRig.hold(self, seconds, strong, weak, None)
    # one tone that shows is a path that plays; the ones that do not are said, not failed
    class Low(FakeRig):
        def hold(self, seconds, strong=0.0, weak=0.0, side=None):
            return FakeRig.hold(self, seconds, strong, weak, side if side is None or 150.0 < side[0] < 170.0 else None)
    ok, text = tones(Low(full=(2.0, 3.0)))
    assert ok and "3 of 8 steps are measurable" in text and "not measurable at this level" in text
    ok, text = tones(Mute(full=(2.0, 3.0)))
    assert not ok and "0 of 8 steps are measurable" in text


def test_the_ways_of_switching_off_are_compared_in_one_session(tmp_path, monkeypatch):
    class Pad:                                                        # the method in force when each step ended
        OFF_METHOD = 'both'

    class Rig(FakeRig):
        """A pad whose zero alone leaves the motor at a tenth (what the hardware seemed to do); the others stop it."""
        def __init__(self):
            FakeRig.__init__(self, hd_out=False, full=(2.0, 3.0))
            self.erm, self.left = Pad(), 0.0

        def hold(self, seconds, strong=0.0, weak=0.0, side=None):
            if strong:
                self.left = 0.45 if self.erm.OFF_METHOD == 'upload' else 0.0
            return FakeRig.hold(self, seconds, strong or self.left, weak, side)
    rig, lines = Rig(), []
    found = run.off_ab(rig, lines.append)
    assert set(found) == set(run.OFF_METHODS) and all(len(v) == len(run.OFF_WINDOWS) for v in found['both'].values())
    assert max(found['both']['erm']) < 2.0 and max(found['stop']['erm']) < 2.0 and min(found['upload']['erm']) > 5.0
    assert rig.erm.OFF_METHOD == 'both'                               # put back
    assert lines[0].startswith("Off A/B: what is left after the off") and [l.split()[0] for l in lines[1:]] == list(run.OFF_METHODS)
    assert sum(h[0] for h in rig.holds) < 60.0 and max(h[1] for h in rig.holds) <= 0.6
    assert run.off_ab(FakeRig(erm=False), lambda line: None) == {}


def test_a_floor_over_the_sensors_band_is_unanchored_not_weak():
    point = {'gain': {'erm': 0.001, 'hd': 0.001}, 'detect': {'erm': 0.1, 'hd': 0.1}}      # far too little for the reference
    rates = {'erm': 250.0, 'hd': 200.0}
    floors = cal.hd_floors_from({'low': [(80.0, point), (160.0, point)]}, {'erm': 1.0, 'hd': 1.0}, rates)
    by = {hz: (value, flags) for hz, value, flags in floors['low']}
    assert 'weak' in by[80.0][1] and 'unanchored' not in by[80.0][1]
    assert 'unanchored' in by[160.0][1] and 'weak' not in by[160.0][1]
    assert by[160.0][0] <= hd.feel_floor(160.0, band='low')           # it can only lower the shipped floor
    assert cal.TRUST_HZ == 100.0


# -- the SNR rule, the strength ladder, the replay and the developer's sensor mouse --

def test_a_reading_is_a_number_only_at_ten_times_its_sensors_noise():
    assert cal.SNR_MIN == 10.0
    assert cal.snr(0.5, 0.05) == pytest.approx(10.0) and cal.snr(None, 0.05) is None and cal.snr(0.5, 0.0) is None
    assert cal.measurable(0.5, 0.05) and not cal.measurable(0.49, 0.05) and not cal.measurable(None, 0.05)
    assert 'not measurable at this level' in run._snr(0.2, 0.05) and 'not measurable' not in run._snr(0.6, 0.05)
    # a motor under the rule is not "seen": its first turn is where a step clears it, never a level under it
    noise = {'own': {'a': 0.05, 'a_max': 0.06, 'g': 0.1, 'g_max': 0.12}, 'far': None}
    steps = [{'m': m, 'own': 0.05 * (1.0 + 10.0 * m * m), 'own_g': 0.1, 'far': None, 'hz': None} for m in (0.1, 0.2, 0.3, 0.4, 0.6, 1.0)]
    motor = cal.erm_motor(steps, noise)
    assert motor['turns'] is not None and motor['turns'] >= 0.3
    assert all(r['own_net'] is None for r in motor['steps'] if r['m'] < motor['turns'])
    assert all(r['own_net'] is not None for r in motor['steps'] if r['m'] >= motor['turns'])


def test_the_check_fails_an_actuator_only_if_no_step_clears_the_rule_on_any_sensor():
    def failed(rig):
        return {name for name, ok, _t in run.check(rig, lambda line: None) if not ok}
    assert not failed(FakeRig(full=(2.0, 3.0)))
    # sensors so noisy that no step clears 10 x the noise: the actuators fail, and say it
    loud = failed(FakeRig(full=(2.0, 3.0), noise=2.0))
    assert {"ERM motors", "LRA tones (played path)"} <= loud
    lines = []
    run.check(FakeRig(full=(2.0, 3.0), noise=0.02), lines.append)
    assert any('SNR' in line and 'not measurable at this level' in line for line in lines)      # (every reading says its SNR)


def test_the_ladder_plays_the_in_game_levels_in_short_steps_with_rests_as_long(monkeypatch):
    rig = FakeRig(full=(2.0, 3.0))
    lines = []
    result = run.ladder(rig, lines.append)
    driven = [(s, a, b, side) for s, a, b, side in rig.holds if a or b or side]
    assert [a for _s, a, b, _side in driven if a] == [0.45, 0.6, 0.8] and [b for _s, a, b, _side in driven if b] == [0.45, 0.6, 0.8]
    sides = [side for _s, _a, _b, side in driven if side]
    assert sorted({round(max(side[1], side[3]), 2) for side in sides}) == [0.4, 0.7, 0.9] and max(max(side[1], side[3]) for side in sides) < 1.0
    assert len({round(side[0] if side[1] else side[2]) for side in sides}) == 3 and any(abs(side[0] - 160.0) < 15.0 for side in sides)
    assert all(s <= run.MAX_ON for s, *_r in driven)
    for (s, a, b, side), after in zip(rig.holds, rig.holds[1:]):      # a rest at least as long as the step
        if a or b or side:
            assert after[1:] == (0.0, 0.0, None) and after[0] >= s
    assert result['clear']['strong'] and result['clear']['weak'] and result['clear']['LRA']
    assert any('SNR' in line for line in lines)
    silent = run.ladder(FakeRig(full=(2.0, 3.0), noise=2.0), lines.append)
    assert not any(silent['clear'].values()) and any('NOT measurable on any sensor' in line for line in lines)


def test_replay_measures_a_stretch_played_through_the_process_and_saves_the_raw_data(tmp_path):
    from oversteer.seat_shaker_cal import replay_events
    rig = FakeRig(full=(2.0, 3.0))
    frames = [(float(i) / 4, SimpleNamespace(speed=float(i), gear=1 + (i > 12))) for i in range(40)]
    marks = [(3.0, 'gear 1>2')]
    played = {}

    def play(given):                                                  # (stands in for the shaker's own process: what it
        played['frames'] = given                                      # commands is in its trace, what the outputs did is
        start = rig.now                                               # what the sensors measure)
        rows = []
        for sec in range(6):
            level = 0.8 if sec in (3, 4) else 0.1
            rig.hold(0.7, strong=level)
            rig.hold(0.3)
            rows.append({'t': start + sec + 0.1, 'parts': {'engine': level, 'thump': 0.6 if sec == 3 else 0.0}, 'split': 0.5,
                         'pads': {'pad': [level, 0.0]}, 'hd': None, 'scale': 1.0})
        return start, rig.now, rows
    lines = []
    record = str(tmp_path / 'replay-test.npz')
    result = run.replay(rig, frames, marks, play, out=lines.append, record=record, info={'capture': 'x'})
    assert played['frames'] is frames and len(result['seconds']) == 6
    text = '\n'.join(lines)
    assert 'Per second' in text and 'seat mg' in text and 'SNR' in text and 'Events (' in text
    assert any(e['name'] == 'gear 1>2' for e in result['events']) and any(e['name'] == 'thump' for e in result['events'])
    assert result['seconds'][3]['pads']['pad'][0] > result['seconds'][1]['pads']['pad'][0]
    assert all('delivered' in row for row in result['seconds'])
    data = np.load(record, allow_pickle=False)
    assert {'erm_t', 'erm_a', 'hd_t', 'hd_a', 'cmd_t', 'cmd_parts', 'cmd_pad0', 'meta'} <= set(data.files)
    meta = json.loads(str(data['meta']))
    assert meta['pads'] == ['pad'] and 'engine' in meta['parts'] and meta['snr_min'] == cal.SNR_MIN
    assert replay_events(result and [{'t': 1.0, 'parts': {'lock': 0.5}}, {'t': 5.0, 'parts': {'lock': 0.5}}]) == [(1.0, 'lock'), (5.0, 'lock')]


def test_a_mouse_stream_converts_counts_to_displacement_and_acceleration():
    cpi, hz, amp_um = 800.0, 50.0, 400.0                               # (one count is 31.75 um: a 400 um sine is about 13 counts)
    t = np.arange(0.0, 1.0, 1.0 / 1000.0)
    steps = np.diff(np.concatenate([[0.0], np.round(amp_um * 1e-6 * np.sin(2.0 * math.pi * hz * t) / (cal.INCH / cpi))]))
    s = cal.mouse_stream(list(t[steps != 0] + 0.0005), list(steps[steps != 0]), [0.0] * int((steps != 0).sum()), cpi, 0.0, 1.0)
    assert len(s) == 1000 and s.a.shape == (1000, 3)
    figures = cal.mouse_figures(s, hz)
    assert figures['counts'] > 0 and figures['um'] == pytest.approx(amp_um / math.sqrt(2.0), rel=0.2)
    assert figures['tone_um'] == pytest.approx(amp_um / math.sqrt(2.0), rel=0.2)
    assert figures['accel'] == pytest.approx(cal.accel_of(figures['tone_um'] * 1e-6, hz))      # a = (2 pi f)^2 d
    assert cal.accel_of(1e-6, 100.0) == pytest.approx((2.0 * math.pi * 100.0) ** 2 * 1e-6)
    assert cal.mouse_figures(None, 50.0)['um'] is None and cal.mouse_figures(s.cut(0.0, 0.005), 50.0)['counts'] is None
    # nothing sent: nothing moved, nothing there
    quiet = cal.mouse_stream([], [], [], cpi, 0.0, 1.0)
    assert cal.mouse_figures(quiet, 50.0)['counts'] == 0.0


def test_the_mouses_scale_is_cross_calibrated_and_a_sensors_attenuation_is_read_against_it():
    hz, accel = 60.0, 0.5                                              # m/s2 RMS the sensor read at 60 Hz
    metres = accel / (2.0 * math.pi * hz) ** 2
    found = cal.mouse_cross(metres, accel, hz, 800.0)                  # the mouse's sine read in metres at 800 cpi: agrees
    assert found['cpi'] == pytest.approx(800.0) and found['um_per_count'] == pytest.approx(cal.INCH / 800.0 * 1e6)
    assert cal.mouse_cross(metres * 2.0, accel, hz, 800.0)['cpi'] == pytest.approx(1600.0, rel=1e-6)    # (half the sensor's: twice the counts)
    assert cal.mouse_cross(None, accel, hz, 800.0) is None and cal.mouse_cross(metres, accel, 0.0, 800.0) is None
    assert cal.attenuation(160.0, 0.2, 0.8) == pytest.approx(0.25) and cal.attenuation(160.0, None, 0.8) is None
    curve = cal.attenuation_curve([(160.0, 'erm', 0.2), (160.0, 'erm', 0.4), (320.0, 'erm', 0.05), (160.0, 'hd', 0.01), (60.0, 'hd', None)])
    assert curve['erm'] == [(160.0, pytest.approx(0.3), 2), (320.0, pytest.approx(0.05), 1)] and curve['hd'] == [(160.0, 0.01, 1)]
    rig = SimpleNamespace(mouse=SimpleNamespace(cpi=800.0))
    kept, lines = [], []
    figures = {'accel': 1.0}
    run._attenuation(rig, kept, 'LRA', 160.0, None, {'hd': (0.3, 0.01), 'erm': (0.05, 0.01)}, figures, 12.0, out=lines.append)
    assert kept == [(160.0, 'hd', pytest.approx(0.3))] and 'hd reads 0.30' in lines[0]      # (the erm reading is under the rule)
    run._attenuation(rig, kept, 'LRA', 160.0, None, {'hd': (0.3, 0.01)}, figures, 5.0, out=lines.append)
    assert len(kept) == 1                                              # (the mouse under the rule: no number from it)


def test_the_mouse_reader_keeps_the_counts_of_each_report_unclaimed_and_ungrabbed():
    r, w = os.pipe()
    os.set_blocking(r, False)
    now = [100.0]
    ev = lambda kind, code, value: run.EVENT.pack(7, 250000, kind, code, value)          # noqa: E731
    reader = run.MouseReader(r, 1600.0, "given", clock=lambda: now[0])
    assert not reader.kernel_clock                                     # (another clock than ours: read-time stamps)
    os.write(w, ev(2, 0, 3) + ev(2, 1, -2) + ev(0, 0, 0) + ev(1, 0x110, 1) + ev(2, 0, 1) + ev(0, 0, 0) + ev(0, 3, 0) + ev(2, 0, 9) + ev(0, 0, 0))
    deadline = time.monotonic() + 3.0
    while len(reader.raw()[0]) < 2 and time.monotonic() < deadline:
        time.sleep(0.01)
    t, x, y = reader.raw()
    assert x == [3, 1] and y == [-2, 0] and reader.dropped == 1        # (a report's axes together; SYN_DROPPED counted; its half report not kept)
    assert reader.cpi == 1600.0
    reader.close()
    os.close(w)


def test_find_mouse_takes_the_mouse_interface_and_never_a_keyboard(tmp_path):
    def node(n, bus, name, rel, key, absolute='0', vid='1532', pid='006b'):
        d = tmp_path / 'sys' / 'devices' / bus / 'input' / 'input{}'.format(n)
        (d / 'id').mkdir(parents=True)
        (d / 'capabilities').mkdir()
        for f, v in (('vendor', vid), ('product', pid)):
            (d / 'id' / f).write_text(v + '\n')
        (d / 'name').write_text(name + '\n')
        (d / 'capabilities' / 'rel').write_text(rel + '\n')
        (d / 'capabilities' / 'key').write_text(key + '\n')
        (d / 'capabilities' / 'abs').write_text(absolute + '\n')
        (d / 'event{}'.format(n)).mkdir()
        cls = tmp_path / 'sys' / 'class' / 'input'
        cls.mkdir(parents=True, exist_ok=True)
        os.symlink(str(d / 'event{}'.format(n)), str(cls / 'event{}'.format(n)))
        return d
    node(5, 'mouseif', 'Razer Abyssus Essential', '903', '10000 0 0 0 0')               # (BTN_LEFT 0x110: bit 16 of the fifth word)
    node(6, 'kbdif', 'Razer Abyssus Essential Keyboard', '0', 'ffff ffffffff ffffffff ffffffff')
    (tmp_path / 'sys' / 'devices' / 'mouseif' / 'hidraw').mkdir(parents=True)
    (tmp_path / 'sys' / 'devices' / 'mouseif' / 'hidraw' / 'hidraw4').mkdir()
    found = run.find_mouse('1532:006b', sysroot=str(tmp_path / 'sys'), devroot='/dev')
    assert found['event'] == '/dev/input/event5' and found['hidraw'] == '/dev/hidraw4' and found['ids'] == (0x1532, 0x006b)
    assert run.find_mouse('1532:0001', sysroot=str(tmp_path / 'sys')) is None
    with pytest.raises(ValueError):
        run.find_mouse('mouse')


def test_the_razer_dpi_query_is_a_get_and_its_answer_is_parsed():
    report = run.razer_report(0xFF, 0x04, 0x85, 0x07)
    assert len(report) == run.RAZER_LEN == 90 and report[1] == 0xFF and report[5] == 7 and report[6] == 0x04 and report[7] == 0x85
    crc = 0
    for b in report[2:88]:
        crc ^= b
    assert report[88] == crc and report[89] == 0
    with pytest.raises(ValueError):                                    # never a set: the command id's "get" bit (0x80) is required
        run.razer_report(0xFF, 0x04, 0x05, 0x07, b'\0\x03\x20\x03\x20')
    sent = []

    def ioctl(fd, request, data):
        if request & 0xff == 6:
            sent.append(bytes(data))
            return data
        answer = bytearray(run.RAZER_LEN + 1)
        answer[1:8] = bytes((run.RAZER_OK, 0xFF, 0, 0, 0, 7, 0x04))
        answer[8] = 0x85
        answer[9:14] = bytes((0, 0x06, 0x40, 0x06, 0x40))             # 1600 x 1600
        return bytes(answer)
    assert run.razer_dpi(3, 0x006b, sleep=lambda s: None, ioctl=ioctl) == (1600, 1600)
    assert len(sent) == 1 and sent[0][8] == 0x85 and sent[0][0] == 0           # (feature report 0, the "get" id only)
    assert run.RAZER_DPI[0x006b] == 0xFF

    def silent(fd, request, data):
        return data if request & 0xff == 6 else bytes(run.RAZER_LEN + 1)
    with pytest.raises(OSError):
        run.razer_dpi(3, 0x006b, sleep=lambda s: None, ioctl=silent)


def test_open_mouse_uses_a_given_cpi_over_the_mouses_own_and_assumes_one_only_said(tmp_path, monkeypatch):
    path = tmp_path / 'event'
    os.mkfifo(str(path))
    target = {'name': 'm', 'event': str(path), 'hidraw': None, 'ids': (0x046d, 0xc077)}
    lines = []
    reader = run.open_mouse(target, cpi=1200, out=lines.append)
    assert reader.cpi == 1200 and 'given' in reader.said
    reader.close()
    reader = run.open_mouse(target, out=lines.append)
    assert reader.cpi == cal.MOUSE_CPI and 'ASSUMED' in reader.said
    reader.close()
    assert run.open_mouse(dict(target, event=str(tmp_path / 'missing')), out=lines.append) is None
    assert 'dev-sensor-mouse.sh' in lines[-1]


def test_the_dev_mouse_script_installs_a_read_acl_for_one_mouse_interface_only():
    import subprocess
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts', 'dev-sensor-mouse.sh')
    text = open(path).read()
    assert subprocess.run(['sh', '-n', path]).returncode == 0
    assert '/etc/udev/rules.d/90-oversteer-dev-sensor-mouse.rules' in text
    rule = text.split('<<RULES')[1].split('\nRULES')[0]
    assert 'ATTRS{bInterfaceProtocol}=="02"' in rule and 'ATTRS{bInterfaceClass}=="03"' in rule     # the mouse interface (boot protocol 2)
    assert 'ENV{ID_INPUT_KEYBOARD}!="1"' in rule and 'ATTRS{idVendor}=="$VID"' in rule and 'ATTRS{idProduct}=="$PID"' in rule
    assert 'KERNEL=="event*"' in rule and 'KERNEL=="hidraw*"' in rule
    assert '-m u:$WHO:r ' in rule and 'rw' not in rule.replace('rules', '') and 'uaccess' not in rule and 'MODE=' not in rule   # read only, one user
    assert 'udevadm trigger --action=change' in text and '--parent-match=' in text            # only that device is looked at again
    assert 'oversteer.proxy.install install --specs' in text and '--with-proxy' in text         # one password for both
    if os.geteuid() != 0:
        done = subprocess.run(['sh', path, '1532:006b'], capture_output=True, text=True)
        assert done.returncode == 1 and 'run as root' in done.stdout
    assert subprocess.run(['sh', path, 'mouse'], capture_output=True, text=True).returncode == 2


def test_the_linear_share_is_chosen_from_capability_over_demand_and_the_curve_is_continuous():
    assert ss.knee_share(300.0, 200.0) == 1.0                      # it delivers the demand linearly: 1:1 all the way
    assert ss.knee_share(150.0, 200.0) == pytest.approx(0.75)
    assert ss.knee_share(20.0, 200.0) == 0.5                       # never under half
    assert ss.knee_share(None, 200.0) is None and ss.knee_share(100.0, 0) is None and ss.knee_share(100.0, None) is None
    entry = cal.knee_entry('erm', 150.0, 300.0, demand=200.0)
    assert entry['share'] == pytest.approx(0.75) and 'compressed' in entry['why'] and entry['max'] == 300.0
    assert cal.knee_entry('erm', 150.0, 300.0)['share'] is None and 'shipped' in cal.knee_entry('erm', 150.0, 300.0)['why']
    assert cal.erm_knee({'knee': entry}) == pytest.approx(0.75) and cal.erm_knee({'knee': {'share': 0.2}}) is None and cal.erm_knee({}) is None
    top, slope = 6.0, ss.feel_slope(6.0)
    for share in (0.5, 0.75, 1.0):
        xs = [i / 400.0 for i in range(401)]
        ys = [ss.feel_curve(x, top, slope, share) for x in xs]
        assert ys == sorted(ys) and ys[0] == 1.0 and ys[-1] == pytest.approx(top)              # monotonic, from 1 to the most
        step = [(b - a) / (xs[1] - xs[0]) for a, b in zip(ys, ys[1:])]
        assert max(abs(b - a) for a, b in zip(step, step[1:])) < 0.15 * slope + 1e-9 or share == 1.0      # no jump in slope at the knee
        assert all(abs(b - a) < 0.1 * (top - 1.0) for a, b in zip(ys, ys[1:]))                 # none in value
    low, high = ss.feel_curve(0.5, top, slope, 0.5), ss.feel_curve(0.5, top, slope, 1.0)
    assert high >= low                                             # a larger share is more 1:1: the curve stays on the line longer
    assert ss.feel_curve(0.3, top, slope, None) == ss.feel_curve(0.3, top, slope, ss.KNEE)


def test_pair_result_stores_each_outputs_bands_as_lists():
    pair = cal.pair_result({'erm': 0.5, 'hd': 0.15}, 42.0, [(80.0, {'gain': {'hd': 0.4, 'erm': 0.12}, 'seen_from': 0.3}), (160.0, {'gain': {'hd': 4.0, 'erm': 1.2}, 'seen_from': 0.2})],
                           {'erm': 250.0, 'hd': 200.0})
    assert pair['bands'] == {'erm': [[0.0, 80.0]], 'hd': [[80.0, 160.0]]}


def test_calibration_refuses_without_a_phone_but_the_check_does_not_need_one(tmp_path, monkeypatch):
    rig = _ExitRig(lambda: None)
    target = {'name': 'Pad', 'event': '/dev/input/event17', 'imu': '/dev/input/event24', 'ids': (0x054c, 0x05c4, 'aa'), 'key': 'k'}
    monkeypatch.setattr(run, 'LOG', str(tmp_path / 'latest.log'))
    monkeypatch.setattr(run, 'find', lambda *a: {'erm': target, 'hd': None})
    monkeypatch.setattr(run, 'shaker_running', lambda: False)
    monkeypatch.setattr(run, 'open_rig', lambda found, **_kw: rig)
    monkeypatch.setattr(run, 'CHECK_STAMP', str(tmp_path / 'check-passed'))
    monkeypatch.setattr(run, 'shaker_settings', lambda _dir: {'phone': ''})
    (tmp_path / 'check-passed').write_text('x')
    assert run.main(['--empty', '--no-check']) == 2 and rig.calls == []
    text = (tmp_path / 'latest.log').read_text()
    assert 'strap a phone running phyphox' in text and 'docs/seat-shaker.md' in text and 'shipped best-guess defaults' in text


def test_a_phone_reading_replaces_the_sensors_in_the_motors_levels_and_the_shares_are_per_band():
    noise = {'own': {'a': 0.01, 'a_max': 0.02, 'rate': 250.0, 'gravity': (0.0, 0.0, 9.8)}, 'phone': {'a': 0.005, 'a_max': 0.01, 'rate': 414.0, 'gravity': (0.0, 0.0, 9.8)}}
    steps = [{'m': m, 'own': 0.5 * m, 'own_g': 0.0, 'far': None, 'hz': 40.0, 'sure': True, 'phone': 3.0 * 0.5 * m} for m in (0.3, 0.5, 0.7, 1.0)]
    plain = cal.erm_motor([dict(s, phone=None) for s in steps], noise)
    live = cal.erm_motor(steps, noise)
    assert 'phone' not in plain['sensors'] and live['sensors'] == ['phone']
    assert live['full']['seat'] == pytest.approx(plain['full']['seat'] * 3.0, rel=0.05) and live['full']['phone']
    want = ss.FEEL_MG * (1.0 + 2.0 * 1.35)
    hd_knee = cal.knee_entry('hd_high', 0.3 * want, 2.0 * want, slope=2.0)       # the shipped demand 16.874 -> FEEL x (1 + 2 x 1.35)
    assert hd_knee['share'] == pytest.approx(0.5) and hd_knee['demand'] == pytest.approx(want)
    assert cal.hd_knees({'knee': {'low': hd_knee, 'high': {'share': 7}}}) == {'low': pytest.approx(0.5)}
    assert cal.DEMAND_P99_AMP['erm_strong'] == 1.287 and cal.DEMAND_P99_AMP['hd_low'] == 0.371
    assert cal.phone_factor('057e:2009', 160.0, {'057e:2009': ((160.0, 20.0),)}) == 20.0                # this run's own factor wins
    assert cal.phone_factor('057e:2009', 137.0, {'057e:2009': ((160.0, 20.0),)}) == pytest.approx(17.86)  # a frequency it did not read: the table


def test_the_hd_mapper_takes_the_calibrated_share_per_band():
    import oversteer.seat_shaker_hd as hdm
    base = hdm.feel(120.0, 0.7, [(120.0, 0.1), (200.0, 0.1)], 'low', 6.0, 2.0)
    wide = hdm.feel(120.0, 0.7, [(120.0, 0.1), (200.0, 0.1)], 'low', 6.0, 2.0, 1.0)
    narrow = hdm.feel(120.0, 0.7, [(120.0, 0.1), (200.0, 0.1)], 'low', 6.0, 2.0, 0.5)
    assert wide >= base >= narrow


def test_a_crossover_an_older_calibration_wrote_is_not_the_users():
    from oversteer.model import Model
    model = Model.__new__(Model)
    model.data = {'seat_shaker_crossover': 131}                      # (an older run wrote it into the settings, unmarked)
    cal.store({}, (('a', 'b'), {'crossover': 131, 'crossover_how': 'measured', 'strengths': {}}))
    assert Model.seat_shaker_crossover_source(model) == ('calibration', 131)
    model.data['seat_shaker_crossover'] = 90                         # unmarked, whatever its value: not the user's
    assert Model.seat_shaker_crossover_source(model) == ('calibration', 131)
    model.data.update(seat_shaker_crossover=131, seat_shaker_crossover_user=1)          # set in the GUI: theirs, even if it is the same number
    assert Model.seat_shaker_crossover_source(model) == ('user', 131)


def test_the_traction_target_rises_on_logarithmically_past_the_old_saturation():
    f = ss.slip_target
    assert f(0.5) == 0.0 and f(1.0) == 0.0 and f(1.75) == pytest.approx(0.5) and f(ss.SLIP_BEND) == pytest.approx(1.0)
    assert f(10.0) == pytest.approx(1.5, abs=1e-4)                                   # 10 x the peak: 1.5 x the old saturated level
    eps = 1e-6
    below = (f(ss.SLIP_BEND) - f(ss.SLIP_BEND - eps)) / eps
    above = (f(ss.SLIP_BEND + eps) - f(ss.SLIP_BEND)) / eps
    assert below == pytest.approx(1.0 / 1.5, rel=1e-3) and above == pytest.approx(below, rel=1e-3)      # continuous in slope at the join
    xs = [0.9 + 0.01 * i for i in range(0, 9900)]
    ys = [f(x) for x in xs]
    assert all(b >= a for a, b in zip(ys, ys[1:])) and ys[-1] <= f(ss.SLIP_MAX)       # monotonic, then the safety bound
    assert f(1e6) == f(ss.SLIP_MAX) and f(ss.SLIP_MAX) < 2.0
    assert f(20.0) - f(10.0) == pytest.approx(f(40.0) - f(20.0), rel=0.35)               # about equal steps per doubling out there


def test_the_curve_ends_at_the_device_max_at_the_top_of_the_demand_and_the_bottom_stays_one_to_one():
    top, slope = 6.0, ss.feel_slope(6.0)
    for share in (0.5, 0.75, 1.0):
        base = [ss.feel_curve(x / 100.0, top, slope, share) for x in range(0, 101)]
        wide = [ss.feel_curve(x / 100.0, top, slope, share, 1.4) for x in range(0, 141)]
        at = (1.0 + share * (top - 1.0) - 1.0) / slope
        assert wide == sorted(wide) and wide[-1] == pytest.approx(top)                  # monotonic; the max at the demand's top
        for x in range(0, int(min(at, 1.0) * 100)):
            assert wide[x] == pytest.approx(base[x])                                    # the line below the knee is the same: 1:1
        step = [(b - a) / 0.01 for a, b in zip(wide, wide[1:])]
        assert max(abs(b - a) for a, b in zip(step, step[1:])) < 0.2 * slope + 1e-9 or share == 1.0      # no jump in slope
        assert ss.feel_curve(5.0, top, slope, share, 1.4) == pytest.approx(top)
    assert ss.feel_curve(0.5, top, slope, None, None) == ss.feel_curve(0.5, top, slope)           # no xmax: as before
    assert cal.demand_cap('erm_strong') == pytest.approx(1.476) and cal.demand_cap('hd') == pytest.approx(1.366) and cal.demand_cap('x') == 1.0
    m = ss.ErmMapper()
    assert m.cap == 1.0


def test_the_line_meets_the_top_without_a_corner_and_the_audio_waveform_is_compressed():
    top, slope = 3.0, 4.0                                             # the line reaches the top at amplitude 0.5
    ys = [ss.feel_curve(x / 200.0, top, slope, 1.0) for x in range(0, 201)]
    assert ys == sorted(ys) and max(ys) <= top and ys[-1] > top - 0.05
    steps = [(b - a) * 200.0 for a, b in zip(ys, ys[1:])]
    assert max(abs(b - a) for a, b in zip(steps, steps[1:])) < 0.5 * slope                # no corner
    import oversteer.seat_shaker_audio as audio
    assert audio.demand_curve(0.4) == 0.4 and audio.demand_curve(-0.4) == -0.4
    xs = [0.5 + i * 0.01 for i in range(100)]
    out = [audio.demand_curve(x) for x in xs]
    assert out == sorted(out) and max(out) <= 1.0 + 1e-9 and audio.demand_curve(1.48) == pytest.approx(1.0, abs=0.02)
    assert audio.demand_curve(-1.48) == -audio.demand_curve(1.48)
    from oversteer import seat_shaker_hd as hdm
    assert hdm.lift(0.2, 1.4, None) == pytest.approx(0.8)               # no top: never over full


def test_a_rebind_of_the_controller_under_the_run_starts_it_over_once(tmp_path, monkeypatch):
    import errno
    target = {'name': 'Pad', 'event': '/dev/input/event17', 'imu': '/dev/input/event24', 'ids': (0x054c, 0x05c4, 'aa'), 'key': 'k'}
    monkeypatch.setattr(run, 'LOG', str(tmp_path / 'latest.log'))
    finds = []
    monkeypatch.setattr(run, 'find', lambda *a: finds.append(1) or {'erm': target, 'hd': None})
    monkeypatch.setattr(run, 'shaker_running', lambda: False)
    monkeypatch.setattr(run, 'CHECK_STAMP', str(tmp_path / 'check-passed'))
    monkeypatch.setattr(run, 'REBIND_SETTLE', 0.0)
    _stored_phone(monkeypatch)
    (tmp_path / 'check-passed').write_text('x')
    for fails, code in ((1, 0), (2, 1)):
        opened = []

        def open_rig(found, **_kw):
            opened.append(1)
            if len(opened) <= fails:
                raise OSError(errno.EPIPE, 'Broken pipe')
            return _ExitRig(lambda: None)
        monkeypatch.setattr(run, 'open_rig', open_rig)
        finds.clear()
        got = run.main(['--empty'])
        text = (tmp_path / 'latest.log').read_text()
        assert 're-enumerated under the run' in text
        assert len(opened) == 2 and len(finds) == 2 + 0 or len(finds) >= 2          # the nodes were fetched again, the run started over once
        if code:
            assert got == 1 and 'giving up' in text
    assert run.rebound(OSError(errno.ENODEV, 'x')) and run.rebound(RuntimeError('no motion sensor sent samples')) and not run.rebound(OSError(errno.EACCES, 'x'))


def test_a_share_just_under_one_is_continuous_at_the_knee():
    top, slope = 6.0, ss.feel_slope(6.0)
    at = (0.95 * (top - 1.0)) / slope
    eps = 1e-6
    assert ss.feel_curve(at - eps, top, slope, 0.95) == pytest.approx(ss.feel_curve(at + eps, top, slope, 0.95), abs=1e-4)
    ys = [ss.feel_curve(x / 500.0, top, slope, 0.95) for x in range(0, 501)]
    assert ys == sorted(ys) and ys[-1] == pytest.approx(top)
