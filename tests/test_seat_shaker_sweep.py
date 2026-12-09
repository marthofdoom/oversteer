"""The calibration's Switch sweep and motor pitch read on the phone's accelerometer (414 Hz) over its Nyquist frequency: tones fitted at their true
frequency with the real sample times, the refusal near half the rate and the rate, per-actuator tables, floors and unfeelable marks, and a
motor's spin frequency and settling time. A fake phone, no network, no device."""
import functools
import math

import numpy as np
import pytest

from oversteer import seat_shaker_cal as cal
from oversteer import seat_shaker_calrun as run
from oversteer import seat_shaker_phone as ph

RATE = 414.3
GAIN = {'left': 1.0, 'right': 1.6, 'both': 1.3}              # the seat's response of each way of playing, as a share of the base
LOW = 0.986                                                   # the Switch plays about 1.4 % low


def base_mg(hz):
    """The seat's mg (3-axis RMS) of one actuator at 0.9: a resonance near 178 Hz on a falling slope."""
    return 40.0 + 200.0 * math.exp(-((hz - 178.0) / 25.0) ** 2) + 60.0 * math.exp(-hz / 150.0)


class Seat:
    """hold() in simulated time (it records what is played) and the phone's record of it: regular 414.3 Hz timestamps (+/- 0.01 ms), noise, gravity."""

    def __init__(self, tau=0.2):
        self.now, self.tones, self.motors, self.tau = 10.0, [], [], tau
        self.phone = object()
        self.holds = []

    def hold(self, seconds, strong=0.0, weak=0.0, side=None, pair=None):
        if (strong or weak or side or pair) and seconds > run.MAX_ON:
            raise ValueError("a test signal longer than MAX_ON")
        start = self.now
        self.holds.append((seconds, strong, weak, side, pair))
        if pair:
            left, right = pair
            mode = 'both' if left and right else 'left' if left else 'right'
            self.tones.append((start, start + seconds, (left or right)[0], (left or right)[1], GAIN[mode]))
        elif side:
            self.tones.append((start, start + seconds, side[0], side[1], 1.3))
        if strong or weak:
            self.motors.append((start, start + seconds, 0 if strong else 1, strong or weak))
        self.now = start + seconds
        return start

    def stream(self, until=None, noise=0.004, seed=2):
        rng = np.random.RandomState(seed)
        n = int((self.now + 1.0 - 9.0) * RATE)
        t = 9.0 + np.arange(n) / RATE + rng.normal(0.0, 1e-5, n)
        a = rng.normal(0.0, noise, (n, 3))
        a[:, 2] += 9.81
        for t0, t1, hz, amp, gain in self.tones:
            on = (t >= t0) & (t < t1)
            peak = base_mg(hz) * gain * (amp / 0.9) * (0.7 if gain == GAIN['left'] and amp > 0.95 else 1.0) * cal.G / 1000.0 * math.sqrt(2.0)      # (the left actuator runs out of travel at the top)
            a[on, 2] += peak * np.sin(2.0 * math.pi * hz * LOW * t[on])
        if self.motors:                                              # the pad's motors: first-order pitch toward the drive's, harmonic-rich
            grid = np.arange(9.0, self.now + 1.0, 0.001)
            f, phase, amp = np.zeros(len(grid)), np.zeros(len(grid)), np.zeros(len(grid))
            for k in range(1, len(grid)):
                drive = next(((m, d) for t0, t1, m, d in self.motors if t0 <= grid[k] < t1), None)
                target = 0.0 if drive is None else ((27.0 + 15.0 * (drive[1] - 0.4) / 0.6) if drive[0] == 0 else (33.0 + 23.0 * (drive[1] - 0.5) / 0.5))
                f[k] = f[k - 1] + (target - f[k - 1]) * 0.001 / self.tau
                phase[k] = phase[k - 1] + 2.0 * math.pi * f[k] * 0.001
                amp[k] = 1.0 if drive is not None else amp[k - 1] * 0.97
            ph_t, amp_t = np.interp(t, grid, phase), np.interp(t, grid, amp)
            wave = 0.3 * np.sin(ph_t) + 0.15 * np.sin(2 * ph_t) + 0.09 * np.sin(3 * ph_t)
            a[:, 0] += amp_t * wave * 3.0
        return cal.Stream(t, a, np.zeros((n, 3)))


def phone_of(seat, quiet=(10.0, 12.0)):
    stream = seat.stream()
    return {'rate': RATE, 'stream': stream, 'rest': stream.cut(*quiet), 'noise': cal.noise_of(stream.cut(*quiet))}


@functools.lru_cache(maxsize=1)
def swept():
    seat = Seat()
    seat.hold(2.5)                                                    # (the quiet before)
    out = []
    sweep = run._tone_sweep(seat, [], out.append)
    return seat, sweep, out


def test_the_fit_at_the_true_frequency_recovers_a_tone_over_nyquist_within_five_percent():
    seat = Seat()
    seat.hold(2.0)
    seat.hold(1.5, side=(260.0, 0.9, 0.0, 0.0))
    stream = seat.stream()
    mg = cal.tone(stream.cut(seat.tones[0][0] + 0.3, seat.tones[0][1] - 0.1), 260.0, search=cal.SWEEP_SEARCH, tries=cal.SWEEP_TRIES) / cal.G * 1000.0
    assert mg == pytest.approx(base_mg(260.0) * 1.3, rel=0.05)              # (the tone is 1.4 % low: found inside the scan)
    noise = cal.tone_noise(stream.cut(10.0, 12.0), 260.0, 1.1, search=cal.SWEEP_SEARCH, tries=cal.SWEEP_TRIES)
    assert cal.measurable(mg / 1000.0 * cal.G, noise)


def test_the_sweep_plays_each_actuator_alone_and_both_at_one_amplitude_in_sixth_octaves_to_340_hz():
    seat, sweep, out = swept()
    freqs = sorted({s['hz'] for s in sweep if not s.get('top')})
    assert freqs[0] == pytest.approx(40.0, rel=0.03) and freqs[-1] == pytest.approx(340.0, rel=0.03)
    assert all(b / a > run.SWEEP_NEAR for a, b in zip(freqs, freqs[1:])) and len(freqs) >= 20
    sweep = [s for s in sweep if not s.get('top')]
    assert len(sweep) == 3 * len(freqs) and {s['mode'] for s in sweep} == {'left', 'right', 'both'} and {s['amp'] for s in sweep} == {0.9}
    pairs = [h[4] for h in seat.holds if h[4] and h[4][0 if h[4][0] else 1][1] == 0.9]
    assert sum(1 for l, r in pairs if l and not r) == sum(1 for l, r in pairs if r and not l) == sum(1 for l, r in pairs if l and r) == len(freqs)
    assert all(sec <= run.MAX_ON for sec, *_r in seat.holds[1:]) and sum(sec for sec, *_r in seat.holds) < 180.0      # (a few minutes at most)
    assert all(s['window'][1] - s['window'][0] == pytest.approx(run.MAX_ON - 0.4) for s in sweep)
    assert any('tones played' in l for l in out)


def test_each_side_has_its_table_floors_and_unfeelable_marks_and_the_old_keys_are_both():
    seat, sweep, _out = swept()
    lines = []
    heard = run._sweep_results(sweep, phone_of(seat), lines.append)
    assert set(heard['sides']) == {'left', 'right', 'both'} and heard['limit_hz'] == pytest.approx(RATE / 2.0)
    for key in ('table', 'rows', 'floors', 'unfeelable'):
        assert heard[key] == heard['sides']['both'][key]
    for mode, side in heard['sides'].items():
        for hz, mg, source in side['table']:
            near = abs(hz - RATE / 2.0) < cal.NYQUIST_BAND
            if near:
                assert source == 'nyquist' and mg is None, (mode, hz)
            elif hz < RATE / 2.0:
                assert source in ('acc', 'unseen')
            else:
                assert source in ('acc_alias', 'unseen')
            if source in ('acc', 'acc_alias'):
                assert mg == pytest.approx(base_mg(hz) * GAIN[mode], rel=0.1), (mode, hz, mg)
    over = [(hz, mg, source) for hz, mg, source in heard['sides']['left']['table'] if source == 'acc_alias']
    assert over and any(abs(hz - 260.0) < 15.0 for hz, _m, _s in over)
    assert any(source == 'nyquist' for _h, _m, source in heard['sides']['both']['table'])               # (the old 199-212 Hz points are refused)
    # floors: only over half the rate, delivering 100 mg at 0.9 where the actuator can, FLOOR_MAX and 'unfeelable' where it cannot
    for mode, side in heard['sides'].items():
        for hz, floor, flags in side['floors']:
            assert hz >= RATE / 2.0 and 'phone' in flags and 0.0 < floor <= 0.7
            mg = next(m for h, m, s in side['table'] if h == hz)
            assert ('unfeelable' in flags) == (0.9 * 100.0 / mg > 0.7)
            if 'unfeelable' not in flags:
                assert floor == pytest.approx(0.9 * 100.0 / mg, abs=0.002)
    assert heard['sides']['left']['unfeelable'] and set(heard['sides']['left']['unfeelable']) >= set(heard['sides']['right']['unfeelable'])
    merged = run._merge_floors([[100.0, 0.3, []], [260.0, 0.5, ['aliased']]], heard['floors'], heard['limit_hz'])
    assert merged[0] == [100.0, 0.3, []] and not any(r[0] == 260.0 for r in merged if heard['floors'] and any(abs(r[0] / m[0] - 1.0) < 0.03 for m in heard['floors']))
    assert any('Not felt even' in l for l in lines)


def test_a_tone_under_the_phones_noise_is_unseen():
    seat = Seat()
    seat.hold(2.5)
    seat.hold(1.5, pair=((120.0, 0.004, 0.0, 0.0), (120.0, 0.004, 0.0, 0.0)))
    sweep = [{'hz': 120.0, 'mode': 'both', 'amp': 0.004, 'window': (seat.tones[0][0] + 0.3, seat.tones[0][1] - 0.1)}]
    heard = run._sweep_results(sweep, phone_of(seat), lambda line: None)
    assert heard['table'][0][2] == 'unseen' and heard['table'][0][1] is None


# -- a motor's pitch --

@pytest.mark.parametrize('hz', (27.0, 33.0, 42.0, 56.0))
def test_the_spin_frequency_comes_from_the_phones_accelerometer_with_harmonics_in_range(hz):
    drive = 0.5 + 0.5 * (hz - 33.0) / 23.0 if hz >= 33.0 else None
    seat = Seat(tau=0.002)
    seat.hold(0.3)
    start = seat.now
    seat.motors.append((start, start + 0.8, 0 if hz < 33.0 else 1, (0.4 + 0.6 * (hz - 27.0) / 15.0) if hz < 33.0 else drive))
    seat.now += 0.8
    got, height = cal.spin_hz(seat.stream().cut(start + 0.3, start + 0.8))
    assert got == pytest.approx(hz, rel=0.05) and height > cal.SNR_MIN
    assert cal.spin_hz(Seat().stream().cut(10.0, 10.5)) == (None, None)


def test_a_motors_pitch_step_gives_its_settling_time_from_the_phone_in_frames_of_50_ms():
    for index in (0, 1):
        seat = Seat(tau=0.2)
        seat.hold(0.5)
        run._pitch_step(seat, index, lambda line: None)
        # (_pitch_step sets rig.pitch_steps; the hold record is the drive)
        low, high = run.PITCH_STEPS[index]
        got = run._pitch_results(seat, phone_of(seat, quiet=(9.5, 10.4)), lambda line: None)[index]
        # first order with tau 0.2: to within 10 % of the end takes about 0.2 to 0.35 s on these steps
        assert got['pitch_settle']['up'] is not None and 0.05 <= got['pitch_settle']['up'] <= 0.7, got
        assert got['pitch_settle']['down'] is not None and 0.05 <= got['pitch_settle']['down'] <= 0.8, got
        assert got['pitch_settle_s'] == max(got['pitch_settle'].values())
        assert [h[1] or h[2] for h in seat.holds if h[1] or h[2]] == [low, high, low] and cal.PITCH_FRAME_S == 0.05


def test_the_pitch_settles_when_it_stays_within_ten_percent_of_its_end():
    track = [(t, 56.0 - 14.0 * math.exp(-(t - 1.0) / 0.3)) for t in np.arange(0.5, 1.0, 0.05)] + [(1.0 + k * 0.05, 42.0 + 14.0 * (1.0 - math.exp(-k * 0.05 / 0.3))) for k in range(0, 24)]
    assert cal.pitch_settle(track, 1.0) == pytest.approx(0.3 * math.log(14.0 / 5.6), abs=0.1)
    assert cal.pitch_settle([(t, 50.0) for t in np.arange(0.0, 2.0, 0.05)], 1.0) == 0.0
    assert cal.pitch_settle([(t, 30.0) for t in np.arange(0.5, 1.0, 0.05)] + [(1.0, 40.0), (1.05, 40.0), (1.1, 40.0), (1.15, 60.0), (1.2, 40.0), (1.25, 60.0), (1.3, 40.0)], 1.0) is None
    assert cal.pitch_settle(track[:12], 1.0) is None


def test_the_top_of_the_ladder_is_checked_per_side_at_the_ladder_frequencies_and_the_resonance_and_260():
    seat, sweep, _out = swept()
    tops = [i for i in sweep if i.get('top')]
    assert tops and {i['amp'] for i in tops} == {1.0}                         # (AMP_CEILING: never above)
    hzs = {i['hz'] for i in tops}
    assert any(abs(h / 178.0 - 1.0) < 0.03 for h in hzs) and any(abs(h / 260.0 - 1.0) < 0.04 for h in hzs) and any(abs(h / 100.0 - 1.0) < 0.03 for h in hzs)
    assert all(sec <= run.MAX_ON for sec, *_r in seat.holds[1:]) and sum(sec for sec, *_r in seat.holds) < 240.0
    heard = run._sweep_results(sweep, phone_of(seat), lambda line: None)
    left, right = heard['sides']['left']['limits'], heard['sides']['right']['limits']
    assert [r[0] for r in left] == sorted(hzs)
    seen = [r for r in left if r[3]]
    assert seen and all(r[2] == 1.0 and r[1] == 0.7 for r in seen)            # (not linear from 1.0: the limit is LIMIT_MARGIN of that)
    assert all(r[2] is None and r[1] is None for r in right if r[3]) and any(r[3] for r in right)
    assert heard['limits'] == heard['sides']['both']['limits'] and all(r[2] is None for r in heard['limits'] if r[3])
    assert run.HD_AMPS[-1] == 1.0


# -- review fixes --

def runs_of(holds):
    """[(drive seconds, the rest after it)] of consecutive driven holds from a Seat's record."""
    out, on, rest = [], 0.0, 0.0
    for seconds, strong, weak, side, pair in holds:
        if strong or weak or side or pair:
            if rest:
                out.append((on, rest))
                on, rest = 0.0, 0.0
            on += seconds
        else:
            rest += seconds
    if on:
        out.append((on, rest))
    return out


def test_a_pitch_step_is_one_run_of_drive_under_max_on_followed_by_as_long_a_rest():
    seat = Seat(tau=0.1)
    seat.hold(0.5)
    run._pitch_step(seat, 0, lambda line: None)
    drive = runs_of(seat.holds[1:])
    assert len(drive) == 1 and drive[0][0] <= run.MAX_ON + 1e-9 and drive[0][1] >= drive[0][0] - 1e-9
    assert sum(run.PITCH_SEGMENTS) <= run.MAX_ON and cal.PITCH_WINDOW_S == 0.25
    seat2, sweep, _out = swept()
    assert all(sec <= run.MAX_ON for sec, *_r in seat2.holds[1:])


def test_the_top_tone_is_hd_on_long_and_skipped_where_the_ladder_found_an_onset():
    seat = Seat()
    seat.hold(2.5)
    sweep = run._tone_sweep(seat, [[99.0, 0.7, 0.9], [126.0, None, None]], lambda line: None)
    top = [i for i in sweep if i.get('top')]
    assert top and all(i['window'][1] - i['window'][0] == pytest.approx(run.HD_ON - sum(run.TOP_READ)) for i in top)
    assert not any(abs(i['hz'] / 99.0 - 1.0) < 0.04 for i in top) and any(abs(i['hz'] / 126.0 - 1.0) < 0.04 for i in top)
    assert any(abs(i['hz'] / 99.0 - 1.0) < 0.04 for i in sweep if not i.get('top'))            # (its 0.9 tone is still played)
    assert [h[0] for h in seat.holds if h[4] and h[4][0 if h[4][0] else 1][1] == 1.0] == [run.HD_ON] * len(top)


def test_the_top_checks_limits_reach_the_mapper_per_side_and_the_lowest_over_the_sides_for_both():
    item = {'limits': [[100.0, None], [200.0, 0.8]],
            'sweep_sides': {'left': {'limits': [[252.0, 0.7, 1.0, [100.0, 80.0]], [160.0, None, None, [90.0, 100.0]]]},
                            'right': {'limits': [[252.0, None, None, None], [160.0, 0.7, 1.0, [100.0, 80.0]]]},
                            'both': {'limits': [[252.0, 0.7, 1.0, [100.0, 80.0]]]}}}
    both = dict(cal.hd_limits(item))
    assert both[252.0] == 0.7 and both[160.0] == 0.7 and both[200.0] == 0.8
    assert dict(cal.hd_limits(item, 'left')).get(160.0, 1.0) == 1.0 and dict(cal.hd_limits(item, 'right'))[160.0] == 0.7
    assert 252.0 not in dict(cal.hd_limits(item, 'right'))
    assert cal.hd_limits({'limits': [[100.0, None], [200.0, 0.8]]}) == ((100.0, 1.0), (200.0, 0.8))        # (an older file)
    assert cal.hd_limits({'sweep_sides': {'both': {'limits': [[100.0, None, None, None]]}}}) == () and cal.hd_limits(None) == ()
    assert cal.hd_limits({'sweep_sides': 'x'}) == ()


def test_the_motors_speed_table_ignores_a_table_that_falls_with_the_magnitude():
    steps = lambda hzs: {'strong': {'steps': [{'m': 0.1 * (i + 1), 'hz': hz} for i, hz in enumerate(hzs)]}}
    assert cal.erm_speeds({'motors': steps([20.0, 27.0, 33.0, 40.0])}) == ((0.1, 20.0), (0.2, 27.0), (0.30000000000000004, 33.0), (0.4, 40.0))
    assert cal.erm_speeds({'motors': steps([20.0, 180.0, 33.0, 40.0])}) is None                # (a folded controller reading among the phone's)
    assert cal.erm_speeds({'motors': steps([20.0])}) is None


def test_tones_the_phone_would_refuse_are_not_played_and_the_fit_is_within_two_percent_at_340_hz():
    free = run._sweep_frequencies()
    kept = run._sweep_frequencies(RATE)
    assert set(kept) < set(free) and all(not ph.tone_line(f, RATE)[1] for f in kept) and all(ph.tone_line(f, RATE)[1] for f in set(free) - set(kept))
    seat = Seat()
    seat.hold(2.5)
    sweep = run._tone_sweep(seat, [], lambda line: None, RATE)
    assert not any(ph.tone_line(i['hz'], RATE)[1] for i in sweep)
    # the fit's frequency scan: a tone anywhere in the 1.4 %-low band reads within 2 %, at the top of the range
    for offset in (0.972, 0.980, 0.986, 0.991, 1.0, 1.012, 1.025):
        t = 10.0 + np.arange(int(2.0 * RATE)) / RATE
        a = np.random.RandomState(1).normal(0.0, 0.004, (len(t), 3))
        a[:, 2] += 9.81 + 100.0 * cal.G / 1000.0 * math.sqrt(2.0) * np.sin(2.0 * math.pi * 340.0 * offset * t)
        got = cal.tone(cal.Stream(t, a, np.zeros((len(t), 3))).cut(10.3, 11.4), 340.0, search=cal.SWEEP_SEARCH, tries=cal.SWEEP_TRIES) / cal.G * 1000.0
        assert got == pytest.approx(100.0, rel=0.02), offset


def test_the_outputs_are_silenced_where_the_sweep_or_the_pitch_step_raises():
    class Pad:
        def __init__(self):
            self.calls = []

        def set(self, strong, weak, now):
            self.calls.append((strong, weak))
            if len(self.calls) == getattr(self, 'boom_at', -1):
                raise OSError(19, 'No such device')

        def close(self):
            pass

    class Hd:
        def __init__(self):
            self.calls = []

        def set(self, left, right, now):
            self.calls.append((left, right))
            if len(self.calls) == 40:
                raise RuntimeError("the relay ended")

        def close(self, wait=False):
            pass
    rig = run.Rig(Pad(), Hd(), {})
    with pytest.raises(RuntimeError):
        run._tone_sweep(rig, [], lambda line: None)
    assert rig.hd.calls[-1] == (None, None)                                   # (silence went out on the way out)
    rig.erm.boom_at = len(rig.erm.calls) + 30
    with pytest.raises(OSError):
        run._pitch_step(rig, 0, lambda line: None)
    assert rig.erm.calls[-1] == (0.0, 0.0)


def test_a_whole_calibration_run_with_the_phone_merges_the_sweep_the_pitch_and_the_spin_into_the_results():
    from tests.test_seat_shaker_cal import FakeRig
    from tests.test_seat_shaker_phone import FakePhone, phone_record
    rig = FakeRig(top_hz=(40.0, 56.0))
    rig.models = {'erm': '054c:05c4', 'hd': '057e:2009'}
    rig.phone = ph.Phone('http://192.168.1.20:8080', opener=FakePhone(lambda: phone_record(rig.stream('erm'), offset=rig.stream('erm').t[0] + 2.0)),
                         out=lambda line: None)
    lines = []
    results, _pair, _notes = run.run(rig, out=lines.append)
    hd = results['hd']
    assert set(hd['sweep_sides']) == {'left', 'right', 'both'} and hd['sweep_response'] == hd['sweep_sides']['both']['response']
    assert hd['sweep_response_amp'] == 0.9 and hd['sweep_limit_hz'] == pytest.approx(rig.phone.measured_rate() / 2.0, rel=0.02)
    assert any(r[2] in ('acc', 'acc_alias') for r in hd['sweep_response'])
    assert 'limits' in hd['sweep_sides']['both'] and hd['limits'] and 'floors' in hd and set(hd['floors']) == {'low', 'high'}
    assert any(l.startswith('  response both ') for l in lines) and any('pitch step' in l and 'played' in l for l in lines)
    strong = results['erm']['motors']['strong']
    assert 'pitch_settle' in strong and 'pitch_settle_s' in strong and set(strong['pitch_settle']) == {'up', 'down'}
    steps = [st for st in strong['steps'] if st.get('m') is not None]
    spun = [st for st in steps if st.get('hz')]
    assert any('spin on the phone' in l for l in lines) and spun
    assert [h for h in rig.holds if sum(1 for x in h[1:3] if x) > 1] == []                    # (one motor at a time)


def test_no_top_tone_is_played_where_the_sweeps_own_amplitude_is_held_under_a_cleared_ladder_limit():
    # the ladder plays cleared frequencies (rates 250 and 200 Hz): onsets at 110.7, 137.5, 160, 212, 263.3, not at the nominal ones
    limits = [[41.0, None, None], [63.0, None, None], [80.0, None, None], [110.7, 0.63, 0.9], [137.5, 0.63, 0.9], [160.0, 0.63, 0.9], [212.0, 0.63, 0.9],
              [263.3, 0.63, 0.9], [320.0, None, None]]
    seat = Seat()
    seat.hold(2.5)
    sweep = run._tone_sweep(seat, limits, lambda line: None, 414.0)
    top = {round(i['hz']) for i in sweep if i.get('top')}
    for hz in (99.3, 126.1, 178.3, 252.2):
        assert not any(abs(t / hz - 1.0) < 0.01 for t in top), (hz, top)
    assert top                                                                 # (the others still are)
    assert not any(i['amp'] == 0.9 for i in sweep if i.get('top'))


def test_the_tops_expected_ratio_is_of_the_encoded_amplitudes(monkeypatch):
    assert run._encoded(1.0) == pytest.approx(0.981) and run._encoded(0.9) == pytest.approx(0.9, abs=0.01)
    base = {'hz': 99.0, 'mode': 'both', 'amp': 0.9, 'window': (0, 1)}
    top = {'hz': 99.0, 'mode': 'both', 'amp': 1.0, 'top': True, 'window': (0, 1)}
    for ratio, onset in ((1.09, None), (0.99, None), (0.97, 1.0), (0.5, 1.0)):      # (0.99 of the line: linear on the encoded steps, a sag on the nominal ones)
        monkeypatch.setattr(run, '_read_tone', lambda item, phone, ratio=ratio: ((100.0 if not item.get('top') else 100.0 * ratio), 30.0, None))
        assert run._sweep_limits([base, top], 'both', {}, lambda line: None)[0][2] == onset, ratio


def test_a_malformed_sweep_part_leaves_the_ladders_limits():
    ladder = [[100.0, None], [200.0, 0.8]]
    assert cal.hd_limits({'limits': ladder, 'sweep_sides': {'both': {'limits': [['x']]}}}) == ((100.0, 1.0), (200.0, 0.8))
    assert cal.hd_limits({'limits': ladder, 'sweep_sides': {'both': 5}}) == ((100.0, 1.0), (200.0, 0.8))
    assert cal.hd_limits({'limits': ladder, 'sweep_sides': 'x'}) == ((100.0, 1.0), (200.0, 0.8))
