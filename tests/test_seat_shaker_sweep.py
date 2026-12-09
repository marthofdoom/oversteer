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
