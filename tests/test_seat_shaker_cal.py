"""The seat shaker's calibration from its controllers' motion sensors: the analysis on synthetic sensor streams
(folded frequencies, noise, a missing sensor), the whole run on a simulated chair, the stored file, what the live path
takes from it (starts, response curves, floors, the clunk's route, the crossover's default), the protection against
sustained high output, and the wear watch. No device: a simulated rig and pipes."""
import math
import os
import struct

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
    assert cal.clear_frequency(63.0, [250.0, 200.0]) == 63.0          # already clear: not moved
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


def test_erm_motor_finds_the_start_and_a_rising_curve():
    noise = {'own': {'a': 0.02, 'a_max': 0.025, 'g': 0.1, 'g_max': 0.12}, 'far': None}
    quiet, loud = 0.021, lambda m: 0.02 + 3.0 * (m - 0.2) ** 2
    steps = [{'m': m, 'own': quiet if m < 0.35 else loud(m), 'own_g': 0.1, 'far': None, 'hz': None} for m in
             (0.1, 0.2, 0.3, 0.325, 0.35, 0.375, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0)]
    steps[1]['own'] = 0.2                                             # a knock at 0.2: not the start (0.3 is quiet again)
    motor = cal.erm_motor(steps, noise)
    assert motor['start'] == 0.35
    curve = motor['curve']
    assert curve[0][0] == 0.35 and curve[-1][0] == 1.0 and all(a[1] <= b[1] for a, b in zip(curve, curve[1:]))
    assert curve[-1][1] == pytest.approx(cal.above(loud(1.0), 0.02))  # the noise's power is taken off
    # the gyro alone shows it too (a rotor rocks the pad): 0.3 becomes the start
    steps[1]['own'] = quiet
    steps[2]['own_g'] = steps[3]['own_g'] = 0.5
    assert cal.erm_motor(steps, noise)['start'] == 0.3
    never = cal.erm_motor([dict(s, own=quiet, own_g=0.1) for s in steps], noise)
    assert never['start'] is None and never['curve'] is None
    # no sensor of its own: the other controller's
    far = cal.erm_motor([dict(s, far=s['own'], own=None, own_g=None) for s in steps[3:]], {'own': None, 'far': noise['own']})
    assert far['start'] == 0.35 and far['sensor'] == 'far' and far['curve'][0][0] == 0.35


def test_hd_point_fits_the_ladder_and_says_from_where_it_shows():
    ladder = [(a, {'hd': 0.002 if a < 0.2 else 0.5 * a, 'erm': 0.001}) for a in (0.1, 0.2, 0.4, 0.7, 1.0)]
    point = cal.hd_point(ladder, {'hd': 0.002, 'erm': 0.002})
    assert point['gain']['hd'] == pytest.approx(0.5) and point['gain']['erm'] is None
    assert point['seen_from'] == 0.2
    assert point['detect']['hd'] == pytest.approx(cal.TONE_DETECT * 0.002 / 0.5) and point['detect']['erm'] is None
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
    assert low[160.0] == (pytest.approx(0.06), ['aliased'])           # under the shipped 0.5: taken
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

    def point(gain):
        return {'gain': {'hd': gain, 'erm': 0.3 * gain}}
    rows = [(41.0, point(0.05)), (50.0, point(0.1)), (63.0, point(0.2)), (80.0, point(0.4)), (88.0, point(1.0)), (160.0, point(4.0))]
    pair = cal.pair_result({'erm': 0.5, 'hd': 0.15}, 30.0, rows, rates)       # (the Switch over the pad: twice its gain)
    assert [r[1] for r in pair['ratios']] == pytest.approx([0.1, 0.2, 0.4, 0.8, 2.0, 8.0])
    assert pair['crossover_how'] == 'measured' and 80 < pair['crossover'] < 88
    assert pair['strengths'] == {'erm': 100, 'hd': 25, 'ratio': 4.0}  # the Switch is 4 x the pad above it: turned down
    assert pair['flags'] == []
    weak = cal.pair_result({'erm': 1.5, 'hd': 0.45}, 30.0, rows, rates)          # a pad the Switch only reaches near its resonance
    assert 88 < weak['crossover'] <= 160 and weak['flags'] == ['crossover from folded views: an upper bound']
    never = cal.pair_result({'erm': 50.0, 'hd': 15.0}, 30.0, rows, rates)
    assert never['crossover'] == 200 and never['crossover_how'] == 'high'
    assert never['strengths']['hd'] == 100 and never['strengths']['erm'] == cal.STRENGTH_MIN
    assert any('strength held' in f for f in never['flags'])
    one = cal.pair_result({'erm': 0.5, 'hd': None}, 30.0, rows, rates)
    assert one['flags'][0] == 'one sensor only: it favours the controller it sits on'
    assert cal.pair_result({'erm': None, 'hd': None}, None, rows, rates)['crossover'] is None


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

    def __init__(self, erm=True, hd_out=True, sensors=('erm', 'hd'), rates=None, noise=0.01, stall=(0.33, 0.22),
                 tau=(0.08, 0.04), full=(1.0, 3.0), top_hz=(40.0, 170.0), through=0.3, lowpass=None, seed=3):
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

    def hold(self, seconds, strong=0.0, weak=0.0, side=None):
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
                    a[:, 2] += (amp * self.lra(hz) * (1.0 if sensor == 'hd' else self.through) * self._seen(sensor, hz)
                                * np.sin(2.0 * math.pi * hz * t))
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
    assert sum(s for s, *_rest in rig.holds) < 150.0                  # two and a half minutes at most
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
    assert motors['strong']['start'] == 0.35 and motors['weak']['start'] == 0.225      # the stalls (0.33, 0.22) on the sweep's grid
    for name, i in (('strong', 0), ('weak', 1)):
        motor = motors[name]
        curve = ss.clean_curve(motor['curve'])
        assert curve[0][0] == motor['start'] and curve[-1][0] == 1.0
        assert curve[-1][1] == pytest.approx(rig.full[i], rel=0.1)
        assert motor['full']['hz'] == pytest.approx(rig.top_hz[i], abs=3.0)             # 170 Hz: over both sensors' Nyquist, told from the two
        assert motor['rise_63'] == pytest.approx(1.58 * rig.tau[i], abs=0.05)       # (63 % of the vibration: 79 % of the speed)
        assert len(motor['repeat']) == 2 and cal._spread(motor['repeat']) < 0.05
        # through the curve the delivered vibration follows the amplitude in equal steps
        size = lambda m: rig.full[i] * ((m - 0.5 * rig.stall[i]) / (1.0 - 0.5 * rig.stall[i])) ** 2
        got = [size(ss.curve_magnitude(curve, x)) for x in (0.0, 0.25, 0.5, 0.75, 1.0)]
        steps = np.diff(got)
        assert steps.min() > 0 and steps.max() / steps.min() < 1.5
        plain = np.diff([size(motor['start'] + (1.0 - motor['start']) * x) for x in (0.0, 0.25, 0.5, 0.75, 1.0)])
        assert plain.max() / plain.min() > 2.0                        # (as equal steps of magnitude it does not)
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
    reference = rig.full[0] * ((0.35 - 0.165) / (1.0 - 0.165)) ** 2   # the strong motor at its start
    for hz in in_band:                                                # the amplitude that delivers what the pad does at its start
        assert low[hz] == pytest.approx(min(reference / (rig.lra(hz) / math.sqrt(2.0)), hd.FLOOR_MAX), rel=0.25), hz
    for hz, c in item['coupling']:
        if c is not None and hz > 60.0:
            assert c == pytest.approx(rig.through, rel=0.25)
    # the crossover: where the Switch at full delivers the pad's full (the model's own crossing, 147 Hz)
    assert pair['crossover_how'] == 'measured' and pair['crossover'] == pytest.approx(147, abs=10)
    assert 'crossover from folded views: an upper bound' in pair['flags']
    assert pair['strengths']['hd'] == 100 and 40 < pair['strengths']['erm'] < 90


def test_a_sensors_own_filter_never_raises_a_floor_over_the_shipped_one():
    plain = run.run(FakeRig(), out=lambda line: None)[0]['hd']
    filtered = run.run(FakeRig(lowpass={'erm': 60.0, 'hd': 50.0}), out=lambda line: None)[0]['hd']
    for band in ('low', 'high'):
        notes = dict(map(tuple, filtered['floor_notes'][band]))
        for (hz, a), (_hz, b) in zip(filtered['floors'][band], plain['floors'][band]):
            if hz > 125.0:
                assert a <= max(b, hd.feel_floor(hz, band=band)) + 1e-9 and ('aliased' in notes.get(hz, ()) or 'unseen' in notes.get(hz, ()))


def test_run_with_noise_a_missing_sensor_or_one_output():
    noisy = run.run(FakeRig(noise=0.06), out=lambda line: None)[0]
    assert 0.35 <= noisy['erm']['motors']['strong']['start'] <= 0.45  # the smallest steps drown: the start is found later, never earlier
    only_far = run.run(FakeRig(sensors=('hd',)), out=lambda line: None)
    strong = only_far[0]['erm']['motors']['strong']
    assert strong['sensor'] == 'far' and 0.35 <= strong['start'] <= 0.5 and strong['curve']
    assert only_far[1]['crossover'] is not None
    only_own = run.run(FakeRig(sensors=('erm',)), out=lambda line: None)
    assert only_own[0]['erm']['motors']['strong']['start'] == 0.35 and only_own[0]['hd']['floors']['low']
    pad_only = run.run(FakeRig(hd_out=False), out=lambda line: None)
    assert set(pad_only[0]) == {'erm'} and pad_only[1] is None
    hd_only = run.run(FakeRig(erm=False), out=lambda line: None)
    assert set(hd_only[0]) == {'hd'} and hd_only[1] is None
    assert all('detect' in flags for _hz, flags in hd_only[0]['hd']['floor_notes']['low'] if 'unseen' not in flags)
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
    assert "too short for the pad's motor" in text and "Strong motor: starts at 0.350" in text and "Note: a note" in text


def test_report_reads(chair):
    _rig, (results, pair, notes) = chair
    lines = []
    run.report(results, pair, notes, lines.append)
    text = '\n'.join(lines)
    for part in ("Strong motor: starts at 0.350", "Weak motor: starts at 0.225", "Gear-change clunk", "Switch low band floors",
                 "Crossover: ", "Strengths: pad "):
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
    assert cal.take_pending() == {'date': item['date'], 'crossover': 112, 'strengths': {key: 100, hd_key: 40}}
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
    assert ss.curve_magnitude(curve, (0.5 - 0.04) / 0.96) == pytest.approx(0.8)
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
    assert measured[1] == pytest.approx(0.2 + 0.8 * 0.4) and measured[0] == shipped[0]   # the frequency is not calibrated
    assert hd.HdMapper(compensate=True, floors={'low': [[80.0, 0.9]]}).bands(parts) == (shipped, shipped)   # out of range: ignored
    assert hd.HdMapper(compensate=False, floors={'low': [[80.0, 0.2]]}).bands(parts)[0][1] == pytest.approx(0.4)
    assert hd.clean_floors(None) == {} and hd.clean_floors({'low': 'x'}) == {} and hd.clean_floors({'low': [[80.0, 0.2], [80.0, 0.3]]}) == {}
    assert hd.amp_step(5.0) == 100 and hd.AMPLITUDES[-1] == 1003      # the documented ceiling: no step past 1.003 exists


# -- protection --

def test_duty_guard_leaves_events_alone_and_holds_only_a_sustained_high_level():
    guard = ss.DutyGuard()
    dt = 0.01
    # ten minutes of ordinary playing: the engine at 0.6 with a full clunk or lock-up of a second every ten
    for i in range(60000):
        level = 1.0 if i % 1000 < 100 else 0.6
        assert guard.feed(level, dt) == level
    assert guard.held == 0 and guard.heat < guard.limit * (1.0 - guard.BAND)
    # held at full (a jammed limiter, a wheel spinning on a jack): nothing for half a minute, then down slowly
    guard, out = ss.DutyGuard(), []
    for i in range(30000):
        out.append(guard.feed(1.0, dt))
    first = next(i for i, v in enumerate(out) if v < 1.0) * dt
    assert 30.0 < first < 37.0
    assert all(a >= b - 1e-12 for a, b in zip(out, out[1:]))          # no step, no chatter
    assert out[-1] == pytest.approx(math.sqrt(guard.limit), abs=0.03) and guard.heat <= guard.limit + 1e-9
    assert min(out) >= math.sqrt(guard.limit) - 1e-9                  # never under 0.87: a motor is never taken under its start
    assert guard.engaged and guard.held > 0
    # a quiet level passes while it is hot, and it lets go again
    assert guard.feed(0.8, dt) == 0.8 and not guard.engaged
    for _ in range(9000):
        guard.feed(0.3, dt)
    assert guard.ceiling() == 1.0 and guard.feed(1.0, dt) == 1.0


def test_guard_side_scales_both_bands_of_the_actuators():
    guard = ss.DutyGuard(limit=hd.DUTY_LIMIT)
    side = (160.0, 0.8, 320.0, 0.6)
    assert sp.guard_side(guard, side, 0.01) == side and sp.guard_side(guard, None, 0.01) is None
    for _ in range(20000):
        out = sp.guard_side(guard, side, 0.01)                        # both bands at a level of 1.0, held
    assert out[0] == 160.0 and out[2] == 320.0
    assert math.hypot(out[1], out[3]) == pytest.approx(math.sqrt(hd.DUTY_LIMIT), abs=0.03)
    assert out[1] / out[3] == pytest.approx(0.8 / 0.6)
    assert sp.guard_side(guard, (160.0, 0.5, 320.0, 0.0), 0.01) == (160.0, 0.5, 320.0, 0.0)


def test_protection_engages_on_a_held_limiter_and_not_on_a_lap():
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
    abuse = drive(lambda t: frame(rpm=7000, max_rpm=7000, throttle=1.0, gear=1, speed=3.0, slip_ratio=(0, 0, 3.0, 3.0),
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
                            set_seat_shaker_crossover=lambda hz: state.update(crossover=hz))
    monkeypatch.setattr(sp, 'pad_ids', lambda *a, **kw: {'DS4': (0x054c, 0x05c4, 'aa'), 'Other': (0x045e, 0x028e, None)})
    monkeypatch.setattr(sp, 'node_ids', lambda path, *a: (0x057e, 0x2009, 'bb'))
    monkeypatch.setattr(hd, 'hd_candidates', lambda *a, **kw: [{'name': 'Pro', 'event': '/dev/input/event264', 'hidraw': '/dev/hidraw22', 'raw': True}])
    g = SimpleNamespace(model=model)
    gui.Gui.apply_shaker_calibration(g)
    assert state == {'outputs': ('pad:DS4', 'hd'), 'strengths': {}, 'crossover': None}       # nothing stored: nothing set
    cal.store({pad_key: _entry()}, ((pad_key, hd_key), {'crossover': 112, 'crossover_how': 'measured',
                                                         'strengths': {'erm': 60, 'hd': 100, 'ratio': 0.6}}))
    gui.Gui.apply_shaker_calibration(g)
    assert state['strengths'] == {'pad:DS4': 60, 'hd': 100} and state['crossover'] == 112
    state.update(crossover=90, strengths={'pad:DS4': 80})             # the user's own change afterwards
    gui.Gui.apply_shaker_calibration(g)
    assert state['crossover'] == 90 and state['strengths'] == {'pad:DS4': 80}                # not set again


def test_the_crossovers_default_is_the_measured_one_until_it_is_set():
    from oversteer.model import Model
    model = Model.__new__(Model)
    model.data = {}
    assert Model.get_seat_shaker_crossover(model) == 80
    cal.store({}, (('a', 'b'), {'crossover': 131, 'crossover_how': 'measured', 'strengths': {}}))
    assert Model.get_seat_shaker_crossover(model) == 131
    model.data['seat_shaker_crossover'] = 95                          # the user's setting comes first
    assert Model.get_seat_shaker_crossover(model) == 95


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
    assert spawned[0][-3:] == ['--pad', 'DS4', '--no-hd']                        # the ticked outputs, and only those
    assert gui.Gui.seat_shaker_calibration_poll(g) is None                       # running
    proc.code = 0
    assert gui.Gui.seat_shaker_calibration_poll(g) == (0, "Strong motor: starts at 0.350\nCrossover: 112 Hz")
    assert calls == [False, True] and g._shaker_cal is None                      # and the shaker is applied again, on


def test_protection_is_said_once_when_it_holds_and_once_when_it_lets_go(caplog):
    import logging
    guard, logged = ss.DutyGuard(), {}
    with caplog.at_level(logging.INFO):
        for _ in range(8000):
            guard.feed(1.0, 0.01)
            logged = sp._guard_log(logged, ('pad:DS4', 0), guard)
        assert [r.levelname for r in caplog.records] == ['WARNING'] and 'protection holds' in caplog.text
        for _ in range(12000):
            guard.feed(0.2, 0.01)
            logged = sp._guard_log(logged, ('pad:DS4', 0), guard)
    assert [r.levelname for r in caplog.records] == ['WARNING', 'INFO'] and 'protection released' in caplog.text
