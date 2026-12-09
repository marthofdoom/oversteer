"""The ERM motors' dynamic model, its inverse and the calibration's learning step (seat_shaker_erm, seat_shaker_calrun.erm_model_step): synthetic
motors, no device, no phone."""
import itertools
import math

import numpy as np
import pytest

from oversteer import seat_shaker_cal as cal
from oversteer import seat_shaker_calrun as run
from oversteer import seat_shaker_erm as erm
from oversteer import seat_shaker_phone as ph
from tests.test_seat_shaker_phone import FakePhone, phone_record

G_STRONG = [(0.4, 0.643), (0.6, 0.76), (0.8, 0.88), (1.0, 1.0)]
G_WEAK = [(0.75, 0.8), (0.9, 0.92), (1.0, 1.0)]
STRONG = dict(tau_up=0.11, tau_down=0.08, g=G_STRONG, floor=0.4, delay=0.06, c=3.0)
WEAK = dict(tau_up=0.09, tau_down=0.07, g=G_WEAK, floor=0.75, delay=0.06, c=2.0)


def model(**kw):
    return erm.ErmModel(**kw)


def test_the_fit_recovers_the_taus_the_delay_and_the_full_vibration_from_noisy_steps():
    truth = model(**STRONG)
    rng = np.random.RandomState(4)
    sequences = []
    for k, holds in enumerate(run._erm_sequences(0, 0.4)):
        t0 = 10.0 + 8.0 * k
        log, t = [], t0
        for u, s in holds:
            log.append((t, u))
            t += s
        log.append((t, 0.0))
        end = t + sum(s for _u, s in holds)
        # the envelope the phone would give: per 50 ms frame, the truth's, delayed, with 3 % noise
        frames = np.arange(t0 - 0.1, end, erm.FRAME_S) + erm.FRAME_S / 2.0
        w = erm._speeds(truth, log, frames, truth.tau_up, truth.tau_down, truth.delay)
        sequences.append({'holds': log, 'frames': (frames, truth.c * w * w * (1.0 + 0.03 * rng.randn(len(frames))))})
    got = erm.fit_steps(sequences, model(tau_up=0.1, tau_down=0.1, g=G_STRONG, floor=0.4))
    assert got.tau_up == pytest.approx(truth.tau_up, rel=0.1) and got.tau_down == pytest.approx(truth.tau_down, rel=0.1)
    assert got.delay == pytest.approx(truth.delay, abs=0.02) and got.c == pytest.approx(truth.c, rel=0.1)
    assert got.fit['rms'] < 0.1
    assert erm.fit_steps([], truth) is None


def test_the_model_steps_up_and_down_with_its_own_time_constants_and_stalls_under_the_floor():
    m = model(**STRONG)
    assert m.speed(0.3) == 0.0 and m.speed(1.0) == 1.0 and m.speed(0.4) == pytest.approx(0.643)
    assert m.drive(m.speed(0.7)) == pytest.approx(0.7, abs=1e-6)
    w = m.step(0.0, 1.0, m.tau_up)
    assert w == pytest.approx(1.0 - math.exp(-1.0))
    assert m.step(1.0, 0.0, m.tau_down) == pytest.approx(math.exp(-1.0))
    assert m.step(0.5, 0.2, 0.05) < 0.5                  # (under the floor it coasts)


@pytest.mark.parametrize('rate', (2.0, 4.0, 8.0, 12.0, 25.0))
def test_the_weak_motor_is_never_asked_between_zero_and_its_floor(rate):
    m = model(**WEAK)
    drive = erm.plan(m, erm.rhythm(rate), 1.4)
    assert all(u == 0.0 or u >= 0.75 for u in drive) and max(drive) == 1.0 and min(drive) == 0.0


@pytest.mark.parametrize('name,kw,rate', (('strong', STRONG, 2.0), ('strong', STRONG, 8.0), ('weak', WEAK, 4.0), ('strong', STRONG, 0.5)))
def test_an_overdrive_never_lasts_longer_than_the_kick_limit_per_rise(name, kw, rate):
    m = model(**kw)
    target = erm.rhythm(rate, 0.0, 0.6, 'square')
    inverse = erm.ErmInverse(m, gain=3.0)
    longest = run_length = 0
    for k in range(int(3.0 / erm.DT)):
        t = target(k * erm.DT)
        u = inverse.step(t)
        limit = m.drive(math.sqrt(t)) if math.sqrt(t) >= m.speed(m.floor) else m.floor
        run_length = run_length + 1 if u > limit + 1e-9 else 0
        longest = max(longest, run_length)
    assert 0 < longest * erm.DT <= erm.OVERDRIVE_S + erm.DT
    assert erm.OVERDRIVE_S == cal.KICK_MAX_S


def test_the_inverse_reaches_more_depth_than_the_plain_drive_at_four_hertz_and_up():
    for kw in (STRONG, WEAK):
        m = model(**kw)
        for rate in (2.0, 4.0, 6.0, 8.0):
            plain = erm.achievable_depth(m, rate, erm.TARGET_LOW, 1.0, plain=True)
            inverse = erm.achievable_depth(m, rate, erm.TARGET_LOW, 1.0)
            assert inverse > plain + 0.05 if rate >= 4.0 else inverse >= plain
    full = erm.achievable_depth(model(**STRONG), 4.0, 0.0, 1.0)
    assert full > erm.achievable_depth(model(**STRONG), 4.0, 0.0, 1.0, plain=True) and 0.0 < full <= 1.0


def _trial(plant, believed, rate, lead, gain, t0=20.0):
    """One recorded trial as the phone would give it: the plant driven by the believed model's plan, 50 ms frames of its (delayed) envelope."""
    drive = erm.plan(believed, erm.rhythm(rate), run.ERM_RHYTHM_S, lead=lead, gain=gain)
    env = erm.play(plant, drive)
    frames = np.arange(t0 - 0.1, t0 + 1.6, erm.FRAME_S) + erm.FRAME_S / 2.0
    at = np.clip(((frames - t0 - plant.delay) / erm.DT).astype(int), 0, len(env) - 1)
    values = np.where(frames - t0 - plant.delay < 0.0, 0.0, np.asarray(env)[at])
    return erm.measure_trial(frames, values, plant.c, t0, rate)


def test_the_learning_converges_on_a_motor_that_is_slower_and_later_than_the_model_believes():
    believed = model(**STRONG)
    plant = model(**dict(STRONG, tau_up=0.16, tau_down=0.12, delay=0.11))        # (a model error of 45 % and 50 ms)
    for rate in (2.0, 4.0, 6.0):
        lead, gain = 0.0, erm.GAIN_START
        first = _trial(plant, believed, rate, lead, gain)
        tries = [first]
        for _ in range(run.ERM_ITERATIONS):
            lead, gain = erm.ilc_update(lead, gain, tries[-1])
            tries.append(_trial(plant, believed, rate, lead, gain))
        best = min(tries, key=lambda x: x['err'])
        assert abs(first['lag']) >= 0.03 and abs(best['lag']) <= abs(first['lag'])
        assert best['err'] < (0.9 if rate <= 4.0 else 0.99) * first['err']        # (faster rhythms are limited by the motor: on and off only)


def test_the_stored_model_is_read_back_whole_or_not_at_all():
    m = model(**STRONG)
    m.rates = {4.0: {'lead': 0.02, 'gain': 3.0, 'depth': 0.5}}
    item = {'erm_model': {'strong': m.to_dict(), 'weak': {'tau_up': 'x'}}}
    back = cal.erm_model(item, 'strong')
    assert back.tau_up == m.tau_up and back.g == m.g and back.rates[4.0]['gain'] == 3.0 and cal.erm_model(item, 0).floor == 0.4
    assert cal.erm_model(item, 'weak') is None and cal.erm_model(item, 1) is None and cal.erm_model({}, 'strong') is None
    assert cal.erm_model(None, 'strong') is None
    assert cal.erm_model({'erm_model': {'strong': dict(m.to_dict(), tau_up=-1.0)}}, 'strong') is None
    assert cal.erm_model({'erm_model': {'strong': dict(m.to_dict(), g=[[0.5, 2.0], [1.0, 1.0]])}}, 'strong') is None


# -- the calibration step, on a simulated pad and phone --

class ModelRig:
    """A pad whose motors are `plant` models (a command reaches the motion `delay` later); its sensor sees c x speed squared turning at the
    full-drive frequency x speed. hold() and play() advance the simulated time."""
    FULL_HZ = (42.0, 56.0)

    def __init__(self, plant, rate=500.0, seed=5):
        self.plant, self.rate = plant, rate
        self.rng = np.random.RandomState(seed)
        self.now = 10.0
        self.w, self.phase = [0.0, 0.0], [0.0, 0.0]
        self.fine = ([self.now], [[0.0], [0.0]], [[0.0], [0.0]])           # the speeds and phases per millisecond
        self.t, self.a = [], []
        self.next = self.now
        self.holds, self.plays = [], []
        self.phone = None

    def clock(self):
        return self.now

    def has(self, which):
        return which == 'erm'

    def stream(self, which):
        if which != 'erm':
            return None
        return cal.Stream(np.asarray(self.t), np.asarray(self.a).reshape(-1, 3), np.zeros((len(self.t), 3)))

    def _advance(self, pieces):
        """pieces [(seconds, strong, weak)]."""
        ts, ws, ps = self.fine
        for seconds, *u in pieces:
            for _ in range(int(round(seconds * 1000.0))):
                ts.append(ts[-1] + 0.001)
                for i, name in enumerate(('strong', 'weak')):
                    self.w[i] = self.plant[name].step(self.w[i], u[i], 0.001)
                    self.phase[i] += 2.0 * math.pi * self.FULL_HZ[i] * self.w[i] * 0.001
                    ws[i].append(self.w[i])
                    ps[i].append(self.phase[i])
        end = ts[-1]
        t = np.arange(self.next, end, 1.0 / self.rate)
        self.next = t[-1] + 1.0 / self.rate if len(t) else self.next
        a = self.rng.normal(0.0, 0.002, (len(t), 3))
        a[:, 2] += 9.81
        for i, name in enumerate(('strong', 'weak')):
            late = t - self.plant[name].delay
            w = np.interp(late, ts, ws[i])
            phase = np.interp(late, ts, ps[i])
            size = self.plant[name].c * w * w
            a[:, 0] += size * np.cos(phase)
            a[:, 1] += size * np.sin(phase)
        self.t.extend(t)
        self.a.extend(a)
        self.now = end

    def hold(self, seconds, strong=0.0, weak=0.0, side=None, pair=None):
        if (strong or weak) and seconds > run.MAX_ON:
            raise ValueError("a test signal longer than MAX_ON")
        start = self.now
        self.holds.append((seconds, strong, weak))
        self._advance([(seconds, strong, weak)])
        return start

    def play(self, index, drive, dt):
        if len(drive) * dt > run.MAX_ON + 1e-9:
            raise ValueError("a test signal longer than MAX_ON")
        start = self.now
        self.plays.append((index, list(drive)))
        self._advance([(dt, u, 0.0) if index == 0 else (dt, 0.0, u) for u in drive])
        return start

    def silence(self):
        pass


class RigPhone(FakePhone):
    def __init__(self, rig):
        super().__init__(self.record)
        self.rig, self.mark = rig, rig.now

    def __call__(self, url, timeout=None):
        if 'cmd=start' in url:
            self.mark = self.rig.now
        return super().__call__(url, timeout)

    def record(self):
        stream = self.rig.stream('erm').cut(self.mark, 1e9)
        return phone_record(stream, offset=float(stream.t[0]))


def ladder(plant):
    """The calibration's motor entries as the ladder gives them: each step's drive and spin frequency."""
    out = {}
    for name, kw, index in (('strong', STRONG, 0), ('weak', WEAK, 1)):
        m = plant[name]
        steps = [{'m': u, 'hz': m.speed(u) * ModelRig.FULL_HZ[index]} for u, _s in kw['g']]
        out[name] = {'start': kw['floor'], 'steps': steps}
    return out


@pytest.fixture(scope='module')
def stepped():
    plant = {'strong': model(**dict(STRONG, tau_up=0.14, tau_down=0.1, delay=0.09)), 'weak': model(**dict(WEAK, delay=0.07))}
    rig = ModelRig(plant)
    rig.phone = ph.Phone('http://192.168.1.20:8080', opener=RigPhone(rig), out=lambda line: None)
    lines = []
    result = run.erm_model_step(rig, ladder(plant), out=lines.append)
    return rig, plant, result, lines


def test_the_step_fits_the_motors_and_learns_each_rate(stepped):
    rig, plant, result, lines = stepped
    assert result is not None, '\n'.join(lines)
    for name in ('strong', 'weak'):
        m = cal.erm_model({'erm_model': result}, name)
        assert m is not None
        assert m.tau_up == pytest.approx(plant[name].tau_up, rel=0.25) and m.tau_down == pytest.approx(plant[name].tau_down, rel=0.25)
        assert m.delay == pytest.approx(plant[name].delay, abs=0.04)
        assert sorted(m.rates) == list(run.ERM_RATES)
        for rate, row in m.rates.items():
            assert 0.0 <= row['depth'] <= 1.0 and 1 <= row['iterations'] <= run.ERM_ITERATIONS
            assert row['sim_depth'] >= row['sim_plain_depth'] - 0.02
    assert result['strong']['rates']['4.0']['depth'] > 0.2


def test_the_step_is_gentle_and_short(stepped):
    rig, _plant, result, lines = stepped
    # every drive is at most MAX_ON in a row and followed by a rest as long as it ran; the weak motor is only ever 0 or 0.75 and up
    for (seconds, strong, weak), after in zip(rig.holds, rig.holds[1:] + [(0.0, 0.0, 0.0)]):
        assert seconds <= run.MAX_ON and not (strong and weak)
        assert weak == 0.0 or weak >= 0.75
    on = 0.0
    for seconds, strong, weak in rig.holds:
        if strong or weak:
            on += seconds
            assert on <= run.MAX_ON + 1e-9
        else:
            on = 0.0
    for index, drive in rig.plays:
        assert len(drive) * erm.DT <= run.MAX_ON and (index == 0 or all(u == 0.0 or u >= 0.75 for u in drive))
    total = sum(s for s, *_ in rig.holds) + sum(len(d) * erm.DT for _i, d in rig.plays)
    assert total < 110.0
    assert any('measured depth' in line for line in lines)


def test_nothing_without_a_phone_or_a_ladder_is_stored():
    plant = {'strong': model(**STRONG), 'weak': model(**WEAK)}
    rig = ModelRig(plant)
    lines = []
    assert run.erm_model_step(rig, ladder(plant), out=lines.append) is None          # (no phone: the step is not asked for; and fails said)
    rig.phone = ph.Phone('http://192.168.1.20:8080', opener=RigPhone(rig), out=lambda line: None)
    assert run.erm_model_step(rig, {'strong': {'start': None, 'steps': []}}, out=lines.append) is None


def test_the_stored_entry_round_trips_through_json(stepped):
    _rig, _plant, result, _lines = stepped
    item = {'kind': 'erm', 'motors': {}, 'erm_model': result}
    import json
    again = json.loads(json.dumps(item))
    for name in ('strong', 'weak'):
        a, b = cal.erm_model(item, name), cal.erm_model(again, name)
        assert a.to_dict() == b.to_dict() and b.rates and all(isinstance(k, float) for k in b.rates)
