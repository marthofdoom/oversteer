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


# a mount that resonates near 31 Hz (a measured pad): the seat level against the drive 0.4 .. 1.0 rises to a peak at 0.6 and falls to 0.7 of it at full
G_RES = [(0.4, 0.633), (0.5, 0.688), (0.6, 0.72), (0.7, 0.816), (0.8, 0.897), (1.0, 1.0)]
S_RES = [(0.4, 0.04), (0.55, 0.15), (0.633, 0.29), (0.688, 0.62), (0.72, 1.0), (0.816, 0.873), (0.897, 0.684), (1.0, 0.708)]
RESONANT = dict(tau_up=0.12, tau_down=0.09, g=G_RES, floor=0.4, delay=0.08, c=3.0, s=S_RES, u_top=0.6)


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


def _trial(plant, believed, rate, lead, gain, t0=20.0, tail=0.5):
    """One recorded trial as the phone would give it: the plant driven by the believed model's plan (then silent: its coast-down is in the
    frames), its delayed envelope averaged over FRAME_S frames."""
    drive = erm.plan(believed, erm.rhythm(rate), run.ERM_RHYTHM_S, lead=lead, gain=gain) + [0.0] * int(tail / erm.DT)
    env = np.asarray(erm.play(plant, drive))
    frames = np.arange(t0 - 0.1, t0 + run.ERM_RHYTHM_S + tail, erm.FRAME_S)
    values = []
    for f in frames:                                       # (the mean of the envelope over the frame, `delay` later than the drive)
        k0, k1 = int(round((f - t0 - plant.delay) / erm.DT)), int(round((f + erm.FRAME_S - t0 - plant.delay) / erm.DT))
        values.append(0.0 if k1 <= 0 else float(env[max(k0, 0):max(k1, 1)].mean()) if k0 < len(env) else float(env[-1]))
    return erm.measure_trial(frames + erm.FRAME_S / 2.0, values, plant.c, t0, rate, run.ERM_RHYTHM_S)


def test_the_learning_converges_on_a_motor_that_is_slower_and_later_than_the_model_believes():
    believed = model(**STRONG)
    plant = model(**dict(STRONG, tau_up=0.16, tau_down=0.12, delay=0.11))        # (a model error of 45 % and 50 ms)
    for rate in (2.0, 4.0, 6.0, 8.0):
        lead, gain = 0.0, erm.GAIN_START
        tries = [_trial(plant, believed, rate, lead, gain)]
        for _ in range(run.ERM_ITERATIONS):
            lead, gain = erm.ilc_update(lead, gain, tries[-1])
            tries.append(_trial(plant, believed, rate, lead, gain))
        first, best = tries[0], min(tries, key=lambda x: x['err'])
        # the lateness goes from the 50 ms (and the slower rise) the model did not know to under 15 ms, and the error against the rhythm falls by a fifth (8 Hz: by 15 %)
        assert first['lag'] > 0.03 and abs(best['lag']) < 0.015
        assert best['err'] < (0.8 if rate <= 6.0 else 0.85) * first['err'], (rate, first, best)       # (8 Hz: on and off is all the motor has)


def test_a_trial_is_read_over_the_rhythm_only_and_by_lock_in_so_the_coast_down_and_the_frame_do_not_matter():
    rate, t0 = 6.0, 5.0
    target = erm.rhythm(rate)
    frames = np.arange(t0 - 0.1, t0 + 2.4, erm.FRAME_S)
    fine = lambda x: np.mean([target(x + d - t0) for d in np.linspace(0.0, erm.FRAME_S, 9)])      # (the frame's average of a perfect envelope)
    values = [0.0 if f < t0 else (fine(f) if f < t0 + run.ERM_RHYTHM_S else 0.9 * math.exp(-(f - t0 - run.ERM_RHYTHM_S) / 0.1)) for f in frames]
    trial = erm.measure_trial(frames + erm.FRAME_S / 2.0, np.asarray(values) * 4.0, 4.0, t0, rate, run.ERM_RHYTHM_S)
    assert trial['depth'] == pytest.approx(0.7, abs=0.03) and abs(trial['lag']) < 0.005 and trial['err'] < 0.05
    shifted = [0.0 if f < t0 + 0.04 else fine(f - 0.04) for f in frames]                      # 40 ms late
    late = erm.measure_trial(frames + erm.FRAME_S / 2.0, np.asarray(shifted) * 4.0, 4.0, t0, rate, run.ERM_RHYTHM_S)
    assert late['lag'] == pytest.approx(0.04, abs=0.005)
    assert erm.measure_trial(frames[:5], values[:5], 4.0, t0, rate, run.ERM_RHYTHM_S) is None


def test_the_speed_table_comes_only_from_phone_read_spins_that_rise_with_the_drive():
    row = lambda m, hz, phone=True: dict({'m': m, 'hz': hz}, **({'hz_imu': None} if phone else {}))
    good = [row(0.4, 27.0), row(0.6, 32.0), row(0.8, 37.0), row(1.0, 42.0)]
    g = erm.ladder_g(good, 0.4)
    assert g[0] == (0.4, pytest.approx(27.0 / 42.0)) and g[-1] == (1.0, 1.0)
    assert erm.ladder_g(good, 0.55)[0][0] == 0.6                                           # (only the steps from the floor up)
    assert erm.ladder_g([row(0.4, 27.0, False)] + good[1:], 0.4) is None                    # a controller's folded reading beside the phone's
    assert erm.ladder_g([row(0.4, 27.0), row(0.6, 32.0), row(0.8, 90.0), row(1.0, 42.0)], 0.4) is None      # a harmonic or an alias in the middle: falls after
    assert erm.ladder_g([row(0.4, 27.0), row(0.6, 32.0), row(0.8, 37.0), row(1.0, 160.0)], 0.4) is None     # over the believed range
    assert erm.ladder_g([row(0.4, 2.0), row(1.0, 42.0)], 0.4) is None                       # under it
    assert erm.ladder_g(good[:3], 0.4) is None                                              # no full drive
    assert erm.ladder_g([dict(r, hz=None) for r in good], 0.4) is None                      # (no level fallback: nothing is guessed)


def test_a_table_that_is_no_speed_table_or_a_floor_out_of_range_is_refused_not_clipped():
    ok = dict(tau_up=0.1, tau_down=0.1, g=G_STRONG, floor=0.4)
    model(**ok)
    for bad in (dict(g=[(0.4, 0.9), (0.6, 0.5), (1.0, 1.0)]), dict(g=[(0.4, 0.5), (0.9, 0.9)]), dict(g=[(0.4, 0.5), (1.2, 1.0)]),
                dict(g=[(0.4, 0.5), (0.4, 0.7), (1.0, 1.0)]), dict(g=[(0.4, 1.4), (1.0, 1.0)]), dict(floor=0.0), dict(floor=1.5)):
        with pytest.raises(ValueError):
            model(**dict(ok, **bad))
    with pytest.raises(ValueError):
        model(**dict(WEAK, floor=0.6, motor='weak'))
    model(**dict(WEAK, motor='weak'))


def test_the_stored_model_is_read_back_whole_or_not_at_all():
    m = model(**STRONG)
    m.rates = {4.0: {'lead': 0.02, 'gain': 3.0, 'depth': 0.5}}
    item = {'erm_model': {'strong': m.to_dict(), 'weak': {'tau_up': 'x'}}}
    back = cal.erm_model(item, 'strong')
    assert back.tau_up == m.tau_up and back.g == m.g and back.rates[4.0]['gain'] == 3.0 and cal.erm_model(item, 0).floor == 0.4
    assert cal.erm_model(item, 'weak') is None and cal.erm_model(item, 1) is None and cal.erm_model({}, 'strong') is None
    assert cal.erm_model(None, 'strong') is None
    assert cal.erm_model({'erm_model': {'weak': m.to_dict()}}, 'weak') is None                  # (a strong motor's entry under 'weak')
    good = m.to_dict()
    for change in (dict(tau_up=-1.0), dict(tau_up=5.0), dict(delay=-0.1), dict(c=0.0), dict(g=[[0.5, 2.0], [1.0, 1.0]]), dict(g=[[0.4, 0.6], [0.9, 0.9]]),
                   dict(g=[[0.4, 0.9], [0.6, 0.5], [1.0, 1.0]]), dict(motor='other'),
                   dict(rates={'4.0': {'lead': 0.5, 'gain': 3.0}}), dict(rates={'4.0': {'lead': 0.0, 'gain': 50.0}}), dict(rates={'0': {'lead': 0.0, 'gain': 2.0}})):
        assert cal.erm_model({'erm_model': {'strong': dict(good, **change)}}, 'strong') is None, change
    weak = model(**dict(WEAK, motor='weak')).to_dict()
    assert cal.erm_model({'erm_model': {'weak': weak}}, 'weak').floor == 0.75
    assert cal.erm_model({'erm_model': {'weak': dict(weak, floor=0.6)}}, 'weak') is None         # (a weak motor is never driven under 0.75)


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
        self.holds, self.plays, self.events = [], [], []          # events: (start, end, driven)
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
            size = self.plant[name].c * self.plant[name].level_array(w)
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
        self.events.append((start, self.now, bool(strong or weak)))
        return start

    def play(self, index, drive, dt):
        if len(drive) * dt > run.MAX_ON + 1e-9:
            raise ValueError("a test signal longer than MAX_ON")
        start = self.now
        self.plays.append((index, list(drive)))
        self._advance([(dt, u, 0.0) if index == 0 else (dt, 0.0, u) for u in drive])
        self.events.append((start, self.now, True))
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
    """The calibration's motor entries as the ladder gives them: each step's drive, its spin frequency and its level at the seat (the phone's)."""
    out = {}
    for index, name in enumerate(('strong', 'weak')):
        m = plant[name]
        steps = [{'m': u, 'hz': m.speed(u) * ModelRig.FULL_HZ[index], 'hz_imu': None, 'phone_net': 1000.0 * m.envelope(m.speed(u))} for u, _v in m.g]
        out[name] = {'start': m.floor, 'steps': steps}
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


def _runs(events):
    """[(drive's start, its length, the rest's length after)] of the driven events in a row."""
    out, i = [], 0
    while i < len(events):
        if events[i][2]:
            j = i
            while j + 1 < len(events) and events[j + 1][2]:
                j += 1
            k = j + 1
            while k < len(events) and not events[k][2]:
                k += 1
            out.append((events[i][0], events[j][1] - events[i][0], (events[k - 1][1] - events[j][1]) if k - 1 > j else 0.0))
            i = j + 1
        else:
            i += 1
    return out


def test_the_step_is_gentle_and_short(stepped):
    rig, _plant, result, lines = stepped
    # no continuous drive over MAX_ON (back-to-back holds and plays together), a rest at least as long after each (also from a play to the next play),
    # the weak motor only ever 0 or 0.75 and up
    runs = _runs(rig.events)
    assert len(runs) >= 3 * 2 + 3
    for start, on, rest in runs:
        assert on <= run.MAX_ON + 1e-6 and rest >= on - 1e-6, (start, on, rest)
    for seconds, strong, weak in rig.holds:
        assert not (strong and weak) and (weak == 0.0 or weak >= 0.75)
    for index, drive in rig.plays:
        assert len(drive) * erm.DT <= run.MAX_ON and (index == 0 or all(u == 0.0 or u >= 0.75 for u in drive))
    total = sum(s for s, *_ in rig.holds) + sum(len(d) * erm.DT for _i, d in rig.plays)
    assert total < 100.0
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


def _rig(plant, phone=RigPhone):
    rig = ModelRig(plant)
    rig.phone = ph.Phone('http://192.168.1.20:8080', opener=phone(rig), out=lambda line: None)
    return rig


class DeadAfterSteps(RigPhone):
    """The phone answers the first recording and then nothing."""
    starts = 0

    def __call__(self, url, timeout=None):
        if 'cmd=start' in url:
            self.starts += 1
        if self.starts > 1:
            raise OSError("unreachable")
        return super().__call__(url, timeout)


class SlowPhone(RigPhone):
    """A phone that records at about 100 Hz."""

    def record(self):
        t, a = super().record()
        return t[::4], a[::4]


def test_a_phone_that_goes_after_the_steps_leaves_the_model_without_rates_and_says_so():
    plant = {'strong': model(**dict(STRONG, tau_up=0.14, tau_down=0.1, delay=0.09)), 'weak': model(**dict(WEAK, delay=0.07))}
    lines = []
    result = run.erm_model_step(_rig(plant, DeadAfterSteps), ladder(plant), out=lines.append)
    assert result is not None and result['strong']['rates'] == {} and result['weak']['rates'] == {}
    assert any('rhythms: no phone record' in l for l in lines)


def test_a_phone_recording_under_150_hz_gives_no_model():
    plant = {'strong': model(**STRONG), 'weak': model(**WEAK)}
    lines = []
    assert run.erm_model_step(_rig(plant, SlowPhone), ladder(plant), out=lines.append) is None
    assert any('under 150 Hz' in l for l in lines)


def test_a_fit_on_a_search_bound_is_not_believed():
    m = model(**STRONG)
    m.tau_up, m.fit = erm.TAU_RANGE[1], {'rms': 0.02}
    assert 'end of what is searched' in erm.fit_problem(m)
    m.tau_up, m.fit = 0.1, {'rms': 0.3}
    assert '30 %' in erm.fit_problem(m)
    m.fit = {'rms': 0.05}
    assert erm.fit_problem(m) is None and erm.fit_problem(None)


def test_a_ladder_without_phone_spins_gives_no_model_and_an_oserror_goes_on_with_the_motors_silent():
    plant = {'strong': model(**STRONG), 'weak': model(**WEAK)}
    bad = {name: dict(m, steps=[dict(s, hz_imu=None, hz=None) for s in m['steps']]) for name, m in ladder(plant).items()}
    lines = []
    assert run.erm_model_step(_rig(plant), bad, out=lines.append) is None and any('no model' in l for l in lines)

    class Gone(ModelRig):
        silenced = 0

        def hold(self, *args, **kw):
            if len(self.holds) > 3:
                raise OSError(19, "gone")
            return super().hold(*args, **kw)

        def silence(self):
            self.silenced += 1
    rig = Gone(plant)
    rig.phone = ph.Phone('http://192.168.1.20:8080', opener=RigPhone(rig), out=lambda line: None)
    with pytest.raises(OSError):
        run.erm_model_step(rig, ladder(plant), out=lambda line: None)
    assert rig.silenced >= 1


def test_the_ladder_gives_the_output_map_up_to_the_peak_of_the_seats_response():
    plant = {'strong': model(**RESONANT), 'weak': model(**WEAK)}
    mapped = erm.ladder_map(ladder(plant)['strong']['steps'], 0.4)
    assert mapped['u_top'] == 0.6 and max(v for _w, v in mapped['s']) == 1.0 and mapped['s'][-1][1] == pytest.approx(0.708, abs=0.01)
    rising = erm.ErmModel(0.1, 0.1, mapped['g'], 0.4, s=mapped['s'], u_top=mapped['u_top'])
    assert rising.w_top == pytest.approx(0.72, abs=0.01) and rising.speed_for(1.0) == pytest.approx(rising.w_top)
    assert rising.level(rising.speed_for(0.5)) == pytest.approx(0.5, abs=0.02)
    # a mount that does not resonate: the peak is at full drive
    assert erm.ladder_map(ladder(plant)['weak']['steps'], 0.75)['u_top'] == 1.0
    # no level on the phone, or a peak at the floor: no model
    steps = ladder(plant)['strong']['steps']
    assert erm.ladder_map([dict(s, phone_net=None) for s in steps], 0.4) is None
    assert erm.ladder_map([dict(s, phone_net=1000.0 / (1.0 + s['m'])) for s in steps], 0.4) is None


def test_a_resonant_motor_is_fitted_through_its_output_map_and_the_squared_speed_would_not_fit():
    truth = model(**RESONANT)
    rng = np.random.RandomState(8)
    sequences = []
    for k, holds in enumerate(run._erm_sequences(0, 0.4)):
        t0 = 10.0 + 8.0 * k
        log, t = [], t0
        for u, d in holds:
            log.append((t, u))
            t += d
        log.append((t, 0.0))
        frames = np.arange(t0 - 0.1, t + sum(d for _u, d in holds), erm.FRAME_S) + erm.FRAME_S / 2.0
        env = truth.c * truth.level_array(erm._speeds(truth, log, frames, truth.tau_up, truth.tau_down, truth.delay))
        sequences.append({'holds': log, 'frames': (frames, env * (1.0 + 0.03 * rng.randn(len(frames))))})
    got = erm.fit_steps(sequences, model(tau_up=0.1, tau_down=0.1, g=G_RES, floor=0.4, s=S_RES, u_top=0.6))
    assert erm.fit_problem(got) is None
    assert got.tau_up == pytest.approx(truth.tau_up, rel=0.15) and got.tau_down == pytest.approx(truth.tau_down, rel=0.15) and got.c == pytest.approx(3.0, rel=0.1)
    plain = erm.fit_steps(sequences, model(tau_up=0.1, tau_down=0.1, g=G_RES, floor=0.4))
    assert erm.fit_problem(plain) is not None            # (c x w^2 puts the most at full drive: it does not describe this seat)
    assert erm.ErmModel.from_dict(got.to_dict()).u_top == 0.6 and erm.ErmModel.from_dict(got.to_dict()).s == [tuple(p) for p in got.s]


@pytest.mark.parametrize('rate', (2.0, 4.0, 6.0, 8.0, 12.0))
def test_a_rhythm_never_drives_past_the_drive_of_the_peak_and_still_beats_the_plain_drive(rate):
    m = model(**RESONANT)
    drive = erm.plan(m, erm.rhythm(rate), 1.4)
    assert max(drive) == pytest.approx(0.6) and all(u <= 0.6 + 1e-9 for u in drive)
    assert max(erm.play(m, drive)) <= 1.02 * m.c                # (the vibration at the peak is the most a rhythm asks)
    if rate <= 8.0:
        assert erm.achievable_depth(m, rate, 0.3, 1.0) > erm.achievable_depth(m, rate, 0.3, 1.0, plain=True) + 0.03


def test_one_update_moves_the_lead_by_at_most_50_ms():
    lead, gain = erm.ilc_update(0.0, 2.0, {'depth': 0.5, 'lag': 0.27})
    assert lead == pytest.approx(0.05)
    assert erm.ilc_update(0.1, 2.0, {'depth': 0.5, 'lag': -0.2})[0] == pytest.approx(0.05)


def test_the_run_on_a_resonant_pad_learns_within_the_peak_and_the_model_says_what_it_predicts():
    plant = {'strong': model(**RESONANT), 'weak': model(**dict(WEAK, delay=0.07))}
    rig = _rig(plant)
    lines = []
    result = run.erm_model_step(rig, ladder(plant), out=lines.append)
    assert result is not None, '\n'.join(lines)
    got = cal.erm_model({'erm_model': result}, 'strong')
    assert got.u_top == pytest.approx(0.6) and got.tau_up == pytest.approx(0.12, rel=0.3) and got.rates
    assert max(max(d) for i, d in rig.plays if i == 0) <= 0.6 + 1e-9
    assert any('model ' in l and 'pad sensor' in l and 'alignment' in l for l in lines)
    for rate, row in got.rates.items():
        assert abs(row['depth'] - row['sim_depth']) < 0.2, (rate, row)


# -- the seated pass: a driver damps the empty mount's resonance --

SEATED_STRONG = [(0.3, 6, 24.0), (0.4, 10, 27.2), (0.5, 14, 29.5), (0.6, 20, 30.9), (0.7, 27, 35.0), (0.8, 34, 38.5), (0.9, 44, 40.9), (1.0, 53, 42.9)]
SEATED_WEAK = [(0.75, 6, 46.0), (0.875, 9, 51.2), (1.0, 13, 55.7)]


def _seated(rows):
    return [{'m': m, 'seat': float(mg), 'hz': hz, 'snr': 50.0, 'why': None} for m, mg, hz in rows]


def test_the_seated_pass_gives_a_map_that_rises_to_full_drive():
    strong, weak = erm.seated_map(_seated(SEATED_STRONG), 0.4), erm.seated_map(_seated(SEATED_WEAK), 0.75)
    assert strong['u_top'] == 1.0 and weak['u_top'] == 1.0 and strong['peak_seat'] == 53.0
    assert strong['s'][-1] == (1.0, 1.0) and all(b[1] > a[1] for a, b in zip(strong['s'], strong['s'][1:]))
    assert erm.seated_map(_seated(SEATED_STRONG[:-1]), 0.4) is None                       # (no full drive read)
    assert erm.seated_map(_seated(SEATED_STRONG)[:1] + [dict(s, seat=None) for s in _seated(SEATED_STRONG)[1:]], 0.4) is None
    assert erm.seated_map(None, 0.4) is None and erm.seated_map([{'m': 1.0}], 0.4) is None


def test_the_ladder_map_takes_the_seated_response_where_there_is_one_and_the_empty_chairs_otherwise():
    plant = {'strong': model(**RESONANT), 'weak': model(**WEAK)}
    steps = ladder(plant)['strong']['steps']
    assert erm.ladder_map(steps, 0.4)['u_top'] == 0.6 and erm.ladder_map(steps, 0.4)['source'] == 'empty'
    seated = erm.ladder_map(steps, 0.4, _seated(SEATED_STRONG))
    assert seated['u_top'] == 1.0 and seated['source'] == 'seated' and seated['g'] == erm.ladder_map(steps, 0.4)['g']
    assert erm.ladder_map(steps, 0.4, _seated(SEATED_STRONG[:3]))['source'] == 'empty'     # (an unusable seated pass: the empty chair's)
    lines = []
    flat = {'strong': model(**dict(RESONANT, s=erm.seated_map(_seated(SEATED_STRONG), 0.4)['s'], u_top=1.0)), 'weak': plant['weak']}      # (a pad the seated map describes)
    plant_rig = _rig(flat)
    run.erm_model_step(plant_rig, ladder(flat), out=lines.append, seated={'strong': _seated(SEATED_STRONG)})
    assert any('strong: the seat\'s response is the seated chair\'s, rhythms up to drive 1.00' in l for l in lines)
    assert max(max(d) for i, d in plant_rig.plays if i == 0) > 0.6 + 1e-6               # (the cap is the seated map's: it rises to full)


def test_the_reader_uses_the_seated_map_where_the_file_has_one_and_stays_tolerant_of_both():
    empty = model(**RESONANT)
    item = {'erm_model': {'strong': empty.to_dict()},
            'motors': {'strong': {'steps': [{'m': m, 'seat': 1000.0 * empty.envelope(empty.speed(m))} for m in (0.4, 0.5, 0.6, 0.7, 0.8, 1.0)]}}}
    assert cal.erm_model(item, 'strong').u_top == 0.6
    seated = dict(item, seated={'motors': {'strong': {'steps': _seated(SEATED_STRONG)}}})
    got = cal.erm_model(seated, 'strong')
    assert got.u_top == 1.0 and got.fit['map'] == 'seated' and got.tau_up == empty.tau_up and got.g == empty.g
    # the envelope at its peak is the seated level at full drive in the record's units: the empty step's 1000 x envelope there is its seat level
    assert got.c == pytest.approx(0.053, rel=1e-6)
    assert max(erm.plan(got, erm.rhythm(2.0), 1.4)) > 0.6 + 1e-6
    for broken in ('x', {'motors': 'x'}, {'motors': {'strong': {'steps': 'x'}}}, {'motors': {'strong': {'steps': [{'m': 1.0}]}}}, {'motors': {'strong': None}}):
        assert cal.erm_model(dict(item, seated=broken), 'strong').u_top == 0.6
    assert cal.erm_model(dict(seated, motors={}), 'strong').u_top == 0.6                 # (no empty step to scale by: the empty chair's model)
