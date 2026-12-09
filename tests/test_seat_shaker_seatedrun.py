"""The seated calibration (the default run): the phone aligned by what the run played (not by a controller's damped sensor), the readings at seated (low) levels,
the relative feel level, the raw record and --reanalyse, the weak motor's floor, the plan. A fake rig and phone, no device, no network."""
import json

import numpy as np
import pytest

from oversteer import seat_shaker as ss
from oversteer import seat_shaker_cal as cal
from oversteer import seat_shaker_calrun as run
from oversteer import seat_shaker_phone as ph
from tests.test_seat_shaker_cal import FakeRig
from tests.test_seat_shaker_phone import FakePhone

RATE = 414.0


def drive_record(windows, tones, seconds, offset, scale=1.0, seed=2, noise_mg=1.3):
    """A phone record (t_p, a n x 3, m/s2) of `seconds` of the run's clock from `offset` with a sine in each of `windows` [(t0, t1)] at `tones` [(Hz, mg)]."""
    rng = np.random.RandomState(seed)
    t_p = np.arange(0.0, seconds, 1.0 / RATE)
    run_t = offset + scale * t_p
    a = rng.normal(0.0, noise_mg * cal.G / 1000.0 / np.sqrt(3.0), (len(t_p), 3))
    a[:, 2] += cal.G
    for (t0, t1), (hz, mg) in zip(windows, tones):
        on = (run_t >= t0) & (run_t <= t1)
        amp = mg * cal.G / 1000.0 * np.sqrt(2.0 / 3.0)                  # (RMS over the three axes: the sine on all of them)
        a[on] += np.stack([amp * np.sin(2 * np.pi * hz * run_t[on] + k) for k in (0.0, 1.0, 2.0)], axis=1)
    return {'t': t_p, 'a': a}


def periodic_schedule(start=100.0, n=30):
    """Tones every 2.3 s (the sweep's period) in a pattern that repeats: the case a free search takes for a neighbour."""
    return [(start + 3.0 + 2.3 * i, start + 3.0 + 2.3 * i + 1.4) for i in range(n)]


def test_the_schedule_aligns_the_phone_to_a_tenth_of_a_second_where_the_pattern_repeats():
    windows = periodic_schedule()
    for offset in (99.4, 100.35, 100.9):
        data = drive_record(windows, [(150.0, 40.0 + 10 * (i % 7)) for i in range(len(windows))], 85.0, offset)
        fit = ph.align_schedule(data, windows, (100.0, 100.6))
        assert fit['offset'] == pytest.approx(offset, abs=0.05) and fit['scale'] == pytest.approx(1.0, abs=0.0006)


def test_the_schedule_does_not_fit_a_scale_the_clock_does_not_have():
    windows = periodic_schedule()
    data = drive_record(windows, [(150.0, 50.0)] * len(windows), 85.0, 100.2, scale=1.0003)
    fit = ph.align_schedule(data, windows, (100.0, 100.6))
    assert abs(fit['scale'] - 1.0) <= 0.002 and fit['offset'] == pytest.approx(100.2, abs=0.1)


def test_prepare_takes_the_schedule_before_a_controllers_envelope():
    windows = periodic_schedule()
    data = drive_record(windows, [(150.0, 60.0)] * len(windows), 85.0, 100.3)
    got = ph.prepare(data, None, windows, (100.0, 100.6), out=lambda line: None)
    assert got['how'] == 'the schedule' and got['fit']['offset'] == pytest.approx(100.3, abs=0.05)
    assert ph.prepare(data, None, [], None, out=lambda line: None) is None                  # (no schedule, no reference: not aligned)


def seated_schedule(offset=200.0):
    """The seated pass's own schedule on a clock: a rest, a sweep of 14 frequencies x 3 sides, the strong ladder and the weak one."""
    t = offset + 3.0
    rest = t - run.REST_S
    sweep, steps, drives, tones, mgs = [], [], [], [], []
    freqs = [run.played_hz(h, 'low') for h in (60.0, 99.0, 118.0, 140.0, 160.0, 178.0, 226.0, 252.0, 287.0)]
    response = dict(zip(freqs, (1.0, 10.0, 36.0, 55.0, 90.0, 230.0, 80.0, 40.0, 30.0)))
    for hz in freqs:
        for mode in run.SWEEP_MODES:
            drives.append((t, t + run.MAX_ON))
            tones.append((hz, response[hz]))
            sweep.append({'hz': hz, 'mode': mode, 'amp': run.SWEEP_AMP, 'window': (t + run.SWEEP_READ[0], t + run.MAX_ON - run.SWEEP_READ[1]),
                          'rest': (t + run.MAX_ON + run.SEATED_REST_TONE[0], t + run.MAX_ON + run.SEATED_REST_TONE[1])})
            t += run.MAX_ON + run.SEATED_HD_OFF
    levels = {0: dict(zip((0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0), (6.6, 9.8, 14.3, 20.0, 28.3, 36.7, 47.3, 57.1))),
              1: dict(zip(run.SEATED_WEAK, (5.8, 7.5, 9.4, 12.5)))}
    for index in (0, 1):
        for m, mg in levels[index].items():
            drives.append((t, t + run.ERM_ON))
            tones.append((35.0 + 20.0 * index, mg))
            steps.append({'index': index, 'm': m, 'window': (t + run.ERM_ON - run.MEASURE_S, t + run.ERM_ON),
                          'rest': (t + run.ERM_ON + run.SEATED_REST_ERM[0], t + run.ERM_ON + run.SEATED_REST_ERM[1])})
            t += run.ERM_ON + run.SEATED_ERM_OFF
    return rest, sweep, steps, drives, tones, freqs, response, levels, t


def stored_items(freqs):
    return {'hd': {'floors': {'low': [[hz, 0.5] for hz in freqs]}}, 'erm': {'motors': {}}}


@pytest.fixture(scope='module')
def seated_read():
    rest, sweep, steps, drives, tones, freqs, response, levels, end = seated_schedule()
    data = drive_record(drives, tones, end - 200.0 + 5.0, 200.0 - 0.3)
    got = ph.prepare(data, None, drives, (199.5, 200.5), out=lambda line: None)
    lines = []
    results, notes = run._seated_read(got, rest, sweep, steps, freqs, stored_items(freqs), True, True, lines.append)
    return results, notes, lines, (rest, sweep, steps, drives, tones, freqs, response, levels), data


def test_a_seated_pass_reads_the_levels_it_was_given_within_fifteen_percent_at_the_seats_low_levels(seated_read):
    results, notes, _lines, (_rest, _sweep, _steps, _drives, _tones, freqs, response, levels), _data = seated_read
    assert notes == []
    for mode, side in results['hd']['sweep_sides'].items():
        for hz, mg, _source in side['response']:
            if response[hz] >= 9.0:                                       # (what the phone reads at SNR 3 and over)
                assert mg == pytest.approx(response[hz], rel=0.15), (mode, hz)
    for index, name in enumerate(cal.MOTORS):
        rows = {r['m']: r['seat'] for r in results['erm']['motors'][name]['steps']}
        for m, mg in levels[index].items():
            if mg >= 6.0:
                assert rows[m] is not None and rows[m] == pytest.approx(mg * results['erm']['feel']['gain'], rel=0.15), (name, m)


def test_the_seated_feel_level_is_relative_so_nothing_seated_is_unfeelable_by_the_empty_chairs_100_mg(seated_read):
    results, _notes, lines, _sched, _data = seated_read
    feel = results['erm']['feel']
    assert 5.0 < feel['mg'] < 40.0 and feel['gain'] == pytest.approx(cal.FEEL_UNIT / feel['mg'], rel=0.01)
    hd = results['hd']
    assert hd['floors']['low'] and not hd['floor_notes']['low']                    # (the 100 mg rule on 230 mg of response at most would call the whole sweep unfeelable)
    assert not any('unfeelable' in l for l in lines if 'Switch floors' in l)
    strong = results['erm']['motors']['strong']
    assert strong['curve'] and strong['curve'][0][1] == pytest.approx(cal.FEEL_UNIT, rel=0.01) and 0.3 <= strong['start'] <= 0.8
    assert strong['read'] == strong['of'] == 8 and strong['flags'] == []
    assert ss.FEEL_MG == cal.FEEL_UNIT and cal.READ_SNR is None                    # (the units are put back)


def test_the_raw_record_is_saved_and_read_again_to_the_same_numbers(seated_read, tmp_path):
    results, _notes, _lines, (rest, sweep, steps, drives, _tones, freqs, _resp, _levels), data = seated_read
    path = str(tmp_path / 'seated.npz')
    lines = []
    run._seated_save(path, data, (199.5, 200.5), drives, {'t_rest': rest, 'sweep': sweep, 'steps': steps, 'freqs': freqs, 'stored': stored_items(freqs),
                                                          'play_hd': True, 'play_erm': True, 'keys': {'erm': 'k1'}}, lines.append)
    assert 'raw record saved' in lines[0]
    again, _notes = run.seated_reanalyse(path, out=lambda line: None)
    assert again['hd']['sweep_sides']['both']['response'] == results['hd']['sweep_sides']['both']['response']
    assert again['erm']['motors']['strong']['curve'] == results['erm']['motors']['strong']['curve']
    with pytest.raises(ValueError):
        np.savez(str(tmp_path / 'other.npz'), phone_t=data['t'], phone_a=data['a'], meta=json.dumps({'kind': 'other'}))
        run.seated_reanalyse(str(tmp_path / 'other.npz'), out=lambda line: None)


def test_reanalyse_stores_only_with_store(seated_read, tmp_path, monkeypatch):
    _results, _notes, _lines, (rest, sweep, steps, drives, _t, freqs, _r, _l), data = seated_read
    path = str(tmp_path / 'seated.npz')
    run._seated_save(path, data, (199.5, 200.5), drives, {'t_rest': rest, 'sweep': sweep, 'steps': steps, 'freqs': freqs, 'stored': stored_items(freqs),
                                                          'play_hd': True, 'play_erm': True, 'keys': {'erm': 'k1', 'hd': 'k2'}}, lambda line: None)
    stored = []
    monkeypatch.setattr(cal, 'store_seated', lambda items: stored.append(items))
    assert run._reanalyse(path, False, lambda line: None) == 0 and stored == []
    assert run._reanalyse(path, True, lambda line: None) == 0 and set(stored[0]) == {'k1', 'k2'}
    assert run._reanalyse(str(tmp_path / 'missing.npz'), False, lambda line: None) == 1


class Logged(FakeRig):
    """A FakeRig that logs its drives and refuses the weak motor between 0 and 0.75, as the real rig does seated."""
    weak_min = 0.0

    def __init__(self, *a, **kw):
        super().__init__(*a, **kw)
        self.drive_log = []

    def hold(self, seconds, strong=0.0, weak=0.0, side=None, pair=None):
        if weak and weak < self.weak_min - 1e-9:
            raise ValueError("the weak motor is never driven between 0 and {}".format(self.weak_min))
        return super().hold(seconds, strong, weak, side, pair)


@pytest.fixture(scope='module')
def seated_calibration():
    from tests.test_seat_shaker_seated import with_phone
    rig = with_phone(Logged(top_hz=(40.0, 56.0)))
    lines = []
    results, pair, notes = run.run(rig, lines.append, seated=True)
    return rig, results, pair, notes, lines


def test_the_seated_calibration_never_drives_the_weak_motor_between_0_and_0_75_and_stays_within_the_hardware_rules(seated_calibration):
    rig, _results, _pair, _notes, _lines = seated_calibration
    weak = [w for _s, a, w, _side in rig.holds if w]
    assert weak and min(weak) >= run.SEATED_WEAK_MIN - 1e-9
    assert max(s for s, a, w, side in rig.holds if a or w or side) <= run.MAX_ON
    driven, runs = 0.0, []                                            # (a run of drive: consecutive driven holds, then a rest at least as long: the pitch steps are three segments)
    for i, (s, a, w, side) in enumerate(rig.holds):
        if a or w or side:
            driven += s
        elif driven:
            runs.append((driven, s))
            driven = 0.0
    assert runs and all(on <= run.MAX_ON + 1e-9 for on, _rest in runs)
    assert rig.weak_min == run.SEATED_WEAK_MIN


def test_the_seated_calibration_stores_the_curves_in_the_shakers_units_with_its_conditions(seated_calibration):
    _rig, results, _pair, _notes, lines = seated_calibration
    for item in results.values():
        assert item['conditions']['seated'] is True and item['conditions']['gain'] > 0.0
    for name in cal.MOTORS:
        motor = results['erm']['motors'][name]
        assert motor['curve'] and motor['curve'][0][1] >= 0.99 * cal.FEEL_UNIT
    assert any(l.startswith('Seated: the feel level') for l in lines) and ss.FEEL_MG == cal.FEEL_UNIT and cal.READ_SNR is None


def test_the_seated_check_passes_on_a_rig_and_never_plays_the_weak_motor_under_0_75():
    from tests.test_seat_shaker_seated import with_phone
    rig = with_phone(Logged(top_hz=(40.0, 56.0)))
    rig.weak_min = run.SEATED_WEAK_MIN
    items = run.check(rig, out=lambda line: None, seated=True)
    assert {name for name, ok, _t in items if not ok} <= {'Sensor timing'} | {n for n, _ok, _t in items if 'Hidden' in n or 'Lights' in n}
    assert [name for name, ok, _t in items if name in ('ERM motors', 'LRA tones (played path)') and not ok] == []
    assert min(w for _s, _a, w, _side in rig.holds if w) >= run.SEATED_WEAK_MIN - 1e-9


def test_a_motor_the_controllers_sensors_cannot_measure_seated_is_no_fail_where_the_phone_reads_it(monkeypatch):
    from tests.test_seat_shaker_seated import with_phone
    rig = with_phone(Logged(top_hz=(40.0, 56.0), through=0.0, full=(0.001, 0.001)))     # (the body takes the pad's motion: its sensors see almost nothing)
    rig.weak_min = run.SEATED_WEAK_MIN
    # (the phone reads the steps: the fake record of the run's own sensor is as damped as it is, so the phone's reading is stood in for)
    monkeypatch.setattr(run, '_phone_steps', lambda rig_, log, out, minimum=None: {label: True for label, *_rest in log})
    items = {name: ok for name, ok, _t in run.check(rig, out=lambda line: None, seated=True)}
    assert items['ERM motors'] and items['LRA tones (played path)']
    monkeypatch.setattr(run, '_phone_steps', lambda rig_, log, out, minimum=None: {label: False for label, *_rest in log})
    assert not {name: ok for name, ok, _t in run.check(with_phone(Logged(top_hz=(40.0, 56.0), through=0.0, full=(0.001, 0.001))), out=lambda line: None, seated=True)}['ERM motors']


def test_the_real_rig_logs_what_it_drives_and_refuses_a_weak_step_under_the_floor():
    class Out:
        def __init__(self):
            self.calls = []

        def set(self, *a):
            self.calls.append(a)

        def close(self, wait=False):
            pass
    now = [0.0]
    rig = run.Rig(erm=Out(), hd=Out(), clock=lambda: now[0])
    rig.weak_min = run.SEATED_WEAK_MIN
    with pytest.raises(ValueError):
        rig.hold(0.1, weak=0.5)
    assert rig.drive_log == []
    rig.weak_min = 0.0
    now[0] = 5.0
    with pytest.raises(ValueError):                                  # (the clock never moves: the hold would not end; the guard raises first for a long one)
        rig.hold(2.0, strong=0.5)
    assert rig.drive_log == []


def test_the_plan_lengths_are_the_plays_and_the_whole_is_within_twelve_minutes():
    from tests.test_seat_shaker_seated import with_phone
    plan = run.plan_seconds()
    assert plan['total'] <= 12 * 60.0 and 'check' in plan['text'] and 'interactions' in plan['text']
    rig = with_phone(Logged(top_hz=(40.0, 56.0)))
    rig.weak_min = run.SEATED_WEAK_MIN
    run.check(rig, out=lambda line: None, seated=True)
    check_s = sum(h[0] for h in rig.holds)
    rig = with_phone(Logged(top_hz=(40.0, 56.0)))
    rig.weak_min = run.SEATED_WEAK_MIN
    run.interact(rig, out=lambda line: None, repeats=run.SEATED_INTERACT_REPEATS, seed=3)
    interact_s = sum(h[0] for h in rig.holds)
    rig = with_phone(Logged(top_hz=(40.0, 56.0)))
    run.run(rig, out=lambda line: None, seated=True)
    run_s = sum(h[0] for h in rig.holds)
    for name, played in (('check', check_s), ('interact', interact_s), ('run', run_s)):
        assert played <= run.PLAN_S[name] <= 1.3 * played + 15.0, (name, played, run.PLAN_S[name])
    assert run.plan_seconds(True, False, False)['total'] == run.PLAN_S['check'] and run._minutes(610) == '10:10 min'


def test_the_default_run_is_the_seated_one_with_the_plan_and_the_countdown_and_empty_is_the_old_one(tmp_path, monkeypatch):
    from tests.test_seat_shaker_cal import _ExitRig, _stored_phone
    target = {'name': 'Pad', 'event': '/dev/input/event17', 'imu': '/dev/input/event24', 'ids': (0x054c, 0x05c4, 'aa'), 'key': 'k'}
    monkeypatch.setattr(run, 'LOG', str(tmp_path / 'latest.log'))
    monkeypatch.setattr(run, 'find', lambda *a: {'erm': target, 'hd': None})
    monkeypatch.setattr(run, 'shaker_running', lambda: False)
    monkeypatch.setattr(run, 'CHECK_STAMP', str(tmp_path / 'check-passed'))
    monkeypatch.setattr(run, 'SEATED_COUNTDOWN_S', 0.0)
    _stored_phone(monkeypatch)
    cal.use(str(tmp_path / 'cal.json'))
    calls = []
    rig = _ExitRig(lambda: None)
    monkeypatch.setattr(run, 'open_rig', lambda *a, **k: rig)
    monkeypatch.setattr(run, 'check', lambda r, out, state=None, seated=False: calls.append(('check', seated, r.weak_min)) or [])
    monkeypatch.setattr(run, 'interact', lambda r, out, record=None, repeats=None, **kw: calls.append(('interact', repeats)) or {'sum': None})
    monkeypatch.setattr(run, 'run', lambda r, out, seated=False, record=None: calls.append(('run', seated, bool(record))) or ({}, None, []))
    monkeypatch.setattr(cal, 'store', lambda *a, **k: {'devices': {}})
    assert run.main(['--no-store']) == 0
    text = (tmp_path / 'latest.log').read_text()
    assert calls == [('check', True, run.SEATED_WEAK_MIN), ('interact', run.SEATED_INTERACT_REPEATS), ('run', True, True)]
    assert 'Seated calibration plan' in text and 'Sit still on the chair, feet down, hands off' in text and 'starting in 0 s' in text
    calls.clear()
    (tmp_path / 'check-passed').write_text('x')
    assert run.main(['--empty', '--no-store']) == 0
    assert calls == [('run', False, False)] and 'Seated calibration plan' not in (tmp_path / 'latest.log').read_text()
    cal.use(None)
