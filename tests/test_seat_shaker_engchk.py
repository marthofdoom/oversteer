"""The seated engine check (scripts/seat-shaker-calibrate.py --engine-check): the shaker's own engine mapping on synthetic frames, played in five output
configurations, read on the phone aligned by the schedule. A fake rig and phone (a virtual clock, no device, no network)."""
import types

import numpy as np
import pytest

from oversteer import seat_shaker as ss
from oversteer import seat_shaker_calrun as run
from oversteer import seat_shaker_cal as cal
from oversteer import seat_shaker_engchk as chk
from oversteer import seat_shaker_phone as ph
from tests.test_seat_shaker_seatedrun import drive_record

SETTINGS = {'engine': 100, 'traction': 100, 'crossover': 80.0, 'strengths': {}, 'outputs': ('pad:', 'hd')}
RIGHT, LEFT = 0.4, 0.6                      # the fake body's mg per unit of amplitude of each actuator (the right is the weak side)


def fake_pad():
    return types.SimpleNamespace(curves=(None, None), starts=(0.45, 0.2), feel=None, knee=None, xmax=1.0, top=0.0, clunk=True, rig={'motors': 2.0, 'pair': 2.0})


class FakePhone:
    """phone.start / finish on the rig's clock: a record with a 150 Hz vibration of what the fake body would give for each hold."""

    def __init__(self, rig, noise_mg=1.0, refuse=False):
        self.rig, self.noise_mg, self.refuse = rig, noise_mg, refuse
        self.started = self.last = None
        self.offset = 0.3

    def start(self):
        t = self.rig.now
        self.started = (t, t + 0.1)
        self.zero = t - self.offset
        return True

    def finish(self):
        windows, tones = [], []
        for t0, t1, strong, weak, pair in self.rig.events:
            if not (strong or weak or pair):
                continue
            mg = 100.0 * strong * 0.2 + sum(k * s[1] for k, s in zip((LEFT * 100.0, RIGHT * 100.0), pair or (None, None)) if s)
            windows.append((t0, t1))
            tones.append((150.0, 0.0 if self.refuse else mg))
        end = self.rig.now - self.zero + 3.0
        self.last = drive_record(windows, tones, end, self.zero, noise_mg=self.noise_mg)
        return self.last


class FakeRig:
    def __init__(self, pad=True, noise_mg=1.0, refuse=False):
        self.now, self.events, self.drive_log, self.weak_min = 100.0, [], [], run.SEATED_WEAK_MIN
        self.erm = fake_pad() if pad else None
        self.hd = object()
        self.phone = FakePhone(self, noise_mg, refuse)
        self.silenced = 0
        self.hd_item = None

    def has(self, which):
        return (self.erm if which == 'erm' else self.hd) is not None

    def stream(self, which):
        return None

    def hold(self, seconds, strong=0.0, weak=0.0, side=None, pair=None):
        if (strong or weak or side or pair) and seconds > run.MAX_ON:
            raise ValueError("a test signal longer than MAX_ON")
        run.Rig._weak_ok(self, weak)
        start = self.now
        if strong or weak or side or pair:
            self.drive_log.append((start, start + seconds))
        self.events.append((start, start + seconds, strong, weak, pair))
        self.now += seconds
        return start

    def silence(self):
        self.silenced += 1


@pytest.fixture(autouse=True)
def quick(monkeypatch):
    monkeypatch.setattr(run, 'SEATED_COUNTDOWN_S', 0.0)


def checked(rig=None, **kw):
    rig = rig or FakeRig(**kw)
    lines = []
    plan, result = chk.check(rig, SETTINGS, lines.append, record=None)
    return rig, plan, result, lines


def test_the_plan_is_the_synths_own_mapping_with_todays_routing_and_about_three_minutes():
    chain = chk.Chain(SETTINGS, fake_pad())
    plan = chk.build_plan(chain)
    assert chain.pad_route == 'low' and chain.hd_route == 'high'
    assert len(plan['rows']) == 13 and plan['rows'][-1]['throttle'] == 0.0 and plan['rows'][0]['rpm'] == 900.0 and plan['rows'][-2]['rpm'] == 8000.0
    top = plan['rows'][-2]
    assert top['hz'] == pytest.approx(8000.0 / 60.0 * 2.0) and top['side'][0] <= 300.0 and top['side'][1] > 0.0      # (the firing frequency, inside ENGINE_HZ; the Switch plays what is over the crossover)
    assert 120.0 <= chk.plan_seconds(plan) + 5.0 <= 240.0                                       # (the mix and the pad are skipped where one is zero: about 2 minutes 15)
    assert all(s['config'] in chk.CONFIGS for s in plan['steps']) and {s['config'] for s in plan['steps']} == set(chk.CONFIGS)
    rows = {r['rpm']: r for r in plan['rows'] if r['throttle']}
    assert rows[8000.0]['side'][1] > rows[2100.0]['side'][1] and rows[8000.0]['played'] > rows[2100.0]['played']
    idle = plan['rows'][-1]
    assert (idle['side'] is None or idle['side'][1] < top['side'][1]) and idle['pad'] is not None


def test_right_and_left_get_the_same_amplitude_as_both_with_no_compensation():
    plan = chk.build_plan(chk.Chain(SETTINGS, fake_pad()))
    step = next(s for s in plan['steps'] if s['config'] == 'both' and plan['rows'][s['row']]['rpm'] == 5600.0 and plan['rows'][s['row']]['throttle'])
    both = chk.commands(plan, step)
    right, left = chk.commands(plan, dict(step, config='right')), chk.commands(plan, dict(step, config='left'))
    assert both[2][0] == both[2][1] == right[2][1] == left[2][0] and right[2][0] is None and left[2][1] is None
    assert both[:2] == right[:2] == left[:2] == (0.0, 0.0)
    pad, mix = chk.commands(plan, dict(step, config='pad')), chk.commands(plan, dict(step, config='mix'))
    assert pad[2] is None and pad[:2] == mix[:2] and mix[2] == both[2]


def test_the_hard_rules_hold_for_every_hold_played():
    rig, plan, _result, _lines = checked()
    assert rig.silenced >= 1
    for t0, t1, strong, weak, pair in rig.events:
        driven = strong or weak or pair
        assert not driven or (t1 - t0 <= run.MAX_ON and t1 - t0 <= chk.HOLD_S + 1e-9)
        assert not weak or 0.75 - 1e-9 <= weak <= 1.0
        assert strong <= 1.0
        for side in pair or ():
            assert side is None or max(side[1], side[3]) <= 1.0
    # a pad's motor rests at least as long as it ran
    runs = []                                                                     # (the onset step's two segments run on as one: the rest follows the pair)
    for ev in rig.events:
        if runs and (ev[2] or ev[3]) and (runs[-1][2] or runs[-1][3]) and abs(runs[-1][1] - ev[0]) < 0.05:
            runs[-1] = (runs[-1][0], ev[1], ev[2], ev[3], ev[4])
        else:
            runs.append(ev)
    for (t0, t1, strong, weak, _pair), (r0, r1, *_rest) in zip(runs, runs[1:]):
        if strong or weak:
            assert r1 - r0 >= t1 - t0 - 1e-9 and not (_rest[0] or _rest[1] or _rest[2])
    assert chk.plan_seconds(plan) - chk.PHONE_S == pytest.approx(rig.now - 100.0, abs=0.01)


def test_the_rules_are_checked_before_anything_is_played():
    plan = chk.build_plan(chk.Chain(SETTINGS, fake_pad()))
    for change in ({'hold': 1.6}, {'rest': 0.5, 'config': 'mix'}):
        bad = dict(plan, steps=[dict(plan['steps'][-1], **change)])
        with pytest.raises(ValueError):
            chk.validate(bad)
    weak = dict(plan, rows=[dict(plan['rows'][0], pad=[0.5, 0.5])], steps=[{'row': 0, 'config': 'pad', 'hold': 1.4, 'rest': 1.4}])
    with pytest.raises(ValueError, match="weak motor"):
        chk.validate(weak)
    over = dict(plan, rows=[dict(plan['rows'][0], side=[200.0, 0.6, 320.0, 0.0])], steps=[{'row': 0, 'config': 'both', 'hold': 1.4, 'rest': 0.9}])
    with pytest.raises(ValueError, match="stored limit"):
        chk.validate(over, lambda hz: 0.5)
    chk.validate(over, lambda hz: 0.7)
    rig = FakeRig()
    with pytest.raises(ValueError):
        chk.play(rig, dict(weak, steps=[{'row': 0, 'config': 'pad', 'hold': 1.4, 'rest': 1.4}]))
    assert rig.silenced == 1                                                      # (silence in the finally)


def test_the_stored_limits_cap_the_amplitudes(monkeypatch):
    item = {'limits': [[100.0, 0.3, 1.0], [320.0, 0.3, 1.0]]}
    chain = chk.Chain(SETTINGS, fake_pad(), item)
    plan = chk.build_plan(chain)
    sides = [r['side'] for r in plan['rows'] if r['side']]
    assert sides and all(s[1] <= 0.3 + 1e-9 for s in sides) and all(r['cap'] == pytest.approx(0.3) for r in plan['rows'] if r['side'])
    chk.validate(plan, chain.limit)


def test_the_table_reads_each_configuration_at_the_body_and_the_summary_gives_the_ratios():
    rig, plan, result, lines = checked()
    text = '\n'.join(lines)
    assert 'Engine check plan' in text and 'about' in text and 'Sit still on the chair' in text and 'aligned by the schedule' in text
    i = next(i for i, r in enumerate(plan['rows']) if r['rpm'] == 7000.0 and r['throttle'])
    j = next(j for j, r in enumerate(plan['rows']) if r['rpm'] == 2100.0 and r['throttle'])
    both, right, left = (result['readings'][(i, c)] for c in ('both', 'right', 'left'))
    amp = plan['rows'][i]['side'][1]
    assert both == pytest.approx(100.0 * (LEFT + RIGHT) * amp, rel=0.2)
    assert right / both == pytest.approx(RIGHT / (LEFT + RIGHT), abs=0.08) and left / both == pytest.approx(LEFT / (LEFT + RIGHT), abs=0.08)
    assert result['readings'][(j, 'mix')] is not None and result['readings'][(j, 'pad')] is not None
    assert any(l.startswith('  {:>10} {:7.1f}'.format('7000', 7000.0 / 30.0)) for l in lines)            # (the row: rpm and the firing frequency)
    assert 'right/both' in text and 'conservative' in text and 'Right alone is under 80 % of both at' in text and 'headroom' in text and 'x' in text


def test_the_headroom_line_says_how_much_the_cap_could_make_up_assuming_linear():
    _rig, plan, result, lines = checked()
    row = next(l for l in lines if '7000' in l and 'cap ' in l)
    assert 'x' in row and '% of both' in row
    i = next(i for i, r in enumerate(plan['rows']) if r['rpm'] == 7000.0 and r['throttle'])
    side = plan['rows'][i]['side']
    factor = plan['rows'][i]['cap'] / side[1]
    assert 'x{:.2f}'.format(factor) in row


def test_nothing_is_stored_and_the_record_and_schedule_are_saved_and_read_again(tmp_path, monkeypatch):
    cal.use(str(tmp_path / 'cal.json'))
    try:
        rig = FakeRig()
        path = str(tmp_path / 'engine-check-test.npz')
        lines = []
        plan, result = chk.check(rig, SETTINGS, lines.append, record=path)
        assert not (tmp_path / 'cal.json').exists()
        assert chk.is_record(path) and not chk.is_record(str(tmp_path / 'nope.npz'))
        again = []
        plan2, result2 = chk.reanalyse(path, again.append)
        assert {tuple(k) if not isinstance(k, tuple) else k: v for k, v in result2['readings'].items()} == pytest.approx(result['readings'], rel=1e-6)
        assert [l for l in again if 'Right alone' in l] == [l for l in lines if 'Right alone' in l]
        assert run._reanalyse(path, False, again.append) == 0 and not (tmp_path / 'cal.json').exists()
    finally:
        cal.use(None)


def test_a_record_the_schedule_cannot_place_is_refused_not_read_on_a_controllers_sensor():
    with pytest.raises(RuntimeError, match="could not be aligned"):
        checked(refuse=True)                                                  # (the phone saw nothing of the holds)


def test_a_noisy_rest_is_refused_over_4_mg():
    with pytest.raises(RuntimeError, match="over 4 mg"):
        checked(noise_mg=6.0)


def test_a_phone_that_does_not_start_plays_nothing():
    rig = FakeRig()
    rig.phone.start = lambda: False
    with pytest.raises(RuntimeError, match="did not start"):
        chk.check(rig, SETTINGS, lambda line: None)
    assert rig.events == []


def test_the_pad_less_rig_plays_the_switch_only_and_a_silent_engine_is_refused():
    rig, plan, _result, _lines = checked(pad=False)
    assert plan['configs'] == ['both', 'right', 'left'] and all(not (e[2] or e[3]) for e in rig.events)
    with pytest.raises(RuntimeError, match="0 %"):
        chk.check(FakeRig(), dict(SETTINGS, engine=0), lambda line: None)


def test_main_dispatches_and_refuses_without_a_phone_or_the_switch(tmp_path, monkeypatch):
    monkeypatch.setattr(run, 'LOG', str(tmp_path / 'latest.log'))
    target = {'name': 'Pro', 'event': '/dev/input/event9', 'hidraw': '/dev/hidraw3', 'imu': None, 'ids': (0x057e, 0x2009, 'aa'), 'key': 'k'}
    monkeypatch.setattr(run, 'find', lambda *a: {'erm': None, 'hd': target})
    monkeypatch.setattr(run, 'shaker_running', lambda: False)
    opened = []
    monkeypatch.setattr(run, 'open_rig', lambda *a, **k: opened.append(1))
    assert run.main(['--engine-check']) == 2 and opened == []
    assert 'phone' in (tmp_path / 'latest.log').read_text()
    monkeypatch.setattr(run, 'find', lambda *a: {'erm': target, 'hd': None})
    assert run.main(['--engine-check', '--phone', 'http://192.168.1.20:8080']) == 2 and opened == []
    assert run.main(['--engine-check', '--store', '--phone', 'http://192.168.1.20:8080']) == 2
