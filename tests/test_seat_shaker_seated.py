"""The seated pass (seat_shaker_calrun.seated, --seated): refused without the empty chair's calibration, the weak motor never between 0 and 0.75, the
on/rest rules, 'sit still', the storage merge (the empty chair's keys stay), and the readers' precedence (seated for what is felt, the lower of the two for limits).
A fake rig and phone, no device, no network."""
import copy
import functools

import numpy as np
import pytest

from oversteer import seat_shaker as ss
from oversteer import seat_shaker_cal as cal
from oversteer import seat_shaker_calrun as run
from oversteer import seat_shaker_phone as ph
from tests.test_seat_shaker_cal import FakeRig
from tests.test_seat_shaker_phone import FakePhone, phone_record

QUIET = dict(out=lambda line: None)


def with_phone(rig):
    rig.models = {'erm': '054c:05c4', 'hd': '057e:2009'}
    rig.phone = ph.Phone('http://192.168.1.20:8080', opener=FakePhone(lambda: phone_record(rig.stream('erm'), offset=rig.stream('erm').t[0] + 2.0)),
                         out=lambda line: None)
    return rig


class LoudAfter(FakeRig):
    """A rig whose sensors get louder after `after` holds: the person starts to fidget."""

    def __init__(self, after, loud, **kw):
        super().__init__(**kw)
        self.after, self.loud, self.quiet = after, loud, self.noise

    def hold(self, *a, **kw):
        self.noise = self.loud if len(self.holds) >= self.after else self.quiet
        return super().hold(*a, **kw)


@functools.lru_cache(maxsize=1)
def empty_chair():
    """The empty chair's whole calibration (results of run.run with a phone), as it would be stored."""
    rig = with_phone(FakeRig(top_hz=(40.0, 56.0)))
    results, _pair, _notes = run.run(rig, out=lambda line: None)
    return results


def stored():
    return {which: copy.deepcopy(item) for which, item in empty_chair().items()}


def seated_run(rig=None, items=None):
    rig = with_phone(rig or FakeRig(top_hz=(40.0, 56.0)))
    lines = []
    got = run.seated(rig, items or stored(), out=lines.append)
    return rig, lines, got


@pytest.fixture(scope='module')
def done():
    return seated_run()


def test_the_empty_chairs_run_stores_the_phones_noise_for_the_seated_pass_to_hold_its_rests_against():
    for item in empty_chair().values():
        assert item['phone_noise']['a'] > 0.0 and 0.0 < item['phone_noise']['a_hp'] <= item['phone_noise']['a'] * 1.01 and item['phone_noise']['rate'] > 300.0


def test_without_an_empty_chair_calibration_the_pass_refuses_and_plays_nothing():
    rig = with_phone(FakeRig())
    with pytest.raises(RuntimeError, match="empty-chair calibration"):
        run.seated(rig, {'erm': None, 'hd': None}, out=lambda line: None)
    assert rig.holds == []


def test_main_refuses_without_a_stored_empty_chair_calibration_and_opens_nothing(monkeypatch, tmp_path):
    cal.use(str(tmp_path / 'cal.json'))
    target = {'name': 'Pad', 'event': '/dev/input/event17', 'imu': '/dev/input/event24', 'ids': (0x054c, 0x05c4, 'aa'), 'key': 'k'}
    opened = []
    monkeypatch.setattr(run, 'LOG', str(tmp_path / 'latest.log'))
    monkeypatch.setattr(run, 'find', lambda *a: {'erm': target, 'hd': None})
    monkeypatch.setattr(run, 'shaker_running', lambda: False)
    monkeypatch.setattr(run, 'open_rig', lambda *a, **k: opened.append(1))
    assert run.main(['--seated', '--phone', 'http://192.168.1.20:8080']) == 2
    assert opened == [] and 'needs the empty-chair calibration' in (tmp_path / 'latest.log').read_text()
    assert run.main(['--seated', '--check', '--phone', 'http://192.168.1.20:8080']) == 2
    cal.use(None)


def test_the_weak_motor_is_never_played_between_0_and_0_75_and_each_step_has_a_rest_as_long(done):
    rig, _lines, _got = done
    weak = [w for _s, a, w, _side in rig.holds if w]
    assert weak and min(weak) >= run.SEATED_WEAK_MIN - 1e-9 and max(weak) <= 1.0
    strong = [a for _s, a, _w, _side in rig.holds if a]
    assert strong and max(strong) <= 1.0
    for (s, a, w, side), after in zip(rig.holds, rig.holds[1:]):
        if a or w:
            assert not (a and w) and after[1:] == (0.0, 0.0, None) and after[0] >= s and s <= run.MAX_ON
        if a or w or side:
            assert s <= run.MAX_ON


def test_the_weak_motors_steps_are_refused_under_0_75_even_where_the_empty_run_stored_them():
    items = stored()
    items['erm']['motors']['weak']['steps'] = [{'m': m} for m in (0.2, 0.4, 0.6, 0.8, 1.0)]
    assert run._seated_steps(items['erm'], 1) == [0.8, 1.0]
    items['erm']['motors']['weak']['steps'] = [{'m': 0.3}]
    assert run._seated_steps(items['erm'], 1) == list(run.SEATED_WEAK)


def test_the_sweep_is_per_side_in_quarter_octaves_without_top_tones_and_the_whole_pass_is_about_two_minutes(done):
    rig, _lines, (got, _notes) = done
    tones = [h for h in rig.holds if h[3]]
    assert all(h[0] == run.MAX_ON for h in tones)                     # (no HD_ON top tones)
    freqs = got['hd']['sweep_grid']
    assert 12 <= len(freqs) <= 16 and freqs[0] == pytest.approx(40.0, rel=0.04) and freqs[-1] <= 340.0 * 1.01
    assert set(got['hd']['sweep_sides']) == {'left', 'right', 'both'}
    assert len(tones) == len(freqs) * 3
    assert sum(h[0] for h in rig.holds) <= 160.0                       # (2.5 minutes and the 200 and 213 Hz rows)
    assert all(a <= run.SWEEP_AMP + 1e-9 for _s, _a, _w, side in rig.holds if side for a in (side[1],))


def test_the_outputs_are_silenced_where_the_pass_raises():
    rig = with_phone(FakeRig(top_hz=(40.0, 56.0)))
    calls = []
    original = rig.hold

    def hold(*a, **kw):
        if len(rig.holds) == 5:
            raise OSError(19, 'gone')
        return original(*a, **kw)
    rig.hold = hold
    rig.silence = lambda: calls.append('silent')
    with pytest.raises(OSError):
        run.seated(rig, stored(), out=lambda line: None)
    assert calls == ['silent']


def test_every_seated_reading_is_logged_and_compared_with_the_empty_chair(done):
    _rig, lines, (got, _notes) = done
    assert any(l.startswith('  response both ') for l in lines) and any(l.startswith('  seated / empty both ') for l in lines)
    assert any(l.startswith('Seated over empty, both:') for l in lines) and any('Seated over empty, strong motor' in l for l in lines)
    assert any(l.startswith('  seated strong ') for l in lines)
    both = got['hd']['sweep_sides']['both']
    assert both['ratio'] and all(r > 0.0 for _hz, r in both['ratio'])
    assert got['erm']['motors']['strong']['ratio'] or got['erm']['motors']['strong']['curve'] is None


def test_the_seated_entries_hold_the_floors_the_pads_steps_with_spin_and_a_curve_where_felt(done):
    _rig, _lines, (got, _notes) = done
    assert got['hd']['floors']['low'] and got['hd']['limits'] == []
    assert [hz for hz, _a in got['hd']['floors']['low']] == [hz for hz, _a in empty_chair()['hd']['floors']['low']]
    for hz, floor in got['hd']['floors']['low']:
        assert 0.0 <= floor <= 0.7
    motors = got['erm']['motors']
    assert set(motors) == {'strong', 'weak'} and motors['strong']['steps']
    assert all({'m', 'seat', 'snr', 'hz', 'why'} <= set(s) for s in motors['strong']['steps'])


def test_the_pass_is_refused_where_the_person_fidgets_in_most_rests():
    rig = LoudAfter(4, 0.06, top_hz=(40.0, 56.0))
    with pytest.raises(RuntimeError, match="sit still"):
        seated_run(rig)


def test_a_few_loud_rests_refuse_those_readings_only_and_say_so():
    class Bumped(FakeRig):
        def hold(self, *a, **kw):
            self.noise = 0.06 if 60 <= len(self.holds) < 64 else 0.001
            return super().hold(*a, **kw)
    _rig, lines, (got, notes) = seated_run(Bumped(top_hz=(40.0, 56.0)))
    assert any(l.startswith('  refused (') for l in lines) and any('sit still' in n for n in notes)
    rows = [r for side in got['hd']['sweep_sides'].values() for r in side['rows']]
    assert any(r[4] == 'sitting' for r in rows) and any(r[4] != 'sitting' for r in rows)


def test_a_file_without_the_stored_phone_noise_holds_the_rests_against_the_opening_rest():
    items = stored()
    for item in items.values():
        del item['phone_noise']
    _rig, lines, (got, _notes) = seated_run(items=items)
    assert any('is not stored' in l for l in lines) and got['hd'] and got['erm']


# -- the file and the readers --

def merged(tmp_path, seated_entries):
    cal.use(str(tmp_path / 'cal.json'))
    keyed = {'pad': dict(empty_chair()['erm'], name='Pad'), 'switch': dict(empty_chair()['hd'], name='Switch')}
    cal.store(copy.deepcopy(keyed), None)
    return keyed, cal.store_seated(seated_entries)


def test_the_storage_merges_the_seated_entry_and_keeps_every_empty_chair_key_and_the_history(tmp_path, done):
    _rig, _lines, (got, _notes) = done
    try:
        keyed, _ = merged(tmp_path, {'switch': got['hd'], 'pad': got['erm']})
        before = cal.load(fresh=True)
        after = cal.store_seated({'switch': got['hd']})
        for key in ('pad', 'switch'):
            for k, v in cal.load(fresh=True)['devices'][key].items():
                if k != 'seated':
                    assert before['devices'][key][k] == v
        assert after['devices']['switch']['seated']['date'] and 'floors' in after['devices']['switch']['seated']
        assert set(before['devices']['pad']) >= set(keyed['pad']) - {'name'} and after['pending'] == before['pending']
        with pytest.raises(ValueError):
            cal.store_seated({'other': got['hd']})
    finally:
        cal.use(None)


def test_the_readers_prefer_the_seated_floors_curve_and_knee_and_old_files_read_as_before(done):
    _rig, _lines, (got, _notes) = done
    erm, hd = copy.deepcopy(empty_chair()['erm']), copy.deepcopy(empty_chair()['hd'])
    plain = (cal.erm_curves(erm), cal.erm_knee(erm), cal.erm_starts(erm), cal.hd_floors(hd), cal.hd_limits(hd))
    assert plain == (cal.erm_curves(dict(erm)), cal.erm_knee(dict(erm)), cal.erm_starts(dict(erm)), cal.hd_floors(dict(hd)), cal.hd_limits(dict(hd)))
    seated_hd = dict(hd, seated={'floors': {'low': [[50.0, 0.31], [100.0, 0.22], [200.0, 0.4]]}})
    assert cal.hd_floors(seated_hd)['low'] == ((50.0, 0.31), (100.0, 0.22), (200.0, 0.4)) and cal.hd_floors(seated_hd)['high'] == cal.hd_floors(hd)['high']
    seated_erm = dict(erm, seated={'motors': {'strong': {'curve': [[0.5, 100.0], [0.8, 150.0], [1.0, 220.0]]}}, 'knee': {'share': 0.8}})
    strong, weak = cal.erm_curves(seated_erm)
    assert strong[-1] == (1.0, 220.0) and weak == cal.erm_curves(erm)[1] and cal.erm_knee(seated_erm) == 0.8
    assert cal.erm_starts(seated_erm) == cal.erm_starts(erm)                       # (the motor's own turning threshold)


def test_a_seated_curve_never_starts_under_the_empty_chairs_start():
    erm = {'motors': {'strong': {'start': 0.5, 'curve': [[0.5, 100.0], [1.0, 200.0]]}},
           'seated': {'motors': {'strong': {'curve': [[0.3, 100.0], [0.7, 160.0], [1.0, 190.0]]}}}}
    curve = cal.erm_curves(erm)[0]
    assert curve[0][0] == pytest.approx(0.5) and curve[0][1] == pytest.approx(130.0) and curve[-1] == (1.0, 190.0)
    erm['seated']['motors']['strong']['curve'] = [[0.6, 100.0], [1.0, 190.0]]
    assert cal.erm_curves(erm)[0][0] == (0.6, 100.0)


def test_the_limits_are_the_lower_of_the_empty_and_the_seated_per_frequency():
    hd = {'limits': [[100.0, 0.8, 0.9], [200.0, None, None], [300.0, 0.7, 0.8]], 'sweep_sides': {'both': {'limits': [[100.0, 0.85, 0.9]]}}}
    base = dict(cal.hd_limits(hd))
    assert base == {100.0: 0.8, 200.0: 1.0, 300.0: 0.7}
    hd['seated'] = {'limits': [[100.0, 0.6], [200.0, 0.9], [300.0, 0.95], [150.0, None]], 'sweep_sides': {'left': {'limits': [[300.0, 0.5]]}}}
    got = dict(cal.hd_limits(hd))
    assert got == {100.0: 0.6, 200.0: 0.9, 300.0: 0.5}
    assert dict(cal.hd_limits(hd, side='both')) == {100.0: 0.6, 200.0: 0.9, 300.0: 0.7}


def test_a_malformed_seated_part_leaves_the_empty_chairs_readings():
    hd = {'limits': [[100.0, 0.8, 0.9]], 'floors': {'low': [[50.0, 0.3]]}, 'seated': 'garbage'}
    assert cal.hd_limits(hd) == ((100.0, 0.8),) and cal.hd_floors(hd) == {'low': ((50.0, 0.3),)}
    hd['seated'] = {'floors': 5, 'limits': 7, 'motors': 3, 'knee': 'x'}
    assert cal.hd_floors(hd) == {'low': ((50.0, 0.3),)} and cal.erm_curves(hd) == (None, None) and cal.erm_knee(hd) is None


def test_the_high_pass_takes_off_a_persons_slow_movement_and_keeps_a_motors_spin():
    t = np.arange(0.0, 3.0, 1.0 / 414.0)
    slow = np.stack([0.5 * np.sin(2 * np.pi * 1.5 * t)] * 3, axis=1)
    spin = np.stack([0.2 * np.sin(2 * np.pi * 40.0 * t)] * 3, axis=1)
    flat = cal.Stream(t, slow, np.zeros_like(slow))
    both = cal.Stream(t, slow + spin, np.zeros_like(slow))
    inner = lambda s: cal.highpass(s).cut(0.4, 2.6)
    assert cal.rms(inner(flat)) < 0.05 * cal.rms(flat)
    assert cal.rms(inner(both)) == pytest.approx(cal.rms(cal.Stream(t, spin, np.zeros_like(spin)).cut(0.4, 2.6)), rel=0.05)


def test_the_seated_curve_starts_between_two_steps_and_none_where_nothing_is_felt():
    rows = [{'m': m, 'seat': s} for m, s in ((0.3, 40.0), (0.5, 80.0), (0.6, 120.0), (0.8, 160.0), (1.0, 200.0))]
    curve, start, why = cal.seated_curve(rows)
    assert why is None and start == pytest.approx(0.5 + 0.1 * 20.0 / 40.0) and curve[0] == [start, ss.FEEL_MG] and curve[-1] == [1.0, 200.0]
    assert cal.seated_curve([{'m': 0.5, 'seat': 40.0}, {'m': 1.0, 'seat': 60.0}])[0] is None
    assert cal.seated_curve([{'m': 0.5, 'seat': 150.0}, {'m': 1.0, 'seat': None}])[0] is None


def test_the_rests_are_long_enough_to_be_read_after_the_ringing_and_the_pads_rest_is_as_long_as_its_step(done):
    rig, _lines, _got = done
    assert run.SEATED_ERM_OFF >= run.ERM_ON and run.SEATED_REST_ERM[0] >= 0.6 and run.SEATED_REST_ERM[1] <= run.SEATED_ERM_OFF
    assert run.SEATED_REST_TONE[0] >= 0.6 and run.SEATED_REST_TONE[1] <= run.SEATED_HD_OFF
    tones = [after[0] for h, after in zip(rig.holds, rig.holds[1:]) if h[3]]
    assert tones and min(tones) >= run.SEATED_HD_OFF - 1e-9


def test_a_seated_curve_goes_on_over_a_step_that_was_not_read_where_its_neighbours_were():
    rows = [{'m': m, 'seat': s} for m, s in ((0.5, 120.0), (0.6, None), (0.7, 160.0), (0.8, 180.0), (1.0, 200.0))]
    curve, start, why = cal.seated_curve(rows)
    assert why is None and curve and dict((m, v) for m, v in curve)[0.6] == pytest.approx(140.0)
    rows[-1]['seat'] = None                                               # (the top unread: nothing above to interpolate to)
    assert cal.seated_curve(rows)[0] is None or cal.seated_curve(rows)[2] is None


def test_the_seated_floor_is_the_empty_floor_shifted_by_the_shape_of_the_seated_response_not_its_level():
    empty = [[50.0, 0.2], [70.0, 0.3], [100.0, 0.5], [200.0, 0.6]]
    # a seat that shows a tenth of the bare seat's everywhere keeps the empty floors (the 100 mg rule is not applied to it)
    flat = {hz: (a, flags) for hz, a, flags, _r in cal.seated_floors(empty, [[40.0, 0.1], [80.0, 0.1], [160.0, 0.1]], [40.0, 80.0, 160.0, 320.0])}
    assert flat[50.0][0] == pytest.approx(0.2) and flat[70.0][0] == pytest.approx(0.3) and flat[100.0] == (0.5, []) and flat[200.0] == (0.6, [])
    # where the shape dips (80 Hz at half the median) the floor is NOT raised (the shape only lowers or keeps)
    dip = {hz: (a, flags) for hz, a, flags, _r in cal.seated_floors(empty, [[40.0, 0.1], [80.0, 0.05], [160.0, 0.1], [320.0, 0.1]], [40.0, 80.0, 160.0, 320.0])}
    assert dip[100.0][0] <= 0.5 and dip[200.0][0] == pytest.approx(0.6)                   # (100 Hz between the dip and 160: a ratio under the median; 200 Hz between 160 and 320: at it)
    assert all(f == [] for _hz, _a, f, _r in cal.seated_floors(empty, [[80.0, 0.001], [160.0, 0.1], [320.0, 0.1], [40.0, 0.1], [20.0, 0.1]], [20.0, 40.0, 80.0, 160.0, 320.0]))
    # (a frequency whose neighbours were not both read keeps the empty chair's)
    assert {hz: (a, f) for hz, a, f, _r in cal.seated_floors(empty, [[40.0, 0.1], [80.0, 0.1]], [40.0, 80.0, 160.0])}[200.0] == (0.6, [])


def test_the_entry_key_is_the_one_the_calibration_was_found_under_where_the_address_differs():
    data = {'devices': {'054c:05c4:aa': {}, '057e:2009:bb': {}, '057e:2009:cc': {}}}
    assert cal.entry_key(data, 0x054c, 0x05c4, '') == '054c:05c4:aa' and cal.entry_key(data, 0x054c, 0x05c4, 'zz') is None
    assert cal.entry_key(data, 0x057e, 0x2009, '') is None and cal.entry_key(data, 0x057e, 0x2009, 'cc') == '057e:2009:cc'


def test_the_pass_refuses_up_front_where_the_phone_does_not_start_and_plays_nothing():
    rig = with_phone(FakeRig())
    rig.phone.start = lambda: False
    with pytest.raises(RuntimeError, match="did not start"):
        run.seated(rig, stored(), out=lambda line: None)
    assert rig.holds == []
