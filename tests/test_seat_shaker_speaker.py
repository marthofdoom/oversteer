"""The speaker characterization suite (scripts/seat-shaker-calibrate.py --speaker, --speaker-ab): the plan and its hard rules, the readings recovered from a
simulated chair whose emitters are known (tests/speaker_fakes.py), the jug-to-person factors, the A/B. No device, no network, nothing stored."""
import json
import math
import types

import numpy as np
import pytest

from oversteer import seat_shaker as ss
from oversteer import seat_shaker_cal as cal
from oversteer import seat_shaker_calrun as run
from oversteer import seat_shaker_speaker as sp
from tests import speaker_fakes as fk

LIMIT = lambda hz: 1.0                                   # noqa: E731


def played(seat=None, sections=sp.SECTIONS, record=None, rig=None, **options):
    rig = rig or fk.FakeRig(seat)
    lines, details = [], []
    plan, results, readings = sp.speaker(rig, LIMIT, lines.append, details.append, record, sections=sections, **dict({'seed': 7}, **options))
    return types.SimpleNamespace(rig=rig, plan=plan, results=results, readings=readings, lines=lines, details=details)


@pytest.fixture(scope='module')
def whole():
    """One whole run on the simulated chair (locked phases, linear): shared by the tests that only read it."""
    return played()


def rows(run_, section):
    return {r['key']: r for r in run_.results[section] if r.get('n')}


# ---- the plan and its rules ----

def test_the_plan_repeats_every_condition_in_one_shuffled_order_and_the_seed_makes_it_again():
    plan = sp.validate(sp.build_plan(LIMIT, fk.RATE, seed=11), LIMIT)
    again = sp.build_plan(LIMIT, fk.RATE, seed=11)
    other = sp.build_plan(LIMIT, fk.RATE, seed=12)
    assert [t['key'] for t in plan['trials']] == [t['key'] for t in again['trials']] != [t['key'] for t in other['trials']]
    counts = {}
    for t in plan['trials']:
        counts[(t['section'], t['key'])] = counts.get((t['section'], t['key']), 0) + 1
    assert all(n == sp.REPEATS[section] for (section, _key), n in counts.items())
    assert {t['section'] for t in plan['trials']} == set(sp.SECTIONS)
    order = [t['section'] for t in plan['trials']]
    assert order != sorted(order, key=sp.SECTIONS.index)                          # (shuffled across the sections, not played section by section)
    assert sorted(n for b in plan['blocks'] for n in b) == list(range(len(plan['trials'])))
    for block in plan['blocks']:
        assert sum(sum(s['s'] for s in plan['trials'][n]['segments']) + plan['trials'][n]['rest'] for n in block) <= sp.BLOCK_S + 3.0
    assert 6 * 60 <= sp.plan_seconds(plan) <= 14 * 60
    assert plan['load'] == 'jug'
    assert sp.build_plan(LIMIT, fk.RATE, seed=1, repeats=1)['repeats']['transfer'] == 1


def test_every_trial_keeps_the_hard_rules():
    plan = sp.build_plan(LIMIT, fk.RATE, seed=3)
    from oversteer.seat_shaker_hd import AMP_CEILING
    for t in plan['trials']:
        run_s = sum(s['s'] for s in t['segments'])
        assert run_s <= sp.HOLD_S + 1e-9 < run.MAX_ON and t['rest'] >= run_s - 1e-3
        for s in t['segments']:
            assert s['weak'] == 0.0 or ss.WEAK_MIN <= s['weak'] <= 1.0
            assert 0.0 <= s['strong'] <= 1.0
            if s['strong'] or s['weak']:
                assert t['rest'] >= sp.REST_PAD * run_s - 1e-3                    # (the pad rests longer than it ran)
            for side in (s['left'], s['right']):
                assert side is None or (side[1] <= AMP_CEILING and side[3] <= AMP_CEILING and side[1] + side[3] <= AMP_CEILING)


def test_no_tone_is_asked_over_the_stored_limit():
    limit = lambda hz: 0.5 if 150.0 < hz < 170.0 else 1.0                 # noqa: E731
    plan = sp.validate(sp.build_plan(limit, fk.RATE, seed=3), limit)
    amps = [amp for t in plan['trials'] for s in t['segments'] for side in (s['left'], s['right']) if side
            for hz, amp in ((side[0], side[1]), (side[2], side[3])) if 150.0 < hz < 170.0]
    assert amps and max(amps) <= 0.5
    with pytest.raises(ValueError, match='over the stored limit'):
        sp.validate(sp.build_plan(LIMIT, fk.RATE, seed=3), limit)                 # (a plan made without the limit is refused by it)


def test_a_tone_the_phone_cannot_read_is_not_played_and_one_over_its_nyquist_is_level_only():
    assert sp.refused(207.0, 414.3) and sp.refused(200.0, 414.3) and sp.refused(414.0, 414.3) and sp.refused(621.0, 414.3) and sp.refused(830.0, 414.3)
    assert not sp.refused(180.0, 414.3) and not sp.refused(320.0, 414.3) and not sp.refused(640.0, 414.3) and not sp.refused(207.0, None)
    plan = sp.build_plan(LIMIT, fk.RATE, seed=3, sections=('transfer',))
    hzs = sorted({t['read']['hz'] for t in plan['trials']})
    assert not any(sp.refused(hz, fk.RATE) for hz in hzs) and min(hzs) < 45.0 and max(hzs) > 600.0
    assert sum(1 for hz in hzs if 99.0 <= hz <= 195.0) >= 10                      # (fine where the Switch is felt and the sides cancel)
    for t in plan['trials']:
        assert t['read']['level_only'] == (t['read']['hz'] > 200.0)


@pytest.mark.parametrize('change, message', [
    (lambda t: t['segments'].append(dict(t['segments'][0], s=0.6)), 'is over'),
    (lambda t: t.update(rest=0.5), 'a rest of'),
    (lambda t: (t.update(rest=2.0), t['segments'][0].update(weak=0.5)), 'the weak motor'),
    (lambda t: (t.update(rest=2.0), t['segments'][0].update(strong=1.2)), 'the strong motor'),
    (lambda t: t['segments'][0].update(left=(160.0, 1.01, 320.0, 0.0)), 'over the stored limit'),
    (lambda t: t['segments'][0].update(left=(160.0, 0.6, 320.0, 0.6)), 'two tones together'),
    (lambda t: t['segments'][0].update(left=(30.0, 0.5, 320.0, 0.0)), 'outside the low band'),
])
def test_validate_refuses_a_plan_that_breaks_a_rule(change, message):
    plan = sp.build_plan(LIMIT, fk.RATE, seed=3, sections=('transfer',), repeats=1)
    change(plan['trials'][4])
    with pytest.raises(ValueError, match=message):
        sp.validate(plan, LIMIT)


def test_validate_refuses_a_schedule_that_would_pass_an_actuators_duty():
    plan = sp.build_plan(LIMIT, fk.RATE, seed=3, sections=('erm',), repeats=1)
    hot = dict(plan['trials'][0], segments=[sp._seg(1.35, strong=1.0)], rest=1.56)
    plan['trials'] = [dict(hot, n=k) for k in range(200)]                         # (46 % of the time at full: fine)
    sp.validate(plan, LIMIT)
    for t in plan['trials']:
        t['segments'] = [sp._seg(1.35, strong=1.0, left=(160.0, 0.95, 320.0, 0.0))]
    sp.validate(plan, LIMIT)                                                      # (the Switch at 0.95 with as long a rest: a mean square of 0.42)
    plan['trials'] = [dict(t, rest=1.0) for t in plan['trials']]
    with pytest.raises(ValueError, match='a rest of'):
        sp.validate(plan, LIMIT)
    sp_rest, sp.REST_PAD = sp.REST_PAD, 0.5
    try:
        with pytest.raises(ValueError, match='mean square'):                      # (were the rest rule ever loosened, the duty sum still refuses)
            sp.validate(plan, LIMIT)
    finally:
        sp.REST_PAD = sp_rest


def test_the_rules_are_checked_again_at_each_hold_and_the_outputs_are_silenced_whatever_happens():
    rig = fk.FakeRig()
    plan = sp.build_plan(LIMIT, fk.RATE, seed=3, sections=('transfer',), repeats=1)
    plan['trials'][2]['segments'][0]['left'] = (160.0, 1.2, 320.0, 0.0)           # (after validate: as if the plan were damaged on the way)
    with pytest.raises(ValueError):
        sp.play_block(rig, plan, plan['blocks'][0], LIMIT)
    assert rig.silenced == 1 and len(rig.drive_log) == 2 * 3                      # (the two trials before it played, nothing of the broken one)
    gone = fk.FakeRig(fail_at=4)
    with pytest.raises(OSError):
        played(rig=gone, sections=('transfer',), repeats=1)
    assert gone.silenced >= 1


def test_the_weak_motor_is_never_asked_between_zero_and_its_minimum():
    whole_plan = sp.build_plan(LIMIT, fk.RATE, seed=5)
    weak = {s['weak'] for t in whole_plan['trials'] for s in t['segments']}
    assert weak - {0.0} and min(weak - {0.0}) >= ss.WEAK_MIN


# ---- the readings ----

def test_the_transfer_is_recovered_with_its_left_right_phase(whole):
    got = rows(whole, 'transfer')
    assert len(got) >= 25
    for key, r in got.items():
        band, hz = key.split()[0], float(key.split()[1])
        left, right = (fk.level_of(fk.transfer(side, band, hz)) * 0.9 for side in ('left', 'right'))
        assert r['n'] == 3 and r['left_mg'] == pytest.approx(left, rel=0.05, abs=0.5) and r['right_mg'] == pytest.approx(right, rel=0.05, abs=0.5), key
        assert r['hz'] == pytest.approx(hz * fk.SLOW, rel=0.002)                  # (the tone is found where the controller plays it, 1.4 % low)
        both = fk.level_of(fk.transfer('left', band, hz) + fk.transfer('right', band, hz)) * 0.9
        assert r['both_mg'] == pytest.approx(both, rel=0.06, abs=0.6), key
        if left > 15.0:
            want = math.degrees(math.radians(180.0 - 150.0 * min(max((hz - 127.0) / 60.0, 0.0), 1.0)))
            assert abs((r['phase'] - want + 180.0) % 360.0 - 180.0) < 6.0, key
            assert r['phase_spread'] < 5.0 and r['superpose'] < 0.05 and r['alike'] > 0.95
            # (the stored transfer keeps the phase: its left + right is what both gave)
            t = r['transfer']
            assert sp.level(sp.c3(t['left']) + sp.c3(t['right'])) == pytest.approx(sp.level(sp.c3(t['both'])), rel=0.05)
            assert sp.level(sp.c3(t['left'])) == pytest.approx(left / 0.9, rel=0.05)
    low = [r for k, r in got.items() if k.startswith('low')]
    assert max(low, key=lambda r: r['right_mg'])['hz'] == pytest.approx(178.0 * fk.SLOW, abs=6.0)
    cancel = [r['hz'] for r in low if r['both_mg'] < max(r['left_mg'], r['right_mg']) and r['left_mg'] > 15.0]
    assert cancel and max(cancel) < 155.0 and any(110.0 < hz < 145.0 for hz in cancel)      # (the cancellation is seen where the fake has it)
    said = '\n'.join(whole.lines)
    assert 'left/right phase repeats within 25 deg at 16 of 16' in said and 'both weaker than the better side alone at' in said


def test_the_level_of_a_tone_over_the_phones_nyquist_is_read_and_its_phase_is_marked_unused(whole):
    over = [r for r in whole.results['transfer'] if r.get('n') and r['level_only']]
    assert len(over) >= 6
    for r in over:
        band, hz = r['key'].split()[0], float(r['key'].split()[1])
        assert r['right_mg'] == pytest.approx(fk.level_of(fk.transfer('right', band, hz)) * 0.9, rel=0.06)
    assert any('level only: phase not used' in line for line in whole.details)


def test_attack_and_release_are_read_from_the_same_holds(whole):
    strong = [r for r in whole.results['transfer'] if r.get('n') and r['left_mg'] > 40.0 and r['right_mg'] > 40.0]
    assert strong
    for r in strong:
        assert r['on90'] is not None and -5.0 <= r['on90'] <= 40.0 and r['off10'] is not None and 0.0 <= r['off10'] <= 40.0      # (the fake answers at once: within the envelope's 24 ms window)
        assert r['on10'] <= r['on63'] <= r['on90'] and r['off37'] <= r['off10']


def test_free_running_phases_are_seen_as_such_and_the_waveforms_still_superpose_within_a_hold():
    got = played(fk.Seat(locked=False), sections=('transfer',), repeats=4)
    wave = [r for r in got.results['transfer'] if r.get('n') and not r['level_only'] and r['left_mg'] > 15.0]
    assert sum(1 for r in wave if r['phase_spread'] > sp.PHASE_LOCKED) >= 0.7 * len(wave)
    assert all(r['superpose'] < 0.05 for r in wave)
    assert all(r['left_spread'] < 0.03 for r in wave) and sum(1 for r in wave if r['both_spread'] > 0.1) >= 0.6 * len(wave)      # (each side repeats; both does not)


def test_linearity_finds_where_the_response_leaves_the_line():
    line = played(sections=('linearity',))
    assert all('to 0.90' in part for part in line.lines[-1].split(': ', 1)[1].split('; '))
    bent = played(fk.Seat(knee=0.6), sections=('linearity',))
    assert all('to 0.50' in part or 'to 0.70' in part for part in bent.lines[-1].split(': ', 1)[1].split('; '))
    for r in bent.results['linearity']:
        if r['amps'][0] < 0.3:
            gains = [m / a for a, m in zip(r['amps'], r['mg'])]
            assert max(gains) / min(gains) < 1.03                                 # (the low steps are on the line)
    assert sp.linear_to([(0.1, 10.0), (0.2, 20.0), (0.35, 35.5), (0.5, 49.0), (0.7, 60.0), (0.9, 91.0)]) == 0.5
    assert sp.linear_to([(0.1, None), (0.2, 20.0)]) is None


def test_two_tones_on_one_actuator_show_their_products_and_how_one_frequency_on_both_bands_adds():
    got = played(fk.Seat(intermod=0.08), sections=('twotone',))
    r = rows(got, 'twotone')
    apart = [x for x in r.values() if not x['same']]
    same = [x for x in r.values() if x['same']]
    assert len(apart) == 8 and len(same) == 2
    for x in apart:
        assert x['low_keeps'] == pytest.approx(1.0, abs=0.05) and x['high_keeps'] == pytest.approx(1.0, abs=0.05)
    pair = next(x for k, x in r.items() if k.startswith('right 12'))
    product = max(pair['products'], key=lambda p: p[1])
    assert product[0] == pytest.approx(pair['high_hz'] - pair['low_hz'], abs=1.5) and product[1] == pytest.approx(0.08 * pair['high_mg'], rel=0.2) and product[2] < 0.5    # (in the middle segment only)
    for x in same:
        assert x['superpose'] < 0.05 and x['both_mg'] > max(x['low_mg'], x['high_mg']) and abs(x['phase'] - math.degrees(0.4)) < 5.0
    assert 'intermodulation at most 8%' in got.lines[-1]
    clean = played(sections=('twotone',))
    assert 'intermodulation at most 0%' in clean.lines[-1]


def test_a_detune_turns_the_left_right_phase_by_what_it_predicts():
    got = played(sections=('detune',))
    for r in got.results['detune']:
        assert r['n'] == 3 and r['steer_error'] < 25.0
        assert r['beat_top'] == pytest.approx(r['left_mg'] + r['right_mg'], rel=0.12)       # (the beat's top: the two in phase)
        assert r['beat_bottom'] < 0.5 * r['beat_top']
    assert 'it can be steered' in got.lines[-1]


def test_pad_and_switch_add_as_powers_and_the_motor_leaves_the_tone_alone(whole):
    got = rows(whole, 'padsum')
    assert len(got) == 5
    for key in ('strong 1.00 + 160.0', 'strong 0.60 + 160.0'):
        r = got[key]
        assert r['law'] == 'power' and r['together_mg'] == pytest.approx(r['power_sum'], rel=0.08)
        assert r['tone_with'] == pytest.approx(r['tone_mg'], rel=0.03) and abs(r['tone_phase']) < 5.0
    assert got['strong 1.00 + 160.0']['spin_hz'] == pytest.approx(42.0, abs=1.0)
    assert got['weak 1.00 + 160.0']['law'] == 'unclear'                           # (14 mg beside 122: the two sums are not told apart)
    both = got['strong+weak 1.00']
    assert both['last_mg'] == pytest.approx(14.0, rel=0.1) and both['law'] in ('power', 'unclear')      # (the weak motor alone comes from the erm section)
    assert sp.sum_law(100.0, 100.0, 141.0, 0.05) == 'power' and sp.sum_law(140.0, 100.0, 141.0, 0.05) == 'amplitude'
    assert sp.sum_law(70.0, 100.0, 141.0, 0.05) == 'less' and sp.sum_law(120.0, 100.0, 141.0, 0.03) == 'between' and sp.sum_law(None, 1.0, 2.0, 0.05) is None


def test_the_motors_speed_map_and_dynamics_are_read(whole):
    got = rows(whole, 'erm')
    for motor, top_hz, top_mg in (('strong', 42.0, 60.0), ('weak', 56.0, 14.0)):
        steps = [got['{} {:.2f}'.format(motor, d)] for d in sp.ERM_STEPS[motor]]
        for r, drive in zip(steps, sp.ERM_STEPS[motor]):
            speed = 0.62 + 0.38 * drive
            s = r['steady'][0]
            assert s['hz'] == pytest.approx(top_hz * speed, abs=0.6) and s['mg'] == pytest.approx(top_mg * speed ** 2, rel=0.08)
            assert s['person'] == pytest.approx(s['mg'] * 0.42)
        hzs = [r['steady'][0]['hz'] for r in steps]
        assert hzs == sorted(hzs)
        full = steps[-1]
        assert 100.0 < full['on63'] < 300.0 and 80.0 < full['off37'] < 320.0 and full['on10'] < full['on63'] < full['on90']
    up, down = got['strong 0.50>1.00'], got['strong 1.00>0.50']
    assert up['steady'][1]['hz'] == pytest.approx(42.0, abs=0.8) and 0.1 < up['pitch_settle'] < 0.6
    assert down['pitch_settle'] > up['pitch_settle']                             # (the motor coasts down slower than it is driven up)


def test_the_phones_lag_against_the_schedule_is_taken_from_the_switchs_onsets():
    got = played(fk.Seat(lag=0.03), sections=('transfer',), repeats=1)
    shifts = [float(line.split('record ')[1].split(' ms')[0]) for line in got.lines if 'against the schedule' in line]
    assert shifts and all(abs(s) < 80.0 for s in shifts)
    assert all(r['ok'] for r in got.readings)
    r = next(x for x in got.results['transfer'] if x['key'].startswith('low 178'))
    assert r['right_mg'] == pytest.approx(fk.level_of(fk.transfer('right', 'low', float(r['key'].split()[1]))) * 0.9, rel=0.05)


# ---- the run as a whole ----

def test_a_run_saves_everything_stores_no_calibration_and_reads_the_same_again(tmp_path, monkeypatch):
    def never(*_a, **_k):
        raise AssertionError("the speaker suite stored a calibration")
    for name in ('save', 'store', 'store_seated', 'store_interactions'):
        if hasattr(cal, name):
            monkeypatch.setattr(cal, name, never)
    record = str(tmp_path / 'speaker.npz')
    got = played(sections=('transfer', 'erm'), repeats=2, record=record)
    assert got.rig.silenced >= 1 and got.rig.phone.starts == len(got.plan['blocks']) + 1          # (one recording per block, and the one its rate was asked of)
    assert sp.is_record(record) and not sp.is_record(str(tmp_path / 'none.npz'))
    meta, raw = sp.load_record(record)
    assert meta['kind'] == 'speaker' and meta['plan']['seed'] == 7 and len(raw) == len(got.plan['blocks']) and all(r is not None for r in raw)
    assert len(meta['readings']) == len(got.plan['trials']) and meta['results']['transfer']
    lines = []
    plan, results, readings = sp.reanalyse(record, lines.append)
    again = {r['key']: r for r in results['transfer']}
    for r in got.results['transfer']:
        assert again[r['key']]['right_mg'] == pytest.approx(r['right_mg'], rel=1e-6)
    assert any(line.startswith('Switch low band') for line in lines)
    assert sp.reanalyse_main(record, lines.append) == 0 and 'Nothing stored' in lines[-1]
    assert run._reanalyse(record, False, lines.append) == 0                       # (--reanalyse finds it by its kind)


def test_a_block_the_phone_did_not_record_is_skipped_and_the_rest_is_read():
    rig = fk.FakeRig(refuse=(3,))                                                 # (the phone's third recording: the second block)
    got = played(rig=rig, sections=('transfer',))
    assert len(got.plan['blocks']) >= 2
    assert any('could not be aligned' in line and 'block 2' in line for line in got.lines)
    assert len(got.readings) == len(got.plan['trials']) - len(got.plan['blocks'][1])
    assert rows(got, 'transfer')                                                  # (the conditions of the other blocks are still reported)


def test_without_a_phone_or_with_nothing_read_the_run_says_so():
    rig = fk.FakeRig()
    rig.phone = None
    with pytest.raises(RuntimeError, match='read on the phone'):
        sp.speaker(rig, LIMIT, lambda _l: None)
    dead = fk.FakeRig(refuse=range(1, 99))
    with pytest.raises(RuntimeError, match='no block could be read'):
        played(rig=dead, sections=('detune',))
    assert dead.silenced >= 1


def test_the_summary_is_short_and_the_rows_go_to_the_log(whole):
    assert len(whole.lines) < 30 and len(whole.details) > 80
    assert whole.lines[0].startswith('  phone: 414.3 Hz') and 'seed 7' in whole.lines[1] and 'nothing is stored' in whole.lines[1]
    json.dumps(whole.results)                                                     # (plain numbers: the record holds them)


# ---- jug -> person ----

def test_a_jug_reading_is_given_as_a_persons_per_actuator_and_band_and_a_seated_one_is_left_alone():
    assert sp.norm_factor('pad_strong', 35.0) == (0.42, True) and sp.norm_factor('sw_left', 130.0) == (1.07, True) and sp.norm_factor('sw_right', 178.0) == (0.84, True)
    assert sp.norm_factor('sw_left', 320.0) == (1.28, True)
    assert sp.norm_factor('sw_left', 100.0) == (1.07, False) and sp.norm_factor('sw_left', 230.0) == (0.84, False)        # (outside: the nearest band's, said)
    assert sp.norm_factor('sw_left', 130.0, 'seated') == (1.0, True) and sp.norm_factor('pad_weak', 50.0, 'empty') == (1.0, True)
    assert sp.person_mg('pad_strong', 35.0, 50.0) == pytest.approx(21.0) and sp.person_mg('sw', 130.0, None) is None
    seated = played(sections=('erm',), repeats=1, load='seated')
    s = rows(seated, 'erm')['strong 1.00']['steady'][0]
    assert s['person'] == s['mg'] and 'as read (seated)' in seated.lines[-1]


def _replay(tmp_path, name, gains, seed):
    """A fake --replay record: 60 s of a 'drive' (the pad's band, the Switch's two) whose level changes every second, times `gains` per band."""
    rng = np.random.RandomState(1)
    t = np.arange(0.0, 66.0, 1.0 / fk.RATE)
    a = np.random.RandomState(seed).normal(0.0, 0.004, (len(t), 3))
    for hz, gain in zip((35.0, 130.0, 178.0), gains):
        levels = np.repeat(rng.uniform(0.0, 0.3, 66), int(fk.RATE) + 1)[:len(t)]
        a[:, 2] += gain * levels * np.sin(2 * np.pi * hz * t)
    path = str(tmp_path / name)
    np.savez_compressed(path, phone_raw_t=t + 2.0 * (seed % 3), phone_raw_a=a, meta=json.dumps({}))
    return path


def test_the_factors_are_fitted_from_a_pair_of_replays_of_the_same_stretch(tmp_path):
    seated = _replay(tmp_path, 'seated.npz', (0.45, 1.5, 1.1), 5)
    jug = _replay(tmp_path, 'jug.npz', (1.0, 1.0, 1.0), 7)
    lines = []
    table = sp.fit_norm(seated, jug, lines.append)
    assert table['pad'][0][2] == pytest.approx(0.45, abs=0.03)
    assert [row[2] for row in table['sw']] == pytest.approx([1.5, 1.1], abs=0.06)                 # (the 320 Hz band holds nothing here: no row)
    assert any('too few seconds' in line and '300 to 340' in line for line in lines)
    env, rate = sp.band_levels(np.arange(0, 4, 1 / 400.0), np.sin(2 * np.pi * 320.0 * np.arange(0, 4, 1 / 400.0))[:, None] * np.ones(3), (300.0, 340.0))
    assert rate == pytest.approx(400.0) and env.mean() == pytest.approx(math.sqrt(1.5), rel=0.05)    # (a band over half the rate is read through its alias)


def test_the_shipped_factors_are_what_the_paired_replays_of_2026_12_09_give():
    assert sp.JUG_TO_PERSON == {'pad': ((18.0, 70.0, 0.42),), 'sw': ((110.0, 150.0, 1.07), (150.0, 200.0, 0.84), (300.0, 340.0, 1.28))}
    assert set(sp.NORM_BANDS) == set(sp.JUG_TO_PERSON) and all(len(sp.JUG_SPREAD[k]) == len(v) for k, v in sp.JUG_TO_PERSON.items())


# ---- A/B ----

class AbPhone:
    """A phone for the A/B: each record is 3 s of rest and the play, a 35 Hz and a 178 Hz tone at the level the variant gives times that play's luck."""

    def __init__(self, luck):
        self.luck, self.n, self.gain, self.started = luck, 0, 1.0, None

    def start(self):
        self.started = (10.0 * self.n, 10.0 * self.n + 0.1)
        return True

    def finish(self):
        t = np.arange(0.0, 16.0, 1.0 / fk.RATE)
        a = np.random.RandomState(self.n).normal(0.0, 0.004, (len(t), 3))
        on = t >= sp.AB_REST
        a[on, 2] += 0.2 * self.luck[self.n] * np.sin(2 * np.pi * 35.0 * t[on]) + 0.3 * self.gain * self.luck[self.n] * np.sin(2 * np.pi * 178.0 * t[on])
        self.n += 1
        return {'t': t, 'a': a}


def ab_run(gain_b, luck, tmp_path=None, rounds=3):
    phone = AbPhone(luck)
    order = []

    def play(variant, capture, start, seconds):
        order.append(variant['label'])
        phone.gain = gain_b if variant['label'] == 'B' else 1.0
        return {'t0': phone.started[1] + sp.AB_REST + 0.5, 't1': phone.started[1] + sp.AB_REST + 0.5 + seconds}      # (the stretch starts half a second into the play: the process opening)
    lines = []
    record = str(tmp_path / 'ab.npz') if tmp_path else None
    result = sp.ab(phone, [{'label': 'A', 'tree': '.', 'set': {}}, {'label': 'B', 'tree': '.', 'set': {}}], 'x.ovcap.gz', 180.0, 12.0, rounds, 'jug', lines.append,
                   record=record, play=play, sleep=lambda _s: None)
    return result, order, lines, record


def test_ab_plays_a_b_a_b_and_calls_a_difference_only_beyond_the_plays_own_spread(tmp_path):
    steady = [1.0, 1.02, 0.97, 1.0, 1.03, 0.99]
    result, order, lines, record = ab_run(1.5, steady, tmp_path)
    assert order == ['A', 'B', 'A', 'B', 'A', 'B']
    bands = {b['name']: b for b in result['bands']}
    assert bands['Switch 150-200 Hz']['verdict'] == 'differs' and bands['Switch 150-200 Hz']['ratio'] == pytest.approx(1.5, rel=0.06)
    assert bands['pad 18-70 Hz']['verdict'] == 'within the spread' and bands['pad 18-70 Hz']['ratio'] == pytest.approx(1.0, abs=0.06)
    assert bands['Switch 110-150 Hz']['verdict'] == 'nothing played here'
    assert bands['pad 18-70 Hz']['person'][0] == pytest.approx(0.42 * bands['pad 18-70 Hz']['a'])
    # (the jug's own run-to-run spread, up to 2 x: the same 1.5 x is then no finding)
    wild = [1.0, 0.6, 1.7, 1.5, 0.7, 1.1]
    result, _order, _lines, _record = ab_run(1.5, wild)
    assert {b['name']: b for b in result['bands']}['Switch 150-200 Hz']['verdict'] == 'within the spread'
    one, _o, _l, _r = ab_run(1.5, steady, rounds=1)
    assert {b['name']: b for b in one['bands']}['Switch 150-200 Hz']['verdict'] == 'one play each: no verdict'
    again = sp.reanalyse(record, lambda _l: None)
    assert [b['verdict'] for b in again['bands']] == [b['verdict'] for b in ab_run(1.5, steady)[0]['bands']]
    assert sp.ab_order(2) == [0, 1, 0, 1]


def test_a_variant_is_a_source_tree_and_settings(tmp_path):
    here = sp.parse_variant('.@system=sonic,engine=80,note=x y')
    assert here['set'] == {'system': 'sonic', 'engine': 80, 'note': 'x y'} and here['tree'].endswith('Oversteer-sonic') or here['tree']
    assert sp.parse_variant('')['set'] == {}
    with pytest.raises(ValueError, match='no Countersteer source tree'):
        sp.parse_variant(str(tmp_path))
    with pytest.raises(ValueError, match='key=value'):
        sp.parse_variant('.@system')


def test_a_play_is_fed_by_the_variants_own_build_in_a_process_of_its_own(tmp_path):
    seen = {}

    def popen(argv, **kw):
        seen.update(argv=argv, kw=kw)
        with open(argv[-1], 'w') as f:
            json.dump({'t0': 1.0, 't1': 13.0, 'rows': 5}, f)
        return types.SimpleNamespace(returncode=0, stdout=b'')
    variant = sp.parse_variant('.@system=sonic')
    got = sp.feed(variant, '/x/capture.ovcap.gz', 180.0, 12.0, popen=popen)
    assert got['t1'] == 13.0 and seen['argv'][2] == sp.FEED_CODE and seen['argv'][3] == variant['tree'] and json.loads(seen['argv'][7]) == {'system': 'sonic'}
    assert seen['kw']['cwd'] == variant['tree'] and seen['kw']['timeout'] == 72.0
    compile(sp.FEED_CODE, 'feed', 'exec')
    with pytest.raises(RuntimeError, match='did not play'):
        sp.feed(variant, '/x/capture.ovcap.gz', 180.0, 12.0, popen=lambda argv, **kw: types.SimpleNamespace(returncode=1, stdout=b'no stretch to play'))


# ---- the command line ----

def test_speaker_plan_prints_the_plan_and_opens_nothing(monkeypatch, tmp_path):
    monkeypatch.setattr(run, 'LOG', str(tmp_path / 'latest.log'))
    monkeypatch.setattr(run, 'find', lambda *a, **k: {'erm': None, 'hd': None})
    monkeypatch.setattr(run, 'open_rig', lambda *a, **k: pytest.fail("the plan opened the controllers"))
    assert run.main(['--speaker-plan', '--speaker-seed', '5', '--speaker-sections', 'detune,erm']) == 0
    text = open(str(tmp_path / 'latest.log')).read()
    assert 'nothing is opened or played' in text and 'seed 5' in text and ' detune ' in text and ' erm ' in text and 'transfer' not in text.split('Speaker suite plan')[1]
    assert run.main(['--speaker-plan', '--speaker-sections', 'nonsense']) == 2
    assert run.main(['--speaker', '--seated']) == 2                               # (a pass of its own)


def test_fit_norm_from_the_command_line_stores_nothing(monkeypatch, tmp_path):
    monkeypatch.setattr(run, 'LOG', str(tmp_path / 'latest.log'))
    seated = _replay(tmp_path, 'seated.npz', (0.5, 1.4, 1.0), 5)
    jug = _replay(tmp_path, 'jug.npz', (1.0, 1.0, 1.0), 7)
    monkeypatch.setattr(run, 'find', lambda *a, **k: pytest.fail("nothing is looked for"))
    assert run.main(['--speaker-fit-norm', seated, jug]) == 0
    assert 'JUG_TO_PERSON = ' in open(str(tmp_path / 'latest.log')).read()


def test_a_block_whose_reading_fails_keeps_its_record_and_the_run_goes_on(tmp_path, monkeypatch):
    real, calls, saved, real_save = sp.read_block, [], [], sp._save

    def read(got, t_rest, plan, played_, out=print):
        calls.append(1)
        if len(calls) == 1:
            raise KeyError('boom')                         # (not one of the errors a trial's own reading catches)
        return real(got, t_rest, plan, played_, out)
    monkeypatch.setattr(sp, 'read_block', read)
    monkeypatch.setattr(sp, '_save', lambda path, raw, meta, out: (saved.append((len(raw), len(calls))), real_save(path, raw, meta, out)))
    record = str(tmp_path / 'speaker.npz')
    got = played(sections=('transfer',), record=record)
    assert len(got.plan['blocks']) >= 2 and len(calls) == len(got.plan['blocks'])
    assert any('reading it failed' in line and 'boom' in line for line in got.lines)
    assert saved[0] == (1, 0)                              # the first block's raw record was on disk before anything read it
    meta, raw = sp.load_record(record)
    assert 'error' in meta['blocks'][0] and raw[0] is not None and all('error' not in b for b in meta['blocks'][1:])
    assert len(got.readings) == len(got.plan['trials']) - len(got.plan['blocks'][0])


def test_seconds_asked_for_an_ab_are_played():
    assert sp.ab_seconds(None) == sp.AB_SECONDS and sp.ab_seconds(120.0) == 120.0          # (120 is the replay's own default: it is still what was asked)
    assert sp.ab_seconds(500.0) == 120.0 and sp.ab_seconds(1.0) == 10.0


def test_ab_reads_the_events_and_the_engine_under_them_per_variant():
    rate, rng = 400.0, np.random.default_rng(5)
    rows = [{'t': 0.01 * k, 'parts': {'engine': 0.3, 'hz_fire': 150.0, 'lock': 0.5 if 500 <= k < 580 or 1200 <= k < 1280 else 0.0}} for k in range(2000)]

    def record(duck, burst):
        """A play: 3 s of rest, then the stretch from 3.5 s: an engine tone at 150 Hz (`duck` x under the events) and the lock-up at 40 Hz (`burst`)."""
        t = np.arange(int(25.0 * rate)) / rate
        at = t - 3.5
        event = ((at >= 5.0) & (at < 5.8)) | ((at >= 12.0) & (at < 12.8))
        a = 0.02 * rng.standard_normal((len(t), 3))
        a[:, 2] += np.where(at >= 0.0, 1.0, 0.0) * np.where(event, duck, 1.0) * np.sin(2 * np.pi * 150.0 * t) + np.where(event, burst, 0.0) * np.sin(2 * np.pi * 40.0 * t)
        return {'t': t, 'a': a}
    meta = {'load': 'jug', 'capture': 'x', 'plays': [{'variant': k % 2, 't0': 103.5, 't1': 123.5, 'started': [99.9, 100.1]} for k in range(4)]}
    raw = [record(0.3, 1.5), record(1.0, 3.0), record(0.3, 1.5), record(1.0, 3.0)]
    lines = []
    got = sp.ab_event_report(meta, raw, (rows, [(8.0, 'gear 2>3')]), lines.append)
    a, b = got['events']['lock']
    assert (a['n'], a['shows'], b['shows']) == (4, 4, 4) and b['peak'] == pytest.approx(2.0 * a['peak'], rel=0.25)     # two lock-ups in each of two plays
    assert b['contrast'] > 1.5 * a['contrast'] and -0.1 <= a['onset'] <= 0.1 and a['onset'] <= a['delay']
    assert got['events']['gear'][0]['shows'] == 0                              # the gear change the seat does not show
    assert a['contrast'] == a['contrast_all'] and got['events']['gear'][0]['contrast'] is None and got['events']['gear'][0]['contrast_all'] > 0.0     # the contrast of those that showed; all of them apart
    assert any('gear changes: A shows in 0 of' in line and 'over all' in line for line in lines)
    assert got['engine'][0]['ratio'] == pytest.approx(0.3, rel=0.2) and got['engine'][1]['ratio'] == pytest.approx(1.0, rel=0.1)   # A's engine goes down under the events, B's does not
    assert any('lock: A shows in 4 of 4' in line for line in lines) and any('Engine under events' in line for line in lines)
    assert 'events' not in sp.ab_report(dict(meta, kind=sp.KIND_AB), raw, lambda _l: None, stretch=([], []))           # no stretch read: the bands alone


def test_the_suite_starts_over_once_where_the_switch_re_enumerates_under_it(monkeypatch, tmp_path):
    import errno
    calls, found, lines = [], [], []

    def suite(rig, limit, out, detail, record, **options):
        calls.append(rig)
        if len(calls) <= tries:
            raise OSError(errno.ENODEV, 'No such device')

    def opened(quiet, out=None):
        return types.SimpleNamespace(close=lambda: None, gate=types.SimpleNamespace(close=lambda: None))
    monkeypatch.setattr(sp, 'speaker', suite)
    monkeypatch.setattr(run, 'open_rig', opened)
    monkeypatch.setattr(run, 'REBIND_SETTLE', 0.0)
    monkeypatch.setattr(run, 'LOG', str(tmp_path / 'latest.log'))
    monkeypatch.setattr(sp.phone_module, 'Phone', lambda url, out=None: object())
    args = types.SimpleNamespace(speaker_sections=None, speaker_repeats=None, speaker_seed=None, speaker_load='jug', speaker_plan=False, speaker_ab=None)
    for tries, code in ((1, 0), (2, 1)):
        calls.clear()
        assert sp.main(args, {'hd': None, 'erm': None}, 'http://phone', None, lines.append, refind=lambda: found.append(1) or {'hd': None, 'erm': None}) == code
        assert len(calls) == 2 and any('re-enumerated under the suite' in line for line in lines)
    assert any('giving up' in line for line in lines) and len(found) == 2
    calls.clear()
    tries = 1
    assert sp.main(args, {'hd': None, 'erm': None}, 'http://phone', None, lines.append) == 1 and len(calls) == 1      # (without a way to find them again: stopped)
