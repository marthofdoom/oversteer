"""The seat shaker: the synth's physics (seat_shaker), the pad mapping, device choice and the process boundary
(seat_shaker_process) with fakes only: no device is opened for real and no virtual device is made."""
import math
import os
import pickle
import socket
import struct
from types import SimpleNamespace
import threading
import types
import time

import pytest
from evdev import ecodes

from oversteer import seat_shaker as ss
from oversteer import seat_shaker_games as games
from oversteer import seat_shaker_hd as hd
from oversteer import seat_shaker_process as sp
from oversteer.telemetry_formats import Sample


def _feeder(feed):
    """A daemon thread for a test's feed(): a send that fails once the child's end is closed just ends it."""
    def run():
        try:
            feed()
        except OSError:
            pass
    return threading.Thread(target=run, daemon=True)


@pytest.fixture(autouse=True)
def _as_the_shaker_process_sees_it(monkeypatch):
    """The synth is given what the shaker process gets (a Frame of FIELDS), so a field it reads that FIELDS lacks fails here
    too; and each test has its own table of what the game 't' shows at shifts (_game)."""
    update = ss.Synth.update

    def framed(self, s):
        return update(self, ss.Frame(ss.frame_of(s)) if isinstance(s, Sample) else s)
    monkeypatch.setattr(ss.Synth, 'update', framed)
    monkeypatch.setattr(games, 'GAMES', dict(games.GAMES))


def _game(size=None, shift=False, lash=False):
    """What the shipped table says of the game 't' (the games the tests' frames come from): which estimate sizes its clunk."""
    games.GAMES['t'] = {'size': size, 'r': {}, 'rings': {k: True for k, v in (('shift', shift), ('lash', lash)) if v}}


def frame(**kw):
    s = Sample(rpm=kw.pop('rpm', 3000.0))
    s.game = 't'
    for k, v in kw.items():
        setattr(s, k, v)
    return s


def run(synth, s, seconds, mapper=None):
    synth.update(s)
    out = synth.render(int(seconds * synth.rate))
    return out


def rms(x):
    return math.sqrt(sum(v * v for v in x) / len(x)) if x else 0.0


def dominant(x, rate, lo=5, hi=300):
    best, bf = 0.0, 0
    for f in range(lo, hi):
        c = sum(v * math.cos(2 * math.pi * f * i / rate) for i, v in enumerate(x))
        d = sum(v * math.sin(2 * math.pi * f * i / rate) for i, v in enumerate(x))
        m = c * c + d * d
        if m > best:
            best, bf = m, f
    return bf


def test_firing_frequency_is_rpm_over_60_times_cylinders_over_2():
    synth = ss.Synth()
    s = frame(rpm=3000.0, throttle=0.5, max_rpm=7000.0, cylinders=6)
    synth.update(s)
    assert synth.engine_hz == pytest.approx(150.0)
    s = frame(rpm=3000.0, throttle=0.5, max_rpm=7000.0)         # no cylinders: 4
    synth.update(s)
    assert synth.engine_hz == pytest.approx(100.0)
    wave = run(synth, s, 1.0)[500:]
    assert dominant(wave, synth.rate) == 100


def test_engine_amplitude_grows_with_load_and_stops_when_off():
    a = ss.Synth()
    low = rms(run(a, frame(rpm=3000.0, throttle=0.05, max_rpm=7000.0), 1.0)[500:])
    b = ss.Synth()
    high = rms(run(b, frame(rpm=3000.0, throttle=1.0, max_rpm=7000.0), 1.0)[500:])
    assert high > 2.0 * low > 0
    assert rms(run(a, frame(rpm=2.0), 0.5)[300:]) == pytest.approx(0.0, abs=1e-3)      # engine off (ACR's standstill rpm)
    assert rms(run(a, None, 0.5)[300:]) < 1e-3                                      # nothing arriving


def test_levels_scale_each_group():
    s = frame(rpm=3000.0, throttle=1.0, max_rpm=7000.0)
    full, half, none = ss.Synth(), ss.Synth(), ss.Synth()
    half.set_levels(0.5, 1.0)
    none.set_levels(0.0, 1.0)
    f, h, n = (rms(run(x, s, 1.0)[500:]) for x in (full, half, none))
    assert h == pytest.approx(0.5 * f, rel=0.02)
    assert n == 0.0


def _drive(synth, seconds, ring=0.0, ax=0.0, **kw):
    """Samples at 100 Hz for `seconds` (a wheel speed that is the ground's, so the gearing is rigid). `ring`: m/s2 of a
    4 Hz decaying oscillation in the longitudinal acceleration from the first sample (None of it: no accel channel
    when `ring` is None)."""
    s = frame(**kw)
    s.wheels_speed = s.speed
    for i in range(int(seconds * 100)):
        if ring is not None:
            s.accel = ((ring * math.sin(2 * math.pi * 4.0 * i / 100.0) * math.exp(-i / 30.0) if ring else 0.0) + ax, 0.0, 0.0)
        synth.update(s)
        synth.render(10)
    return s


def _shift(synth, frm, to, speed, rpm, throttle=0.3, neutral=0.0, after=0.8, ring=0.0, hold=0.1, jolt=0.0, **kw):
    """In `frm` for a second at the rpm its ratio gives, optionally `neutral` s in gear 0, then `to` at `rpm`."""
    base = dict(throttle=throttle, speed=speed, max_rpm=8000.0, car='t/1', **kw)
    _drive(synth, 0.6, gear=frm, rpm=RATIOS[frm] * speed, ring=ring, **base)
    n = synth.line.count
    if neutral:
        _drive(synth, neutral, gear=0, rpm=rpm, ring=ring, **base)
    if hold is None:                                                   # the engine never gets to the new gear's rpm
        _drive(synth, after, gear=to, rpm=rpm, ring=ring, ax=jolt, **base)
    else:                                                              # `hold` s at `rpm`, then it tracks the input (engaged)
        _drive(synth, hold, gear=to, rpm=rpm, ring=ring, ax=jolt, **base)
        _drive(synth, after - hold, gear=to, rpm=RATIOS[to] * speed, ring=ring, ax=jolt, **base)
    new = list(synth.line.events)[len(synth.line.events) - (synth.line.count - n):] if synth.line.count > n else []
    return [e for e in new if e['kind'] == 'shift'][-1]


RATIOS = {1: 400.0, 2: 280.0, 3: 200.0, 4: 150.0}


def _learnt():
    synth = ss.Synth()
    for gear, ratio in RATIOS.items():
        for speed in (10.0, 12.0, 14.0, 16.0):
            _drive(synth, 0.4, gear=gear, rpm=ratio * speed, throttle=0.5, speed=speed, max_rpm=8000.0, car='t/1')
    return synth


def test_gear_ratios_are_learnt_in_gear_as_the_median():
    synth = _learnt()
    for gear, ratio in RATIOS.items():
        assert synth.line.ratio(gear) == pytest.approx(ratio, rel=0.01)
    _drive(synth, 0.5, gear=2, rpm=1000.0, throttle=0.5, speed=20.0, max_rpm=8000.0, car='t/1', clutch=0.8)
    assert synth.line.ratio(2) == pytest.approx(280.0, rel=0.01)           # (the clutch in: no gearing to learn)


def test_gear_change_clunk_decays():
    synth = ss.Synth()
    s = frame(rpm=3000.0, throttle=0.8, gear=2, max_rpm=7000.0)
    run(synth, s, 0.5)
    s.gear = 3
    for _ in range(40):                                                  # (a shift is measured 0.14 s after the change)
        synth.update(s)
        synth.render(10)
        if synth._thump > 0.01:
            break
    first = synth._thump
    run(synth, s, 0.4)
    assert first > 0.2 and synth._thump < 0.5 * first


def _moving(synth, median_step=2.0):
    """A synth of a game whose jolt shows at shifts (the table), whose car's own shifts have jolted `median_step` m/s2."""
    _game('accel')
    synth.line._sizes.extend([median_step] * 10)
    return synth


def test_the_clunk_is_the_games_own_jolt_against_the_cars_shifts():
    clunks = []
    for jolt in (0.5, 2.0, 8.0, 80.0):
        synth = _moving(_learnt())
        ev = _shift(synth, 2, 3, 14.0, RATIOS[3] * 14.0 + 1400.0, throttle=0.6, jolt=jolt)   # the rpm mismatch sizes nothing
        clunks.append(ev['clunk'])
    assert clunks == sorted(clunks) and clunks[0] < 0.4
    assert clunks[1] == pytest.approx(0.6, abs=0.1) and clunks[-1] == pytest.approx(1.7)       # median 0.6, the cap 1.7
    synth = _moving(_learnt())
    flat = _shift(synth, 2, 3, 14.0, RATIOS[3] * 14.0, throttle=0.6, jolt=2.0)
    big = _moving(_learnt())
    rough = _shift(big, 2, 3, 14.0, RATIOS[3] * 14.0 + 1400.0, throttle=0.6, jolt=2.0)
    assert rough['class'] == 'rough' and flat['clunk'] == pytest.approx(rough['clunk'])        # a label only


def test_a_game_with_no_estimate_that_tracks_its_jolt_gets_the_small_fixed_clunk_at_the_gear_change():
    _game(None)
    for ring in (0.0, None):
        synth = _learnt()
        ev = _shift(synth, 2, 3, 14.0, RATIOS[3] * 14.0, throttle=0.6, jolt=5.0 if ring is not None else 0.0, ring=ring)
        assert ev['clunk'] == pytest.approx(ss._Shifts.CLUNK_FIXED) and ev['delay'] == 0.0
    _game('accel')                                         # an accel estimate but a car with no accel channel at all
    ev = _shift(_learnt(), 2, 3, 14.0, RATIOS[3] * 14.0, throttle=0.6, ring=None)
    assert ev['clunk'] == pytest.approx(ss._Shifts.CLUNK_FIXED) and ev['delay'] == 0.0


def test_every_gear_change_clunks_at_the_change_sized_by_the_games_estimate():
    # accel: the step GROWTH s after the change (a ramp 4 m/s2 per 10 ms: 8 m/s2 by then), fired then, not at the engagement
    _game('accel')
    synth = _learnt()
    synth.line._sizes.extend([6.0] * 10)
    base = dict(throttle=0.6, speed=14.0, max_rpm=8000.0, car='t/1')
    _drive(synth, 0.6, gear=2, rpm=RATIOS[2] * 14.0, ring=0.0, **base)
    s = frame(gear=3, rpm=RATIOS[3] * 14.0 + 1400.0, **base)
    s.wheels_speed = s.speed
    fired = None
    for i in range(30):
        s.accel = (4.0 * i, 0.0, 0.0)
        if i == 20:
            s.rpm = RATIOS[3] * 14.0
        synth.update(s)
        synth.render(10)
        if fired is None and synth.line.fired is not None:
            fired = (i * 0.01, synth.line.fired)
    assert fired is not None and fired[0] <= 0.03 and fired[1]['size'] == pytest.approx(8.0, abs=4.1)
    # drive / mismatch: known at the change itself, nothing waited for
    for kind, hard, soft in (('drive', dict(throttle=1.0), dict(throttle=0.1)), ('mismatch', dict(), dict())):
        _game(kind)
        out = []
        for gap, kw in ((1400.0, hard), (0.0, soft)):
            synth = _learnt()
            synth.line._sizes.extend([0.5] * 10)
            ev = _shift(synth, 2, 3, 14.0, RATIOS[3] * 14.0 + gap, **dict(dict(throttle=0.6), **kw))
            assert ev['delay'] == 0.0 and ev['clunk'] is not None
            out.append(ev['clunk'])
        assert out[0] > out[1]
    # a second change before the first was sized (within GROWTH): the first still clunks, from its step so far
    _game('accel')
    synth = _learnt()
    base = dict(throttle=0.6, speed=14.0, max_rpm=8000.0, car='t/1')
    _drive(synth, 0.6, gear=2, rpm=RATIOS[2] * 14.0, ring=0.0, **base)
    for g in (3, 4):
        s = frame(gear=g, rpm=RATIOS[g] * 14.0, **base)
        s.wheels_speed, s.accel = s.speed, (0.0, 0.0, 0.0)
        synth.update(s)
    _drive(synth, 0.3, gear=4, rpm=RATIOS[4] * 14.0, ring=0.0, **base)
    assert [e['clunk'] is not None for e in synth.line.events if e['kind'] == 'shift'][-2:] == [True, True]
    # no gear change goes silent, in any game
    _game('accel')
    synth = _learnt()
    for _ in range(3):
        assert _shift(synth, 2, 3, 14.0, RATIOS[3] * 14.0, throttle=0.6, jolt=0.0)['clunk'] is not None
        _shift(synth, 3, 2, 14.0, RATIOS[2] * 14.0, throttle=0.6, jolt=0.0)


def test_the_mismatch_is_measured_to_the_engagement_for_the_label():
    synth = _learnt()
    ev = _shift(synth, 2, 3, 14.0, RATIOS[3] * 14.0 + 1400.0, throttle=0.6, hold=None)
    assert ev['class'] == 'missed'                                                           # it never settled: a slow shift
    synth = _learnt()
    ev = _shift(synth, 2, 3, 14.0, RATIOS[3] * 14.0, throttle=0.6, hold=0.1)
    assert abs(ev['mismatch']) < 50 and ev['class'] in ('clean', 'flat')


def test_the_surge_is_the_games_own_ringing_and_absent_where_the_data_shows_none():
    _game(shift=True)
    synth = _learnt()
    ringing = _shift(synth, 2, 3, 14.0, RATIOS[3] * 14.0 + 1400.0, throttle=0.6, ring=12.0)
    assert ringing['surge'] > 0.1 and synth._surge > 0.01 and 2.0 < synth.line.surge_hz < 5.5     # (its measured frequency)
    synth = _learnt()
    quiet = _shift(synth, 2, 3, 14.0, RATIOS[3] * 14.0 + 1400.0, throttle=0.6, ring=0.0)     # accel flat: nothing rang
    assert quiet['surge'] == 0.0 and quiet['clunk'] == pytest.approx(ringing['clunk'])
    synth = _learnt()
    none = _shift(synth, 2, 3, 14.0, RATIOS[3] * 14.0 + 1400.0, throttle=0.6, ring=None)     # no accel channel
    assert none['surge'] == 0.0
    _game(shift=False)                                               # a game whose shifts ring no more than random stretches
    synth = _learnt()
    unproven = _shift(synth, 2, 3, 14.0, RATIOS[3] * 14.0 + 1400.0, throttle=0.6, ring=12.0)
    assert unproven['surge'] == 0.0


def test_a_downshift_without_a_blip_and_an_over_rev_downshift():
    synth = _learnt()
    ev = _shift(synth, 3, 2, 14.0, RATIOS[3] * 14.0, throttle=0.0)                   # rpm stays at the old gear's: far under 280 x 14
    assert ev['class'] == 'unblipped down' and ev['mismatch'] < -500
    synth = _learnt()
    ev = _shift(synth, 3, 1, 16.0, RATIOS[3] * 16.0, throttle=0.0)                   # 400 x 16 = 6400: under the limiter
    assert ev['class'] == 'unblipped down'
    synth = _learnt()
    ev = _shift(synth, 3, 1, 22.0, 3000.0, throttle=0.0)                             # 400 x 22 = 8800: past 8000
    assert ev['class'] == 'over-rev'


def test_a_flat_upshift_is_labelled_and_a_slow_one_through_neutral_is_missed():
    synth = _learnt()
    ev = _shift(synth, 2, 3, 14.0, RATIOS[3] * 14.0, throttle=1.0)
    assert ev['class'] == 'flat'
    synth = _learnt()
    ev = _shift(synth, 2, 3, 14.0, RATIOS[3] * 14.0, throttle=0.4, neutral=0.8, after=0.3)
    assert ev['class'] == 'missed' and ev['neutral'] == pytest.approx(0.8, abs=0.05)
    assert synth.target['engine'] > 0                                                # (the engine ran unloaded in neutral)


def test_a_throttle_reversal_is_a_lash_clunk_only_where_the_acceleration_rings():
    for ring, expect, lash in ((12.0, 1, True), (0.0, 0, True), (None, 0, True), (12.0, 0, False)):
        _game(lash=lash)
        synth = _learnt()
        base = dict(gear=3, rpm=4000.0, speed=20.0, max_rpm=8000.0, car='t/1')
        _drive(synth, 1.0, throttle=0.9, ring=0.0 if ring is not None else None, **base)
        n = synth.line.count
        _drive(synth, 0.45, throttle=0.0, ring=ring, **base)
        lash = [e for e in list(synth.line.events)[-(synth.line.count - n):] if e['kind'] == 'lash'] if synth.line.count > n else []
        assert len(lash) == expect
        if expect:
            assert 0.1 < lash[0]['clunk'] < 0.7


def test_rev_limiter_gates_the_engine_at_the_cut_cadence():
    synth = ss.Synth()
    s = frame(rpm=7000.0, throttle=1.0, max_rpm=7000.0)
    wave = run(synth, s, 1.0)[200:]
    env = [rms(wave[i:i + 40]) for i in range(0, len(wave) - 40, 20)]
    assert max(env) > 3.0 * min(env)
    s.throttle = 0.0                                             # off the throttle: no cut
    wave = run(synth, s, 1.0)[200:]
    env = [rms(wave[i:i + 40]) for i in range(0, len(wave) - 40, 20)]
    assert max(env) < 2.0 * min(env)


def test_idle_lope_modulates_only_near_idle():
    synth = ss.Synth()
    wave = run(synth, frame(rpm=850.0, throttle=0.0, idle_rpm=850.0, max_rpm=7000.0), 2.0)[200:]
    env = [rms(wave[i:i + 100]) for i in range(0, len(wave) - 100, 50)]
    assert max(env) / min(env) > 1.15
    synth = ss.Synth()
    wave = run(synth, frame(rpm=4000.0, throttle=0.0, idle_rpm=850.0, max_rpm=7000.0), 2.0)[500:]
    env = [rms(wave[i:i + 100]) for i in range(0, len(wave) - 100, 50)]
    assert max(env) / min(env) < 1.25


def test_wheelspin_and_lockup_from_each_games_channels():
    # RBR: wheels_speed against speed
    synth = ss.Synth()
    synth.update(frame(rpm=6000.0, throttle=1.0, speed=5.0, wheels_speed=15.0, drivetrain=None))
    assert synth.target['spin'] > 0.1               # (strength from the power the slip dissipates: ss.power_amplitude)
    synth.update(frame(rpm=6000.0, throttle=1.0, speed=30.0, wheels_speed=30.5))
    assert synth.target['spin'] == 0.0
    synth.update(frame(rpm=3000.0, throttle=0.0, brake=1.0, speed=30.0, wheels_speed=10.0))
    assert synth.target['lock'] > 0.1
    # Forza: normalised ratio, 1 = the peak, per wheel; a front-wheel-drive car's rear wheels are not driven
    s = frame(rpm=6000.0, throttle=1.0, speed=10.0, drivetrain='fwd', slip_kind='normalised',
              slip_ratio=(0.2, 0.2, 3.0, 3.0), slip_angle=(0.1,) * 4)
    synth.update(s)
    assert synth.target['spin'] == 0.0
    s.drivetrain = 'rwd'
    synth.update(s)
    assert synth.target['spin'] > 0.1
    # ACR: the radius is learnt from free rolling, none is guessed before
    s = frame(rpm=3000.0, throttle=0.0, brake=0.0, speed=30.0, wheel_rot=(30 / 0.27,) * 4)
    synth = ss.Synth()
    synth.update(frame(rpm=3000.0, throttle=1.0, speed=5.0, wheel_rot=(60.0,) * 4))
    assert synth.target['spin'] == 0.0
    for _ in range(300):
        synth.update(s)
    synth.update(frame(rpm=6000.0, throttle=1.0, speed=5.0, wheel_rot=(40.0,) * 4))
    assert synth.target['spin'] > 0.1
    # ABS flag and sliding (slip angle past the peak, at speed; quiet in the grip)
    synth.update(frame(rpm=3000.0, brake=1.0, speed=30.0, abs_active=True))
    assert synth.target['abs'] > 0
    synth.update(frame(rpm=3000.0, speed=30.0, tyre_slip_angle=(0.02, 0.03, 0.02, 0.02)))
    assert synth.target['slide'] == 0.0
    synth.update(frame(rpm=3000.0, speed=30.0, tyre_slip_angle=(0.3, 0.3, 0.1, 0.1)))
    assert synth.target['slide'] > 0.2
    synth.update(frame(rpm=3000.0, speed=0.5, tyre_slip_angle=(0.3, 0.3, 0.1, 0.1)))
    assert synth.target['slide'] == 0.0


def _pad_strong(synth, seconds=1.0):
    waves = synth.render_parts(int(seconds * synth.rate))
    return waves['pad_strong']


def test_the_pads_event_levels_rise_from_zero_at_the_peak_and_are_clear_by_1_5_units():
    for kind in ('spin', 'lock', 'slide'):
        levels = [ss.pad_level(1.0 + i / 100.0, kind) for i in range(1, 700)]
        assert ss.pad_level(1.0, kind) == 0.0 and levels == sorted(levels) and max(b - a for a, b in zip(levels, levels[1:])) < 0.05
        assert abs(ss.pad_level(1.5, kind) - 0.8647) < 1e-3 and ss.pad_level(1.1, kind) < 0.4    # a clear event is near max, a gentle one modest
        assert ss.pad_level(ss.PAD_TOP[kind], kind) == 1.0 and ss.pad_level(1000.0, kind) == 1.0
        assert abs(ss.pad_level(1.5 + 1e-9, kind) - ss.pad_level(1.5, kind)) < 1e-6          # no step at the join
    # the full mix and the audio still have the plain slide part, as before
    synth = ss.Synth()
    synth.update(frame(rpm=3000.0, speed=30.0, tyre_slip_angle=(0.3, 0.3, 0.1, 0.1)))
    assert synth.traction['slide'] >= ss.SLIP_BEND
    plain = ss.power_amplitude(synth.power['slide'], synth.power['rated']) * ss.felt_ratio(ss.EVENT_ANCHOR_HZ or ss.engine_play_hz(synth.target["hz"]), ss.SWITCH_EVENT_HZ)
    assert abs(synth.target['slide'] - min(plain, 1.0) * 0.7) < 1e-12
    assert ss.TRACTION_HZ['slide'] == 65.0


def test_the_weak_motor_is_0_or_in_its_top_quarter_with_hysteresis():
    wd = ss.WeakDrive()
    assert wd.step(0.2) == 0.0 and wd.step(0.35) == 0.75 and wd.step(0.30) == 0.75 and wd.step(0.26) == 0.75   # (on stays down to 0.25)
    assert wd.step(0.24) == 0.0 and wd.step(0.30) == 0.0 and wd.step(1.0) == 1.0
    assert wd.step(1.0, 0.5) == 0.875 and wd.step(1.0, 0.0) == 0.0 and wd.step(0.35, 0.5) == 0.75   # (strength scales within the band, 0 is off)
    assert all(abs(v * ss.ErmMapper.STEPS - round(v * ss.ErmMapper.STEPS)) < 1e-9 for v in (wd.step(l / 97.0) for l in range(97)))   # (quantised)
    assert ss.weak_motor(0.0, 0.0) == 0.0 and ss.weak_motor(0.5, 0.0) == 0.0 and ss.weak_motor(0.75, 0.0) == 0.75 and ss.weak_motor(0.9, 0.0) == 0.9 and ss.weak_motor(0.5, 0.9) == 0.9
    curve = [(0.2, 0.1), (0.5, 0.4), (1.0, 1.0)]
    assert ss.weak_curve(curve)[0][0] == 0.75 and ss.weak_curve(curve)[-1] == (1.0, 1.0)
    # a hold that leaves it between 0 and 0.75 is not played: 0, the load lost once, and the guard accounts what was sent
    guards = (ss.DutyGuard(), ss.DutyGuard())
    guards[1].heat = 0.5
    m, info = ss.share_load((0.0, 0.8), guards, (None, curve), 0.01, weak_min=ss.WEAK_MIN)
    assert m == (0.0, 0.0) and info['engaged'] and info['lost'] > 0.0 and guards[1].heat < 0.5
    assert ss.share_load((0.0, 0.8), (ss.DutyGuard(), ss.DutyGuard()), (None, curve), 0.01, weak_min=ss.WEAK_MIN)[0] == (0.0, 0.8)


def test_the_weak_motor_asked_for_all_the_time_cycles_and_is_never_locked_off_nor_between_0_and_0_75():
    guards = (ss.DutyGuard(), ss.DutyGuard(minimum=ss.WEAK_MIN))
    curve = [(0.75, 100.0), (1.0, 400.0)]
    played, states = [], []
    for i in range(30000):                                                  # 300 s at 100 Hz
        m, info = ss.share_load((0.0, 0.8), guards, (None, curve), 0.01, weak_min=ss.WEAK_MIN)
        played.append(m[1])
        states.append(m[1] > 0.0)
    assert all(v == 0.0 or v >= 0.75 for v in played)
    assert states[:100] == [True] * 100 and not all(states[5000:]) and any(states[20000:])      # off for a while, and back on: cycling
    assert sum(states) > 0.3 * len(states)                                  # (not off for good)


def test_curve_magnitude_at_the_top_is_the_lowest_magnitude_that_reaches_it():
    curve = ((0.348, 100.0), (0.5, 281.0), (0.6, 431.0), (0.7, 431.0), (1.0, 431.0))
    assert ss.curve_magnitude(curve, 1.0, 10.0, 100.0, None, 1.0) == 0.6
    assert ss.curve_magnitude(((0.3, 100.0), (1.0, 400.0)), 1.0, 10.0, 100.0, None, 1.0) == 1.0     # a curve still rising: its end


def test_a_spin_leads_over_a_slide_and_the_plain_parts_give_way():
    synth = ss.Synth()
    wheelspin = dict(rpm=6000.0, throttle=1.0, speed=20.0, drivetrain='rwd', slip_kind='normalised', slip_ratio=(0.0, 0.0, 3.0, 3.0))
    synth.update(frame(**wheelspin, slip_angle=(1.1,) * 4))
    waves = synth.render_parts(500)
    assert max(waves['pad_strong']) > 0.02 and synth.target['pad_slide'] == 0.0 and synth.pad['spin'] > 0.03   # the spin leads
    assert min(waves['pad_gate']) < 0.05                                      # the plain parts are out of the pad while it plays its own
    quiet = ss.Synth()
    quiet.update(frame(rpm=3000.0, speed=30.0))
    assert max(quiet.render_parts(200)['pad_strong']) == 0.0 and min(quiet.render_parts(200)['pad_gate']) == 1.0
    slide = ss.Synth()
    slide.update(frame(rpm=3000.0, speed=30.0, slip_angle=(2.0,) * 4, slip_kind='normalised'))
    assert max(_pad_strong(slide)) > 0.01 and slide.target['pad_spin'] == 0.0 and slide.pad['spin'] == 0.0


def test_the_pad_alone_plays_the_same_events_as_beside_the_switch():
    def drive(route):
        synth, xo = ss.Synth(), ss.ErmMapper()
        xo.cap = 1.0
        synth.update(frame(rpm=6000.0, throttle=1.0, speed=20.0, drivetrain='rwd', slip_kind='normalised',
                           slip_ratio=(0.0, 0.0, 3.0, 3.0), slip_angle=(0.1,) * 4))
        for _ in range(30):
            amps = ss.pad_feed(synth, xo, 50, ss.SPLIT_HZ, route)
        return amps, synth.cue['spin']
    for route in ('low', 'full'):
        amps, level = drive(route)
        assert amps[0] >= 0.03 and level > 0.3                              # the strong motor at the top, the weak one's drive from the level
        assert ss.WeakDrive().step(level) >= 0.75


def test_a_lock_follows_the_locked_wheels_slip_and_a_slide_the_axles_hop():
    import math
    synth = ss.Synth()
    env = []
    for i in range(300):
        slip = -(1.0 + 0.8 * (1.0 + math.sin(2 * math.pi * 1.0 * i * 0.01)))      # a lock-up cadence of 1 Hz between 1 and 2.6 units
        synth.update(frame(rpm=3000.0, brake=1.0, speed=30.0, slip_kind='normalised', slip_ratio=(slip,) * 4))
        env.append(max(_pad_strong(synth, 0.01) or [0.0]))
    assert max(env[100:]) - min(env[100:]) > 0.5 * max(env[100:])                            # the level moves with the slip, no pattern of its own
    synth = ss.Synth()
    z = []
    for i in range(400):
        load = 3000.0 + 900.0 * math.sin(2 * math.pi * 1.5 * i * 0.01)
        synth.update(frame(rpm=3000.0, speed=30.0, tyre_slip_angle=(0.5, 0.5, 0.1, 0.1), tyre_load=(load, load, 3000.0, 3000.0)))
        synth.render_parts(10)
        z.append(synth.rhythm['slide'])
    assert min(z[200:]) < 0.75 and max(z[200:]) > 0.95                      # it follows the hop
    flat = ss.Synth()
    for i in range(400):
        flat.update(frame(rpm=3000.0, speed=30.0, tyre_slip_angle=(0.5, 0.5, 0.1, 0.1), tyre_load=(3000.0 + 0.01 * (i % 2),) * 4))
        flat.render_parts(10)
    assert flat.rhythm['slide'] > 0.8                                       # a flat trace is not modulated (the physical floor)
    steady = ss.Synth()
    steady.update(frame(rpm=3000.0, speed=30.0, tyre_slip_angle=(0.5, 0.5, 0.1, 0.1)))
    assert steady.rhythm['slide'] == 1.0                                    # no channel: steady


def test_the_slide_rhythm_lives_with_several_updates_per_render():
    import math
    synth = ss.Synth()
    z = []
    for i in range(400):
        load = 3000.0 + 900.0 * math.sin(2 * math.pi * 1.5 * i * 0.01)
        for j in range(3):                                                   # (the live child: a few samples, then one render)
            synth.update(frame(rpm=3000.0, speed=30.0, tyre_slip_angle=(0.5, 0.5, 0.1, 0.1), tyre_load=(load, load, 3000.0, 3000.0)))
        synth.render_parts(10)
        z.append(synth.rhythm['slide'])
    assert min(z[200:]) < 0.75 and max(z[200:]) > 0.95


def _units(**kw):
    kw.setdefault('car', 'rbr/unknown')
    return ss.Synth._derived_angle_units(ss.Frame(ss.frame_of(frame(**kw))))


def test_rbr_slide_is_derived_from_the_cars_motion_when_the_game_sends_no_slip_angle():
    b = 2.6 * 0.58                       # the assumed wheelbase, the default weight split
    assert _units(vel=(20.0, 0.0, 0.0), yaw_rate=0.0, steer=0.0, speed=20.0) == 0.0
    drift = _units(vel=(20.0, 2.0, 0.0), yaw_rate=0.0, steer=0.0, speed=20.1)            # sideways, nothing else
    assert drift == pytest.approx(math.atan2(2.0, 20.0) / ss.PEAK_ANGLE)
    yaw = _units(vel=(20.0, 0.0, 0.0), yaw_rate=0.3, steer=0.0, speed=20.0)              # the rear swings out: it is the worse axle
    assert yaw == pytest.approx(math.atan2(b * 0.3, 20.0) / ss.PEAK_ANGLE)
    lock = ss._road_lock('rbr/unknown')
    wheel = _units(vel=(20.0, 0.0, 0.0), yaw_rate=0.0, steer=0.2, speed=20.0)            # steered, car not turning: front slip
    assert wheel == pytest.approx(0.2 * lock / ss.PEAK_ANGLE)
    # delta = L r / v at low slip (Ackermann) leaves a small front angle: nothing near the peak
    r, v = 0.2, 15.0
    grip = _units(vel=(v, 0.0, 0.0), yaw_rate=r, steer=2.6 * r / v / lock, speed=v)
    assert grip < 0.25
    assert _units(vel=(1.0, 1.0, 0.0), yaw_rate=0.0, steer=0.0, speed=1.4) is None        # no slide standing still
    assert _units(vel=None, yaw_rate=0.0, steer=0.0, speed=20.0) is None


def test_rbr_slide_reaches_the_shaker_through_the_frame_and_stays_quiet_in_grip():
    synth = ss.Synth()
    synth.update(frame(game='rbr', rpm=4000.0, speed=20.0, vel=(19.4, 5.0, 0.0), yaw_rate=0.0, steer=0.0, car='rbr/unknown'))
    assert synth.target['slide'] > 0.1
    synth.update(frame(game='rbr', rpm=4000.0, speed=20.0, vel=(20.0, 0.1, 0.0), yaw_rate=0.0, steer=0.0, car='rbr/unknown'))
    assert synth.target['slide'] == 0.0


def test_the_derived_slide_is_used_only_where_the_game_sends_no_slip_channel():
    sliding = dict(rpm=4000.0, speed=20.0, vel=(19.4, 5.0, 0.0), yaw_rate=0.0, steer=0.0, car='rbr/unknown')
    for channel in ({'tyre_slip_angle': (0.01,) * 4}, {'slip_angle': (0.01,) * 4, 'slip_kind': 'normalised'},
                    {'combined_slip': (0.1,) * 4, 'slip_kind': 'normalised'}):
        synth = ss.Synth()
        synth.update(frame(game='rbr', **sliding, **channel))      # the game's own channel decides, however the car moves
        assert synth.target['slide'] == 0.0
    synth = ss.Synth()
    synth.update(frame(game='acr', **sliding, tyre_slip_angle=(0.02,) * 4))      # ACR's path is unchanged
    assert synth.target['slide'] == 0.0
    synth.update(frame(game='acr', **sliding))                     # a game other than RBR with no channel: no slide
    assert synth.target['slide'] == 0.0


def test_a_channel_a_game_lacks_is_skipped():
    synth = ss.Synth()
    synth.update(Sample(rpm=3000.0))                  # nothing but rpm
    assert synth.target['spin'] == synth.target['lock'] == synth.target['slide'] == 0.0
    assert len(synth.render(10)) == 10


def test_frame_round_trips_a_sample():
    s = frame(rpm=1234.0, gear=3, wheel_rot=(1.0, 2.0, 3.0, 4.0))
    f = ss.Frame(pickle.loads(pickle.dumps(ss.frame_of(s))))
    assert f.rpm == 1234.0 and f.gear == 3 and f.wheel_rot == (1.0, 2.0, 3.0, 4.0) and f.torque is None


def _bands(hz, amp=0.5):
    mapper = ss.ErmMapper()
    return mapper.feed([amp * math.sin(2 * math.pi * hz * i / ss.RATE) for i in range(2000)])


def test_band_split_is_complementary_at_80_hz():
    strong, weak = _bands(17.0)
    assert strong == pytest.approx(0.5, abs=0.06) and weak < 0.02
    strong, weak = _bands(40.0)
    assert strong > 0.45 and weak < 0.08                       # (the old split sent 50 % of 30 Hz to the weak motor)
    strong, weak = _bands(80.0)
    assert strong == pytest.approx(weak, rel=0.15) and strong == pytest.approx(0.25, abs=0.03)   # -6 dB each
    strong, weak = _bands(160.0)
    assert weak > 0.45 and strong < 0.08
    strong, weak = _bands(30.0)
    assert strong > 0.48 and weak < 0.03


def test_erm_hysteresis_keeps_a_motor_from_chattering():
    mapper = ss.ErmMapper()
    just_over, just_under = ss.ERM_FLOOR * 1.02, ss.ERM_FLOOR * 0.9
    assert mapper.magnitudes(just_over, 0.0)[0] > 0
    assert mapper.magnitudes(just_under, 0.0)[0] > 0           # on: stays on down to 70 % of the floor
    assert mapper.magnitudes(ss.ERM_FLOOR * 0.6, 0.0)[0] == 0
    assert mapper.magnitudes(just_under, 0.0)[0] == 0          # off: needs the floor to start again


def test_erm_threshold_lifts_small_values_and_cuts_noise():
    m = ss.ErmMapper.magnitude
    assert m(0.0) == 0.0 and m(ss.ERM_FLOOR * 0.9) == 0.0
    assert m(ss.ERM_FLOOR * 1.01) >= ss.ERM_START - 1.0 / ss.ErmMapper.STEPS
    assert m(1.0) == 1.0 and m(0.5) > m(0.2)


class WriteOnlyFd:
    """What the daemon's broker hands over: a descriptor opened O_WRONLY, which python-evdev's `write` refuses. The
    kernel's struct input_event records written to it are read back from the other end of a pipe."""
    def _open_fd(self):
        self._rd, self.fd = os.pipe()
        os.set_blocking(self._rd, False)
        self._seen = []

    def write(self, etype, code, value):
        from evdev.eventio import EvdevError
        raise EvdevError('no write access to device "%s"' % self.path)

    @property
    def writes(self):
        try:
            data = os.read(self._rd, 1 << 16)
        except BlockingIOError:
            data = b''
        for i in range(0, len(data), FF_EVENT.size):
            self._seen.append(FF_EVENT.unpack(data[i:i + FF_EVENT.size])[2:])
        return self._seen


FF_EVENT = struct.Struct('llHHi')


class FakeDev(WriteOnlyFd):
    def __init__(self, path, name, ff):
        self.path, self.name, self._ff = path, name, ff
        self.uploads, self.erased, self.closed = [], [], False
        self._open_fd()

    def capabilities(self):
        return {ecodes.EV_FF: list(self._ff)}

    def upload_effect(self, effect):
        self.uploads.append((effect.id, effect.u.ff_rumble_effect.strong_magnitude, effect.u.ff_rumble_effect.weak_magnitude))
        return 3

    def erase_effect(self, i):
        self.erased.append(i)

    def close(self):
        self.closed = True


def _sysfs(tmp_path, nodes):
    for node, name, ff in nodes:
        base = tmp_path / node / 'device'
        (base / 'capabilities').mkdir(parents=True)
        (base / 'name').write_text(name + '\n')
        (base / 'capabilities' / 'ff').write_text(ff + '\n')
    return str(tmp_path)


def test_pad_candidates_come_from_sysfs_without_opening_a_device(tmp_path, monkeypatch):
    import evdev
    monkeypatch.setattr(evdev, 'InputDevice', lambda *a: pytest.fail("a device was opened"))
    def word(codes):                      # sysfs: words of 64 bits, the highest first
        value = sum(1 << c for c in codes)
        return ' '.join('%x' % (value >> (64 * i) & (1 << 64) - 1) for i in range(value.bit_length() // 64, -1, -1))
    root = _sysfs(tmp_path, [
        ('event28', 'Microsoft X-Box 360 pad', word([ecodes.FF_RUMBLE, ecodes.FF_PERIODIC])),
        ('event5', 'Logitech G29', word([ecodes.FF_RUMBLE, ecodes.FF_CONSTANT, ecodes.FF_SPRING])),
        ('event2', 'Mouse', '0')])
    assert sp.pad_candidates(root=root) == [('/dev/input/event28', 'Microsoft X-Box 360 pad')]
    assert sp._ff_codes('107030000 0') >= {ecodes.FF_RUMBLE}


def test_pad_choice_skips_wheels_and_honours_a_name():
    wheel = FakeDev('/dev/input/event5', 'Logitech G29', (ecodes.FF_CONSTANT, ecodes.FF_SPRING, ecodes.FF_RUMBLE))
    pad = FakeDev('/dev/input/event28', 'Microsoft X-Box 360 pad', (ecodes.FF_RUMBLE, ecodes.FF_PERIODIC))
    pad2 = FakeDev('/dev/input/event30', 'Other pad', (ecodes.FF_RUMBLE,))
    mouse = FakeDev('/dev/input/event2', 'Mouse', ())
    found = sp.pad_candidates([wheel, pad, pad2, mouse])
    assert [p for p, _ in found] == ['/dev/input/event28', '/dev/input/event30']
    assert sp.pick_pad(found) == '/dev/input/event28'
    assert sp.pick_pad(found, 'Other pad') == '/dev/input/event30'
    assert sp.pick_pad(found, 'Gone pad') is None
    assert sp.pick_pad([]) is None


def test_pad_output_writes_only_on_change_and_stops_cleanly():
    dev = FakeDev('/dev/input/event28', 'pad', (ecodes.FF_RUMBLE,))
    out = sp.PadOutput(dev.path, opener=lambda path: dev)
    assert out.set(0.5, 0.25, now=100.0)
    assert not out.set(0.5, 0.25, now=100.5)                       # unchanged: nothing sent
    assert out.set(0.6, 0.25, now=100.6)
    assert (ecodes.EV_FF, 3, 1) in dev.writes
    assert dev.uploads[0][1:] == (round(0.5 * 0xFFFF), round(0.25 * 0xFFFF))
    assert dev.uploads[1][0] == 3                                   # the same effect updated in place
    assert out.set(0.6, 0.25, now=100.6 + sp.KEEPALIVE + 1)         # about to run out: sent again
    out.close()
    assert dev.erased == [3] and dev.closed and dev.writes[-1] == (ecodes.EV_FF, 3, 0)


def test_child_loop_plays_samples_and_stops_at_eof(monkeypatch):
    dev = FakeDev('/dev/input/event28', 'pad', (ecodes.FF_RUMBLE,))
    monkeypatch.setattr(sp, 'pad_candidates', lambda devices=None, root=None: [(dev.path, dev.name)])
    monkeypatch.setattr(sp, '_prctl', lambda *a: None)
    parent, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    s = frame(rpm=900.0, throttle=0.0, idle_rpm=900.0, max_rpm=7000.0)

    def feed():
        parent.send(pickle.dumps(('cfg', True, None, 100, 100)))
        end = time.monotonic() + 0.4
        while time.monotonic() < end:
            parent.send(pickle.dumps(('s', ss.frame_of(s))))
            time.sleep(0.01)
        parent.close()
    import threading
    t = _feeder(feed)
    t.start()
    import signal as _signal
    monkeypatch.setattr(_signal, 'signal', lambda *a: None)
    try:
        sp._child_main(child, 0, opener=lambda path: dev)
    finally:
        child.close()                               # (a feed still sending ends instead of waiting)
        t.join(5)
    assert dev.uploads and any(w > 0 or s_ > 0 for _id, s_, w in dev.uploads)
    assert dev.erased == [3] and dev.closed


def test_offer_never_blocks_and_is_silent_when_off():
    shaker = sp.ShakerProcess()
    t0 = time.monotonic()
    for _ in range(1000):
        shaker.offer(0.0, frame(rpm=3000.0))                          # off, no child: returns at once
    assert time.monotonic() - t0 < 0.5
    a, b = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    a.setblocking(False)
    shaker._sock = a
    shaker._cfg = (True, None, 100, 100)
    t0 = time.monotonic()
    for _ in range(20000):                                            # nobody reads: the buffer fills, offers are dropped
        shaker.offer(0.0, frame(rpm=3000.0))
    assert time.monotonic() - t0 < 5.0
    assert shaker.dropped > 0
    a.close()
    b.close()


def test_a_real_child_starts_with_the_pad_off_and_ends_with_the_gui_side():
    # enabled False: the child never looks for a pad (no device is touched); only its lifecycle is checked
    shaker = sp.ShakerProcess()
    shaker._spawn()
    proc = shaker._proc
    time.sleep(0.5)
    assert proc.poll() is None
    shaker._cfg = (True, None, 100, 100)
    shaker.offer(0.0, frame(rpm=3000.0))                              # it takes the sample without a pad (cfg still off there)
    shaker._cfg = (False, None, 100, 100)
    shaker.stop()
    assert proc.poll() is not None and proc.returncode in (0, -15)


def test_acr_wheelspin_follows_the_games_own_slip_ratio_not_the_radius_guess():
    synth = ss.Synth()
    # the game says the rears slip 0.3 raw (2 peaks): spin, whatever the wheel speeds say
    s = frame(rpm=6000.0, throttle=1.0, speed=20.0, wheel_rot=(60.0,) * 4, tyre_slip_ratio=(0.0, 0.0, 0.3, 0.3))
    synth.update(s)
    assert synth.traction['spin'] == pytest.approx(2.0)
    s.tyre_slip_ratio = (0.0, 0.0, 0.02, 0.02)                 # grip: nothing, though wheel_rot x 0.33 is far over the speed
    synth.update(s)
    assert synth.target['spin'] == 0.0
    s.throttle, s.brake, s.tyre_slip_ratio = 0.0, 1.0, (-0.4, -0.4, -0.1, -0.1)
    synth.update(s)
    assert synth.target['lock'] > 0.1


def test_forza_slip_sign_spin_positive_lock_negative():
    synth = ss.Synth()
    s = frame(rpm=6000.0, throttle=1.0, speed=8.0, slip_kind='normalised', slip_ratio=(0.1, 0.1, 6.0, 6.0))
    synth.update(s)
    assert synth.target['spin'] > 0.1 and synth.target['lock'] == 0.0
    s.throttle, s.brake, s.speed, s.slip_ratio = 0.0, 1.0, 30.0, (-2.0, -2.0, -1.5, -1.5)
    synth.update(s)
    assert synth.target['lock'] > 0.1 and synth.target['spin'] == 0.0


def test_rbr_lock_needs_the_brake_and_a_straight_line():
    synth = ss.Synth()
    s = frame(rpm=3000.0, throttle=0.0, brake=1.0, speed=30.0, wheels_speed=10.0, yaw_rate=0.05)
    synth.update(s)
    assert synth.target['lock'] > 0.3
    s.yaw_rate = 0.8                                           # a gravel slide: the body is turning
    synth.update(s)
    assert synth.target['lock'] == 0.0
    s.yaw_rate, s.brake = 0.0, 0.0                             # no brake: the wheels are slower for another reason
    synth.update(s)
    assert synth.target['lock'] == 0.0


def test_rbr_limiter_is_learnt_from_repeated_cuts_not_each_new_top():
    synth = ss.Synth()
    gear = 3

    def climb(top):
        for r in range(4000, int(top), 50):
            synth.update(frame(rpm=float(r), throttle=1.0, gear=gear, car='rbr/1'))
            synth.render(5)
        synth.update(frame(rpm=top * 0.96, throttle=1.0, gear=gear, car='rbr/1'))
        synth.render(5)
    for top in (6000.0, 6500.0, 7000.0):                       # each a new highest rpm: no limiter
        climb(top)
        assert not synth.limiter
    for _ in range(3):                                         # the same rpm cut three times
        climb(8000.0)
    synth.update(frame(rpm=7990.0, throttle=1.0, gear=gear, car='rbr/1'))
    assert synth.limiter
    synth.update(frame(rpm=5000.0, throttle=1.0, gear=gear, car='rbr/1'))
    assert not synth.limiter


def test_a_new_car_forgets_what_the_last_one_taught():
    synth = ss.Synth()
    synth.update(frame(rpm=9000.0, throttle=0.5, car='a'))
    synth._torque_max = 400.0
    assert synth._rpm_max == 9000.0
    synth.update(frame(rpm=2000.0, throttle=0.5, car='b'))
    assert synth._rpm_max == 2000.0 and synth._torque_max == 0.0 and synth._limit is None


def test_shaker_settings_need_no_wheel_and_survive_a_restart(tmp_path):
    from oversteer.model import Model
    store = str(tmp_path / 'seat_shaker.ini')
    old = Model.shaker_store, Model.shaker_global
    try:
        Model.load_shaker_store(store)
        model = Model.__new__(Model)
        model.data, model.ui = {}, None                        # no wheel, no profile
        model.set_seat_shaker(True)
        model.set_seat_shaker_engine(40)
        model.set_seat_shaker_device('Pad')
        Model.load_shaker_store(store)                         # a new start
        other = Model.__new__(Model)
        other.data, other.ui = {'seat_shaker': None}, None     # a profile that does not carry the keys
        assert other.get_seat_shaker() is True and other.get_seat_shaker_engine() == 40
        assert other.get_seat_shaker_traction() == 100 and other.get_seat_shaker_device() == 'Pad'
        other.data['seat_shaker'] = False                      # a profile that does: it wins
        assert other.get_seat_shaker() is False
    finally:
        Model.shaker_store, Model.shaker_global = old


def test_a_profile_load_and_a_start_with_no_wheel_apply_the_shaker(tmp_path):
    from unittest import mock
    from oversteer.gui import Gui
    (tmp_path / 'p.ini').write_text('[DEFAULT]\nseat_shaker = 1\n')
    gui = mock.MagicMock()
    gui.app.profile_path = str(tmp_path)
    Gui.load_profile(gui, 'p')
    gui.apply_seat_shaker.assert_called()
    gui = mock.MagicMock()
    gui.calibration = None
    gui.device_manager.get_device.return_value = None
    gui.device = None
    Gui.change_device(gui, 'none')
    gui.apply_seat_shaker.assert_called()


def test_toggling_the_switch_clears_a_failed_state():
    shaker = sp.ShakerProcess()
    shaker._failures, shaker.status = 9, 'failed'
    shaker.set_config(True)
    assert shaker._failures == 0 and shaker.status == 'on'


# -- audio output (fakes only: no sound device is opened, nothing plays) --

def _spectrum(x, rate):
    import numpy as np
    x = np.asarray(x, dtype=float)
    mag = np.abs(np.fft.rfft(x * np.hanning(len(x))))
    return np.fft.rfftfreq(len(x), 1.0 / rate), mag


def _engine_renderer(rpm, **kw):
    from oversteer import seat_shaker_audio as sa
    r = sa.AudioRenderer()
    r.synth.set_levels(1.0, 1.0)
    r.update(frame(rpm=rpm, throttle=1.0, max_rpm=9000.0, idle_rpm=900.0, cylinders=4, **kw))
    r.samples(sa.AUDIO_RATE // 2)                             # let the smoothing settle
    return r


def test_audio_waveform_at_48k_has_the_engines_firing_frequency():
    from oversteer import seat_shaker_audio as sa
    r = _engine_renderer(3000.0)                              # 4 cylinders: 3000 / 60 x 2 = 100 Hz
    x = r.samples(sa.AUDIO_RATE)
    assert len(x) == 48000 and max(abs(v) for v in x) <= 1.0 and rms(x) > 0.05
    freq, mag = _spectrum(x, sa.AUDIO_RATE)
    assert abs(freq[mag.argmax()] - 100.0) < 2.0
    harmonic = mag[(freq > 195) & (freq < 205)].max()          # the 2nd harmonic is in the band too
    assert 0.03 < harmonic / mag.max() < 0.6


def test_audio_waveform_is_limited_to_the_transducers_band():
    from oversteer import seat_shaker_audio as sa
    low, high = _engine_renderer(3000.0), _engine_renderer(24000.0)       # 100 Hz and 800 Hz fundamentals
    # the synth alone is as loud at both; the band limit takes the high one away, the low one passes
    assert rms(low.samples(sa.AUDIO_RATE)) > 20 * rms(high.samples(sa.AUDIO_RATE))
    for hz, lo, hi in ((50.0, 0.9, 1.1), (200.0, 0.45, 0.55), (1000.0, 0.0, 0.01)):    # gain at a few Hz: -6 dB at the corner
        r2 = sa.AudioRenderer()
        sine = [math.sin(2 * math.pi * hz * i / sa.AUDIO_RATE) for i in range(sa.AUDIO_RATE // 2)]
        out = [r2.lp[1](r2.lp[0](v)) for v in sine]
        gain = rms(out[len(out) // 2:]) / rms(sine[len(sine) // 2:])
        assert lo <= gain <= hi, (hz, gain)


def test_audio_frames_are_s16_stereo_and_idle_after_silence():
    from oversteer import seat_shaker_audio as sa
    r = _engine_renderer(3000.0)
    data = r.render(480)
    assert len(data) == 480 * 2 * 2 and not r.idle
    import array
    pcm = array.array('h', data)
    assert pcm[0::2] == pcm[1::2] and max(map(abs, pcm)) > 100
    r.update(None)
    for _ in range(300):                                       # the synth fades, then a second of nothing
        r.render(480)
    assert r.idle
    assert r.render(480) == bytes(480 * 4)                     # zeros, without rendering
    r.update(frame(rpm=3000.0, throttle=1.0, max_rpm=7000.0))
    assert not r.idle                                          # a sound again: rendered


def test_audio_never_reaches_full_scale_and_has_no_dc():
    from oversteer import seat_shaker_audio as sa
    r = sa.AudioRenderer()
    r.synth.set_levels(1.0, 1.0)
    # every source at once at full tilt: engine on the limiter, spin, lock, abs, slide, road
    r.update(frame(rpm=7900.0, throttle=1.0, max_rpm=8000.0, brake=1.0, speed=30.0, drivetrain='awd',
                   tyre_slip_ratio=(-0.9, -0.9, 0.9, 0.9), tyre_slip_angle=(0.5,) * 4, abs_active=True,
                   surface_rumble=(1.0,) * 4, cylinders=4))
    x = r.samples(sa.AUDIO_RATE)
    assert max(abs(v) for v in x) < 0.9
    assert abs(sum(x[sa.AUDIO_RATE // 2:]) / (sa.AUDIO_RATE // 2)) < 0.02
    assert sa.soft_limit(0.3) == 0.3 and sa.soft_limit(5.0) <= sa.CEILING and sa.soft_limit(-5.0) == -sa.soft_limit(5.0)
    g = sa.AudioRenderer()                                    # the infrasonic end: 5 Hz is taken out
    sine = [math.sin(2 * math.pi * 5.0 * i / sa.AUDIO_RATE) for i in range(sa.AUDIO_RATE)]
    out = [g.lp[1](g.lp[0](g.hp[1](g.hp[0](v)))) for v in sine]
    assert rms(out[sa.AUDIO_RATE // 2:]) < 0.2 * rms(sine)


def test_audio_starts_with_a_fade_in_and_ends_with_a_fade_to_zero():
    from oversteer import seat_shaker_audio as sa
    r = sa.AudioRenderer()
    r.synth.set_levels(1.0, 1.0)
    r.update(frame(rpm=3000.0, throttle=1.0, max_rpm=7000.0, cylinders=4))
    first = r.samples(int(sa.FADE_S * sa.AUDIO_RATE))
    assert abs(first[0]) < 0.01 and r.gain == pytest.approx(1.0)
    r.samples(sa.AUDIO_RATE // 5)
    import array
    tail = array.array('h', r.fade_out())
    n = len(tail) // 2
    assert n == int(sa.FADE_S * sa.AUDIO_RATE)
    assert max(abs(v) for v in tail[:200]) > 500                # it starts where the waveform was
    assert max(abs(v) for v in tail[-20:]) < 200 and abs(tail[-2]) < 40       # and ends at zero
    r.fade_in()
    assert r.gain == 0.0 and r.gain_target == 1.0


class FakeSrc:
    def __init__(self, gst=None):
        self.props, self.buffers, self.gst, self.level = {}, [], gst, 0

    def set_property(self, key, value):
        self.props[key] = value

    def get_property(self, key):
        assert key == 'current-level-bytes'
        return self.level

    def emit(self, name, buf=None):
        if name == 'end-of-stream':
            self.gst.events.append('eos')
            return 'ok'
        assert name == 'push-buffer'
        self.buffers.append(buf)
        return self.gst.flow


class FakeBuf(bytes):
    pass


class FakeGst:
    SECOND = 10 ** 9

    class State:
        PLAYING, NULL = 'playing', 'null'

    class StateChangeReturn:
        FAILURE, ASYNC = 'failure', 'async'

    class FlowReturn:
        OK, FLUSHING, ERROR = 'ok', 'flushing', 'error'

    class MessageType:
        ERROR, EOS = 1, 2

    class Buffer:
        @staticmethod
        def new_wrapped(data):
            class B:
                pass
            b = B()
            b.data = bytes(data)
            return b

    def __init__(self):
        self.desc = None
        self.states = []
        self.events = []
        self.flow = 'ok'
        self.state_result = 'async'
        self.bus_error = None
        self.src, self.sink = FakeSrc(self), FakeSrc(self)
        gst = self

        class Msg:
            def parse_error(self):
                return type('E', (), {'message': gst.bus_error})(), None

        class Bus:
            def timed_pop_filtered(self, timeout, types):
                if types == 1 and gst.bus_error:
                    return Msg()
                if types == 3:
                    gst.events.append('wait-eos')
                return None

        class Pipeline:
            def get_by_name(self, name):
                return gst.src if name == 'src' else gst.sink

            def set_state(self, state):
                gst.states.append(state)
                return gst.state_result

            def get_bus(self):
                return Bus()
        self.pipeline = Pipeline()

    def parse_launch(self, desc):
        self.desc = desc
        return self.pipeline


def test_audio_output_builds_a_small_buffer_pulse_pipeline_and_closes_with_a_fade():
    from oversteer import seat_shaker_audio as sa
    gst = FakeGst()
    out = sa.AudioOutput('alsa_output.usb-card', gst=gst)
    assert gst.desc.startswith('appsrc') and 'audioconvert' in gst.desc and 'pulsesink' in gst.desc
    assert 'rate=48000' in gst.desc and 'buffer-time=12000' in gst.desc and 'latency-time=4000' in gst.desc
    assert 'do-timestamp=false' in gst.desc
    assert gst.sink.props == {'device': 'alsa_output.usb-card', 'sync': False} and gst.states == ['playing']
    assert gst.src.props['leaky-type'] == 2
    assert out.configured_latency_ms() < 30.0
    assert out.wanted_frames() == int(sa.TARGET_QUEUE_MS / 1000.0 * 48000)       # an empty queue: topped up
    gst.src.level = 4 * 48000 * 4 // 100
    assert out.wanted_frames() == 0                                              # full enough: nothing
    assert out.push(b'\x00\x01' * 480) and out.push(b'\x00\x01' * 480)
    assert [b.pts for b in gst.src.buffers] == [0, 240 * 10 ** 9 // 48000 * 1]    # from the sample count, not a clock
    out.close(b'\x00\x01' * 100)
    out.close()
    last = gst.src.buffers[-1].data
    assert last[:200] == b'\x00\x01' * 100 and not any(last[200:]) and len(last) == 200 + int(0.06 * 48000) * 4   # the fade, then silence
    assert gst.events == ['eos', 'wait-eos'] and len(gst.src.buffers) == 3       # the tail, then end of stream, then down
    assert gst.states == ['playing', 'null'] and not out.push(b'\x00\x01')
    default = sa.AudioOutput(None, gst=FakeGst())              # no device: the system default is left alone
    assert 'device' not in default.sink.props


def test_a_dead_audio_output_is_noticed_from_the_bus_the_push_and_the_start():
    from oversteer import seat_shaker_audio as sa
    gst = FakeGst()
    out = sa.AudioOutput(None, gst=gst)
    assert out.failed() is None
    gst.bus_error = 'Connection terminated'
    assert out.failed() == 'Connection terminated'
    out.close(b'\x00\x01' * 10)                                # dead: no fade, no wait for the end of stream
    assert gst.events == [] and gst.states[-1] == 'null'
    gst = FakeGst()
    out = sa.AudioOutput(None, gst=gst)
    gst.flow = 'error'
    assert not out.push(b'\x00\x01' * 10) and out.failed()
    bad = FakeGst()
    bad.state_result = 'failure'
    with pytest.raises(RuntimeError):
        sa.AudioOutput(None, gst=bad)
    assert bad.states[-1] == 'null'


def test_the_real_pipeline_description_parses_in_gstreamer_with_a_fakesink():
    gi = pytest.importorskip('gi')
    from oversteer import seat_shaker_audio as sa
    try:
        Gst = sa._gst()
    except (ImportError, ValueError):
        pytest.skip("no GStreamer")
    pipe = Gst.parse_launch(sa.pipeline_description(sink='fakesink name=sink'))     # parsed, never set playing
    src = pipe.get_by_name('src')
    assert src.get_property('max-bytes') == int(48000 * 4 * sa.MAX_QUEUE_MS / 1000) and not src.get_property('do-timestamp')
    assert src.get_property('current-level-bytes') == 0
    assert 'rate=(int)48000' in src.get_property('caps').to_string()
    real = Gst.parse_launch(sa.pipeline_description())
    assert real.get_by_name('sink').get_property('buffer-time') == sa.BUFFER_US
    assert real.get_by_name('sink').get_property('latency-time') == sa.LATENCY_US


def test_sound_outputs_are_listed_by_the_device_monitor_without_opening_one():
    from oversteer import seat_shaker_audio as sa

    class Props:
        def __init__(self, d):
            self.d = d

        def get_string(self, key):
            return self.d.get(key)

    class Dev:
        def __init__(self, name, props, internal=None):
            self.name, self.props, self.internal = name, props, internal

        def get_display_name(self):
            return self.name

        def get_properties(self):
            return Props(self.props)

        def get_property(self, key):
            assert key == 'internal-name'
            return self.internal

    class Monitor:
        started = stopped = False
        filters = []

        def add_filter(self, klass, caps):
            self.filters.append(klass)

        def start(self):
            Monitor.started = True

        def stop(self):
            Monitor.stopped = True

        def get_devices(self):
            return [Dev('USB card', {'node.name': 'node.usb', 'device.name': 'alsa_card.usb'}, 'alsa_output.usb'),
                    Dev('Built-in', {'node.name': 'alsa_output.pci', 'device.name': 'alsa_card.pci'}),
                    Dev('No name', {'device.name': 'alsa_card.x'})]      # (a card's name is not a sink)

    class Gst:
        class DeviceMonitor:
            @staticmethod
            def new():
                return Monitor()
    assert sa.list_sinks(Gst) == [('alsa_output.pci', 'Built-in'), ('alsa_output.usb', 'USB card')]
    assert Monitor.filters == ['Audio/Sink'] and Monitor.started and Monitor.stopped
    assert sa.list_sinks(object()) == []                       # no GStreamer: an empty list, not an error


class FakeAudio:
    def __init__(self, device):
        self.device, self.pushed, self.closed, self.tail, self.error = device, [], False, None, None

    def wanted_frames(self):
        return 480

    def failed(self):
        return self.error

    def push(self, data):
        self.pushed.append(len(data))
        return True

    def close(self, tail=None):
        self.closed, self.tail = True, tail


def _run_child(monkeypatch, messages, seconds, **kw):
    import threading
    import signal as _signal
    monkeypatch.setattr(sp, '_prctl', lambda *a: None)
    monkeypatch.setattr(_signal, 'signal', lambda *a: None)
    monkeypatch.setattr(sp, 'pad_candidates', lambda devices=None, root=None: [('/dev/input/event28', 'pad')])
    parent, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    answers = kw.pop('answers', None)                 # a list to take what the child sent back

    def feed():
        for m in messages[:1]:
            parent.send(pickle.dumps(m))
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            for m in messages[1:]:
                parent.send(pickle.dumps(m))
            time.sleep(0.01)
        while answers is not None:
            try:
                answers.append(pickle.loads(parent.recv(1 << 16, socket.MSG_DONTWAIT)))
            except OSError:
                break
        parent.close()
    t = _feeder(feed)
    t.start()
    try:
        sp._child_main(child, 0, **kw)
    finally:
        child.close()                               # (a feed still sending ends instead of waiting)
        t.join(5)


def test_child_plays_audio_only_when_on_and_audio_is_chosen_and_closes_at_eof(monkeypatch):
    opened = []
    pads = []

    def audio_opener(device):
        opened.append(FakeAudio(device))
        return opened[-1]
    s = ('s', ss.frame_of(frame(rpm=3000.0, throttle=1.0, max_rpm=7000.0)))
    _run_child(monkeypatch, [('cfg', True, None, 100, 100, 'audio', 'sink.a'), s], 0.4,
               opener=lambda path: pads.append(path), audio_opener=audio_opener)
    assert len(opened) == 1 and opened[0].device == 'sink.a' and opened[0].closed
    assert opened[0].tail and len(opened[0].tail) == int(0.04 * 48000) * 4       # at EOF: a fade to zero, then stop
    assert opened[0].pushed and sum(opened[0].pushed) > 0 and not pads    # audio, and the pad never touched
    opened.clear()
    _run_child(monkeypatch, [('cfg', False, None, 100, 100, 'audio', None), s], 0.2, audio_opener=audio_opener)
    assert not opened                                                     # off: nothing is opened
    _run_child(monkeypatch, [('cfg', True, None, 100, 100, 'controller', None), s], 0.2,
               opener=lambda path: FakeDev(path, 'pad', (ecodes.FF_RUMBLE,)), audio_opener=audio_opener)
    assert not opened                                                     # controller output: no audio


def test_switching_the_output_closes_the_audio_output(monkeypatch):
    opened = []

    def audio_opener(device):
        opened.append(FakeAudio(device))
        return opened[-1]
    import threading
    import signal as _signal
    monkeypatch.setattr(sp, '_prctl', lambda *a: None)
    monkeypatch.setattr(_signal, 'signal', lambda *a: None)
    monkeypatch.setattr(sp, 'pad_candidates', lambda devices=None, root=None: [])
    parent, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)

    def feed():
        parent.send(pickle.dumps(('cfg', True, None, 100, 100, 'audio', None)))
        time.sleep(0.3)
        parent.send(pickle.dumps(('cfg', True, None, 100, 100, 'controller', None)))
        time.sleep(0.2)
        assert opened and opened[0].closed                          # closed by the switch, before EOF
        parent.close()
    t = _feeder(feed)
    t.start()
    try:
        sp._child_main(child, 0, audio_opener=audio_opener)
    finally:
        child.close()                               # (a feed still sending ends instead of waiting)
        t.join(5)


def test_a_failing_audio_output_does_not_stop_the_child(monkeypatch):
    def broken(device):
        raise RuntimeError("no sound server")
    _run_child(monkeypatch, [('cfg', True, None, 100, 100, 'audio', None)], 0.2, audio_opener=broken)


def test_set_config_carries_the_output_and_sink():
    shaker = sp.ShakerProcess()
    shaker.set_config(True, 'Pad', 50, 60, 'audio', 'sink.a')
    assert shaker._cfg == (True, 'Pad', 50, 60, 'audio', 'sink.a', ('audio',))
    shaker.set_config(True, None, 100, 100, 'bogus')
    assert shaker._cfg[4:] == ('controller', None, ('pad:',))


def test_output_settings_round_trip_and_fall_back_app_wide(tmp_path):
    from oversteer.model import Model
    store = str(tmp_path / 'seat_shaker.ini')
    old = Model.shaker_store, Model.shaker_global
    try:
        Model.load_shaker_store(store)
        model = Model.__new__(Model)
        model.data, model.ui = {'seat_shaker': None}, None
        assert model.get_seat_shaker_output() == 'controller' and model.get_seat_shaker_audio_device() is None
        model.set_seat_shaker_output('audio')
        model.set_seat_shaker_audio_device('alsa_output.usb')
        model.set_seat_shaker_output('nonsense')                   # not an output: the default
        assert model.get_seat_shaker_output() == 'controller'
        model.set_seat_shaker_output('audio')
        Model.load_shaker_store(store)                             # a new start
        other = Model.__new__(Model)
        other.data, other.ui = {'seat_shaker': None}, None
        assert other.get_seat_shaker_output() == 'audio' and other.get_seat_shaker_audio_device() == 'alsa_output.usb'
        other.data['seat_shaker_output'] = 'controller'            # a profile that carries it wins
        assert other.get_seat_shaker_output() == 'controller'
        assert 'seat_shaker_output' in Model.SHAKER_KEYS and 'seat_shaker_audio_device' in Model.SHAKER_KEYS
    finally:
        Model.shaker_store, Model.shaker_global = old


def test_audio_channel_settings_round_trip_default_to_mono_and_swap(tmp_path):
    from oversteer.model import Model
    store = str(tmp_path / 'seat_shaker.ini')
    old = Model.shaker_store, Model.shaker_global
    try:
        Model.load_shaker_store(store)
        model = Model.__new__(Model)
        model.data, model.ui = {'seat_shaker': None}, None
        assert model.get_seat_shaker_channels() == ('both', 100, 'both', 100)          # nothing changes until assigned
        model.set_seat_shaker_channel('left', 'pedals', 60)
        model.set_seat_shaker_channel('right', 'nonsense', 250)
        assert model.get_seat_shaker_channels() == ('pedals', 60, 'both', 100)
        shown = []
        model.reference_values = None
        model.ui = types.SimpleNamespace(set_seat_shaker_channels=shown.append, disable_save_profile=lambda: None, controller=types.SimpleNamespace(apply_seat_shaker=lambda: None))
        model.swap_seat_shaker_channels()
        assert model.get_seat_shaker_channels() == ('both', 100, 'pedals', 60)
        assert shown == [('both', 100, 'pedals', 60)]                                   # the window's rows show it (no write-back)
        model.ui = None
        Model.load_shaker_store(store)                                                  # a new start: the app-wide copy
        other = Model.__new__(Model)
        other.data, other.ui = {'seat_shaker': None}, None
        assert other.get_seat_shaker_channels() == ('both', 100, 'pedals', 60)
        other.data['seat_shaker_left_zone'] = 'seat'                                   # a profile that carries it wins
        assert other.get_seat_shaker_channels()[0] == 'seat'
        assert 'seat_shaker_left_level' in Model.SHAKER_KEYS
    finally:
        Model.shaker_store, Model.shaker_global = old


def test_the_advice_row_shows_only_with_a_controller_output():
    gi = __import__('gi')
    gi.require_version('Gtk', '3.0')
    from gi.repository import Gtk
    from oversteer.gtk_ui import GtkUi
    ui = GtkUi.__new__(GtkUi)
    ui.seat_shaker_audio_row, ui.seat_shaker_advice_row = (Gtk.ListBoxRow() for _ in range(2))
    for row in (ui.seat_shaker_audio_row, ui.seat_shaker_advice_row):
        row.add(Gtk.Label(label='x'))
    GtkUi._show_seat_shaker_outputs(ui, ('pad:',))
    assert ui.seat_shaker_advice_row.get_visible() and not ui.seat_shaker_audio_row.get_visible()
    GtkUi._show_seat_shaker_outputs(ui, ('audio', 'pad:Pad'))
    assert not ui.seat_shaker_advice_row.get_visible() and ui.seat_shaker_audio_row.get_visible()
    assert 'driver' in GtkUi.SEAT_SHAKER_ADVICE and 'bass shaker' in GtkUi.SEAT_SHAKER_ADVICE


def test_a_dead_audio_output_is_reopened_with_a_backoff_and_logged_once(monkeypatch, capfd):
    opened = []
    now = [100.0]

    def audio_opener(device):
        opened.append(FakeAudio(device))
        return opened[-1]
    import threading
    import signal as _signal
    monkeypatch.setattr(sp, '_prctl', lambda *a: None)
    monkeypatch.setattr(_signal, 'signal', lambda *a: None)
    monkeypatch.setattr(sp, 'pad_candidates', lambda devices=None, root=None: [])
    parent, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)

    def tick():
        now[0] += 0.5
        return now[0]

    def feed():
        parent.send(pickle.dumps(('cfg', True, None, 100, 100, 'audio', None)))
        time.sleep(0.3)
        opened[0].error = 'Connection terminated'                   # the sound server died
        time.sleep(0.5)
        parent.close()
    t = _feeder(feed)
    t.start()
    try:
        sp._child_main(child, 0, audio_opener=audio_opener, clock=tick)
    finally:
        child.close()                               # (a feed still sending ends instead of waiting)
        t.join(5)
    assert opened[0].closed and opened[0].tail is None               # dead: closed without a fade
    assert len(opened) >= 2                                          # and reopened, after the delay
    stopped = [ln for ln in capfd.readouterr().err.splitlines() if 'stopped' in ln]     # (the child logs to stderr)
    assert len(stopped) == 1 and 'Connection terminated' in stopped[0]


def test_no_gstreamer_is_logged_once_and_not_retried(monkeypatch, capfd):
    calls = []

    def missing(device):
        calls.append(1)
        raise ImportError("No module named 'gi'")
    _run_child(monkeypatch, [('cfg', True, None, 100, 100, 'audio', None)], 0.3, audio_opener=missing)
    assert len(calls) == 1 and capfd.readouterr().err.count('unavailable') == 1
    assert sp._warn_limited(('a', 0.0), 'a', 10.0) == ('a', 0.0)      # the same warning inside a minute: not repeated
    assert sp._warn_limited(('a', 0.0), 'a', 100.0) == ('a', 100.0) and sp._warn_limited(('a', 0.0), 'b', 1.0)[0] == 'b'


# -- zones: each part where a real car puts it; the audio output's two channels --

def _zone_rms(synth, s, seconds=1.0):
    synth.update(s)
    mono, seat, pedals = synth.render_zones(int(seconds * synth.rate))
    return rms(mono[200:]), rms(seat[200:]), rms(pedals[200:])


def test_zones_route_each_part_where_a_car_puts_it_and_mono_is_unchanged():
    both = ss.Synth()
    plain = ss.Synth()
    s = frame(rpm=3000.0, throttle=1.0, max_rpm=7000.0, brake=1.0, speed=30.0, drivetrain='awd',
              tyre_slip_ratio=(-0.9, -0.9, -0.9, -0.9), abs_active=True)
    plain.update(s)
    mono = plain.render(1000)
    both.update(s)
    assert both.render_zones(1000)[0] == mono                              # the mono mix is exactly today's
    engine = _zone_rms(ss.Synth(), frame(rpm=3000.0, throttle=1.0, max_rpm=7000.0))
    assert engine[1] > engine[2] > 0.3 * engine[1]                         # seat over pedals, pedals still carry it
    braking = _zone_rms(ss.Synth(), frame(rpm=1000.0, throttle=0.0, brake=1.0, speed=30.0, drivetrain='awd',
                                          tyre_slip_ratio=(-0.9,) * 4, abs_active=True))
    assert braking[2] > braking[1] > 0.0                                  # lock-up and ABS: the pedals first
    spin = _zone_rms(ss.Synth(), frame(rpm=3000.0, throttle=1.0, speed=10.0, drivetrain='awd', max_rpm=7000.0,
                                       tyre_slip_ratio=(0.9,) * 4))
    assert spin[1] > 0 and spin[2] < 0.7 * spin[1]                         # wheelspin: the seat (the engine alone reaches the floor)


def test_a_clunk_is_smaller_at_the_pedals_and_the_surge_smaller_still():
    synth = ss.Synth()
    synth._thump = 1.0
    seat, pedals = synth.render_zones(200)[1:]
    assert 0.4 < max(abs(x) for x in pedals) / max(abs(x) for x in seat) < 0.6


def _audio_columns(left, right, seconds=0.5, **kw):
    from oversteer import seat_shaker_audio as sa
    r = sa.AudioRenderer()
    r.synth.set_levels(1.0, 1.0)
    r.set_channels((left, right))
    r.update(frame(rpm=1000.0, throttle=0.0, brake=1.0, speed=30.0, drivetrain='awd', tyre_slip_ratio=(-0.9,) * 4,
                   abs_active=True, **kw))
    r.channel_samples(sa.AUDIO_RATE // 4)
    return r, r.channel_samples(int(seconds * sa.AUDIO_RATE))


def test_audio_channels_default_to_the_mono_mix_and_follow_their_zone_and_strength():
    r, (l, rt) = _audio_columns(('both', 1.0), ('both', 1.0))
    assert l == rt and rms(l) > 0.02                                         # nothing changes until a channel is assigned
    _, (l, rt) = _audio_columns(('pedals', 1.0), ('seat', 1.0))
    assert rms(l) > 1.3 * rms(rt) > 0                                       # lock-up and ABS: the pedals' channel is the louder
    _, (l, rt) = _audio_columns(('off', 1.0), ('seat', 1.0))
    assert max(abs(x) for x in l) == 0.0 and rms(rt) > 0
    _, (full, _) = _audio_columns(('seat', 1.0), ('off', 1.0))
    _, (half, _) = _audio_columns(('seat', 0.5), ('off', 1.0))
    assert rms(half) == pytest.approx(0.5 * rms(full), rel=0.15)             # (before the soft limiter: below its knee, linear)
    r, (l, rt) = _audio_columns(('seat', 0.0), ('seat', 1.0))
    assert max(abs(x) for x in l) == 0.0


def test_the_audio_renderer_makes_interleaved_stereo_from_both_channels():
    import array
    from oversteer import seat_shaker_audio as sa
    r, _ = _audio_columns(('off', 1.0), ('seat', 1.0))
    pcm = array.array('h', r.render(2400))
    assert len(pcm) == 4800 and max(map(abs, pcm[0::2])) == 0 and max(map(abs, pcm[1::2])) > 100


def _pulses(x, rate):
    """How many separate bursts a channel has (gaps over 30 ms)."""
    count, last = 0, -1e9
    for i, v in enumerate(x):
        if abs(v) > 0.01:
            if i - last > 0.03 * rate:
                count += 1
            last = i
    return count


def test_the_test_signal_is_two_pulses_left_three_right_on_one_channel_only_at_its_strength():
    from oversteer import seat_shaker_audio as sa
    for channel, pulses in ((0, 2), (1, 3)):
        r = sa.AudioRenderer()
        r.set_channels((('seat', 0.8), ('pedals', 0.5)))
        r.update(frame(rpm=3000.0, throttle=1.0, max_rpm=7000.0))       # a game running: muted while the test plays
        r.channel_samples(sa.AUDIO_RATE // 4)
        r.start_test(channel)
        assert r.testing
        cols = r.channel_samples(int(sa.TEST_S * sa.AUDIO_RATE))
        assert _pulses(cols[channel][2400:], sa.AUDIO_RATE) == pulses       # (past the engine's last ring-down)
        assert max(abs(x) for x in cols[1 - channel][2400:]) < 0.005             # the other channel stays silent
        assert not r.testing                                              # 1.5 s, then back to the synth
        assert rms(r.channel_samples(sa.AUDIO_RATE // 2)[channel][4000:]) > 0.02
    peaks = []
    for strength in (1.0, 0.5):
        r = sa.AudioRenderer()
        r.set_channels((('both', strength), ('both', strength)))
        r.start_test(0)
        peaks.append(max(abs(x) for x in r.channel_samples(sa.AUDIO_RATE)[0]))
    assert 0.1 < peaks[0] < 0.4 and peaks[1] == pytest.approx(0.5 * peaks[0], rel=0.2)
    wave = sa.test_signal(0, 0.1 + 0.05)
    assert wave == pytest.approx(sa.TEST_LEVEL * math.sin(2 * math.pi * 40.0 * 0.05) * math.sin(math.pi * 0.25) ** 2)


def test_the_test_signal_plays_on_a_running_audio_output_with_no_game_and_never_on_a_pad(monkeypatch):
    import array
    opened = []

    class Bytes(FakeAudio):
        def push(self, data):
            self.pushed.append(data)
            return True

    def audio_opener(device):
        opened.append(Bytes(device))
        return opened[-1]
    pads = []
    _run_child(monkeypatch, [('cfg', True, None, 100, 100, 'audio', None, ('audio', 'pad:')),
                             ('chan', (('seat', 0.7), ('pedals', 0.7))), ('test', 1)], 0.5,
               opener=lambda path: pads.append(path) or FakeDev(path, 'pad', (ecodes.FF_RUMBLE,)), audio_opener=audio_opener)
    pcm = array.array('h', b''.join(opened[0].pushed))
    assert max(map(abs, pcm[0::2])) == 0 and max(map(abs, pcm[1::2])) > 1000      # right channel only
    magnitudes = [e for e in pads]
    assert all(isinstance(p, str) for p in magnitudes)
    opened.clear()
    _run_child(monkeypatch, [('cfg', True, None, 100, 100, 'controller', None, ('pad:',)), ('test', 0)], 0.3,
               opener=lambda path: FakeDev(path, 'pad', (ecodes.FF_RUMBLE,)), audio_opener=audio_opener)
    assert not opened                                                       # no audio output chosen: no test sound, no pad shake


def test_the_test_says_why_it_did_not_play(monkeypatch):
    def broken(device):
        raise OSError('no sound server')
    answers = []
    _run_child(monkeypatch, [('cfg', True, None, 100, 100, 'audio', None, ('audio',)), ('test', 0)], 0.3,
               audio_opener=broken, answers=answers)
    assert answers and {a for a in answers if a[0] == 'test'} == {('test', 'closed', None)}      # the output is not open: not "played"
    answers.clear()
    _run_child(monkeypatch, [('cfg', True, None, 100, 100, 'audio', None, ('audio',)), ('test', 0)], 0.3,
               audio_opener=lambda device: FakeAudio(device), answers=answers)
    assert answers and [a for a in answers if a[0] == 'test'][-1] == ('test', None, None)                  # (once the output is open)
    answers.clear()
    _run_child(monkeypatch, [('cfg', True, None, 100, 100, 'controller', None, ('pad:',)), ('test', 0)], 0.2,
               opener=lambda path: FakeDev(path, 'pad', (ecodes.FF_RUMBLE,)), answers=answers)
    assert answers and {a for a in answers if a[0] == 'test'} == {('test', 'off', None)}


def test_the_shaker_process_validates_channels_and_only_tests_a_running_audio_output():
    assert sp.clean_channels('seat', 50, 'nonsense', 'x') == (('seat', 0.5), ('both', 1.0))
    assert sp.clean_channels('off', 200, 'pedals', -5) == (('off', 1.0), ('pedals', 0.0))
    shaker = sp.ShakerProcess()
    assert shaker.test_channel(0)[0] is False                                # off: nothing to test
    shaker.set_config(True, None, 100, 100, 'audio', None, ('pad:',))
    assert shaker.test_channel(0)[0] is False                                # no audio chosen: never reaches a pad
    shaker.set_config(True, None, 100, 100, 'audio', None, ('audio',))
    assert shaker.test_channel(2)[0] is False and shaker.test_channel(0)[0] is False   # (no process running here: nothing sent)


def test_every_field_the_synth_reads_is_one_the_shaker_process_is_sent():
    import re
    source = open(ss.__file__).read()
    read = set(re.findall(r"getattr\(\w+, '(\w+)'", source))
    assert read - set(ss.FIELDS) == set()                    # (a field missing there is None live, whatever the tests feed)
    assert {'accel', 'game', 'clutch'} <= set(ss.FIELDS)


def test_a_sized_clunk_is_not_played_late_after_a_gap_in_the_samples():
    _game('accel')
    synth = _learnt()
    base = dict(throttle=0.6, speed=14.0, max_rpm=8000.0, car='t/1')
    _drive(synth, 0.6, gear=2, rpm=RATIOS[2] * 14.0, ring=0.0, **base)
    s = frame(gear=3, rpm=RATIOS[3] * 14.0, **base)
    s.wheels_speed, s.accel = s.speed, (0.0, 0.0, 0.0)
    synth.update(s)
    synth.render(8000)                                     # 8 s with no sample
    synth.update(s)
    ev = [e for e in synth.line.events if e['kind'] == 'shift'][-1]
    assert ev['clunk'] is None and synth.line.fired is None      # (nothing 8 s late: the stale window is dropped)


def test_two_tests_at_once_each_get_their_own_answer():
    shaker = sp.ShakerProcess()
    shaker.set_config(True, None, 100, 100, 'audio', None, ('audio',))
    parent, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    shaker._sock = parent
    stop = []

    def answer():
        child.settimeout(0.05)
        while not stop:
            try:
                kind, channel, ident = pickle.loads(child.recv(1 << 16))
            except socket.timeout:
                continue
            child.send(pickle.dumps(('test', 'closed' if channel == 0 else None, 99)))        # (a late answer of an old test)
            child.send(pickle.dumps(('test', 'closed' if channel == 0 else None, ident)))
    t = threading.Thread(target=answer, daemon=True)
    t.start()
    got = {}
    threads = [threading.Thread(target=lambda c=c: got.__setitem__(c, shaker.test_channel(c))) for c in (0, 1)]
    [x.start() for x in threads]
    [x.join(5) for x in threads]
    stop.append(1)
    t.join(2)
    assert got == {0: (False, 'closed'), 1: (True, None)}
    parent.close()
    child.close()


# -- the lights beside the output checkboxes --

def test_light_colour_and_reason_from_detected_and_open():
    assert sp.output_light(True, True) == ('green', "Playing.")
    assert sp.output_light(False, True)[0] == 'green'                       # (open: it is there)
    assert sp.output_light(True, False, "Cannot open /dev/input/event3: Permission denied.") == (
        'amber', "Cannot open /dev/input/event3: Permission denied.")
    assert sp.output_light(True, False)[0] == 'amber'
    assert sp.output_light(False, False)[0] == 'grey'


def _sound(tmp_path, cards):
    root = tmp_path / 'sound'
    root.mkdir()
    for card in cards:
        (root / card).mkdir()
    return str(root)


def test_output_lights_merge_sysfs_detection_with_the_process_state(tmp_path):
    pads = [('/dev/input/event28', 'Pad A')]
    hd = {'name': 'Pro Controller', 'hidraw': '/dev/hidraw4', 'event': '/dev/input/event9', 'raw': True, 'reason': '', 'others': []}
    sound = _sound(tmp_path, ['card0', 'controlC0', 'timer'])
    chosen = ('audio', 'hd', 'pad:Pad A', 'pad:Gone')
    lights = sp.output_lights(chosen, True, {'audio': (True, ''), 'pad:Gone': (False, "Not connected, or another output plays it.")},
                              pads=pads, hds=[hd], sound_root=sound)
    assert lights['audio'] == ('green', "Playing.")
    assert lights['hd'] == ('amber', "Opening (tried every 2 s).")           # detected, ticked, not reported open yet
    assert lights['pad:Pad A'][0] == 'amber'
    assert lights['pad:Gone'] == ('grey', "Not connected.")                    # unplugged: grey whatever the reason
    off = sp.output_lights(chosen, False, {}, pads=pads, hds=[hd], sound_root=sound)
    assert off['hd'] == ('amber', "The shaker is off.")
    unticked = sp.output_lights((), True, {}, pads=pads, hds=[], sound_root=str(tmp_path / 'none'))
    assert unticked['audio'] == ('grey', "Not connected.") and unticked['pad:Pad A'] == ('amber', "Not ticked.")
    assert 'hd' not in unticked                                               # (no Switch controller, not chosen: not listed)
    assert sp.output_lights(('pad:',), True, {}, pads=pads, hds=[], sound_root=sound)['pad:'][0] == 'amber'
    assert sp.output_lights(('pad:',), True, {}, pads=[], hds=[], sound_root=sound)['pad:'][0] == 'grey'


def test_the_reporter_sends_only_a_change():
    r = sp.OutputReporter()
    assert r.message(False, ('audio',), set(), {}) == ('out', {})            # the first state is sent, even empty
    assert r.message(False, ('audio',), set(), {}) is None
    assert r.message(True, ('audio', 'pad:'), set(), {'pad:': 'no'}) == ('out', {'audio': (False, ''), 'pad:': (False, 'no')})
    assert r.message(True, ('audio', 'pad:'), set(), {'pad:': 'no'}) is None
    assert r.message(True, ('audio', 'pad:'), {'pad:'}, {'pad:': 'no'}) == ('out', {'audio': (False, ''), 'pad:': (True, '')})
    assert r.message(False, ('audio', 'pad:'), {'pad:'}, {}) == ('out', {})   # off: nothing is open


def test_the_child_reports_each_outputs_open_state_only_on_change(monkeypatch):
    answers = []
    def failing(path):
        raise PermissionError(13, "Permission denied")
    s = ('s', ss.frame_of(frame(rpm=3000.0, throttle=1.0, max_rpm=7000.0)))
    _run_child(monkeypatch, [('cfg', True, None, 100, 100, 'controller', None, ('pad:', 'audio')), s], 0.5,
               opener=failing, audio_opener=lambda d: FakeAudio(d), answers=answers)
    reports = [a for a in answers if a[0] == 'out']
    assert reports and reports[-1][1]['audio'] == (True, '')
    assert reports[-1][1]['pad:'][0] is False and 'Permission denied' in reports[-1][1]['pad:'][1]
    assert all(a[1] != b[1] for a, b in zip(reports, reports[1:]))           # never the same state twice in a row


def test_the_parent_keeps_the_last_report_and_drops_it_with_the_child():
    proc = sp.ShakerProcess()
    assert proc.output_states() == {}
    parent, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    parent.setblocking(False)
    proc._sock = parent
    child.send(pickle.dumps(('out', {'hd': (True, '')})))
    child.send(pickle.dumps(('out', {'hd': (False, 'gone')})))
    child.send(b'not a pickle')
    assert proc.output_states() == {'hd': (False, 'gone')}
    proc._sock = None
    assert proc.output_states() == {}
    parent.close()
    child.close()


def test_a_row_stays_listed_through_a_flap_and_goes_after_the_hold():
    keeper = sp.RowKeeper()
    audio, hd, pad = ('audio', "Sound", ''), ('hd', "Switch HD rumble", 'n'), ('pad:A', "A", '')
    assert keeper.merge([audio, pad], 0.0) == [audio, pad]
    assert keeper.merge([audio, hd, pad], 1.0) == [audio, pad, hd] and keeper.merge([audio, pad], 4.0) == [audio, pad, hd]
    assert keeper.merge([audio, hd, pad], 7.0) == [audio, pad, hd]            # back after 3 s: same rows, same order
    assert keeper.merge([audio, pad], 8.0) == [audio, pad, hd]
    assert keeper.merge([audio, pad], 17.5) == [audio, pad]                   # gone for more than the hold
    options, lights = sp.output_scan((), True, {}, pads=[('/dev/input/e1', 'A')], hds=[], keeper=sp.RowKeeper(),
                                     sound_root='/nonexistent')
    assert [o[0] for o in options] == ['audio', 'pad:A'] and lights['pad:A'][0] == 'amber'
    k = sp.RowKeeper()
    k.merge([audio, hd], 0.0)
    options, lights = sp.output_scan((), True, {}, pads=[], hds=[], sound_root='/nonexistent', keeper=k, now=2.0)
    assert [o[0] for o in options] == ['audio', 'hd'] and lights['hd'] == ('grey', "Not connected.")   # the flap: grey only


def test_reports_nobody_reads_are_coalesced_and_not_retried_every_tick(monkeypatch):
    import signal as _signal
    monkeypatch.setattr(sp, '_prctl', lambda *a: None)
    monkeypatch.setattr(_signal, 'signal', lambda *a: None)
    parent, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    child.setblocking(False)
    while True:                                           # the child's side is full: nobody reads
        try:
            child.send(b'x' * 4096)
        except BlockingIOError:
            break
    sends = []

    class Counting:
        def __init__(self, sock):
            self._s = sock

        def send(self, data, flags=0):
            sends.append(data)
            return self._s.send(data, flags)

        def __getattr__(self, name):
            return getattr(self._s, name)

    def feed():
        for i in range(10):                               # flaps: audio chosen, then not, ...
            parent.send(pickle.dumps(('cfg', True, None, 100, 100, 'audio', None, ('audio',) if i % 2 else ())))
            time.sleep(0.05)
        parent.send(pickle.dumps(('cfg', True, None, 100, 100, 'audio', None, ('audio',))))
        time.sleep(0.3)
        while True:                                        # then the reader wakes: the backlog, then the newest state
            try:
                parent.recv(1 << 16, socket.MSG_DONTWAIT)
            except BlockingIOError:
                break
        time.sleep(0.8)
        parent.close()
    t = _feeder(feed)
    t.start()
    try:
        sp._child_main(Counting(child), 0, audio_opener=lambda d: FakeAudio(d))
    finally:
        child.close()
        t.join(5)
    assert len(sends) <= 6                                 # a retry about every REPORT_RETRY, not every tick
    assert len({bytes(b) for b in sends}) <= 3


def test_ff_write_is_the_kernels_input_event_on_the_descriptor():
    dev = FakeDev('/dev/input/event28', 'pad', (ecodes.FF_RUMBLE,))
    hd.ff_write(dev, 7, 1)
    hd.ff_write(dev, 7, 0)
    data = os.read(dev._rd, 1 << 16)
    assert len(data) == 2 * FF_EVENT.size == 48                    # (24 bytes each on x86_64)
    assert [FF_EVENT.unpack(data[i:i + 24]) for i in (0, 24)] == [(0, 0, ecodes.EV_FF, 7, 1), (0, 0, ecodes.EV_FF, 7, 0)]


def test_a_write_only_descriptor_plays_and_stops_the_pad_where_evdevs_write_refuses():
    import fcntl
    dev = FakeDev('/dev/input/event28', 'pad', (ecodes.FF_RUMBLE,))
    assert fcntl.fcntl(dev.fd, fcntl.F_GETFL) & os.O_ACCMODE == os.O_WRONLY
    with pytest.raises(Exception, match='no write access'):
        dev.write(ecodes.EV_FF, 3, 1)
    out = sp.PadOutput(dev.path, opener=lambda path: dev)
    assert out.set(0.5, 0.25, now=1.0) and out.set(0.0, 0.0, now=1.1)
    out.close()
    assert dev.writes == [(ecodes.EV_FF, 3, 1), (ecodes.EV_FF, 3, 0)]         # (off is a zero upload; the one stop is close()'s)


def test_erm_start_per_device_motor():
    ds4, xpad = (0x054c, 0x05c4), (0x045e, 0x028e)
    assert ss.erm_start(ds4, 0) == 0.45 and ss.erm_start((0x054c, 0x09cc), 0) == 0.45
    assert ss.erm_start(ds4, 1) == ss.ERM_START == ss.erm_start(xpad, 0) == ss.erm_start(None, 0)
    assert ss.ErmMapper.magnitude(0.1, start=0.45) >= 0.45          # onset: the DS4's strong motor turns
    assert ss.ErmMapper.magnitude(0.1) < 0.3                         # xpad: 0.20 start
    assert ss.ErmMapper.magnitude(0.0, start=0.45) == 0.0 == ss.ErmMapper.magnitude(0.0, True, 0.45)
    levels = [ss.ErmMapper.magnitude(a / 100, start=0.45) for a in range(8, 101)]
    assert levels == sorted(levels) and levels[-1] == 1.0


def test_pad_output_knows_its_motors_starts():
    dev = FakeDev('/dev/input/event28', 'pad', (ecodes.FF_RUMBLE,))
    dev.info = types.SimpleNamespace(vendor=0x054c, product=0x05c4)
    assert sp.PadOutput(dev.path, opener=lambda path: dev).starts == (0.45, ss.ERM_START)
    plain = FakeDev('/dev/input/event29', 'pad', (ecodes.FF_RUMBLE,))
    assert sp.PadOutput(plain.path, opener=lambda path: plain).starts == (ss.ERM_START, ss.ERM_START)


def _idle_feed(synth, seconds, rpm, throttle=0.0, speed=0.0, car='c', **kw):
    s = frame(rpm=rpm, throttle=throttle, speed=speed, car=car, **kw)
    now = getattr(synth, '_fake', 0.0)
    for _ in range(int(seconds * 100)):
        now += 0.01
        synth.idle_time = lambda now=now: now
        synth.update(s)
        synth.render(10)
    synth._fake = now
    return s


def test_the_learnt_idle_is_from_settled_idling_only():
    synth = ss.Synth()
    _idle_feed(synth, 3.0, 1210.0)
    assert synth.idleness == pytest.approx(1.0, abs=0.05)
    base = synth.target['engine']
    # a stall's restart (cranking rpm) does not drag the idle down
    _idle_feed(synth, 0.3, 200.0)
    _idle_feed(synth, 3.0, 816.0, throttle=0.3)
    _idle_feed(synth, 3.0, 1210.0)
    assert synth.target['engine'] == pytest.approx(base, rel=0.02)
    # a dip while pulling away (throttle on, moving) does not either
    _idle_feed(synth, 2.0, 700.0, throttle=0.5, speed=5.0)
    _idle_feed(synth, 3.0, 1210.0)
    assert synth.target['engine'] == pytest.approx(base, rel=0.02)


def test_no_settled_idle_yet_uses_the_default_and_a_car_change_resets():
    synth = ss.Synth()
    _idle_feed(synth, 3.0, 1210.0, car='a')
    assert synth._idle_seen
    _idle_feed(synth, 0.1, 1210.0, car='b')
    assert len(synth._idle_seen) < 20
    synth2 = ss.Synth()
    _idle_feed(synth2, 0.2, 1210.0)
    assert not synth2._idle_seen


def test_the_games_idle_rpm_wins_over_the_learnt():
    synth = ss.Synth()
    _idle_feed(synth, 3.0, 1000.0, idle_rpm=1000.0)
    assert synth.idleness == pytest.approx(1.0, abs=0.05)


def test_the_captured_stall_keeps_the_idle_response():
    import gzip, os
    path = os.path.expanduser('~/.var/app/io.github.berarma.Oversteer/data/oversteer/captures/20261207-183449.ovcap.gz')
    if not os.path.exists(path):
        pytest.skip('capture not on this machine')
    import sys
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
    import ffb_benchmark
    meta, samples = ffb_benchmark._walk(path)
    synth = ss.Synth()
    synth.set_levels(100, 100)
    last = t0 = None
    early, late, idl = [], [], []
    for t, x in samples:
        t0 = t0 or t
        n = 0 if last is None else int(round(min(max(t - last, 0), 0.2) * ss.RATE))
        last = t
        synth.idle_time = lambda t=t: t
        synth.update(ss.Frame(ss.frame_of(x)))
        if n:
            synth.render_parts(n)
        r = t - t0
        if (x.speed or 0) < 0.5 and (x.throttle or 0) < 0.05:
            if 1.0 <= r <= 4.0:
                early.append(synth.parts['engine'])
            elif 188.0 <= r <= 210.0 and 1150 < (x.rpm or 0) < 1240:
                late.append(synth.parts['engine'])
                idl.append(synth.idleness)
    assert early and late
    assert min(early) >= 0.1 and min(late) >= 0.1
    assert min(idl) >= 0.9
    assert min(late) >= 0.9 * min(early)


def test_idle_is_learnt_with_no_render_and_its_window_stays_bounded():
    synth = ss.Synth()
    s = frame(rpm=1210.0, throttle=0.0, speed=0.0, car='c')
    now = 0.0
    for _ in range(50000):
        now += 0.001
        synth.idle_time = lambda now=now: now
        synth.update(s)
    assert len(synth._rpm_recent) <= 2048
    assert len(synth._idle_seen) > 100
    assert synth.idleness == pytest.approx(1.0, abs=0.05)


# -- RBR's per-wheel turning from the tyres' segment counters --

def _turn(seg, steps, rates, start=0, step0=0):
    """Feed `steps` game steps; `rates` are the segment changes per step of each wheel going forward (the count rises on
    the left wheels, falls on the right). Returns (last reading, the counts, the last step)."""
    pos = [float(start)] * 4
    out = None
    for k in range(steps):
        for i in range(4):
            pos[i] += rates[i] * ss._Segments.SIGN[i]
        out = seg.feed(tuple(int(math.floor(p)) % 8 for p in pos), step0 + k)
    return out, pos, step0 + steps - 1


def test_segments_steady_rate():
    seg = ss._Segments()
    out, _, _ = _turn(seg, 600, [1 / 12.0] * 4)             # 60 segments a second: 18.8 rad/s
    for w in out:
        assert w == pytest.approx(60 * 2 * math.pi / 8, rel=0.03)


def test_segments_rocking_at_a_standstill_is_not_turning():
    seg = ss._Segments()
    out = None
    for k in range(2000):                                    # across a segment edge and back, 40 times a second
        edge = 7 if (k // 9) % 2 else 0
        out = seg.feed((edge,) * 4, k)
    assert out == [0.0] * 4


def test_segments_skipped_packets_count_every_segment():
    seg = ss._Segments()
    pos = 0
    for k in range(600):                                     # two segments on every 24th step: 60 a second
        if k % 24 == 0:
            pos += 2
        out = seg.feed((pos % 8, (-pos) % 8, pos % 8, (-pos) % 8), k)
    for w in out:
        assert w == pytest.approx(60 * 2 * math.pi / 8, rel=0.05)


def test_segments_locked_wheel_decays():
    seg = ss._Segments()
    _, pos, last = _turn(seg, 600, [1 / 12.0] * 4)
    held = tuple(int(math.floor(p)) % 8 for p in pos)
    before = seg.feed(held, last + 1)[0]
    for k in range(2, 400):
        out = seg.feed(held, last + k)
    assert out[0] < 0.1 * before
    assert out[0] >= 0.0


def test_segments_reverse_reads_negative():
    seg = ss._Segments()
    out, _, _ = _turn(seg, 600, [-1 / 12.0] * 4)
    for w in out:
        assert w == pytest.approx(-60 * 2 * math.pi / 8, rel=0.03)


_CAPTURE = os.path.expanduser('~/.var/app/io.github.berarma.Oversteer/data/oversteer/captures/20261207-181719.ovcap.gz')


@pytest.mark.skipif(not os.path.exists(_CAPTURE), reason='marth\'s RBR capture of 2026-12-07')
def test_rbr_capture_standstill_makes_no_spin():
    """The car at rest (66.6-67.2 s): the tyres' segments rocking is not wheelspin. (From 208.1 s the game itself shows wheelspin,
    just after an impact: the wheels run on while the car stops.)"""
    import sys
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
    import ffb_benchmark
    _, samples = ffb_benchmark._walk(_CAPTURE)
    synth = ss.Synth()
    worst = 0.0
    for t, s in samples:
        s.car = 'rbr/106'                                    # (the tests have no RBR install to name it)
        synth.update(ss.Frame(ss.frame_of(s)))
        if 66.6 <= t <= 67.2:
            worst = max(worst, synth.target['spin'])
    assert synth._tyre_radius and worst == 0.0


@pytest.mark.skipif(not os.path.exists(_CAPTURE), reason='marth\'s RBR capture of 2026-12-07')
def test_rbr_capture_per_wheel_spin_fires_wherever_the_game_wheel_speed_does():
    """On the samples where the game's own wheel speed over the ground speed passes the peak (the launches, the slides), the
    per-wheel path fires too: it reads each wheel and floors the spin at what the mean shows."""
    import sys
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
    import ffb_benchmark
    _, samples = ffb_benchmark._walk(_CAPTURE)
    synth = ss.Synth()
    fired = missed = 0
    for t, s in samples:
        s.car = 'rbr/106'
        frame = ss.Frame(ss.frame_of(s))
        synth.update(frame)
        v, wheels = frame.speed, frame.wheels_speed
        if v is None or not wheels:
            continue
        if (wheels - v) / max(v, ss.V_FLOOR) / ss.PEAK_RATIO > 1.0 and (frame.throttle or 0) > 0.5:
            units = synth._slip_units(frame, v, frame.throttle or 0, frame.brake or 0)
            if units and max(units) > 1.0:
                fired += 1
            else:
                missed += 1
    assert fired > 1000
    assert missed == 0


def test_rbr_spin_floor_never_lifts_a_locking_wheel():
    """The game's mean wheel speed floors spin only: a wheel locked deeper than the mean keeps its own lock."""
    synth = ss.Synth()
    synth._tyre_radius = 0.315
    rates = [60.0 * 2 * math.pi / 8] * 4                   # 60 segments a second: 18.9 rad/s, 5.9 m/s at the tread
    synth._segments.feed = lambda contact, step: list(rates)
    synth._segments.error = [0.0] * 4
    synth._segments.slack = [0.0] * 4
    s = types.SimpleNamespace(tyre_contact=(0,) * 4, steps=0, wheels_speed=10.0)
    rates[0] = rates[1] = 0.0                              # the front axle locked, the mean (game) still 10 m/s against 12
    units = synth._segment_units(s, 12.0)
    assert units[0] < 0.0 and units[1] < 0.0
    s.wheels_speed = 14.0                                  # on the brake, the game's mean above the ground: spin floors the others only
    units = synth._segment_units(s, 12.0, 0.5)
    floor = (14.0 - 12.0) / 12.0 / ss.PEAK_RATIO
    assert units[0] < 0.0 and units[1] < 0.0
    assert units[2] >= floor - 1e-9 and units[3] >= floor - 1e-9


def test_rbr_handbrake_lock_with_no_brake_stays_a_lock():
    """A rear lock on the handbrake (brake 0) while the game's mean wheel speed is above the ground: not floored away."""
    synth = ss.Synth()
    synth._tyre_radius = 0.315
    rates = [60.0 * 2 * math.pi / 8, 60.0 * 2 * math.pi / 8, 0.0, 0.0]
    synth._segments.feed = lambda contact, step: list(rates)
    synth._segments.error = [0.0] * 4
    synth._segments.slack = [0.0] * 4
    s = types.SimpleNamespace(tyre_contact=(0,) * 4, steps=0, wheels_speed=14.0, handbrake=1.0)
    units = synth._segment_units(s, 12.0, 1.0)
    assert units[2] < -1.0 and units[3] < -1.0
    s.handbrake = 0.0                                      # off, and nothing on the brake: the stale reading is floored
    units = synth._segment_units(s, 12.0, 0.0)
    assert min(units) >= (14.0 - 12.0) / 12.0 / ss.PEAK_RATIO - 1e-9


from oversteer.seat_shaker_hd import ff_write


class Memless(WriteOnlyFd):
    """The kernel's rumble layer as far as an off goes (ff-memless.c): an upload to a started effect takes it out of
    play until the next timer tick (`tick`); a stop of an effect that plays sends the motors zero at once, a stop of
    one that does not (just uploaded) only unstarts it and sends them NOTHING. `motor`: what the motors last got."""
    def __init__(self):
        self.path, self.motor, self.effect = '/dev/input/event28', (0, 0), (0, 0)
        self.started = self.playing = False
        self.uploads = 0
        self._open_fd()

    def upload_effect(self, effect):
        rumble = effect.u.ff_rumble_effect
        self.effect = (rumble.strong_magnitude, rumble.weak_magnitude)
        self.uploads += 1
        if self.started:
            self.playing = False
        return 3

    def _events(self):
        for _type, _code, value in self.writes[len(getattr(self, '_done', ())):]:
            if value:
                self.started, self.playing = True, False
            elif self.playing:
                self.started = self.playing = False
                self.motor = (0, 0)
            else:
                self.started = False                               # (nothing playing: nothing is sent)
        self._done = list(self.writes)

    def tick(self):
        self._events()
        if self.started and not self.playing:
            self.playing, self.motor = True, self.effect
        return self.motor

    def erase_effect(self, i):
        self._events()

    def close(self):
        pass


def test_pad_output_off_reaches_the_motors_whenever_the_kernels_tick_comes():
    """Off is the playing effect at magnitude 0, never a stop: a stop within a tick of an upload sends the motors
    nothing (Memless), and they would run on. Every order of commands and ticks ends with the motors at zero."""
    half = round(0.5 * 0xFFFF)
    # the model shows the fault both older ways of switching off had
    dev = Memless()
    dev.upload_effect(sp.PadOutput._effect(SimpleNamespace(effect_id=-1), half, 0)); ff_write(dev, 3, 1)
    assert dev.tick() == (half, 0)
    dev.upload_effect(sp.PadOutput._effect(SimpleNamespace(effect_id=3), 0, 0)); ff_write(dev, 3, 0)      # zero, then the stop at once
    assert dev.tick() == (half, 0)                                  # ... and the motor runs on
    dev = Memless()
    dev.upload_effect(sp.PadOutput._effect(SimpleNamespace(effect_id=-1), half, 0)); ff_write(dev, 3, 1)
    ff_write(dev, 3, 0)                                             # the stop alone, before the tick of the last upload
    assert dev.tick() == (0, 0) and not dev.started                 # (here nothing ever played; with a change of magnitude before it:)
    dev = Memless()
    dev.upload_effect(sp.PadOutput._effect(SimpleNamespace(effect_id=-1), half, 0)); ff_write(dev, 3, 1); dev.tick()
    dev.upload_effect(sp.PadOutput._effect(SimpleNamespace(effect_id=3), half + 1, 0)); ff_write(dev, 3, 0)
    assert dev.tick()[0] == half                                    # the motor runs on at the magnitude before

    # the output: zero uploaded, its stop 20 ms later in a later call; the tick late, early or in between, the motors
    # end at zero, and a late tick is made good by the zero started anew
    for ticks in ((), (0,), (1,), (0, 1), (2,), (0, 2), (3,), (0, 1, 2, 3)):
        dev = Memless()
        out = sp.PadOutput(dev.path, opener=lambda path: dev)
        out.set(0.5, 0.0, now=100.0)
        if 0 in ticks:
            dev.tick()
        out.set(0.6, 0.0, now=100.004)                              # a change of magnitude, and off in the same tick
        if 1 in ticks:
            dev.tick()
        assert out.set(0.0, 0.0, now=100.005)
        assert [w[2] for w in dev.writes] == [1] and dev.effect == (0, 0)       # the zero is uploaded; no stop yet
        if 2 in ticks:
            dev.tick()
        assert not out.set(0.0, 0.0, now=100.015)                   # (not yet)
        assert out.set(0.0, 0.0, now=100.005 + sp.PadOutput.OFF_STOP) and [w[2] for w in dev.writes] == [1, 0]
        if 3 in ticks:
            dev.tick()
        if 2 in ticks:
            assert dev.motor == (0, 0)                              # the tick played the zero, or the stop sent it
        assert not out.set(0.0, 0.0, now=100.08)
        # (a tick later than the stop: the stop found nothing playing; the motor is whatever it was. Made good:)
        assert out.set(0.0, 0.0, now=100.005 + sp.PadOutput.OFF_AGAIN) and [w[2] for w in dev.writes] == [1, 0, 1]
        assert dev.tick() == (0, 0), ticks                          # the zero, started anew, is played
        assert out.set(0.0, 0.0, now=100.005 + sp.PadOutput.OFF_AGAIN + sp.PadOutput.OFF_STOP)
        assert [w[2] for w in dev.writes] == [1, 0, 1, 0] and dev.tick() == (0, 0) and not dev.started
        assert not out.set(0.0, 0.0, now=101.0) and not out.set(0.0, 0.0, now=200.0)      # and that is all
        assert dev.uploads == 4 and dev.effect == (0, 0)            # (nothing but zero was uploaded since the off)
        # on again, and closing while it plays: the zero, its tick, then the stop
        assert out.set(0.0, 0.3, now=202.0) and dev.tick() == (0, round(0.3 * 0xFFFF))
        slept = []
        out._sleep = lambda seconds: (slept.append(seconds), dev.tick())
        out.close()
        assert slept and 0.0 < slept[0] <= sp.PadOutput.OFF_SETTLE and dev.tick() == (0, 0) and not dev.started
    # on again before the off's later parts: they are dropped, the level plays
    dev = Memless()
    out = sp.PadOutput(dev.path, opener=lambda path: dev)
    out.set(0.5, 0.0, now=1.0); dev.tick(); out.set(0.0, 0.0, now=1.1); out.set(0.4, 0.0, now=1.11)
    assert not out.set(0.4, 0.0, now=1.3) and dev.tick() == (round(0.4 * 0xFFFF), 0) and [w[2] for w in dev.writes] == [1, 1]
    # each half alone, for comparing them on a device
    for method, writes, uploads in (('upload', [1, 1], 4), ('stop', [1, 0], 1)):
        dev = Memless()
        out = sp.PadOutput(dev.path, opener=lambda path: dev)
        out.OFF_METHOD = method
        out.set(0.5, 0.0, now=1.0); dev.tick(); out.set(0.0, 0.0, now=1.5)
        for k in range(1, 40):
            out.set(0.0, 0.0, now=1.5 + 0.01 * k)
        assert [w[2] for w in dev.writes] == writes and dev.tick() == (0, 0), method
    assert sp.PadOutput.OFF_METHOD == 'both'
    # a pad that never played has nothing to switch off
    dev = Memless()
    out = sp.PadOutput(dev.path, opener=lambda path: dev)
    assert out.set(0.0, 0.0, now=99.0) is False and not dev.uploads and not dev.writes


def test_the_process_writes_a_trace_of_what_it_commanded_only_when_asked_to(monkeypatch, tmp_path):
    """The calibration's --replay reads what the process wrote to the outputs, pass by pass: the real loop (synth,
    routing, guards, PadOutput) with a fake device, a Trace beside it; without one nothing is written."""
    import json
    s = ('s', ss.frame_of(frame(rpm=1500.0, throttle=1.0, max_rpm=7000.0)))   # (50 Hz: the strong motor's; the weak one plays only from 0.75)
    devices = []

    def opener(path):
        devices.append(FakeDev(path, 'pad', (ecodes.FF_RUMBLE,)))
        return devices[-1]
    path = str(tmp_path / 'trace.jsonl')
    trace = sp.Trace(path)
    _run_child(monkeypatch, [('cfg', True, None, 100, 100, 'controller', None), s], 0.5, opener=opener, trace=trace)
    rows = [json.loads(line) for line in open(path) if line.strip()]
    assert rows and all({'t', 'parts', 'split', 'pads', 'hd', 'scale'} <= set(row) for row in rows)
    assert any(row['pads'] and any(max(v) > 0.0 for v in row['pads'].values()) for row in rows)      # (what was written to the pad)
    assert any(row['parts'].get('engine') for row in rows) and all(row['hd'] is None for row in rows)
    assert [row['t'] for row in rows] == sorted(row['t'] for row in rows)
    assert trace._file.closed                                                 # (closed on the way out)
    devices.clear()
    _run_child(monkeypatch, [('cfg', True, None, 100, 100, 'controller', None), s], 0.2, opener=opener)    # no trace: as the app runs it
    assert devices and not os.path.exists(str(tmp_path / 'other.jsonl'))
    proc = sp.ShakerProcess(trace='x.jsonl')
    assert proc._trace == 'x.jsonl' and sp.ShakerProcess()._trace is None


def test_one_law_maps_power_to_amplitude_anchored_at_the_engines_full_part():
    assert ss.power_amplitude(0.0, 100e3) == 0.0
    full = ss.ENGINE_FULL
    assert ss.power_amplitude(100e3, 100e3) == pytest.approx(full)                 # the rated power: the anchor
    assert ss.power_amplitude(400e3, 100e3) == pytest.approx(2.0 * full)
    assert ss.ENGINE_FULL == pytest.approx(0.4125, abs=1e-3)                       # the engine part at full load, not ENGINE_PEAK


def test_slip_power_uses_the_games_own_force_else_newtons_total():
    # ACR: tyre_fy as sent, v tan(slip angle) per wheel past its peak: 4 x 2400 N at 0.2 rad, 20 m/s
    synth = ss.Synth()
    synth.update(frame(rpm=3000.0, speed=20.0, tyre_load=(3000.0,) * 4, tyre_fx=(0.0,) * 4, tyre_fy=(2400.0,) * 4,
                       tyre_slip_angle=(0.2,) * 4))
    assert synth.power['slide'] == pytest.approx(4 * 2400.0 * math.sin(0.2) * 20.0)
    # no force sent: Newton's m |a_y| shared by load (car/entry-less: MASS_DEFAULT), the same slip
    news = ss.Synth()
    news.update(frame(rpm=3000.0, speed=20.0, tyre_load=(3000.0,) * 4, accel=(0.0, 8.0, 0.0), tyre_slip_angle=(0.2,) * 4))
    assert news.power['slide'] == pytest.approx(ss.MASS_DEFAULT * 8.0 * math.sin(0.2) * 20.0)
    heavier = ss.Synth()
    heavier.update(frame(rpm=3000.0, speed=20.0, tyre_load=(3000.0,) * 4, tyre_fx=(0.0,) * 4, tyre_fy=(4800.0,) * 4,
                         tyre_slip_angle=(0.2,) * 4))
    assert heavier.target['pad_slide'] > synth.target['pad_slide'] > 0.0          # more force at the same slip plays stronger


def test_the_weak_motors_cue_is_the_spins_onset_not_its_power():
    synth = ss.Synth()
    synth.update(frame(rpm=6000.0, throttle=1.0, speed=5.0, wheels_speed=7.0, drivetrain=None))       # spin: 2 m/s over at 5 m/s
    synth.render(500)
    assert synth.cue['spin'] == pytest.approx(ss.onset(synth.traction['spin']), abs=0.02)
    assert synth.cue['spin'] > synth.pad['spin']


def test_a_spin_never_dissipates_more_than_the_engine_gives_the_wheels():
    synth = ss.Synth()
    synth.update(frame(rpm=6000.0, throttle=0.3, speed=20.0, drivetrain='rwd', slip_kind='normalised', slip_ratio=(0.0, 0.0, 9.0, 9.0),
                       accel=(6.0, 0.0, 0.0), tyre_load=(4000.0,) * 4))
    assert synth.power['spin'] <= ss.ETA * max(synth.power['engine'], 0.1 * synth.power['rated']) + 1e-6


def test_felt_units_weigh_a_vibration_by_velocity_over_the_corner():
    assert ss.felt_weight(8.0) == 1.0 and ss.felt_weight(16.0) == 1.0
    assert ss.felt_weight(160.0) == pytest.approx(0.1)
    # the same mg feels ten times less at 160 Hz than at 16 Hz, and 10 mg at 160 Hz is 10 mg x g / (2 pi 160)
    assert ss.seat_felt(10.0, 160.0) == pytest.approx(10.0 * 9.80665e-3 / (2.0 * math.pi * 160.0) * 1000.0)
    assert ss.seat_felt(10.0, 8.0) == ss.seat_felt(10.0, 16.0)                  # under the corner the sensation follows acceleration
    assert ss.felt_ratio(160.0, 33.0) == pytest.approx(33.0 / 160.0)             # a pad at 33 Hz plays a fifth of the Switch's acceleration
    assert ss.engine_play_hz(600.0) == 300.0 and ss.engine_play_hz(0.0) == ss.ENGINE_HZ_DEFAULT and ss.engine_play_hz(20.0) == 41.0
    # ENGINE_FULL is the engine part at full load, from the same expression _engine plays
    assert ss.ENGINE_FULL == pytest.approx(ss.engine_part(0.0, 1.0, 1.0))


def test_segments_a_rate_read_from_the_two_newest_intervals_has_the_wider_error_so_a_coasting_wheel_is_not_read_as_spin():
    seg = ss._Segments()
    out, pos, step = _turn(seg, 600, [1 / 12.0] * 4)
    steady = list(seg.error)
    errors = []
    for _ in range(3):                                               # a wheel that speeds up to three times its rate: the newest two intervals lead the window
        for _ in range(6):
            step += 1
            for i in range(4):
                pos[i] += 0.25 * ss._Segments.SIGN[i]
            seg.feed(tuple(int(math.floor(p)) % 8 for p in pos), step)
        errors.append(list(seg.error))
    assert max(e[0] for e in errors) > 5.0 * steady[0]                # (good to two intervals, not to the window: the error is the wider)


def test_the_extra_seated_sweep_rows_are_placed_outside_the_phones_nyquist_band_from_its_measured_rate():
    from oversteer import seat_shaker_calrun as run
    from oversteer import seat_shaker_cal as cal
    for rate in (380.0, 412.0, 500.0):
        rows = run._nyquist_rows(rate)
        assert rows[0] <= rate / 2.0 - cal.NYQUIST_BAND and rows[1] >= rate / 2.0 + cal.NYQUIST_BAND
        freqs = run._seated_frequencies(rate)
        assert all(abs(f - rate / 2.0) >= cal.NYQUIST_BAND for f in freqs)                 # (none is refused by the phone's reading)
        assert any(f < rate / 2.0 - cal.NYQUIST_BAND for f in freqs) and any(f > rate / 2.0 + cal.NYQUIST_BAND for f in freqs)
    assert run._nyquist_rows(None) == run.NYQUIST_ROWS_DEFAULT


def test_the_delivered_amplitude_inverts_the_motors_mapping_and_is_over_the_asked_where_the_start_lifts_it():
    for asked in (0.3, 0.5, 0.9):
        m = ss.ErmMapper.magnitude(asked, True, 0.4)
        assert ss.delivered_amplitude(m, 0.4) == pytest.approx(asked, abs=0.08)
    assert ss.delivered_amplitude(0.0, 0.4) == 0.0
    lifted = ss.ErmMapper.magnitude(0.06, True, 0.4)                                        # (a small ask is lifted to the start)
    assert ss.delivered_amplitude(lifted, 0.4) <= 0.06 + 0.02 or lifted == 0.0


def test_the_nyquist_rows_are_never_in_the_refused_band_at_any_phone_rate_from_400_to_460_hz():
    from oversteer import seat_shaker_calrun as run
    from oversteer import seat_shaker_phone as phone
    for k in range(0, 121):
        rate = 400.0 + 0.5 * k
        for hz in run._nyquist_rows(rate):
            assert not phone.tone_line(run.played_hz(hz, 'low'), rate)[1], (rate, hz)
        assert all(not phone.tone_line(f, rate)[1] for f in run._seated_frequencies(rate))
