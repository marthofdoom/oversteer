"""Sonic target (the seat shaker's second controller system): the sound source alone against its parts, the speaker driver alone
on synthetic waveforms against the models' own plant, the stage in the output loop, the setting."""
import math
import types

import numpy as np
import pytest

from oversteer import seat_shaker as ss
from oversteer import seat_shaker_driver as dr
from oversteer import seat_shaker_sonic as so


class Law:
    """A Switch's law for the models: left and right alike with a resonance at 180 Hz, the two in phase but for 113 to 144 Hz, where
    they cancel to a third of one alone (as the seated sweep measured)."""
    feel_mg, own_slope = 100.0, 3.0

    def gain(self, mode, hz):
        one = 120.0 / (1.0 + ((hz - 180.0) / 45.0) ** 2) + 4.0
        return one * ((1.0 / 3.0 if 113.0 <= hz <= 144.0 else 2.0) if mode == 'both' else 1.0)

    def cap(self, mode, hz):
        return 0.9


CURVES = ([(0.4, 100.0), (0.6, 230.0), (0.8, 380.0), (1.0, 560.0)], [(0.75, 50.0), (1.0, 100.0)])
SPEEDS = ((0.4, 24.0), (1.0, 43.0))


def rig(switch=True, pad=True):
    return (dr.SwitchModel(Law()) if switch else None), (dr.PadModel(CURVES, SPEEDS, 55.0) if pad else None)


def tone(hz, level, seconds=2.0):
    t = np.arange(int(seconds * dr.RATE)) / dr.RATE
    return level * dr.unit_rms(hz) * math.sqrt(2.0) * np.sin(2.0 * np.pi * hz * t)


def play(x, switch, pad, block=5):
    """(the target in mg, the plant's answer, the driver's passes, the drives)."""
    driver, on, drives, passes = dr.Driver(switch, pad), [False, False], [], []
    target = np.zeros(len(x))
    for i in range(0, len(x) - block + 1, block):
        out = driver.feed(list(x[i:i + block]))
        m = pad.drive(out['pad'], on) if pad is not None else (0.0, 0.0)
        drives.append((out['left'], out['right'], m[0], m[1]))
        target[i:i + block] = x[i:i + block] * out['unit']
        passes.append(out)
    return target, dr.plant(drives, block / dr.RATE, switch, pad), passes, drives


def felt_level(x):
    weigh, total = dr.Weighting().step, 0.0
    for v in x:
        total += (weigh(v) * dr.felt_weight(0.0)) ** 2
    return math.sqrt(total / len(x))


PARTS = {'hz_fire': 0.0, 'cylinders': 4, 'limit_gate': 1.0}


# -- the source alone --

@pytest.mark.parametrize('fire', [27.0, 60.0, 120.0, 200.0, 300.0, 450.0])
def test_the_engine_is_as_strong_as_the_telemetry_says_at_every_rpm(fire):
    source = so.Source()
    source.update(dict(PARTS, engine=0.3, hz_fire=fire))
    assert felt_level(source.render(2500)[800:]) == pytest.approx(0.3 / so.LEVEL_FULL, rel=0.04)


def test_the_engine_plays_its_firing_order_at_the_true_frequency_and_lower_orders_carry_it_above_the_band():
    def lines(fire):
        source = so.Source()
        source.update(dict(PARTS, engine=0.3, hz_fire=fire))
        x = np.array(source.render(3000)[1000:])
        spectrum, hz = np.abs(np.fft.rfft(x * np.hanning(len(x)))), np.fft.rfftfreq(len(x), 1.0 / dr.RATE)
        felt = spectrum * np.array([dr.felt_weight(f) for f in hz])
        return hz[np.argmax(felt)], {k: felt[np.argmin(np.abs(hz - fire * k))] for k in (0.25, 0.5, 1.0)}
    assert lines(120.0)[0] == pytest.approx(120.0, abs=0.6)                    # 1:1 with the rpm
    assert lines(450.0)[0] == pytest.approx(225.0, abs=0.6)                    # the firing order is over the band: the order under it leads
    low, high = lines(190.0)[1], lines(260.0)[1]                               # and the handover is the band's slope, not a switch
    assert low[1.0] > low[0.5] > 0.2 * low[1.0] and high[1.0] > 0.5 * high[0.5]
    assert all(k * 60.0 * 2.0 ** octave >= so.Source()._least for octave, _w in so.partials(60.0, 14.0) for k in (1.0,))
    assert [k for k, _w in so.partials(60.0, 0.99 * 60.0 / 4)] == [-2, -1, 0, 1]      # nothing under the half crank order of a four


def test_events_keep_the_telemetrys_proportions_and_the_limiter_cuts_the_engine():
    for part, extra in (('slide', {}), ('road', {}), ('spin', {'v_spinning': 4.0}), ('lock', {})):
        source = so.Source()
        source.update(dict(PARTS, **dict(extra, **{part: 0.4})))
        assert felt_level(source.render(3000)[1000:]) == pytest.approx(0.4 / so.LEVEL_FULL, rel=0.08), part
    assert so.levels(dict(PARTS, engine=0.3, hz_fire=100.0, limit_gate=0.25))['engine'][0] == pytest.approx(0.075 / so.LEVEL_FULL)
    assert so.levels(dict(PARTS, spin=0.4, v_spinning=4.0))['spin'][1] == pytest.approx(4.0 / ss.TREAD)       # the tread frequency
    assert so.Source().render(50) == [0.0] * 50                               # nothing asked, nothing played


def test_a_level_rises_and_falls_as_a_shaker_does():
    source = so.Source()
    source.update(dict(PARTS, engine=0.3, hz_fire=100.0))
    source.render(int(so.ATTACK_S * dr.RATE))
    assert source._now['engine'] == pytest.approx(0.3 / so.LEVEL_FULL * (1.0 - math.exp(-1.0)), rel=0.02)
    source.render(500)
    source.update(dict(PARTS, engine=0.0, hz_fire=100.0))
    x = source.render(int(so.RELEASE_S * dr.RATE))
    assert source._now['engine'] == pytest.approx(0.3 / so.LEVEL_FULL * math.exp(-1.0), rel=0.02) and max(abs(v) for v in x) > 0.0


# -- the driver alone --

def test_the_drivers_weighting_is_the_filter_it_reads_with():
    assert dr.felt_weight(dr.REF_HZ) == pytest.approx(1.0) and dr.felt(100.0, dr.REF_HZ) == pytest.approx(ss.seat_felt(100.0, dr.REF_HZ))
    assert all(dr.felt(1.0, hz) == pytest.approx(ss.seat_felt(1.0, hz), rel=0.14 if hz < 40.0 else 0.09) for hz in (20.0, 40.0, 80.0, 200.0, 300.0, 450.0))
    assert dr.felt_mg(dr.felt(37.0, 120.0), 120.0) == pytest.approx(37.0)
    analyser = dr.Analyser()
    for hz in (25.0, 60.0, 180.0):
        analyser.feed(list(tone(hz, 0.4)))
        assert analyser.level == pytest.approx(0.4, rel=0.06)                  # the same level read at every frequency


@pytest.mark.parametrize('hz', [150.0, 180.0, 200.0])
def test_the_switch_alone_reproduces_a_tone_it_reaches(hz):
    switch, _pad = rig(pad=False)
    target, played, passes, drives = play(tone(hz, 0.4), switch, None)
    row = [r for r in dr.reproduction(target[500:], played[500:]) if r[0] == 'all'][0]
    assert max(passes[-1]['tones'], key=lambda tone: tone[1])[0] == pytest.approx(hz, abs=1.0)      # the tone at its own frequency
    assert min(tone[1] for tone in passes[-1]['tones']) < 0.05 * max(tone[1] for tone in passes[-1]['tones'])   # and no second one made up
    assert abs(row[3]) < (1.0 if hz == 180.0 else 6.0)                         # 1:1 at its best, to scale off it
    assert max(max(side[1], side[3]) for d in drives for side in d[:2]) <= 0.9 + 1e-9


def test_with_a_pad_each_emitter_plays_its_band_and_the_level_is_reproduced():
    switch, pad = rig()
    driver = dr.Driver(switch, pad)
    lo, hi = driver.edges
    assert 90.0 < lo < 150.0 and 200.0 < hi < 300.0                            # the Switch's band: where its most is within EDGE_DB of its best (the law's resonance at 180 Hz)
    for hz in (33.0, 180.0):
        level = 0.3 if hz < lo else 0.7 * driver._reach(hz) / driver.capacity     # (inside the emitter's linear range)
        target, played, passes, _drives = play(tone(hz, level), switch, pad)
        rows = dr.reproduction(target[500:], played[500:])
        assert abs(rows[-1][3]) < (0.6 if hz < lo else 1.5), hz                  # the felt power (of a tone near a crossover point the pad's small share is under its motors' start)
        assert passes[-1]['target'] == pytest.approx(driver.volume(level), rel=0.05)
    assert passes[-1]['tones'][1][0] == pytest.approx(180.0, abs=1.0) or passes[-1]['tones'][0][0] == pytest.approx(180.0, abs=1.0)
    assert max(passes[-1]['switch']) > 2.0 * passes[-1]['pad']                 # a tone in the Switch's band is the Switch's (this law's band is narrow: the pad's ways still pass some)
    _t, _p, low, drives = play(tone(33.0, 0.3), switch, pad)
    assert low[-1]['pad'] == pytest.approx(low[-1]['target'], rel=0.02) and max(drives[-1][0][1], drives[-1][0][3]) < 0.01     # one under it the pad's
    assert driver.shares(33.0) == (pytest.approx(1.0, abs=0.01), pytest.approx(0.0, abs=0.01))
    assert all(math.hypot(*driver.shares(hz)) == pytest.approx(1.0, abs=0.03) for hz in (20.0, 60.0, lo, 150.0, hi, 400.0))     # the ways' powers add up to the whole
    over = play(tone(150.0, 0.9), switch, pad)[2][-1]
    assert max(over['left'][1] + over['left'][3], over['right'][1] + over['right'][3]) == pytest.approx(0.9, rel=0.01)          # over its linear range: held there, not handed elsewhere
    rows = driver.configuration()
    assert [r['emitter'].split(',')[0] for r in rows] == ['pad', 'pad', 'Switch'] and '{:.0f} Hz high pass'.format(lo) in rows[2]['crossover']


def test_two_tones_are_found_and_keep_their_proportion():
    switch, _pad = rig(pad=False)
    _t, _p, passes, _d = play(tone(100.0, 0.2) + tone(180.0, 0.4), switch, None)
    last = passes[-1]
    played = {180 if abs(hz - 180.0) < 3.0 else 100: (hz, asked, got) for (hz, asked), got in zip(last['tones'], last['switch'])}
    assert played[100][0] == pytest.approx(100.0, abs=1.5) and played[180][0] == pytest.approx(180.0, abs=1.5)
    assert played[180][1] / played[100][1] == pytest.approx(2.0, rel=0.2)      # asked in the waveform's own proportion (the weaker tone reads a little of the stronger)
    assert math.hypot(played[100][1], played[180][1]) == pytest.approx(last['target'], rel=0.03)     # the band's level is in its two tones
    assert played[180][2] == pytest.approx(played[180][1], rel=0.05)           # each played 1:1 inside the linear range
    assert played[100][2] == pytest.approx(played[100][1], rel=0.05)
    assert last['left'][1] + last['left'][3] <= 0.9 + 1e-9                     # together inside the actuator's range
    _t, _p, loud, _d = play(tone(95.0, 0.5) + tone(160.0, 0.5), switch, None)
    left = loud[-1]['left']
    assert 0.9 < left[1] + left[3] <= 1.0 + 1e-9 and max(left[1], left[3]) < 0.9      # over the range: both scaled alike, the two never over the actuator's range
    _t, _p, three, _d = play(tone(90.0, 0.15) + tone(130.0, 0.2) + tone(175.0, 0.2), switch, None)
    assert sorted(round(hz / 5.0) * 5 for hz, _a in three[-1]['tones']) == [130, 175]           # the two strongest of three
    assert math.hypot(*(a for _hz, a in three[-1]['tones'])) == pytest.approx(three[-1]['target'], rel=0.05)      # carrying the band's level


def test_where_the_sides_cancel_one_plays_alone_by_the_frequency():
    switch, _pad = rig(pad=False)
    assert switch.best(180.0) == 'both' and switch.best(127.0) in ('left', 'right')
    assert switch.gains(127.0)[2] < -0.9 and switch.gains(180.0)[2] == pytest.approx(1.0)
    assert switch.sides(180.0) == (1.0, 1.0) and sorted(switch.sides(127.0)) == [0.0, 1.0]
    between = [min(switch.sides(hz)) for hz in np.arange(100.0, 160.0, 0.5)]
    assert any(0.05 < w < 0.95 for w in between) and max(abs(a - b) for a, b in zip(between, between[1:])) < 0.2      # blended along the frequency: a glide never switches
    _t, _p, passes, _d = play(np.concatenate([tone(180.0, 0.4, 1.0), tone(127.0, 0.4, 1.0)]), switch, None)

    def amps(p):
        band = 1 if p['left'][1] + p['right'][1] >= p['left'][3] + p['right'][3] else 3
        return p['left'][band], p['right'][band]
    assert min(amps(passes[-1])) == 0.0 and max(amps(passes[-1])) > 0.0 and min(amps(passes[150])) > 0.0
    again = play(np.concatenate([tone(127.0, 0.4, 1.0)]), switch, None)[2]
    assert amps(again[-1]) == pytest.approx(amps(passes[-1]), rel=0.02)         # the same whatever was played before


def test_noise_is_played_like_anything_else():
    switch, pad = rig()
    rng = np.random.default_rng(2)
    spectrum = np.fft.rfft(rng.standard_normal(3000))
    hz = np.fft.rfftfreq(3000, 1.0 / dr.RATE)
    spectrum[(hz < 140.0) | (hz > 200.0)] = 0.0
    x = np.fft.irfft(spectrum, 3000)
    x *= 0.05 * dr.unit_rms(170.0) / float(np.sqrt(np.mean(x ** 2)))
    target, played, passes, _drives = play(x, switch, pad)
    assert not hasattr(dr.Analyser(), '_bans') and not hasattr(dr, 'JITTER_HZ')                # nothing tells noise from tones
    strong = [120.0 < f < 220.0 for p in passes[200:] for f, a in p['tones'] if a > 0.3 * p['target']]
    assert len(strong) > 200 and sum(strong) > 0.97 * len(strong)              # its strongest components, where they are
    rows = {r[0]: r for r in dr.reproduction(target[500:], played[500:])}
    assert abs(rows['all'][3]) < 2.5                                             # and the band's level


def test_silence_in_is_silence_out_and_an_onset_is_followed_quickly():
    switch, pad = rig()
    x = np.concatenate([np.zeros(500), tone(170.0, 0.5, 0.5), np.zeros(500)])
    _t, _p, passes, drives = play(x, switch, pad)
    assert all(d[2] == 0.0 and d[3] == 0.0 and max(d[0][1], d[0][3], d[1][1], d[1][3]) == 0.0 for d in drives[:100])
    top = max(max(p['switch']) for p in passes[100:200])
    rise = next(i for i, p in enumerate(passes[100:200]) if max(p['switch']) >= 0.5 * top)
    assert rise * 5 <= 50                                                       # ms to half of the Switch's level
    assert passes[-1]['target'] < 0.02 * max(p['target'] for p in passes) and drives[-1][2] == 0.0


def test_the_drivers_own_limit_is_only_a_safety_ceiling():
    driver = dr.Driver(*rig())
    assert driver.volume(0.0) == 0.0 and driver.volume(0.3) == pytest.approx(0.3 * driver.capacity)      # the waveform's own proportions, no floor
    assert driver.volume(dr.SOFT_TOP) == pytest.approx(dr.SOFT_TOP * driver.capacity)
    assert driver.volume(1.0) < driver.capacity and driver.volume(5.0) == pytest.approx(driver.capacity, rel=1e-3)   # over its scale: rounded, never clipped
    assert driver.threshold == pytest.approx(dr.felt(100.0, dr.REF_HZ) / driver.capacity)             # where the rig's usable range starts


# -- each component's dynamics, in the source --

def _dynamics(quiet=0.1, threshold=0.25):
    dyn = so.Dynamics(threshold, top=1.0)
    dyn.quiet, dyn.QUIET_UP_S, dyn.QUIET_DOWN_S = quiet, 1e9, 1e9              # (the low mark held, for the test)
    return dyn


def test_one_curve_fits_the_contents_range_into_the_rigs():
    dyn = _dynamics()
    assert dyn.curve(0.1) == pytest.approx(0.25, rel=0.1)                      # the quietest engine at the feel threshold (the knee's middle)
    assert dyn.curve(1.0) == pytest.approx(1.0, rel=0.03)                      # full scale at the top
    levels = [0.01, 0.05, 0.1, 0.2, 0.4, 0.8, 1.0, 1.5]
    outs = [dyn.curve(v) for v in levels]
    assert all(b > a for a, b in zip(outs, outs[1:]))                          # the order of levels is kept everywhere
    assert dyn.curve(0.4) / dyn.curve(0.2) == pytest.approx(2.0 ** (math.log(1.0 / 0.25) / math.log(10.0)), rel=0.01)   # the ratio: the content's 20 dB into the rig's 12
    assert dyn.curve(0.01) / dyn.curve(0.005) == pytest.approx(2.0)            # under the knee a fade goes out as it is
    assert so.Dynamics(0.05, top=1.0).curve(0.5, 0.05) == pytest.approx(0.5, rel=0.01)      # a rig with the content's range: left alone


def _engine_line(source, parts, seconds):
    x = np.array(source.render(int(seconds * dr.RATE)))
    return x, _line(x[-500:], parts['hz_fire'])


def _line(v, hz):
    return abs(np.fft.rfft(v * np.hanning(len(v)))[int(round(hz * len(v) / dr.RATE))])


@pytest.mark.parametrize('event, extra', [('lock', {}), ('slide', {}), ('spin', {'v_spinning': 3.0})])
def test_an_event_never_turns_the_engine_down(event, extra):
    source = so.Source(dynamics=_dynamics())
    engine = dict(PARTS, engine=0.12, hz_fire=150.0)
    source.update(engine)
    _x, alone = _engine_line(source, engine, 1.5)
    gain = source.dynamics.gain['engine']
    source.update(dict(engine, **dict(extra, **{event: 0.7})))
    _x, beside = _engine_line(source, engine, 1.0)
    assert source.dynamics.gain['engine'] == pytest.approx(gain, rel=1e-9)     # the engine's gain is its own
    assert 20.0 * math.log10(beside / alone) == pytest.approx(0.0, abs=0.5), event      # (its line read beside the event's partials)
    assert source.dynamics.gain[event] < 0.6 * source.dynamics.gain['engine']                 # the event compressed on its own curve


def test_a_component_plays_at_the_curve_of_its_level_and_its_onset_at_the_gain_before_it():
    dyn = _dynamics()
    source = so.Source(dynamics=dyn)
    source.update(dict(PARTS, slide=0.6))
    played = []
    for _ in range(300):
        x = source.render(5)
        played.append(source._now['slide'] * dyn.gain['slide'])
    level = 0.6 / so.LEVEL_FULL
    assert played[-1] == pytest.approx(dyn.curve(level), rel=0.01)            # settled: the curve's level
    assert felt_level(np.array(source.render(1000))) == pytest.approx(dyn.curve(level), rel=0.08)
    assert max(played[:10]) > 1.3 * dyn.curve(level) and played.index(max(played)) * 5 < 40     # its first tens of ms at the gain it found (a transient kept)
    source.update(dict(PARTS))
    tail = np.array(source.render(1500))
    assert felt_level(tail[-200:]) < 1e-3                                      # and it goes out to silence
    assert so.Source(dynamics=_dynamics()).render(50) == [0.0] * 50


def test_the_quietest_engine_is_followed_on_the_engines_own_level():
    dyn = so.Dynamics(0.25)
    source = so.Source(dynamics=dyn)
    source.update(dict(PARTS, engine=0.06 * so.LEVEL_FULL, hz_fire=120.0, limit_gate=0.2))     # (the limiter's cut is not the quietest engine)
    for _ in range(800):
        source.render(5)
    assert dyn.quiet == pytest.approx(0.06, rel=0.1)
    source.update(dict(PARTS, lock=0.7))                                        # events alone do not move it
    for _ in range(200):
        source.render(5)
    assert dyn.quiet == pytest.approx(0.06, rel=0.1)


def test_the_pads_motors_from_the_felt_level():
    pad, on = dr.PadModel(CURVES, SPEEDS, 55.0), [False, False]
    floor, weak = pad.strong[0][1], pad.weak
    assert pad.drive(0.2 * weak[0][1], on) == (0.0, 0.0)
    strong, low = pad.drive(weak[0][1] * 1.1, on)
    assert strong == 0.0 and ss.WEAK_MIN <= low <= 1.0                          # under the strong motor's floor the weak motor, in its top quarter
    strong, low = pad.drive(floor * 1.5, on)
    assert low == 0.0 and pad.felt(strong) == pytest.approx(floor * 1.5, rel=0.02)
    start = math.sqrt(weak[-1][1] * floor)
    assert pad.drive(start * 0.9, on)[0] == pytest.approx(CURVES[0][0][0]) and pad.drive(start * 0.8, on)[0] == 0.0     # it keeps playing a little under where it starts
    assert pad.drive(1e9, on)[0] == 1.0


def test_the_change_of_system_is_a_crossfade():
    old, new = (160.0, 0.4, 320.0, 0.2), (100.0, 0.6, 180.0, 0.3)
    assert dr.blend_sides(old, new, 0.0) == old and dr.blend_sides(old, new, 1.0) == new
    assert dr.blend_sides(old, new, 0.25) == (160.0, 0.2, 320.0, 0.1) and dr.blend_sides(old, new, 0.75) == (100.0, 0.3, 180.0, 0.15)
    assert dr.blend_sides(old, new, 0.5)[1] == 0.0                              # two systems' tones never play in one tone together
    assert dr.blend_magnitudes((0.8, 0.0), (0.4, 0.8), 0.5, (0.38, 0.75)) == pytest.approx([0.6, 0.75])   # (a motor on its way in plays at its start from half of it)
    assert dr.blend_magnitudes((0.0, 0.0), (0.5, 0.0), 0.5, (0.38, 0.75))[0] == pytest.approx(0.38)      # a motor cannot turn under its start


# -- the stage in the loop --

def _pad(curves=CURVES, speeds=SPEEDS):
    return types.SimpleNamespace(curves=curves, speeds=speeds, weak_hz=55.0, starts=(0.4, 0.75))


def test_the_stage_fades_in_and_out_and_stays_motor_driven_without_a_calibration():
    from oversteer.seat_shaker_process import SonicStage
    stage, law, pads = SonicStage(), Law(), {'pad:': _pad()}
    parts = dict(PARTS, engine=0.3, hz_fire=150.0, hz=150.0)
    assert stage.step('motor', parts, 5, 80.0, law, True, pads, {}) == 0.0 and stage.out is None
    xs = [stage.step('sonic', parts, 5, 80.0, law, True, pads, {}) for _ in range(100)]
    assert xs[0] == pytest.approx(0.005 / so.SYSTEM_FADE_S) and xs[-1] == 1.0 and all(b >= a for a, b in zip(xs, xs[1:]))
    motor = ((160.0, 0.5, 320.0, 0.0),) * 2
    left, right = stage.sides(*motor)
    assert left != motor[0] and min(abs(left[0] - 150.0), abs(left[2] - 150.0)) < 2.0 and 0.0 < left[1] + left[3] <= 0.9
    m = stage.magnitudes('pad:', pads['pad:'], [0.9, 0.9], 1.0)
    assert m[0] >= 0.4 and m[1] in (0.0,) or m[1] >= ss.WEAK_MIN
    assert stage.magnitudes('hd', pads['pad:'], [0.3, 0.2], 1.0) == [0.3, 0.2]            # an output it does not model is left alone
    back = [stage.step('motor', parts, 5, 80.0, law, True, pads, {}) for _ in range(100)]
    assert back[0] < 1.0 and back[-1] == 0.0 and stage.sides(*motor) == motor
    bare = SonicStage()
    assert [bare.step('sonic', parts, 5, 80.0, law, True, {'pad:': _pad(curves=(None, None))}, {}) for _ in range(3)] == [0.0] * 3 and bare.why
    assert SonicStage().step('sonic', parts, 5, 80.0, None, True, {}, {}) == 0.0                        # a Switch without its law
    assert bare.sides(*motor) == motor and bare.magnitudes('pad:', _pad(), [0.5, 0.0], 1.0) == [0.5, 0.0]


def test_the_process_is_told_the_system_once():
    from oversteer.seat_shaker_process import ShakerProcess
    process, sent = ShakerProcess(), []
    process._send = sent.append
    process.set_system('sonic')
    process.set_system('sonic')
    process.set_system('nonsense')
    assert sent == [('sys', 'sonic'), ('sys', 'motor')]


# -- the setting --

def test_old_profiles_play_motor_driven_and_each_system_keeps_its_levels(tmp_path):
    from oversteer.model import Model
    store = str(tmp_path / 'seat_shaker.ini')
    old = Model.shaker_store, Model.shaker_global
    try:
        with open(store, 'w') as f:                                             # a store written before the choice existed
            f.write("[DEFAULT]\nseat_shaker = 1\nseat_shaker_engine = 70\nseat_shaker_traction = 60\n")
        Model.load_shaker_store(store)
        model = Model.__new__(Model)
        model.data, model.ui = {'seat_shaker': None}, None                      # and a profile without the keys
        assert model.get_seat_shaker_system() == 'motor' and model.get_seat_shaker_engine() == 70
        assert {'seat_shaker_system', 'seat_shaker_sonic_engine', 'seat_shaker_sonic_traction'} <= set(Model.SHAKER_KEYS)
        model.set_seat_shaker_system('sonic')
        assert (model.get_seat_shaker_engine(), model.get_seat_shaker_traction()) == (100, 100)      # its own, at the default
        model.set_seat_shaker_engine(85)
        model.set_seat_shaker_traction(40)
        model.set_seat_shaker_system('motor')
        assert (model.get_seat_shaker_engine(), model.get_seat_shaker_traction()) == (70, 60)
        model.set_seat_shaker_system('other')
        assert model.get_seat_shaker_system() == 'motor'
        model.set_seat_shaker_system('sonic')
        Model.load_shaker_store(store)                                          # it was saved
        fresh = Model.__new__(Model)
        fresh.data, fresh.ui = {'seat_shaker': None}, None
        assert fresh.get_seat_shaker_system() == 'sonic' and (fresh.get_seat_shaker_engine(), fresh.get_seat_shaker_traction()) == (85, 40)
        fresh.data['seat_shaker_system'] = 'motor'                              # a profile's own choice wins over the app-wide one
        assert fresh.get_seat_shaker_engine() == 70
    finally:
        Model.shaker_store, Model.shaker_global = old


# -- the output loop itself --

def _loop(monkeypatch, system, law):
    """The process's loop with a Switch (a fake output), 6000 rpm at full throttle, the system asked for after 0.3 s: its sets and the trace."""
    from oversteer import seat_shaker_process as sp
    from tests import test_seat_shaker_hd as th
    opened, rows = [], []

    def hd_opener(candidate, opener):
        opened.append(th.FakeHd(candidate))
        return opened[-1]
    monkeypatch.setattr(sp, 'node_ids', lambda path: ('057e', '2009', 'unit'))
    monkeypatch.setattr(sp, '_calibration', lambda ids, uniq: {'kind': 'hd'} if law is not None else None)
    monkeypatch.setattr(sp, 'engine_law', lambda item, log=None, split=None: law)
    trace = types.SimpleNamespace(row=lambda now, parts, split, pads, side, scale: rows.append((parts.get('sonic'), side)), close=lambda: None)
    th._run_child(monkeypatch, [(0.3, th.HD_ON, th.S), (1.0, ('sys', system), th.S)], opener=lambda path: None, hd_opener=hd_opener,
                  hd_finder=lambda device: th.RAW, trace=trace)
    return opened[0], rows


def _law():
    from oversteer import seat_shaker_engine as eng
    rows = tuple((hz, 120.0 / (1.0 + ((hz - 180.0) / 45.0) ** 2) + 4.0) for hz in (41.0, 60.0, 90.0, 120.0, 150.0, 180.0, 220.0, 300.0))
    return eng.EngineLaw({'both': tuple((hz, 2.0 * g) for hz, g in rows), 'left': rows, 'right': rows}, feel_mg=10.0)


def test_the_loop_crossfades_to_sonic_target_and_every_set_stays_in_range(monkeypatch):
    out, rows = _loop(monkeypatch, 'sonic', _law())
    xs = [x for x, _side in rows]
    assert xs[0] == 0.0 and xs[-1] == 1.0 and all(b >= a for a, b in zip(xs, xs[1:]))        # Motor driven, the fade, Sonic target
    assert 0.25 < sum(0.0 < x < 1.0 for x in xs) * 0.005 < 0.6                                # about SYSTEM_FADE_S of passes
    sides = [s for left, right, _now in out.sets for s in (left, right) if s is not None]
    assert sides and all(0.0 <= s[1] <= 1.0 and 0.0 <= s[3] <= 1.0 and s[1] + s[3] <= 1.0 + 1e-6 for s in sides)
    last = out.sets[-1][0]
    assert min(abs(last[0] - 200.0), abs(last[2] - 200.0), abs(last[0] - 100.0), abs(last[2] - 100.0)) < 3.0 and last[1] + last[3] > 0.0    # the firing order or the one under it
    assert out.closed


def test_the_loop_stays_motor_driven_where_the_switch_has_no_calibration(monkeypatch):
    out, rows = _loop(monkeypatch, 'sonic', None)
    assert all(x == 0.0 for x, _side in rows) and out.sets and any(left is not None and left[1] > 0.0 for left, _right, _now in out.sets)


# -- the Switch's model from a speaker suite record --

def test_the_fit_takes_each_sides_level_and_adds_them_in_power_where_the_phase_runs_free(tmp_path):
    import json
    rows = [dict(band=band, hz=hz, amp=0.9, left_person=90.0 * g, right_person=45.0 * g, both_person=both * g, phase_spread=spread)
            for hz, g, both, spread in ((100.0, 0.2, 110.0, 80.0), (140.0, 0.5, 60.0, 10.0), (176.0, 2.0, 100.0, 70.0), (250.0, 0.2, 99.0, 90.0)) for band in ('low', 'high')]
    fit = dr.fit_switch({'transfer': rows})
    assert fit['rows'] == 4 and fit['high'] == pytest.approx(1.0) and dict(fit['left'])[176.0] == pytest.approx(200.0)
    cos = dict(fit['cos'])
    assert cos[100.0] == 0.0 and cos[176.0] == 0.0                             # free-running: power
    assert cos[140.0] == pytest.approx((60.0 ** 2 - 90.0 ** 2 - 45.0 ** 2) / (2 * 90.0 * 45.0))        # locked: what 'both' measured
    model = dr.SwitchModel(Law(), fit)
    assert model.delivered(176.0, (1.0, 1.0)) == pytest.approx(math.hypot(200.0, 100.0)) and model.best(176.0) == 'both'
    assert model.best(140.0) == 'left' and model.delivered(140.0, (1.0, 0.0)) == pytest.approx(50.0)   # where they cancel the stronger side alone
    path = str(tmp_path / dr.FIT_FILE)
    with open(path, 'w') as f:
        json.dump(fit, f)
    assert dr.load_fit(path)['left'][0] == [100.0, pytest.approx(20.0)] and dr.load_fit(str(tmp_path / 'none.json')) is None
    with pytest.raises(ValueError):
        dr.fit_switch({'transfer': rows[:1]})


def test_two_tones_of_one_actuator_are_never_at_one_frequency():
    # (the speaker record: the same frequency on both tones of one actuator cancels, 60 mg against 167; 10.7 Hz apart they add as they should)
    switch, _pad = rig(pad=False)
    _t, _p, passes, _d = play(tone(170.0, 0.3) + tone(178.0, 0.3), switch, None)
    for p in passes[100:]:
        active = [hz for hz, asked in p['tones'] if hz > 0.0 and asked > 0.0]
        assert len(active) < 2 or abs(active[0] - active[1]) >= 0.5 * dr.TONE_APART


# -- the review's items --

def test_no_partial_is_rendered_near_half_the_rate():
    assert all(450.0 * 2.0 ** k < so.ALIAS * dr.RATE for k, _w in so.partials(450.0))
    assert all(240.0 * 2.0 ** k < so.ALIAS * dr.RATE for k, _w in so.partials(240.0))
    assert sum(w * w for _k, w in so.partials(450.0)) == pytest.approx(1.0)                # the level is still what is in the band


def test_a_switch_side_is_held_to_the_controllers_limits():
    from oversteer.seat_shaker_process import limit_side
    limits = ((100.0, 0.5), (200.0, 0.8))
    assert limit_side(None, limits) is None
    assert limit_side((150.0, 0.3, 320.0, 0.2), limits) == (150.0, 0.3, 320.0, 0.2)       # under them: as it is
    side = limit_side((100.0, 0.9, 200.0, 0.9), limits)
    assert side[1] == pytest.approx(0.5 / 1.3) and side[3] == pytest.approx(0.8 / 1.3)     # each band at its limit, then the two together under the ceiling
    assert limit_side((160.0, 0.7, 320.0, 0.6), ())[1::2] == (pytest.approx(0.7 / 1.3), pytest.approx(0.6 / 1.3))
    assert limit_side((160.0, 1.4, 320.0, -0.2), ()) == (160.0, 1.0, 320.0, 0.0)


def test_a_value_that_is_no_number_drops_the_system_and_builds_it_again(monkeypatch):
    from oversteer import seat_shaker_process as proc
    stage = proc.SonicStage()
    law = Law()
    args = ('sonic', dict(PARTS, engine=0.3, hz_fire=150.0, hz=150.0), 5, 80.0, law, True, {}, {})
    for _ in range(40):
        stage.step(*args)
    assert stage.system is not None and stage.x > 0.0 and stage.out is not None
    first = stage.system
    monkeypatch.setattr(first, 'step', lambda *a, **k: {'left': (150.0, float('nan'), 320.0, 0.0), 'right': None, 'pad': 0.0})
    assert stage.step(*args) == 0.0 and stage.out is None and stage.system is None        # nothing of it reaches the guards
    assert stage.sides('L', 'R') == ('L', 'R')
    for _ in range(100):                                                                   # (not built again at once)
        stage.step(*args)
    assert stage.system is None
    for _ in range(150):
        stage.step(*args)
    assert stage.system is not None and stage.system is not first and stage.x > 0.0
    assert proc._finite({'a': (1.0, [2.0, None]), 'b': 'x'}) and not proc._finite({'a': (1.0, [float('inf')])})


def test_several_pads_share_the_pads_part():
    from oversteer import seat_shaker_process as proc
    stage = proc.SonicStage()
    pads = {'a': _pad(), 'b': _pad()}
    for _ in range(200):
        stage.step('sonic', dict(PARTS, engine=0.4, hz_fire=60.0, hz=60.0), 5, 80.0, None, False, pads, {})
    assert stage.shares == {'a': pytest.approx(math.sqrt(0.5)), 'b': pytest.approx(math.sqrt(0.5))}
    model = stage.models['a']
    both = [model.felt(*stage.magnitudes(pid, pads[pid], [0.0, 0.0], 1.0)) for pid in ('a', 'b')]
    assert math.hypot(*both) == pytest.approx(stage.out['pad'], rel=0.08)                  # together the pads' part, not twice it


def test_a_tones_amplitude_never_steps_and_a_tone_let_go_fades_out_at_its_own_frequency():
    driver = dr.Driver(dr.SwitchModel(Law()), None, 100.0)
    x = np.concatenate([tone(150.0, 0.5, 1.0), tone(230.0, 0.5, 1.0), np.zeros(1000)])
    amps, hzs = [], []
    for i in range(0, len(x), 5):
        out = driver.feed(list(x[i:i + 5]))
        band = max(((out['left'][k], out['left'][k + 1] + out['right'][k + 1]) for k in (0, 2)), key=lambda b: b[1])
        hzs.append(band[0])
        amps.append(sum(out[side][k] for side in ('left', 'right') for k in (1, 3)))
    amps = np.array(amps)
    top = amps.max()
    assert top > 0.2 and np.abs(np.diff(amps)).max() < 0.36 * top                          # no pass steps by more than a third of the most (a fade of 15 ms in 5 ms passes)
    assert amps[-40:].max() == 0.0 and amps[150:195].min() > 0.9 * amps[190]               # steady while the tone is, silent after
    after = [(h, a) for h, a in zip(hzs[400:], amps[400:]) if a > 0.01]
    assert after and all(abs(h - 230.0) < 3.0 for h, _a in after)                          # the tail is the tone itself
    assert len(after) >= 2 and all(b <= a + 1e-9 for (_h, a), (_g, b) in zip(after, after[1:]))      # it goes out, it is not cut


def test_the_amplitudes_sent_ramp_whatever_moves_them():
    switch, pad = rig()
    driver = dr.Driver(switch, pad)
    t = np.arange(8000) / dr.RATE
    hz = 40.0 * (300.0 / 40.0) ** (t / 8.0)                                     # a glide over both channels' edges, the sides' blend and the cap, with a pad tone on and off
    x = np.array([0.5 * dr.unit_rms(f) for f in hz]) * math.sqrt(2.0) * np.sin(2.0 * np.pi * np.cumsum(hz) / dr.RATE)
    x += 0.25 * dr.unit_rms(63.0) * math.sqrt(2.0) * np.sin(2.0 * np.pi * 63.0 * t) * (np.sin(2.0 * np.pi * 0.7 * t) > 0)
    sent = []
    for i in range(0, len(x), 5):
        out = driver.feed(list(x[i:i + 5]))
        sent.append([out[side][k] for side in ('left', 'right') for k in (1, 3)])
    sent = np.array(sent)
    assert sent.max() > 0.3 and np.abs(np.diff(sent, axis=0)).max() <= dr.OUT_RATE * 0.005 + 1e-9      # no pass moves an amplitude by more than the rate allows
    assert (sent[:, 0] + sent[:, 1]).max() <= 1.0 + 1e-9 and (sent[:, 2] + sent[:, 3]).max() <= 1.0 + 1e-9     # an actuator's two channels within its range together


def test_a_switch_that_reaches_nothing_leaves_the_whole_waveform_to_the_pad():
    class Dead(Law):
        def gain(self, mode, hz):
            return 0.0
    switch, pad = dr.SwitchModel(Dead()), dr.PadModel(CURVES, SPEEDS, 55.0)
    driver = dr.Driver(switch, pad)
    assert driver.capacity == pad.top and driver.edges is None and driver.shares(150.0) == (1.0, 0.0)
    for hz in (33.0, 150.0):
        _t, _p, passes, drives = play(tone(hz, 0.3), switch, pad)
        assert passes[-1]['pad'] == pytest.approx(passes[-1]['target'], rel=0.03) and passes[-1]['left'] is None and drives[-1][2] > 0.0
    assert 'nothing' in driver.configuration()[-1]['represents']


def test_what_a_channel_delivers_is_read_from_what_is_sent():
    switch, _pad = rig(pad=False)
    _t, _p, loud, _d = play(tone(95.0, 0.5) + tone(160.0, 0.5), switch, None)     # over the actuator's range: both channels scaled down
    last = loud[-1]
    for slot, (hz, _asked) in enumerate(last['tones']):
        k = 1 + 2 * slot
        mg = switch.delivered(last['left'][2 * slot], (last['left'][k], last['right'][k]), high=slot == 1)
        assert last['switch'][slot] == pytest.approx(dr.felt(mg, last['left'][2 * slot]), rel=1e-9)
    assert sum(last['switch']) < sum(a for _hz, a in last['tones'])            # less than asked: the scaling counted


def test_the_crossovers_slope_is_as_steep_as_the_switchs_linear_range_ends():
    driver = dr.Driver(*rig())
    lo, hi = driver.edges
    third = 2.0 ** (1.0 / 3.0)

    def falls(order):
        way = (dr.way_share(lo, lo, True, order) / dr.way_share(lo / third, lo, True, order), dr.way_share(hi, hi, False, order) / dr.way_share(hi * third, hi, False, order))
        reach = (driver._reach(lo) / driver._reach(lo / third), driver._reach(hi) / driver._reach(hi * third))
        return all(w >= r for w, r in zip(way, reach))
    assert driver.order in dr.ORDERS and falls(driver.order)
    assert all(not falls(order) for order in dr.ORDERS if order < driver.order)            # the lowest that does
    assert [round(q, 4) for q in dr.butterworth(4)] == [0.5412, 1.3066]
    for order in (4, 8):
        assert all(math.hypot(dr.way_share(hz, 100.0, False, order), dr.way_share(hz, 100.0, True, order)) == pytest.approx(1.0) for hz in (50.0, 100.0, 170.0))
        way, x = dr._Way(100.0, dr.RATE, True, order), tone(100.0, 1.0, 1.0)
        y = np.array([way(v) for v in x])
        assert math.sqrt(np.mean(y[500:] ** 2) / np.mean(x[500:] ** 2)) == pytest.approx(math.sqrt(0.5), rel=0.02)      # -3 dB at its point
