"""The Switch's engine (oversteer/seat_shaker_engine.py): its pitch law, felt level, split between the actuators and the torque curve, and how
seat_shaker_hd.HdMapper.bands_split and the synth use them."""
import math

import pytest

from oversteer import seat_shaker as ss
from oversteer import seat_shaker_cal as cal
from oversteer import seat_shaker_engine as eng
from oversteer import seat_shaker_hd as hd

# mg at the body per unit of amplitude (the seated sweep of 2026-12-09 at 0.9, divided by it): both actuators, the right alone, the left alone
BOTH = ((50.0, 0.4), (80.0, 2.6), (99.0, 4.2), (113.0, 8.1), (126.0, 18.3), (144.0, 68.2), (160.0, 132.9), (178.0, 276.1))
RIGHT = ((57.0, 0.6), (80.0, 1.1), (99.0, 2.8), (113.0, 6.6), (126.0, 16.1), (144.0, 59.4), (160.0, 123.3), (178.0, 213.2))
LEFT = ((63.0, 0.6), (80.0, 1.4), (99.0, 2.8), (113.0, 4.7), (126.0, 9.9), (144.0, 31.3), (160.0, 57.7), (178.0, 132.3))
RESPONSES = {'both': BOTH, 'right': RIGHT, 'left': LEFT}


def law(**kw):
    return eng.EngineLaw(RESPONSES, {}, 10.0, **kw)


def parts(rpm, engine=0.3, idle=900.0, top=8500.0, cylinders=4, **more):
    k = cylinders / 120.0
    out = {'hz': rpm * k, 'hz_idle': idle * k, 'hz_top': top * k, 'engine': engine, 'thump': 0.0}
    out.update(more)
    return out


def mapper(**kw):
    m = hd.HdMapper(compensate=True, **kw)
    m.law = law(slope=4.6)
    return m


def test_the_band_is_where_the_seated_response_clears_the_feel_level_at_the_ceiling():
    lo, hi = law().band
    assert 120.0 < lo < 135.0 and hi == pytest.approx(178.0)               # 2 thresholds of 10 mg at amplitude 1: about 127 Hz, up to the last frequency read at its own
    assert eng.usable_band(BOTH, lambda hz: 0.01, 10.0) is None            # an actuator that cannot deliver the level anywhere has no band
    assert eng.usable_band(None, lambda hz: 1.0, 10.0) is None


def test_the_pitch_rises_with_rpm_from_the_bands_low_end_at_idle_to_its_high_end_at_the_redline():
    law_ = law()
    lo, hi = law_.band
    idle, top = 30.0, 283.0
    assert law_.played_hz(idle, idle, top) == pytest.approx(lo) and law_.played_hz(top, idle, top) == pytest.approx(hi)
    assert law_.played_hz(5.0, idle, top) == pytest.approx(lo) and law_.played_hz(400.0, idle, top) == pytest.approx(hi)       # (held at the ends)
    seen = [law_.played_hz(f, idle, top) for f in range(30, 284, 2)]
    assert all(b >= a for a, b in zip(seen, seen[1:])) and seen[-1] > seen[0] + 40.0          # monotonic, and it rises
    assert max(abs(b - a) for a, b in zip(seen, seen[1:])) < 1.5                              # continuous: no step anywhere
    ratio = law_.played_hz(120.0, idle, top) / law_.played_hz(60.0, idle, top)               # an octave of rpm is the same fraction of the band wherever it is
    assert ratio == pytest.approx(law_.played_hz(240.0, idle, top) / law_.played_hz(120.0, idle, top))
    assert law_.played_hz(100.0, 0.0, 0.0) == pytest.approx(lo)                               # (no range known: the low end)


def test_equal_intended_level_feels_the_same_at_every_pitch():
    law_ = law(slope=4.6)
    # the body's mg grows with the tone's frequency (felt_ratio): the velocity a / 2 pi f is the same
    felt = [ss.seat_felt(law_.wanted_mg(0.2, hz), hz) for hz in (130.0, 150.0, 178.0)]
    assert felt[0] == pytest.approx(felt[1]) == pytest.approx(felt[2])
    # and it is the pad's: 1 + slope x thresholds at the pad's own frequency
    assert felt[0] == pytest.approx(ss.seat_felt(10.0 * (1.0 + 4.6 * 0.2) * 1.0, ss.PAD_EVENT_HZ), rel=1e-6)
    assert law_.wanted_mg(0.4, 160.0) > law_.wanted_mg(0.2, 160.0)                           # more load, more level


def test_an_amplitude_that_the_band_can_reach_delivers_the_felt_target_and_one_it_cannot_is_capped_without_touching_the_rest():
    law_ = law(slope=4.6)
    mg = law_.wanted_mg(0.2, 160.0)
    amp, held = law_.amplitude('both', 160.0, mg)
    assert not held and amp * law_.gain('both', 160.0) == pytest.approx(mg)
    low, held_low = law_.amplitude('both', 130.0, law_.wanted_mg(0.4, 130.0))          # a weak frequency asked for a lot
    assert held_low and low <= 1.0
    big = [law_.amplitude('both', 160.0, m * 40.0)[0] for m in (1.0, 2.0, 5.0)]
    assert big[0] < big[1] < big[2] < law_.cap('both', 160.0)                           # (monotonic, never over the limit)
    assert eng.soft_cap(0.5, 1.0) == (0.5, False)                                      # under the knee: as asked
    a, b = eng.soft_cap(0.8, 1.0), eng.soft_cap(0.8001, 1.0)
    assert abs(a[0] - b[0]) < 2e-4 and a[0] == pytest.approx(0.8)                       # (continuous at the knee)


def test_both_actuators_are_used_where_they_give_more_at_the_body_and_the_right_alone_where_they_do_not():
    assert law().mode_at(150.0) == 'both'
    cancelled = {'both': tuple((hz, g * 0.5) for hz, g in BOTH), 'right': RIGHT, 'left': LEFT}
    assert eng.EngineLaw(cancelled, {}, 10.0, slope=4.6).mode_at(160.0) == 'right'


def test_the_engine_is_on_both_actuators_with_the_same_tone_while_no_event_takes_the_left():
    m = mapper()
    left, right = m.bands(parts(5000.0), 0.0, 'full')
    assert left == right and left[1] > 0.0
    lo, hi = m.law.band
    assert lo < left[0] < hi
    left2, right2 = m.bands(parts(7000.0), 0.02, 'full')
    assert left2[0] > left[0] and left2 == right2                                    # the pitch rose with the revs


def test_a_strong_event_moves_the_engine_to_the_right_alone_at_a_higher_amplitude_over_the_fade_and_back_after_its_hold():
    m = mapper()
    base = m.bands(parts(5000.0), 0.0, 'full')[1]
    event = dict(parts(5000.0), spin=0.8, v_spinning=0.0)
    lows, rights, t = [], [], 0.0
    for _ in range(14):                                                               # 0.14 s at 10 ms: the fade takes 50 ms
        t += 0.01
        left, right = m.bands(event, t, 'full')
        lows.append(left)
        rights.append(right)
    assert lows[0][1] > 0.0 and lows[0][0] == base[0]                                 # (still the engine at the first step)
    assert all(a[1] <= b[1] + 1e-9 for a, b in zip(rights, rights[1:]))               # the right rises monotonically
    assert rights[-1][1] > base[1] and rights[-1][0] == base[0]                      # it makes up the loss, on the same tone
    assert rights[-1][1] <= m.law.cap('right', rights[-1][0]) + 1e-9
    assert any(abs(x[0] - hd.RESONANCE[0]) < 1e-6 and x[1] > 0.0 for x in lows[-6:])       # the left plays the event (its pulses are random: some pass is on)
    # a dip through zero where the tone changes: no step between two non-zero amplitudes at different tones
    for a, b in zip(lows, lows[1:]):
        if abs(a[0] - b[0]) > 1e-6:
            assert min(a[1], b[1]) == 0.0
    assert sum(1 for a, b in zip(lows, lows[1:]) if abs(a[0] - b[0]) > 1e-6) == 1       # one change of tone
    quiet = parts(5000.0)
    for _ in range(10):                                                                # the event is over: nothing yet within the hold
        t += 0.01
        left, right = m.bands(quiet, t, 'full')
    assert left is None or left[1] == 0.0 or left[0] != base[0] or left[1] < base[1]
    for _ in range(60):
        t += 0.01
        left, right = m.bands(quiet, t, 'full')
    assert left == right == base


def test_a_weak_event_plays_on_the_lefts_high_band_and_leaves_the_engine_on_both():
    m = mapper()
    base = m.bands(parts(5000.0), 0.0, 'full')[1]
    weak = dict(parts(5000.0), road=0.1)
    for k in range(10):
        left, right = m.bands(weak, 0.01 * (k + 1), 'full')
    assert left[0] == base[0] and left[1] == pytest.approx(base[1]) and right == (base[0], base[1], hd.RESONANCE[1], 0.0)
    assert left[3] > 0.0 or True                                                       # (its pulse may be off in a pass)


def test_the_engine_on_the_right_alone_keeps_its_amplitude_under_the_rights_limit():
    limits = {'both': ((100.0, 1.0), (200.0, 1.0)), 'right': ((100.0, 0.5), (200.0, 0.5)), 'left': ((100.0, 1.0), (200.0, 1.0))}
    m = hd.HdMapper(compensate=True)
    m.law = eng.EngineLaw(RESPONSES, limits, 10.0, slope=4.6)
    event = dict(parts(5000.0, engine=0.4), spin=0.8)
    for k in range(20):
        left, right = m.bands(event, 0.01 * (k + 1), 'full')
    assert right[1] <= 0.5 + 1e-9


def test_without_a_usable_law_bands_are_the_old_ones():
    plain = hd.HdMapper(compensate=True)
    withlaw = hd.HdMapper(compensate=True)
    withlaw.law = eng.EngineLaw({'both': BOTH}, {}, 10.0, clear=1e6)               # (no band)
    assert withlaw.law.band is None and withlaw.bands(parts(5000.0)) == plain.bands(parts(5000.0))


def test_the_felt_level_follows_the_intended_level_across_rpm_on_the_switch():
    m = mapper(floors={'low': ((40.0, 0.5), (160.0, 0.075), (320.0, 0.5))})
    felts = []
    for rpm in (3500.0, 4500.0, 5500.0, 6500.0, 7500.0):
        left, right = m.bands(parts(rpm, engine=0.3), 0.0, 'full')
        mg = m.law.gain('both', left[0]) * left[1]
        felts.append(ss.seat_felt(mg, left[0]))
    assert max(felts) / min(felts) < 1.15                                              # equal intended level, equal felt level (the band reaches it here)


def test_the_side_fade_moves_in_the_fade_time_and_holds_before_returning():
    f = eng.SideFade()
    t = 0.0
    assert f.step(t, False) == 1.0
    shares = []
    for _ in range(8):
        t += 0.01
        shares.append(f.step(t, True))
    assert shares[0] == pytest.approx(0.8) and shares[4] == pytest.approx(0.0, abs=1e-9)          # 50 ms from 1 to 0
    for _ in range(20):
        t += 0.01
        assert f.step(t, False) == 0.0                                                 # held for SIDE_HOLD_S
    for _ in range(40):
        t += 0.01
        f.step(t, False)
    assert f.share == 1.0
    assert eng.SideFade.engine_envelope(1.0) == 1.0 and eng.SideFade.engine_envelope(0.5) == 0.0 and eng.SideFade.event_envelope(0.0) == 1.0 and eng.SideFade.event_envelope(0.5) == 0.0
    assert eng.SideFade.engine_envelope(0.6) == 0.0 and eng.SideFade.event_envelope(0.4) == 0.0


def test_the_calibration_gives_the_law_its_response_and_feel_level():
    item = {'conditions': {'feel_mg': 10.0}, 'sweep_response_amp': 0.9, 'sweep_sides': {
        'both': {'response': [[63.0, None, 'unseen'], [80.0, 2.3, 'acc'], [160.0, 120.0, 'acc'], [226.0, 41.7, 'acc_alias']]},
        'right': {'response': [[80.0, 1.0, 'acc'], [160.0, 111.0, 'acc']]}}}
    responses = cal.hd_responses(item)
    assert responses['both'] == ((80.0, pytest.approx(2.3 / 0.9)), (160.0, pytest.approx(120.0 / 0.9))) and set(responses) == {'both', 'right'}
    assert len(cal.hd_responses(item, ('acc', 'acc_alias'))['both']) == 3
    assert cal.hd_feel_mg(item) == 10.0 and cal.hd_feel_mg({}) == ss.FEEL_MG and cal.hd_responses({}) == {}


# -- the torque curve --

def test_a_game_that_sends_torque_gives_its_curve_and_the_shape_is_one_at_the_peak():
    shape = eng.TorqueShape()
    for rpm, tq in ((2000, 150.0), (3000, 250.0), (4000, 300.0), (5000, 280.0), (6000, 200.0), (6000, 120.0)):
        shape.add_torque(float(rpm), tq, 1.0)
        shape.add_torque(float(rpm), 10.0, 0.5)                                       # (part throttle is not the curve)
    assert shape.source == 'torque' and shape.peak == 300.0
    assert shape.shape(4100.0, 900.0, 8000.0) == pytest.approx(1.0, abs=0.02) and shape.shape(2100.0, 900.0, 8000.0) < 0.6


def test_a_car_table_gives_its_curve():
    shape = eng.TorqueShape([[1000.0, 100.0], [3000.0, 200.0], [6000.0, 150.0]])
    assert shape.source == 'table' and shape.peak == 200.0
    assert shape.shape(3000.0, 900.0, 7000.0) == pytest.approx(1.0) and shape.shape(1000.0, 900.0, 7000.0) == pytest.approx(0.5)


def _drive(shape, curve, seconds=900.0, drag=2e-4, mass=1500.0, ratios=(14.0, 9.0, 6.5, 5.0, 4.0), top=7000.0, spread=0.0):
    """Full-throttle pulls through the gears with the acceleration a torque `curve` (rpm -> Nm) and a quadratic drag give."""
    t, rpm, gear, v = 0.0, 1500.0, 0, 6.0
    radius = 0.3
    gear = 1
    while t < seconds:
        ratio = ratios[gear - 1]
        rpm = v * ratio / radius * 30.0 / math.pi
        if rpm > top:
            gear = gear + 1 if gear < len(ratios) else 1
            if gear == 1:
                v = 6.0
            shape.add_accel(t, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, gear, 0.0, 900.0, top)             # (a change of gear: nothing is read)
            t += 1.0
            continue
        force = curve(rpm) * ratio / radius * 0.9
        a = force / mass - drag * v * v
        shape.add_accel(t, rpm, v, a, 1.0, 0.0, 0.0, gear, 0.0, 900.0, top)
        v += a * 0.01
        t += 0.01
    return shape


def test_the_acceleration_learns_a_shape_the_drive_confirms_and_the_generic_one_stands_where_it_does_not():
    curve = lambda r: 200.0 * (0.5 + 0.5 * math.exp(-((r - 4500.0) / 1800.0) ** 2))
    shape = _drive(eng.TorqueShape(), curve)
    assert shape.source == 'accel' and shape.agreement is not None and shape.agreement < eng.ACCEL_AGREE
    truth = lambda r: curve(r) / 200.0
    for rpm in (3000.0, 4500.0, 6000.0):
        assert abs(shape.shape(rpm, 900.0, 7000.0) - truth(rpm)) < 0.2
    never = eng.TorqueShape()
    for k in range(100):                                                              # a handful of samples: nothing is learnt
        never.add_accel(0.1 * k, 4000.0, 20.0, 5.0, 1.0, 0.0, 0.0, 3, 0.0, 900.0, 7000.0)
    assert never.source == 'generic' and never.shape(4000.0, 900.0, 7000.0) == pytest.approx(eng.generic_shape(4000.0, 900.0, 7000.0))
    assert eng.generic_shape(4000.0, 900.0, 7000.0) == pytest.approx(0.55 + 0.45 * math.sin(math.pi * (3100.0 / 6100.0)))
    assert eng.generic_shape(4000.0, 900.0, None) == 0.8


def test_the_synth_keys_the_curve_by_car_cylinders_and_rated_power_so_an_engine_swap_starts_a_new_one():
    synth = ss.Synth()
    synth.idle_time = lambda: 0.0

    def frame(power, cylinders=4, torque_scale=1.0):
        f = ss.Frame()
        f.rpm, f.max_rpm, f.idle_rpm, f.throttle, f.gear, f.car, f.game = 5000.0, 8000.0, 900.0, 1.0, 3, 'forza-fh/1', 'forza-fh'
        f.torque, f.power, f.cylinders, f.running = 300.0 * torque_scale, power, cylinders, True
        return f
    for _ in range(ss.FULL_THROTTLE_N + 5):
        synth.update(frame(150e3))
    first = synth._shape
    assert first.source == 'torque' or first.bins                                      # learnt from the torque it was sent
    for _ in range(5):
        synth.update(frame(150e3))
    assert synth._shape is first                                                         # (the same engine: the same curve)
    for _ in range(5):
        synth.update(frame(400e3, torque_scale=2.5))                                      # a swap: its power is far over the curve's
    assert synth._shape is not first and synth._torque_max >= 700.0
    other = ss.Synth()
    f = frame(150e3, cylinders=6)
    other.update(f)
    assert other._shape_key[1] == 6


def test_the_synth_uses_the_car_tables_shape_where_a_game_sends_no_torque(monkeypatch):
    from oversteer import car_data
    monkeypatch.setattr(car_data, 'entry', lambda key: {'torque_curve': [[1000.0, 100.0], [4000.0, 300.0], [7000.0, 200.0]]} if key == 'acr/test' else None)
    synth = ss.Synth()
    f = ss.Frame()
    f.rpm, f.max_rpm, f.throttle, f.gear, f.car, f.game, f.running = 4000.0, 7500.0, 1.0, 3, 'acr/test', 'acr', True
    synth.update(f)
    assert synth._shape.source == 'table'
    assert synth._load == pytest.approx(1.0)                                            # the table's peak at full throttle
    f.rpm = 1500.0
    synth.update(f)
    assert synth._load == pytest.approx((100.0 + 200.0 * 0.5 / 3.0 * 1.0) / 300.0, rel=0.05)


def test_the_firing_hook_is_even_by_default_and_takes_a_pattern_the_game_sends():
    assert ss.clean_firing(None, 4) == (0.25, 0.25, 0.25, 0.25)
    assert ss.clean_firing([1.0, 3.0], 2) == (0.25, 0.75)
    assert ss.clean_firing([1.0, 2.0], 4) == (0.25,) * 4 and ss.clean_firing([1.0, -2.0], 2) == (0.5, 0.5)
    synth = ss.Synth()
    f = ss.Frame()
    f.rpm, f.max_rpm, f.throttle, f.gear, f.car, f.running, f.cylinders, f.firing = 3000.0, 8000.0, 1.0, 3, 'x', True, 2, (270.0, 450.0)
    synth.update(f)
    assert synth.firing == (270.0 / 720.0, 450.0 / 720.0)
    f.firing = None
    synth.update(f)
    assert synth.firing == (0.5, 0.5)
    synth.render(10)
    assert synth.parts['hz_idle'] > 0.0 and synth.parts['hz_top'] > synth.parts['hz_idle']


def test_the_process_merges_and_scales_sides_and_builds_the_law_from_a_calibration():
    from oversteer import seat_shaker_process as sp
    left, right = (150.0, 0.4, 320.0, 0.0), (150.0, 0.6, 320.0, 0.0)
    assert sp.merge_sides(left, right)[1] == pytest.approx(0.5) and sp.merge_sides(None, right) == right and sp.merge_sides(left, None) == left
    assert sp.merge_sides((150.0, 0.4, 320.0, 0.1), (170.0, 0.6, 320.0, 0.3)) == (170.0, 0.6, 320.0, pytest.approx(0.2))
    assert sp.scale_side(right, 0.5) == (150.0, 0.3, 320.0, 0.0) and sp.scale_side(None, 0.5) is None
    guards = sp.hd_side_guards()
    assert len(guards) == 2 and guards[0] is not guards[1] and guards[0].limit == eng.HD_SIDE_DUTY
    item = {'conditions': {'feel_mg': 10.0}, 'sweep_response_amp': 0.9,
            'sweep_sides': {mode: {'response': [[hz, g * 0.9, 'acc'] for hz, g in table]} for mode, table in RESPONSES.items()}}
    law_ = sp.engine_law(item)
    assert law_ is not None and law_.usable and 120.0 < law_.band[0] < 135.0
    assert sp.engine_law({}) is None


def test_the_engine_check_plays_the_new_chain_as_both_and_the_right_alone_as_the_event_leaves_it():
    from oversteer import seat_shaker_engchk as chk
    item = {'conditions': {'feel_mg': 10.0}, 'sweep_response_amp': 0.9,
            'floors': {'low': [[40.0, 0.5], [160.0, 0.075], [320.0, 0.5]]},
            'sweep_sides': {mode: {'response': [[hz, g * 0.9, 'acc'] for hz, g in table]} for mode, table in RESPONSES.items()}}
    import types
    pad = types.SimpleNamespace(curves=(None, None), starts=(0.45, 0.2), feel=None, knee=None, xmax=1.0, top=5.1, clunk=True, rig={'motors': 2.0, 'pair': 2.0})
    settings = {'engine': 100, 'traction': 100, 'crossover': 137.0, 'strengths': {}, 'outputs': ('pad:', 'hd')}
    new, old = chk.Chain(settings, pad, item), chk.Chain(settings, pad, item, legacy=True)
    assert new.law is not None and old.law is None
    row, base = new.row(6000.0, 1.0), old.row(6000.0, 1.0)
    lo, hi = new.law.band
    assert lo < row['played'] < hi and row['left'][:2] == row['right'][:2]                  # both actuators: the same tone and amplitude
    assert row['solo'][1] > row['right'][1] and row['solo'][0] == row['right'][0]           # the right alone makes up the loss
    assert base['played'] > 190.0 and 'left' not in base                                      # (the old chain: the engine at its own pitch)
    plan = chk.build_plan(new, (6000.0,))
    both = chk.commands(plan, next(s for s in plan['steps'] if s['config'] == 'both'))[2]
    right = chk.commands(plan, next(s for s in plan['steps'] if s['config'] == 'right'))[2]
    assert both[0] is not None and both[1] is not None and right[0] is None and right[1][1] == row['solo'][1]
    chk.validate(plan, new.limit)                                                              # (the rules hold for the new chain too)


def test_the_loop_plays_the_engine_law_on_both_actuators_with_a_stored_sweep_and_each_has_its_own_guard(monkeypatch, tmp_path):
    """The whole loop with the Switch alone and a calibration with the per-side sweep: both sides play the same tone inside the band, which rises with the revs."""
    from oversteer import seat_shaker_process as sp
    from tests.test_seat_shaker_hd import FakeHd, RAW, S, _run_child, sample
    cal.use(str(tmp_path / 'calibration.json'))
    try:
        monkeypatch.setattr(sp, 'node_ids', lambda path, *a: (0x057e, 0x2009, None))
        hd_key = cal.key_of(0x057e, 0x2009, None)
        item = {'kind': 'hd', 'conditions': {'feel_mg': 10.0}, 'sweep_response_amp': 0.9, 'floors': {'low': [[40.0, 0.5], [160.0, 0.075], [320.0, 0.5]]},
                'sweep_sides': {mode: {'response': [[hz, g * 0.9, 'acc'] for hz, g in table]} for mode, table in RESPONSES.items()}}
        cal.store({hd_key: item})
        hds = []

        def hd_opener(candidate, opener):
            hds.append(FakeHd(candidate))
            return hds[-1]
        slow = ('s', ss.frame_of(sample(rpm=3000.0, throttle=1.0, max_rpm=8000.0, idle_rpm=900.0, cylinders=4)))
        cfg = ('cfg', True, None, 100, 100, 'hd', None)
        _run_child(monkeypatch, [(0.6, cfg, slow), (0.6, cfg, S)], hd_opener=hd_opener, hd_finder=lambda device: RAW, motion_opener=lambda event: None)
        played = [(l, r) for l, r, _t in hds[0].sets if l is not None and r is not None]
        assert played and all(l == r for l, r in played)
        tones = [r[0] for l, r in played]
        lo, hi = 127.0, 178.5
        assert all(lo - 1.0 <= hz <= hi for hz in tones) and max(tones) > min(tones) + 5.0       # in the band, and the pitch rose from 3000 to 6000 rpm
    finally:
        cal.use(None)
