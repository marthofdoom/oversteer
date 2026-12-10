"""The Switch's engine (oversteer/seat_shaker_engine.py): its pitch law, felt level, split between the actuators and the torque curve, and how
seat_shaker_hd.HdMapper.bands_split and the synth use them."""
import math
import random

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


# a left actuator that is nearly as good as both (a compensated event on it stays under its limit)
NEAR = {'both': BOTH, 'right': RIGHT, 'left': tuple((hz, g * 0.8) for hz, g in BOTH)}


def law(**kw):
    return eng.EngineLaw(RESPONSES, {}, 10.0, **kw)


def parts(rpm, engine=0.3, idle=900.0, top=8500.0, cylinders=4, **more):
    k = cylinders / 120.0
    out = {'hz': rpm * k, 'hz_idle': idle * k, 'hz_top': top * k, 'engine': engine, 'thump': 0.0}
    out.update(more)
    return out


def mapper(responses=None, **kw):
    m = hd.HdMapper(compensate=True, **kw)
    m.law = eng.EngineLaw(responses or RESPONSES, {}, 10.0, slope=4.6)
    m._rand = lambda: 0.1                                                           # (the slide's pulses are on)
    return m


def test_the_band_is_the_target_cut_where_the_right_alone_stops_reaching_the_switchs_share():
    lo, hi = law().band
    assert lo == pytest.approx(eng.TARGET_BAND[0]) and hi == pytest.approx(178.0)         # the target's low end; the high end is the last frequency the sweep read
    cap = lambda hz: 1.0
    strong = tuple((hz, g * 3.0) for hz, g in RIGHT) + ((195.0, 213.2 * 3.0), (240.0, 213.2 * 3.0))
    assert eng.reach_band(strong, cap, 137.0)[1] == pytest.approx(eng.TARGET_BAND[1], rel=0.01)          # a response that reaches: the whole target
    falling = RIGHT + ((195.0, 60.0), (210.0, 30.0))
    assert 178.0 < eng.reach_band(falling, cap, 137.0)[1] < 195.0                        # a response that falls over its peak: the band stops where it no longer reaches
    assert eng.reach_band(RIGHT, lambda hz: 0.001, 137.0) is None                       # an actuator that cannot deliver the level anywhere has no band
    assert eng.reach_band(None, cap, 137.0) is None
    assert eng.reach_ratio(RIGHT, cap, 178.0) == 1.0 and eng.reach_ratio(RIGHT, cap, 127.0) < 0.5    # the weak low end does not reach what the top does
    assert law().reach(178.0) == 1.0 and 0.0 < law().reach(127.0) < 0.5


def test_the_pitch_is_the_engine_orders_own_frequency_in_the_band_with_knees_to_idle_and_redline():
    lo, hi, idle, top = 127.0, 193.0, 30.0, 283.0
    inside = [f for f in range(int(lo * 1.1) + 1, int(hi / 1.1))]
    assert all(eng.pitch_law(f, idle, top, lo, hi) == pytest.approx(f) for f in inside)                  # 1:1 over the identity region
    assert eng.pitch_law(idle, idle, top, lo, hi) == pytest.approx(lo) and eng.pitch_law(top, idle, top, lo, hi) == pytest.approx(hi)   # the idle on lo, the redline on hi
    seen = [eng.pitch_law(f, idle, top, lo, hi) for f in [idle + k * 0.5 for k in range(0, 520)]]
    assert all(b >= a - 1e-9 for a, b in zip(seen, seen[1:])) and min(seen) >= lo - 1e-9 and max(seen) <= hi + 1e-9      # monotonic, within the band
    assert max(abs(b - a) for a, b in zip(seen, seen[1:])) < 1.0                                             # continuous
    a, b = lo * 1.1, hi / 1.1                                                                                  # slope 1 (in log-log) at both joins
    for join, side in ((a, -1.0), (b, 1.0)):
        e = 1e-4
        near = eng.pitch_law(join * math.exp(side * e), idle, top, lo, hi)
        assert math.log(near / join) / (side * e) == pytest.approx(1.0, abs=0.01)
    assert eng.pitch_law(100.0, 0.0, 0.0, lo, hi) == pytest.approx(100.0 if False else lo, abs=1.0)           # (no range: held in the band)
    assert eng.pitch_law(150.0, 100.0, 190.0, lo, hi) == pytest.approx(150.0)                                  # (an engine inside the band needs no knee)


def test_the_engine_order_keeps_the_switchs_pitch_rising_and_is_chosen_once_per_car():
    lo, hi, idle = 127.0, 193.0, 900.0
    fire = lambda cyl, rpm: (idle / 60.0 * cyl / 2.0, rpm / 60.0 * cyl / 2.0)
    assert eng.engine_order(4, *fire(4, 5000.0), lo, hi) == 1.0                              # a four: the firing order (a lower one would leave the Switch's tone flat at the band's low end)
    assert eng.engine_order(4, *fire(4, 7000.0), lo, hi) == 1.0 and eng.engine_order(4, *fire(4, 8500.0), lo, hi) == 1.0
    assert eng.engine_order(6, *fire(6, 7000.0), lo, hi) == 1.0
    assert eng.engine_order(8, *fire(8, 8000.0), lo, hi) == 0.625 and eng.engine_order(12, *fire(12, 9000.0), lo, hi) == 0.5       # (a V8 and a twelve: the highest within the gain of the best 1:1 span)
    assert eng.engine_order(4, 0.0, 0.0, lo, hi) == 1.0
    for cyl, rpm in ((4, 5000.0), (4, 8500.0), (6, 7000.0), (8, 8000.0), (12, 9000.0)):          # whatever the engine, the order's redline reaches PITCH_RISE x the band's low end
        order = eng.engine_order(cyl, *fire(cyl, rpm), lo, hi)
        assert order * fire(cyl, rpm)[1] >= eng.PITCH_RISE * lo or order == 1.0
    top = fire(8, 8000.0)
    assert eng.switch_span(0.25, *top, lo, hi) == 0.0 and eng.switch_span(1.0, *top, lo, hi) > 0.0      # (a low order's whole range is under the band: no 1:1 span there)
    law_ = law()
    first = law_.order_for(4, *fire(4, 8500.0), 'car-a')
    assert first == 1.0 and law_.order_for(8, *fire(8, 5000.0), 'car-a') == first            # (a later, different range does not change it: no change mid-drive)
    played = [law_.played_hz(f, *fire(4, 8000.0)) for f in (fire(4, 3500.0)[1], fire(4, 8000.0)[1])]
    assert played[1] / played[0] >= 1.3                                           # the Switch's tone rises over its working range
    f = [law_.played_hz(h, 30.0, 283.0) for h in (140.0, 150.0, 160.0)]
    assert f[1] / f[0] == pytest.approx(150.0 / 140.0, rel=1e-6) and f[2] / f[1] == pytest.approx(160.0 / 150.0, rel=1e-6)     # pitch proportional to rpm over the identity region


def _car_frame(rpm, max_rpm=8000.0, throttle=1.0, car='x/1', **more):
    f = ss.Frame()
    f.rpm, f.max_rpm, f.idle_rpm, f.throttle, f.gear, f.car, f.game, f.cylinders, f.running = rpm, max_rpm, 900.0, throttle, 3, car, 'x', 4, True
    for k, v in more.items():
        setattr(f, k, v)
    return f


def test_the_order_is_chosen_only_from_a_known_range_and_the_pitch_moves_to_it_never_by_a_step():
    asked = []
    synth = ss.Synth()
    synth.order_hook = lambda cyl, idle, top, car: asked.append((idle, top)) or 0.5
    synth.update(_car_frame(6000.0, max_rpm=None))                                   # (no max_rpm sent, no limit learnt: the range is partial)
    assert asked == [] and synth.order == 1.0 and synth.target['hz'] == pytest.approx(ss.pad_pitch(200.0, 1.0, synth.hz_range[1], switch=True))      # (a Switch beside the pad: the pad's wave stays in its low path even at order 1)
    synth.update(_car_frame(6000.0, max_rpm=8000.0))                                 # (the range becomes known mid-drive: no snap, the pitch moves to the order)
    assert len(asked) == 1 and asked[0][1] == pytest.approx(8000.0 / 30.0) and synth.order == 1.0 and synth._order_to == 0.5
    steps = []
    for _ in range(80):
        before = synth.order
        synth.render(100)
        synth.update(_car_frame(6000.0, max_rpm=None))                               # (ACR sends it in half its packets: latched, the range stays known)
        steps.append(before - synth.order)
    assert synth.order == 0.5 and synth.hz_range[1] == pytest.approx(8000.0 / 30.0) and max(steps) < 0.1 and all(d >= 0.0 for d in steps)
    fresh = ss.Synth()                                                                # a car whose very first update has its range snaps (a game that sends it at once)
    fresh.order_hook = lambda cyl, idle, top, car: 0.5
    fresh.update(_car_frame(6000.0, max_rpm=8000.0))
    assert fresh.order == 0.5
    # the pad plays the true pitch up to its knee and the order compresses what is over it, inside its pass
    assert ss.pad_pitch(60.0, 0.5, 267.0) == 60.0 and ss.pad_pitch(267.0, 0.5, 267.0) == pytest.approx(ss.PAD_PITCH_TOP) and ss.pad_pitch(200.0, 1.0, 267.0) == 200.0 and ss.pad_pitch(267.0, 1.0, 267.0, switch=True) == pytest.approx(ss.PAD_PITCH_TOP) and ss.pad_pitch(60.0, 1.0, 267.0, switch=True) == 60.0
    seen = [ss.pad_pitch(f, 0.5, 267.0) for f in range(10, 400, 5)]
    assert all(b >= a for a, b in zip(seen, seen[1:])) and max(abs(b - a) for a, b in zip(seen, seen[1:])) <= 5.0 + 1e-9
    # a later car is chosen again; the hook closing returns the pitch to 1 by a move (rendered time), not a step
    synth.order_hook = None
    synth.update(_car_frame(6000.0, max_rpm=8000.0))
    assert synth.order == 0.5 and synth._order_to == 1.0                              # (nothing moved yet: no time has passed)
    for _ in range(12):
        synth.render(100)
        synth.update(_car_frame(6000.0, max_rpm=8000.0))
    assert 0.5 < synth.order < 1.0
    for _ in range(60):
        synth.render(100)
        synth.update(_car_frame(6000.0, max_rpm=8000.0))
    assert synth.order == 1.0


def test_the_pad_level_does_not_depend_on_the_order_and_the_switch_gets_what_the_pad_does_not_deliver_as_power():
    m = mapper()
    for order in (1.0, 0.5, 0.25):
        for rpm in (900.0, 2000.0):                                                   # (where the pad plays the true pitch: the level is the crossover's, as it was)
            p = dict(parts(rpm, engine=0.4), order=order, hz_fire=rpm * 4 / 120.0)
            p['hz'] = ss.pad_pitch(p['hz_fire'], order, p['hz_top'])
            low, high = ss.lr_weights(p['hz_fire'], 137.0)
            gain = m.pad_engine_gain(p, 'high', 137.0)
            assert gain * ss.lr_weights(p['hz'], 137.0)[0] >= 0.96 * low * (ss.minor_fade(low) if low < 0.5 else 1.0)         # (the crossover's level, more where the Switch's share of the engine reaches less: the pad covers the rest)
    p = dict(parts(8000.0, engine=0.4), order=0.5, hz_fire=8000.0 * 4 / 120.0)         # a weak tone for the Switch: the pad keeps what it cannot reach as power
    p['hz'] = ss.pad_pitch(p['hz_fire'], 0.5, p['hz_top'])
    tone, _share = m.engine_tone(p, 'high', 137.0)
    m.pad_engine_gain(p, 'high', 137.0)
    assert m.pad_frac == pytest.approx(math.sqrt(max(1.0 - m.law.reach(tone) ** 2, 0.0)), rel=1e-6) or m.pad_frac >= ss.lr_weights(p['hz_fire'], 137.0)[0]
    base = m.bands(p, 0.0, 'high', 137.0)[1]
    m.pad_ratio = 0.0                                                                   # a pad under its floor: the Switch holds the whole share
    off = m.bands(p, 0.0, 'high', 137.0)[1]
    m.pad_ratio = 1.0                                                                   # a pad that delivers what it was asked
    on = m.bands(p, 0.0, 'high', 137.0)[1]
    assert off[1] >= on[1] and off[1] >= base[1] * 0.99


def test_the_limiter_gates_what_is_sent_on_the_switch_and_the_synth_sees_a_pinned_rpm_as_the_limiter():
    m = mapper()
    p = dict(parts(7000.0, engine=0.3), limit_gate=1.0)
    full = m.bands(p, 0.0, 'full')[1][1]
    cut = m.bands(dict(p, limit_gate=ss.LIMIT_GATE), 0.01, 'full')[1][1]
    assert cut == pytest.approx(full * ss.LIMIT_GATE, rel=1e-6)
    synth = ss.Synth()
    synth.idle_time = lambda: now
    for now, rpm in [(0.0, 6000.0), (0.05, 7000.0), (0.1, 7900.0), (0.15, 7990.0), (0.25, 7995.0)]:
        synth.update(_car_frame(rpm, max_rpm=None))
        synth.render(50)
    assert not synth.limiter                                                            # (a peak is not yet the limiter: pinned for LIMIT_PIN_S needed)
    for now in (0.3, 0.35, 0.4):
        synth.update(_car_frame(7998.0, max_rpm=None))
    assert synth.limiter                                                                # (pinned at the highest seen with the throttle open: no limit needed to be learnt)
    synth.update(_car_frame(5000.0, max_rpm=None))
    assert not synth.limiter
    gates = []
    synth.limiter = True
    synth.target.update(engine=0.5, hz=100.0, fire=100.0)
    for _ in range(40):
        synth.render(5)
        gates.append(synth.parts['limit_gate'])
    assert set(gates) == {1.0, ss.LIMIT_GATE}                                           # (it cycles: the sent amplitude pulses)


def test_abs_is_derived_for_fh6_only_from_the_foot_brake_and_one_wheels_slip_reversing_around_the_peak():
    def run(slips, brake=1.0, speed=40.0, step=0.016, wheel=0):
        synth = ss.Synth()
        t = [0.0]
        synth.idle_time = lambda: t[0]
        on = []
        for lock in slips:
            units = [0.0] * 4
            units[wheel] = -lock                                                              # (a braked wheel: negative units)
            t[0] += step
            on.append(synth._abs_derived(brake, speed, units))
        return on
    folded = [1.0, 1.6, 0.8, 1.5, 0.7, 1.7, 0.9, 1.6, 0.8, 1.7, 0.7, 1.5]                   # (the slip's size flips from packet to packet: a cycle folded by the packet rate)
    assert run(folded)[-1] is True and run(folded, wheel=3)[-1] is True                       # (counted per wheel, whichever wheel it is)
    assert not any(run([1.2, 1.25, 1.3, 1.25, 1.35, 1.3, 1.35, 1.3, 1.4, 1.35, 1.4, 1.35]))   # a steady lock: no reversal
    assert not any(run(folded, brake=0.2)) and not any(run(folded, speed=1.0))                # not braking hard, or not moving
    assert not any(run([x * 4.0 for x in folded]))                                             # slipping deep past the peak (over ABS_CEIL): the driver's lock, not ABS
    mean_hidden = ss.Synth()                                                                   # two wheels in opposite phase: the mean is flat, each wheel's cycle is not
    t = [0.0]
    mean_hidden.idle_time = lambda: t[0]
    seen = False
    for x in folded:
        t[0] += 0.016
        seen = mean_hidden._abs_derived(1.0, 40.0, [-x, -(2.5 - x), 0.0, 0.0])
    assert seen

    def drive(game, **more):
        synth = ss.Synth()
        f = _car_frame(3000.0, throttle=0.0)
        f.game = game
        f.brake, f.speed, f.drivetrain = 1.0, 30.0, 'awd'
        for k, v in more.items():
            setattr(f, k, v)
        f.slip_ratio, f.slip_kind = (0.0,) * 4, 'normalised'
        t = [0.0]
        synth.idle_time = lambda: t[0]
        for x in folded * 2:
            t[0] += 0.016
            f.slip_ratio = (-x, 0.0, 0.0, 0.0)
            synth.update(f)
        return synth.target['abs']
    assert drive('forza-fh', abs_active=None) == 0.5                                           # FH6: derived
    assert drive('rbr', abs_active=None) == 0.0 and drive('acr', abs_active=None) == 0.0       # RBR's rally cars have none; ACR sends the flag (a missing one is not derived)
    assert drive('acr', abs_active=True) == 0.5 and drive('forza-fh', abs_active=False) == 0.0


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
    full = law_.wanted_mg(ss.ENGINE_FULL, 160.0)
    cap_mg = eng.ENGINE_SHARE * law_.cap('both', 160.0) * law_.gain('both', 160.0)
    assert full > cap_mg                                                                   # (the engine at full load asks more than the share)
    mg = 0.02 * law_.gain("both", 160.0)                                                 # (a small level: played as asked)
    amp, held = law_.amplitude('both', 160.0, mg, full)
    assert not held and amp * law_.gain('both', 160.0) == pytest.approx(mg, rel=0.03)
    felt = [law_.amplitude('both', 160.0, full * k, full)[0] * law_.gain('both', 160.0) for k in (0.1, 0.25, 0.5, 0.75, 1.0)]
    assert all(b > a * 1.05 for a, b in zip(felt, felt[1:])) and felt[-1] == pytest.approx(cap_mg, rel=1e-6)      # (the engine's load keeps showing at every step, full load arrives at the share, no flat clip)
    low, held_low = law_.amplitude('both', 130.0, law_.wanted_mg(0.4, 130.0), law_.wanted_mg(ss.ENGINE_FULL, 130.0))          # a weak frequency asked for a lot
    assert held_low and low <= eng.ENGINE_SHARE * law_.cap('both', 130.0) + 1e-9
    assert law_.amplitude('both', 160.0, 40.0 * full, full)[0] <= eng.ENGINE_SHARE * law_.cap('both', 160.0) + 1e-9     # (never over the share of the limit the engine keeps for the events)
    assert eng.soft_cap(0.5, 1.0) == (0.5, False)                                      # under the knee: as asked
    a, b = eng.soft_cap(0.8, 1.0), eng.soft_cap(0.8001, 1.0)
    assert abs(a[0] - b[0]) < 2e-4 and a[0] == pytest.approx(0.8)                       # (continuous at the knee)


def test_both_actuators_are_used_where_they_give_more_at_the_body_and_the_right_alone_where_they_do_not():
    assert law().mode_at(150.0) == 'both'
    cancelled = {'both': tuple((hz, g * 0.5) for hz, g in BOTH), 'right': RIGHT, 'left': LEFT}
    assert eng.EngineLaw(cancelled, {}, 10.0, slope=4.6).mode_at(160.0) == 'right'


def _steady(m, p, strength_key='spin', route='full', split=137.0, passes=30, t0=0.0):
    """The last (left, right) after `passes` passes of 10 ms of the frame `p` (the follower and the pulses settled)."""
    out = None
    for k in range(passes):
        out = m.bands(p, t0 + 0.01 * (k + 1), route, split)
    return out


def test_the_engine_is_on_both_actuators_with_the_same_tone_while_no_event_plays():
    m = mapper()
    left, right = m.bands(parts(7000.0), 0.0, 'full')
    assert left == right and left[1] > 0.0
    lo, hi = m.law.band
    assert lo <= left[0] <= hi
    left2, right2 = m.bands(parts(7600.0), 0.02, 'full')
    assert left2[0] > left[0] and left2 == right2                                    # the pitch rose with the revs


def test_a_strong_event_the_left_can_make_up_plays_on_the_left_high_channel_at_the_amplitude_both_gave_and_the_engine_keeps_its_channel():
    m = mapper(NEAR)
    base = m.bands(parts(7000.0), 0.0, 'full')[1]
    event = dict(parts(7000.0), spin=0.5, v_spinning=0.0)
    left, right = _steady(m, event)
    ev = left[2]                                                                       # (the tone a strong event plays: the strongest of the law's response, whatever the engine's tone)
    assert ev == pytest.approx(m._event_hz())
    felt = m._felt(ev, 0.5) * m.law.gain('both', ev)                  # the event's mg at the body (both actuators at its amplitude)
    assert left[2] == ev and right[3] == 0.0                              # on the left's high channel; the right adds nothing (the left reaches it)
    want = min(felt / m.law.gain('left', ev), m.law.cap('left', ev))
    assert left[3] == pytest.approx(min(want, hd.AMP_CEILING - left[1])) and left[3] >= 0.85 * want      # the event plays within the room the engine's felt floor leaves
    assert left[0] == right[0] == base[0]                                              # the engine keeps its tone and its (low) channel
    assert left[1] + left[3] <= hd.AMP_CEILING + 1e-9 and right[1] + right[3] <= hd.AMP_CEILING + 1e-9      # the two channels together stay under the ceiling
    assert left[1] < base[1] and left[1] >= hd.ENGINE_KEEP * base[1] - 1e-9            # the engine yields what the event takes, never under its felt floor


def test_a_strong_event_the_left_cannot_make_up_gets_the_rest_from_the_right_as_power_and_the_felt_level_is_kept():
    m = mapper()                                                                      # the left is about half of both: 2.3 x the event's amplitude is over its ceiling
    event = dict(parts(7000.0), spin=0.8, v_spinning=0.0)
    left, right = _steady(m, event)
    ev = left[2]
    felt = m._felt(ev, 0.8) * m.law.gain('both', ev)
    gl, gr = m.law.gain('left', ev), m.law.gain('right', ev)
    assert left[3] == pytest.approx(min(hd.AMP_CEILING - left[1], m.law.cap('left', ev)))     # the left at its limit, or at the room the engine's felt floor leaves
    assert math.hypot(gl * left[3], gr * right[3]) >= 0.8 * felt                       # and the right the rest: the felt level is near the old chain's (the engine's floor keeps some of the room)
    assert left[1] >= hd.ENGINE_KEEP * m.bands(parts(7000.0), 0.0, 'full')[0][1] - 1e-9 and right[1] > 0.0       # (the engine stays felt on both)
    assert right[2] == ev and left[1] + left[3] <= hd.AMP_CEILING + 1e-9 and right[1] + right[3] <= hd.AMP_CEILING + 1e-9


def test_an_event_starts_at_once_on_its_first_pass_even_where_the_random_gate_would_be_off():
    m = mapper()
    m._rand = lambda: 0.9                                                              # (over the gate's 0.6: a pulse off)
    left, right = m.bands(dict(parts(7000.0), slide=0.5), 0.01, 'full')
    assert left[3] > 0.0 and right[3] > 0.0                                            # the first pulse is on
    left, right = m.bands(dict(parts(7000.0), slide=0.5), 0.02, 'full')
    assert left is None or left[3] == 0.0                                              # (the next ones are the gate's again)


def test_everything_is_continuous_in_the_events_strength_at_the_strong_crossing_and_at_the_events_end():
    steady = []
    for k in range(0, 181):
        strength = 0.005 * k
        m = mapper()
        left, right = _steady(m, dict(parts(7000.0), spin=strength, v_spinning=0.0), passes=40)
        steady.append((strength, left, right))
        for side in (left, right):
            assert side is None or side[1] + side[3] <= hd.AMP_CEILING + 1e-9            # the ceiling holds at every strength
    for (s0, l0, r0), (s1, l1, r1) in zip(steady, steady[1:]):
        for a, b in ((l0, l1), (r0, r1)):
            assert abs(a[1] - b[1]) < 0.15 and abs(a[3] - b[3]) < 0.2, (s0, a, b)      # no step in any channel from one strength to the next (a tone change goes through zero)
    # the end of an event: the engine takes its room back over EVENT_RELEASE_S, not at once, and not as a step
    m = mapper()
    event = dict(parts(7000.0), spin=0.8, v_spinning=0.0)
    left, right = _steady(m, event)
    quiet = parts(7000.0)
    seen, t = [], 0.3
    for k in range(40):
        t += 0.005
        left_now = m.bands(quiet, t, 'full')[0]
        seen.append(left_now[1] if left_now else 0.0)
    assert seen[0] < seen[-1] and all(b >= a - 1e-9 for a, b in zip(seen, seen[1:])) and max(b - a for a, b in zip(seen, seen[1:])) < 0.15


def test_the_high_channel_tone_changes_between_the_weak_and_the_strong_event_through_zero_not_as_a_step(monkeypatch):
    monkeypatch.setattr(eng, 'ENGINE_SHARE', None)                                       # (an engine at the actuators' ceiling: the carrier's case)
    m = mapper()
    tones = []
    for k in range(0, 61):
        left, _right = _steady(m, dict(parts(7000.0), spin=0.25 + 0.005 * k, v_spinning=0.0), passes=3)
        tones.append((left[2], left[3]))
    changes = [(a, b) for a, b in zip(tones, tones[1:]) if abs(a[0] - b[0]) > 1e-6]
    assert changes and all(min(a[1], b[1]) < 0.15 for a, b in changes)                  # (a change of tone happens only near zero amplitude)


def test_the_high_channel_tone_changes_with_the_tread_carrier_through_zero_with_a_crossfade_not_a_step():
    jumps = 0                                                                          # (a fine sweep of the tyre speed over the crossing between the tone and its octave, and over the octave fold)
    for speeds in ([9.0 + 0.01 * k for k in range(0, 150)], [18.5 + 0.02 * k for k in range(0, 100)]):
        seen = []
        for v in speeds:
            left, _right = _steady(mapper(), dict(parts(7000.0), spin=0.8, v_spinning=v), passes=40)
            seen.append((left[2], left[3]))
        for (h0, a0), (h1, a1) in zip(seen, seen[1:]):
            assert abs(a1 - a0) < 0.12, (h0, a0, h1, a1)                                 # no step in the amplitude from one tyre speed to the next
            if abs(h1 / h0 - 1.0) > 0.2:
                jumps += 1
                assert min(a0, a1) < 0.12                                                # a jump of tone happens only at the foot of a dip through zero
    assert jumps == 2                                                                    # (the sweep does cross both)


def test_a_weak_event_plays_on_the_high_channel_of_both_actuators_and_leaves_the_engine_its_tone():
    m = mapper()
    base = m.bands(parts(7000.0), 0.0, 'full')[1]
    weak = dict(parts(7000.0), road=0.1)
    left, right = _steady(m, weak, passes=10)
    assert left[0] == base[0] == right[0] and left[2:] == right[2:] and left[1] + left[3] <= hd.AMP_CEILING + 1e-9


def test_beside_a_pad_the_switchs_share_follows_its_reach_and_the_pad_keeps_the_rest():
    m = mapper()
    p = parts(3700.0, engine=0.4)
    tone, share = m.engine_tone(p, 'high', 137.0)
    lr = ss.lr_weights(p['hz'], 137.0)[1]
    assert share == pytest.approx(min(lr, m.law.reach(tone))) and share < lr              # the Switch cannot deliver the crossover's share at this weak tone
    gain = m.pad_engine_gain(p, 'high', 137.0)
    assert gain is not None and m.pad_frac == pytest.approx(max(ss.lr_weights(p['hz'], 137.0)[0], math.sqrt(1.0 - m.law.reach(tone) ** 2)))     # the pad keeps what the Switch cannot reach, as power
    top = parts(7600.0, engine=0.4)
    assert m.engine_tone(top, 'high', 137.0)[1] == pytest.approx(ss.lr_weights(top['hz'], 137.0)[1])      # where it reaches, the crossover's
    assert m.pad_engine_gain(p, 'full', 137.0) is None and m.engine_tone(p, 'full', 137.0)[1] == 1.0


def test_the_engine_on_the_right_alone_keeps_its_amplitude_under_the_rights_limit():
    limits = {'both': ((100.0, 1.0), (200.0, 1.0)), 'right': ((100.0, 1.0), (200.0, 1.0)), 'left': ((100.0, 1.0), (200.0, 1.0))}
    m = hd.HdMapper(compensate=True)
    m.law = eng.EngineLaw(NEAR, limits, 10.0, slope=4.6)
    m.left_pin = 0.0                                                                   # (the engine check's right alone)
    left, right = m.bands(parts(7000.0, engine=0.9), 0.01, 'full')
    assert left is None or left[1] == 0.0
    assert m.law.usable and right[1] <= 1.0 + 1e-9 and right[1] > 0.0


def test_the_legacy_chains_two_channels_together_stay_under_the_ceiling():
    plain = hd.HdMapper(compensate=True)
    plain._rand = lambda: 0.1
    for strength in (0.1, 0.3, 0.6, 0.9):
        left, right = plain.bands(dict(parts(5000.0, engine=0.9), spin=strength), 0.01, 'full')
        assert left[1] + left[3] <= hd.AMP_CEILING + 1e-9


def test_without_a_usable_law_bands_are_the_old_ones():
    plain = hd.HdMapper(compensate=True)
    withlaw = hd.HdMapper(compensate=True)
    withlaw.law = eng.EngineLaw({'both': ((50.0, 0.001), (178.0, 0.002))}, {}, 10.0)               # (a response that never reaches the level: no band)
    assert withlaw.law.band is None and withlaw.bands(parts(5000.0)) == plain.bands(parts(5000.0))


def test_the_felt_level_follows_the_intended_level_across_rpm_on_the_switch():
    m = mapper(floors={'low': ((40.0, 0.5), (160.0, 0.075), (320.0, 0.5))})
    felts = []
    for rpm in (6300.0, 7000.0, 7600.0, 8000.0):
        left, right = m.bands(parts(rpm, engine=0.3), 0.0, 'full')
        mg = m.law.gain('both', left[0]) * left[1]
        felts.append(ss.seat_felt(mg, left[0]))
    assert max(felts) / min(felts) < 1.15                                              # equal intended level, equal felt level (the band reaches it here)


def test_the_peak_follower_attacks_at_once_and_releases_over_its_time():
    f = eng.PeakFollower()
    f.step(0.0, 0.9)
    rise = [f.step(0.005 * k, 0.9) for k in range(1, 11)]
    assert all(b >= a for a, b in zip(rise, rise[1:])) and rise[2] == pytest.approx(0.9 * (1.0 - math.exp(-0.015 / eng.EVENT_ATTACK_S)), rel=0.02) and rise[-1] < 0.9      # a rise over EVENT_ATTACK_S, not a step
    assert eng.PeakFollower(attack=0.0).step(0.0, 0.8) == 0.8                          # (attack 0: instant)
    for k in range(1, 40):
        f.step(0.05 + 0.005 * k, 0.9)
    top = f.step(0.3, 0.9)
    seen = [f.step(0.3 + 0.005 * k, 0.0) for k in range(1, 41)]
    assert all(b <= a for a, b in zip(seen, seen[1:])) and seen[9] == pytest.approx(top * math.exp(-1.0), rel=0.02)       # 50 ms: down to 1 / e
    assert f.step(1.0, 0.2) == pytest.approx(0.2, abs=1e-3)                            # (gone: the new level)


def test_the_calibration_gives_the_law_its_response_and_feel_level():
    item = {'conditions': {'feel_mg': 10.0}, 'sweep_response_amp': 0.9, 'sweep_sides': {
        'both': {'response': [[63.0, None, 'unseen'], [80.0, 2.3, 'acc'], [160.0, 120.0, 'acc'], [226.0, 41.7, 'acc_alias']]},
        'right': {'response': [[80.0, 1.0, 'acc'], [160.0, 111.0, 'acc']]}}}
    responses = cal.hd_responses(item, alias_tol=None)
    assert responses['both'] == ((80.0, pytest.approx(2.3 / 0.9)), (160.0, pytest.approx(120.0 / 0.9))) and set(responses) == {'both', 'right'}
    assert len(cal.hd_responses(item, ('acc', 'acc_alias'))['both']) == 3
    assert cal.hd_feel_mg(item) == 10.0 and cal.hd_feel_mg({}) == ss.FEEL_MG and cal.hd_responses({}) == {}


def test_alias_rows_over_the_phones_nyquist_join_the_response_while_they_continue_the_true_ones_and_are_flagged():
    rows = [[113.0, 7.3, 'acc'], [126.0, 16.5, 'acc'], [144.0, 61.4, 'acc'], [160.0, 119.6, 'acc'], [178.0, 248.5, 'acc'],
            [226.0, 41.7, 'acc_alias'], [252.0, 24.2, 'acc_alias'], [287.0, 21.3, 'acc_alias'], [320.0, 13.7, 'acc_alias']]
    item = {'sweep_response_amp': 0.9, 'sweep_sides': {'both': {'response': rows}}}
    responses, aliased = cal.hd_responses_flagged(item)
    assert aliased['both'] == [226.0, 252.0] and responses['both'][-1][0] == 252.0     # 287 is over ALIAS_REACH of 178: not taken
    assert cal.hd_responses(item)['both'][-1][0] == 252.0
    assert cal.hd_responses(item, alias_tol=None)['both'][-1][0] == 178.0               # (none where switched off)
    jump = [r[:] for r in rows]
    jump[5][1] = 50000.0                                                                # an alias row that does not continue the response (a jump up): not used
    assert cal.hd_responses_flagged({'sweep_response_amp': 0.9, 'sweep_sides': {'both': {'response': jump}}})[1]['both'] == []
    assert cal.hd_responses(item, ('acc', 'acc_alias'))['both'][-1][0] == 320.0         # (all of them for an estimate)


def test_a_response_that_cannot_support_the_top_stops_at_the_last_supported_frequency_and_says_so(caplog):
    import logging
    from oversteer import seat_shaker_process as sp
    rows = {mode: {'response': [[hz, g * 0.9, 'acc'] for hz, g in table] + [[195.0, 0.9 * 60.0, 'acc'], [210.0, 0.9 * 30.0, 'acc']]} for mode, table in RESPONSES.items()}
    item = {'conditions': {'feel_mg': 10.0}, 'sweep_response_amp': 0.9, 'sweep_sides': rows}
    with caplog.at_level(logging.INFO):
        law_ = sp.engine_law(item, log=logging.getLogger('t'))
    assert law_.band[1] < eng.TARGET_BAND[1] * 0.99 and any('band stops at' in r.message for r in caplog.records)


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


def test_the_acceleration_learner_ships_disabled(monkeypatch):
    shape = eng.TorqueShape()
    assert eng.ACCEL_LEARN is False
    _drive(shape, lambda r: 200.0, seconds=200.0)
    assert shape.source == 'generic' and shape.shape(3000.0, 900.0, 7000.0) == pytest.approx(eng.generic_shape(3000.0, 900.0, 7000.0))


def test_the_acceleration_learns_a_shape_the_drive_confirms_and_the_generic_one_stands_where_it_does_not(monkeypatch):
    monkeypatch.setattr(eng, 'ACCEL_LEARN', True)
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

    def frame(power, cylinders=4, torque_scale=1.0, rpm=5000.0):
        f = ss.Frame()
        f.rpm, f.max_rpm, f.idle_rpm, f.throttle, f.gear, f.car, f.game = rpm, 8000.0, 900.0, 1.0, 3, 'forza-fh/1', 'forza-fh'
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
    weaker = ss.Synth()                                                                  # a swap to a weaker engine: a whole window of full throttle under the rating
    weaker.idle_time = lambda: 0.0
    for _ in range(ss.FULL_THROTTLE_N + 5):
        weaker.update(frame(300e3, torque_scale=2.0, rpm=7000.0))
    strong, strong_key = weaker._shape, weaker._shape_key
    for _ in range(int(2.2 * ss.POWER_WINDOW_S * ss.RATE)):
        weaker._clock += 1.0 / ss.RATE
        weaker.update(frame(100e3, rpm=7000.0))
    assert weaker._shape is not strong and weaker._shape_key[2] < strong_key[2]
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
    assert sp.hd_side_guards(False) is None                                            # (the old chain has no guard on the Switch, as before the law)
    assert sp.side_level((150.0, 0.3, 320.0, 0.4)) == pytest.approx(0.5) and sp.side_level(None) == 0.0
    hot = ss.DutyGuard(limit=0.1)
    for _ in range(4000):
        hot.account(1.0, 1.0, 0.05)
    held = sp.clamp_side(hot, (150.0, 0.6, 320.0, 0.8))
    assert sp.side_level(held) == pytest.approx(hot.ceiling()) and held[1] / held[3] == pytest.approx(0.75)         # both bands scaled alike, to the ceiling
    assert sp.clamp_side(ss.DutyGuard(), (150.0, 0.6, 320.0, 0.0)) == (150.0, 0.6, 320.0, 0.0) and sp.clamp_side(hot, None) is None
    heat = hot.heat
    sp.clamp_side(hot, (150.0, 0.6, 320.0, 0.8))
    assert hot.heat == heat                                                            # (clamping accounts nothing: what is sent is accounted)
    assert ss.EVENT_ANCHOR_HZ == ss.PAD_EVENT_HZ                                       # (the events' anchor is the constant reference the engine law levels in: an event keeps its proportion at every rpm)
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
    row, base = new.row(8400.0, 1.0), old.row(8400.0, 1.0)
    lo, hi = new.law.band
    assert lo < row['played'] <= hi * 1.01 and row['left'][:2] == row['right'][:2]                  # both actuators: the same tone and amplitude
    assert row['solo'][1] > row['right'][1] and row['solo'][0] == row['right'][0]           # the right alone makes up the loss
    assert base['played'] > 190.0 and 'left' not in base                                      # (the old chain: the engine at its own pitch)
    plan = chk.build_plan(new, (8400.0,))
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


def test_a_weak_event_takes_only_the_room_the_engine_leaves_and_never_mutes_it():
    m = mapper()
    engine = parts(7000.0, engine=0.9)
    base = m.bands(engine, 0.0, 'full')[1]
    for strength in (0.05, 0.12, 0.25):                                              # slides and road: under STRONG
        for kind in ('slide', 'road'):
            m = mapper()
            m._rand = lambda: 0.1
            left, right = _steady(m, dict(engine, **{kind: strength}), passes=30)
            for side in (left, right):
                give = hd.CARRIER_YIELD if side[2] != hd.RESONANCE[1] else hd.WEAK_YIELD         # (a carrier takes room to reach its floor and CARRIER_FELT of the event's felt level)
                assert (1.0 - give) * base[1] - 1e-9 <= side[1] <= base[1] + 1e-9      # the engine gives up at most WEAK_YIELD of itself to a weak event (CARRIER_YIELD to its carrier)
                assert side[1] + side[3] <= hd.AMP_CEILING + 1e-9                     # and the event plays in what room it leaves
                assert side[3] > 0.0 or base[1] < 0.5                                   # (never silent where the engine is at its cap: it makes the room)
    m = mapper()
    m._rand = lambda: 0.1
    left, right = _steady(m, dict(engine, spin=0.9, v_spinning=0.0), passes=60)       # a strong one takes over by its strength, the engine keeps its felt floor
    assert left[1] >= hd.ENGINE_KEEP * base[1] - 1e-9 and right[1] >= hd.ENGINE_KEEP * base[1] - 1e-9 and left[3] > 0.0


def test_the_engine_gives_way_to_an_event_over_a_few_passes_and_the_event_plays_from_its_first_pass():
    m = mapper()
    m._rand = lambda: 0.1
    engine = parts(7000.0, engine=0.9)
    base = m.bands(engine, 0.0, 'full')[1][1]
    seen = []
    for k in range(1, 16):
        left, _right = m.bands(dict(engine, spin=0.9, v_spinning=0.0), 0.005 * k, 'full')
        seen.append((left[1], left[3]))
    assert seen[0][1] > 0.0                                                            # the event is there on its first pass (with the room that is)
    lows = [a for a, _ in seen]
    assert lows[0] >= base * 0.8 and all(b <= a + 1e-9 for a, b in zip(lows, lows[1:])) and lows[-1] < lows[0]      # the engine's yield attacks over a few passes, not in one packet
    highs = [b for _, b in seen]
    assert all(b >= a - 1e-9 for a, b in zip(highs, highs[1:]))                       # and the event grows into the room


def test_an_events_first_pulse_is_whole_even_just_over_the_floor():
    m = mapper()
    m._rand = lambda: 0.9
    first = m.bands(dict(parts(7000.0), slide=hd.FLOOR * 1.05), 0.0, 'full')
    assert first[0] is not None and first[0][3] > 0.0                                  # (not zeroed by the ramp that is for strength crossing the floor mid-event)


def test_the_engine_keeps_its_floor_when_its_own_want_falls_faster_than_the_yield_releases():
    m = mapper()
    m._rand = lambda: 0.1
    event = dict(spin=0.9, v_spinning=0.0)
    for k in range(1, 60):
        m.bands(dict(parts(7000.0, engine=0.9), **event), 0.005 * k, 'full')
    low = m.bands(dict(parts(7000.0, engine=0.3), **event), 0.005 * 61, 'full')[0]
    alone = mapper().bands(parts(7000.0, engine=0.3), 0.0, 'full')[0]
    assert low[1] >= hd.ENGINE_KEEP * alone[1] - 1e-9


def test_the_pad_pitch_glides_with_the_order_move_and_does_not_step_when_it_starts():
    fire, top = 250.0, 267.0
    seen = [ss.pad_pitch(fire, o, top, goal=0.5) for o in (1.0, 0.999, 0.95, 0.9, 0.8, 0.7, 0.6, 0.5)]
    assert seen[0] == fire and abs(seen[1] - seen[0]) < 0.5                                # (no step when the move starts)
    assert all(b <= a for a, b in zip(seen, seen[1:])) and seen[-1] == pytest.approx(ss.pad_pitch(fire, 0.5, top))
    back = [ss.pad_pitch(fire, o, top, goal=0.5) for o in (0.5, 0.7, 0.9, 1.0)]            # (and back to the true pitch the same way, when the Switch closes)
    assert all(b >= a for a, b in zip(back, back[1:])) and back[-1] == fire


def test_the_pinned_rpm_limiter_is_used_only_where_no_limit_is_known():
    synth = ss.Synth()
    t = [0.0]
    synth.idle_time = lambda: t[0]
    for rpm in (6000.0, 7000.0, 7990.0, 7995.0):
        t[0] += 0.05
        synth.update(_car_frame(rpm, max_rpm=8000.0))
    for _ in range(6):
        t[0] += 0.05
        synth.update(_car_frame(7990.0 - 20.0 * _, max_rpm=8000.0))
    assert synth._max_sent == 8000.0 and synth.limiter                                     # (the game's limit: 0.985 x it, the throttle open)
    synth = ss.Synth()
    synth.idle_time = lambda: t[0]
    synth.update(_car_frame(8000.0, max_rpm=None))
    for _ in range(6):                                                                      # a learnt limit (RBR) turns the pinned guess off: the learnt one decides
        t[0] += 0.05
        synth._limit = 9000.0
        synth.update(_car_frame(7990.0, max_rpm=None))
    assert synth._limit == 9000.0 and not synth.limiter                                     # (pinned at 7990 is not the limiter where the limit is 9000)


def test_the_pad_reports_the_engines_share_of_its_drive_for_the_limiters_gate_and_events_play_through_the_cut():
    synth = ss.Synth()
    synth.update(_car_frame(5000.0))
    xo = ss.ErmMapper()
    ss.pad_feed(synth, xo, 64, 137.0, 'low')
    assert synth.pad_engine_share > 0.99                                                   # (an engine alone: the gate cuts all of it)
    f = _car_frame(5000.0)
    f.speed, f.drivetrain, f.slip_ratio, f.slip_kind = 30.0, 'awd', (1.5,) * 4, 'normalised'
    for _ in range(20):
        synth.update(f)
        ss.pad_feed(synth, xo, 64, 137.0, 'low')
    assert synth.pad_engine_share < 0.99                                                   # a wheelspin in the drive: the cut takes only the engine's share of it


_MEASURED = {'low': ((40.0, 0.5), (100.0, 0.5), (137.0, 0.23), (160.0, 0.085), (200.0, 0.2), (320.0, 0.5)), 'high': ((320.0, 0.5), (400.0, 0.5))}      # (a measured band: best felt near 160 Hz)


def _packets(frames, onset=()):
    """Run `frames` (parts per 20 ms packet) through a mapper with the measured floors: [(left, right)] and the largest per-packet step of every sent amplitude (the low and the
    high channel of each side), apart from the packets in `onset` (an event's own onsets)."""
    m = mapper()
    m._rand = lambda: 0.1
    m.floors = _MEASURED
    out, steps, prev = [], [], None
    for k, p in enumerate(frames):
        left, right = m.bands(p, 0.02 * (k + 1), 'full')
        amps = [(x[1] if x else 0.0, x[3] if x else 0.0, x[2] if x else 0.0) for x in (left, right)]
        if prev is not None and k not in onset:
            worst = 0.0
            for (lo, hi, hz), (plo, phi, phz) in zip(amps, prev):
                worst = max(worst, abs(lo - plo))
                if phz != hz and phi > 0.0 and hd.RESONANCE[1] in (phz, hz):        # (the handover of the 320 Hz to the carrier or back: equal in felt units, not in amplitude; a carrier's glide is checked)
                    continue
                if phi == 0.0:                                              # (a silent channel starting a tone, the carrier where the 320 Hz was cut under its floor, is an onset)
                    pass
                elif phz == hd.RESONANCE[1] and hi < phi:                    # (the 320 Hz dying away to the carrier takes at least 3 packets, 60 ms: a drop of up to 0.2 a packet; clipped under its floor it is cut)
                    worst = max(worst, 0.0 if hi == 0.0 else max(phi - hi - 0.2, 0.0))
                else:
                    worst = max(worst, abs(hi - phi))
            steps.append((worst, k))
        prev = amps
        out.append((left, right))
    return out, steps


def test_a_weak_event_under_a_capped_engine_starts_and_ends_without_a_step_over_a_packet_but_its_own_onset(monkeypatch):
    monkeypatch.setattr(eng, 'ENGINE_SHARE', None)                                       # (an engine at the actuators' ceiling: the carrier's case)
    frames = [parts(7000.0, engine=1.0, slide=(0.2 if 5 <= k < 15 else 0.0)) for k in range(40)]
    out, steps = _packets(frames, onset={5})
    assert max(s for s, _k in steps) <= 0.05 + 1e-9, max(steps)
    left = out[10][0]
    assert left[3] > 0.0 and left[2] != hd.RESONANCE[1]                                   # (it plays a carrier, not the 320 Hz clipped under its floor)
    assert left[1] >= (1.0 - hd.CARRIER_YIELD) * out[0][0][1] - 1e-6                       # the engine keeps 60 % or more (the carrier's room: its floor is not inside WEAK_YIELD)
    assert out[39][0][3] == 0.0 and out[39][0][1] == pytest.approx(out[0][0][1], rel=0.02)       # (and the tone is gone and the engine back after)


def test_a_weak_event_over_a_slow_engine_sweep_hands_to_its_carrier_without_a_step_and_never_plays_the_320_under_its_floor(monkeypatch):
    monkeypatch.setattr(eng, 'ENGINE_SHARE', None)
    frames = [parts(7000.0, engine=0.2 + 0.004 * k, slide=0.12) for k in range(200)]
    out, steps = _packets(frames, onset={0})
    assert max(s for s, _k in steps) <= 0.05 + 0.004 + 1e-9, max(steps)                       # (a step of the yield and the engine's own 0.004 a packet)
    floor = hd.feel_floor(hd.RESONANCE[1], _MEASURED['high'], 'high')
    for i in (0, 1):
        high = [(o[i][3] if o[i] and o[i][2] == hd.RESONANCE[1] else 0.0) for o in out]
        under = [(a, b) for a, b in zip(high, high[1:]) if 0.0 < b < floor - 1e-9]
        assert all(b <= a + 1e-9 for a, b in under)                                           # (the 320 Hz under its floor is only ever dying away to the carrier, never rising or starting)
    assert any(l[2] != hd.RESONANCE[1] and l[3] > 0.0 for l, _r in out)                  # (it did hand over)


def test_the_carrier_is_held_for_the_event_and_glides_only_when_the_engine_comes_within_a_quarter_octave(monkeypatch):
    monkeypatch.setattr(eng, 'ENGINE_SHARE', None)                                       # (an engine at the actuators' ceiling: the carrier's case)
    frames = [parts(3000.0 + 15.0 * k, engine=1.0, slide=0.2) for k in range(400)]
    out, steps = _packets(frames, onset={0})
    assert max(s for s, _k in steps) <= 0.05 + 1e-9, max(steps)
    hz = [(l[2], l[0]) for l, _r in out if l and l[3] > 0.0]
    assert hz
    for (c0, e0), (c1, e1) in zip(hz, hz[1:]):
        assert abs(math.log2(c1 / c0)) <= hd.CARRIER_GLIDE + 1e-6                           # at most 1/24 octave per packet
        if abs(math.log2(c0 / e1)) >= hd.CARRIER_APART:
            assert c1 == pytest.approx(c0)                                                    # held while the engine is not near
    assert all(abs(math.log2(c / e)) >= hd.CARRIER_APART - 0.03 for c, e in hz)             # and it is never on the engine's tone
    m = mapper()
    m.floors = _MEASURED
    ties = [m._carrier_best(None)]
    assert ties[0] == pytest.approx(hd.RESONANCE[0])                                          # a tie goes to the low resonance, not the scan's edge


def test_a_carrier_over_its_felt_floor_is_given_the_room_for_it():
    m = mapper()
    floor = hd.feel_floor(233.0, m.floors.get('low'), 'low')
    assert m._carrier_room(None, 1.0) == 0.0 and m._carrier_room((hd.RESONANCE[1], 0.6), 1.0) == 0.0       # (no event, or the 320 Hz: WEAK_YIELD alone)
    room = m._carrier_room((233.0, 0.90), 1.0)
    assert room == pytest.approx(min(0.90, floor + hd.CARRIER_FELT * (0.90 - floor)), abs=1e-9) and room > hd.WEAK_YIELD    # (a carrier over the floor needs more than WEAK_YIELD of a full engine)
    assert m._carrier_room((233.0, 0.90), 0.1) == 0.0                                                    # (and none where the engine leaves the room already: a weak engine)


def test_a_weak_event_of_varying_level_steps_the_engine_by_at_most_a_step_but_on_its_activation_pass():
    rng = random.Random(7)
    frames = [parts(7000.0, engine=1.0, slide=(rng.uniform(0.05, 0.25) if 5 <= k < 80 else 0.0)) for k in range(100)]
    m = mapper()
    m._rand = lambda: 0.1
    m.floors = _MEASURED
    prev = None
    for k, p in enumerate(frames):
        left, right = m.bands(p, 0.02 * (k + 1), 'full')
        low = (left[1] if left else 0.0, right[1] if right else 0.0)
        high = (left[3] if left else 0.0, right[3] if right else 0.0)
        if prev is not None and k != 5:
            rise = max(h - ph for h, ph in zip(high, prev[1]))                                  # (the event's own rise this packet: the yield may follow it)
            assert max(abs(a - b) for a, b in zip(low, prev[0])) <= max(hd.WEAK_STEP, rise) + 1e-9, (k, low, prev)
        prev = (low, high)


def _room_every_5_ms(frames_of, calls):
    """The weak room each call of a mapper called every 5 ms, and the event's amplitude (what `_weak_room` and `_weak_ev` hold): [(room, ev)]."""
    m = mapper()
    m._rand = lambda: 0.1
    m.floors = _MEASURED
    out = []
    for j in range(calls):
        m.bands(frames_of(j // 4, j), 0.005 * (j + 1), 'full')
        out.append((m._weak_room[0], m._weak_ev[0]))
    return out


def test_the_weak_yield_steps_per_20_ms_whatever_the_call_rate():
    rng = random.Random(11)
    levels = [rng.uniform(0.05, 0.25) for _ in range(100)]
    scenarios = {
        'random': lambda k, j: parts(7000.0, engine=1.0, slide=(levels[k] if 5 <= k < 80 else 0.0)),
        'drop': lambda k, j: parts(7000.0, engine=1.0, slide=(0.3 if k < 40 else 0.05)),                      # the event's level falls 0.3 to 0.05 mid-event
        'engine step': lambda k, j: parts(7000.0, engine=(0.4 if k < 40 else 1.0), slide=0.15),               # the engine's want steps 0.4 to 1.0 at a constant slide
    }
    for name, frames_of in scenarios.items():
        rec = _room_every_5_ms(frames_of, 400)
        for j in range(32, 400):                                                          # (past the activation packet)
            (room, ev), (room0, ev0) = rec[j], rec[j - 4]
            assert abs(room - room0) <= max(hd.WEAK_STEP, ev - ev0) + 1e-9, (name, j, room, room0)


def test_the_engine_plays_the_left_alone_where_both_partly_cancel_and_both_is_never_weaker_than_a_side():
    both = tuple((hz, g * (0.6 if hz <= 144.0 else 1.0)) for hz, g in BOTH)                  # the seated sweep: the two actuators cancel in part at 113 to 144 Hz
    left = tuple((hz, g * 3.0) if hz <= 144.0 else (hz, g) for hz, g in LEFT)
    responses = {'both': both, 'right': RIGHT, 'left': left}
    law_ = eng.EngineLaw(responses, {}, 10.0)
    assert law_.mode_at(126.0) == 'left' and law_.mode_at(170.0) == 'both'
    for hz in (113.0, 126.0, 144.0, 160.0, 178.0):
        assert law_.best_gain(hz) >= max(law_.gain(m, hz) * law_.cap(m, hz) for m in ('both', 'right', 'left')) - 1e-9
    m = mapper(responses)
    left_out, right_out = m.bands(parts(2000.0, engine=0.9, cylinders=4, hz_fire=126.0, order=1.0), 0.0, 'full')
    assert m.law.mode_at(left_out[0]) == 'left' and left_out[1] > 0.0 and (right_out is None or right_out[1] == 0.0)     # (the engine on the left alone, the right free)


def test_a_strong_event_plays_where_the_switch_delivers_the_most_not_on_a_fixed_160_hz():
    m = mapper()
    assert m._event_hz() == pytest.approx(max((hz for hz, _g in BOTH), key=lambda hz: m.law.best_gain(hz)), rel=0.02)
    assert hd.HdMapper(compensate=True)._event_hz() == hd.RESONANCE[0]                  # (without the law: the fixed resonance)


def test_a_gear_changes_clunk_is_a_pulse_at_the_event_tone_and_not_a_part_of_the_engines_tone():
    m = mapper()
    quiet = m.bands(parts(7000.0, engine=0.4), 0.0, 'full')
    m2 = mapper()
    left, right = m2.bands(parts(7000.0, engine=0.4, thump=0.3), 0.0, 'full')
    assert left[3] > 0.0 and right[3] > 0.0 and left[2] != hd.RESONANCE[1]                  # a pulse on the high channel, at the strong tone
    assert left[2] == pytest.approx(m2._event_hz())                                          # at the event tone, whatever the engine's
    assert left[0] == quiet[0][0] and left[1] <= quiet[0][1] + 1e-9                         # the engine keeps its tone and does not grow with the clunk (it only yields)
    gone = m2.bands(parts(7000.0, engine=0.4), 0.02, 'full')[0]
    assert gone[3] == 0.0                                                                    # (and when the clunk is over the pulse is)


def test_the_engine_is_nearness_to_the_event_tone_smooth_and_a_strong_event_plays_where_it_is_while_the_engine_yields_by_it():
    m = mapper()
    ev = m._event_hz()
    near = [m._event_near(ev * 2.0 ** (x / 100.0), ev) for x in range(-30, 31)]
    assert near[30] == 1.0 and m._event_near(ev * 2.0 ** hd.CARRIER_APART, ev) == pytest.approx(0.0, abs=1e-9) and m._event_near(None, ev) == 0.0
    assert all(abs(a - b) < 0.12 for a, b in zip(near, near[1:]))                       # (smooth, no step)
    event = dict(parts(7000.0, engine=0.5), spin=0.4, v_spinning=0.0)                   # (a strong event, not yet over the engine's whole room)
    amps = {}
    for label, nearness in (('far', 0.0), ('near', 1.0)):
        m = mapper()
        m._event_near = lambda engine_hz, ev_hz, nearness=nearness: nearness
        left, right = _steady(m, event)
        assert left[2] == pytest.approx(ev)                                              # the event is at its best tone either way
        amps[label] = (left[1], right[1])
    assert amps['near'][1] < amps['far'][1] - 1e-6 or amps['near'][0] < amps['far'][0] - 1e-6   # (the engine yields further where its tone is near)


def test_a_pad_event_pushes_the_engine_back_in_the_strong_motors_drive_smoothly_and_an_engine_alone_is_untouched():
    synth = ss.Synth()
    synth.update(_car_frame(5000.0))
    xo = ss.ErmMapper()
    for _ in range(10):
        ss.pad_feed(synth, xo, 10, 137.0, 'low')
    assert xo.displace == 0.0                                                               # (no event: the idle-to-high level is the engine's own)
    f = _car_frame(5000.0)
    f.speed, f.drivetrain, f.slip_ratio, f.slip_kind = 30.0, 'awd', (1.5,) * 4, 'normalised'
    shares, disp = [], []
    for _ in range(60):
        synth.update(f)
        ss.pad_feed(synth, xo, 10, 137.0, 'low')
        shares.append(synth.pad_engine_share)
        disp.append(xo.displace)
    assert disp[-1] > 0.05 and all(0.0 <= b - a < 0.2 for a, b in zip(disp, disp[1:]))          # rises with the event's strength, no step
    assert shares[-1] < 0.99


def test_replay_takes_an_engine_share_to_compare_seated_and_puts_it_back_whatever_happens():
    from oversteer import seat_shaker_calrun as run
    assert run.seat_shaker_engine.ENGINE_SHARE == 0.5                                       # (the default stays)
    seen = []

    def tools():
        seen.append(eng.ENGINE_SHARE)                                                       # (what the replay would play with)
        raise RuntimeError('stop here')
    with pytest.raises(RuntimeError):
        run.main(['--replay', 'x', '--engine-share', '0.35'], tools=tools)
    assert seen[-1] == 0.35 and eng.ENGINE_SHARE == 0.5                                     # (restored although the replay ended in an error)
    n = len(seen)
    with pytest.raises(SystemExit):
        run.main(['--engine-share', '0.35'], tools=tools)                                   # (without --replay it is an error, not a silent setting)
    assert eng.ENGINE_SHARE == 0.5 and len(seen) == n


def _cancel_responses():
    both = tuple((hz, g * (0.6 if hz <= 144.0 else 1.0)) for hz, g in BOTH)                  # the seated sweep: the two actuators cancel in part at 113 to 144 Hz
    return {'both': both, 'right': RIGHT, 'left': tuple((hz, g * 3.0) if hz <= 144.0 else (hz, g) for hz, g in LEFT)}


def test_the_engines_way_of_playing_has_hysteresis_and_its_change_is_a_crossfade_not_a_step():
    law_ = eng.EngineLaw(_cancel_responses(), {}, 10.0)
    boundary = None
    prev = law_.mode_at(100.0)
    for k in range(1, 4000):                                                              # the boundary where the way changes
        hz = 100.0 + k * 0.05
        mode = law_.mode_at(hz)
        if mode != prev:
            boundary = hz
            break
    assert boundary is not None
    seen = []
    for k in range(-40, 41):                                                              # dither around it: no flapping where a way is held
        seen.append(law_.mode_at(boundary * (1.0 + 0.004 * ((-1) ** k) + 0.0005 * k), seen[-1] if seen else law_.mode_at(boundary * 0.9)))
    flips = sum(1 for a, b in zip(seen, seen[1:]) if a != b)
    assert flips <= 1
    m = mapper(_cancel_responses())
    m._rand = lambda: 0.1
    last, worst, now, flips_seen, way = None, 0.0, 0.0, 0, None
    for k in range(1600):                                                                 # a sweep of the engine's tone over the boundary, with a dither, called every 5 ms as live
        hz_fire = boundary * (0.85 + 0.3 * k / 1600.0) * (1.0 + 0.008 * ((-1) ** (k // 3)))
        l, r = m.bands(parts(2000.0, engine=0.9, cylinders=4, hz_fire=hz_fire, order=1.0), now, 'full')
        now += 0.005
        if m._mode_now != way:
            flips_seen += (way is not None)
            way = m._mode_now
        cur = (l[1] if l else 0.0, r[1] if r else 0.0)
        if last is not None and k > 3:
            worst = max(worst, abs(cur[0] - last[0]), abs(cur[1] - last[1]))
        last = cur
    assert flips_seen <= 2, flips_seen                                                    # (the way changes over the sweep once or twice, never chatters)
    assert worst <= 0.05 + 1e-9, worst                                                    # (no per-pass step above 0.05 although the sweep and its dither cross the boundary)


def test_a_clunk_comes_in_and_goes_out_through_its_floor_and_its_size_spans_a_real_felt_range():
    amps = {}
    for label, thump in (('min', ss._Shifts.CLUNK_MIN), ('median', ss._Shifts.CLUNK_MEDIAN), ('max', ss._Shifts.CLUNK_MAX)):
        m = mapper()
        left, right = m.bands(parts(4000.0, engine=0.0, thump=thump * ss.ENGINE_PEAK), 0.0, 'full')
        amps[label] = right[3]                                                              # (the right's: the left is at its limit even for the smallest)
    assert 0.0 < amps['min'] < amps['median'] < amps['max'] and amps['max'] < hd.AMP_CEILING + 1e-9
    assert amps['max'] > 2.0 * amps['min'] and amps['median'] > 1.3 * amps['min']                  # (a smooth shift is clearly smaller than a hard one: not all at the top)
    m = mapper()
    tail = []
    for k in range(60):                                                                    # a clunk's tail decaying through FLOOR
        thump = 0.3 * math.exp(-k * 0.045)                                                  # (a 110 ms decay at 5 ms passes)
        left, _r = m.bands(parts(4000.0, engine=0.3, thump=thump), 0.005 * k, 'full')
        tail.append(left[3] if left else 0.0)
    steps = [abs(a - b) for a, b in zip(tail[1:], tail[2:])]                                # (the clunk's own onset, the first pass, is a step by design)
    assert max(steps) <= 0.1, (max(steps), tail)                                           # (no step as it goes out)
