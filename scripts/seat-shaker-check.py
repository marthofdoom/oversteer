#!/usr/bin/env python3
"""The seat shaker's synth (oversteer/seat_shaker.py) over a recording: no device is touched.

    scripts/seat-shaker-check.py CAPTURE [CAPTURE ...] [--engine PCT] [--traction PCT] [--shifts] [--engine-bands]
    scripts/seat-shaker-check.py --engine-sweep

Per capture: the engine's firing frequency range (5th to 95th percentile and the extremes while the engine runs), the share of
time each motor is above its start threshold, and the share of time each traction source fires (spin, lock, abs, slide), in
all of the drive, on launches (speed under 12 m/s, throttle over 0.8), under braking (brake over 0.3) and in steady cruising
(speed over 15 m/s, speed within 0.3 m/s over the second before and after, throttle under 0.6, no brake, which must stay quiet).
Then the protection, as the shaker process applies it. First each pad motor's guard alone (seat_shaker.DutyGuard, the
shipped starts, the pad playing everything): the share of its playing time it is held down and the highest mean square drive reached against the
limit. Then with a calibration and the pad beside the Switch controller
(each part split at the crossover, as the shaker process does it), where the load is shared (seat_shaker.share_load, seat_shaker_hd.take_load): how often a
guard engages, how often the other motor and the Switch make the vibration up in full, what is still missing, what each
motor runs at, and how often the Switch's amplitude limits hold. The calibration is the stored one; without one (or
with --plausible) a stand-in that is stated in the output: it shows how the sharing behaves, not what this seat does.
Then the shifts (gear from -> to, time in neutral, rpm against the new gear's input rpm, class, clunk and surge amplitude
in units of ENGINE_PEAK; --shifts lists each one), the lash clunks of throttle reversals, and the ratios learnt per gear.
Log: ~/.cache/seat-shaker-check/latest.log. Reads only.
"""
import argparse
import math
import os
import sys
import types

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import ffb_benchmark  # noqa: E402
import ffb_tools as tools  # noqa: E402
from oversteer import seat_shaker as ss  # noqa: E402
from oversteer import seat_shaker_cal  # noqa: E402
from oversteer import seat_shaker_engine  # noqa: E402
from oversteer import seat_shaker_hd as sh  # noqa: E402
from oversteer import seat_shaker_process as sp  # noqa: E402

LOG = os.path.expanduser('~/.cache/seat-shaker-check/latest.log')
FIRE = 0.05                 # a traction source's target amplitude at which it counts as firing
MIN_R = 0.7                 # the correlation with the game's real jolt at which an estimate sizes its clunk
RING_GAIN = 2.0             # a game rings after its events this many times as often as at random stretches
RING_RATE = 0.25            # and after at least this share of them
MIN_SHIFTS, MIN_ROAD = 8, 20
ENGINE_FELT = 0.2           # the engine part's amplitude from which a pass counts as the engine playing (under it the engine is a background)
PAD_SEATED = ((0.40, 10.0), (1.0, 51.0))    # the seated DS4 strong motor, mg at the seat at two magnitudes (2026-12-09 seated run)
STAND_IN_SPEEDS = ((0.3, 24.4), (0.5, 30.9), (0.7, 36.4), (1.0, 42.8))     # the seated pad's strong motor speeds (the calibration's, for a stand-in)
PAD = (0x054c, 0x09cc)        # the motor starts the magnitudes are reported with: the recommended setup's DualShock 4
STARTS = (ss.erm_start(PAD, 0), ss.erm_start(PAD, 1))


class Rig:
    """A pad as the sharing sees it (curves in mg at the seat, transfer), the Switch's floors and limits, and where
    they come from."""

    def __init__(self, starts, curves, transfer, limits, source, floors=None, split=None, speeds=None, gain=1.0, feel_mg=None, hd_item=None):
        self.starts, self.curves, self.transfer, self.limits, self.source = starts, curves, transfer, limits, source
        self.hd_item = hd_item                                # the Switch's stored calibration (the engine law's response), None for the stand-in
        self.floors = floors or {}
        self.split = split or ss.SPLIT_HZ                     # the crossover in effect (Hz): the calibrated one, else the shipped
        self.speeds = speeds or STAND_IN_SPEEDS                # the strong motor's ((magnitude, Hz), ...)
        self.gain = gain                                      # the curves' mg are this many times the seat's own (the calibration's gain)
        self.feel_mg = feel_mg if feel_mg is not None else ss.FEEL_MG / gain       # the seat's mg at the feel threshold (what a floor delivers)
        self.feel = ss.FEEL_MG if any(curves) else None
        self.top = max([ss.curve_top(c, self.feel) for c in curves if c], default=0.0)
        self.slope = sp.rig_slope([self])


# The stand-in's motors, from the bursts of 2026-12-08 on the chair (the seat's level, seat_shaker_cal.seat: both
# sensors, each scaled by its gravity): the strong motor 101 mg at 0.45 and 277 mg at 0.70, the weak 66 mg at 0.70.
PROBE = ((0.45, 101.0), (0.70, 277.0))
WEAK_PROBE = (0.70, 66.0)
WEAK_FULL = None            # the stand-in's weak motor at full as a share of the strong one's (None: from WEAK_PROBE)
ONSET = (160.0, 0.8)        # the stand-in's Switch: its response stops being linear from this amplitude at its resonance


def _square_law(points, origin=None):
    """mg(magnitude) = (k (m - m0))^2 through two points, or through one with `origin` as m0 (an eccentric mass: force
    goes with speed squared, the speed rising in a line with the magnitude)."""
    (ma, ra), (mb, rb) = (points[0], points[-1]) if origin is None else ((origin, 0.0), points[0])
    k = (rb ** 0.5 - ra ** 0.5) / (mb - ma)
    m0 = ma - ra ** 0.5 / k
    return lambda m: (k * max(m - m0, 0.0)) ** 2, lambda r: m0 + r ** 0.5 / k


def plausible(weak_full=WEAK_FULL):
    """A stand-in calibration, for the sharing's behaviour where none is stored. Each motor's vibration grows with
    the square of its speed, through the levels the bursts of 2026-12-08 measured (PROBE: two magnitudes of the
    strong motor, about 600 mg at full by that law; one of the weak, its speed taken to rise from half its shipped
    start); each starts where it delivers FEEL_MG. The Switch at full amplitude over the strong motor at full: 1 at
    the shipped crossover, rising with the square of the frequency to its resonance at 160 Hz (an actuator under
    its resonance), flat from there; its floors are what delivers FEEL_MG by that. Its response stops being linear
    from ONSET. Only the PROBE levels are measured; the rest is not."""
    laws = [_square_law(PROBE), _square_law([WEAK_PROBE], 0.5 * STARTS[1])]
    full = [laws[0][0](1.0), laws[1][0](1.0)]
    if weak_full is not None:
        scale = weak_full * full[0] / full[1]
        laws[1] = (lambda m, f=laws[1][0]: scale * f(m), lambda r, g=laws[1][1]: g(r / scale))
        full[1] = weak_full * full[0]
    curves, starts = [], []
    for (level, inverse), top in zip(laws, full):
        start = min(inverse(ss.FEEL_MG), 1.0) if top > ss.FEEL_MG else 1.0
        points = [start + k * (1.0 - start) / 8.0 for k in range(9)]
        curves.append(ss.clean_curve([[m, level(m)] for m in points]))
        starts.append(round(start, 3))
    transfer = tuple((hz, min(hz, 160.0) ** 2 / ss.SPLIT_HZ ** 2) for hz in (41.0, 57.0, 80.0, 113.0, 160.0, 320.0))
    floors = {band: [[hz, round(min(max(ss.FEEL_MG / (ratio * full[0]), sh.FLOOR), sh.FLOOR_MAX), 3)] for hz, ratio in transfer
                     if (band == 'low') == (hz <= 160.0) or hz == 160.0]
              for band in ('low', 'high')}
    limits = sh.clean_limits([[80.0, None], [ONSET[0], sh.LIMIT_MARGIN * ONSET[1]], [320.0, None]])
    return Rig(tuple(starts), tuple(curves), transfer, limits,
               'a stand-in, not a measurement: the motors through the bursts of 2026-12-08 with vibration as speed squared '
               '(starts %.3f/%.3f, %.0f/%.0f mg at full), Switch equal to the strong motor at %d Hz rising with frequency squared '
               'to 160 Hz, not linear from %.1f at %d Hz' % (starts[0], starts[1], full[0], full[1], ss.SPLIT_HZ, ONSET[1], ONSET[0]),
               sh.clean_floors(floors))


def calibrated(stand_in=False, weak_full=WEAK_FULL):
    """The stored calibration of the first rumble pad (with its Switch controller's transfer, floors and limits where
    both were calibrated), else the stand-in."""
    data = seat_shaker_cal.load()
    devices = data.get('devices') or {}
    for key, item in () if stand_in else devices.items():
        if isinstance(item, dict) and item.get('kind') == 'erm' and any(seat_shaker_cal.erm_curves(item)):
            curves, starts = seat_shaker_cal.erm_curves(item), seat_shaker_cal.erm_starts(item)
            hd = next((i for i in devices.values() if isinstance(i, dict) and i.get('kind') == 'hd'), None)
            return Rig(tuple(c[0][0] if c else (v if v is not None else d) for c, v, d in zip(curves, starts, STARTS)), curves,
                       seat_shaker_cal.pair_ratios(data, key), seat_shaker_cal.hd_limits(hd) if hd else (),
                       'the stored calibration of %s (%s)' % (item.get('name'), item.get('date')),
                       seat_shaker_cal.hd_floors(hd) if hd else None, seat_shaker_cal.crossover(data) or ss.SPLIT_HZ,
                       seat_shaker_cal.erm_speeds(item), float((item.get('conditions') or {}).get('gain') or 1.0),
                       (item.get('conditions') or {}).get('feel_mg'), hd)
    return plausible(weak_full)


def pad_felt(rig, magnitude):
    """Felt level (mm/s, ss.seat_felt) of the pad's strong motor at `magnitude`: the calibration's mg at the seat at that magnitude
    (curves are `gain` times the seat's), at the motor's own speed there. The weak motor (0 or 0.75..1.0) is not counted."""
    if magnitude <= 0.0 or not rig.curves[0]:
        return 0.0
    speeds = rig.speeds
    hz = speeds[0][1] if magnitude <= speeds[0][0] else speeds[-1][1]
    for (m0, h0), (m1, h1) in zip(speeds, speeds[1:]):
        if m0 <= magnitude <= m1:
            hz = h0 + (h1 - h0) * (magnitude - m0) / (m1 - m0)
    return ss.seat_felt(ss.curve_response(rig.curves[0], magnitude) / rig.gain, hz)


def switch_felt(rig, side):
    """Felt level (mm/s) of the Switch's command `side` (low Hz, low amplitude, high Hz, high amplitude): an amplitude of n floors is n
    feel thresholds at the seat (the actuators' response is a line through 0 up to its knee), the two bands added as power."""
    if side is None:
        return 0.0
    total = 0.0
    for band, (hz, amp) in (('low', side[0:2]), ('high', side[2:4])):
        if amp > 0.0:
            floor = max(sh.feel_floor(hz, rig.floors.get(band), band), 1e-3)
            total += ss.seat_felt(rig.feel_mg * amp / floor, hz) ** 2
    return total ** 0.5


ESTIMATE_SOURCES = ('acc', 'acc_alias')    # the sweep's rows an estimate of what the Switch gave reads (over about 200 Hz the phone's rows are aliased: uncertain, but all there is)
ENGINE_RPM_BAND = 1000.0    # rpm per band of the engine table
ENGINE_MIN_THROTTLE = 0.5   # the engine counts as playing from this throttle (its load is what the felt level follows)


def side_felt(responses, left, right):
    """Felt level (mm/s) at the body of the Switch's low-band engine tone from the two sides' commands ((low Hz, low amp, high Hz, high amp) or None), by the
    seated sweep's response (mg per unit of amplitude, interpolated: the same estimate for the old chain and the new one): both sides the same tone and amplitude
    read the 'both' response (each actuator at that amplitude, together), one side its own. Returns (mm/s, mg, Hz)."""
    from oversteer.seat_shaker_engine import loglog
    live = [x for x in (left, right) if x is not None and x[1] > 0.0]
    if not live:
        return 0.0, 0.0, 0.0
    hz = live[-1][0]
    if left is not None and right is not None and abs(left[0] - right[0]) < 1e-6 and abs(left[1] - right[1]) < 1e-3 and 'both' in responses:
        mg = loglog(responses['both'], hz) * right[1]
    else:
        mg = sum((loglog(responses.get(name) or responses['both'], x[0]) * x[1]) ** 2 for name, x in (('left', left), ('right', right)) if x is not None and x[1] > 0.0) ** 0.5
    return ss.seat_felt(mg, hz), mg, hz


class EngineBands:
    """The engine's felt level per rpm band on a drive, before and after the engine law, at the calibrated crossover: the pad's strong motor (the same in both:
    the law changes the Switch only), the Switch as the old chain played it (the engine at its own pitch, both actuators the same) and as the law plays it (a
    tone of its own, right and left). Per pass of an engine playing (throttle over ENGINE_MIN_THROTTLE, no event on the Switch: the engine is what is read):
    the median of mm/s at the body in each band. The Switch's mg is the seated sweep's response at the played tone x the amplitude commanded (`side_felt`), an
    estimate from the calibration, not a phone reading (the engine check gives that). The pad's is its calibrated curve at the motor's speed (pad_felt)."""

    PASS = 8                                       # points (ms) one pass takes (as Shared.PASS)

    def __init__(self, rig):
        self.rig = rig
        self.responses = seat_shaker_cal.hd_responses(rig.hd_item, ESTIMATE_SOURCES)
        self.synth, self.xo, self.on = ss.Synth(), ss.ErmMapper(split=rig.split), [False, False]
        self.synth.set_levels(1.0, 1.0)
        self.old = sh.HdMapper(compensate=True, floors=rig.floors, limits=rig.limits, slope=rig.slope)
        self.new = sh.HdMapper(compensate=True, floors=rig.floors, limits=rig.limits, slope=rig.slope)
        self.solo = sh.HdMapper(compensate=True, floors=rig.floors, limits=rig.limits, slope=rig.slope)      # the law with the engine on the right alone (an event on the left)
        self.solo.left_pin = 0.0
        for mapper in (self.old, self.new, self.solo):
            mapper.shares = seat_shaker_cal.hd_knees(rig.hd_item)
            mapper.cap = seat_shaker_cal.demand_cap('hd', rig.hd_item)
        import logging
        quiet = logging.getLogger('seat-shaker-check.quiet')
        quiet.propagate = False
        self.law = sp.engine_law(rig.hd_item, log=quiet) if rig.hd_item else None
        if self.law is not None:
            self.law.slope = rig.slope or self.law.own_slope
            self.new.law = self.solo.law = self.law
            self.synth.order_hook = lambda cyl, idle, top, car: self.law.order_for(cyl, idle, top, car, pad=True)       # (the shaker's one order per car, for the pad and the Switch)
        self.rows = {}                                  # band -> {'pad': [], 'old': [], 'right': [], 'left': [], 'new': [], 'hz_old': [], 'hz_new': []}
        self.pending = 0

    def step(self, frame, t, n):
        rig, synth = self.rig, self.synth
        synth.idle_time = lambda: t
        synth.update(frame)
        self.pending += n
        if self.pending < self.PASS:
            return
        n, self.pending = self.pending, 0
        parts = synth.parts
        gain = self.new.pad_engine_gain(parts, 'high', rig.split) if self.law is not None and parts.get('hz') else None       # (the engine's level into the pad: the felt law's, whatever the order)
        amplitudes = ss.route_magnitudes(ss.pad_feed(synth, self.xo, n, rig.split, 'low', False, gain), 'low')
        parts = synth.parts
        wanted = [ss.ErmMapper.magnitude(a, self.on[i], rig.starts[i], rig.curves[i], rig.slope, rig.feel) for i, a in enumerate(amplitudes)]
        self.on[:] = [v > 0.0 for v in wanted]
        if self.law is not None:                       # what the pad delivers of what it was asked, for the Switch's share
            self.new.pad_ratio = (ss.delivered_amplitude(wanted[0], rig.starts[0], rig.curves[0], rig.slope, rig.feel) / amplitudes[0]) if amplitudes[0] > 0.0 else 0.0
        wanted[0] *= 1.0 - (1.0 - parts.get('limit_gate', 1.0)) * synth.pad_engine_share        # (the limiter's cut gates the pad's engine share, as the process does)
        if (frame.throttle or 0.0) < ENGINE_MIN_THROTTLE or not frame.rpm or synth.target['engine'] <= 0.0:
            return
        band = int(frame.rpm // ENGINE_RPM_BAND)
        row = self.rows.setdefault(band, {k: [] for k in ('pad', 'old', 'right', 'left', 'new', 'hz_old', 'hz_new', 'mg_old', 'mg_new')})
        old = self.old.bands(dict(parts, hz=parts.get('hz_fire') or parts['hz']), t, 'high', rig.split)[0]      # (the old chain: the engine at its own firing frequency, both actuators the same)
        left, right = self.new.bands(parts, t, 'high', rig.split) if self.law is not None else (old, old)
        row['pad'].append(pad_felt(rig, wanted[0]))
        for key, (a, b) in (('old', (old, old)), ('new', (left, right))):
            felt, mg, hz = side_felt(self.responses, a, b)
            row[key].append(felt)
            row['mg_' + key].append(mg)
            row['hz_' + key].append(hz)
        row['right'].append(side_felt(self.responses, None, self.solo.bands(parts, t, 'high', rig.split)[1] if self.law is not None else old)[0])
        row['left'].append(side_felt(self.responses, left, None)[0])

    def lines(self):
        yield '  engine felt level at the body per rpm band (mm/s, a / 2 pi f; medians over the passes the engine played at over %.0f %% throttle; Switch by the seated sweep):' % (100 * ENGINE_MIN_THROTTLE)
        yield ('    %-11s %6s %6s | %-24s | %-35s | passes' % ('rpm', 'pad', 'sum', 'Switch before: mm/s (Hz)', 'Switch after: both  right alone (event on the left)  left alone (Hz)'))
        for band in sorted(self.rows):
            r = self.rows[band]
            med = lambda key: float(np.median(r[key])) if r[key] else 0.0
            pad, old, new = med('pad'), med('old'), med('new')
            yield ('    %5d-%-5d %6.2f %6.2f | %6.2f (%3.0f Hz) %6.1f mg  | %6.2f  %6.2f  %6.2f (%3.0f Hz) %6.1f mg  | %d'
                   % (band * ENGINE_RPM_BAND, (band + 1) * ENGINE_RPM_BAND, pad, np.hypot(pad, old), old, med('hz_old'), med('mg_old'),
                      new, med('right'), med('left'), med('hz_new'), med('mg_new'), len(r['pad'])))
        if self.law is None:
            yield '    (no engine law: the stored calibration has no per-side sweep with a usable band; "after" equals "before")'
        else:
            yield ('    engine law: band %.0f to %.0f Hz (idle to redline); the level is (1 + %.1f x the engine part) thresholds of %.0f mg as the pad plays it at %.0f Hz, '
                   'in felt units at the played tone; capped at the limit in %.1f %% of its passes'
                   % (self.law.band[0], self.law.band[1], self.law.slope, self.law.feel_mg, ss.PAD_EVENT_HZ, 100.0 * self.law.held / max(self.law.passes, 1)))


class Shared:
    """One drive through the pad's guards with the load shared, as the shaker process does it with a pad and the
    Switch controller both open: its own synth, each part split at the crossover (the pad: the low share on its strong
    motor, the Switch: the high share), then the guards, the other motor, the Switch's low band. route 'full': the pad
    alone (no Switch: the parts whole through the pad's own crossover, nothing handed on)."""

    def __init__(self, rig, engine=1.0, traction=1.0, route='low'):
        self.route = route
        self.rig, self.guards, self.on = rig, (ss.DutyGuard(), ss.DutyGuard(minimum=ss.WEAK_MIN)), [False, False]
        self.weak_time = [0.0, 0.0]               # s the weak motor was asked for, and played
        self.synth, self.xo = ss.Synth(), ss.ErmMapper(split=rig.split)
        self.weak = ss.WeakDrive()
        self.synth.set_levels(engine, traction)
        self.mapper = sh.HdMapper(compensate=True, floors=rig.floors, limits=rig.limits, slope=rig.slope)
        self.heat, self.square, self.asked = [0.0, 0.0], [0.0, 0.0], [0.0, 0.0]
        self.time = self.playing = self.engaged = self.whole = self.short = 0.0
        self.line = [0.0, 0.0, 0.0, 0.0]          # s the strong motor and the Switch's low band played, and of that on the straight line
        self.hd_square = self.hd_moved = 0.0
        self.felt = {}                            # event kind -> ([pad mm/s], [Switch mm/s]) per pass
        self.amps = {}                            # event kind -> the synth's amplitude before any mapping (engine part, thump, pad event level)
        self.kinds = {}                           # event kind -> ([pad strong magnitudes], [Switch amplitudes]) per pass it played

    PASS = 8                                      # points (ms) one render pass takes: the shaker process renders what a few samples
                                                  # (updates) have brought, not one pass per sample
    def step(self, frame, t, n):
        rig, synth = self.rig, self.synth
        synth.idle_time = lambda: t
        synth.update(frame)
        self.pending = getattr(self, 'pending', 0) + n
        if self.pending < self.PASS:
            return
        n, self.pending = self.pending, 0
        dt = n / ss.RATE
        amplitudes = ss.route_magnitudes(ss.pad_feed(synth, self.xo, n, rig.split, self.route), self.route)
        parts = synth.parts
        wanted = [ss.ErmMapper.magnitude(a, self.on[i], rig.starts[i], rig.curves[i], rig.slope, rig.feel)
                  for i, a in enumerate(amplitudes)]
        wanted[1] = ss.weak_motor(wanted[1], self.weak.step(synth.cue['spin']))      # (the weak motor: 0 or 0.75..1.0)
        self.on[:] = [v > 0.0 for v in wanted]
        if wanted[0] > 0.0 and rig.curves[0] and rig.slope:        # under its knee: on the line every actuator shares
            knee = 1.0 + ss.KNEE * (ss.curve_top(rig.curves[0], rig.feel) - 1.0)
            self.line[0] += dt
            self.line[1] += dt * (ss.curve_response(rig.curves[0], wanted[0]) <= knee * rig.feel * 1.001)
        m, info = ss.share_load(wanted, self.guards, (rig.curves[0], ss.weak_curve(rig.curves[1])), dt, weak_min=ss.WEAK_MIN)
        self.weak_time[0] += dt * (wanted[1] > 0.0)
        self.weak_time[1] += dt * (m[1] > 0.0)
        side = self.mapper.bands(parts, t, 'high', rig.split)[0] if self.route == 'low' else None
        self.time += dt
        if any(wanted):
            self.playing += dt
        if info['engaged']:
            missing = sp._missing(rig, info)
            if missing > 0.0 and rig.transfer and side is not None:
                before = side
                side, missing = sh.take_load(side, missing, rig.transfer, ss.content_hz(parts), rig.limits)
                self.hd_moved += dt * (side != before)
            short = sp._shortfall(rig, info, missing)
            self.engaged += dt
            self.whole += dt * (short <= sp.PRESERVED)
            self.short += dt * short
        kind = self.kind(synth)
        if kind:
            pad, hd = self.kinds.setdefault(kind, ([], []))
            self.amps.setdefault(kind, []).append(synth.parts['engine'] if kind == 'engine' else
                                                  synth.parts['thump'] if kind == 'thump' else synth.pad[kind])
            pad.append(m[0])
            fp, fs = self.felt.setdefault(kind, ([], []))
            fp.append(pad_felt(rig, m[0]))
            fs.append(switch_felt(rig, side))
            hd.append(max(side[1], side[3]) if side is not None else 0.0)
        for i in (0, 1):
            self.heat[i] = max(self.heat[i], self.guards[i].heat)
            self.square[i] += m[i] * m[i] * dt
            self.asked[i] += wanted[i] * wanted[i] * dt
        if side is not None:
            self.hd_square += (side[1] ** 2 + side[3] ** 2) * dt
            if side[1] > 0.0 and 'low' in rig.floors:
                floor, top = sh.feel_floor(side[0], rig.floors['low']), sh.amp_limit(rig.limits, side[0])
                self.line[2] += dt
                self.line[3] += dt * (side[1] <= floor + ss.KNEE * (top - floor) + 1e-6)

    @staticmethod
    def kind(synth):
        """What the pass plays: the pad's lead event (spin, lock, slide) while one plays, else a gear thump, else the engine."""
        for name, level in synth.pad.items():
            if level > 0.05 and name == synth._lead:
                return name
        if synth.parts['thump'] > 0.02:
            return 'thump'
        return 'engine' if synth.parts['engine'] >= ENGINE_FELT else None

    def kind_lines(self):
        """Per event kind the median and p95 of the pad's strong motor magnitude and the Switch's amplitude, and each traction
        kind's median against the engine's p95 (the engine's median is 0 on the pad: its strong motor plays it only at load)."""
        if self.route != 'low' or not self.kinds:
            return
        yield ('  commanded levels per event kind (pad strong motor magnitude / Switch amplitude: median, p95; the engine counts where its part is over %.1f; passes):' % ENGINE_FELT)
        med, amps = {}, {}
        for kind in ('engine', 'thump', 'spin', 'lock', 'slide'):
            if kind in self.kinds:
                pad, hd = (np.array(x) for x in self.kinds[kind])
                med[kind] = (np.median(pad), np.median(hd), np.percentile(pad, 95), np.percentile(hd, 95))
                amp = np.array(self.amps[kind])
                mg = _square_law(PAD_SEATED)[0]
                yield ('    %-7s pad %.3f %.3f (about %.0f %.0f mg seated)  Switch %.3f %.3f  synth amplitude %.3f %.3f  (%d)'
                       % (kind, med[kind][0], np.percentile(pad, 95), mg(med[kind][0]), mg(np.percentile(pad, 95)),
                          med[kind][1], np.percentile(hd, 95), np.median(amp), np.percentile(amp, 95), len(pad)))
                amps[kind] = np.median(amp)
        yield '  felt level at the seat (mm/s, velocity a / 2 pi f above 16 Hz; the strong motor at its own speed, the Switch by its floors): median, p95'
        total = {}
        for kind in ('engine', 'thump', 'spin', 'lock', 'slide'):
            if kind in self.felt:
                fp, fs = (np.array(x) for x in self.felt[kind])
                both = np.hypot(fp, fs)
                total[kind] = np.median(both)
                yield ('    %-7s pad %.2f %.2f  Switch %.2f %.2f  together %.2f %.2f'
                       % (kind, np.median(fp), np.percentile(fp, 95), np.median(fs), np.percentile(fs, 95), total[kind], np.percentile(both, 95)))
        for kind in ('slide', 'lock', 'spin'):
            if kind in total and 'engine' in total:
                yield '    %s to engine, felt together (median / median): %.2f' % (kind, total[kind] / max(total['engine'], 1e-9))
        for kind in ('slide', 'lock', 'spin'):
            if kind in med and 'engine' in med:
                yield ('    %s median to engine: synth amplitude (median over median) %.2f; to engine p95: pad %.2f  Switch %.2f'
                       % (kind, amps[kind] / max(amps['engine'], 1e-9),
                          med[kind][0] / max(med['engine'][2], 1e-9), med[kind][1] / max(med['engine'][3], 1e-9)))

    def lines(self):
        t, playing, engaged = max(self.time, 1e-9), max(self.playing, 1e-9), self.engaged
        yield '  with %s (%s):' % (self.rig.source, 'the pad beside the Switch controller' if self.route == 'low' else 'the pad alone')
        yield ('    a guard engaged %.2f %% of the playing time; of that the vibration was made up in full %.1f %%, mean shortfall %.1f %% '
               '(the Switch took load %.1f %% of it); over the whole playing time %.3f %% of the vibration is missing'
               % (100.0 * engaged / playing, 100.0 * self.whole / max(engaged, 1e-9), 100.0 * self.short / max(engaged, 1e-9),
                  100.0 * self.hd_moved / max(engaged, 1e-9), 100.0 * self.short / playing))
        yield '    the weak motor was asked for %.0f s and played %.0f s' % tuple(self.weak_time)
        yield '    ' + '  '.join('%s motor: mean square %.3f over the drive (asked %.3f), highest %.0f s mean square %.2f of the limit %.2f'
                                 % (name, self.square[i] / t, self.asked[i] / t, ss.DutyGuard.TAU, self.heat[i], ss.DutyGuard.LIMIT)
                                 for i, name in enumerate(('strong', 'weak')))
        if self.route == 'low':
            yield ('    Switch: mean square amplitude %.3f over the drive, an amplitude limit held %.2f %% of its playing passes'
                   % (self.hd_square / t, 100.0 * self.mapper.held / max(self.mapper.passes, 1)))
        if self.line[0] or self.line[2]:
            yield ('    response curve (knee at %.2f of the range, reached by the strongest actuator at amplitude %.2f): on the straight line '
                   'the strong motor %.1f %% of its playing time, the Switch low band %.1f %% of its own'
                   % (ss.KNEE, ss.KNEE_AT, 100.0 * self.line[1] / max(self.line[0], 1e-9), 100.0 * self.line[3] / max(self.line[2], 1e-9)))


def engine_sweep(rig, out, cylinders=None, redline=None):
    """The engine's felt level per rpm for a synthetic engine through seat_shaker_engchk.Chain (the engine check's own chain), before (legacy) and after (the law)."""
    from oversteer import seat_shaker_engchk as chk
    if cylinders:
        chk.CYLINDERS = int(cylinders)
    if redline:
        chk.MAX_RPM = float(redline)
    if not rig.hd_item:
        out('engine sweep: the stand-in has no per-side sweep; it needs the stored calibration of the Switch')
        return
    settings = {'engine': 100, 'traction': 100, 'crossover': rig.split, 'strengths': {}, 'outputs': ('pad:', 'hd')}
    pad = types.SimpleNamespace(curves=rig.curves, starts=rig.starts, feel=rig.feel, knee=None, xmax=1.0, top=rig.top, clunk=True, rig={}, speeds=rig.speeds)
    responses = seat_shaker_cal.hd_responses(rig.hd_item, ESTIMATE_SOURCES)
    chains = {'before': chk.Chain(settings, pad, rig.hd_item, legacy=True), 'after': chk.Chain(settings, pad, rig.hd_item)}
    law = chains['after'].law
    out('engine sweep, %s: crossover %.0f Hz, %d cylinders, idle %.0f, redline %.0f rpm, full throttle; felt level mm/s at the body (Switch by the seated sweep)'
        % (rig.source, rig.split, chk.CYLINDERS, chk.IDLE_RPM, chk.MAX_RPM))
    out('  %6s %7s | %6s | %-21s | %-45s' % ('rpm', 'fire Hz', 'pad', 'Switch before (Hz)', 'Switch after: both (Hz), right alone (an event on the left), its amplitude both -> alone; total felt (pad + Switch, as power)'))
    for rpm in range(900, int(min(chk.MAX_RPM - 400.0, 12000.0)) + 1, 500):
        rows = {k: c.row(float(rpm), 1.0) for k, c in chains.items()}
        pad_m = (rows['after']['pad'] or [0.0, 0.0])[0]
        before = side_felt(responses, rows['before']['side'] and tuple(rows['before']['side']), rows['before']['side'] and tuple(rows['before']['side']))
        after = rows['after']
        both = side_felt(responses, after.get('left') and tuple(after['left']), after.get('right') and tuple(after['right']))
        solo = side_felt(responses, None, after.get('solo') and tuple(after['solo']))
        out('  %6d %7.1f | %6.2f | %6.2f (%3.0f Hz)         | %6.2f (%3.0f Hz)  %6.2f  amplitude %.2f -> %.2f   total %.2f (before %.2f)'
            % (rpm, rows['after']['hz'], pad_felt(rig, pad_m), before[0], before[2], both[0], both[2], solo[0],
               (after.get('right') or [0, 0])[1], (after.get('solo') or [0, 0])[1], math.hypot(pad_felt(rig, pad_m), both[0]),
               math.hypot(pad_felt(rig, (rows['before']['pad'] or [0.0, 0.0])[0]), before[0])))
    if law is not None:
        out('  law: band %.0f to %.0f Hz; the pad plays what is under the crossover, the Switch what is over it (the sum is the power of both where they overlap)' % law.band)


ORDER_CASES = ((4, 7000.0), (4, 8500.0), (6, 7500.0), (8, 7000.0), (8, 8000.0), (10, 9000.0), (12, 9000.0))


def engine_orders(rig, out, idle=900.0):
    """The engine order chosen per car (seat_shaker_engine.engine_order: one for the pad and the Switch) and the share of its rpm range played 1:1, for the usual engines."""
    from oversteer import seat_shaker_engchk as chk
    settings = {'engine': 100, 'traction': 100, 'crossover': rig.split, 'strengths': {}, 'outputs': ('pad:', 'hd')}
    pad = types.SimpleNamespace(curves=rig.curves, starts=rig.starts, feel=rig.feel, knee=None, xmax=1.0, top=rig.top, clunk=True, rig={}, speeds=rig.speeds)
    law = chk.Chain(settings, pad, rig.hd_item).law
    if law is None:
        out('engine orders: no usable law')
        return
    lo, hi = law.band
    out('engine orders, band %.0f to %.0f Hz (idle %.0f rpm): cylinders, redline -> order x firing (per revolution), share of the rpm range 1:1 with a pad (the firing order alone)' % (lo, hi, idle))
    for cyl, top in ORDER_CASES:
        fire = (idle / 60.0 * cyl / 2.0, top / 60.0 * cyl / 2.0)
        order = seat_shaker_engine.engine_order(cyl, fire[0], fire[1], lo, hi, True)
        out('  %2d cylinders %5.0f rpm: order %.3g (%.3g per revolution), %3.0f %% 1:1 (firing order %3.0f %%; Switch alone: %3.0f %%)'
            % (cyl, top, order, order * cyl / 2.0, 100.0 * seat_shaker_engine.identity_span(order, *fire, lo, hi, True),
               100.0 * seat_shaker_engine.identity_span(1.0, *fire, lo, hi, True),
               100.0 * seat_shaker_engine.identity_span(seat_shaker_engine.engine_order(cyl, fire[0], fire[1], lo, hi, False), *fire, lo, hi, False)))


def run(path, engine, traction, out, listing=False, fast=False, rig=None, engine_bands=False):
    meta, samples = ffb_benchmark._walk(path)
    synth, mapper = ss.Synth(), ss.ErmMapper()
    synth.set_levels(engine, traction)
    flags = {'shift': [], 'lash': [], 'road': []}
    synth.line.sink = lambda kind, ok: flags[kind].append(bool(ok))
    rows = []
    last_t = None
    guards, heat = (ss.DutyGuard(), ss.DutyGuard()), [0.0, 0.0]
    rig = rig or calibrated()
    shared, lone = Shared(rig, engine, traction), Shared(rig, engine, traction, route='full')
    bands = EngineBands(rig) if engine_bands and rig.hd_item else None
    seen, events, kept, game = 0, [], {}, None
    for t, s in samples:
        game = game or getattr(s, 'game', None)
        if last_t is not None:
            dt = min(max(t - last_t, 0.0), 0.2)
            n = int(round(dt * ss.RATE))
        else:
            n = 0
        last_t = t
        synth.idle_time = lambda t=t: t                 # the idle learner runs on capture time, not wall time
        frame = ss.Frame(ss.frame_of(s))
        synth.update(frame)                             # what the shaker process sees, not the Sample
        if synth.line.ratios():
            kept = synth.line.ratios()
        if synth.line.count != seen:
            events.extend(list(synth.line.events)[-(synth.line.count - seen):])
            seen = synth.line.count
        if not fast:
            shared.step(frame, t, n)
            lone.step(frame, t, n)
            if bands is not None:
                bands.step(frame, t, n)
        if fast:                                         # the shifts only: the clock is all the render gives them
            synth._clock += n / ss.RATE
            continue
        strong, weak = mapper.feed(synth.render(n)) if n else (mapper.p[0] ** 0.5, mapper.p[1] ** 0.5)
        tg = synth.target
        magnitudes = mapper.magnitudes(strong, weak, STARTS)
        if n:
            for i in (0, 1):
                guards[i].feed(magnitudes[i], n / ss.RATE)
            heat = [max(h, g.heat) for h, g in zip(heat, guards)]
        rows.append((t, s.speed or 0.0, s.throttle or 0.0, s.brake or 0.0, synth.engine_hz,
                     *magnitudes,
                     tg['spin'] > FIRE, tg['lock'] > FIRE, tg['abs'] > FIRE, tg['slide'] > FIRE))
    if fast:
        out('%s: %s' % (os.path.basename(path), game))
        shifts(kept, events, 0.0, out, listing)
        return game, flags, events
    if not rows:
        out('%s: no samples' % path)
        return None, flags, events
    a = np.array(rows, dtype=float)
    t, speed, thr, brk, hz, strong, weak = a[:, 0], a[:, 1], a[:, 2], a[:, 3], a[:, 4], a[:, 5], a[:, 6]
    fires = a[:, 7:11]
    names = ('spin', 'lock', 'abs', 'slide')
    running = hz > 0
    out('%s: %d samples, %.0f s, engine running %.0f %% of it' % (os.path.basename(path), len(a), t[-1] - t[0], 100 * running.mean()))
    if running.any():
        q = np.percentile(hz[running], [0, 5, 50, 95, 100])
        out('  engine firing frequency Hz: min %.0f  p5 %.0f  median %.0f  p95 %.0f  max %.0f' % tuple(q))
    out('  strong motor on %.1f %% of the time, weak motor on %.1f %%, either %.1f %%'
        % (100 * (strong > 0).mean(), 100 * (weak > 0).mean(), 100 * ((strong > 0) | (weak > 0)).mean()))
    out('  protection, the guards alone (limit %.2f of full mean square drive over %.0f s, shipped starts): %s' % (
        ss.DutyGuard.LIMIT, ss.DutyGuard.TAU, '  '.join(
            '%s held %.2f %% of its playing time, highest mean square %.2f' % (name, 100.0 * g.held / max(g.passes, 1), h)
            for name, g, h in zip(('strong', 'weak'), guards, heat))))
    for line in list(shared.lines()) + list(shared.kind_lines()) + list(lone.lines()) + (list(bands.lines()) if bands is not None else []):
        out(line)
    # steady cruising: the speed a second either side within 0.3 m/s
    step = max(int(round(1.0 / max(np.median(np.diff(t)), 1e-3))), 1)
    ahead, behind = np.roll(speed, -step), np.roll(speed, step)
    cruise = (speed > 15) & (abs(ahead - speed) < 0.3) & (abs(behind - speed) < 0.3) & (thr < 0.6) & (brk < 0.05)
    cruise[:step] = cruise[-step:] = False
    contexts = (('all', np.ones(len(a), bool)), ('launch', (speed < 12) & (thr > 0.8)), ('braking', brk > 0.3), ('cruise', cruise))
    out('  traction firing, share of each context (spin lock abs slide); context share of the drive:')
    for name, mask in contexts:
        n = int(mask.sum())
        if n:
            out('    %-8s %5.1f %%   %s' % (name, 100 * n / len(a), '  '.join('%s %4.1f %%' % (f, 100 * fires[mask, i].mean()) for i, f in enumerate(names))))
        else:
            out('    %-8s none' % name)
    shifts(kept, events, t[0], out, listing)
    return game, flags, events


def shifts(ratios, events, t0, out, listing):
    sh = [e for e in events if e['kind'] == 'shift']
    lash = [e for e in events if e['kind'] == 'lash']
    out('  gear ratios learnt (rpm per m/s, samples): %s' % (', '.join('%d: %.0f (%d)' % (g, r, n) for g, (r, n) in ratios.items()) or 'none'))
    if ratios:
        gears = sorted(ratios)
        steps = ['%d>%d %.2f' % (a, b, ratios[a][0] / ratios[b][0]) for a, b in zip(gears, gears[1:])]
        out('  ratio steps: %s' % ', '.join(steps))
    counts = {}
    for e in sh:
        k = e['class'] or 'pending'; counts[k] = counts.get(k, 0) + 1
    out('  shifts %d: %s; lash clunks %d' % (len(sh), ', '.join('%s %d' % kv for kv in sorted(counts.items())) or 'none', len(lash)))
    if sh:
        amp = np.array([(e['clunk'] or 0.0) + e['surge'] for e in sh])
        out('  clunk+surge amplitude (x ENGINE_PEAK): median %.2f  max %.2f; lash median %.2f'
            % (np.median(amp), amp.max(), np.median([e['clunk'] or 0.0 for e in lash]) if lash else 0.0))
        rung = [e for e in sh if e['surge'] > 0.0]
        out('  surge from the data: %d of %d shifts rang beyond the road (median peak %.1f m/s2, all shifts %.1f); lash clunks fired by ringing %d'
            % (len(rung), len(sh), np.median([e['ring'] for e in rung]) if rung else 0.0, np.median([e['ring'] for e in sh]), len(lash)))
    if listing:
        for e in events:
            if e['kind'] == 'shift':
                out('    %7.1f s  %s>%d  neutral %.2f s  rpm %5.0f  input %s  mismatch %+5.0f  %-14s clunk %s surge %.2f ring %.1f'
                    % (e['t'] - t0, '-' if e['from'] is None else e['from'], e['to'], e['neutral'], e['rpm'] or 0.0,
                       '    -' if e['input'] is None else '%5.0f' % e['input'], e['mismatch'], e['class'], 'none' if e['clunk'] is None else '%.2f' % e['clunk'], e['surge'], e['ring']))
            else:
                out('    %7.1f s  lash        rpm %5.0f  size %.2f  clunk %.2f' % (e['t'] - t0, e['rpm'], e['load'], e['clunk']))


def ring_passes(events, road, shuffles=2000):
    """(passes, event rate, random rate, p): the share of event windows that rang against random stretches', and a shuffle
    test (the flags' labels permuted); passes with RING_RATE, RING_GAIN and p under 0.01. None where too few windows."""
    if len(events) < MIN_SHIFTS or len(road) < MIN_ROAD:
        return None
    a, b = np.array(events, float), np.array(road, float)
    observed = a.mean() - b.mean()
    pool, rng, more = np.concatenate([a, b]), np.random.RandomState(1), 0
    for _ in range(shuffles):
        rng.shuffle(pool)
        more += pool[:len(a)].mean() - pool[len(a):].mean() >= observed
    p = (more + 1) / (shuffles + 1)
    return (a.mean() >= RING_RATE and a.mean() >= RING_GAIN * b.mean() and p < 0.01), a.mean(), b.mean(), p


def played(events, name):
    """[(the clunk as played, the jolt after the estimate's window)] over the shifts of one capture: the estimate `name`
    against the car's own median of it as _Shifts._fire does (a fresh median at each car change), and the game's jolt
    measured after the estimate was taken (so the estimate is not a prefix of what it is compared with)."""
    sizes, car, out = [], None, []
    for e in events:
        if e['kind'] != 'shift' or e['late'] is None or e['est'].get(name) is None:
            continue
        if e['car'] != car:
            sizes, car = [], e['car']
        x = e['est'][name]
        z = x / max(float(np.median(sizes)), 1e-6) if len(sizes) >= ss._Shifts.SIZES_MIN else 1.0
        out.append((min(ss._Shifts.CLUNK_MEDIAN * z ** 0.6, ss._Shifts.CLUNK_MAX), e['late']))
        sizes = (sizes + [x])[-60:]
    return out


def estimator_r(captures):
    """{estimate: (median r, [r per capture])}: per capture the Pearson correlation of the PLAYED value of each causal
    estimate ('accel' the step 20 ms on, 'drive' the torque before the change, 'mismatch' the rpm the new gear forces) with
    the game's jolt after the estimate's window (peak |a_x - a_x before| from 20 ms to 0.3 s: not causal, for this
    validation only). Captures with too few shifts are left out."""
    out = {}
    for name in ('accel', 'drive', 'mismatch'):
        rs = []
        for events in captures:
            pairs = played(events, name)
            if len(pairs) >= MIN_SHIFTS:
                x, y = np.array(pairs, float).T
                rs.append(float(np.corrcoef(x, y)[0, 1]) if x.std() > 0 and y.std() > 0 else 0.0)
        if rs:
            out[name] = (float(np.median(rs)), rs)
    return out


def best_estimator(captures):
    """The estimate whose median per-capture r is best where it is at least MIN_R (None: the clunk is fixed), and all."""
    r = estimator_r(captures)
    best = max(r, key=lambda k: r[k][0], default=None)
    return (best if best is not None and r[best][0] >= MIN_R else None), r


def ring_passes(events, road, shuffles=2000):
    """(passes, event rate, random rate, p): the share of event windows that rang against random stretches', and a shuffle
    test (the flags' labels permuted); passes with RING_RATE, RING_GAIN and p under 0.01. None where too few windows."""
    if len(events) < MIN_SHIFTS or len(road) < MIN_ROAD:
        return None
    a, b = np.array(events, float), np.array(road, float)
    observed = a.mean() - b.mean()
    pool, rng, more = np.concatenate([a, b]), np.random.RandomState(1), 0
    for _ in range(shuffles):
        rng.shuffle(pool)
        more += pool[:len(a)].mean() - pool[len(a):].mean() >= observed
    p = (more + 1) / (shuffles + 1)
    return (a.mean() >= RING_RATE and a.mean() >= RING_GAIN * b.mean() and p < 0.01), a.mean(), b.mean(), p


def ring_result(game, kind, events, road):
    r = ring_passes(events, road)
    if r is None:
        return '%-9s %-5s too few windows (%d events, %d random)' % (game, kind, len(events), len(road))
    return '%-9s %-5s rang after %4.1f %% of %d events, %4.1f %% of %d random stretches, shuffle p %.4f: %s' % (
        game, kind, 100 * r[1], len(events), 100 * r[2], len(road), r[3], 'PLAYS' if r[0] else 'none')


def step_result(game, captures):
    pick, r = best_estimator(captures)
    return '%-9s median per-capture r of the played clunk with the later jolt: %s -> %s' % (
        game, ', '.join('%s %.2f (%s)' % (k, v[0], ' '.join('%.2f' % x for x in v[1])) for k, v in r.items()) or 'no accel channel',
        pick or 'fixed clunk')


def timing_result(game, events):
    """The clunk's delay from the gear change, and the shifts left without one (none should be)."""
    sh = [e for e in events if e['kind'] == 'shift']
    done = [e for e in sh if e.get('delay') is not None]
    if not done:
        return '%-9s no clunk (%d shifts)' % (game, len(sh))
    d = np.array([e['delay'] for e in done])
    return '%-9s %d shifts: clunk delay median %.3f s p90 %.3f s max %.3f s; silent shifts %d' % (
        game, len(sh), np.median(d), np.percentile(d, 90), d.max(), len(sh) - len(done))


def main():
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('captures', nargs='*')
    p.add_argument('--engine', type=float, default=100.0)
    p.add_argument('--traction', type=float, default=100.0)
    p.add_argument('--shifts', action='store_true', help='list every shift and lash clunk')
    p.add_argument('--fast', action='store_true', help='the shifts only (no waveform, traction or motor shares)')
    p.add_argument('--engine-bands', action='store_true', help="per capture, the engine's felt level (mm/s at the body) per rpm band on the pad and on the Switch before and after the engine law, at the calibrated crossover (needs the stored calibration of the Switch)")
    p.add_argument('--cylinders', type=int, default=None, help='--engine-sweep: the engine synthetic engine\'s cylinders (default 4)')
    p.add_argument('--redline', type=float, default=None, help='--engine-sweep: its redline in rpm (default 8500)')
    p.add_argument('--engine-orders', action='store_true', help='the engine order chosen per car and the share of its rpm range played 1:1, for common engines')
    p.add_argument('--engine-sweep', action='store_true', help="no capture: the same table for a synthetic engine (4 cylinders, idle 900, redline 8500, full throttle) from 900 to 8000 rpm, and what the right actuator alone plays (an event on the left)")
    p.add_argument('--plausible', action='store_true', help='the protection with the stand-in calibration even where one is stored')
    p.add_argument('--weak-full', type=float, default=WEAK_FULL, help="the stand-in's weak motor at full, as a share of the strong one's (default: from the 2026-12-08 bursts)")
    args = p.parse_args()
    if not args.captures and not args.engine_sweep and not args.engine_orders:
        p.error('name a capture, --engine-sweep or --engine-orders')
    os.makedirs(os.path.dirname(LOG), exist_ok=True)
    with open(LOG, 'w') as log:
        def out(line):
            print(line)
            log.write(line + '\n')
        pooled, evs = {}, {}
        if args.engine_orders:
            engine_orders(calibrated(args.plausible, args.weak_full), out)
        if args.engine_sweep:
            engine_sweep(calibrated(args.plausible, args.weak_full), out, args.cylinders, args.redline)
        for c in args.captures:
            game, flags, events = run(tools.capture_path(c), args.engine / 100.0, args.traction / 100.0, out, args.shifts, args.fast,
                                      calibrated(args.plausible, args.weak_full), args.engine_bands)
            evs.setdefault(game, []).append(events)
            for kind, values in flags.items():
                pooled.setdefault(game, {}).setdefault(kind, []).extend(values)
        out('ring test per game (does the acceleration band ring after the event more often than at random stretches of driving?)')
        for game, kinds in sorted(pooled.items(), key=lambda kv: str(kv[0])):
            for kind in ('shift', 'lash'):
                out('  %s' % ring_result(game, kind, kinds.get(kind, []), kinds.get('road', [])))
        out('each causal estimate against the game\'s real jolt (Pearson r over the shifts):')
        for game in sorted(evs, key=str):
            out('  %s' % step_result(game, evs[game]))
        out('clunk timing, with the shipped table (oversteer/seat_shaker_games.py):')
        for game in sorted(evs, key=str):
            out('  %s' % timing_result(game, [e for c in evs[game] for e in c]))


if __name__ == '__main__':
    main()
