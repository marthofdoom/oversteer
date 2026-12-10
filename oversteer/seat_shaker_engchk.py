"""Seat shaker engine check (scripts/seat-shaker-calibrate.py --engine-check): a seated baseline of what the shaker's own engine
synth gives at the body, per output configuration, read on the phone.

You sit on the chair with the phone under you (as in the seated calibration). The engine is the shaker's own synth, run offline on
synthetic frames (rpm steps from idle to 8000, full throttle, plus idle at closed throttle, the generic torque curve because no
torque is sent), through the same mapping the shaker's process uses with the app's settings (engine level, crossover, strengths)
and the stored calibration (floors, limits, response curves, knees). The routing is today's: with a pad and the Switch both open, the
pad plays what is under the crossover and the Switch what is over it (seat_shaker_process.route_outputs). Each rpm is played in:

  both   the Switch's two actuators (its share of the mix), as the chain plays them: with the engine law (a stored per-side sweep with a usable band: the
         default) the engine tone of seat_shaker_engine, the same on both; without it (or --engine-legacy) the old chain, the engine at its own pitch
  right  the right actuator alone: with the law the engine as it is while an event takes the left (the amplitude that makes up the loss, within the
         right's limit); legacy: the same per-actuator amplitude as both (no compensation: what one side gives)
  left   the left actuator alone, the amplitude of both
  pad    the pad alone (its share of the mix)
  mix    the pad and both actuators together, as in a game

Not modelled: the pad's kick-start and the Switch's onset hold, the hand-back between outputs (a guard that is not engaged does nothing
in a 1.4 s hold), the Switch's sag watch.

Hard rules: every hold at most HOLD_S (1.4 s, under MAX_ON), the pad's motors rest at least as long as they ran, the weak motor 0 or
0.75 to 1.0, nothing over the stored amplitude limits or AMP_CEILING, silence in a finally. Nothing is stored in the calibration file;
the phone's raw record and the schedule go to ~/.cache/seat-shaker-calibrate/engine-check-<date>.npz, --reanalyse reads them again.
The phone is aligned by the schedule alone (seat_shaker_phone.align_schedule, strict): a record the schedule cannot place is refused."""
import logging
import math
import os
import signal
import time

from . import seat_shaker as ss
from .seat_shaker_engine import PeakFollower
from . import seat_shaker_cal as cal
from . import seat_shaker_calrun as run
from . import seat_shaker_phone as phone_module

_QUIET = logging.getLogger('seat_shaker_engchk.quiet')       # (the law's one-line notes are not repeated per row)
_QUIET.propagate = False
KIND = 'engine-check'
CONFIGS = ('both', 'right', 'left', 'pad', 'mix')
LABELS = {'both': "Switch both", 'right': "Switch right", 'left': "Switch left", 'pad': "pad only", 'mix': "pad + Switch"}
RPMS = (900.0, 1500.0, 2100.0, 2800.0, 3500.0, 4200.0, 4900.0, 5600.0, 6300.0, 7000.0, 7600.0, 8000.0)     # full throttle, idle to 8000
IDLE_RPM = 900.0                                    # the car's idle (sent as idle_rpm), and the closed-throttle row
MAX_RPM = 8500.0                                    # the car's limit (sent as max_rpm): 8000 is under the limiter's cuts, which a steady hold would average
CYLINDERS = 4                                       # the synth's default (seat_shaker.CYLINDERS_DEFAULT): the firing frequency is rpm / 60 x cylinders / 2
HOLD_S = 1.4                                        # s of drive (under MAX_ON)
HD_REST_S = HOLD_S                                  # s after a Switch-only hold (the actuator rings for about 0.6 s; as long as the pad's, so every hold has the same quiet before it)
ERM_REST_S = max(run.SEATED_ERM_OFF, HOLD_S)        # s after a hold that drives the pad: at least as long as it ran
READ = (0.3, 0.1)                                   # s into a hold the reading starts, and s before its end it stops
REST_AT = (0.85, 1.15)                              # s after a hold (every rest is 1.4 s) the rest's noise is read over
READ_PAD = (0.8, 0.1)                               # the same for a hold that drives the pad (its motors are slow to settle): the last 0.5 s
FILTER_HZ = 200.0                                   # Hz: over it the phone's sensor filter makes the absolute mg uncertain (ratios within one rpm are fine)
PASSES = 110                                        # 10 ms passes the synth runs for a row (the process's pass: 10 points at 1000 Hz)
KEEP = 50                                           # of which the last ones are averaged (the idle lope, a rhythm: a hold holds their mean)
BLOCK = 10
ONSET_EVENT = 0.9                                   # the strong motor's magnitude of the event whose onset is read (a big jolt)
ONSET_ENGINE = 0.4                                  # and where the pad's engine is not known, the magnitude it is already turning at
ONSET_SEG_S = 0.7                                   # s of each segment of an onset step (a run of two is HOLD_S: under MAX_ON)
ONSET_REST_S = HOLD_S                               # s of rest after an onset step (at least the run, the duty rule)
ONSET_STEP_S = 0.005                                # s between the points of the phone's onset envelope
ONSET_WINDOW_S = 0.02                               # s of each of its windows
LOW_SHARE = 0.8                                     # right-only under this share of both: reported
LEAD_S = run.REST_S                                 # the opening rest
TAIL_S = 2.0                                        # s of rest after the last hold (the phone's record ends in silence)
PHONE_S = 6.0                                       # s the phone's start, its rest and its fetch take besides


def engine_frame(rpm, throttle):
    """A synthetic Sample the synth takes: the engine only (no wheels, no torque: the synth's generic torque curve), gear 3 (0 at closed throttle: unloaded)."""
    f = ss.Frame()
    f.rpm, f.max_rpm, f.idle_rpm, f.throttle, f.brake = rpm, MAX_RPM, IDLE_RPM, throttle, 0.0
    f.gear, f.cylinders, f.running, f.car, f.game = (3 if throttle > 0.0 else 0), CYLINDERS, True, 'engine-check', 'engine-check'
    return f


class Chain:
    """The shaker's mapping from synthetic frames to the outputs, as the process runs it: Synth -> pad_feed / HdMapper.bands -> the pad's response curves,
    weak motor rule and DutyGuards. `settings` (run.shaker_settings), `pad` a seat_shaker_process.PadOutput (or anything with its attributes) or None,
    `hd_item` the Switch controller's stored calibration or None (the shipped defaults then)."""

    def __init__(self, settings, pad=None, hd_item=None, legacy=False):
        from .seat_shaker_hd import AMP_CEILING, HdMapper, amp_limit
        from .seat_shaker_process import clean_strengths, engine_law, rig_slope, route_outputs
        self.settings, self.pad = settings, pad
        self.split = float(settings['crossover'])
        strengths = clean_strengths(settings.get('strengths'))
        pad_id = next((o for o in settings.get('outputs') or () if o.startswith('pad:')), 'pad:')
        self.pad_scale, self.hd_scale = strengths.get(pad_id, 1.0), strengths.get('hd', 1.0)
        self.pad_route, self.hd_route = route_outputs(pad is not None, True)
        self.slope = rig_slope([pad]) if pad is not None else None
        self.law = None if legacy or not hd_item else engine_law(hd_item, log=_QUIET, split=self.split)
        self.mapper = self._mapper(hd_item)
        self.solo = self._mapper(hd_item)                 # the same, the engine on the right actuator alone (what an event that takes the left leaves)
        self.solo.left_pin = 0.0
        self.ceiling = AMP_CEILING
        self.limit = lambda hz: min(amp_limit(self.mapper.limits, hz), AMP_CEILING)
        right = cal.hd_limits(hd_item, side='right')
        self.limit_right = lambda hz: min(amp_limit(right, hz), AMP_CEILING)

    def _mapper(self, hd_item):
        from .seat_shaker_hd import HdMapper
        mapper = HdMapper(compensate=True, floors=cal.hd_floors(hd_item), limits=cal.hd_limits(hd_item))
        mapper.shares = cal.hd_knees(hd_item)
        mapper.cap = cal.demand_cap('hd', hd_item) if hd_item else 1.0
        mapper.slope = self.slope
        if self.law is not None:
            mapper.law = self.law
            self.law.slope = self.slope or self.law.own_slope
        return mapper

    def row(self, rpm, throttle):
        """{'rpm', 'throttle', 'hz' (the firing frequency), 'played' (Hz the low band plays or None), 'side' [low Hz, low amp, high Hz, high amp] or None (the
        Switch's silent), 'cap' (the most its low band may be asked at that frequency: the stored limit or AMP_CEILING), 'pad' [strong, weak] or None}
        for the engine held at `rpm` and `throttle`."""
        from .seat_shaker_process import _laws
        synth = ss.Synth()
        synth.set_levels(self.settings['engine'] / 100.0, self.settings['traction'] / 100.0)
        if self.law is not None:
            synth.order_hook = lambda cyl, idle, top, car: self.law.order_for(cyl, idle, top, car, pad=self.pad is not None)
        frame = engine_frame(rpm, throttle)
        pad, xo = self.pad, None
        clunk_high = pad is not None and not getattr(pad, 'clunk', True)         # (measured: too short for that pad's motor)
        self.mapper.clunk_high = clunk_high
        weak, on, guards = ss.WeakDrive(), [False, False], (ss.DutyGuard(), ss.DutyGuard(minimum=ss.WEAK_MIN))
        if pad is not None:
            xo = ss.ErmMapper(split=self.split)
            xo.cap = pad.xmax or 1.0
        sides, pads, pairs, solos = [], [], [], []
        self.mapper.follow, self.solo.follow = (PeakFollower(), PeakFollower()), (PeakFollower(), PeakFollower())
        self.mapper.reset_weak(); self.solo.reset_weak()
        self.solo.left_pin = 0.0
        for k in range(PASSES):
            if k % BLOCK == 0:
                synth.update(frame)                                   # (a packet every 100 ms: a game sends faster; the targets are the same)
            now = k * BLOCK / ss.RATE
            if pad is not None:
                gain = self.mapper.pad_engine_gain(synth.parts, self.hd_route, self.split) if self.law is not None else None
                amplitudes = ss.pad_feed(synth, xo, BLOCK, self.split, self.pad_route, clunk_high, gain)
            else:
                synth.render(BLOCK)
            pair = self.mapper.bands(synth.parts, now, self.hd_route, self.split, self.hd_scale)
            solo = self.solo.bands(synth.parts, now, self.hd_route, self.split, self.hd_scale)[1] if self.law is not None else pair[1]
            side = pair[1] if pair[1] is not None else pair[0]            # (the right: the engine's side; both are the same without the law)
            if pad is not None:
                a = ss.route_magnitudes(amplitudes, self.pad_route)
                m = [ss.ErmMapper.magnitude(a[i] * self.pad_scale, on[i], pad.starts[i], pad.curves[i], self.slope, pad.feel, pad.knee, pad.xmax) for i in (0, 1)]
                m[1] = ss.weak_motor(m[1], weak.step(synth.pad['spin'], self.pad_scale))
                on[:] = [v > 0.0 for v in m]
                curves = (pad.curves[0], ss.weak_curve(pad.curves[1]))
                m, _info = ss.share_load(m, guards, curves, BLOCK / ss.RATE, law=_laws(pad)[0], weak_min=ss.WEAK_MIN)
                ratio = ss.delivered_amplitude(m[0], pad.starts[0], pad.curves[0], self.slope, pad.feel, pad.knee, pad.xmax) / (a[0] * self.pad_scale) if a[0] * self.pad_scale > 0.0 else 0.0
                self.mapper.pad_ratio = self.solo.pad_ratio = ratio                 # (what the pad delivers of what it was asked: the Switch plays the rest)
                if k >= PASSES - KEEP:
                    pads.append(tuple(m))
            if k >= PASSES - KEEP:
                sides.append(side)
                pairs.append(pair)
                solos.append(solo)
        out = {'rpm': rpm, 'throttle': throttle, 'hz': rpm / 60.0 * CYLINDERS / 2.0, 'played': None, 'side': None, 'cap': None, 'pad': None}
        live = [s for s in sides if s is not None]
        if live and len(live) * 2 >= len(sides):
            hz, high_hz = live[-1][0], live[-1][2]
            low, high = (sum(s[1] for s in live) / len(live), sum(s[3] for s in live) / len(live))
            cap = self.limit(hz)
            out['cap'] = round(cap, 4)
            out['cap_right'] = round(self.limit_right(hz), 4)
            out['played'] = run.played_hz(hz, 'low')
            out['side'] = [hz, round(min(low, cap), 4), high_hz, round(min(high, self.limit(high_hz)), 4)]
            if self.law is not None:                      # (without the law the two sides are the side)
                out['left'], out['right'], out['solo'] = (_mean_side(items) for items in ([p[0] for p in pairs], [p[1] for p in pairs], solos))
        if pads:
            member = lambda i: sorted(m[i] for m in pads)[len(pads) // 2]       # (a member: the weak motor is 0 or 0.75 and up, never the mean of both)
            out['pad'] = [min(member(0), 1.0), min(member(1), 1.0)]
            if 0.0 < out['pad'][1] < ss.WEAK_MIN:
                out['pad'][1] = 0.0
        return out


def _mean_side(items):
    """The mean of the sides (low Hz, low amplitude, high Hz, high amplitude) that play (the last one's tones), or None where fewer than half do."""
    live = [i for i in items if i is not None]
    if not live or len(live) * 2 < len(items):
        return None
    return [live[-1][0], round(sum(i[1] for i in live) / len(live), 4), live[-1][2], round(sum(i[3] for i in live) / len(live), 4)]


def build_plan(chain, rpms=RPMS):
    """{'rows': [Chain.row], 'configs': the configurations that are played, 'steps': [{'row', 'config', 'hold', 'rest'}] in the order played}."""
    rows = [chain.row(rpm, 1.0) for rpm in rpms] + [chain.row(IDLE_RPM, 0.0)]
    configs = CONFIGS if chain.pad is not None else CONFIGS[:3]
    steps = []
    for i, row in enumerate(rows):
        for config in configs:
            uses_pad = config in ('pad', 'mix')
            side_on = row['side'] is not None and (row['side'][1] > 0.0 or row['side'][3] > 0.0)
            pad_on = row['pad'] is not None and any(row['pad'])
            if (config in ('both', 'right', 'left') and not side_on) or (config == 'pad' and not pad_on) or (config == 'mix' and not (side_on and pad_on)):
                continue                                          # (an all-zero command is neither played nor logged; a mix of one output repeats another configuration)
            steps.append({'row': i, 'config': config, 'hold': HOLD_S, 'rest': ERM_REST_S if uses_pad else HD_REST_S})
    return {'rows': rows, 'configs': list(configs), 'steps': steps, 'onsets': onset_steps(chain, rows)}


def onset_steps(chain, rows):
    """The pad's onset steps, [{'name', 'segments': [(strong magnitude, s)], 'rest'}], only with a pad: an event on the strong motor from rest, and the same while it is already
    turning at the engine's level (the middle rpm row's pad magnitude): the phone reads how long each takes to show (the pad's own start, erm_running of the interaction pass)."""
    if chain.pad is None:
        return []
    engine = next((r['pad'][0] for r in rows if r['rpm'] == 4900.0 and r['throttle'] and r.get('pad')), None) or ONSET_ENGINE
    return [{'name': 'rest', 'segments': [(ONSET_EVENT, ONSET_SEG_S)], 'rest': ONSET_REST_S},
            {'name': 'running', 'segments': [(min(engine, ONSET_EVENT - 0.05), ONSET_SEG_S), (ONSET_EVENT, ONSET_SEG_S)], 'rest': ONSET_REST_S}]


def plan_seconds(plan):
    """Seconds the whole check takes: the countdown, the opening rest, every hold and its rest, the tail, and the phone's start and fetch (PHONE_S)."""
    onsets = sum(sum(d for _m, d in o['segments']) + o['rest'] for o in plan.get('onsets') or ())
    return run.SEATED_COUNTDOWN_S + LEAD_S + sum(s['hold'] + s['rest'] for s in plan['steps']) + onsets + TAIL_S + PHONE_S


def commands(plan, step):
    """(strong, weak, pair) of a step as rig.hold takes them: pair (left, right) the Switch's sides ((low Hz, amp, high Hz, amp) or None each)."""
    row, config = plan['rows'][step['row']], step['config']
    side = tuple(row['side']) if row['side'] else None
    pad = row['pad'] or [0.0, 0.0]
    both = tuple(tuple(x) if x else None for x in (row.get('left') or side, row.get('right') or side))      # (what the chain plays on the two actuators: the same without the law)
    solo = tuple(row['solo']) if row.get('solo') else side                                                # (the right alone: the engine as it is with an event on the left)
    if config == 'both':
        return 0.0, 0.0, both
    if config == 'right':
        return 0.0, 0.0, (None, solo)
    if config == 'left':
        return 0.0, 0.0, (both[0], None)
    if config == 'pad':
        return pad[0], pad[1], None
    return pad[0], pad[1], both


def validate(plan, limit=None, weak_min=ss.WEAK_MIN):
    """The hard rules over the whole plan, before anything is played: ValueError at the first broken one. `limit` (Hz -> the most a Switch band may be asked, the
    stored limit and AMP_CEILING): None: AMP_CEILING."""
    from .seat_shaker_hd import AMP_CEILING
    limit = limit or (lambda hz: AMP_CEILING)
    for step in plan['steps']:
        strong, weak, pair = commands(plan, step)
        if step['hold'] > HOLD_S + 1e-9 or step['hold'] > run.MAX_ON:
            raise ValueError("a hold of {:.2f} s is over {:.1f} s".format(step['hold'], HOLD_S))
        if (strong or weak) and step['rest'] < step['hold'] - 1e-9:
            raise ValueError("the pad rests {:.2f} s after {:.2f} s of drive".format(step['rest'], step['hold']))
        if weak and not weak_min - 1e-9 <= weak <= 1.0:
            raise ValueError("the weak motor at {:.2f}: it is 0 or {:.2f} to 1.0".format(weak, weak_min))
        if not 0.0 <= strong <= 1.0:
            raise ValueError("the strong motor at {:.2f}".format(strong))
        for side in pair or ():
            if side is None:
                continue
            for hz, amp in ((side[0], side[1]), (side[2], side[3])):
                if amp > min(limit(hz), AMP_CEILING) + 1e-9:
                    raise ValueError("amplitude {:.3f} at {:.0f} Hz is over the stored limit or {:.2f}".format(amp, hz, AMP_CEILING))
    for step in plan.get('onsets') or ():
        run_s = sum(d for _m, d in step['segments'])
        if run_s > HOLD_S + 1e-9 or run_s > run.MAX_ON or step['rest'] < run_s - 1e-9 or any(not 0.0 <= m <= 1.0 for m, _d in step['segments']):
            raise ValueError("the onset step {} breaks the hard rules (a run of {:.2f} s, a rest of {:.2f} s)".format(step['name'], run_s, step['rest']))
    return plan


def play(rig, plan, out=print):
    """Play `plan` on `rig` (hold by hold; the rules are checked again at each hold). Returns (t_rest, [{'row', 'config', 'drive', 'window', 'rest'}]) on the rig's
    clock: the opening rest's start and each step's own times. The outputs are silenced where anything raises."""
    played = []
    try:
        t_rest = rig.hold(LEAD_S)
        for n, step in enumerate(plan['steps']):
            row = plan['rows'][step['row']]
            strong, weak, pair = commands(plan, step)
            if step['hold'] > HOLD_S + 1e-9 or ((strong or weak) and step['rest'] < step['hold'] - 1e-9) or (weak and weak < ss.WEAK_MIN - 1e-9):
                raise ValueError("a step breaks the hard rules: not played")
            t_on = rig.hold(step['hold'], strong, weak, pair=pair)
            read = READ_PAD if step['config'] in ('pad', 'mix') else READ
            t_off = rig.hold(step['rest'])
            played.append({'row': step['row'], 'config': step['config'], 'drive': [t_on, t_on + step['hold']],
                           'window': [t_on + read[0], t_on + step['hold'] - read[1]], 'rest': [t_off + REST_AT[0], t_off + REST_AT[1]]})
            if n % 13 == 12:
                out("  {} of {} holds played (rpm {:.0f})".format(n + 1, len(plan['steps']), row['rpm']))
        plan['onset_played'] = []
        for step in plan.get('onsets') or ():
            times = []
            for magnitude, seconds in step['segments']:
                times.append(rig.hold(seconds, magnitude, 0.0))
            plan['onset_played'].append({'name': step['name'], 'change': times[-1], 'end': times[-1] + step['segments'][-1][1], 'rest': rig.hold(step['rest']), 'running': len(times) > 1})
        rig.hold(TAIL_S)
    finally:
        run._silence(rig)
    return t_rest, played


def read(got, t_rest, plan, played, out=print):
    """The table from the aligned phone record `got` (phone_module.prepare): {'noise_mg', 'readings': {(row, config): mg or None}, 'why': {(row, config): text}}.
    Refuses (RuntimeError) a rest noise over cal.SEATED_NOISE_MAX_MG. A reading is the phone's high-passed RMS (cal.SEATED_HP_HZ) over the hold's window with the noise's
    power taken off, counted from cal.SEATED_SNR_MIN x the rest's noise; a hold whose rest afterwards is over the noise limit was moved on ('moved')."""
    stream = got['stream']
    opening = cal.rms(run._hp_cut(stream, t_rest + 0.2, t_rest + LEAD_S - 0.3, margin=0.0))      # (ends 0.3 s short: the first hold must not inflate it)
    if not opening:
        raise RuntimeError("the phone recorded no opening rest: nothing to read")
    noise_mg = 1000.0 * opening / cal.G
    out("  phone: {:.0f} Hz, noise at rest {:.2f} mg (over {:.0f} mg is refused)".format(got['rate'] or 0.0, noise_mg, cal.SEATED_NOISE_MAX_MG))
    run._noise_bounded(opening)
    readings, why = {}, {}
    with cal.seated_units(cal.seated_feel_mg()):
        for item in played:
            key = (item['row'], item['config'])
            level = cal.rms(run._hp_cut(stream, *item['window']))
            rest = cal.rms(run._hp_cut(stream, *item['rest'], margin=0.0)) or 0.0
            readings[key], why[key] = None, None
            if rest * 1000.0 / cal.G > cal.SEATED_NOISE_MAX_MG:
                why[key] = 'moved'
            elif level is None or not cal.measurable(level, opening):
                why[key] = 'noise'
            else:
                readings[key] = 1000.0 * cal.above(level, opening) / cal.G
    onsets = {item['name']: onset_times(stream, item['change'], item['end'], item.get('running'), noise_mg) for item in plan.get('onset_played') or ()}
    return {'noise_mg': noise_mg, 'readings': readings, 'why': why, 'rate': got['rate'], 'onsets': onsets}


def onset_times(stream, change, end, running, noise_mg):
    """(s to 10 %, s to 63 %, the level before and after in mg) of the way from the level before an event's onset at `change` to the level it settles at (the last
    0.25 s before `end`), from the phone's high-passed RMS in windows of ONSET_WINDOW_S every ONSET_STEP_S: the first window at each share of the step. None where it
    never shows (the step is under cal.SEATED_SNR_MIN x the noise, or the level never reaches the share)."""
    def level(t0, t1):
        value = cal.rms(run._hp_cut(stream, t0, t1, margin=0.0))
        return None if value is None else 1000.0 * value / cal.G
    after = level(end - 0.25, end - 0.02)
    before = level(change - 0.3, change - 0.05) if running else 0.0
    if after is None or before is None or after < cal.SEATED_SNR_MIN * noise_mg or after <= before:
        return None
    found = {}
    t = change - 0.04
    while t < end - 0.2 and len(found) < 2:
        value = level(t, t + ONSET_WINDOW_S)
        for share, key in ((0.1, 't10'), (0.63, 't63')):
            if key not in found and value is not None and value >= before + share * (after - before):
                found[key] = t + 0.5 * ONSET_WINDOW_S - change                  # (the window's middle against the command)
        t += ONSET_STEP_S
    return None if 't10' not in found else (found['t10'], found.get('t63'), before, after)


def _cell(result, key):
    mg = result['readings'].get(key)
    if mg is not None:
        return '{:6.1f}'.format(mg)
    return '{:>6}'.format({'moved': 'moved', 'noise': '<noise'}.get(result['why'].get(key), '-'))


def _ratio(num, den):
    return num / den if num is not None and den else None


def report(plan, result, out=print):
    """The table (rpm x configuration: the phone's mg at the body, the firing frequency) and the summary: right/both and left/both per rpm, where right alone is
    under LOW_SHARE of both, and how much of the shortfall the right actuator's amplitude headroom could make up (a linear response, which the calibration measured)."""
    rows, readings, rate = plan['rows'], result['readings'], result.get('rate')
    configs = plan['configs']
    out("Engine check, phone mg at the body (high-passed over {:.0f} Hz, the rest's noise {:.2f} mg taken off; '<noise' under {:.0f} x it, 'moved' where the rest after was over {:.0f} mg):".format(
        cal.SEATED_HP_HZ, result['noise_mg'], cal.SEATED_SNR_MIN, cal.SEATED_NOISE_MAX_MG))
    out("  {:>10} {:>7} {:>7} {:>6}  ".format('rpm', 'fire Hz', 'played', 'amp') + ' '.join('{:>6}'.format(c) for c in configs))
    for i, row in enumerate(rows):
        near = row['played'] is not None and rate and phone_module.tone_line(row['played'], rate)[1]
        high = row['played'] is not None and row['played'] > FILTER_HZ
        out("  {:>10} {:7.1f} {:>7} {:>6}  {}{}".format(
            '{:.0f}{}'.format(row['rpm'], ' idle' if not row['throttle'] else ''), row['hz'], '-' if row['played'] is None else '{:.1f}'.format(row['played']),
            '-' if row['side'] is None else '{:.3f}'.format(row['side'][1]), ' '.join(_cell(result, (i, c)) for c in configs),
            ("  + over {:.0f} Hz: the phone's sensor filter makes the absolute mg uncertain (ratios within the row are fine)".format(FILTER_HZ) if high else '')
            + ("  * near the phone's Nyquist or its rate: the phone's reading of a tone there is unreliable" if near else '')))
    law = plan.get('law')
    out("Summary ({}):".format("both: the engine law on both actuators; right: the right alone at the amplitude that makes up the loss, within its limit (the engine as it is while an event "
                              "takes the left); left: the left at the amplitude of both" if law else "per actuator amplitude is the same in both, right and left; no compensation"))
    out("  {:>10} {:>11} {:>11}  {}".format('rpm', 'right/both', 'left/both', '' if law else "right alone raised to its own stored limit (or AMP_CEILING): a conservative estimate, the line through zero"))
    short, made = [], []
    for i, row in enumerate(rows):
        a, b, c = (readings.get((i, k)) for k in ('both', 'right', 'left'))
        right, left = _ratio(b, a), _ratio(c, a)
        head = ''
        if not law and right is not None and row['side'] and row['side'][1] > 0.0 and row.get('cap_right') and b:
            factor = row['cap_right'] / row['side'][1]
            best = b * factor
            head = "cap {:.2f} over {:.3f}: x{:.2f} -> {:.1f} mg = {:.0f} % of both".format(row['cap_right'], row['side'][1], factor, best, 100.0 * best / a)
            if right < LOW_SHARE:
                made.append((row['rpm'], best / a))
        if right is not None and right < LOW_SHARE:
            short.append((row['rpm'], right))
        out("  {:>10} {:>11} {:>11}  {}".format('{:.0f}{}'.format(row['rpm'], ' idle' if not row['throttle'] else ''), '-' if right is None else '{:.2f}'.format(right),
                                                '-' if left is None else '{:.2f}'.format(left), head))
    if short and law:
        out("Right alone (with the loss made up) is under {:.0f} % of both at: {}".format(100.0 * LOW_SHARE, ', '.join('{:.0f} rpm ({:.0f} %)'.format(r, 100.0 * v) for r, v in short)))
    elif short:
        out("Right alone is under {:.0f} % of both at: {}".format(100.0 * LOW_SHARE, ', '.join('{:.0f} rpm ({:.0f} %)'.format(r, 100.0 * v) for r, v in short)))
        full = [r for r, share in made if share >= LOW_SHARE]
        out("  Its amplitude headroom (to its own stored limit or {:.1f}; a conservative estimate through zero) would bring it to {:.0f} % of both or more at: {}; not at: {}".format(
            plan.get('ceiling', 1.0), 100.0 * LOW_SHARE, ', '.join('{:.0f}'.format(r) for r in full) or "none",
            ', '.join('{:.0f}'.format(r) for r, _v in short if r not in full) or "none"))
    else:
        out("Right alone is at {:.0f} % of both or more at every rpm that was read.".format(100.0 * LOW_SHARE))
    for name, found in (result.get('onsets') or {}).items():
        label = "from rest" if name == 'rest' else "while already turning at the engine's level"
        if found is None:
            out("Pad onset {}: not read (under {:.0f} x the noise, or it never showed).".format(label, cal.SEATED_SNR_MIN))
        else:
            out("Pad onset {}: {:.0f} ms to 10 %, {} to 63 % of the step ({:.1f} -> {:.1f} mg).".format(
                label, 1000.0 * found[0], '-' if found[1] is None else '{:.0f} ms'.format(1000.0 * found[1]), found[2], found[3]))
    unread = sum(1 for why in result['why'].values() if why)
    if unread:
        out("{} of {} holds were not read ('<noise' or 'moved' in the table): they are left out of the ratios.".format(unread, len(result['why'])))


def _meta(plan, played, t_rest, settings, cap):
    return {'kind': KIND, 'plan': plan, 't_rest': t_rest, 'played': played, 'settings': {k: settings.get(k) for k in ('engine', 'traction', 'crossover', 'strengths', 'outputs')}, 'ceiling': cap}


def check(rig, settings, out=print, record=None, chain=None, countdown=None, legacy=False):
    """The engine check on `rig` (a run.Rig, or a test's): plan printed, the sit-still countdown, the phone started, the plan played, the record aligned by the
    schedule (strict) and read, the table printed. Nothing is stored in the calibration file. `record`: where the raw record and the schedule are saved.
    Returns (plan, result). RuntimeError (said by the caller) where the phone does not start, cannot be aligned, or the rest noise is over the limit."""
    if settings['engine'] <= 0:
        raise RuntimeError("the engine level is 0 % in the app: there is nothing to check")
    if not rig.has('hd'):
        raise RuntimeError("the engine check needs the Switch Pro Controller (its sides are the point)")
    chain = chain or Chain(settings, getattr(rig, 'erm', None) if rig.has('erm') else None, getattr(rig, 'hd_item', None), legacy=legacy)
    plan = validate(build_plan(chain), chain.limit)
    plan['ceiling'] = chain.ceiling
    plan['law'] = chain.law is not None
    if not plan['steps']:
        raise RuntimeError("the engine is silent at every step with these settings: nothing to play")
    seconds = plan_seconds(plan)
    out("Engine check plan: {} rpm steps (900 to 8000 at full throttle, and idle at closed throttle) x {} configurations ({}), {} holds of {:.1f} s: about {}".format(
        len(plan['rows']) - 1, len(plan['configs']), ', '.join(LABELS[c] for c in plan['configs']), len(plan['steps']), HOLD_S, run._minutes(seconds)))
    out("  the app's settings: engine {} %, crossover {:.0f} Hz, strengths {}; routing: pad {}, Switch {}; the generic torque curve (no torque is sent), {} cylinders; the Switch's engine: {}".format(
        settings['engine'], chain.split, ', '.join('{} {} %'.format(k, v) for k, v in sorted((settings.get('strengths') or {}).items())) or "all 100 %",
        chain.pad_route if chain.pad is not None else "none", chain.hd_route, CYLINDERS,
        "the engine law (a tone of its own in {:.0f} to {:.0f} Hz at the felt level; the right actuator, the left too: 'both' is what the shaker plays, 'right' the engine as it is "
        "with an event on the left)".format(*chain.law.band) if chain.law is not None else "the old chain (the engine at its own pitch on both actuators)"))
    out("Sit still on the chair, feet down, hands off the controllers and the wheel, the phone under you; starting in {:.0f} s".format(
        run.SEATED_COUNTDOWN_S if countdown is None else countdown))
    time.sleep(run.SEATED_COUNTDOWN_S if countdown is None else countdown)
    if not run._phone_begin(rig):
        raise RuntimeError("the phone did not start recording (check that phyphox is running with remote access on and the phone awake): nothing was played")
    t_rest, played = None, []
    try:
        t_rest, played = play(rig, plan, out)
    finally:
        run._silence(rig)
    phone = getattr(rig, 'phone', None)
    got = phone_module.attach(rig, {w: rig.stream(w) for w in ('erm', 'hd') if rig.stream(w) is not None}, out)
    started = getattr(phone, 'started', None)
    if record:
        run._seated_save(record, getattr(phone, 'last', None), started, [w for w in rig.drive_log if started and w[0] >= started[0]],
                         _meta(plan, played, t_rest, settings, chain.ceiling), out)
    if got is None:
        raise RuntimeError("the phone's record could not be aligned with what was played (see the lines above): refused, nothing is read; sit still and run it again")
    result = read(got, t_rest, plan, played, out)
    report(plan, result, out)
    return plan, result


def is_record(path):
    """Whether `path` is a saved engine check (its meta's kind); False for anything else or a file that cannot be read."""
    import json
    import numpy as np
    try:
        with np.load(path, allow_pickle=False) as z:
            return json.loads(str(z['meta'])).get('kind') == KIND
    except (OSError, ValueError, KeyError):
        return False


def reanalyse(path, out=print):
    """A saved engine check read again with today's code (the same strict alignment, the same reading and table). Nothing is played or stored. (plan, result)."""
    import json
    import numpy as np
    with np.load(path, allow_pickle=False) as z:
        data, meta = {'t': z['phone_t'], 'a': z['phone_a']}, json.loads(str(z['meta']))
    if meta.get('kind') != KIND:
        raise ValueError("{} is not an engine check's record".format(path))
    drives = [tuple(w) for w in meta['drives']]
    got = phone_module.prepare(data, None, drives, tuple(meta['started']) if meta.get('started') else None, out, strict=True)
    if got is None:
        raise RuntimeError("the record could not be aligned with the schedule: nothing to read")
    plan = meta['plan']
    played = [dict(p) for p in meta['played']]
    result = read(got, meta['t_rest'], plan, played, out)
    plan['ceiling'] = meta.get('ceiling', 1.0)
    report(plan, result, out)
    return plan, result


def reanalyse_main(path, out=print):
    """--reanalyse of an engine check: the table again; 0 or 1."""
    try:
        reanalyse(path, out)
    except (OSError, ValueError, RuntimeError, KeyError) as e:
        out("Stopped: {}.".format(e))
        return 1
    out("Nothing stored (the engine check never stores anything).")
    return 0


def main(args, found, phone_url, tools, out):
    """--engine-check from the command line (run.main's, after the controllers are found and the phone's address known). Returns the exit code."""
    if not phone_url:
        out("The engine check is read on the phone: give its address with --phone http://HOST:PORT or in the app's settings (see docs/seat-shaker.md).")
        return 2
    if not found.get('hd'):
        out("The engine check needs the Switch Pro Controller: tick it on the seat shaker page first.")
        return 2
    config_dir = (tools() if callable(tools) else tools).config_dir() if tools is not None else os.path.join(os.path.expanduser('~'), '.config', 'oversteer')
    settings = run.shaker_settings(config_dir)
    quiet = {which: (dict(target, imu=None) if target else None) for which, target in found.items()}        # (no controller sensor is read: the body damps them)
    hd_item = None
    try:
        from .seat_shaker_process import _calibration
        hd_item = _calibration(found['hd']['ids'], found['hd']['ids'][2])
    except Exception:
        pass
    if hd_item is None:
        out("The Switch Pro Controller has no stored calibration: the shipped defaults are used (no floors or limits).")
    record = os.path.join(os.path.dirname(run.LOG), time.strftime('engine-check-%Y%m%d-%H%M%S.npz'))
    rig = None

    def terminated(_signum, _frame):
        raise KeyboardInterrupt
    try:
        before = signal.signal(signal.SIGTERM, terminated)
    except ValueError:
        before = None
    try:
        rig = run.open_rig(quiet, out=out)
        rig.phone = phone_module.Phone(phone_url, out=out)
        rig.weak_min = run.SEATED_WEAK_MIN
        rig.hd_item = hd_item
        check(rig, settings, out, record=record, legacy=getattr(args, 'engine_legacy', False))
    except run.Busy as e:
        out("Stopped: {}".format(e))
        return 2
    except KeyboardInterrupt:
        out("Stopped; nothing stored.")
        return 130
    except (OSError, RuntimeError, ValueError) as e:
        out("Stopped: {}; nothing stored.".format(e))
        return 1
    finally:
        try:
            if rig is not None:
                rig.close()
                rig.gate.close()
        finally:
            if before is not None:
                signal.signal(signal.SIGTERM, before)
    out("Nothing stored in the calibration file (the engine check only measures).")
    logging.info("engine check record: %s", record)
    return 0
