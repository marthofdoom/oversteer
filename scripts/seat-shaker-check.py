#!/usr/bin/env python3
"""The seat shaker's synth (oversteer/seat_shaker.py) over a recording: no device is touched.

    scripts/seat-shaker-check.py CAPTURE [CAPTURE ...] [--engine PCT] [--traction PCT] [--shifts]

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
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import ffb_benchmark  # noqa: E402
import ffb_tools as tools  # noqa: E402
from oversteer import seat_shaker as ss  # noqa: E402
from oversteer import seat_shaker_cal  # noqa: E402
from oversteer import seat_shaker_hd as sh  # noqa: E402
from oversteer import seat_shaker_process as sp  # noqa: E402

LOG = os.path.expanduser('~/.cache/seat-shaker-check/latest.log')
FIRE = 0.05                 # a traction source's target amplitude at which it counts as firing
MIN_R = 0.7                 # the correlation with the game's real jolt at which an estimate sizes its clunk
RING_GAIN = 2.0             # a game rings after its events this many times as often as at random stretches
RING_RATE = 0.25            # and after at least this share of them
MIN_SHIFTS, MIN_ROAD = 8, 20
PAD = (0x054c, 0x09cc)        # the motor starts the magnitudes are reported with: the recommended setup's DualShock 4
STARTS = (ss.erm_start(PAD, 0), ss.erm_start(PAD, 1))


class Rig:
    """A pad as the sharing sees it (curves, transfer), the Switch's limits, and where they come from."""

    def __init__(self, starts, curves, transfer, limits, source):
        self.starts, self.curves, self.transfer, self.limits, self.source = starts, curves, transfer, limits, source


WEAK_FULL = 0.5             # the stand-in's weak motor at full, as a share of the strong one's vibration
ONSET = (160.0, 0.8)        # the stand-in's Switch: its response stops being linear from this amplitude at its resonance


def plausible(weak_full=WEAK_FULL):
    """A stand-in calibration, for the sharing's behaviour where none is stored. Each motor: its shipped start, and a
    vibration that grows with the square of its speed, the speed rising in a line from half the start (a motor's
    eccentric mass: force goes with speed squared). The Switch at full amplitude over the strong motor at full: 1 at
    the shipped crossover, rising with the square of the frequency to its resonance at 160 Hz (an actuator under its
    resonance), flat from there. Its response stops being linear from ONSET. None of these is measured."""
    curves = []
    for start, full in zip(STARTS, (1.0, weak_full)):
        points = [start + k * (1.0 - start) / 8.0 for k in range(9)]
        curves.append(ss.clean_curve([[m, full * ((m - 0.5 * start) / (1.0 - 0.5 * start)) ** 2] for m in points]))
    transfer = tuple((hz, min(hz, 160.0) ** 2 / ss.SPLIT_HZ ** 2) for hz in (41.0, 57.0, 80.0, 113.0, 160.0, 320.0))
    limits = sh.clean_limits([[80.0, None], [ONSET[0], sh.LIMIT_MARGIN * ONSET[1]], [320.0, None]])
    return Rig(STARTS, tuple(curves), transfer, limits,
               'a stand-in, not a measurement: starts %.3f/%.3f, vibration with speed squared, weak motor %.1f of the strong at full, '
               'Switch equal to the strong motor at %d Hz rising with frequency squared to 160 Hz, not linear from %.1f at %d Hz'
               % (STARTS[0], STARTS[1], weak_full, ss.SPLIT_HZ, ONSET[1], ONSET[0]))


def calibrated(stand_in=False, weak_full=WEAK_FULL):
    """The stored calibration of the first rumble pad (with its Switch controller's transfer and limits where both
    were calibrated), else the stand-in."""
    data = seat_shaker_cal.load()
    devices = data.get('devices') or {}
    for key, item in () if stand_in else devices.items():
        if isinstance(item, dict) and item.get('kind') == 'erm' and any(seat_shaker_cal.erm_curves(item)):
            curves, starts = seat_shaker_cal.erm_curves(item), seat_shaker_cal.erm_starts(item)
            limits = next((seat_shaker_cal.hd_limits(i) for i in devices.values() if isinstance(i, dict) and i.get('kind') == 'hd'), ())
            return Rig(tuple(c[0][0] if c else (v if v is not None else d) for c, v, d in zip(curves, starts, STARTS)), curves,
                       seat_shaker_cal.pair_ratios(data, key), limits, 'the stored calibration of %s (%s)' % (item.get('name'), item.get('date')))
    return plausible(weak_full)


class Shared:
    """One drive through the pad's guards with the load shared, as the shaker process does it with a pad and the
    Switch controller both open: its own synth, each part split at the crossover (the pad: the low share on its strong
    motor, the Switch: the high share), then the guards, the other motor, the Switch's low band."""

    def __init__(self, rig, engine=1.0, traction=1.0):
        self.rig, self.guards, self.on = rig, (ss.DutyGuard(), ss.DutyGuard()), [False, False]
        self.synth, self.xo = ss.Synth(), ss.ErmMapper(split=ss.SPLIT_HZ)
        self.synth.set_levels(engine, traction)
        self.mapper = sh.HdMapper(compensate=True, limits=rig.limits)
        self.heat, self.square, self.asked = [0.0, 0.0], [0.0, 0.0], [0.0, 0.0]
        self.time = self.playing = self.engaged = self.whole = self.short = 0.0
        self.hd_square = self.hd_moved = 0.0

    def step(self, frame, t, n):
        rig, synth, dt = self.rig, self.synth, n / ss.RATE
        synth.idle_time = lambda: t
        synth.update(frame)
        if not n:
            return
        waves, gains = synth.render_parts(n), ss.part_gains(synth.parts, ss.SPLIT_HZ)
        mix = [[sum(gains[p][k] * waves[p][i] for p in names) for i in range(n)]
               for names in (ss.ENGINE_PARTS, ss.TRACTION_PARTS) for k in (0, 1)]
        amplitudes = ss.route_magnitudes(self.xo.feed_split(*mix), 'low')
        parts = synth.parts
        wanted = [ss.ErmMapper.magnitude(a, self.on[i], rig.starts[i], rig.curves[i]) for i, a in enumerate(amplitudes)]
        self.on[:] = [v > 0.0 for v in wanted]
        m, info = ss.share_load(wanted, self.guards, rig.curves, dt)
        side = self.mapper.bands(parts, t, 'high', ss.SPLIT_HZ)[0]
        self.time += dt
        if any(wanted):
            self.playing += dt
        if info['engaged']:
            missing = sp._missing(rig, info)
            if missing > 0.0 and rig.transfer:
                before = side
                side, missing = sh.take_load(side, missing, rig.transfer, ss.content_hz(parts), rig.limits)
                self.hd_moved += dt * (side != before)
            short = sp._shortfall(rig, info, missing)
            self.engaged += dt
            self.whole += dt * (short <= sp.PRESERVED)
            self.short += dt * short
        for i in (0, 1):
            self.heat[i] = max(self.heat[i], self.guards[i].heat)
            self.square[i] += m[i] * m[i] * dt
            self.asked[i] += wanted[i] * wanted[i] * dt
        if side is not None:
            self.hd_square += (side[1] ** 2 + side[3] ** 2) * dt

    def lines(self):
        t, playing, engaged = max(self.time, 1e-9), max(self.playing, 1e-9), self.engaged
        yield '  with %s:' % self.rig.source
        yield ('    a guard engaged %.2f %% of the playing time; of that the vibration was made up in full %.1f %%, mean shortfall %.1f %% '
               '(the Switch took load %.1f %% of it); over the whole playing time %.3f %% of the vibration is missing'
               % (100.0 * engaged / playing, 100.0 * self.whole / max(engaged, 1e-9), 100.0 * self.short / max(engaged, 1e-9),
                  100.0 * self.hd_moved / max(engaged, 1e-9), 100.0 * self.short / playing))
        yield '    ' + '  '.join('%s motor: mean square %.3f over the drive (asked %.3f), highest %.0f s mean square %.2f of the limit %.2f'
                                 % (name, self.square[i] / t, self.asked[i] / t, ss.DutyGuard.TAU, self.heat[i], ss.DutyGuard.LIMIT)
                                 for i, name in enumerate(('strong', 'weak')))
        yield ('    Switch: mean square amplitude %.3f over the drive, an amplitude limit held %.2f %% of its playing passes'
               % (self.hd_square / t, 100.0 * self.mapper.held / max(self.mapper.passes, 1)))


def run(path, engine, traction, out, listing=False, fast=False, rig=None):
    meta, samples = ffb_benchmark._walk(path)
    synth, mapper = ss.Synth(), ss.ErmMapper()
    synth.set_levels(engine, traction)
    flags = {'shift': [], 'lash': [], 'road': []}
    synth.line.sink = lambda kind, ok: flags[kind].append(bool(ok))
    rows = []
    last_t = None
    guards, heat = (ss.DutyGuard(), ss.DutyGuard()), [0.0, 0.0]
    shared = Shared(rig or calibrated(), engine, traction)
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
    for line in shared.lines():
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
    p.add_argument('captures', nargs='+')
    p.add_argument('--engine', type=float, default=100.0)
    p.add_argument('--traction', type=float, default=100.0)
    p.add_argument('--shifts', action='store_true', help='list every shift and lash clunk')
    p.add_argument('--fast', action='store_true', help='the shifts only (no waveform, traction or motor shares)')
    p.add_argument('--plausible', action='store_true', help='the protection with the stand-in calibration even where one is stored')
    p.add_argument('--weak-full', type=float, default=WEAK_FULL, help="the stand-in's weak motor at full, as a share of the strong one's")
    args = p.parse_args()
    os.makedirs(os.path.dirname(LOG), exist_ok=True)
    with open(LOG, 'w') as log:
        def out(line):
            print(line)
            log.write(line + '\n')
        pooled, evs = {}, {}
        for c in args.captures:
            game, flags, events = run(tools.capture_path(c), args.engine / 100.0, args.traction / 100.0, out, args.shifts, args.fast,
                                      calibrated(args.plausible, args.weak_full))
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
