#!/usr/bin/env python3
"""The seat shaker's synth (oversteer/seat_shaker.py) over a recording: no device is touched.

    scripts/seat-shaker-check.py CAPTURE [CAPTURE ...] [--engine PCT] [--traction PCT] [--shifts]

Per capture: the engine's firing frequency range (5th to 95th percentile and the extremes while the engine runs), the share of
time each motor is above its start threshold, and the share of time each traction source fires (spin, lock, abs, slide), in
all of the drive, on launches (speed under 12 m/s, throttle over 0.8), under braking (brake over 0.3) and in steady cruising
(speed over 15 m/s, speed within 0.3 m/s over the second before and after, throttle under 0.6, no brake, which must stay quiet).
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

LOG = os.path.expanduser('~/.cache/seat-shaker-check/latest.log')
FIRE = 0.05                 # a traction source's target amplitude at which it counts as firing
STEP_GAIN = 2.0             # the shifts' median step over the random stretches' that shows a game's jolt (clear of its noise)
RING_GAIN = 2.0             # a game rings after its events this many times as often as at random stretches
RING_RATE = 0.25            # and after at least this share of them
MIN_SHIFTS, MIN_ROAD = 8, 20


def run(path, engine, traction, out, listing=False, fast=False):
    meta, samples = ffb_benchmark._walk(path)
    synth, mapper = ss.Synth(), ss.ErmMapper()
    synth.set_levels(engine, traction)
    flags = {'shift': [], 'lash': [], 'road': [], 'stepshift': [], 'steproad': []}
    synth.line.sink = lambda kind, ok: flags[kind].append(ok if kind.startswith('step') else bool(ok))
    rows = []
    last_t = None
    seen, events, kept, game = 0, [], {}, None
    for t, s in samples:
        game = game or getattr(s, 'game', None)
        if last_t is not None:
            dt = min(max(t - last_t, 0.0), 0.2)
            n = int(round(dt * ss.RATE))
        else:
            n = 0
        last_t = t
        synth.update(ss.Frame(ss.frame_of(s)))          # what the shaker process sees, not the Sample
        if synth.line.ratios():
            kept = synth.line.ratios()
        if synth.line.count != seen:
            events.extend(list(synth.line.events)[-(synth.line.count - seen):])
            seen = synth.line.count
        if fast:                                         # the shifts only: the clock is all the render gives them
            synth._clock += n / ss.RATE
            continue
        strong, weak = mapper.feed(synth.render(n)) if n else (mapper.p[0] ** 0.5, mapper.p[1] ** 0.5)
        tg = synth.target
        rows.append((t, s.speed or 0.0, s.throttle or 0.0, s.brake or 0.0, synth.engine_hz,
                     *mapper.magnitudes(strong, weak),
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


def jolt_passes(shifts, road, shuffles=2000):
    """(passes, shifts' median step, random median, p, gain): the same step (0.3 s from a gear change, and from a random
    start) at shifts against random stretches of driving; passes with STEP_GAIN and a shuffle p under 0.01."""
    if len(shifts) < MIN_SHIFTS or len(road) < MIN_ROAD:
        return None
    a, b = np.array(shifts), np.array(road)
    observed = np.median(a) - np.median(b)
    pool, rng, more = np.concatenate([a, b]), np.random.RandomState(1), 0
    for _ in range(shuffles):
        rng.shuffle(pool)
        more += np.median(pool[:len(a)]) - np.median(pool[len(a):]) >= observed
    p = (more + 1) / (shuffles + 1)
    gain = np.median(a) / max(np.median(b), 1e-6)
    return gain >= STEP_GAIN and p < 0.01, np.median(a), np.median(b), p, gain


def ring_result(game, kind, events, road):
    r = ring_passes(events, road)
    if r is None:
        return '%-9s %-5s too few windows (%d events, %d random)' % (game, kind, len(events), len(road))
    return '%-9s %-5s rang after %4.1f %% of %d events, %4.1f %% of %d random stretches, shuffle p %.4f: %s' % (
        game, kind, 100 * r[1], len(events), 100 * r[2], len(road), r[3], 'PLAYS' if r[0] else 'none')


def step_result(game, shifts, road):
    r = jolt_passes(shifts, road)
    if r is None:
        return '%-9s too few (%d shifts, %d random)' % (game, len(shifts), len(road))
    return '%-9s shifts median %.2f (%d, p90 %.2f), random %.2f (%d), x%.1f, shuffle p %.4f: %s' % (
        game, r[1], len(shifts), np.percentile(shifts, 90), r[2], len(road), r[4], r[3],
        'sized by the game\'s jolt' if r[0] else 'fixed small clunk')


def timing_result(game, events):
    """The clunk's delay from the gear change against the jolt's own peak (shifts the game's jolt sized)."""
    sized = [e for e in events if e['kind'] == 'shift' and e.get('size') is not None]
    if not sized:
        return '%-9s no clunk sized by a jolt (%d shifts)' % (game, sum(e['kind'] == 'shift' for e in events))
    d = np.array([e['delay'] for e in sized])
    pk = np.array([e['peak_dt'] for e in sized if e.get('peak_dt') is not None])
    return '%-9s %d jolt-sized clunks of %d shifts: delay median %.3f s p90 %.3f s; jolt peak median %.3f s p90 %.3f s' % (
        game, len(sized), sum(e['kind'] == 'shift' for e in events), np.median(d), np.percentile(d, 90),
        np.median(pk) if len(pk) else float('nan'), np.percentile(pk, 90) if len(pk) else float('nan'))


def main():
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('captures', nargs='+')
    p.add_argument('--engine', type=float, default=100.0)
    p.add_argument('--traction', type=float, default=100.0)
    p.add_argument('--shifts', action='store_true', help='list every shift and lash clunk')
    p.add_argument('--fast', action='store_true', help='the shifts only (no waveform, traction or motor shares)')
    args = p.parse_args()
    os.makedirs(os.path.dirname(LOG), exist_ok=True)
    with open(LOG, 'w') as log:
        def out(line):
            print(line)
            log.write(line + '\n')
        pooled, evs = {}, {}
        for c in args.captures:
            game, flags, events = run(tools.capture_path(c), args.engine / 100.0, args.traction / 100.0, out, args.shifts, args.fast)
            evs.setdefault(game, []).extend(events)
            for kind, values in flags.items():
                pooled.setdefault(game, {}).setdefault(kind, []).extend(values)
        out('ring test per game (does the acceleration band ring after the event more often than at random stretches of driving?)')
        for game, kinds in sorted(pooled.items(), key=lambda kv: str(kv[0])):
            for kind in ('shift', 'lash'):
                out('  %s' % ring_result(game, kind, kinds.get(kind, []), kinds.get('road', [])))
        out('acceleration step at shifts against random stretches (median m/s2, shuffle test of the medians):')
        for game, kinds in sorted(pooled.items(), key=lambda kv: str(kv[0])):
            out('  %s' % step_result(game, kinds.get('stepshift', []), kinds.get('steproad', [])))
        out('clunk timing against the jolt, with the shipped table (oversteer/seat_shaker_games.py):')
        for game in sorted(evs, key=str):
            out('  %s' % timing_result(game, evs[game]))


if __name__ == '__main__':
    main()
