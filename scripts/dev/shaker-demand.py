#!/usr/bin/env python3
"""The 99th percentile of what the shipped synth asks of each seat-shaker output, from real recordings (RBR and ACR).

    scripts/dev/shaker-demand.py [--per-game N] [--seconds S] [CAPTURE ...]

Each capture goes through the shipped synth as the shaker process sees it (strengths 100 %, as scripts/seat-shaker-check.py
does): the engine and traction parts split at the default crossover, the low share to the pad's two motors (route 'low'),
the high share to the Switch's two bands (route 'high', no compensation: the amplitude the synth commands, before any
calibration). Per output the p99 of the commanded amplitude over the time it is above its off threshold, and per part
(engine, traction). Prints the table to paste into seat_shaker_cal.DEMAND_P99_AMP and the log
~/.cache/seat-shaker-demand/latest.log. Without CAPTURE: up to --per-game recordings per game (default 12, spread over the
folder), the first --seconds (default 240) of each. Reads only the recordings.
"""
import argparse
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
sys.path.insert(0, os.path.join(HERE, '..', '..'))
import ffb_benchmark  # noqa: E402
import ffb_tools as tools  # noqa: E402
from oversteer import seat_shaker as ss  # noqa: E402
from oversteer import seat_shaker_hd as sh  # noqa: E402

LOG = os.path.expanduser('~/.cache/seat-shaker-demand/latest.log')
GAMES = ('rbr', 'acr')
OUTPUTS = ('erm_strong', 'erm_weak', 'hd_engine', 'hd_traction')
CEILING = {'erm_strong': 0.999, 'erm_weak': 0.999, 'hd_engine': 0.999, 'hd_traction': 0.79}      # the level a sample counts as at its ceiling
SATURATION = {'spin': ss.TRACTION_PEAK, 'lock': ss.TRACTION_PEAK * 0.8, 'slide': ss.TRACTION_PEAK * 0.7, 'road': 0.35}


PARTS = ('spin', 'lock', 'slide', 'road')


def amplitudes(path, seconds, raw):
    """({output: [commanded levels while commanded]}, {part: [(target, at its saturation)]}, game) of one capture. raw False:
    the shipped synth as it plays (the traction targets saturate at slip 2.5 x peak, the mixes clip at 1). raw True: the same
    synth with the traction targets and the pad's power mix left unsaturated ((slip - 1) / 1.5 x the part's gain, no cap) and
    the Switch's levels summed before any cap: what the telemetry asks for before any ceiling, cap or curve. Outputs: erm_strong,
    erm_weak (the pad's motors, amplitude), hd_engine (the engine part's share for the Switch above the crossover, summed over
    firing, clunk and surge) and hd_traction (the strongest traction part, times its high share)."""
    meta, samples = ffb_benchmark._walk(path)
    synth, xo = ss.Synth(), ss.ErmMapper(split=ss.SPLIT_HZ)
    synth.set_levels(1.0, 1.0)
    mapper = sh.HdMapper(compensate=False)
    if raw:
        shipped = synth._traction
        gains = {'spin': ss.TRACTION_PEAK, 'lock': ss.TRACTION_PEAK * 0.8, 'slide': ss.TRACTION_PEAK * 0.7}

        def unsaturated(sample):
            shipped(sample)
            for part, gain in gains.items():
                synth.target[part] = max((synth.traction[part] - 1.0) / 1.5, 0.0) * gain
        synth._traction = unsaturated
    got = {o: [] for o in OUTPUTS}
    parts_seen = {p: [] for p in PARTS}
    game, last, first = None, None, None
    for t, s in samples:
        game = game or getattr(s, 'game', None)
        first = t if first is None else first
        if t - first > seconds:
            break
        n = 0 if last is None else int(round(min(max(t - last, 0.0), 0.2) * ss.RATE))
        last = t
        synth.idle_time = lambda t=t: t
        frame = ss.Frame(ss.frame_of(s))
        synth.update(frame)
        if not n:
            continue
        for part in PARTS:
            value = synth.target.get(part) or 0.0
            if value > 0.02:
                parts_seen[part].append(value)
        waves, gains_ = synth.render_parts(n), ss.part_gains(synth.parts, ss.SPLIT_HZ)
        mix = [[sum(gains_[p][k] * waves[p][i] for p in names) for i in range(n)]
               for names in (ss.ENGINE_PARTS, ss.TRACTION_PARTS) for k in (0, 1)]
        low = ss.route_magnitudes(xo.feed_split(*mix), 'low')
        if raw:                                           # (the pad's power mix before its min(., 1))
            low = [math.sqrt(2.0 * (xo.p[i] + xo._pt[i])) for i in (0, 1)]
            low = ss.route_magnitudes(tuple(low), 'low')
        for name, a in zip(('erm_strong', 'erm_weak'), low):
            if a >= ss.ERM_FLOOR:
                got[name].append(a)
        parts = synth.parts
        terms = sh.HdMapper._terms(parts)
        if terms is not None:
            total = terms[2] + terms[3] + terms[4]
            level = total * sh.HdMapper._share(terms, 'high', ss.SPLIT_HZ)
            if level >= sh.FLOOR:
                got['hd_engine'].append(level if raw else min(level, 1.0))
        spin = parts.get('spin') or 0.0
        kind = max(sh.CHATTER_RATE, key=lambda k: parts.get(k) or 0.0)
        chatter = parts.get(kind) or 0.0
        slide = math.hypot(parts.get('slide') or 0.0, parts.get('road') or 0.0)
        strength = max(spin, chatter, slide)
        if strength >= sh.FLOOR:
            part = kind if chatter >= spin and chatter >= slide else 'spin' if spin >= slide else 'slide'
            share = ss.lr_weights(ss.traction_frequency(parts, part), ss.SPLIT_HZ)[1]
            got['hd_traction'].append((strength if raw else min(strength, 1.0)) * share)
    return got, parts_seen, game


def main():
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('captures', nargs='*')
    p.add_argument('--per-game', type=int, default=12)
    p.add_argument('--seconds', type=float, default=240.0)
    args = p.parse_args()
    os.makedirs(os.path.dirname(LOG), exist_ok=True)
    pooled = {mode: {o: [] for o in OUTPUTS} for mode in ('raw', 'today')}
    games = {mode: {g: {o: [] for o in OUTPUTS} for g in GAMES} for mode in ('raw', 'today')}
    sat = {p: [0, 0] for p in PARTS}                       # [samples playing, at the part's saturation] (the shipped synth)
    with open(LOG, 'w') as log:
        def out(line):
            print(line, flush=True)
            log.write(line + '\n')
        paths = [tools.capture_path(c) for c in args.captures]
        if not paths:
            names = sorted(f for f in os.listdir(tools.captures_dir()) if f.endswith('.ovcap.gz'))
            paths = [os.path.join(tools.captures_dir(), n) for n in names]
        kept = {g: 0 for g in GAMES}
        for index, path in enumerate(paths):
            if not args.captures and all(kept[g] >= args.per_game for g in GAMES):
                break
            if not args.captures and index % max(len(paths) // (args.per_game * 6), 1):
                continue                                  # (a spread over the folder, not its first days)
            try:
                today, parts_seen, game = amplitudes(path, args.seconds, False)
                raw, _parts, _game = amplitudes(path, args.seconds, True)
            except Exception as e:
                out('%s: skipped (%s)' % (os.path.basename(path), e))
                continue
            game = str(game).lower()
            key = next((g for g in GAMES if g in game), None)
            if key is None or (not args.captures and kept[key] >= args.per_game):
                continue
            kept[key] += 1
            for o in OUTPUTS:
                pooled['raw'][o] += raw[o]
                pooled['today'][o] += today[o]
                games['raw'][key][o] += raw[o]
                games['today'][key][o] += today[o]
            for part, values in parts_seen.items():
                sat[part][0] += len(values)
                sat[part][1] += sum(v >= 0.999 * SATURATION[part] for v in values)
            out('%s: %s, %s' % (os.path.basename(path), game, ' '.join('%s %d' % (o, len(raw[o])) for o in OUTPUTS)))
        out('')
        out('Commanded level while commanded, strengths 100 %%, the synth before any calibration; captures %s' % kept)
        out('  pre-ceiling (traction targets and mixes unsaturated, nothing capped):')
        table = {}
        for o in OUTPUTS:
            v = np.array(pooled['raw'][o])
            if not len(v):
                out('    %-12s none' % o)
                continue
            p50, p90, p99 = np.percentile(v, [50, 90, 99])
            per_game = [np.percentile(games['raw'][g][o], 99) for g in GAMES if games['raw'][g][o]]
            table[o] = round(float(max(per_game)), 3)
            out('    %-12s p50 %.3f  p90 %.3f  p99 %.3f  max %.3f   (n %d; p99 per game %s)' % (
                o, p50, p90, p99, v.max(), len(v), ' '.join('%s %.3f' % (g, np.percentile(games['raw'][g][o], 99)) for g in GAMES if games['raw'][g][o])))
        out('  as shipped today (saturated, capped):')
        for o in OUTPUTS:
            v = np.array(pooled['today'][o])
            if len(v):
                out('    %-12s p50 %.3f  p90 %.3f  p99 %.3f  max %.3f   at its ceiling (>= %.3f) %.2f %% of the time it is commanded' % (
                    o, *np.percentile(v, [50, 90, 99]), v.max(), CEILING[o], 100.0 * float((v >= CEILING[o]).mean())))
        out('  parts of the shipped synth at their saturation (slip over 2.5 x peak for spin, lock, slide), of the time each plays:')
        for part, (n, at) in sat.items():
            out('    %-6s %.2f %%  (n %d)' % (part, 100.0 * at / max(n, 1), n))
        out('DEMAND_P99_AMP = %r   # pre-ceiling p99, the larger of the games\' ' % table)


if __name__ == '__main__':
    main()
