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
OUTPUTS = ('erm_strong', 'erm_weak', 'hd_low', 'hd_high')


def amplitudes(path, seconds):
    """({output: [amplitudes while it is commanded]}, game) of one capture."""
    meta, samples = ffb_benchmark._walk(path)
    synth, xo = ss.Synth(), ss.ErmMapper(split=ss.SPLIT_HZ)
    synth.set_levels(1.0, 1.0)
    mapper = sh.HdMapper(compensate=False)
    got = {o: [] for o in OUTPUTS}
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
        waves, gains = synth.render_parts(n), ss.part_gains(synth.parts, ss.SPLIT_HZ)
        mix = [[sum(gains[p][k] * waves[p][i] for p in names) for i in range(n)]
               for names in (ss.ENGINE_PARTS, ss.TRACTION_PARTS) for k in (0, 1)]
        low = ss.route_magnitudes(xo.feed_split(*mix), 'low')
        for name, a in zip(('erm_strong', 'erm_weak'), low):
            if a >= ss.ERM_FLOOR:
                got[name].append(a)
        side = mapper.bands(synth.parts, t, 'high', ss.SPLIT_HZ)[0]
        if side is not None:
            for name, a in (('hd_low', side[1]), ('hd_high', side[3])):
                if a > 0.0:
                    got[name].append(a)
    return got, game


def main():
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('captures', nargs='*')
    p.add_argument('--per-game', type=int, default=12)
    p.add_argument('--seconds', type=float, default=240.0)
    args = p.parse_args()
    os.makedirs(os.path.dirname(LOG), exist_ok=True)
    pooled = {g: {o: [] for o in OUTPUTS} for g in GAMES}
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
                got, game = amplitudes(path, args.seconds)
            except Exception as e:
                out('%s: skipped (%s)' % (os.path.basename(path), e))
                continue
            game = str(game).lower()
            key = next((g for g in GAMES if g in game), None)
            if key is None or (not args.captures and kept[key] >= args.per_game):
                continue
            kept[key] += 1
            for o in OUTPUTS:
                pooled[key][o] += got[o]
            out('%s: %s, %s' % (os.path.basename(path), game, ' '.join('%s %d' % (o, len(got[o])) for o in OUTPUTS)))
        out('')
        out('p99 of the commanded amplitude while commanded (strengths 100 %%, the synth before any calibration); captures %s' % kept)
        table = {}
        for o in OUTPUTS:
            both = [v for g in GAMES for v in pooled[g][o]]
            row = {g: (float(np.percentile(pooled[g][o], 99)) if pooled[g][o] else None) for g in GAMES}
            table[o] = round(max([v for v in row.values() if v is not None] or [0.0]), 3) or None
            out('  %-10s %s   pooled %s   n %d' % (o, '  '.join('%s %s' % (g, 'none' if v is None else '%.3f' % v) for g, v in row.items()),
                                                  'none' if not both else '%.3f' % np.percentile(both, 99), len(both)))
        out('DEMAND_P99_AMP = %r   # the larger of the games\' p99s' % table)


if __name__ == '__main__':
    main()
