#!/usr/bin/env python3
"""Builds oversteer/seat_shaker_games.py: what each game's telemetry shows at a gear change, from recordings.

    scripts/seat-shaker-table.py CAPTURE [CAPTURE ...] [--write]

Each capture goes through the synth as the shaker process sees it (Frame of the FIELDS). Per game, with the same 0.3 s step
(|a_x - a_x before|) measured from every gear change and from random stretches of driving, and the same 0.4 s ring test after
every event and over random stretches: `jolt` where the shifts' median step is twice the random one and a shuffle test
agrees (p < 0.01); `trigger` the random stretches' median step; `rings` per kind of event where the band rings more
often than at random (shuffle test). Prints the table; --write replaces the file. Log: ~/.cache/seat-shaker-table/latest.log.
Reads only the recordings.
"""
import argparse
import importlib.util
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..'))
import ffb_tools as tools  # noqa: E402

spec = importlib.util.spec_from_file_location('seat_shaker_check', os.path.join(HERE, 'seat-shaker-check.py'))
check = importlib.util.module_from_spec(spec)
spec.loader.exec_module(check)

LOG = os.path.expanduser('~/.cache/seat-shaker-table/latest.log')
TARGET = os.path.join(HERE, '..', 'oversteer', 'seat_shaker_games.py')
HEAD = '''"""What each game's telemetry shows at a gear change, built from recordings by scripts/seat-shaker-table.py (do not edit by
hand).

jolt: the longitudinal acceleration jolts at the game's shifts (the median step over 0.3 s from the gear change is twice
or more that of random 0.3 s stretches, and a shuffle test says so): the clunk is fired when the step crosses `trigger` (m/s2,
the random stretches' median) and sized by it. rings: whether the 1.5 to 7 Hz band of the acceleration rings after the
event more often than at random stretches, per kind of event ('shift', 'lash'): where it does, the surge and the lash clunk
play. A game not here shows nothing: a fixed small clunk at the gear change."""

GAMES = {
'''
TAIL = '''}

DEFAULT = {'jolt': False, 'trigger': 1.0, 'rings': {}}


def game_entry(game):
    return GAMES.get(game, DEFAULT)
'''


def main():
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('captures', nargs='+')
    p.add_argument('--write', action='store_true')
    args = p.parse_args()
    os.makedirs(os.path.dirname(LOG), exist_ok=True)
    pooled = {}
    with open(LOG, 'w') as log:
        def out(line):
            print(line)
            log.write(line + '\n')
        quiet = lambda line: None
        for c in args.captures:
            game, flags, _ = check.run(tools.capture_path(c), 1.0, 1.0, quiet, False, True)
            out('%s: %s, %d shifts, %d random stretches' % (c, game, len(flags['stepshift']), len(flags['steproad'])))
            for kind, values in flags.items():
                pooled.setdefault(game, {}).setdefault(kind, []).extend(values)
        lines = []
        for game, kinds in sorted(pooled.items(), key=lambda kv: str(kv[0])):
            if game is None:
                continue
            road = kinds.get('steproad', [])
            jolt = check.jolt_passes(kinds.get('stepshift', []), road)
            out(check.step_result(game, kinds.get('stepshift', []), road))
            rings = {}
            for kind in ('shift', 'lash'):
                out(check.ring_result(game, kind, kinds.get(kind, []), kinds.get('road', [])))
                r = check.ring_passes(kinds.get(kind, []), kinds.get('road', []))
                rings[kind] = bool(r and r[0])
            if jolt is None and not any(rings.values()):
                continue
            trigger = float(np.percentile(road, 50)) if road else 1.0
            lines.append("    %r: {'jolt': %s, 'trigger': %.2f, 'rings': %r},\n" % (
                game, bool(jolt and jolt[0]), trigger, {k: v for k, v in rings.items() if v}))
        text = HEAD + ''.join(lines) + TAIL
        out(text)
    if args.write:
        with open(TARGET, 'w') as f:
            f.write(text)


if __name__ == '__main__':
    main()
