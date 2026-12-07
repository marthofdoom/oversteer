#!/usr/bin/env python3
"""Builds oversteer/seat_shaker_games.py: what each game's telemetry shows at a gear change, from recordings.

    scripts/seat-shaker-table.py CAPTURE [CAPTURE ...] [--write]

Each capture goes through the synth as the shaker process sees it (Frame of the FIELDS). Per game: `size`, the causal
estimate of the gear change's jolt (the acceleration's step 20 ms on, the torque passed before the change, the rpm mismatch
the new gear forces) whose PLAYED value (against the car's own median) has the best median per-capture correlation with the
game's jolt after the estimate's window (20 ms to 0.3 s) where that r is at least 0.7, else None (a fixed clunk); `r` of
each (that median); and `rings` per kind of event where the 1.5 to 7 Hz band rings more
often than at random stretches (same 0.4 s ring test on both, shuffle test). Prints the table; --write replaces the file. Log: ~/.cache/seat-shaker-table/latest.log.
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

Every gear change clunks, at the gear change. size: which causal estimate sizes it ('accel': the longitudinal acceleration's
step 20 ms on; 'drive': the drive torque before the change; 'mismatch': the rpm the new gear forces against the engine's), the
one whose played value (against the car's own median) has a median per-capture correlation r of at least 0.7 with the game's
jolt after the estimate's window (20 ms to 0.3 s); None: the fixed small clunk. The estimate is normalised by the car's own
median live. rings: whether the 1.5 to 7 Hz band of the acceleration rings after the
event more often than at random stretches, per kind of event ('shift', 'lash'): where it does, the surge and the lash clunk
play. A game not here shows nothing: a fixed small clunk at the gear change."""

GAMES = {
'''
TAIL = '''}

DEFAULT = {'size': None, 'r': {}, 'rings': {}}


def game_entry(game):
    return GAMES.get(game, DEFAULT)
'''


def main():
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('captures', nargs='+')
    p.add_argument('--write', action='store_true')
    args = p.parse_args()
    os.makedirs(os.path.dirname(LOG), exist_ok=True)
    pooled, events = {}, {}
    with open(LOG, 'w') as log:
        def out(line):
            print(line)
            log.write(line + '\n')
        quiet = lambda line: None
        for c in args.captures:
            game, flags, evs = check.run(tools.capture_path(c), 1.0, 1.0, quiet, False, True)
            events.setdefault(game, []).append(evs)
            out('%s: %s, %d shifts' % (c, game, sum(e['kind'] == 'shift' for e in evs)))
            for kind, values in flags.items():
                pooled.setdefault(game, {}).setdefault(kind, []).extend(values)
        lines = []
        for game, kinds in sorted(pooled.items(), key=lambda kv: str(kv[0])):
            if game is None:
                continue
            pick, r = check.best_estimator(events[game])
            out(check.step_result(game, events[game]))
            rings = {}
            for kind in ('shift', 'lash'):
                out(check.ring_result(game, kind, kinds.get(kind, []), kinds.get('road', [])))
                rr = check.ring_passes(kinds.get(kind, []), kinds.get('road', []))
                rings[kind] = bool(rr and rr[0])
            lines.append("    %r: {'size': %r, 'r': %r, 'rings': %r},\n" % (
                game, pick, {k: round(v[0], 2) for k, v in r.items()}, {k: v for k, v in rings.items() if v}))
        text = HEAD + ''.join(lines) + TAIL
        out(text)
    if args.write:
        with open(TARGET, 'w') as f:
            f.write(text)


if __name__ == '__main__':
    main()
