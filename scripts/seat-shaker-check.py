#!/usr/bin/env python3
"""The seat shaker's synth (oversteer/seat_shaker.py) over a recording: no device is touched.

    scripts/seat-shaker-check.py CAPTURE [CAPTURE ...] [--engine PCT] [--traction PCT]

Per capture: the engine's firing frequency range (5th to 95th percentile and the extremes while the engine runs), the share of
time each motor is above its start threshold, and the share of time each traction source fires (spin, lock, abs, slide), in
all of the drive, on launches (speed under 12 m/s, throttle over 0.8), under braking (brake over 0.3) and in steady cruising
(speed over 15 m/s, speed within 0.3 m/s over the second before and after, throttle under 0.6, no brake, which must stay quiet).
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


def run(path, engine, traction, out):
    meta, samples = ffb_benchmark._walk(path)
    synth, mapper = ss.Synth(), ss.ErmMapper()
    synth.set_levels(engine, traction)
    rows = []
    last_t = None
    for t, s in samples:
        if last_t is not None:
            dt = min(max(t - last_t, 0.0), 0.2)
            n = int(round(dt * ss.RATE))
        else:
            n = 0
        last_t = t
        synth.update(s)
        strong, weak = mapper.feed(synth.render(n)) if n else (mapper.p[0] ** 0.5, mapper.p[1] ** 0.5)
        tg = synth.target
        rows.append((t, s.speed or 0.0, s.throttle or 0.0, s.brake or 0.0, synth.engine_hz,
                     ss.ErmMapper.magnitude(strong), ss.ErmMapper.magnitude(weak),
                     tg['spin'] > FIRE, tg['lock'] > FIRE, tg['abs'] > FIRE, tg['slide'] > FIRE))
    if not rows:
        out('%s: no samples' % path)
        return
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


def main():
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('captures', nargs='+')
    p.add_argument('--engine', type=float, default=100.0)
    p.add_argument('--traction', type=float, default=100.0)
    args = p.parse_args()
    os.makedirs(os.path.dirname(LOG), exist_ok=True)
    with open(LOG, 'w') as log:
        def out(line):
            print(line)
            log.write(line + '\n')
        for c in args.captures:
            run(tools.capture_path(c), args.engine / 100.0, args.traction / 100.0, out)


if __name__ == '__main__':
    main()
