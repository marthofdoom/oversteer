#!/usr/bin/env python3
"""How well the seat shaker's torque curve learnt from the car's acceleration (oversteer/seat_shaker_engine.TorqueShape.add_accel) matches a known one.

    scripts/seat-shaker-torque.py CAPTURE [CAPTURE ...]

Per car of each capture: the learnt shape (the acceleration only: the same samples the shaker process feeds it) against
- the torque channel where the game sends it (FH6: the highest torque at over 0.9 throttle per 250 rpm, TorqueShape.add_torque),
- else the car table's torque curve (ACR, RBR; data/telemetry/cars) where the car is in it,
and, beside it, the generic shape (what stands where nothing is learnt). Shapes are over their own peaks; the rms is over the reference's bins that have 10 or
more samples, once over all of them and once over those the learnt shape covers (bins both halves of the drive had enough samples in). 'agree' is the rms difference of the
two halves of the drive (the gate: ACCEL_AGREE), 'source' what the shaker would use ('accel' only where the halves agree). Reads only; log: ~/.cache/seat-shaker-torque/latest.log."""
import argparse
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import ffb_benchmark  # noqa: E402
import ffb_tools as tools  # noqa: E402
from oversteer import car_data  # noqa: E402
from oversteer import seat_shaker_engine as eng  # noqa: E402

LOG = os.path.expanduser('~/.cache/seat-shaker-torque/latest.log')
MIN_SAMPLES = 3000          # samples a car needs in a capture to be judged
IDLE = 900.0


def collect(path):
    """{car: [(t, rpm, speed, accel x, throttle, brake, clutch, gear, torque)]} of a capture's samples with an engine running."""
    meta, samples = ffb_benchmark._walk(path)
    cars = {}
    for t, s in samples:
        rpm, accel = getattr(s, 'rpm', None), getattr(s, 'accel', None)
        if not rpm or rpm < 500.0 or not accel or getattr(s, 'car', None) is None:
            continue
        cars.setdefault(s.car, []).append((t, rpm, getattr(s, 'speed', None), accel[0], getattr(s, 'throttle', None), getattr(s, 'brake', None),
                                           getattr(s, 'clutch', None), getattr(s, 'gear', None), getattr(s, 'torque', None)))
    return cars


def judge(car, rows, out):
    top = float(np.percentile([r[1] for r in rows], 99.5))
    learnt, ref = eng.TorqueShape(), eng.TorqueShape()
    entry = car_data.entry(car)
    table = eng.TorqueShape((entry or {}).get('torque_curve'))
    for t, rpm, v, ax, thr, brk, clu, gear, tq in rows:
        learnt.add_accel(t, rpm, v, ax, thr, brk, clu, gear, 0.0, IDLE, top)
        if tq is not None:
            ref.add_torque(rpm, tq, thr or 0.0)
    if ref.bins and ref.source == 'torque':
        name, shape, edges = 'the game\'s torque', ref, sorted(ref.bins)
        centres = [(b + 0.5) * eng.TORQUE_BIN for b in edges]
    elif table.table:
        name, shape = 'the car table', table
        centres = [float(r) for r in np.arange(table.table[0][0], table.table[-1][0] + 1.0, eng.TORQUE_BIN)]
    else:
        out('  %-34s no reference (no torque channel, no table entry)' % car)
        return None
    covered = [i for i, c in enumerate(centres) if learnt._learnt and int(c // eng.TORQUE_BIN) in learnt._learnt]
    a = np.array([shape.shape(c, IDLE, top) for c in centres])
    b = np.array([learnt.shape(c, IDLE, top) for c in centres])
    g = np.array([eng.generic_shape(c, IDLE, top) for c in centres])
    a, b, g = (x / x.max() for x in (a, b, g))
    rms = lambda x, y, idx: float(np.sqrt(np.mean((x[idx] - y[idx]) ** 2))) if len(idx) else float('nan')
    allx = list(range(len(centres)))
    out('  %-34s vs %-17s bins %2d (covered %2d)  agree %-5s source %-7s  rms learnt %.3f generic %.3f   covered: learnt %.3f generic %.3f'
        % (car, name, len(centres), len(covered), '-' if learnt.agreement is None else '%.3f' % learnt.agreement, learnt.source,
           rms(a, b, allx), rms(a, g, allx), rms(a, b, covered), rms(a, g, covered)))
    return rms(a, b, allx), rms(a, g, allx), learnt.source


def main():
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('captures', nargs='+')
    args = p.parse_args()
    os.makedirs(os.path.dirname(LOG), exist_ok=True)
    with open(LOG, 'w') as log:
        def out(line):
            print(line)
            log.write(line + '\n')
        results = []
        for c in args.captures:
            path = tools.capture_path(c)
            out('%s' % os.path.basename(path))
            for car, rows in sorted(collect(path).items(), key=lambda kv: str(kv[0])):
                if len(rows) >= MIN_SAMPLES:
                    got = judge(car, rows, out)
                    if got:
                        results.append(got)
        if results:
            learnt, generic = (float(np.median([r[i] for r in results])) for i in (0, 1))
            out('median rms over %d cars: learnt %.3f, generic %.3f (the shaker uses the learnt shape for %d of them)' % (
                len(results), learnt, generic, sum(1 for r in results if r[2] == 'accel')))


if __name__ == '__main__':
    main()
