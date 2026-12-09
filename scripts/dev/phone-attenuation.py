#!/usr/bin/env python3
"""The motion sensors' attenuation of the Switch's tones against a phone on the seat (developer's aid).

Reads --interact npz files recorded with --phone (docs/dev/sensor-phone.md): for every burst that played a tone of the
Switch (the sweep, 'away', 'near_tone', 'half' ...), the fitted sine at the played frequency on the phone (+/-3 %), on the
pad's sensor and on the Switch's own (each as the tools read it: the gravity scale applied, folded where over its
Nyquist), and prints the factor phone / sensor per frequency, the geometric mean over the bursts and repeats that
every sensor measured (SNR 10 x its noise at that frequency). The table in seat_shaker_cal.IMU_PHONE is this output.

    scripts/dev/phone-attenuation.py ~/.cache/seat-shaker-calibrate/interact-20261208-181444.npz [more.npz]
"""
import argparse
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
from oversteer import seat_shaker_cal as cal              # noqa: E402
from oversteer import seat_shaker_phone as ph             # noqa: E402

MODELS = {'erm': '054c:05c4', 'hd': '057e:2009'}          # the DualShock 4 and the Switch Pro's sensors (this rig)
SWEEP_S = 0.5


def tone_of(stream, hz, search=None):
    return cal.tone(stream, hz, search=search)


def bursts(path):
    z = np.load(path)
    meta = json.loads(str(z['meta']))
    streams = {w: cal.Stream(z[w + '_t'], z[w + '_a'], z[w + '_g'] if w + '_g' in z else np.zeros_like(z[w + '_a'])) for w in ('erm', 'hd', 'phone') if w + '_t' in z}
    return meta, streams


def readings(meta, streams):
    """[(Hz played, {sensor: (sine, noise of the sine)})] of every burst that played a tone alone (a Switch tone, no motor)."""
    rest = {w: ph.quiet_window(streams['phone']) if w == 'phone' else None for w in streams}
    t0 = min(b['t'][0] for b in meta['bursts']) - 4.0
    for w in ('erm', 'hd'):
        rest[w] = streams[w].cut(t0, t0 + 2.0)           # (the pass's own rest: before its first burst)
    scales = meta['scales']
    out = []
    for b in meta['bursts']:
        drive = b['parts'][-1][1]
        side = drive.get('side')
        if not side or side[1] <= 0.0 or drive.get('strong') or drive.get('weak'):
            continue
        hz, amp = side[0], side[1]
        t_on, t_off = b['t'][0], b['t'][-1]
        row = {}
        for w, s in streams.items():
            rate = cal.sample_rate(s)
            shown = cal.fold(hz, rate) if w == 'phone' and rate and hz > rate / 2 else hz
            search = ph.TONE_SEARCH if w == 'phone' else None
            cut = s.cut(t_on + 0.1, t_off)
            piece = t_off - t_on - 0.1
            value = cal.tone(cut, shown, search=search)
            floor = cal.tone_noise(rest[w], shown, piece, search=search)
            row[w] = (None if value is None else value * (scales.get(w, 1.0) if w != 'phone' else 1.0), floor and floor * (scales.get(w, 1.0) if w != 'phone' else 1.0), amp)
        out.append((hz, row))
    return out


def table(paths):
    per = {}
    for path in paths:
        meta, streams = bursts(path)
        if 'phone' not in streams:
            print("{}: no phone in it".format(path))
            continue
        for hz, row in readings(meta, streams):
            p = row.get('phone')
            if not p or p[0] is None or not p[1] or p[0] < cal.SNR_MIN * p[1]:
                continue
            for w in ('erm', 'hd'):
                v = row.get(w)
                if v and v[0] and v[1] and v[0] >= cal.SNR_MIN * v[1]:
                    per.setdefault((round(hz), w), []).append(p[0] / v[0])
    return per


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('npz', nargs='+')
    args = parser.parse_args()
    per = table(args.npz)
    freqs = sorted({f for f, _w in per})
    print("Phone level over each sensor's level (the tools' reading, gravity scale applied), per frequency; bursts every sensor and the phone measured:")
    print("   Hz | {}".format(' | '.join('{} {} (n, spread)'.format(w, MODELS[w]) for w in ('erm', 'hd'))))
    result = {w: [] for w in ('erm', 'hd')}
    for f in freqs:
        cells = []
        for w in ('erm', 'hd'):
            v = per.get((f, w))
            if v:
                mean = math.exp(sum(math.log(x) for x in v) / len(v))
                sd = (sum((x - mean) ** 2 for x in v) / max(len(v) - 1, 1)) ** 0.5 / mean
                cells.append('{:7.2f} ({}, {:.0%})'.format(mean, len(v), sd))
                result[w].append((f, round(mean, 2)))
            else:
                cells.append('      - ')
        print('  {:4d} | {}'.format(f, ' | '.join(cells)))
    print()
    for w in ('erm', 'hd'):
        print("{!r}: {!r},".format(MODELS[w], tuple(result[w])))


if __name__ == '__main__':
    main()
