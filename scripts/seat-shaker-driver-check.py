#!/usr/bin/env python3
"""The Sonic target speaker driver alone (oversteer/seat_shaker_driver.py), offline: synthetic waveforms (sines, two tones, a sweep,
bursts, band noise) through the driver and its own models of the emitters (the stored calibration, read only), and what the models
predict the seat does against what the limiter asked, band by band (felt mm/s and dB). Nothing is opened or played.

    scripts/seat-shaker-driver-check.py [--rig both|switch|pad] [--fit FILE|none] [--rise S --fall S]

--rise / --fall: the strong motor's run-up and run-down (s to 63 %; 0: the command's own level, the default).
The full log goes to ~/.cache/seat-shaker-driver-check/latest.log.
"""
import argparse
import logging
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from oversteer import seat_shaker_cal as cal, seat_shaker_driver as dr, seat_shaker_process as sp      # noqa: E402

LOG = os.path.expanduser('~/.cache/seat-shaker-driver-check/latest.log')


def models(fit=None):
    """(SwitchModel or None, PadModel or None, feel mg) from the stored calibration."""
    devices = (cal.load().get('devices') or {}).values()
    hd = next((i for i in devices if isinstance(i, dict) and i.get('kind') == 'hd'), None)
    erm = next((i for i in devices if isinstance(i, dict) and i.get('kind') == 'erm' and any(cal.erm_curves(i))), None)
    quiet = logging.getLogger('driver-check')
    quiet.propagate = False
    law = sp.engine_law(hd, log=quiet) if hd else None
    pad = dr.PadModel(cal.erm_curves(erm), cal.erm_speeds(erm), sp._weak_hz(erm) or 55.0, sp._cal_gain(erm)) if erm and cal.erm_speeds(erm) else None
    return (dr.SwitchModel(law, dr.load_fit(fit) if fit != 'none' else None) if law else None), pad, (law.feel_mg if law else 100.0 / (sp._cal_gain(erm) if erm else 1.0))


def run(x, switch, pad, feel, block=5, rise=0.0, fall=0.0):
    """(the target in mg, the plant's answer, the driver's passes)."""
    driver, on, drives, passes = dr.Driver(switch, pad, feel), [False, False], [], []
    target = np.zeros(len(x))
    for i in range(0, len(x) - block + 1, block):
        out = driver.feed(list(x[i:i + block]))
        m = pad.drive(out['pad'], on) if pad is not None else (0.0, 0.0)
        drives.append((out['left'], out['right'], m[0], m[1]))
        target[i:i + block] = x[i:i + block] * out['unit']
        passes.append(out)
    return target, dr.plant(drives, block / dr.RATE, switch, pad, rise=rise, fall=fall), passes


def signals(seconds=3.0):
    t = np.arange(int(seconds * dr.RATE)) / dr.RATE

    def tone(hz, level):
        return level * dr.unit_rms(hz) * math.sqrt(2.0) * np.sin(2.0 * np.pi * hz * t)
    for hz in (25, 33, 50, 80, 120, 150, 180, 300):
        yield 'sine %d Hz at 0.4' % hz, tone(hz, 0.4)
    yield 'two tones 100 + 180 Hz, 0.4 and 0.2', tone(100, 0.4) + tone(180, 0.2)
    yield 'two tones 60 + 180 Hz, 0.3 and 0.3', tone(60, 0.3) + tone(180, 0.3)
    hz = 25.0 * 8.0 ** (t / seconds)
    yield 'sweep 25 to 200 Hz at 0.4', 0.4 * math.sqrt(2.0) * np.sin(2.0 * np.pi * np.cumsum(hz) / dr.RATE) * np.array([dr.unit_rms(f) for f in hz])
    yield 'bursts of 150 Hz (0.5, 150 ms in 500) on 45 Hz at 0.25', tone(150, 0.5) * ((t % 0.5) < 0.15) + tone(45, 0.25)
    rng = np.random.default_rng(7)
    spectrum = np.fft.rfft(rng.standard_normal(len(t)))
    f = np.fft.rfftfreq(len(t), 1.0 / dr.RATE)
    noise = np.fft.irfft(np.where((f >= 30.0) & (f <= 130.0), spectrum, 0.0), len(t))
    yield 'band noise 30 to 130 Hz (a slide)', noise * 0.3 / np.sqrt(np.mean(noise ** 2)) * dr.unit_rms(65.0)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--rig', choices=('both', 'switch', 'pad'), default='both')
    parser.add_argument('--fit', help="the Switch's model: a --speaker-fit file (default: the stored one beside the calibration where there is one; 'none': the calibration's sweep)")
    parser.add_argument('--rise', type=float, default=0.0)
    parser.add_argument('--fall', type=float, default=0.0)
    args = parser.parse_args()
    os.makedirs(os.path.dirname(LOG), exist_ok=True)
    switch, pad, feel = models(args.fit)
    switch, pad = (switch if args.rig != 'pad' else None), (pad if args.rig != 'switch' else None)
    if switch is None and pad is None:
        sys.exit("no calibrated output to model (the stored calibration has neither a pad's curves nor the Switch's sweep)")
    with open(LOG, 'w') as log:
        def out(line):
            print(line)
            log.write(line + '\n')
        out("Speaker driver alone, rig %s: the rig's most %.2f mm/s felt; per band the target > the played felt level (mm/s) and played / target (dB)"
            % (args.rig, dr.Driver(switch, pad, feel).capacity))
        out('%-52s' % 'waveform' + ''.join('%19s' % ('%d-%d Hz' % band) for band in dr.BANDS) + '%19s' % 'all')
        for name, x in signals():
            target, played, _passes = run(x, switch, pad, feel, rise=args.rise, fall=args.fall)
            rows = dr.reproduction(target[500:], played[500:len(target)])
            out('%-52s' % name + ''.join('%6.2f>%5.2f %s' % (a, b, ('%+5.1f' % db) if db is not None and a >= 0.05 * rows[-1][1] else '    .') for _band, a, b, db in rows))


if __name__ == '__main__':
    main()
