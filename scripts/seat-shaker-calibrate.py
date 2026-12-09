#!/usr/bin/env python3
"""Calibrate the seat shaker with the controllers' own motion sensors (oversteer/seat_shaker_calrun.py has the run,
oversteer/seat_shaker_cal.py the analysis and the stored file).

    scripts/seat-shaker-calibrate.py [--list] [--check [--interact] | --interact | --check-first | --no-check] [--pad NAME] [--no-pad] [--no-hd] [--no-store]

--check: the check a calibration needs first, about 20 s, gentle, nothing stored: both sensors at rest (rate, noise,
gravity), the pad's strong motor at 0.30, 0.45, 0.60 and its weak at 0.45, 0.70, the Switch at about 60, 120, 160
and 250 Hz at 0.4 through the daemon's relay (the path the shaker plays), then PASS or FAIL per item: the Switch's input
reports kept coming, no sensor overruns, silence after every step, the controllers hidden, their lights off. A
calibration starts only within ten minutes of a passed check (--check-first runs both; --no-check overrides).
--interact (after a passed check; --check --interact runs both): about 3 minutes, chair empty, every burst three times
in a random order (mean and spread in the log, the raw samples in interact-<date>.npz beside it), each combination
played alone and together, and a kick-start per motor: whether the pad's two motors, the pad and the Switch near and away from the
motor's speed, and a split between them add in amplitude, in power or cancel, any beat, each one's delay from the
command to motion, and whether the pad's light motor fills in under a Switch tone. Verdicts in the log; the summing
law, the delay and the fill are stored for the shaker (not with --no-store).

Chair EMPTY, seat shaker switched off in the app, no game running. About three minutes: each motor in short bursts with
rests, then the Switch Pro's actuators. --list only says which controllers and sensors would be used (sysfs: nothing is
opened or played). The result is stored per controller in the app's data folder (seat-shaker-calibration.json) and
taken up by the app the next time the shaker starts.
Log: ~/.cache/seat-shaker-calibrate/latest.log.
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from oversteer.seat_shaker_calrun import main  # noqa: E402

if __name__ == '__main__':
    sys.exit(main())
