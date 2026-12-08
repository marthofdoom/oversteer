#!/usr/bin/env python3
"""Calibrate the seat shaker with the controllers' own motion sensors (oversteer/seat_shaker_calrun.py has the run,
oversteer/seat_shaker_cal.py the analysis and the stored file).

    scripts/seat-shaker-calibrate.py [--list] [--pad NAME] [--no-pad] [--no-hd] [--no-store]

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
