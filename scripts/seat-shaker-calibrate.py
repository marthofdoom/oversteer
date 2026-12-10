#!/usr/bin/env python3
"""Calibrate the seat shaker with the controllers' own motion sensors (oversteer/seat_shaker_calrun.py has the run,
oversteer/seat_shaker_cal.py the analysis and the stored file).

    scripts/seat-shaker-calibrate.py [--empty] [--list] [--check [--interact] | --interact | --check-first | --no-check] [--pad NAME] [--no-pad] [--no-hd] [--no-store]
    scripts/seat-shaker-calibrate.py            (the default: SIT on the chair, still, feet down, hands off; check and calibration, about 6 minutes, plan printed (the interactions stay as measured chair-empty))
    scripts/seat-shaker-calibrate.py --reanalyse FILE [--store]   (a saved seated record, ~/.cache/seat-shaker-calibrate/seated-*.npz, read again; nothing played)
    scripts/seat-shaker-calibrate.py --engine-check [--phone URL]   (a seated baseline of the shaker's engine, about 2 to 3 minutes: rpm 900 to 8000 as the Switch both sides, right, left, the pad and the mix, read on the phone; nothing stored; --reanalyse reads engine-check-*.npz again)
    scripts/seat-shaker-calibrate.py --erm-model [--phone URL]   (the pad's motor model and rhythm learning alone, about 2 minutes, sit still, from the stored seated ladder; stores only 'erm_model')
    scripts/seat-shaker-calibrate.py --seated   (a top-up pass: needs an empty-chair calibration (--empty) and the phone; about 2 minutes 20)
    scripts/seat-shaker-calibrate.py --replay [CAPTURE] [--replay-from S] [--replay-seconds S]   (or --replay --capture PATH --start S --seconds N)
    scripts/seat-shaker-calibrate.py --speaker [--phone URL] [--speaker-load jug|seated]   (the speaker characterization suite, about 11 minutes, unattended with a water jug on the seat: every actuator as an emitter; nothing stored; docs/seat-shaker.md)
    scripts/seat-shaker-calibrate.py --speaker-ab A B --capture PATH [--start S] [--seconds N]   (two builds or settings, TREE[@key=value,...], interleaved A, B, A, B on a stretch of a drive)
    scripts/seat-shaker-calibrate.py --speaker-plan | --speaker-fit-norm SEATED.npz JUG.npz   (the suite's plan, or the jug-to-person factors fitted again; nothing played)
    (a developer's third sensor with any of them: --mouse VID:PID [--mouse-cpi N], docs/dev/sensor-mouse.md)

Every reading is logged with its SNR (over its sensor's noise at rest) and used as a number only at 10 or more
(seat_shaker_cal.SNR_MIN); under it it is "not measurable at this level".
--replay: what a drive delivers, about 80 s, chair empty, nothing stored. A strength ladder at the levels a drive
plays (each motor at 0.45, 0.6, 0.8; the Switch at 160 Hz, a low and a high frequency at 0.4, 0.7, 0.9), then 45 s of
a capture (default: the newest; from 4 s before its first launch from a standstill) fed to the seat shaker's own
process with the app's settings, as in a game, while both sensors record: per second what was commanded per output
and per part against the mg at each sensor, and per event (gear change, clunk, spin, lock, slide) whether the seat
shows it, its peak and its delay. Raw samples and the commanded stream: replay-<date>.npz beside the log.
--check: the check a calibration needs first, about 35 s, nothing stored: both sensors at rest (rate, noise,
gravity), the pad's strong motor at 0.30, 0.45, 0.60, 0.80 and its weak at 0.45, 0.60, 0.80, the Switch at about 60,
120, 160 and 250 Hz at 0.4 and up to 0.9 through the daemon's relay (the path the shaker plays), then PASS or FAIL
per item: each actuator has a step a sensor measures (SNR 10), the Switch's input
reports kept coming, no sensor overruns, silence after every step, the controllers hidden, their lights off. A
calibration starts only within ten minutes of a passed check (--check-first runs both; --no-check overrides).
--interact (after a passed check; --check --interact runs both): about 3 minutes, chair empty, every burst three times
in a random order (mean and spread in the log, the raw samples in interact-<date>.npz beside it), each combination
played alone and together, and a kick-start per motor: whether the pad's two motors, the pad and the Switch near and away from the
motor's speed, and a split between them add in amplitude, in power or cancel, any beat, each one's delay from the
command to motion, and whether the pad's light motor fills in under a Switch tone. Verdicts in the log; the summing
law, the delay and the fill are stored for the shaker (not with --no-store).

--seated: the same readings with a driver on the seat, started only once seated (sit still): the Switch's per-side sweep in 1/4 octaves
from 40 to 340 Hz and the pad's ladder (the weak motor only from 0.75), at the levels a drive plays, about 2 minutes 20, read on the phone. It refuses
without the empty-chair calibration of these controllers. Stored under 'seated' beside the empty chair's keys, which stay; the shaker then maps what
is felt by it and keeps the lower of the two limits. Every reading is logged with its ratio to the empty chair's.

The default calibration is made SEATED (docs/seat-shaker.md, "The seated calibration"): every step with you on the chair, the phone where it was, the weak motor
never between 0 and 0.75, a relative feel level; --empty is the developer's chair-empty diagnostic described below.

--empty: chair EMPTY, seat shaker switched off in the app, no game running. About three minutes: each motor in short bursts with
rests, then the Switch Pro's actuators. --list only says which controllers and sensors would be used (sysfs: nothing is
opened or played). The result is stored per controller in the app's data folder (seat-shaker-calibration.json) and
taken up by the app the next time the shaker starts.
Log: ~/.cache/seat-shaker-calibrate/latest.log.
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from oversteer.seat_shaker_calrun import main  # noqa: E402


def tools():
    """What --replay takes from the analysis scripts: the captures' reader and the app's folders."""
    from types import SimpleNamespace
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import ffb_benchmark
    import ffb_tools
    return SimpleNamespace(walk=ffb_benchmark._walk, capture_path=ffb_tools.capture_path, captures_dir=ffb_tools.captures_dir,
                           config_dir=ffb_tools.config_dir)


if __name__ == '__main__':
    sys.exit(main(tools=tools))
