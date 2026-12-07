#!/usr/bin/env python3
"""A feel ladder for the Switch Pro Controller's HD rumble, to measure where each frequency is first felt on the chair.

    scripts/hd-feel-ladder.py /dev/hidrawN [--hz 40,80,160,320] [--steps 10] [--yes]

Plays, on that hidraw node only (you name it; find it with `grep -l 057E /sys/class/hidraw/*/device/uevent`), for each
frequency a ladder of amplitudes 0.1 ... 1.0 (one sine on the low band, amplitudes exactly as asked: no compensation),
each 0.6 s with a 0.8 s gap, and announces "f=160 step 4 (amplitude 0.4)" before each. Note the first step you feel at
each frequency: amplitude = step / 10 is that frequency's FEEL_FLOOR in oversteer/seat_shaker_hd.py. Same text to
~/.cache/hd-feel-ladder/latest.log. Do not run it while a game or the shaker plays on this controller.
"""
import argparse
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
from oversteer import seat_shaker_hd as hd  # noqa: E402

LOG = os.path.expanduser('~/.cache/hd-feel-ladder/latest.log')
PLAY_S, GAP_S = 0.6, 0.8


def say(text, log):
    print(text, flush=True)
    log.write(text + '\n')
    log.flush()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('hidraw', help="the controller's hidraw node, e.g. /dev/hidraw4")
    ap.add_argument('--hz', default='40,80,160,320', help="frequencies (41 to 626 Hz)")
    ap.add_argument('--steps', type=int, default=10, help="amplitude steps: step i plays i / steps")
    args = ap.parse_args()
    freqs = [float(x) for x in args.hz.split(',')]
    found = [c for c in hd.hd_candidates() if c['hidraw'] == args.hidraw]
    if not found or not found[0]['raw']:
        sys.exit("{}: not a Switch Pro Controller this program can drive ({})".format(
            args.hidraw, found[0]['reason'] if found else "none found with that node"))
    cand = found[0]
    os.makedirs(os.path.dirname(LOG), exist_ok=True)
    with open(LOG, 'w') as log:
        out = hd.HdOutput(cand['hidraw'], cand['event'], others=cand.get('others') or (), compensate=False)
        try:
            say("Hold the controller as on the chair. Note the first step you feel at each frequency.", log)
            time.sleep(2.0)
            for f in freqs:
                for step in range(1, args.steps + 1):
                    amp = step / args.steps
                    say("f={:g} step {} (amplitude {:.2f})".format(f, step, amp), log)
                    side = (f, amp, hd.RESONANCE[1], 0.0)
                    end = time.monotonic() + PLAY_S
                    while time.monotonic() < end:
                        out.set(side, side, time.monotonic())
                        time.sleep(0.005)
                    end = time.monotonic() + GAP_S
                    while time.monotonic() < end:
                        out.set(None, None, time.monotonic())
                        time.sleep(0.005)
            say("done", log)
        finally:
            out.close(wait=True)


if __name__ == '__main__':
    main()
