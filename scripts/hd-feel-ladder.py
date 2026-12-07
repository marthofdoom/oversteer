#!/usr/bin/env python3
"""A feel ladder for the Switch Pro Controller's HD rumble, to measure where each frequency is first felt on the chair.

    scripts/hd-feel-ladder.py /dev/hidrawN [--hz 40,80,160,320] [--high-hz 160,320,640] [--steps 10]

Plays, on that hidraw node only (you name it; find it with `grep -l 057E /sys/class/hidraw/*/device/uevent`), for each
band (low: 41 to 626 Hz, then high: 82 to 1253 Hz) and frequency a ladder of amplitudes 0.1 ... 1.0 (one sine on that
band, amplitudes exactly as asked: no compensation), each 0.6 s with a 0.8 s gap, and announces
"low f=160 step 4 (amplitude 0.4)" before each. Note the first step you feel per band and frequency: amplitude = step / 10
is that point's value in FEEL_FLOOR['low'] or ['high'] in oversteer/seat_shaker_hd.py. Same text to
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
    ap.add_argument('--hz', default='40,80,160,320', help="the low band's frequencies (41 to 626 Hz)")
    ap.add_argument('--high-hz', default='160,320,640', help="the high band's frequencies (82 to 1253 Hz)")
    ap.add_argument('--steps', type=int, default=10, help="amplitude steps: step i plays i / steps")
    args = ap.parse_args()
    ladders = [('low', [float(x) for x in args.hz.split(',')]), ('high', [float(x) for x in args.high_hz.split(',')])]
    found = [c for c in hd.hd_candidates() if c['hidraw'] == args.hidraw]
    if not found or not found[0]['raw']:
        sys.exit("{}: not a Switch Pro Controller this program can drive ({})".format(
            args.hidraw, found[0]['reason'] if found else "none found with that node"))
    cand = found[0]
    os.makedirs(os.path.dirname(LOG), exist_ok=True)
    with open(LOG, 'w') as log:
        from oversteer.seat_shaker_gate import Gate
        gate = Gate()                                   # (a hidden controller is opened through the proxy daemon)
        gate.fetch([cand['event']] + list(cand.get('others') or ()), [cand['hidraw']])
        out = hd.HdOutput(cand['hidraw'], cand['event'], gate.open_event, gate.open_raw, others=cand.get('others') or ())
        try:
            say("Hold the controller as on the chair. Note the first step you feel per band and frequency.", log)
            time.sleep(2.0)
            for band, f, step in [(b, f, i) for b, freqs in ladders for f in freqs for i in range(1, args.steps + 1)]:
                amp = step / args.steps
                say("{} f={:g} step {} (amplitude {:.2f})".format(band, f, step, amp), log)
                side = (hd.RESONANCE[0], 0.0, f, amp) if band == 'high' else (f, amp, hd.RESONANCE[1], 0.0)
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
