"""Seat shaker speaker characterization (scripts/seat-shaker-calibrate.py --speaker, --speaker-ab): every actuator measured as an EMITTER of one
speaker system, the phone on the seat (phyphox, about 414 Hz) reading the waveform they make together.

It runs unattended (a water jug on the seat stands in for the driver), stores NOTHING in the calibration file, and keeps every hardware rule of the
other passes. What one run measures, per emitter (the pad's strong and weak motor; the Switch's left and right actuator, each with its low and its high tone):

  transfer   the complex transfer to the phone (amplitude and phase on the three axes) per frequency up to about 200 Hz, and the level only over it (a tone over
             half the phone's rate folds: its level is read at the true frequency, its phase is not used). One hold plays left, left + right, right at one
             frequency without stopping the tone, so the three are read against ONE phase reference: the left/right phase, whether they superpose
             (both = left + right as waveforms) and what both give come from the same 1.35 s. Attack and release are read from the same holds' ends.
  linearity  an amplitude ladder per side, band and frequency in two holds: mg per unit of amplitude and the phase at each step.
  twotone    one actuator's two tones (low alone, low + high, high alone): each line's change with the other on, the intermodulation lines, and whether the two
             bands at ONE frequency add as waveforms.
  detune     both sides at one frequency, then the left one encoder step up for a while, then both again: the beat's top and bottom (left + right in and out of
             phase) and whether the left/right phase moved by what the detune predicts (a way to steer it).
  padsum     a Switch tone, then the pad's motor with it, then the motor alone: how the pad and the Switch (and the pad's two motors) add, and whether a
             turning motor changes the Switch's line. The ERM's phase is free-running: powers are expected to add.
  erm        each motor's steps: its spin frequency and level per drive (the speed <-> frequency map), rise and fall of level and pitch, and steps between two
             drives while turning.

Order: every trial is repeated (REPEATS) and all of them are shuffled together (the seed is printed and stored), so a drift of the seat or the load
lands on every condition alike; the spread over the repeats is reported with every figure. A single run ranks nothing: jug runs differ by up to 2 x.
--speaker-ab A B compares two builds or settings on a stretch of a drive played through the shaker's own process, interleaved A, B, A, B.

Hard rules, checked over the whole plan before anything is played and again at each hold: a run of drive at most HOLD_S (under run.MAX_ON); a rest after
it at least as long (the pad's motors: REST_PAD x as long); the weak motor 0 or WEAK_MIN..1; no Switch amplitude over the stored limit or AMP_CEILING, the
two tones of one actuator together at most AMP_CEILING; every actuator's mean square over DutyGuard.TAU under its duty limit (0.5) along the schedule;
silence in a `finally`; every phone request bounded.

Jug -> person: a jug is not a body (the pad reads about twice as high under it, the Switch's 110 to 150 Hz a third lower). Readings are therefore also given
normalized per actuator and band (JUG_TO_PERSON, fitted by fit_norm from the same 120 s ACR replay played seated and on the jug, 2026-12-09); the raw
figure is always logged beside it, and the drive is never lowered (that would change the motors' behaviour).

Logs: the raw phone record of every block, the plan, what was played and every reading in ~/.cache/seat-shaker-calibrate/speaker-<date>.npz (--reanalyse
reads it again), all lines in latest.log; the terminal gets a short summary."""
import cmath
import json
import logging
import math
import os
import random
import signal
import time

from . import seat_shaker as ss
from . import seat_shaker_cal as cal
from . import seat_shaker_calrun as run
from . import seat_shaker_phone as phone_module

KIND = 'speaker'
KIND_AB = 'speaker-ab'
SECTIONS = ('transfer', 'linearity', 'twotone', 'detune', 'padsum', 'erm')
REPEATS = {'transfer': 3, 'linearity': 2, 'twotone': 2, 'detune': 3, 'padsum': 3, 'erm': 2}
HOLD_S = 1.35                                       # s: the longest run of drive in a trial (under run.MAX_ON)
SEG_S = HOLD_S / 3.0                                # s of each of a hold's three segments
REST_HD = HOLD_S                                    # s of rest after a Switch-only trial (its mean square at 0.9 is then 0.4, under the 0.5 duty)
REST_PAD = 1.15                                     # x the run: the rest after a trial that drives the pad (the 50 % duty rule with a margin)
SETTLE_S = 0.12                                     # s into a segment its reading starts (the actuators ring for about 0.1 s; the phone's alignment is good to some ms)
TAIL_S = 0.03                                       # s before a segment's end its reading stops
SPIN_OCTAVE = 0.2                                   # the share of the strongest line's power from which the line an octave under it is taken as the motor's spin
STEADY_ERM = 0.33                                   # s: a motor's steady reading is the END of its segment only (its rise to 63 % takes up to 0.36 s on the jug: an earlier window reads it still rising)
SETTLE_ERM = 0.6                                    # s into a motor's segment its steady reading starts (rise about 0.13 s seated, the pitch slower)
LEAD_S = run.REST_S                                 # s of rest at the start of each block (the phone's noise)
END_S = 1.5                                         # s of rest at the end of each block
RATE_S = 1.5                                        # s the phone records before its sample rate is asked
PHONE_RATE = 414.3                                  # Hz: the rate assumed where the phone does not say it (phyphox on the maintainer's phone)
BLOCK_S = 100.0                                     # s of trials in one phone recording (each block is aligned and saved on its own)
AMP = run.SWEEP_AMP                                 # the Switch's test amplitude (0.9, or the stored limit where lower)
SEARCH = 0.03                                       # the tone's frequency is searched this far either side (the Switch plays about 1.4 % low)
LEVEL_ONLY_HZ = 200.0                               # Hz: over it (and over half the phone's rate) only the level is used
LOW_FINE = tuple(100.0 * 2.0 ** (i / 12.0) for i in range(13))          # 100 .. 200 Hz in 1/12 octaves: where the Switch is felt and the sides cancel
LOW_COARSE = (41.0, 50.0, 63.0, 80.0)
LOW_OVER = (226.0, 254.0, 285.0, 320.0)             # over the phone's Nyquist: level only
HIGH_FINE = (113.0, 127.0, 143.0, 160.0, 180.0, 200.0)
HIGH_OVER = (226.0, 254.0, 320.0, 453.0, 640.0)
LINEAR_AT = (('low', 127.0), ('low', 160.0), ('low', 180.0), ('low', 200.0), ('high', 160.0), ('high', 320.0))
LINEAR_AMPS = ((0.1, 0.2, 0.35), (0.5, 0.7, 0.9))   # two holds, rising
TWOTONE = ((160.0, 320.0), (143.0, 180.0), (127.0, 180.0), (180.0, 180.0), (160.0, 170.0))      # (low Hz, high Hz) of one actuator
TWOTONE_AMP = (0.5, 0.45)                           # their amplitudes (together under AMP_CEILING)
DETUNE_AT = (127.0, 143.0, 160.0, 180.0)
DETUNE_SEGS = (0.3, 0.75, 0.3)                      # s: both in tune, the left one step up, both in tune again
DETUNE_AMP = 0.6
PADSUM = (('strong', 0.6, 160.0), ('strong', 1.0, 160.0), ('strong', 1.0, 180.0), ('weak', 1.0, 160.0), ('both', 1.0, None))      # (motor, drive, the Switch's Hz or None: the two motors)
PADSUM_AMP = 0.6
ERM_STEPS = {'strong': (0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0), 'weak': (0.75, 0.85, 1.0)}
ERM_PAIRS = {'strong': ((0.5, 1.0), (1.0, 0.5)), 'weak': ((0.75, 1.0), (1.0, 0.75))}
ERM_STEP_S = 1.2
ERM_BAND = (15.0, 130.0)                            # Hz a motor's spin is looked for in
ENV_WINDOW = 0.024                                  # s of the envelope's window for attack and release (step ENV_STEP)
ENV_STEP = 0.004
TRACK_WINDOW = 0.16                                 # s of the motor's pitch track's window (step TRACK_STEP)
TRACK_STEP = 0.04
SHIFT_MAX = 0.08                                    # s: a lag of the phone's record against the schedule over this is not corrected (said: the alignment is doubtful)
PHASE_LOCKED = 25.0                                 # degrees: a left/right phase that repeats within this spread is locked (not free-running)
SUPERPOSE = 0.15                                    # both within this of left + right (as waveforms): they superpose
LINEAR_TOL = 0.10                                   # a step this far off the first steps' line is no longer linear
DUTY_LIMIT = 0.5                                    # every actuator's mean square over DutyGuard.TAU along the schedule stays under this
EMITTERS = ('pad_strong', 'pad_weak', 'sw_left', 'sw_right')
LOADS = ('jug', 'seated', 'empty')

# Jug -> person per actuator and band, [(Hz from, Hz to, seated mg / jug mg)]: fit_norm over the paired 120 s ACR replays of 2026-12-09 (20261208-212822 from
# 180 s; seated replay-20261209-181647.npz, jug replay-20261209-205316.npz, the rebuilt jug setup, played by the seated run's build), each second's band level over its noise, the two aligned by their envelopes,
# a line through the origin; the interquartile range of the per-second ratios is in JUG_SPREAD. One pair of runs; two runs on this jug setup agree within a few % (the
# earlier setup, with the phone moved, varied up to 2 x and is not used). The Switch's high band (320 Hz) is read through its alias (about 94 Hz on a 414 Hz phone) and was weak in the replay (2 mg, 9 s of it, envelopes' correlation 0.50): the least certain.
JUG_TO_PERSON = {'pad': ((18.0, 70.0, 0.42),),
                 'sw': ((110.0, 150.0, 1.07), (150.0, 200.0, 0.84), (300.0, 340.0, 1.28))}
JUG_SPREAD = {'pad': ((0.35, 0.48),), 'sw': ((0.90, 1.49), (0.77, 1.05), (1.09, 1.40))}
NORM_BANDS = {'pad': ((18.0, 70.0),), 'sw': ((110.0, 150.0), (150.0, 200.0), (300.0, 340.0))}


# ---- the jug -> person normalization ----

def norm_factor(emitter, hz, load='jug', table=None):
    """(the factor a reading of `emitter` at `hz` is multiplied by to stand for a person, whether `hz` lies inside a fitted band). 1 for a seated or an
    empty run (nothing to normalize; an empty chair is not a person and is not made one). Outside the fitted bands the nearest band's factor (on log
    frequency) is used and said."""
    if load != 'jug':
        return 1.0, True
    rows = (table or JUG_TO_PERSON)['pad' if emitter.startswith('pad') else 'sw']
    for lo, hi, k in rows:
        if lo <= hz <= hi:
            return k, True
    near = min(rows, key=lambda r: min(abs(math.log(hz / r[0])), abs(math.log(hz / r[1]))))
    return near[2], False


def person_mg(emitter, hz, mg, load='jug'):
    """A reading in mg as a person's (norm_factor); None stays None."""
    return None if mg is None else mg * norm_factor(emitter, hz, load)[0]


def band_levels(t, a, band, step=0.1):
    """The level (m/s2, three axes) of a phone record in `band` (Hz from, to) per `step` s: a FFT brick over the whole record (the samples taken as even in
    time), then the mean power per step. A band over half the rate is read through its alias. (levels, rate)."""
    import numpy as np
    t, a = np.asarray(t, float), np.asarray(a, float)
    rate = 1.0 / float(np.median(np.diff(t)))
    lo, hi = sorted(abs(f - rate * round(f / rate)) for f in band)
    spectrum = np.fft.rfft(a - a.mean(axis=0), axis=0)
    freq = np.fft.rfftfreq(len(a), 1.0 / rate)
    spectrum[(freq < lo) | (freq > hi)] = 0.0
    power = (np.fft.irfft(spectrum, n=len(a), axis=0) ** 2).sum(axis=1)
    n = max(int(round(rate * step)), 1)
    k = len(power) // n
    return np.sqrt(power[:k * n].reshape(k, n).mean(axis=1)), rate


def _lag(x, y, most):
    """The shift (steps) of envelope `x` against `y` at their best correlation within `most` steps, and that correlation."""
    import numpy as np
    best = (-2.0, 0)
    for lag in range(-most, most + 1):
        u, v = (x[lag:], y[:len(y) - lag]) if lag >= 0 else (x[:lag], y[-lag:])
        n = min(len(u), len(v))
        if n < 20 or u[:n].std() <= 0.0 or v[:n].std() <= 0.0:
            continue
        c = float(np.corrcoef(u[:n], v[:n])[0, 1])
        best = max(best, (c, lag))
    return best[1], best[0]


def paired_ratio(num, den, band, most_lag=5.0, per=1.0):
    """How the same drive reads in two phone records, `num` over `den` ({'t', 'a'} each), in `band`: {'ratio' (a line through the origin over the seconds
    both clear 3 x their noise), 'median', 'p25', 'p75', 'n' (seconds), 'corr' (of the two envelopes), 'num_mg', 'den_mg' (medians)} or None where under 5
    seconds count. The two are aligned by their band envelopes (within `most_lag` s); each second's level has its record's noise power (the quietest tenth
    of its seconds) taken off."""
    import numpy as np
    x, _r = band_levels(num['t'], num['a'], band)
    y, _r = band_levels(den['t'], den['a'], band)
    lag, corr = _lag(x, y, int(most_lag / 0.1))
    x, y = (x[lag:], y[:len(y) - lag]) if lag >= 0 else (x[:lag], y[-lag:])
    n = int(per / 0.1)
    k = min(len(x), len(y)) // n
    if k < 5:
        return None
    xs = np.sqrt((x[:k * n] ** 2).reshape(k, n).mean(axis=1))
    ys = np.sqrt((y[:k * n] ** 2).reshape(k, n).mean(axis=1))
    nx, ny = float(np.percentile(xs, 10)), float(np.percentile(ys, 10))
    use = (xs > 3.0 * nx) & (ys > 3.0 * ny)
    if int(use.sum()) < 5:
        return None
    xs, ys = np.sqrt(np.maximum(xs ** 2 - nx ** 2, 0.0))[use], np.sqrt(np.maximum(ys ** 2 - ny ** 2, 0.0))[use]
    each = xs / ys
    return {'ratio': float((xs * ys).sum() / (ys * ys).sum()), 'median': float(np.median(each)), 'p25': float(np.percentile(each, 25)),
            'p75': float(np.percentile(each, 75)), 'n': int(use.sum()), 'corr': corr,
            'num_mg': 1000.0 * float(np.median(xs)) / cal.G, 'den_mg': 1000.0 * float(np.median(ys)) / cal.G}


def _phone_of(path):
    """The phone's raw record of a saved --replay (.npz): {'t', 'a'}."""
    import numpy as np
    with np.load(path, allow_pickle=False) as z:
        return {'t': z['phone_raw_t' if 'phone_raw_t' in z.files else 'phone_t'], 'a': z['phone_raw_a' if 'phone_raw_a' in z.files else 'phone_a']}


def fit_norm(seated, jug, out=print):
    """JUG_TO_PERSON's table fitted again from a pair of --replay records of the same stretch (paths of their .npz), seated and on the jug: {'pad': ((Hz, Hz,
    factor), ...), 'sw': ...}, each band said with its spread; a band the pair cannot say (too few seconds over the noise) keeps no row."""
    a, b = _phone_of(seated), _phone_of(jug)
    table = {}
    for actuator, bands in NORM_BANDS.items():
        rows = []
        for band in bands:
            got = paired_ratio(a, b, band)
            if got is None:
                out("  {} {:.0f} to {:.0f} Hz: too few seconds over the noise in both records: no factor".format(actuator, *band))
                continue
            rows.append((band[0], band[1], round(got['ratio'], 2)))
            out("  {} {:.0f} to {:.0f} Hz: seated / jug x{:.2f} (per second median {:.2f}, quartiles {:.2f} to {:.2f}; {} s, envelopes' correlation {:.2f}; "
                "medians {:.1f} mg seated, {:.1f} mg jug)".format(actuator, band[0], band[1], got['ratio'], got['median'], got['p25'], got['p75'], got['n'], got['corr'],
                                                                 got['num_mg'], got['den_mg']))
        table[actuator] = tuple(rows)
    return table


# ---- the plan ----

def refused(hz, rate):
    """Whether the phone cannot read a tone of `hz` at all: within cal.NYQUIST_BAND of an odd multiple of half its rate or cal.RATE_BAND of a multiple of it
    (the alias lies on the tone's own line or at 0 Hz)."""
    if not rate:
        return False
    k = hz / rate
    return abs(k - round(k)) * rate < cal.RATE_BAND and round(k) >= 1 or abs((k - 0.5) - round(k - 0.5)) * rate < cal.NYQUIST_BAND


def level_only(hz, rate):
    """Whether only the level of a tone of `hz` is used: over LEVEL_ONLY_HZ or over half the phone's rate."""
    return hz > LEVEL_ONLY_HZ + 1e-6 or bool(rate) and hz >= rate / 2.0


def _grid(band, rate):
    """The played frequencies of `band`'s transfer trials, rising, each once, without those the phone refuses."""
    asked = LOW_COARSE + LOW_FINE + LOW_OVER if band == 'low' else HIGH_FINE + HIGH_OVER
    out = []
    for hz in sorted({run.played_hz(h, band) for h in asked}):
        if (not out or hz > out[-1] * 1.01) and not refused(hz, rate):
            out.append(hz)
    return out


def _side(band, hz, amp):
    """One actuator's (low Hz, amplitude, high Hz, amplitude) for a tone of `band`."""
    from .seat_shaker_hd import RESONANCE
    return (hz, amp, RESONANCE[1], 0.0) if band == 'low' else (RESONANCE[0], 0.0, hz, amp)


def _seg(s, strong=0.0, weak=0.0, left=None, right=None):
    return {'s': s, 'strong': strong, 'weak': weak, 'left': left, 'right': right}


def _trial(section, key, segments, read, pad=False):
    run_s = sum(seg['s'] for seg in segments)
    return {'section': section, 'key': key, 'segments': segments, 'rest': round(max(REST_PAD * run_s, REST_HD) if pad else max(REST_HD, run_s), 3), 'read': read}


def conditions(limit, rate=None, pad=True, hd=True, sections=SECTIONS):
    """Every condition once, [(trial, variants)]: `variants` () or the alternative segment orders a repeat may be played in (the reader is told which)."""
    amp = lambda hz, most=AMP: round(min(most, limit(hz)), 3)                       # noqa: E731
    out = []
    if hd and 'transfer' in sections:
        for band in ('low', 'high'):
            for hz in _grid(band, rate):
                a = amp(hz)
                tone = _side(band, hz, a)
                segs = {'LBR': [_seg(SEG_S, left=tone), _seg(SEG_S, left=tone, right=tone), _seg(SEG_S, right=tone)],
                        'RBL': [_seg(SEG_S, right=tone), _seg(SEG_S, left=tone, right=tone), _seg(SEG_S, left=tone)]}
                read = {'band': band, 'hz': hz, 'amp': a, 'level_only': level_only(hz, rate)}
                out.append([_trial('transfer', '{} {:.1f}'.format(band, hz), segs[o], dict(read, order=o)) for o in ('LBR', 'RBL')])
    if hd and 'linearity' in sections:
        for band, asked in LINEAR_AT:
            hz = run.played_hz(asked, band)
            if refused(hz, rate):
                continue
            for side in ('left', 'right'):
                for amps in LINEAR_AMPS:
                    amps = sorted({amp(hz, a) for a in amps})
                    segs = [_seg(HOLD_S / len(amps), **{side: _side(band, hz, a)}) for a in amps]
                    out.append([_trial('linearity', '{} {} {:.1f} {}'.format(side, band, hz, '/'.join('{:.2f}'.format(a) for a in amps)), segs,
                                       {'band': band, 'side': side, 'hz': hz, 'amps': amps, 'level_only': level_only(hz, rate)})])
    if hd and 'twotone' in sections:
        from .seat_shaker_hd import AMP_CEILING
        for low, high in TWOTONE:
            low, high = run.played_hz(low, 'low'), run.played_hz(high, 'high')
            if refused(low, rate) or refused(high, rate):
                continue
            a_low, a_high = amp(low, TWOTONE_AMP[0]), amp(high, TWOTONE_AMP[1])
            if a_low + a_high > AMP_CEILING:
                continue
            for side in ('left', 'right'):
                segs = [_seg(SEG_S, **{side: (low, a_low, high, 0.0)}), _seg(SEG_S, **{side: (low, a_low, high, a_high)}), _seg(SEG_S, **{side: (low, 0.0, high, a_high)})]
                out.append([_trial('twotone', '{} {:.1f}+{:.1f}'.format(side, low, high), segs,
                                   {'side': side, 'low_hz': low, 'high_hz': high, 'low_amp': a_low, 'high_amp': a_high})])
    if hd and 'detune' in sections:
        from .seat_shaker_hd import code_hz, encode_low
        for asked in DETUNE_AT:
            hz = run.played_hz(asked, 'low')
            up = code_hz(encode_low(hz) + 0x40 + 1)
            if refused(hz, rate) or refused(up, rate):
                continue
            a = amp(hz, DETUNE_AMP)
            tone, off = _side('low', hz, a), _side('low', up, a)
            segs = [_seg(DETUNE_SEGS[0], left=tone, right=tone), _seg(DETUNE_SEGS[1], left=off, right=tone), _seg(DETUNE_SEGS[2], left=tone, right=tone)]
            out.append([_trial('detune', '{:.1f}'.format(hz), segs, {'hz': hz, 'hz2': up, 'amp': a})])
    if pad and 'padsum' in sections:
        for motor, drive, asked in PADSUM:
            if asked is None:
                # (the strong motor alone, then both: a third segment of the weak alone would hold the strong one's coast-down (0.4 s); the weak motor alone
                # at this drive is the erm section's step, taken from there)
                segs = [_seg(HOLD_S / 2.0, strong=drive), _seg(HOLD_S / 2.0, strong=drive, weak=drive)]
                out.append([_trial('padsum', 'strong+weak {:.2f}'.format(drive), segs, {'motor': 'both', 'drive': drive, 'hz': None, 'amp': None}, pad=True)])
                continue
            if not hd:
                continue
            hz = run.played_hz(asked, 'low')
            a = amp(hz, PADSUM_AMP)
            tone, m = _side('low', hz, a), {motor: drive}
            segs = [_seg(SEG_S, left=tone, right=tone), _seg(SEG_S, left=tone, right=tone, **m), _seg(SEG_S, **m)]
            out.append([_trial('padsum', '{} {:.2f} + {:.1f}'.format(motor, drive, hz), segs, {'motor': motor, 'drive': drive, 'hz': hz, 'amp': a}, pad=True)])
    if pad and 'erm' in sections:
        for motor in ('strong', 'weak'):
            for drive in ERM_STEPS[motor]:
                out.append([_trial('erm', '{} {:.2f}'.format(motor, drive), [_seg(ERM_STEP_S, **{motor: drive})], {'motor': motor, 'drives': [drive]}, pad=True)])
            for first, second in ERM_PAIRS[motor]:
                segs = [_seg(HOLD_S / 2.0, **{motor: first}), _seg(HOLD_S / 2.0, **{motor: second})]
                out.append([_trial('erm', '{} {:.2f}>{:.2f}'.format(motor, first, second), segs, {'motor': motor, 'drives': [first, second]}, pad=True)])
    return out


def build_plan(limit, rate=None, pad=True, hd=True, sections=SECTIONS, repeats=None, seed=None, load='jug'):
    """{'seed', 'load', 'rate', 'sections', 'repeats', 'trials': every trial in the order played, 'blocks': [[trial index]] (one phone recording each)}: every
    condition `repeats` times ({section: n}, an int for all, default REPEATS), all shuffled together by `seed` (drawn where None)."""
    seed = random.randrange(1, 1000000) if seed is None else int(seed)
    rng = random.Random(seed)
    repeats = dict(REPEATS, **({s: int(repeats) for s in SECTIONS} if isinstance(repeats, int) else repeats or {}))
    trials = []
    for variants in conditions(limit, rate, pad, hd, sections):
        for rep in range(repeats[variants[0]['section']]):
            trials.append(dict(rng.choice(variants), rep=rep))
    rng.shuffle(trials)
    blocks, spent = [[]], 0.0
    for n, trial in enumerate(trials):
        trial['n'] = n
        length = sum(seg['s'] for seg in trial['segments']) + trial['rest']
        if blocks[-1] and spent + length > BLOCK_S:
            blocks.append([])
            spent = 0.0
        blocks[-1].append(n)
        spent += length
    return {'seed': seed, 'load': load, 'rate': rate, 'sections': [s for s in SECTIONS if s in sections], 'repeats': repeats, 'trials': trials,
            'blocks': [b for b in blocks if b]}


def plan_seconds(plan):
    """Seconds the run takes: every trial and its rest, each block's opening and closing rest and the phone's start and fetch (about 6 s)."""
    return sum(sum(seg['s'] for seg in t['segments']) + t['rest'] for t in plan['trials']) + len(plan['blocks']) * (LEAD_S + END_S + 6.0)


def _sides(seg):
    return [(name, side) for name, side in (('sw_left', seg['left']), ('sw_right', seg['right'])) if side]


def validate(plan, limit=None, weak_min=ss.WEAK_MIN):
    """The hard rules over the whole plan in the order played, before anything is played: ValueError at the first broken one. `limit`: Hz -> the most a
    Switch tone may be asked (the stored limit; AMP_CEILING bounds it here whatever it says)."""
    from .seat_shaker_hd import AMP_CEILING, HIGH_HZ, LOW_HZ
    limit = limit or (lambda hz: AMP_CEILING)
    heat = dict.fromkeys(EMITTERS, 0.0)
    tau = ss.DutyGuard.TAU

    def account(levels, seconds):
        for name in EMITTERS:
            level = levels.get(name, 0.0)
            heat[name] += (level * level - heat[name]) * (1.0 - math.exp(-seconds / tau))
            if heat[name] > DUTY_LIMIT:
                raise ValueError("{} would pass a mean square of {} over {:.0f} s in trial {}".format(name, DUTY_LIMIT, tau, trial.get('n')))
    for trial in plan['trials']:
        _check_trial(trial, limit, weak_min)
        for seg in trial['segments']:
            levels = {'pad_strong': seg['strong'], 'pad_weak': seg['weak']}
            for name, side in _sides(seg):
                for band, hz, amp in (('low', side[0], side[1]), ('high', side[2], side[3])):
                    lo, hi = LOW_HZ if band == 'low' else HIGH_HZ
                    if amp and not lo * 0.98 <= hz <= hi * 1.02:           # (the encoding's own lowest step is 40.9 Hz)
                        raise ValueError("{:.0f} Hz is outside the {} band".format(hz, band))
                levels[name] = side[1] + side[3]
            account(levels, seg['s'])
        account({}, trial['rest'])
    return plan


def _check_trial(trial, limit, weak_min=ss.WEAK_MIN):
    """One trial against the hard rules (validate's, and again just before it is played)."""
    from .seat_shaker_hd import AMP_CEILING
    run_s = sum(seg['s'] for seg in trial['segments'])
    pad = any(seg['strong'] or seg['weak'] for seg in trial['segments'])
    if run_s > HOLD_S + 1e-9 or run_s > run.MAX_ON:
        raise ValueError("a run of {:.2f} s is over {:.2f} s".format(run_s, HOLD_S))
    if trial['rest'] < run_s * (REST_PAD if pad else 1.0) - 1e-3:
        raise ValueError("a rest of {:.2f} s after {:.2f} s of drive".format(trial['rest'], run_s))
    for seg in trial['segments']:
        if seg['weak'] and not weak_min - 1e-9 <= seg['weak'] <= 1.0:
            raise ValueError("the weak motor at {:.2f}: it is 0 or {:.2f} to 1.0".format(seg['weak'], weak_min))
        if not 0.0 <= seg['strong'] <= 1.0:
            raise ValueError("the strong motor at {:.2f}".format(seg['strong']))
        for _name, side in _sides(seg):
            for hz, amp in ((side[0], side[1]), (side[2], side[3])):
                if amp < 0.0 or amp > min(limit(hz), AMP_CEILING) + 1e-9:
                    raise ValueError("amplitude {:.3f} at {:.0f} Hz is over the stored limit or {:.2f}".format(amp, hz, AMP_CEILING))
            if side[1] + side[3] > AMP_CEILING + 1e-9:
                raise ValueError("one actuator's two tones together at {:.3f} are over {:.2f}".format(side[1] + side[3], AMP_CEILING))


# ---- playing ----

def play_block(rig, plan, block, limit, out=print):
    """One block on `rig`: the opening rest, each trial's segments (one run of drive) and its rest, the closing rest. Returns (t_rest, [{'n', 'on': when each
    segment started, 'off'}]) on the rig's clock. The outputs are silenced where anything raises."""
    played = []
    try:
        t_rest = rig.hold(LEAD_S)
        for n in block:
            trial = plan['trials'][n]
            _check_trial(trial, limit, max(getattr(rig, 'weak_min', 0.0), ss.WEAK_MIN))
            on = [rig.hold(seg['s'], seg['strong'], seg['weak'], pair=(seg['left'], seg['right']) if seg['left'] or seg['right'] else None) for seg in trial['segments']]
            off = rig.hold(trial['rest'])
            played.append({'n': n, 'on': on, 'off': off})
        rig.hold(END_S)
    finally:
        run._silence(rig)
    return t_rest, played


# ---- reading ----

def _c3(c):
    """A complex 3-vector as JSON: [[re, im] x 3]."""
    return [[float(v.real), float(v.imag)] for v in c]


def c3(rows):
    """And back (a numpy complex array)."""
    import numpy as np
    return np.asarray([complex(r, i) for r, i in rows])


def level(c):
    """The RMS over the three axes of a line with the complex amplitudes `c` (its units)."""
    return math.sqrt(0.5 * sum(abs(v) ** 2 for v in c))


def phase_between(a, b):
    """(the phase of `b` against `a` in degrees, how alike their directions are 0..1): the angle of the axes' summed conj(a) b, and its size over the two
    levels' product (1: one direction of motion; near 0 the two shake the seat along different axes and the phase says little)."""
    dot = sum(x.conjugate() * y for x, y in zip(a, b))
    size = math.sqrt(sum(abs(x) ** 2 for x in a) * sum(abs(y) ** 2 for y in b))
    return math.degrees(cmath.phase(dot)) if abs(dot) > 0.0 else 0.0, abs(dot) / size if size > 0.0 else 0.0


def _windows(stream, spans):
    """The samples of `stream` inside `spans` [(t0, t1)]: (t, a n x 3, the span's index per sample)."""
    import numpy as np
    keep = np.full(len(stream.t), -1)
    for k, (t0, t1) in enumerate(spans):
        keep[(stream.t >= t0) & (stream.t < t1)] = k
    use = keep >= 0
    return stream.t[use], stream.a[use], keep[use]


def _solve(t, a, seg, nseg, sources, scale):
    """Least squares of the lines `sources` [(Hz, the weight per segment)] and a mean per segment onto `a`: (the complex amplitude per source and axis: the
    line is Re(c exp(i 2 pi Hz scale t)) x its segment's weight; the residual's mean square over the three axes)."""
    import numpy as np
    cols = []
    for hz, weights in sources:
        g = np.asarray(weights, float)[seg]
        w = 2.0 * math.pi * hz * scale * t
        cols += [g * np.cos(w), g * np.sin(w)]
    cols += [(seg == k).astype(float) for k in range(nseg)]
    basis = np.stack(cols, axis=1)
    coef = np.linalg.lstsq(basis, a, rcond=None)[0]
    resid = a - basis @ coef
    n = len(sources)
    return coef[0:2 * n:2] - 1j * coef[1:2 * n:2], float((resid ** 2).sum() / max(len(t), 1))


def fit_lines(stream, t_ref, spans, tied, free=None, search=SEARCH):
    """The tones of one hold. `spans` [(t0, t1)]: each segment's reading window on the stream's clock; `tied` [(Hz, the weight per segment)]: the tones that run
    on without a break (an emitter's line through the segments it plays in, weighted by its amplitude): they fix the clock's scale (searched within
    `search`, then refined) because one line over a whole hold says the frequency far better than a segment does; `free` [(Hz, segment)]: the lines read
    per segment at that scale with nothing assumed between segments (default: every tied tone in each segment it plays in). All phases are against `t_ref`.
    Returns {'scale', 'tied': [complex 3-vector, m/s2], 'free': {(Hz, segment): ...}, 'resid' (m/s2 rms of what the free lines leave), 'n': samples per
    segment} or None (too few samples)."""
    import numpy as np
    t, a, seg = _windows(stream, spans)
    nseg = len(spans)
    counts = [int((seg == k).sum()) for k in range(nseg)]
    if min(counts) < 24:
        return None
    t = t - t_ref
    best, width = None, search
    grid = np.linspace(1.0 - search, 1.0 + search, 61)
    for _round in range(4):                                # (61 points over 6 %, then three times a tenth of the step: to about 1e-6)
        for scale in grid:
            _c, resid = _solve(t, a, seg, nseg, tied, scale)
            if best is None or resid < best[1]:
                best = (float(scale), resid)
        width = width / 10.0
        grid = np.linspace(best[0] - width, best[0] + width, 21)
    scale = best[0]
    c_tied, _resid = _solve(t, a, seg, nseg, tied, scale)
    if free is None:
        free = [(hz, k) for hz, weights in tied for k in range(nseg) if weights[k]]
    free = list(dict.fromkeys(free))
    c_free, resid = _solve(t, a, seg, nseg, [(hz, [1.0 if j == k else 0.0 for j in range(nseg)]) for hz, k in free], scale)
    return {'scale': scale, 'tied': list(c_tied), 'free': {key: c for key, c in zip(free, c_free)}, 'resid': math.sqrt(resid), 'n': counts}


def envelope(stream, t0, t1, window=ENV_WINDOW, step=ENV_STEP):
    """The high-passed level (m/s2) of `stream` in windows of `window` every `step` from t0 to t1: (times of the windows' middles, levels)."""
    import numpy as np
    cut = cal.highpass(stream.cut(t0 - 0.3, t1 + 0.3))
    if len(cut) < 16:
        return np.zeros(0), np.zeros(0)
    power = np.concatenate([[0.0], np.cumsum((cut.a ** 2).sum(axis=1))])
    mids = np.arange(t0, t1, step)
    i0, i1 = np.searchsorted(cut.t, mids - window / 2.0), np.searchsorted(cut.t, mids + window / 2.0)
    return mids, np.sqrt((power[i1] - power[i0]) / np.maximum(i1 - i0, 1))


def _crossing(times, levels, value, rising=True):
    """When `levels` first reaches `value` (rising) or first falls to it: interpolated between the two windows; None where it never does."""
    for k in range(len(levels)):
        if (levels[k] >= value) if rising else (levels[k] <= value):
            if k == 0:
                return float(times[0])
            l0, l1 = levels[k - 1], levels[k]
            return float(times[k - 1] + (times[k] - times[k - 1]) * ((value - l0) / (l1 - l0) if l1 != l0 else 1.0))
    return None


def edges(stream, t_on, t_off, steady, noise, lead=0.1, after=0.6):
    """Attack and release of a drive from t_on to t_off whose settled level is `steady` (m/s2, high-passed), read on the envelope: ms from the command to 10,
    63 and 90 % of it and from the stop to 37 and 10 %, each None where the envelope does not say (a level under 3 x `noise`). The 10-to-90 time does not
    depend on the phone's alignment; the delays do (some ms)."""
    out = dict.fromkeys(('on10', 'on63', 'on90', 'off37', 'off10'))
    if not steady or steady < 3.0 * noise:
        return out
    times, levels = envelope(stream, t_on - lead, min(t_on + 0.45, t_off))
    net = (levels ** 2 - noise ** 2).clip(min=0.0) ** 0.5
    for name, share in (('on10', 0.1), ('on63', 0.63), ('on90', 0.9)):
        at = _crossing(times, net, share * steady)
        out[name] = None if at is None else 1000.0 * (at - t_on)
    times, levels = envelope(stream, t_off - 0.05, t_off + after)
    net = (levels ** 2 - noise ** 2).clip(min=0.0) ** 0.5
    for name, share in (('off37', 0.37), ('off10', 0.1)):
        at = _crossing(times, net, share * steady, rising=False)
        out[name] = None if at is None else 1000.0 * (at - t_off)
    return out


def _alias(hz, rate):
    """The frequency a line at `hz` is read at on a sensor of `rate` (folded into 0 .. rate / 2)."""
    return abs(hz - rate * round(hz / rate))


def spin(stream, t0, t1, band=ERM_BAND, refine=True):
    """A motor's spin in a window: (its frequency in Hz: the strongest line of the three axes' summed spectrum in `band`, refined by a fit; that line's level;
    the whole high-passed level), m/s2; (None, None, level) where the window is too short or holds no line."""
    import numpy as np
    cut = stream.cut(t0, t1)
    rate = cal.sample_rate(cut)
    whole = cal.rms(cal.highpass(stream.cut(t0 - 0.3, t1 + 0.3)).cut(t0, t1))
    if rate is None or len(cut) < 32:
        return None, None, whole
    x = cut.a - cut.a.mean(axis=0)
    n = 8 * len(x)
    power = (np.abs(np.fft.rfft(x * np.hanning(len(x))[:, None], n=n, axis=0)) ** 2).sum(axis=1)
    freq = np.fft.rfftfreq(n, 1.0 / rate)
    inside = (freq >= band[0]) & (freq <= min(band[1], rate / 2.0 - 5.0))
    if not inside.any() or power[inside].max() <= 0.0:
        return None, None, whole
    hz = float(freq[inside][int(np.argmax(power[inside]))])
    # (the turning itself, not its second harmonic: where the line an octave under the strongest is in the band and holds SPIN_OCTAVE of its power, that is the spin)
    under = inside & (np.abs(freq - 0.5 * hz) <= 1.5)
    if under.any() and power[under].max() >= SPIN_OCTAVE * power[inside].max():
        hz = float(freq[under][int(np.argmax(power[under]))])
    if not refine:                                       # (the pitch track: the spectrum's peak is enough, to about a tenth of a bin)
        return hz, None, whole
    got = fit_lines(stream, t0, [(t0, t1)], [(hz, [1.0])], search=0.04)
    if got is None:
        return hz, None, whole
    return hz * got['scale'], level(got['tied'][0]), whole


def track(stream, t0, t1, noise):
    """A motor's level and pitch over time: [[s from t0, level m/s2 (high-passed), Hz or None]] in windows of TRACK_WINDOW every TRACK_STEP; the pitch only
    where the level clears 3 x `noise`."""
    import numpy as np
    rows = []
    for mid in np.arange(t0, t1, TRACK_STEP):
        hz, _line, whole = spin(stream, mid - TRACK_WINDOW / 2.0, mid + TRACK_WINDOW / 2.0, refine=False)
        rows.append([round(float(mid - t0), 3), whole or 0.0, hz if whole and whole > 3.0 * noise else None])
    return rows


def _mg(value):
    return None if value is None else 1000.0 * value / cal.G


def read_trial(stream, trial, played, noise, shift=0.0, rate=None):
    """One trial read from the aligned phone `stream`: a dict of plain numbers (levels in mg, complex lines in mg as [[re, im] x 3] against the trial's start),
    {'n', 'section', 'key', 'ok': False, 'why'} where it cannot be read. `played` {'on': [each segment's start], 'off'}; `noise`: the block's rest (m/s2,
    high-passed); `shift`: s the phone's record lags the schedule by (the block's own onsets say it: see read_block)."""
    on, off = [t + shift for t in played['on']], played['off'] + shift
    ends = on[1:] + [off]
    read, section = trial['read'], trial['section']
    result = {'n': trial['n'], 'section': section, 'key': trial['key'], 'rep': trial.get('rep'), 'ok': True}
    k = 1000.0 / cal.G
    spans = [(t0 + SETTLE_S, t1 - TAIL_S) for t0, t1 in zip(on, ends)]

    def fail(why):
        return dict(result, ok=False, why=why)

    def lines(got, key):
        return _c3(got['free'][key] * k)
    if section == 'transfer':
        hz = read['hz']
        left, right = ([1.0, 1.0, 0.0], [0.0, 1.0, 1.0]) if read['order'] == 'LBR' else ([0.0, 1.0, 1.0], [1.0, 1.0, 0.0])
        got = fit_lines(stream, on[0], spans, [(hz, left), (hz, right)], free=[(hz, 0), (hz, 1), (hz, 2)])
        if got is None:
            return fail('too few samples')
        solo = {'LBR': (0, 2), 'RBL': (2, 0)}[read['order']]
        c_l, c_r, c_b = got['free'][(hz, solo[0])] * k, got['free'][(hz, solo[1])] * k, got['free'][(hz, 1)] * k
        phase, alike = phase_between(c_l, c_r)
        total = c_l + c_r
        result.update(hz=hz * got['scale'], amp=read['amp'], order=read['order'], left=_c3(c_l), right=_c3(c_r), both=_c3(c_b),
                      left_mg=level(c_l), right_mg=level(c_r), both_mg=level(c_b), phase=phase, alike=alike, resid_mg=got['resid'] * k,
                      superpose=level(c_b - total) / max(level(c_b), level(total), 1e-9), tied=[_c3(c * k) for c in got['tied']],
                      level_only=read['level_only'])
        first = level(got['free'][(hz, 0)])
        last = level(got['free'][(hz, 2)])
        e_on = edges(stream, on[0], ends[0], first, noise)
        e_off = edges(stream, on[2], off, last, noise)
        result['edges'] = {'first': 'left' if read['order'] == 'LBR' else 'right', 'on10': e_on['on10'], 'on63': e_on['on63'], 'on90': e_on['on90'],
                           'off37': e_off['off37'], 'off10': e_off['off10']}
    elif section == 'linearity':
        hz, amps = read['hz'], read['amps']
        got = fit_lines(stream, on[0], spans, [(hz, list(amps))])
        if got is None:
            return fail('too few samples')
        cs = [got['free'][(hz, j)] * k for j in range(len(amps))]
        result.update(hz=hz * got['scale'], side=read['side'], band=read['band'], amps=list(amps), mg=[level(c) for c in cs], lines=[_c3(c) for c in cs],
                      phase=[phase_between(cs[0], c)[0] for c in cs], resid_mg=got['resid'] * k, level_only=read['level_only'])
    elif section == 'twotone':
        f1, f2 = read['low_hz'], read['high_hz']
        same = abs(f1 - f2) < 0.5
        if same:
            got = fit_lines(stream, on[0], spans, [(f1, [read['low_amp'], read['low_amp'], 0.0]), (f1, [0.0, read['high_amp'], read['high_amp']])],
                            free=[(f1, 0), (f1, 1), (f1, 2)])
            if got is None:
                return fail('too few samples')
            low, both, high = (got['free'][(f1, j)] * k for j in range(3))
            total = low + high
            result.update(same=True, low_mg=level(low), high_mg=level(high), both_mg=level(both), phase=phase_between(low, high)[0],
                          superpose=level(both - total) / max(level(both), level(total), 1e-9), low=_c3(low), high=_c3(high), both=_c3(both))
        else:
            products = [f for f in (abs(f2 - f1), abs(2 * f1 - f2), abs(2 * f2 - f1), f1 + f2, 2 * f1, 2 * f2)
                        if f > 12.0 and not refused(f, rate) and min(abs(_alias(f, rate) - _alias(g, rate)) for g in (f1, f2)) > 6.0]
            # (apart from the tones AS THE PHONE READS THEM: a product over half the rate folds down, and one that folds onto a tone would read the tone's level)
            products = sorted(set(round(f, 2) for f in products))
            got = fit_lines(stream, on[0], spans, [(f1, [1.0, 1.0, 0.0]), (f2, [0.0, 1.0, 1.0])],
                            free=[(f1, 0), (f1, 1), (f2, 1), (f2, 2)] + [(f, 1) for f in products] + [(f, 0) for f in products])
            if got is None:
                return fail('too few samples')
            lo0, lo1, hi1, hi2 = (got['free'][key] * k for key in ((f1, 0), (f1, 1), (f2, 1), (f2, 2)))
            result.update(same=False, low_mg=level(lo0), high_mg=level(hi2), low_with=level(lo1), high_with=level(hi1),
                          low_phase=phase_between(lo0, lo1)[0], high_phase=phase_between(hi2, hi1)[0],
                          products=[[f, level(got['free'][(f, 1)] * k), level(got['free'][(f, 0)] * k)] for f in products],
                          low=_c3(lo0), high=_c3(hi2), low_both=_c3(lo1), high_both=_c3(hi1))
        result.update(side=read['side'], low_hz=f1 * got['scale'], high_hz=f2 * got['scale'], low_amp=read['low_amp'], high_amp=read['high_amp'], resid_mg=got['resid'] * k)
    elif section == 'detune':
        f, f2 = read['hz'], read['hz2']
        got = fit_lines(stream, on[0], spans, [(f, [1.0, 1.0, 1.0])], free=[(f, 0), (f, 1), (f2, 1), (f, 2)])
        if got is None:
            return fail('too few samples')
        before, right, left, after = (got['free'][key] * k for key in ((f, 0), (f, 1), (f2, 1), (f, 2)))
        times, levels = envelope(stream, on[1] + SETTLE_S, ends[1] - TAIL_S, window=max(ENV_WINDOW, 3.0 / f))
        top, bottom = (_mg(float(max(levels))), _mg(float(min(levels)))) if len(levels) else (None, None)

        def angle(total):
            """The left/right phase (degrees, 0..180) that gives the level `total` from the two sides' own levels (the cosine law)."""
            a, b = level(left), level(right)
            return None if a <= 0.0 or b <= 0.0 else math.degrees(math.acos(max(-1.0, min(1.0, (level(total) ** 2 - a * a - b * b) / (2.0 * a * b)))))
        turned = 360.0 * (f2 - f) * got['scale'] * (on[2] - on[1])
        result.update(hz=f * got['scale'], hz2=f2 * got['scale'], amp=read['amp'], left_mg=level(left), right_mg=level(right), before_mg=level(before), after_mg=level(after),
                      beat_top=top, beat_bottom=bottom, phase_before=angle(before), phase_after=angle(after), turned=turned,
                      seg_s=on[2] - on[1], before=_c3(before), after=_c3(after), left=_c3(left), right=_c3(right), resid_mg=got['resid'] * k)
    elif section == 'padsum':
        late = [(max(t0 + SETTLE_S, t1 - 0.2), t1 - TAIL_S) for t0, t1 in zip(on, ends)]
        whole = [cal.rms(cal.highpass(stream.cut(t0 - 0.3, t1 + 0.3)).cut(t0, t1)) for t0, t1 in late]
        net = [None if w is None else _mg(math.sqrt(max(w * w - noise * noise, 0.0))) for w in whole]
        net = net + [None] * (3 - len(net))
        result.update(motor=read['motor'], drive=read['drive'], hz=read['hz'], amp=read['amp'], first_mg=net[0], together_mg=net[1], last_mg=net[2])
        if read['hz']:
            got = fit_lines(stream, on[0], late[:2], [(read['hz'], [1.0, 1.0])])
            if got is None:
                return fail('too few samples')
            alone, with_pad = got['free'][(read['hz'], 0)] * k, got['free'][(read['hz'], 1)] * k
            result.update(tone_mg=level(alone), tone_with=level(with_pad), tone_phase=phase_between(alone, with_pad)[0], tone=_c3(alone), tone_both=_c3(with_pad))
        hz_spin, line, _w = spin(stream, *late[-1]) if read['hz'] else spin(stream, *late[0])
        hz_with, line_with, _w = spin(stream, *late[1])
        result.update(spin_hz=hz_spin, spin_mg=_mg(line), spin_with_hz=hz_with, spin_with_mg=_mg(line_with))
        if None not in (net[0], net[1], net[2]) and net[0] > 0.0 and net[2] > 0.0:
            # (the motor in the middle segment has turned for 0.45 s and in the last for 0.9 s: its own level then and now differ by its rise, which the
            # pitch says; the sum's law is read against the last segment's level, an upper bound of what the motor gave in the middle)
            result['power_sum'] = math.hypot(net[0], net[2])
            result['amp_sum'] = net[0] + net[2]
    elif section == 'erm':
        drives = read['drives']
        steady = []
        for j, (t0, t1) in enumerate(zip(on, ends)):
            hz_spin, line, whole = spin(stream, max(t0 + min(SETTLE_ERM, 0.6 * (t1 - t0)), t1 - STEADY_ERM), t1 - TAIL_S)
            steady.append({'drive': drives[j], 'hz': hz_spin, 'line_mg': _mg(line), 'mg': None if whole is None else _mg(math.sqrt(max(whole * whole - noise * noise, 0.0)))})
        result.update(motor=read['motor'], drives=list(drives), steady=steady, track=[[t, _mg(w), hz] for t, w, hz in track(stream, on[0] - 0.2, off + 1.0, noise)],
                      t_change=[t - on[0] + 0.2 for t in on[1:] + [off]])
        top = max((s['mg'] or 0.0) for s in steady) * cal.G / 1000.0
        if len(drives) == 1:
            e = edges(stream, on[0], off, top, noise, lead=0.15, after=1.0)
            result['edges'] = e
    return result


def onset_shift(stream, plan, played, noise):
    """How far the phone's record lags the schedule (s): the median, over the block's Switch-only trials, of when the envelope reaches half its settled level
    after the command (an LRA answers in about 3 ms, so this is the alignment's own error plus the relay); 0 where none can be read."""
    import numpy as np
    late = []
    for item in played:
        trial = plan['trials'][item['n']]
        first = trial['segments'][0]
        if first['strong'] or first['weak'] or not (first['left'] or first['right']):
            continue
        t_on = item['on'][0]
        steady = cal.rms(cal.highpass(stream.cut(t_on + 0.1, t_on + first['s'] + 0.2)).cut(t_on + SETTLE_S + 0.03, t_on + first['s'] - 0.06))
        if not steady or steady < 5.0 * noise:
            continue
        times, levels = envelope(stream, t_on - 0.08, t_on + 0.12)
        at = _crossing(times, levels, 0.5 * steady)
        if at is not None:
            late.append(at - t_on)
    return float(np.median(late)) if len(late) >= 3 else 0.0


def read_block(got, t_rest, plan, played, out=print):
    """A block's trials read from its aligned phone record `got` (phone_module.prepare): {'noise_mg', 'shift', 'readings': [read_trial]}."""
    stream = got['stream']
    noise = cal.rms(cal.highpass(stream.cut(t_rest, t_rest + LEAD_S)).cut(t_rest + 0.3, t_rest + LEAD_S - 0.4))
    if not noise:
        raise RuntimeError("the phone recorded no opening rest")
    shift = onset_shift(stream, plan, played, noise)
    if abs(shift) > SHIFT_MAX:
        out("  the Switch's onsets lie {:+.0f} ms off the schedule (over {:.0f} ms): the block's alignment is doubtful, its readings are taken as aligned".format(1000.0 * shift, 1000.0 * SHIFT_MAX))
        shift = 0.0
    readings = []
    for item in played:
        trial = plan['trials'][item['n']]
        try:
            readings.append(read_trial(stream, trial, item, noise, shift, got.get('rate')))
        except (ValueError, ArithmeticError, IndexError) as e:
            readings.append({'n': trial['n'], 'section': trial['section'], 'key': trial['key'], 'ok': False, 'why': str(e)})
    return {'noise_mg': _mg(noise), 'shift': shift, 'rate': got.get('rate'), 'readings': readings}


# ---- the results ----

def _stat(values):
    """(mean, spread as a share of the mean, n) of the values that are not None; (None, None, 0) with none."""
    values = [v for v in values if v is not None]
    if not values:
        return None, None, 0
    mean = sum(values) / len(values)
    sd = math.sqrt(sum((v - mean) ** 2 for v in values) / (len(values) - 1)) if len(values) > 1 else 0.0
    return mean, (sd / abs(mean) if mean else 0.0), len(values)


def circular(degrees):
    """(the mean direction in degrees, the spread in degrees: the circular standard deviation, 0 for one value) of angles; (None, None) with none."""
    angles = [math.radians(d) for d in degrees if d is not None]
    if not angles:
        return None, None
    z = sum(cmath.exp(1j * a) for a in angles) / len(angles)
    r = min(abs(z), 1.0)
    return math.degrees(cmath.phase(z)), math.degrees(math.sqrt(-2.0 * math.log(r))) if r > 1e-9 else 180.0


def _mean_c3(rows):
    import numpy as np
    return None if not rows else np.mean([c3(r) for r in rows], axis=0)


def summarise(plan, readings):
    """Every condition over its repeats, per section: {'transfer': [...], 'linearity': [...], ...} of plain rows (mean, spread, n), each level also as a
    person's ('*_person', the jug's factor; the same figure for a seated run). `readings`: every block's, any order."""
    load = plan.get('load', 'jug')
    by = {}
    for r in readings:
        if r.get('ok'):
            by.setdefault((r['section'], r['key']), []).append(r)
    out = {s: [] for s in SECTIONS}
    order = list(dict.fromkeys((t['section'], t['key']) for t in sorted(plan['trials'], key=lambda t: (SECTIONS.index(t['section']), _natural(t['key'])))))
    for section, key in order:
        rows = by.get((section, key))
        if not rows:
            out[section].append({'key': key, 'n': 0})
            continue
        first = rows[0]
        if section == 'transfer':
            hz = first['hz']
            band = key.split()[0]
            row = {'key': key, 'band': band, 'hz': _stat([r['hz'] for r in rows])[0], 'amp': first['amp'], 'n': len(rows), 'level_only': first['level_only']}
            for name in ('left', 'right', 'both'):
                mean, spread, _n = _stat([r[name + '_mg'] for r in rows])
                row[name + '_mg'], row[name + '_spread'] = mean, spread
                row[name + '_person'] = person_mg('sw', hz, mean, load)
            row['in_band'] = norm_factor('sw', hz, load)[1]
            row['phase'], row['phase_spread'] = circular([r['phase'] for r in rows])
            row['alike'] = _stat([r['alike'] for r in rows])[0]
            row['superpose'] = _stat([r['superpose'] for r in rows])[0]
            row['both_over_power'] = row['both_mg'] / math.hypot(row['left_mg'], row['right_mg']) if row['left_mg'] or row['right_mg'] else None
            # (the absolute phase, against the command: whether it repeats says whether a tone's phase can be known from when it was started)
            row['abs_spread'] = {name: circular([math.degrees(cmath.phase(sum(c3(r[name])))) for r in rows])[1] for name in ('left', 'right')}
            row['resid_mg'] = _stat([r['resid_mg'] for r in rows])[0]
            for name in ('on10', 'on63', 'on90', 'off37', 'off10'):
                row[name] = _stat([r['edges'][name] for r in rows])[0]
            # (the transfer itself, mg per unit of amplitude on the three axes: the left's phase is taken as the reference in every repeat, so the mean keeps the
            # left/right phase whatever the absolute phase did)
            turned = {'left': [], 'right': [], 'both': []}
            for r in rows:
                ref = sum(c3(r['left']))
                turn = cmath.exp(-1j * cmath.phase(ref)) if abs(ref) > 0.0 else 1.0
                for name in turned:
                    turned[name].append(_c3(c3(r[name]) * turn / r['amp']))
            row['transfer'] = {name: _c3(_mean_c3(turned[name])) for name in turned}
        elif section == 'linearity':
            amps = first['amps']
            mg = [_stat([r['mg'][j] for r in rows]) for j in range(len(amps))]
            row = {'key': key, 'side': first['side'], 'band': first['band'], 'hz': first['hz'], 'amps': amps, 'mg': [m[0] for m in mg], 'spread': [m[1] for m in mg],
                   'phase': [circular([r['phase'][j] for r in rows])[0] for j in range(len(amps))], 'n': len(rows), 'level_only': first['level_only']}
        elif section == 'twotone':
            row = {'key': key, 'side': first['side'], 'low_hz': first['low_hz'], 'high_hz': first['high_hz'], 'same': first['same'], 'n': len(rows)}
            for name in ('low_mg', 'high_mg') + (('both_mg', 'superpose') if first['same'] else ('low_with', 'high_with')):
                row[name], row[name + '_spread'], _n = _stat([r[name] for r in rows])
            if first['same']:
                row['phase'], row['phase_spread'] = circular([r['phase'] for r in rows])
            else:
                row['low_keeps'] = row['low_with'] / row['low_mg'] if row['low_mg'] else None
                row['high_keeps'] = row['high_with'] / row['high_mg'] if row['high_mg'] else None
                row['products'] = [[f, _stat([r['products'][j][1] for r in rows])[0], _stat([r['products'][j][2] for r in rows])[0]] for j, (f, _a, _b) in enumerate(first['products'])]
        elif section == 'detune':
            row = {'key': key, 'hz': first['hz'], 'hz2': first['hz2'], 'n': len(rows)}
            for name in ('left_mg', 'right_mg', 'before_mg', 'after_mg', 'beat_top', 'beat_bottom', 'turned'):
                row[name], row[name + '_spread'], _n = _stat([r[name] for r in rows])
            row['phase_before'], row['before_spread'] = circular([r['phase_before'] for r in rows])
            row['phase_after'], row['after_spread'] = circular([r['phase_after'] for r in rows])
            # (the cosine law gives the phase without its sign: the detune moved it by `turned`, so the phase after is +/- before +/- turned folded to 0..180)
            fits = []
            for r in rows:
                if r['phase_before'] is None or r['phase_after'] is None:
                    continue
                guesses = [abs((s * r['phase_before'] + r['turned'] + 180.0) % 360.0 - 180.0) for s in (1.0, -1.0)]
                fits.append(min(abs(g - r['phase_after']) for g in guesses))
            row['steer_error'] = _stat(fits)[0]
        elif section == 'padsum':
            row = {'key': key, 'motor': first['motor'], 'drive': first['drive'], 'hz': first['hz'], 'n': len(rows)}
            for name in ('first_mg', 'together_mg', 'last_mg', 'power_sum', 'amp_sum', 'tone_mg', 'tone_with', 'spin_hz', 'spin_with_hz', 'spin_mg'):
                row[name], row[name + '_spread'], _n = _stat([r.get(name) for r in rows])
            row['tone_phase'], row['tone_phase_spread'] = circular([r.get('tone_phase') for r in rows])
            row['law'] = sum_law(row['together_mg'], row['power_sum'], row['amp_sum'], max(row['together_mg_spread'] or 0.0, 0.05))
        else:
            row = {'key': key, 'motor': first['motor'], 'drives': first['drives'], 'n': len(rows), 'steady': []}
            for j, drive in enumerate(first['drives']):
                hz, hz_spread, _n = _stat([r['steady'][j]['hz'] for r in rows])
                mg, mg_spread, _n = _stat([r['steady'][j]['mg'] for r in rows])
                row['steady'].append({'drive': drive, 'hz': hz, 'hz_spread': hz_spread, 'mg': mg, 'mg_spread': mg_spread,
                                      'person': person_mg('pad', hz or 35.0, mg, load), 'line_mg': _stat([r['steady'][j]['line_mg'] for r in rows])[0]})
            if len(first['drives']) == 1:
                for name in ('on10', 'on63', 'on90', 'off37', 'off10'):
                    row[name] = _stat([r['edges'][name] for r in rows])[0]
            else:
                row['pitch_settle'] = _stat([pitch_settle(r) for r in rows])[0]
        out[section].append(row)
    for row in out['padsum']:
        if row.get('n') and row['motor'] == 'both' and row['first_mg'] is not None:       # (the weak motor alone: the erm section's step at this drive)
            alone = [st['mg'] for r in out['erm'] if r.get('n') and r['motor'] == 'weak' and len(r['drives']) == 1 for st in r['steady'] if abs(st['drive'] - row['drive']) < 1e-6]
            if alone and alone[0] is not None:
                row['last_mg'] = alone[0]
                row['power_sum'], row['amp_sum'] = math.hypot(row['first_mg'], alone[0]), row['first_mg'] + alone[0]
                row['law'] = sum_law(row['together_mg'], row['power_sum'], row['amp_sum'], max(row['together_mg_spread'] or 0.0, 0.05))
    return out


def _natural(key):
    """A condition's key for sorting: its words, the numbers as numbers."""
    import re
    return [(0, float(w), '') if re.fullmatch(r'[0-9.]+', w) and w != '.' else (1, 0.0, w) for w in re.split(r'[ +/>]+', key) if w]


def sum_law(together, power, amplitude, spread):
    """How two vibrations added: 'power' or 'amplitude' where the level together is within twice the spread of that sum, 'less' under the power sum,
    'between', 'more', 'unclear' where the two sums are themselves within four spreads of each other, or None (unmeasured)."""
    if None in (together, power, amplitude) or power <= 0.0:
        return None
    if amplitude / power - 1.0 <= 4.0 * spread:
        return 'unclear'                                   # (one part is so much the smaller that the two sums are not told apart at this spread)
    near_power, near_amp = abs(together / power - 1.0) <= 2.0 * spread, abs(together / amplitude - 1.0) <= 2.0 * spread
    if near_power:
        return 'power'
    if near_amp:
        return 'amplitude'
    return 'less' if together < power else 'between' if together < amplitude else 'more'


def pitch_settle(reading):
    """s from a step between two drives to the pitch within 10 % of the way to its new settled value (the motor's speed dynamics); None where unread."""
    if len(reading['drives']) != 2 or reading['steady'][0]['hz'] is None or reading['steady'][1]['hz'] is None:
        return None
    h0, h1 = reading['steady'][0]['hz'], reading['steady'][1]['hz']
    change = reading['t_change'][0]
    for t, _mg_, hz in reading['track']:
        if t >= change and hz is not None and abs(hz - h1) <= 0.1 * abs(h1 - h0):
            return t - change
    return None


def _n(value, fmt='{:.0f}', none='-'):
    return none if value is None else fmt.format(value)


def report(plan, results, out=print, detail=None):
    """The results: every row to `detail` (the log), a short summary to `out`."""
    detail = detail or out
    load = plan.get('load', 'jug')
    person = "as a person (jug x factor)" if load == 'jug' else "as read ({})".format(load)
    rows = [r for r in results['transfer'] if r.get('n')]
    if rows:
        detail("Transfer, the Switch's tones at their test amplitude: mg at the phone, left / right / both; {}; the left/right phase and its spread over the repeats; "
               "both over left + right as waveforms (0: they superpose); attack 10/63/90 % and release 37/10 % in ms".format(person))
        for r in rows:
            detail("  {:>4} {:6.1f} Hz at {:.2f} x{}: L {:6.1f} (+/-{:.0f} %) R {:6.1f} (+/-{:.0f} %) both {:6.1f} (+/-{:.0f} %) mg; person {} / {} / {}{}; phase R-L {} deg +/-{} ({}alike {:.2f}); "
                   "superpose {:.2f}; both / power sum {}; attack {}/{}/{} release {}/{} ms{}".format(
                       r['band'], r['hz'], r['amp'], r['n'], r['left_mg'], 100 * r['left_spread'], r['right_mg'], 100 * r['right_spread'], r['both_mg'], 100 * r['both_spread'],
                       _n(r['left_person']), _n(r['right_person']), _n(r['both_person']), '' if r['in_band'] else ' (factor of the nearest band)',
                       _n(r['phase']), _n(r['phase_spread']), 'level only: phase not used; ' if r['level_only'] else '', r['alike'], r['superpose'], _n(r['both_over_power'], '{:.2f}'),
                       _n(r['on10']), _n(r['on63']), _n(r['on90']), _n(r['off37']), _n(r['off10']),
                       '; absolute phase spread L {} R {} deg'.format(_n(r['abs_spread']['left']), _n(r['abs_spread']['right']))))
        for band in ('low', 'high'):
            mine = [r for r in rows if r['band'] == band]
            wave = [r for r in mine if not r['level_only'] and r['left_mg'] and r['right_mg']]
            if not mine:
                continue
            best = {name: max(mine, key=lambda r: r[name + '_mg'] or 0.0) for name in ('left', 'right', 'both')}
            out("Switch {} band: strongest at {} (left {:.0f} Hz {:.0f} mg, right {:.0f} Hz {:.0f} mg, both {:.0f} Hz {:.0f} mg; {} {:.0f} / {:.0f} / {:.0f})".format(
                band, "amplitude {:.2f}".format(mine[0]['amp']), best['left']['hz'], best['left']['left_mg'], best['right']['hz'], best['right']['right_mg'],
                best['both']['hz'], best['both']['both_mg'], person, best['left']['left_person'], best['right']['right_person'], best['both']['both_person']))
            if wave:
                locked = [r for r in wave if r['phase_spread'] is not None and r['phase_spread'] <= PHASE_LOCKED and r['n'] > 1]
                cancel = [r for r in wave if r['both_mg'] < max(r['left_mg'], r['right_mg'])]
                good = [r for r in wave if r['superpose'] is not None and r['superpose'] <= SUPERPOSE]
                out("  left/right phase repeats within {:.0f} deg at {} of {} frequencies (locked there: it can be modelled; elsewhere free-running); both = left + right as "
                    "waveforms at {} of {}; both weaker than the better side alone at {}".format(
                        PHASE_LOCKED, len(locked), len(wave), len(good), len(wave), ', '.join('{:.0f}'.format(r['hz']) for r in cancel) + ' Hz' if cancel else "no frequency"))
    rows = [r for r in results['linearity'] if r.get('n')]
    if rows:
        detail("Linearity: mg per amplitude step, and the phase against the first step")
        groups = {}
        for r in rows:
            detail("  {:>5} {:>4} {:6.1f} Hz x{}: {}".format(r['side'], r['band'], r['hz'], r['n'], ', '.join(
                '{:.2f}: {} mg (+/-{} %, {} deg)'.format(a, _n(m, '{:.1f}'), _n(None if s is None else 100 * s), _n(p)) for a, m, s, p in zip(r['amps'], r['mg'], r['spread'], r['phase']))))
            groups.setdefault((r['side'], r['band'], float(r['key'].split()[2])), []).extend(zip(r['amps'], r['mg']))      # (by the frequency asked: the fitted one differs in its last digit)
        said = []
        for (side, band, hz), points in sorted(groups.items()):
            to = linear_to(points)
            said.append("{} {} {:.0f} Hz {}".format(side, band, hz, "to {:.2f}".format(to) if to is not None else "unread"))
        out("Linearity (mg per unit of amplitude within {:.0f} % of the low steps' line): {}".format(100 * LINEAR_TOL, '; '.join(said)))
    rows = [r for r in results['twotone'] if r.get('n')]
    if rows:
        detail("Two tones on one actuator: each line's level alone and with the other on; the strongest intermodulation line")
        worst, sames = 0.0, []
        for r in rows:
            if r['same']:
                sames.append(r)
                detail("  {:>5} {:.1f} Hz on both bands x{}: low {:.1f} mg, high {:.1f} mg, together {:.1f} mg; phase high-low {} deg +/-{}; superpose {:.2f}".format(
                    r['side'], r['low_hz'], r['n'], r['low_mg'], r['high_mg'], r['both_mg'], _n(r['phase']), _n(r['phase_spread']), r['superpose']))
                continue
            product = max(r['products'], key=lambda p: (p[1] or 0.0) - (p[2] or 0.0), default=None)
            rel = None if product is None or not max(r['low_mg'], r['high_mg']) else max((product[1] or 0.0) - (product[2] or 0.0), 0.0) / max(r['low_mg'], r['high_mg'])
            worst = max(worst, rel or 0.0)
            detail("  {:>5} {:.1f} + {:.1f} Hz x{}: low {:.1f} -> {:.1f} mg (x{}), high {:.1f} -> {:.1f} mg (x{}); strongest product {} ({} of the stronger line)".format(
                r['side'], r['low_hz'], r['high_hz'], r['n'], r['low_mg'], r['low_with'], _n(r['low_keeps'], '{:.2f}'), r['high_mg'], r['high_with'], _n(r['high_keeps'], '{:.2f}'),
                '-' if product is None else '{:.0f} Hz {:.1f} mg'.format(product[0], product[1] or 0.0), _n(rel, '{:.0%}')))
        keeps = [v for r in rows if not r['same'] for v in (r['low_keeps'], r['high_keeps']) if v is not None]
        out("Two tones on one actuator: a line keeps x{} to x{} of its level with the other on; intermodulation at most {:.0%} of the stronger line{}".format(
            _n(min(keeps) if keeps else None, '{:.2f}'), _n(max(keeps) if keeps else None, '{:.2f}'), worst,
            ''.join("; {} at one frequency on both bands: together {:.0f} mg against {:.0f} + {:.0f} (phase {} deg +/-{})".format(
                r['side'], r['both_mg'], r['low_mg'], r['high_mg'], _n(r['phase']), _n(r['phase_spread'])) for r in sames)))
    rows = [r for r in results['detune'] if r.get('n')]
    if rows:
        for r in rows:
            detail("  detune {:6.1f} Hz (left to {:.1f} Hz for a while) x{}: left {:.1f} mg, right {:.1f} mg; both before {:.1f} mg (phase {} deg +/-{}), after {:.1f} mg (phase {} deg +/-{}); "
                   "the beat {} to {} mg (in phase {:.1f}, against {:.1f}); the detune turns the phase by {:.0f} deg: off by {} deg".format(
                       r['hz'], r['hz2'], r['n'], r['left_mg'], r['right_mg'], r['before_mg'], _n(r['phase_before']), _n(r['before_spread']), r['after_mg'], _n(r['phase_after']),
                       _n(r['after_spread']), _n(r['beat_bottom'], '{:.1f}'), _n(r['beat_top'], '{:.1f}'), r['left_mg'] + r['right_mg'], abs(r['left_mg'] - r['right_mg']), r['turned'], _n(r['steer_error'])))
        errors = [r['steer_error'] for r in rows if r['steer_error'] is not None]
        out("Detune (steering the left/right phase by playing one side a step off): the phase after is {} deg off the prediction (mean over {} frequencies; under about 30: "
            "it can be steered)".format(_n(sum(errors) / len(errors) if errors else None), len(errors)))
    rows = [r for r in results['padsum'] if r.get('n')]
    if rows:
        said = []
        for r in rows:
            detail("  pad + Switch {}: x{}: first {} mg, together {} mg, last {} mg; powers {} mg, amplitudes {} mg: {}; the Switch's line {} -> {} mg with the motor (phase {} deg +/-{}); "
                   "the motor turns at {} Hz ({} with the tone)".format(r['key'], r['n'], _n(r['first_mg'], '{:.1f}'), _n(r['together_mg'], '{:.1f}'), _n(r['last_mg'], '{:.1f}'),
                                                                         _n(r['power_sum'], '{:.1f}'), _n(r['amp_sum'], '{:.1f}'), r['law'] or 'unmeasured', _n(r['tone_mg'], '{:.1f}'),
                                                                         _n(r['tone_with'], '{:.1f}'), _n(r['tone_phase']), _n(r['tone_phase_spread']), _n(r['spin_hz'], '{:.1f}'), _n(r['spin_with_hz'], '{:.1f}')))
            said.append("{}: {}".format(r['key'], r['law'] or 'unmeasured'))
        out("Pad with the Switch, and the pad's two motors (how the levels add): " + '; '.join(said))
    rows = [r for r in results['erm'] if r.get('n')]
    if rows:
        for motor in ('strong', 'weak'):
            steps = [r for r in rows if r['motor'] == motor and len(r['drives']) == 1]
            pairs = [r for r in rows if r['motor'] == motor and len(r['drives']) == 2]
            if not steps:
                continue
            for r in steps:
                s = r['steady'][0]
                detail("  {} motor at {:.2f} x{}: {} Hz (+/-{} %), {} mg (+/-{} %; its line {} mg; {} {}); to 10/63/90 % in {}/{}/{} ms, back to 37/10 % in {}/{} ms".format(
                    motor, s['drive'], r['n'], _n(s['hz'], '{:.1f}'), _n(None if s['hz_spread'] is None else 100 * s['hz_spread']), _n(s['mg'], '{:.1f}'),
                    _n(None if s['mg_spread'] is None else 100 * s['mg_spread']), _n(s['line_mg'], '{:.1f}'), person, _n(s['person'], '{:.1f}'),
                    _n(r.get('on10')), _n(r.get('on63')), _n(r.get('on90')), _n(r.get('off37')), _n(r.get('off10'))))
            for r in pairs:
                detail("  {} motor {} x{}: {} -> {} Hz, the pitch settles in {} s".format(motor, r['key'].split()[-1], r['n'], _n(r['steady'][0]['hz'], '{:.1f}'),
                                                                                         _n(r['steady'][1]['hz'], '{:.1f}'), _n(r.get('pitch_settle'), '{:.2f}')))
            out("Pad {} motor, drive: Hz / mg ({}): {}; a full step reaches 63 % in {} ms and falls to 37 % in {} ms".format(
                motor, person, ', '.join('{:.2f}: {} / {}'.format(r['steady'][0]['drive'], _n(r['steady'][0]['hz']), _n(r['steady'][0]['person'])) for r in steps),
                _n(steps[-1].get('on63')), _n(steps[-1].get('off37'))))


def linear_to(points):
    """The highest amplitude up to which the level stays within LINEAR_TOL of the line through the lowest two read steps ([(amplitude, mg)]); None unread."""
    points = sorted((a, m) for a, m in points if m is not None and m > 0.0)
    if len(points) < 2:
        return None
    gain = sum(m for _a, m in points[:2]) / sum(a for a, _m in points[:2])
    to = points[1][0]
    for a, m in points[2:]:
        if abs(m / (gain * a) - 1.0) > LINEAR_TOL:
            break
        to = a
    return to


# ---- the run ----

def _save(path, blocks, meta, out):
    """The raw phone record of every block and all that is needed to read them again to `path` (.npz: phone_t_K, phone_a_K, meta as JSON). Rewritten after
    each block, so a run that stops keeps what it had. A failure is said and goes on."""
    import numpy as np
    try:
        arrays = {}
        for k, data in enumerate(blocks):
            if data is not None:
                arrays['phone_t_{}'.format(k)], arrays['phone_a_{}'.format(k)] = data['t'], data['a']
        os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
        tmp = path + '.tmp.npz'
        np.savez_compressed(tmp, meta=json.dumps(meta, default=list), **arrays)
        os.replace(tmp, path)
    except (OSError, TypeError, ValueError) as e:
        out("  the record could not be saved ({})".format(e))


def speaker(rig, limit, out=print, detail=None, record=None, plan=None, **options):
    """The suite on `rig` (a run.Rig with its phone, or a test's): the plan printed, each block recorded on the phone, aligned by the schedule (strict) and read,
    the record saved after every block, the summary printed. Nothing is ever stored in the calibration file. Returns (plan, results, readings).
    RuntimeError where the phone does not start at all or no block could be read."""
    detail = detail or out
    phone = getattr(rig, 'phone', None)
    if phone is None:
        raise RuntimeError("the speaker suite is read on the phone")
    rate = options.pop('rate', None)
    if rate is None and plan is None:
        # (the phone's rate decides which tones it cannot read: it is asked once it has recorded for a moment)
        if not run._phone_begin(rig):
            raise RuntimeError("the phone did not start recording (check that phyphox is running with remote access on and the phone awake): nothing was played")
        rig.hold(RATE_S)
        rate = run._phone_rate(rig)
        if rate is None:
            rate = PHONE_RATE
            out("  the phone did not say its sample rate: {:.0f} Hz is assumed for the choice of tones".format(rate))
        else:
            out("  phone: {:.1f} Hz".format(rate))
    plan = plan or build_plan(limit, rate, rig.has('erm'), rig.has('hd'), **options)
    validate(plan, limit, max(getattr(rig, 'weak_min', 0.0), ss.WEAK_MIN))
    if not plan['trials']:
        raise RuntimeError("nothing to play with these controllers and sections")
    counts = {s: sum(1 for t in plan['trials'] if t['section'] == s) for s in plan['sections']}
    out("Speaker suite: {} trials in {} blocks ({}), every condition repeated and all shuffled (seed {}): about {}; load: {}{}".format(
        len(plan['trials']), len(plan['blocks']), ', '.join('{} {}'.format(s, n) for s, n in counts.items()), plan['seed'], run._minutes(plan_seconds(plan)), plan['load'],
        " (readings are also given as a person's: jug x the fitted factor per actuator and band; nothing is stored)" if plan['load'] == 'jug' else " (nothing is stored)"))
    meta = {'kind': KIND, 'plan': plan, 'blocks': [], 'date': time.strftime('%Y-%m-%dT%H:%M:%S')}
    raw, readings = [], []
    try:
        for k, block in enumerate(plan['blocks']):
            if not run._phone_begin(rig):
                detail("  block {}: the phone did not start recording: skipped".format(k + 1))
                raw.append(None)
                meta['blocks'].append({'skipped': 'phone'})
                continue
            first = len(getattr(rig, 'drive_log', ()))
            t_rest, played = play_block(rig, plan, block, limit, out)
            data = phone.finish()
            started = getattr(phone, 'started', None)
            drives = [list(w) for w in list(getattr(rig, 'drive_log', ()))[first:]]
            raw.append(data)
            entry = {'t_rest': t_rest, 'played': played, 'started': list(started) if started else None, 'drives': drives}
            meta['blocks'].append(entry)
            if record:                                   # the raw record first: whatever the reading below does, what was played and recorded is on disk
                _save(record, raw, meta, out)
            try:
                got = None if data is None else phone_module.prepare(data, None, [tuple(w) for w in drives], started, detail, strict=True)
                block_read = None if got is None else read_block(got, t_rest, plan, played, detail)
            except Exception as e:                       # (a reading that fails must not lose the blocks still to play: --reanalyse reads the kept record again)
                got, block_read = False, None
                entry['error'] = repr(e)
                out("  block {} of {}: reading it failed ({!r}): its trials are not read (the record is kept)".format(k + 1, len(plan['blocks']), e))
            if got is False:
                pass
            elif got is None:
                entry['refused'] = True
                out("  block {} of {}: the phone's record could not be aligned with what was played: its {} trials are not read (the record is kept)".format(k + 1, len(plan['blocks']), len(block)))
            else:
                entry.update(noise_mg=block_read['noise_mg'], shift=block_read['shift'], rate=block_read['rate'])
                readings += block_read['readings']
                failed = sum(1 for r in block_read['readings'] if not r.get('ok'))
                out("  block {} of {}: {} trials read{}, phone noise {:.2f} mg, record {:+.0f} ms against the schedule".format(
                    k + 1, len(plan['blocks']), len(block) - failed, ' ({} not)'.format(failed) if failed else '', block_read['noise_mg'], 1000.0 * block_read['shift']))
            meta['readings'] = readings
            if record:
                _save(record, raw, meta, out)
    finally:
        run._silence(rig)
    if not readings:
        raise RuntimeError("no block could be read (see the lines above)")
    results = summarise(plan, readings)
    meta['results'] = results
    if record:
        _save(record, raw, meta, out)
        out("Raw record, plan and readings: {} (--reanalyse reads it again)".format(record))
    report(plan, results, out, detail)
    return plan, results, readings


def is_record(path):
    """Whether `path` is a saved speaker run or A/B (its meta's kind)."""
    import numpy as np
    try:
        with np.load(path, allow_pickle=False) as z:
            return json.loads(str(z['meta'])).get('kind') in (KIND, KIND_AB)
    except (OSError, ValueError, KeyError):
        return False


def load_record(path):
    """(meta, [each block's raw phone record or None]) of a saved run."""
    import numpy as np
    with np.load(path, allow_pickle=False) as z:
        meta = json.loads(str(z['meta']))
        n = len(meta.get('blocks') or meta.get('plays') or ())
        raw = [{'t': z['phone_t_{}'.format(k)], 'a': z['phone_a_{}'.format(k)]} if 'phone_t_{}'.format(k) in z.files else None for k in range(n)]
    return meta, raw


def reanalyse(path, out=print, detail=None):
    """A saved run read again with today's code: nothing is played or stored. (plan, results, readings); an A/B record: ab_report's result."""
    meta, raw = load_record(path)
    if meta.get('kind') == KIND_AB:
        return ab_report(meta, raw, out, detail)
    plan, readings = meta['plan'], []
    for k, (entry, data) in enumerate(zip(meta['blocks'], raw)):
        if data is None or 'played' not in entry:
            continue
        started = tuple(entry['started']) if entry.get('started') else None
        got = phone_module.prepare(data, None, [tuple(w) for w in entry['drives']], started, detail or out, strict=True)
        if got is None:
            out("  block {}: not aligned: not read".format(k + 1))
            continue
        readings += read_block(got, entry['t_rest'], plan, entry['played'], detail or out)['readings']
    if not readings:
        raise RuntimeError("no block of the record could be read")
    results = summarise(plan, readings)
    report(plan, results, out, detail)
    return plan, results, readings


# ---- A/B: two builds or settings on the same stretch of a drive, interleaved ----

AB_ROUNDS = 3
AB_SECONDS = 30.0
AB_REST = 3.0
AB_BANDS = (('pad', 'pad 18-70 Hz', (18.0, 70.0)), ('sw', 'Switch 110-150 Hz', (110.0, 150.0)), ('sw', 'Switch 150-200 Hz', (150.0, 200.0)), ('sw', 'Switch 300-340 Hz', (300.0, 340.0)))
# The stretch through one build's own shaker process (its calrun.live_player, its settings reader, its capture reader), run with that build's tree first on the
# path: argv = tree, capture, start, seconds, settings overrides (JSON), where the result goes (JSON: when the stretch started and ended on the monotonic clock).
FEED_CODE = r"""
import json, os, sys
tree, capture, start, seconds, overrides, result = sys.argv[1:7]
sys.path.insert(0, os.path.join(tree, 'scripts'))
sys.path.insert(0, tree)
import ffb_benchmark, ffb_tools
from oversteer import seat_shaker_calrun as run
settings = run.shaker_settings(ffb_tools.config_dir())
settings.update(json.loads(overrides))
_meta, samples = ffb_benchmark._walk(capture)
frames, marks, began, holds = run.pick_stretch(samples, float(seconds), float(start))
if len(frames) < 100:
    sys.exit("no stretch to play")
t0, t1, rows = run.live_player(settings, out=lambda line: print(line, flush=True))(frames)
with open(result, 'w') as f:
    json.dump({'t0': t0, 't1': t1, 'rows': len(rows), 'outputs': list(settings.get('outputs') or ()), 'game': holds.get('game')}, f)
"""


def parse_variant(text):
    """'TREE[@key=value,...]' -> {'tree': the absolute path of a source tree ('.' or nothing: this one), 'set': {setting: value}, 'label'}: the build whose
    shaker process plays, and the settings it plays with beyond the app's (values read as JSON where they parse, else as text). ValueError where the tree
    has no seat shaker."""
    tree, _at, rest = text.partition('@')
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    tree = os.path.abspath(os.path.expanduser(tree)) if tree not in ('', '.') else here
    if not os.path.exists(os.path.join(tree, 'oversteer', 'seat_shaker_calrun.py')):
        raise ValueError("{} is no Countersteer source tree".format(tree))
    sets = {}
    for item in filter(None, rest.split(',')):
        key, eq, value = item.partition('=')
        if not eq or not key.strip():
            raise ValueError("a setting is key=value, not '{}'".format(item))
        try:
            sets[key.strip()] = json.loads(value)
        except ValueError:
            sets[key.strip()] = value
    return {'tree': tree, 'set': sets, 'label': text}


def feed(variant, capture, start, seconds, executable=None, timeout=None, popen=None):
    """One play of the stretch by `variant`'s build (FEED_CODE in a process of its own): {'t0', 't1', ...} or RuntimeError with what the process said."""
    import subprocess
    import sys
    import tempfile
    with tempfile.TemporaryDirectory() as folder:
        result = os.path.join(folder, 'result.json')
        argv = [executable or sys.executable, '-c', FEED_CODE, variant['tree'], capture, str(start), str(seconds), json.dumps(variant['set']), result]
        done = (popen or subprocess.run)(argv, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=timeout or seconds + 60.0, cwd=variant['tree'])
        if done.returncode != 0 or not os.path.exists(result):
            raise RuntimeError("the build at {} did not play the stretch: {}".format(variant['tree'], (done.stdout or b'').decode(errors='replace').strip()[-400:]))
        with open(result) as f:
            return json.load(f)


def ab_seconds(asked):
    """The length of a play: `asked` (--seconds) within 10 to 120 s, AB_SECONDS where nothing was asked."""
    return AB_SECONDS if asked is None else max(min(float(asked), 120.0), 10.0)


def ab_stretch(meta):
    """(rows, marks) of an A/B record's stretch, read again from its capture and walked through a synth of this build off the devices: the trace's
    rows ({'t': s from the stretch's start, 'parts'}) for the replay's event detector (cal.replay_events) and the gear changes. None where the
    capture or the analysis scripts' reader is not there."""
    try:
        import ffb_benchmark
        _meta, samples = ffb_benchmark._walk(meta['capture'])
        frames, marks, _start, _holds = run.pick_stretch(samples, float(meta['seconds']), float(meta['start']))
    except (ImportError, OSError, KeyError, ValueError):
        return None
    synth, rows, last = ss.Synth(), [], None
    for t, sample in frames:
        n = 0 if last is None else int(round(min(max(t - last, 0.0), 0.2) * ss.RATE))
        last = t
        synth.idle_time = lambda t=t: t                      # (the idle learner on the capture's time)
        synth.update(ss.Frame(ss.frame_of(sample)))
        if n:
            synth.render(n)
        rows.append({'t': t, 'parts': {k: v for k, v in synth.parts.items() if isinstance(v, (int, float))}})
    return rows, marks


AB_ENGINE_BAND = (110.0, 200.0)      # Hz: where the Switch plays the engine and no pad motor turns
AB_ENGINE_LEVEL = 0.05               # the synth's engine part at this or more: the engine plays
AB_CLEAR = 0.3                       # s from any event part for a moment to be outside the events


def ab_event_report(meta, raw, stretch, out=print, detail=None):
    """What an A/B is decided on, from the stretch's events (`stretch`: ab_stretch's) at the phone, per variant: per kind of event how many the seat
    shows, the peak, the contrast (the peak over the level before it), the onset's delay (half way from the level before to the peak) and the
    peak's (cal.event_seen, as --replay reports); and the pumping
    check: the level in AB_ENGINE_BAND per unit of the synth's engine part while its firing order is in that band, in moments with an event part
    playing against moments AB_CLEAR s from any (their ratio is 1 where an event leaves the engine alone). A play's clock against the phone's is known to the phone's start window (about
    +-0.1 s), which is in every delay. {'events': {kind: [per variant {...}]}, 'engine': [per variant {...}]}."""
    import numpy as np
    detail = detail or out
    rows, marks = stretch
    listed = cal.replay_events(rows, marks)
    times = np.asarray([row['t'] for row in rows], float)
    engine = np.asarray([row['parts'].get('engine') or 0.0 for row in rows], float)
    event = np.asarray([max(row['parts'].get(p) or 0.0 for p in cal.EVENT_PARTS) for row in rows], float)
    firing = np.asarray([row['parts'].get('hz_fire') or 0.0 for row in rows], float)
    seen, ratios, slack = [{}, {}], [[[], []], [[], []]], []
    for play, data in zip(meta['plays'], raw):
        started = play.get('started')
        if data is None or not started:
            continue
        shift = play['t0'] - 0.5 * (started[0] + started[1])         # the stretch's start on the phone's clock
        slack.append(0.5 * (started[1] - started[0]))
        t, a = np.asarray(data['t'], float), np.asarray(data['a'], float)
        stream = cal.Stream(t - shift, a, np.zeros_like(a))
        floor = cal.rms(stream.cut(0.3 - shift, AB_REST - 0.5 - shift)) or 0.0
        for when, name in listed:
            got = cal.event_seen(stream, when, floor)
            if got is not None:
                at, env = cal._envelope(stream, when - cal.EVENT_BEFORE[0], when + cal.EVENT_AFTER, floor)
                risen = np.nonzero((at >= when - slack[-1]) & (env >= got['before'] + 0.5 * (got['peak'] - got['before'])))[0]
                got['onset'] = float(at[risen[0]] - when) if len(risen) and got['peak'] > got['before'] else None      # half way from the level before to the peak
                seen[play['variant']].setdefault({'thump': 'clunk'}.get(name.split(' ')[0], name.split(' ')[0]), []).append(got)
        env, _rate = band_levels(t, a, AB_ENGINE_BAND)
        noise = float(np.sqrt((env[3:int(AB_REST / 0.1) - 5] ** 2).mean())) if len(env) > int(AB_REST / 0.1) + 20 else 0.0
        for k, level in enumerate(env):
            at = (k + 0.5) * 0.1 - shift
            if not times[0] + 0.5 <= at <= times[-1]:
                continue
            i = int(np.searchsorted(times, at))
            near = event[(times >= at - AB_CLEAR) & (times <= at + AB_CLEAR)]
            lo, hi = np.searchsorted(times, (at - 0.05, at + 0.05))
            part = float(engine[lo:max(hi, lo + 1)].mean()) if lo < len(engine) else float(engine[min(i, len(engine) - 1)])
            fire = float(firing[min(lo, len(firing) - 1)])
            if part < AB_ENGINE_LEVEL or not len(near) or not AB_ENGINE_BAND[0] <= fire <= AB_ENGINE_BAND[1]:      # (the engine's firing order in the band, with and without)
                continue
            net = math.sqrt(max(float(level) ** 2 - noise * noise, 0.0)) * 1000.0 / cal.G
            during = float(event[lo:max(hi, lo + 1)].max()) >= cal.EVENT_LEVEL
            if during or float(near.max()) < cal.EVENT_LEVEL:
                ratios[play['variant']][0 if during else 1].append(net / part)
    med = lambda v: sorted(v)[len(v) // 2]
    result = {'events': {}, 'engine': []}
    if not slack:
        out("Events: no play's clock is known against the phone's: not read.")
        return result
    out("Events of the stretch ({} in it: gear changes from the telemetry, the rest from the synth's parts), at the phone, A against B; a delay holds the phone's start window, +-{:.0f} ms:".format(
        len(listed), 1000.0 * max(slack)))
    for kind in sorted(set(seen[0]) | set(seen[1])):
        cells, row = [], []
        for which in (0, 1):
            mine = seen[which].get(kind, [])
            shows = [v for v in mine if v['shows']]
            contrast = [v['peak'] / v['before'] for v in shows if v['before'] > 0.0]          # (of the events that showed, as the peak and the delays are)
            every = [v['peak'] / v['before'] for v in mine if v['before'] > 0.0]               # and of all of them, those that did not show too
            row.append({'n': len(mine), 'shows': len(shows), 'peak': med([v['peak'] for v in shows]) * 1000.0 / cal.G if shows else None,
                        'contrast': med(contrast) if contrast else None, 'contrast_all': med(every) if every else None,
                        'delay': med([v['delay'] for v in shows]) if shows else None,
                        'onset': med([v['onset'] for v in shows if v['onset'] is not None] or [None]) if shows else None})
            cells.append("{} shows in {} of {}{}{}".format('AB'[which], len(shows), len(mine), '' if not shows else ", peak {:.0f} mg, x{} the level before, half way up {} ms after it (the peak {:.0f} ms)".format(
                row[-1]['peak'], _n(row[-1]['contrast'], '{:.1f}'), _n(None if row[-1]['onset'] is None else 1000.0 * row[-1]['onset']), 1000.0 * row[-1]['delay']),
                '' if len(shows) == len(mine) else "; x{} the level before over all {}".format(_n(row[-1]['contrast_all'], '{:.1f}'), len(mine))))
        result['events'][kind] = row
        out("  {}: {}".format('gear changes' if kind == 'gear' else kind, '; '.join(cells)))
    cells = []
    for which in (0, 1):
        during, outside = ratios[which]
        row = {'during': med(during) if during else None, 'outside': med(outside) if outside else None, 'n': [len(during), len(outside)]}
        row['ratio'] = row['during'] / row['outside'] if during and outside and row['outside'] > 0.0 else None
        result['engine'].append(row)
        cells.append("{} {} mg per unit of the engine part with an event, {} without ({} and {} moments): x{}{}".format(
            'AB'[which], _n(row['during'], '{:.0f}'), _n(row['outside'], '{:.0f}'), len(during), len(outside), _n(row['ratio'], '{:.2f}'),
            '' if row['ratio'] is None else " ({:+.1f} dB)".format(20.0 * math.log10(row['ratio'])) if row['ratio'] > 0.0 else ''))
    out("Engine under events ({:.0f}-{:.0f} Hz, the Switch's band; 1 where an event leaves the engine alone, more where the event itself plays there): {}".format(
        AB_ENGINE_BAND[0], AB_ENGINE_BAND[1], '; '.join(cells)))
    return result


def ab_order(rounds):
    """A, B, A, B, ...: [0, 1] x rounds."""
    return [k % 2 for k in range(2 * rounds)]


def ab(phone, variants, capture, start, seconds=AB_SECONDS, rounds=AB_ROUNDS, load='jug', out=print, detail=None, record=None, play=feed, sleep=time.sleep):
    """Two variants compared on the phone: the stretch played by each in turn (A, B, A, B, ...: `rounds` each), every play recorded on its own. Returns
    ab_report's result. The shaker's own process plays, with all its guards; nothing is stored in the calibration."""
    detail = detail or out
    meta = {'kind': KIND_AB, 'variants': [v['label'] for v in variants], 'capture': capture, 'start': start, 'seconds': seconds, 'rounds': rounds, 'load': load,
            'plays': [], 'date': time.strftime('%Y-%m-%dT%H:%M:%S')}
    raw = []
    out("A/B on {} from {:.0f} s, {:.0f} s a play, {} rounds interleaved (A, B, A, B, ...): about {}".format(
        capture, start, seconds, rounds, run._minutes(2 * rounds * (seconds + 12.0 + AB_REST))))
    out("  A: {}\n  B: {}".format(variants[0]['label'], variants[1]['label']))
    for n, which in enumerate(ab_order(rounds)):
        if not phone.start():
            raise RuntimeError("the phone did not start recording")
        sleep(AB_REST)                                       # (the play's opening rest: the phone's noise)
        try:
            got = play(variants[which], capture, start, seconds)
        finally:
            sleep(1.0)
            data = phone.finish()
        raw.append(data)
        meta['plays'].append({'variant': which, 't0': got['t0'], 't1': got['t1'], 'started': list(phone.started) if getattr(phone, 'started', None) else None})
        detail("  play {} of {}: {} done ({:.1f} s)".format(n + 1, 2 * rounds, 'AB'[which], got['t1'] - got['t0']))
        if record:
            _save(record, raw, meta, out)
    if record:
        out("Raw records: {} (--reanalyse reads it again)".format(record))
    return ab_report(meta, raw, out, detail)


def ab_report(meta, raw, out=print, detail=None, stretch=None):
    """The A/B read: per band the level of every play (the whole play's band level with the opening rest's noise power taken off, mg, and as a person's), each
    variant's mean and spread over its plays, B over A, and the verdict: 'differs' only where the two means are further apart (in log level) than twice the
    standard error the plays' own spread gives (both variants' plays pooled about their own means, at least 2 %), else 'within the spread'. {'bands': [{'name', 'a', 'b', 'ratio', 'spread', 'verdict', 'plays'}]}."""
    import numpy as np
    detail = detail or out
    load = meta.get('load', 'jug')
    rows = []
    for actuator, name, band in AB_BANDS:
        levels = [[], []]
        for play, data in zip(meta['plays'], raw):
            if data is None:
                continue
            env, _rate = band_levels(data['t'], data['a'], band)
            if len(env) < 30:
                continue
            noise = float(np.sqrt((env[3:int(AB_REST / 0.1) - 5] ** 2).mean())) if len(env) > int(AB_REST / 0.1) + 20 else float(np.percentile(env, 10))
            body = env[int(AB_REST / 0.1):]
            started = play.get('started')
            if started and play.get('t1', 0.0) - play.get('t0', 0.0) >= 5.0:
                # (the stretch itself, by the feeder's clock against the phone's start (both monotonic; the phone's own start is known to a few tenths of a
                # second): the wait for the process to open its outputs, which differs from play to play, is left out)
                lo, hi = int(max(play['t0'] - started[1], AB_REST) / 0.1), int((play['t1'] - started[0] + 0.5) / 0.1)
                if hi - lo >= 50 and lo < len(env):
                    body = env[lo:hi]
            net = math.sqrt(max(float((body ** 2).mean()) - noise * noise, 0.0))
            levels[play['variant']].append(1000.0 * net / cal.G)
        if not levels[0] or not levels[1]:
            continue
        a, sa, _na = _stat(levels[0])
        b, sb, _nb = _stat(levels[1])
        pooled = [math.log(v / m) for vs, m in ((levels[0], a), (levels[1], b)) for v in vs if v > 0.0 and m > 0.0]
        spread = math.sqrt(sum(v * v for v in pooled) / max(len(pooled) - 2, 1)) if len(pooled) > 2 else None
        ratio = b / a if a > 0.0 else None
        quiet = max(a, b) < 1.0
        verdict = ('nothing played here' if quiet else 'one play each: no verdict' if spread is None or ratio is None
                   else 'differs' if abs(math.log(ratio)) > 2.0 * max(spread, 0.02) * math.sqrt(1.0 / len(levels[0]) + 1.0 / len(levels[1])) else 'within the spread')
        factor = norm_factor(actuator, math.sqrt(band[0] * band[1]), load)[0]
        rows.append({'name': name, 'a': a, 'b': b, 'ratio': ratio, 'spread': spread, 'verdict': verdict, 'plays': levels, 'person': [a * factor, b * factor]})
        detail("  {}: A {} mg, B {} mg".format(name, ', '.join('{:.1f}'.format(v) for v in levels[0]), ', '.join('{:.1f}'.format(v) for v in levels[1])))
        out("{}: A {:.1f} mg, B {:.1f} mg ({} {:.1f}, {:.1f}): B / A x{}, the plays' own spread {}: {}".format(
            name, a, b, "as a person" if load == 'jug' else "as read", a * factor, b * factor, _n(ratio, '{:.2f}'), _n(None if spread is None else 100 * spread, '{:.0f} %'), verdict))
    if not rows:
        out("No play could be read.")
        return {'bands': rows}
    result = {'bands': rows}
    stretch = ab_stretch(meta) if stretch is None else stretch
    if stretch and stretch[0]:
        result.update(ab_event_report(meta, raw, stretch, out, detail))
    else:
        out("Events: the capture ({}) could not be read here (scripts/seat-shaker-calibrate.py --reanalyse RECORD reads it with the analysis scripts): band levels only.".format(meta.get('capture')))
    return result


# ---- the command line ----

def _limit(hd_item):
    from .seat_shaker_hd import AMP_CEILING, amp_limit
    limits = cal.hd_limits(hd_item) if hd_item else ()
    return lambda hz: min(amp_limit(limits, hz), AMP_CEILING)


def reanalyse_main(path, out=print, detail=None):
    try:
        reanalyse(path, out, detail)
    except (OSError, ValueError, RuntimeError, KeyError) as e:
        out("Stopped: {}.".format(e))
        return 1
    out("Nothing stored (the speaker suite never stores anything in the calibration).")
    return 0


def main(args, found, phone_url, tools, out, detail=None, refind=None):
    """--speaker, --speaker-ab, --speaker-plan and --speaker-fit-norm from the command line (run.main's). Returns the exit code. `refind()`: the
    controllers found again (run.find), for the suite to start over once where the Switch re-enumerates under it, as the other passes do."""
    detail = detail or out
    sections = tuple(s for s in (args.speaker_sections or ','.join(SECTIONS)).split(',') if s)
    if any(s not in SECTIONS for s in sections):
        out("--speaker-sections takes {}".format(', '.join(SECTIONS)))
        return 2
    options = {'sections': sections, 'repeats': args.speaker_repeats, 'seed': args.speaker_seed, 'load': args.speaker_load}
    hd_item = None
    try:
        from .seat_shaker_process import _calibration
        hd_item = _calibration(found['hd']['ids'], found['hd']['ids'][2]) if found.get('hd') else None
    except Exception:
        pass
    limit = _limit(hd_item)
    if args.speaker_plan:
        plan = validate(build_plan(limit, PHONE_RATE, bool(found.get('erm')), bool(found.get('hd')), **options), limit)      # (the tones as a 414 Hz phone lets them be: the run asks the phone)
        out("Speaker suite plan (nothing is opened or played): {} trials in {} blocks, seed {}, about {}".format(len(plan['trials']), len(plan['blocks']), plan['seed'], run._minutes(plan_seconds(plan))))
        for t in plan['trials']:
            out("  {:3d} {:9} {:28} {}".format(t['n'], t['section'], t['key'], ' | '.join(
                '{:.2f} s{}{}{}{}'.format(s['s'], ' strong {:.2f}'.format(s['strong']) if s['strong'] else '', ' weak {:.2f}'.format(s['weak']) if s['weak'] else '',
                                          ' L {}'.format(_tone(s['left'])) if s['left'] else '', ' R {}'.format(_tone(s['right'])) if s['right'] else '') for s in t['segments'])
                + ' | rest {:.2f} s'.format(t['rest'])))
        return 0
    if not phone_url:
        out("The speaker suite is read on the phone: give its address with --phone http://HOST:PORT or in the app's settings (see docs/seat-shaker.md).")
        return 2
    rig = phone = None

    def terminated(_signum, _frame):
        raise KeyboardInterrupt
    try:
        before = signal.signal(signal.SIGTERM, terminated)
    except ValueError:
        before = None
    try:
        if args.speaker_ab:
            if tools is None:
                out("--speaker-ab reads a capture with the analysis scripts: run it as scripts/seat-shaker-calibrate.py --speaker-ab A B --capture PATH")
                return 2
            kit = tools()
            variants = [parse_variant(text) for text in args.speaker_ab]
            path = kit.capture_path(args.replay) if args.replay else None
            if not path or not os.path.exists(path):
                out("--speaker-ab needs the capture to play: --capture PATH [--start S] [--seconds N]")
                return 2
            phone = phone_module.Phone(phone_url, out=out)
            record = os.path.join(os.path.dirname(run.LOG), time.strftime('speaker-ab-%Y%m%d-%H%M%S.npz'))
            seconds = ab_seconds(args.replay_seconds)
            ab(phone, variants, path, args.replay_from or 0.0, seconds, args.speaker_rounds or AB_ROUNDS, args.speaker_load, out, detail, record)
        else:
            if hd_item is None and found.get('hd'):
                out("The Switch Pro Controller has no stored calibration: no measured limits, the encoding's ceiling only.")
            for attempt in (0, 1):
                quiet = {which: (dict(target, imu=None) if target else None) for which, target in found.items()}        # (no controller sensor is read: the phone is the reference)
                record = os.path.join(os.path.dirname(run.LOG), time.strftime('speaker-%Y%m%d-%H%M%S.npz'))
                try:
                    rig = run.open_rig(quiet, out=out)
                    rig.phone = phone_module.Phone(phone_url, out=out)
                    rig.weak_min = run.SEATED_WEAK_MIN
                    speaker(rig, limit, out, detail, record, **options)
                    break
                except (OSError, RuntimeError) as e:
                    if attempt or refind is None or not run.rebound(e):
                        if run.rebound(e) and attempt:
                            out("The controller re-enumerated again: giving up.")
                        raise
                    out("The Switch Pro Controller re-enumerated under the suite ({}: the daemon's hang recovery binds its driver again): waiting {:.0f} s for its nodes "
                        "to settle, fetching them again, and starting over once (what was read so far is kept in {}).".format(e, run.REBIND_SETTLE, record))
                    if rig is not None:
                        try:
                            rig.close()
                            rig.gate.close()
                        except OSError:
                            pass
                        rig = None
                    time.sleep(run.REBIND_SETTLE)
                    found = refind()
    except run.Busy as e:
        out("Stopped: {}".format(e))
        return 2
    except KeyboardInterrupt:
        out("Stopped; nothing stored.")
        return 130
    except (OSError, RuntimeError, ValueError) as e:
        out("Stopped: {}; nothing stored.".format(e))
        return 1
    finally:
        try:
            if rig is not None:
                rig.close()
                rig.gate.close()
        finally:
            if before is not None:
                signal.signal(signal.SIGTERM, before)
    out("Nothing stored in the calibration file (the speaker suite only measures{}).".format("; a jug is never a calibration" if args.speaker_load == 'jug' else ""))
    logging.info("speaker record: %s", record)
    return 0


def _tone(side):
    return ' + '.join('{:.0f} Hz {:.2f}'.format(hz, amp) for hz, amp in ((side[0], side[1]), (side[2], side[3])) if amp)
