"""Seat shaker output for the Nintendo Switch Pro Controller's "HD rumble": two linear resonant actuators (left and
right grip), each playing the sum of two sines, a low band (41 to 626 Hz) and a high band (82 to 1253 Hz), each with
its own amplitude. So the engine's firing frequency is played as a frequency, not as a motor's speed.

    Synth.parts --HdMapper.bands()--> ((low Hz, amp, high Hz, amp) left, (...) right) --packet()--> report 0x10

With a calibrated engine law (HdMapper.law, seat_shaker_engine) the two sides differ: the engine is a tone of its own on the right actuator (the left too while no
event needs it), a strong event's low band is on the left (its high band on both; bands_split); without one, the old mapping below, the same on both.

The device (kernel 7.0 drivers/hid/hid-nintendo.c, the driver that stays bound; nothing is unbound, no root):
- The driver's own FF_RUMBLE plays fixed frequencies (JC_RUMBLE_DFLT_LOW_FREQ 160, _HIGH_FREQ 320) and one amplitude
  for both bands (joycon_set_rumble), so frequencies need the raw report: output report 0x10, written to the
  controller's hidraw node. hidraw and the driver send through the same call (hid_hw_output_report: hidraw.c
  hidraw_send_report, hid-nintendo.c __joycon_hid_send); the report is the driver's own struct joycon_rumble_output
  (ten bytes), padded with zeros to 49 as SDL sends it and as the trial on the real controller (2026-12-06) did.
- The driver sends rumble only for an FF effect (joycon_handle_rumble_report: while its queue is not empty or for
  JC_RUMBLE_ZERO_AMP_PKT_CNT = 5 packets after one), and it has enabled vibration at probe (joycon_enable_rumble).
  With no effect playing it sends nothing, so nothing overrides these packets. A subcommand (a player LED written)
  carries the driver's last rumble data, silence: one packet of ours is replaced then, until the next.
- Rate: one packet every PERIOD = 20 ms at most (the process passes every 5 ms while this output is open), the
  driver's own limit between two output reports over USB (JC_SUBCMD_RATE_LIMITER_USB_MS; its rumble goes every
  JC_RUMBLE_PERIOD_MS = 50 ms). Until 2026-12-08 it was 12.5 ms, the cadence of the controller's input reports, which
  the first trial played cleanly; the controller was then found hung twice (no input report at all), and four times
  the driver's rate is the first suspect, not a proven cause. The daemon's relay keeps the same gap whatever it is
  sent, reads the input reports and rebinds a controller that stops (proxy/shaker_broker.py). SDL's driver
  (SDL_hidapi_switch.c) is more careful still, 30 ms ("the motors can miss the command in USB mode"), and refreshes
  a held rumble every 50 ms to keep it running: a missed packet is replaced by the next one here, a level is sent
  again every period while it plays (the refresh), and silence is sent three times, then nothing; on closing twice,
  30 ms apart. A lock-up's or the ABS's pulse (4 to 25 Hz) still has two packets a cycle at its fastest.
- The packet number (byte 1) counts 0..15 with every packet (the driver's subcmd_num does the same for its own).
- Silence however the process ends: this output also holds one FF_RUMBLE effect of zero strength playing on the
  controller's event node (endless: replay length 0). When its file closes (exit, crash, kill -9) the kernel stops
  the effect (ff-core.c input_ff_flush -> erase_effect -> ff-memless.c ml_ff_playback: FF_EFFECT_ABORTING), which
  calls the driver with zero and makes it send the neutral packet itself. Without that node the raw path is not used.
- Raw only on USB with the nintendo driver bound and both nodes writable (udev's uaccess, as Steam's rules give) or
  handed over by the proxy daemon, which hides the controller from everything else (seat_shaker_gate.py); else
  the same controller plays through the generic FF_RUMBLE path (seat_shaker_process.PadOutput) and the window says why.
  Over Bluetooth the driver times every packet against the input reports to avoid disconnections; not done here.

Encoding (dekuNukem's Nintendo_Switch_Reverse_Engineering rumble_data_table.md, the tables the kernel carries): four
bytes a side, left then right. With c = round(32 x log2(f / 10)): the high band's 9 bits are (c - 0x60) x 4 (byte 0, and
bit 0 of byte 1), the low band's 7 bits c - 0x40 (byte 2). An amplitude is a step i of 0..100 (AMPLITUDES, 0 to 1.003):
the high band's is 2 i in byte 1, the low band's 0x40 + i / 2 in byte 3 with the odd step in bit 7 of byte 2.
Neutral (silence) is 00 01 40 40: 320 Hz and 160 Hz at amplitude 0."""
import ctypes
import math
import os
import struct
import threading
import time

from .seat_shaker import (BELIEVABLE, CLUNK_HZ, SPLIT_HZ, SURGE_HZ, TREAD, feel_curve, lr_weights, minor_fade,
                          traction_frequency)
from . import seat_shaker as _ss
from .seat_shaker_engine import PeakFollower

VENDOR, PRODUCT = 0x057E, 0x2009            # the Switch Pro Controller (Joy-Cons are Bluetooth only: not played raw)
BUS_USB = 0x0003
FF_RUMBLE = 0x50
REPORT_RUMBLE = 0x10
PERIOD = 0.020                               # s between packets (see above)
CLOSE_GAP = 0.030                            # s between the two silences on closing
PACKET_LEN = 49
ZERO_PACKETS = 3                             # silence is sent this many times, then once more TAIL_GAP later, then nothing
TAIL_GAP = 0.15                              # s after the last of them: one more (a stop that the writer or the relay dropped or coalesced
                                             # left a controller vibrating until the next report; 2026-12-08, a check step's 'silent after')
LOW_HZ = (41.0, 626.0)
HIGH_HZ = (82.0, 1253.0)
NEUTRAL = bytes((0x00, 0x01, 0x40, 0x40))
FLOOR = 0.02                                 # amplitude below which a part is not played
ENGINE_HZ = (41.0, 300.0)                    # the low band's range for the engine; above it the half order is played
RESONANCE = (160.0, 320.0)                   # Hz, low and high band: where the actuators are far stronger (see HdMapper)
CHATTER_RATE = {'lock': 17.0, 'abs': 14.0}   # Hz (the synth's): lock-up and ABS pulse at the part's own rate
STRONG_HZ = (RESONANCE[0] / 2 ** 0.5, RESONANCE[0] * 2 ** 0.5)     # the octave around the low resonance (113 to 226 Hz)
STRONG = 0.3                                 # traction amplitude from which an event takes both bands and mutes the engine (the old chain)
STRONG_FADE = 0.1                            # strength over STRONG across which the event's second tone (the weak one's 320 Hz) gives way to the strong one's (bands_split)
CARRIER_APART = 0.25                         # octaves: a weak event's carrier is at least this far (a ratio) from the engine's tone (they would beat into one)
CARRIER_GLIDE = 1.0 / 24.0                   # octaves: the most a held carrier moves per CARRIER_STEP_S, when the engine's tone comes within CARRIER_APART of it
CARRIER_STEP_S = 0.02                        # s: a packet
WEAK_FADE_STEP = 0.2                         # the share of a tone's amplitude it fades (or rises) per packet when a weak event changes tone (5 packets, 100 ms: a carrier of 0.23 rises by under 0.05)
WEAK_TAIL_STEP = 0.05                        # the amplitude an ended weak event's tone loses per packet
WEAK_YIELD = 0.15                            # the share of its amplitude the engine gives up at most to a WEAK event (scaled by the event's strength), under the strong yield's continuous blend
CLUNK_CURVE = 0.75                           # a clunk's size (0..1 of the biggest) to its event level: size ** this, so the smallest shift is felt a little and the hardest is the whole event, between them a real range
MODE_FADE_S = 0.05                           # s: the engine's change of way of playing (both / right / left) is a crossfade of the sides' wants over this
CARRIER_YIELD = 0.40            # the most of the engine a weak event's carrier takes (a choice; the same ratios as at 0.5 on the RBR capture, under the strong events' 1 - ENGINE_KEEP = 0.65)
WEAK_STEP = 0.05                # the most the room a weak event takes from the engine moves a 20 ms packet in mid-event (more where the event's own amplitude rises faster)
CARRIER_FELT = 0.75             # the share of a weak event's felt level over its floor that the carrier is given room for beyond WEAK_YIELD (a choice; half is a ratio of 0.5 at the edge)
ENGINE_KEEP = 0.35                           # the share of its amplitude the engine keeps under the strongest event: an event takes over by its strength, the engine stays felt (no cutout)
PAD_GAIN_MAX = 1.5                           # the most the engine's gain into the pad's low path is raised to keep what the Switch cannot reach (pad_engine_gain)

TONE_DIP = 0.05                              # octaves about the middle of STRONG_HZ across which a carrier event changes between its tone and its octave, through zero
ENGINE_BOOST = 0.0                           # 0..1: the engine also at the high band's resonance, this share of its amplitude
# Where each actuator first FEELS a sine of that frequency on the seat (amplitude 0..1), per band, at a few frequencies
# across the band; between them it is interpolated over log frequency, outside held. NOT MEASURED YET: 0.5 everywhere is
# a conservative default until scripts/hd-feel-ladder.py has been run on the chair with the user's Switch Pro (it plays
# both bands and prints the steps; the first step felt per band and frequency / 10 is the value). The same kind of table
# as the G29's force LUT. Applied by HdMapper(compensate=True) (the shaker process), never to the audio output.
# The actuators' protection. Nothing is published for the Pro's actuators but the amplitude: the encoding's steps from
# 1.025 up "are not safe for the integrity of the linear resonant actuators" (dekuNukem's rumble_data_table.md) and the
# kernel stops at 1.003 (joycon_max_rumble_amp). AMP_CEILING is under both: no step over 1.0 is ever encoded (amp_step).
# The rest is measured on the controller itself, with its motion sensor:
# - per frequency, the amplitude from which its response stopped being linear at calibration (seat_shaker_cal.hd_onset:
#   the sign of the moving mass reaching its travel); the mapper stays LIMIT_MARGIN under it (HdMapper(limits=),
#   amp_limit). The margin is a choice.
# - while it plays, whether it delivers less for the same command than at the start of the session (SagWatch: a coil
#   that heats); it is backed off while it does.
# No duty or thermal figure exists, so there is no duty guard for the old chain: DUTY_LIMIT None. A number there (a mean square of full
# drive, as seat_shaker.DutyGuard.LIMIT) switches one on. With the engine law (seat_shaker_engine) each actuator has a guard of its own at
# seat_shaker_engine.HD_SIDE_DUTY (seat_shaker_process.hd_side_guards): the engine and the events no longer share one coil.
AMP_CEILING = 1.0
LIMIT_MARGIN = 0.7
DUTY_LIMIT = None
FLOOR_MAX = 0.7                              # the most a measured floor may be: three tenths of the range is always left
FEEL_FLOOR = {'low': ((40.0, 0.5), (80.0, 0.5), (160.0, 0.5), (320.0, 0.5)),
              'high': ((160.0, 0.5), (320.0, 0.5), (640.0, 0.5))}

# amplitude x 1000 of each step 0..100 (the kernel's joycon_rumble_amplitudes)
AMPLITUDES = (0, 10, 12, 14, 17, 20, 24, 28, 33, 40, 47, 56, 67, 80, 95, 112, 117, 123, 128, 134, 140, 146, 152, 159, 166,
              173, 181, 189, 198, 206, 215, 225, 230, 235, 240, 245, 251, 256, 262, 268, 273, 279, 286, 292, 298, 305,
              311, 318, 325, 332, 340, 347, 355, 362, 370, 378, 387, 395, 404, 413, 422, 431, 440, 450, 460, 470, 480,
              491, 501, 512, 524, 535, 547, 559, 571, 584, 596, 609, 623, 636, 650, 665, 679, 694, 709, 725, 741, 757,
              773, 790, 808, 825, 843, 862, 881, 900, 920, 940, 960, 981, 1003)


MAX_STEP = max(i for i, a in enumerate(AMPLITUDES) if a <= AMP_CEILING * 1000.0)


# -- the encoding (pure) --

def freq_code(hz):
    """c = round(32 x log2(hz / 10)): the table's step of a frequency."""
    return int(round(32.0 * math.log2(max(hz, 1.0) / 10.0)))


def code_hz(code):
    return 10.0 * 2.0 ** (code / 32.0)


def encode_high(hz):
    """The high band's 9-bit frequency value (0x004 at 82 Hz to 0x1FC at 1253 Hz); clamped to the band."""
    return (min(max(freq_code(hz), 0x61), 0xDF) - 0x60) * 4


def encode_low(hz):
    """The low band's 7-bit frequency value (0x01 at 41 Hz to 0x7F at 626 Hz); clamped to the band."""
    return min(max(freq_code(hz), 0x41), 0xBF) - 0x40


def amp_step(amplitude):
    """The step whose amplitude is nearest (0 below half the smallest, 0.010), never one over AMP_CEILING: MAX_STEP
    (99: 0.981) at most; the table's last step, 1.003, is not used."""
    a = amplitude * 1000.0
    if not a >= 5.0:
        return 0
    lo, hi = 1, MAX_STEP
    while lo < hi:
        mid = (lo + hi) // 2
        if AMPLITUDES[mid] < a:
            lo = mid + 1
        else:
            hi = mid
    return lo - 1 if lo > 1 and a - AMPLITUDES[lo - 1] < AMPLITUDES[lo] - a else lo


def amp_step_amplitude(step):
    return AMPLITUDES[step] / 1000.0


def feel_floor(hz, table=None, band='low'):
    """The amplitude at which a sine of `hz` on `band` is first felt (FEEL_FLOOR, linear in log frequency between its
    points)."""
    table = FEEL_FLOOR[band] if table is None else table
    if hz <= table[0][0]:
        return table[0][1]
    for (f0, a0), (f1, a1) in zip(table, table[1:]):
        if hz <= f1:
            return a0 + (a1 - a0) * math.log(hz / f0) / math.log(f1 / f0)
    return table[-1][1]


def clean_floors(floors):
    """{band: ((Hz, floor), ...)} fit for feel_floor from a calibration's floors: per band at least one point, the
    frequencies rising, each floor in 0..FLOOR_MAX; a band that is not is left out (FEEL_FLOOR then)."""
    out = {}
    for band in ('low', 'high'):
        try:
            table = tuple(sorted((float(f), float(a)) for f, a in (floors or {}).get(band) or ()))
        except (TypeError, ValueError, AttributeError):
            continue
        if table and all(f > 0.0 and 0.0 <= a <= FLOOR_MAX for f, a in table) \
                and all(a[0] < b[0] for a, b in zip(table, table[1:])):
            out[band] = table
    return out


def clean_limits(limits):
    """((Hz, amplitude limit), ...) fit for amp_limit from a calibration's limits ([[Hz, limit or None]]: None where
    the response stayed linear up to the ceiling): the frequencies rising, each limit in 0.05..1; () where there is
    nothing usable."""
    out = []
    try:
        for hz, value in sorted((float(f), 1.0 if a is None else float(a)) for f, a in limits or ()):
            if hz > 0.0 and 0.05 <= value <= 1.0 and (not out or hz > out[-1][0]):
                out.append((hz, value))
    except (TypeError, ValueError):
        return ()
    return tuple(out) if any(a < 1.0 for _f, a in out) else ()


def amp_limit(limits, hz):
    """The most amplitude to play at `hz` (clean_limits; 1 with none): straight lines over log frequency between the
    measured points, held outside them."""
    if not limits:
        return 1.0
    if hz <= limits[0][0]:
        return limits[0][1]
    for (f0, a0), (f1, a1) in zip(limits, limits[1:]):
        if hz <= f1:
            return a0 + (a1 - a0) * math.log(hz / f0) / math.log(f1 / f0)
    return limits[-1][1]


def feel(hz, amplitude, table=None, band='low', top=None, slope=None, share=None, xmax=None):
    """A requested amplitude to the one that is felt: 0 stays 0, and so does anything the device would encode as 0
    anyway (amp_step; no step up to the floor out of nothing), a > 0 maps to floor(hz) + (1 - floor(hz)) x a, so the
    smallest sound the synth asks for is just above the feel threshold and full stays full. Frequencies and the
    amplitudes' order are unchanged. `top`: with a measured floor (the amplitude that delivers the feel threshold at
    the seat) the amplitude goes through the response curve every actuator shares instead (lift: seat_shaker.
    feel_curve), up to `top`, the most that is played at `hz` (amp_limit); `slope`: the rig's line; `share`: the calibration's linear share of this band."""
    if not amp_step(amplitude) > 0:
        return 0.0
    floor = feel_floor(hz, table, band)
    return floor + lift(floor, min(amplitude, max(xmax or 1.0, 1.0)), top, slope, share, xmax)


def lift(floor, amplitude, top=None, slope=None, share=None, xmax=None):
    """What an amplitude adds over the floor. Without `top`: (1 - floor) x amplitude. With it: the shared response
    curve, floor x (feel_curve(amplitude) - 1): the actuators' response is a line through 0 up to their limit, so an
    amplitude of n floors is n thresholds at the seat. A floor at or over `top` adds nothing over it (it is held at
    `top` after this)."""
    if top is None:
        return (1.0 - floor) * min(amplitude, 1.0)
    return floor * (feel_curve(amplitude, top / floor, slope, share, xmax) - 1.0) if floor > 0.0 else 0.0


def transfer(ratios, hz):
    """How much of the pad's strong motor at full the actuators deliver at full amplitude at `hz`, from a
    calibration's pair ratios ([(Hz, ratio)], rising Hz): straight lines in log-log, held at the ends."""
    if hz <= ratios[0][0]:
        return ratios[0][1]
    for (f0, r0), (f1, r1) in zip(ratios, ratios[1:]):
        if hz <= f1:
            return math.exp(math.log(r0) + (math.log(r1) - math.log(r0)) * math.log(hz / f0) / math.log(f1 / f0))
    return ratios[-1][1]


NEAR_OCTAVES = 0.5              # a band's tone this near the moved content's frequency may carry it (a choice)


def take_load(side, share, ratios, hz, limits=()):
    """Vibration a pad's guarded motor could not deliver, played by the actuators' low band instead, at ITS OWN
    frequency: the controllers play what the telemetry says, so the content is never merged into another tone.
    `share`: what is missing, as a share of the pad's strong motor at full (delivered vibration); `ratios`: the
    calibrated transfer (`transfer`); `hz`: the moved content's frequency (seat_shaker.content_hz; played at the
    band's lowest frequency where it is under it); `limits`: the band's measured amplitude limits (amp_limit).
    While the low band is silent it plays the content at that frequency. While it plays a tone within NEAR_OCTAVES
    of it, the content is added to that tone as power (two vibrations that are not in step). While it plays any
    other tone nothing is moved: the share stays missing. The amplitude is the one the calibration says delivers
    that much at that frequency, up to the band's limit. Returns (side, the share still missing)."""
    if share <= 0.0 or not ratios or not hz:
        return side, max(share, 0.0)
    own = min(max(hz, LOW_HZ[0]), LOW_HZ[1])
    low_hz, low, high_hz, high = side if side is not None else (own, 0.0, RESONANCE[1], 0.0)
    if low <= 0.0:
        low_hz = own
    elif abs(math.log2(low_hz / own)) > NEAR_OCTAVES:            # (the band has another tone: the content is not its)
        return side, share
    gain = transfer(ratios, low_hz)
    if not gain > 0.0:
        return side, share
    top = min(amp_limit(limits, low_hz), amp_step_amplitude(MAX_STEP), max(AMP_CEILING - high, 0.0))       # (the two channels together stay under the ceiling)
    room = math.sqrt(max(top * top - low * low, 0.0))
    add = min(share / gain, room)
    if amp_step(math.hypot(low, add)) <= amp_step(low):          # (too little to make a step: nothing changes)
        return side, share
    return (low_hz, math.hypot(low, add), high_hz, high), max(share - add * gain, 0.0)


class SagWatch:
    """The actuators' own check on heating while they play, from the controller's motion sensor: a coil that warms
    has more resistance (copper: +0.39 % per K) and delivers less for the same command. Per WINDOW_S the sensor's
    vibration (each axis high-passed at HIGHPASS_HZ: gravity and the driver's movements go) is set against what the
    commands of that window should have delivered by the calibration (`own`: ((Hz, m/s2 per unit of amplitude), ...)
    on this sensor, transfer). The sensor samples slower than the actuators play, so a tone folds (its power
    survives), and one that folds near 0 Hz is then taken off by the high-pass: what is expected is weighed by the
    filter's own gain at the folded frequency (seen_gain, the sample rate measured), and a window where most of what
    was played is hidden that way does not count.

    With someone in the seat the ratio is not the empty chair's, so it is compared with ITSELF: per third of an
    octave of the frequency played, the mean of the first BASE windows is the cold figure. A window counts only where
    the actuators' own part is SHARE of what the sensor should see (`far`: the pad's motors' part, by the
    calibration) and clears the sensor's noise.

    `sag` is the smoothed share the response is under the cold figure (TAU). Heating needs energy in: a sag counts
    only while the mean square amplitude of the last TAU_DOSE s is DOSE or more. Past `threshold` (SAG, or 3 x the
    calibration's repeat spread where that is more) for HOLD_S it is taken as heating and `scale`, which the caller
    multiplies the amplitudes by, goes to STEP (half the heating); once, never further. Back within half the
    threshold for HOLD_S, `scale` is 1 again.

    A driver who sits differently changes the ratio too, for good. The two are told apart by what the step does:
    half the heating lets a hot coil cool, so its sag falls; the seat's does not. RELEARN_S after the step, a sag
    that has not fallen by FELL of what it was is taken as the seat's and the cold figures are learnt again, `scale`
    1. That can be wrong (a coil that settles hot at STEP where it was at the step), so the session's FIRST cold
    figures are kept and `total`, the sag against those, is the bound: past twice the threshold nothing is learnt
    again, `scale` goes to STEP even where `sag` is small and stays there until `total` is back under one threshold. A coil
    that heats is so held between about one and two thresholds whatever was learnt in between; the price is that a
    change of the seat of more than twice the threshold keeps the amplitudes at STEP for the session.
    SAG 0.15 is about 40 K of copper. All of these are choices: no thermal figure is published for these actuators,
    and none has been measured on one yet."""

    HIGHPASS_HZ = 10.0
    WINDOW_S = 1.0
    SHARE = 0.8
    SEEN = 0.25                  # the share of what was played (power) that must pass the high-pass for a window to count
    BASE = 20
    TAU = 20.0
    SAG = 0.15
    HOLD_S = 20.0
    STEP = 0.7
    MIN_SCALE = STEP
    RELEARN_S = 180.0
    FELL = 0.25                  # the share of its size at the step a sag must have lost for it to have been heat
    DOSE = 0.1
    TAU_DOSE = 60.0
    CLEAR = 3.0                  # x the sensor's noise: what a window's expected vibration must be to count

    def __init__(self, own, spread=None, noise=0.0, acts=True):
        self.own, self.noise, self.acts = own, noise or 0.0, acts
        self.threshold = max(self.SAG, 3.0 * (spread or 0.0))
        self.cap = 2.0 * self.threshold
        self.scale, self.sag, self.total, self.dose, self.rate = 1.0, 0.0, 0.0, 0.0, None
        self.windows = self.counted = self.steps = self.relearnt = 0
        self._base = {}                              # third of an octave -> [sum of log ratios, how many]
        self._first = {}                             # the same, the session's first: never learnt again
        self._level = self._whole = 0.0
        self._over = self._under = self._since = 0.0
        self._at_step = None                         # the sag at the step down, until it was judged
        self._last, self._hp, self._hp2 = None, [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]
        self._t_last = None
        self._sum = self._n = 0
        self._time = self._own = self._raw = self._far = self._bin = 0.0

    def sample(self, t, a):
        """One sensor sample: its time (s) and acceleration (three axes, m/s2)."""
        if self._last is not None and self._t_last is not None:
            dt = min(max(t - self._t_last, 1e-4), 0.05)
            k = 1.0 / (1.0 + 2.0 * math.pi * self.HIGHPASS_HZ * dt)
            for i in (0, 1, 2):                      # (two first-order sections: 12 dB per octave under the corner)
                before = self._hp[i]
                self._hp[i] = k * (before + a[i] - self._last[i])
                self._hp2[i] = k * (self._hp2[i] + self._hp[i] - before)
                self._sum += self._hp2[i] * self._hp2[i]
            self._n += 1
        self._last, self._t_last = a, t

    def seen_gain(self, hz):
        """The share of a tone's power that sample()'s high-pass lets through at the measured sample rate: the tone
        folded onto the sampled band, through the filter as it is computed (1 while the rate is not known)."""
        if not self.rate:
            return 1.0
        w = 2.0 * math.pi * abs(hz - self.rate * round(hz / self.rate)) / self.rate
        k = 1.0 / (1.0 + 2.0 * math.pi * self.HIGHPASS_HZ / self.rate)
        return (k * k * (2.0 - 2.0 * math.cos(w)) / (1.0 + k * k - 2.0 * k * math.cos(w))) ** 2      # (both sections)

    def drive(self, side, dt, far=0.0):
        """What was sent for the last `dt` s: `side` ((low Hz, amplitude, high Hz, amplitude) or None) and `far`, the
        vibration the pad's motors should add at this sensor (m/s2, by the calibration). Returns `scale`."""
        square = 0.0
        if side is not None:
            low = (side[1] * transfer(self.own, side[0])) ** 2
            high = (side[3] * transfer(self.own, side[2])) ** 2
            self._raw += (low + high) * dt
            self._own += (low * self.seen_gain(side[0]) + high * self.seen_gain(side[2])) * dt
            self._bin += math.log2(side[0] if low >= high else side[2]) * (low + high) * dt
            square = side[1] * side[1] + side[3] * side[3]
        self.dose += (square - self.dose) * (1.0 - math.exp(-max(dt, 0.0) / self.TAU_DOSE))
        self._far += far * far * dt
        self._time += dt
        if self._time >= self.WINDOW_S:
            self._window()
        return self.scale if self.acts else 1.0

    def _relearn(self):
        self._base, self._level, self.sag = {}, 0.0, 0.0
        self._over = self._under = self._since = 0.0
        self._at_step = None
        self.scale = 1.0
        self.relearnt += 1

    def _window(self):
        span, own, raw, far, n, total = self._time, self._own / self._time, self._raw / self._time, self._far / self._time, self._n, self._sum
        key = round(3.0 * self._bin / self._raw) if self._raw > 0.0 else None
        self._time = self._own = self._raw = self._far = self._bin = 0.0
        self._sum = self._n = 0
        self.windows += 1
        known = self.rate is not None
        if n >= 16:                                  # (the sensor's rate, as it is: the folds depend on it)
            self.rate = n / span if self.rate is None else self.rate + 0.1 * (n / span - self.rate)
        if self._at_step is not None:
            self._since += span
            if self._since >= self.RELEARN_S:        # (judged once per step: did halving the heating let the sag fall?)
                fell = self.sag < (1.0 - self.FELL) * self._at_step
                self._at_step = None
                if not fell and self.total <= self.cap and self.scale < 1.0:
                    self._relearn()                  # (it did not, and the first cold figures allow it: the seat changed)
                    return
        floor = self.CLEAR * self.noise
        if key is None or not known or n < 16 or own < floor * floor or own < self.SHARE * (own + far) or own < self.SEEN * raw:
            return
        seen = total / n - self.noise * self.noise
        if seen <= 0.0:
            seen = 1e-12
        value = 0.5 * math.log(seen / (own + far))
        base, first = self._base.setdefault(key, [0.0, 0]), self._first.setdefault(key, [0.0, 0])
        if first[1] < self.BASE:                     # (the session's first figure of this band)
            first[0] += value
            first[1] += 1
        if base[1] < self.BASE:                      # (still the cold figure of this band)
            base[0] += value
            base[1] += 1
            return
        self.counted += 1
        gain = 1.0 - math.exp(-span / self.TAU)
        self._level += (value - base[0] / base[1] - self._level) * gain
        self._whole += (value - first[0] / first[1] - self._whole) * gain
        self.sag, self.total = 1.0 - math.exp(self._level), 1.0 - math.exp(self._whole)
        dosed = self.dose >= self.DOSE
        self._over = self._over + span if (self.sag > self.threshold or self.total > self.cap) and dosed else 0.0
        # (whole again only well inside the bound: a coil held at STEP just under it would be let go and heat again)
        self._under = self._under + span if self.sag < 0.5 * self.threshold and self.total <= self.threshold else 0.0
        if self._over >= self.HOLD_S and self.scale >= 1.0:
            self.scale, self._over, self._since, self._at_step = self.STEP, 0.0, 0.0, self.sag
            self.steps += 1
        elif self._under >= self.HOLD_S and self.scale < 1.0:
            self.scale, self._under, self._at_step = 1.0, 0.0, None


def encode_side(low_hz, low_amp, high_hz, high_amp):
    """One actuator's four bytes. Both amplitudes 0: the neutral pattern."""
    hi_step, lo_step = amp_step(high_amp), amp_step(low_amp)
    if not hi_step and not lo_step:
        return NEUTRAL
    hf, lf = encode_high(high_hz), encode_low(low_hz)
    return bytes((hf & 0xFF, (hf >> 8) | hi_step * 2, lf | (0x80 if lo_step & 1 else 0), 0x40 + lo_step // 2))


def packet(counter, left=None, right=None):
    """Output report 0x10: the id, the packet number (0..15), the left actuator's bytes, the right's, zeros up to
    PACKET_LEN. A side is (low Hz, low amplitude, high Hz, high amplitude); None: neutral."""
    return (bytes((REPORT_RUMBLE, counter & 0x0F)) + (encode_side(*left) if left else NEUTRAL)
            + (encode_side(*right) if right else NEUTRAL)).ljust(PACKET_LEN, b'\0')


class HdMapper:
    """Synth.parts to the two bands, the same on both actuators (on a seat left and right cannot be told apart).

    The actuators' response: no measured curve was found in the sources read for this (the kernel driver, SDL, the
    protocol notes), so none is assumed. What is known: they are resonant, strongest near RESONANCE (the frequencies
    the kernel driver itself plays, JC_RUMBLE_DFLT_LOW_FREQ 160 and _HIGH_FREQ 320), and on the real controller on a
    seat (2026-12-06) a 100 Hz high-band carrier at 0.85 could not be felt. So what must be felt is played at resonance,
    and only the engine's pitch is played away from it.

    The engine, low band: its firing frequency, held inside ENGINE_HZ (41 Hz at the bottom; above the top the half
    order, an octave down, until it fits), at the engine's amplitude (load, the idle lope and the limiter's cuts are in
    the block's mean) plus the gear change's thump. `boost` (ENGINE_BOOST) adds the high band at its resonance at that
    share of the amplitude, for more force at the cost of a fixed tone over the pitch.
    Traction: pulses, silent between them. Lock-up and ABS switch on and off at the wheel's own lock-and-release
    rate where the telemetry shows the cycle (Synth: 4 to 25 Hz), else at the synth's rate for the part; wheelspin is
    irregular (each packet on or off at random, its strength following the slip); sliding and the road are the same,
    softer. The strongest of the three plays. From STRONG up it takes both bands and the engine is muted so that the
    event reads; a weaker one plays on the high band's resonance alone, over the engine.
    The carrier of a strong event is physical only where one frequency is believable: a rolling tyre's tread blocks
    enter the contact patch at wheel surface speed / TREAD (the tread-pattern frequency of tyre noise). So wheelspin
    uses the spinning wheel's surface speed (ground + slip) and a braked wheel that still turns (ABS, a part lock) its
    own (ground - slip). A wheel that does not turn has no blocks passing, and neither it nor a sideways slide has one
    frequency: the road's macrotexture spans wavelengths of 0.5 to 50 mm (ISO 13473-1), two decades of v / wavelength,
    and a stick-slip frequency depends on the tyre and suspension, which no game sends. Those play at the resonance.
    A physical frequency is played without an octave jump: it is moved by octaves into STRONG_HZ on the low band and
    plays an octave above on the high band, and the two are weighted (`weights`) so that the one that enters or
    leaves at an edge of the two-octave span does so at zero, while the 226 Hz one that changes band is at full."""

    def __init__(self, boost=None, compensate=False, floors=None, clunk_high=False, limits=None, slope=None):
        self.limits = clean_limits(limits)           # this controller's measured amplitude limit per frequency (amp_limit)
        self.slope = slope                           # the rig's line (seat_shaker.feel_slope of its strongest actuator; None: this one's own)
        self.cap = 1.0                               # the most an amplitude may reach before the curve (the demand's top, from 1 up: seat_shaker_cal.hd_cap)
        self.shares = {}                             # the calibration's linear share per band ('low', 'high'; seat_shaker_cal.hd_knees): none: the shipped one
        self.held = self.passes = 0                  # passes that played, and those a limit held an amplitude down
        self.compensate = compensate                 # amplitudes through feel(): once per event, before the octave shares
        self.floors = clean_floors(floors)           # this controller's measured floors per band (else FEEL_FLOOR)
        self.clunk_high = bool(clunk_high)           # the clunk is this output's whole (seat_shaker.part_gains)
        self.boost = ENGINE_BOOST if boost is None else min(max(float(boost), 0.0), 1.0)
        self._noise = 0x1F123BB5
        self._event = False                          # an event was playing on the last pass (traction)
        self._chatter, self._last = 0.0, None        # the pulse's phase (cycles) and when it was last moved on
        self.law = None                              # seat_shaker_engine.EngineLaw: the engine as a tone of its own in the band the actuators work in, at a felt level, on the right actuator
                                                     # (the left too while no event needs it); None: the engine at its own pitch on both, as before (bands_split)
        self.reset_weak()
        self.follow = (PeakFollower(), PeakFollower())   # the room an event takes from the engine on each actuator (left, right): its peak, not its pulses (bands_split)
        self.left_pin = None                         # the share of the engine the left plays, held (the engine check plays the right alone with 0.0): None free
        self.pad_ratio = None                        # beside a pad: what it DELIVERS of the engine it was asked for (its magnitude as the amplitude that maps to it, over the amplitude asked: 0 off, over 1 where its start lifts it), the process sets it each pass; None: not known (the shares add as before)
        self.pad_frac = 0.0                          # the share of the engine's full level the pad was asked for (pad_engine_gain)
        self._carriers = {}                          # engine tone (rounded Hz) -> the frequency a weak event plays as a carrier (_carrier_hz)
        self._first = False                          # the traction pulse now is the first of its event (bands_split: it plays whole)

    @staticmethod
    def carrier(speed):
        """The low band's carrier (Hz) for a tyre whose surface moves at `speed` m/s through the contact patch:
        speed / TREAD by octaves into STRONG_HZ; None where that is not believable (under BELIEVABLE Hz, no speed)."""
        hz = (speed or 0.0) / TREAD
        if not hz >= BELIEVABLE:
            return None
        while hz >= STRONG_HZ[1]:
            hz *= 0.5
        while hz < STRONG_HZ[0]:
            hz *= 2.0
        return hz

    @staticmethod
    def weights(carrier):
        """(low, high) amplitude shares 0..1 of the carrier and its octave. With x the carrier's place in STRONG_HZ in
        octaves (0 to 1): min(1, 2 sin^2(pi x / 2)) and min(1, 2 cos^2(pi x / 2)). At the bottom edge the low one is 0
        and at the top the high one, so the octave fold changes nothing that sounds; both are full near resonance."""
        x = math.log2(carrier / STRONG_HZ[0])
        low = math.sin(0.5 * math.pi * x) ** 2
        return min(1.0, 2.0 * low), min(1.0, 2.0 * (1.0 - low))

    def _rand(self):
        x = self._noise
        x ^= (x << 13) & 0xFFFFFFFF
        x ^= x >> 17
        x ^= (x << 5) & 0xFFFFFFFF
        self._noise = x
        return x / 4294967296.0

    @staticmethod
    def _terms(parts):
        """(played Hz, physical Hz, engine, clunk, surge, surge Hz): the engine's firing frequency as played (folded into
        ENGINE_HZ) and as it physically is, and its amplitude, the clunk's and the surge's (before any weighting);
        None where the engine is silent."""
        hz, engine, thump = parts.get('hz') or 0.0, parts.get('engine') or 0.0, parts.get('thump') or 0.0
        if hz < 1.0 or engine + thump < FLOOR:
            return None
        physical = hz
        while hz > ENGINE_HZ[1]:
            hz *= 0.5
        surge = min(max(parts.get('surge') or 0.0, 0.0), thump)
        return max(hz, ENGINE_HZ[0]), physical, engine, thump - surge, surge, parts.get('surge_hz') or 0.0

    @staticmethod
    def _share(terms, route, split):
        """The high share of the engine part (its amplitude-weighted LR4 share, each component at its own physical
        frequency: the firing frequency, the clunk's CLUNK_HZ, the surge's own); 1 for the full mix."""
        _played, physical, engine, clunk, surge, surge_hz = terms
        total = engine + clunk + surge
        if route != 'high' or total <= 0.0:
            return 1.0
        return (engine * lr_weights(physical, split)[1] + clunk * lr_weights(CLUNK_HZ, split)[1]
                + surge * lr_weights(surge_hz or SURGE_HZ, split)[1]) / total

    @staticmethod
    def engine(parts, route='full', split=SPLIT_HZ):
        """The low band (Hz played, amplitude); None where the engine is silent. route 'high': this controller
        reproduces what is above the crossover only (another output has the low end): each component's amplitude is
        weighted by the crossover's high share at its own physical frequency (before the fold into ENGINE_HZ)."""
        terms = HdMapper._terms(parts)
        if terms is None:
            return None
        amp = (terms[2] + terms[3] + terms[4]) * HdMapper._share(terms, route, split)
        return (terms[0], min(amp, 1.0)) if amp >= FLOOR else None

    def traction(self, parts, now, route='full', split=SPLIT_HZ):
        """(the pulse's amplitude now, the event's strength, the low band's carrier Hz or None for the resonance, the
        high share of the event for this output, the pulse's amplitude where it is on); None where the tyres grip. The share (1 for the full mix) is the
        crossover's at the event's own frequency: the tread frequency where a rolling tyre gives one, else the
        frequency the synth renders that part at (TRACTION_HZ); the pad weighs the same part by the low share of that one
        frequency (`seat_shaker.part_gains`), so the two add up to one part."""
        spin = parts.get('spin') or 0.0
        kind = max(CHATTER_RATE, key=lambda k: parts.get(k) or 0.0)
        chatter = parts.get(kind) or 0.0
        slide = math.hypot(parts.get('slide') or 0.0, parts.get('road') or 0.0)
        strength = min(max(spin, chatter, slide), self.cap)
        dt, self._last = (0.0 if self._last is None else min(max(now - self._last, 0.0), 0.1)), now
        if strength < FLOOR:
            self._event = False
            return None
        first, self._event = not self._event, True        # (the first pulse of an event is always on: an onset is not left to the random gate)
        self._first = first
        if first:
            self._chatter = 0.0

        def share(part):
            return lr_weights(traction_frequency(parts, part), split)[1] if route == 'high' else 1.0
        if chatter >= spin and chatter >= slide:
            self._chatter = (self._chatter + dt * (parts.get('lock_rate') or CHATTER_RATE[kind])) % 1.0
            return ((strength if self._chatter < 0.5 else 0.0), strength, self.carrier(parts.get('v_braked')), share(kind), strength)
        if spin >= slide:
            return ((strength if first or self._rand() < 0.6 else 0.0), strength, self.carrier(parts.get('v_spinning')), share('spin'), strength)
        return (0.6 * strength if first or self._rand() < 0.6 else 0.0), strength, None, share('slide'), 0.6 * strength

    def bands(self, parts, now=0.0, route='full', split=SPLIT_HZ, scale=1.0):
        """(left, right), each (low Hz, low amplitude, high Hz, high amplitude), the two the same (with `law` set: bands_split); None for silence.
        route 'high': another output has the low end. Each part's requested level is split linearly (this output keeps
        its high share at the part's own frequency), mapped through this output's own response (feel) and, where this
        output carries the smaller share, faded by minor_fade: 0 at a share of 0.1, 1 from 0.3, so a part sweeping the
        crossover enters without a step and the dominant output is never faded. `scale`: this output's strength, on the
        requested level before all that."""
        if self.law is not None and self.law.usable:
            return self.bands_split(parts, now, route, split, scale)
        terms, traction = self._terms(parts), self.traction(parts, now, route, split)
        tables = self.floors
        engine, parts_in = None, []
        if terms is not None and terms[2] + terms[3] + terms[4] > 0.0:
            total = terms[2] + terms[3] + terms[4]
            keep = min(total, self.cap) / total                          # (never over the demand's top)
            frequencies = (terms[1], CLUNK_HZ, terms[5] or SURGE_HZ)
            parts_in = [(a * keep * scale, lr_weights(f, split)[1] if route == 'high' else 1.0)
                        for a, f in zip(terms[2:5], frequencies)]
            if route == 'high' and self.clunk_high:
                parts_in[1] = (parts_in[1][0], 1.0)
            # the full mix keeps its old gate (_terms: FLOOR); a shared one plays while the summed levels encode above 0
            if route != 'high' or amp_step(sum(a * h for a, h in parts_in)) > 0:
                engine = terms[0]
        if engine is None and traction is None:
            return None, None
        comp = self.compensate

        def top(hz, band):
            """The most played at `hz` where this band's floors were measured (the shared response curve then), else None."""
            return min(amp_limit(self.limits, hz), AMP_CEILING) if band in tables else None

        def felt(hz, level, band='low', fade=1.0):
            return ((feel(hz, level, tables.get(band), band, top(hz, band), self.slope, self.shares.get(band), self.cap) if comp else level)
                    * (minor_fade(fade) if fade < 0.5 else 1.0))

        def engine_level(hz, factor, band):
            """The engine part's amplitude: each component (firing, clunk, surge) split linearly by its own high share
            (Li) and faded by its own fade (fi, minor_fade where this output carries the smaller share). Silence where
            the levels together encode to 0; else floor x F + lift(sum(Li fi)) ((1 - floor) x the sum; the shared
            response curve where the floors were measured), the floor held by the
            most-present component (F: the largest fi among those that encode above 0), so a faded minor component
            never dims the dominant one. A full mix (every fi 1) is feel() of the sum, as before."""
            if route != 'high':                                 # the full mix: one level, as it always was
                x = min((parts.get('engine') or 0.0) + (parts.get('thump') or 0.0), self.cap) * scale * factor
                return (feel(hz, x, tables.get(band), band, top(hz, band), self.slope, self.shares.get(band), self.cap) if comp else x) if amp_step(x) > 0 or not comp else 0.0
            levels = [(a * factor * h, minor_fade(h) if h < 0.5 else 1.0) for a, h in parts_in]
            total = min(sum(level for level, _f in levels), self.cap)
            if not amp_step(total) > 0:
                return 0.0
            linear = sum(level * f for level, f in levels)
            if not comp:
                return min(linear, 1.0)
            present = [f for level, f in levels if amp_step(level) > 0] or [max(levels, key=lambda lf: lf[0])[1]]
            floor = feel_floor(hz, tables.get(band), band)
            return floor * max(present) + lift(floor, min(linear, self.cap), top(hz, band), self.slope, self.shares.get(band), self.cap)
        low_hz, low = (engine, engine_level(engine, 1.0, 'low') * (parts.get('limit_gate') or 1.0)) if engine is not None else (RESONANCE[0], 0.0)      # (the limiter's cut gates what is sent)
        high_hz = RESONANCE[1]
        high = engine_level(high_hz, self.boost, 'high') if engine is not None else 0.0
        if traction is not None:
            pulse, strength, carrier, tshare, peak = traction

            def event(level):
                """The event's (Hz, amplitude) on the low band (None below STRONG) and the high band at pulse `level`."""
                level *= scale * tshare
                t_low, t_high = None, (high_hz, felt(high_hz, level, 'high', tshare))
                if strength >= STRONG:                  # both bands around resonance, nothing between the pulses
                    t_low = (RESONANCE[0], felt(RESONANCE[0], level, fade=tshare))
                    if carrier is not None:
                        shares = self.weights(carrier)
                        level = felt(carrier, level, fade=tshare)         # (the event's level, felt: once, then shared)
                        t_low, t_high = (carrier, level * shares[0]), (2.0 * carrier, level * shares[1])
                return t_low, t_high
            # beside a pad, the event takes a band over only where, with its pulse on, it is felt louder there than the
            # engine: an output that carries almost none of it (its share faded to 0) keeps its engine. The full mix
            # always plays the event over the engine.
            (on_low, on_high), (t_low, t_high) = event(peak), event(pulse)
            if t_low is not None and (route != 'high' or on_low[1] >= low):
                low_hz, low = t_low
            if route != 'high' or on_high[1] >= high:
                high_hz, high = t_high
        if self.limits:                                 # (protection: under where the response stopped being linear)
            ceilings = amp_limit(self.limits, low_hz), amp_limit(self.limits, high_hz)
            self.passes += 1
            self.held += low > ceilings[0] or high > ceilings[1]
            low, high = min(low, ceilings[0]), min(high, ceilings[1])
        if low + high > AMP_CEILING:                    # (no two-tone stroke data exists: the two channels together stay under the ceiling)
            k = AMP_CEILING / (low + high)
            low, high = low * k, high * k
        side = (low_hz, low, high_hz, high)
        return side, side

    def _top(self, hz, band):
        """The most played at `hz` where this band's floors were measured (the shared response curve then), else None."""
        return min(amp_limit(self.limits, hz), AMP_CEILING) if band in self.floors else None

    def _felt(self, hz, level, band='low', fade=1.0):
        return ((feel(hz, level, self.floors.get(band), band, self._top(hz, band), self.slope, self.shares.get(band), self.cap) if self.compensate else level)
                * (minor_fade(fade) if fade < 0.5 else 1.0))

    def _carrier_best(self, engine_hz, near=None):
        """The frequency a weak event plays when the engine leaves little room: the low band's one with the lowest measured felt floor, at least CARRIER_APART (a ratio, 1/4 octave) from
        the engine's played tone so the two do not beat into one; a tie goes to the nearest the low resonance. `near`: the carrier held now: a move keeps to its side of the engine's tone
        where a free one is there (it would glide through the tone otherwise)."""
        side = 0 if near is None or not engine_hz else (1 if near > engine_hz else -1)
        key = (None if engine_hz is None else round(engine_hz), side)
        if key in self._carriers:
            return self._carriers[key]
        table = self.floors.get('low')
        found = []
        for k in range(-16, 17):
            hz = RESONANCE[0] * 2.0 ** (k / 24.0)
            if engine_hz and abs(math.log2(hz / engine_hz)) < CARRIER_APART:
                continue
            found.append(((round(feel_floor(hz, table, 'low'), 6), abs(k)), hz))
        kept = [f for f in found if side == 0 or (f[1] > engine_hz) == (side > 0)] or found
        self._carriers[key] = min(kept)[1] if kept else RESONANCE[0]
        return self._carriers[key]

    def _event_hz(self):
        """The tone a strong event plays where nothing is near it: RESONANCE[0], or with the engine law the frequency in STRONG_HZ where the strongest way of playing delivers the most mg per unit
        of amplitude (the seated sweep, 2026-12-09: 178 Hz delivers 3.3 times the mg of 160 Hz, 300 against 90). At 160 Hz an event cannot be felt more than the engine, which the law
        put on that peak. Kept per law."""
        law = self.law
        if law is None or not law.usable:
            return RESONANCE[0]
        if getattr(self, '_event_key', None) is not law:
            grid = [STRONG_HZ[0] * (STRONG_HZ[1] / STRONG_HZ[0]) ** (i / 48.0) for i in range(49)]
            self._event_tone = max(grid, key=lambda hz: (round(law.best_gain(hz), 3), -abs(math.log(hz / RESONANCE[0]))))
            self._event_key = law
        return self._event_tone

    def _event_near(self, engine_hz, ev_hz):
        """How close the engine's tone is to the event's, 0..1 (smoothstep over CARRIER_APART octaves): a strong event plays at its best frequency whatever the engine does and the engine
        yields further to it as their tones come together (two tones that close would beat), so during a strong event the engine is a background."""
        if not engine_hz:
            return 0.0
        x = max(1.0 - abs(math.log2(ev_hz / engine_hz)) / CARRIER_APART, 0.0)
        return x * x * (3.0 - 2.0 * x)

    def _split_event(self, hz, felt):
        """((hz, left amplitude), (hz, right amplitude)) that plays `felt` mg at the body at `hz`: the left up to its limit, the right the rest as power."""
        law = self.law
        gain_left, gain_right = law.gain('left', hz), law.gain('right', hz)
        a_left = min(felt / gain_left, law.cap('left', hz), AMP_CEILING)
        rest = math.sqrt(max(felt * felt - (gain_left * a_left) ** 2, 0.0))
        a_right = min(rest / gain_right, law.cap('right', hz), AMP_CEILING)
        return (hz, a_left), (hz, a_right)

    def reset_weak(self):
        """The weak events' state to rest: the room each actuator's engine has yielded to them (`_weak_room`, with the event's own amplitude the last pass: how fast it may rise) and the tone state (`_wk`)."""
        self._weak_room, self._weak_ev, self._weak_new, self._weak_last = [0.0, 0.0], [0.0, 0.0], False, None
        self._mode_now, self._mode_w, self._mode_t = None, None, None                   # the engine's way of playing (mode_at, with hysteresis), its crossfade weights and time
        self._wk = {'active': False, 'now': None, 'carrier': RESONANCE[0], 'mode': 'hf', 'tone': ['hf', 'hf'], 'fade': [1.0, 1.0], 'tail': [], 'last': []}      # a weak event's tone state (_weak_sides)

    def _carrier_room(self, budget, want):
        """What the engine yields (at most) to a weak event playing a CARRIER, over WEAK_YIELD: the carrier's own felt floor is not always inside WEAK_YIELD (the engine's tone keeps it
        CARRIER_APART away from the low band's best-felt well), and under its floor it is not felt. The event's amplitude `budget` (Hz, amplitude) is given the room for CARRIER_FELT of it over that floor
        (the carrier at least CARRIER_FELT of the event's felt level), never more than the event needs. 0 for the 320 Hz or no event."""
        if not budget or budget[0] == RESONANCE[1] or budget[1] <= 0.0:
            return 0.0
        floor = feel_floor(budget[0], self.floors.get('low'), 'low')
        return max(min(budget[1], floor + CARRIER_FELT * (budget[1] - floor)) + want - AMP_CEILING, 0.0)

    def _weak_sides(self, level, weak_w, tshare, engine_hz, wants, now, commit, ref):
        """The high channel of (left, right) for a WEAK event at pulse `level`. The 320 Hz band's felt floor is high: where the engine leaves too little room it is clipped under that floor
        and not felt, so the event plays a carrier instead, at the low band's best-felt frequency, chosen at the event's onset and held for the event (it glides, at most CARRIER_GLIDE of an octave
        per CARRIER_STEP_S, only when the engine's tone comes within CARRIER_APART of it). A channel plays one tone: a change of tone is the amplitude's fade to zero (at most WEAK_FADE_STEP of the
        amplitude per CARRIER_STEP_S) and then the new tone's rise, the right a half fade behind the left so the two are never silent together. `ref`: the event's peak level, which the choice of tone follows (a pulse off between two on does not change it). `commit`: the pass's own call (the state moves);
        otherwise (the room the pulse's peak takes) the state is read."""
        st = self._wk
        dt = min(max(now - st['now'], 0.0), 0.05) if st['now'] is not None else 0.0
        need_ref = weak_w * self._felt(RESONANCE[1], ref, 'high', tshare)
        if commit:
            st['now'] = now
            if not st['active']:                             # the event's onset: the carrier is chosen, the tone starts whole (the carrier at once where the 320 Hz would be clipped)
                st['active'] = True
                self._weak_new = True
                st['carrier'] = self._carrier_best(engine_hz)
                st['mode'] = 'carrier' if need_ref > 0.0 and AMP_CEILING - max(wants) * (1.0 - WEAK_YIELD) < max(0.9 * need_ref, 1.1 * feel_floor(RESONANCE[1], self.floors.get('high'), 'high')) else 'hf'
                st['tone'], st['fade'] = [st['mode'], st['mode']], [1.0, 1.0]
                st['tail'] = []
            elif engine_hz and abs(math.log2(st['carrier'] / engine_hz)) < CARRIER_APART:     # the engine came within the separation: the carrier glides to a free one
                goal = self._carrier_best(engine_hz, st['carrier'])
                step = CARRIER_GLIDE * dt / CARRIER_STEP_S
                st['carrier'] *= 2.0 ** min(max(math.log2(goal / st['carrier']), -step), step)
        a_high = self._felt(RESONANCE[1], level, 'high', tshare)
        need = a_high * weak_w
        room = AMP_CEILING - max(wants) * (1.0 - WEAK_YIELD)
        floor_hf = feel_floor(RESONANCE[1], self.floors.get('high'), 'high')
        if commit:
            if st['mode'] == 'hf' and need_ref > 0.0 and room < max(0.9 * need_ref, 1.1 * floor_hf):
                st['mode'] = 'carrier'                        # (clipped: stop playing the 320 Hz and hand to the carrier)
            elif st['mode'] == 'carrier' and (need_ref <= 0.0 or room >= max(1.1 * need_ref, 1.3 * floor_hf)):
                st['mode'] = 'hf'
            # the tone each channel plays: it goes to the mode's through zero, the right once the left is half way
            fade_step = dt / CARRIER_STEP_S * WEAK_FADE_STEP
            for i in (0, 1):
                lagging = i == 1 and st['tone'][0] != st['mode'] and st['fade'][0] > 0.5      # (the right waits while the left is still above half its fade-out)
                if st['tone'][i] != st['mode'] and not lagging:
                    st['fade'][i] = max(st['fade'][i] - fade_step, 0.0)
                    if st['tone'][i] == 'hf' and min(need_ref * st['fade'][i], room) < floor_hf:      # (the 320 Hz is not played under its felt floor: nothing is left to fade, the carrier starts whole)
                        st['tone'][i], st['fade'][i] = st['mode'], 1.0
                    elif st['fade'][i] <= 0.0:
                        st['tone'][i] = st['mode']
                elif st['tone'][i] == st['mode']:
                    st['fade'][i] = min(st['fade'][i] + fade_step, 1.0)

        def amplitude(tone):
            return need if tone == 'hf' else self._felt(st['carrier'], level * weak_w, 'low', tshare)
        out = []
        for i in (0, 1):
            tone = st['tone'][i]
            out.append((RESONANCE[1] if tone == 'hf' else st['carrier'], amplitude(tone) * st['fade'][i]))
        if commit:
            st['last'] = list(out)
        return out[0], out[1]

    def _weak_end(self, now):
        """The weak event is over: the carrier's hold is released (the next event chooses again) and its tone dies away at WEAK_TAIL_STEP per packet, not in one packet
        (`_weak_tail`)."""
        st = self._wk
        if st['active']:
            st.update(active=False, tail=[list(x) for x in st.get('last') or []], tail_at=now)

    def _weak_tail(self, now):
        """What is left of an ended weak event's tone on (left, right): (Hz, amplitude) or None each."""
        st = self._wk
        if st['active'] or not st.get('tail'):
            return None, None
        dt = min(max(now - st['tail_at'], 0.0), 0.05) if st.get('tail_at') is not None else 0.0
        st['tail_at'] = now
        step = WEAK_TAIL_STEP * dt / CARRIER_STEP_S
        st['tail'] = [[hz, max(a - step, 0.0)] for hz, a in st['tail']]
        out = tuple((hz, a) if a > 0.0 else None for hz, a in st['tail'])
        if not any(out):
            st['tail'] = []
        return out

    def engine_tone(self, parts, route='full', split=SPLIT_HZ):
        """(the tone the engine law plays, the Switch's share of the engine at it). The tone: the engine order's own frequency (`order`, the order chosen once per car and moved
        to by the synth) of the true firing frequency `hz_fire`, in the band the actuators work in (EngineLaw.played_hz). Beside a pad (route 'high') the share is the crossover's at
        the TRUE firing frequency held to what the Switch reaches at the tone (EngineLaw.reach): the pad keeps what it cannot deliver (pad_engine_gain). None where the engine is silent."""
        law = self.law
        terms = self._terms(parts)
        if terms is None:
            return None
        lo, hi = law.band
        fire, order = parts.get('hz_fire') or terms[1], parts.get('order') or 1.0
        hz_idle, hz_top = parts.get('hz_idle') or 0.0, parts.get('hz_top') or 0.0
        if hz_idle > 0.0 and hz_top > 0.0:
            hz = law.played_hz(fire * order, hz_idle * order, hz_top * order)
        else:
            hz = min(max(terms[0], lo), hi)
        share = min(lr_weights(fire, split)[1], law.reach(hz)) if route == 'high' else 1.0
        return hz, share

    def pad_engine_gain(self, parts, route='full', split=SPLIT_HZ):
        """The gain of the engine into the pad's low path, or None for the part gains' own (no law, no pad beside). The pad's wave plays the engine at the pitch the synth gives it
        (seat_shaker.pad_pitch: the true firing frequency up to PAD_PITCH_KNEE, compressed by the order over it); its LEVEL is the felt law's and does not depend on the order: what the
        true firing frequency's crossover gives the low path (low share x its fade), or what the Switch cannot reach of the level as power (sqrt(1 - reach^2)) where that is more, over the low path's
        weight at the wave's own frequency. Capped at PAD_GAIN_MAX; `pad_frac` keeps the share of the full level asked (bands_split)."""
        if self.law is None or not self.law.usable or route != 'high':
            return None
        terms, tone = self._terms(parts), self.engine_tone(parts, route, split)
        if terms is None or tone is None:
            return None
        fire = parts.get('hz_fire') or terms[1]
        low, high = lr_weights(fire, split)
        base = low * (minor_fade(low) if low < 0.5 else 1.0)
        reach = self.law.reach(tone[0])                      # (the pad and the Switch are not in step: their levels add as power, so what the Switch cannot reach, sqrt(1 - reach^2), the pad plays)
        want = min(max(base, math.sqrt(max(1.0 - reach * reach, 0.0))), 1.0)
        self.pad_frac = want
        wave = lr_weights(terms[1], split)[0]
        return min(want / wave, PAD_GAIN_MAX) if wave > 1e-6 else PAD_GAIN_MAX

    def bands_split(self, parts, now=0.0, route='full', split=SPLIT_HZ, scale=1.0):
        """(left, right) with the engine as seat_shaker_engine says (`law`): the engine order's own tone in the band the actuators work in (EngineLaw.played_hz) at the
        amplitude that FEELS like the intended level does on the pad (EngineLaw.amplitude), on the LOW channel of both actuators (the right alone where that gives more at the
        body: EngineLaw.mode_at). An event plays on the HIGH channel of each actuator (a channel the engine does not use: no hop, no gate, the onset is at once): a strong one
        (STRONG and over: its tone, the tread carrier or the low resonance) on the left at min(E / gL, the left's limit), E the felt level both actuators gave it before the
        law, gL the left's response, and on the right the rest, sqrt(E^2 - (gL aL)^2) / gR; a weak one its 320 Hz on both as before; across STRONG..STRONG + STRONG_FADE the two give way
        to each other through zero (one channel plays one tone). Per actuator the low and high amplitudes together stay under AMP_CEILING, the engine yielding what the event's
        smoothed peak takes (PeakFollower), the left's first. Everything is continuous in the event's strength. `route` and `split` weigh each engine component by its share
        as bands() does (the engine's by engine_tone). The engine's high-band boost (ENGINE_BOOST) is not used here."""
        law = self.law
        if route == 'high':
            law.set_split(split)                                # (the band follows the crossover as it glides)
        terms, traction = self._terms(parts), self.traction(parts, now, route, split)
        engine = None                                           # (Hz played, the intended level in mg at the body at that frequency)
        clunk_level = 0.0
        tone = self.engine_tone(parts, route, split)
        if terms is not None and tone is not None and terms[2] + terms[3] + terms[4] > 0.0:
            total = terms[2] + terms[3] + terms[4]
            keep = min(total, self.cap) / total
            hz, share = tone
            frequencies = (terms[1], CLUNK_HZ, terms[5] or SURGE_HZ)
            parts_in = [(a * keep * scale, (share if i == 0 else lr_weights(f, split)[1]) if route == 'high' else 1.0)
                        for i, (a, f) in enumerate(zip(terms[2:5], frequencies))]
            if route == 'high' and self.clunk_high:
                parts_in[1] = (parts_in[1][0], 1.0)
            clunk_level = parts_in[1][0]                       # (a gear change's clunk is an event of its own on the Switch: a pulse at the event tone, not a part of the engine's tone; the pad keeps its kick)
            parts_in[1] = (0.0, parts_in[1][1])
            levels = [(a * h, minor_fade(h) if h < 0.5 else 1.0) for a, h in parts_in]
            if amp_step(min(sum(level for level, _f in levels), self.cap)) > 0:
                linear = sum(level * f for level, f in levels)
                present = [f for level, f in levels if amp_step(level) > 0] or [max(levels, key=lambda lf: lf[0])[1]]
                engine = (hz, law.wanted_mg(min(linear, self.cap), hz, max(present)))
                if route == 'high' and self.pad_ratio is not None:      # the pad's DELIVERED level is known: the Switch plays what is left of the target as power, sqrt(T^2 - pad^2), within its reach
                    full = min(sum(a for a, _h in parts_in), self.cap)
                    delivered = min(self.pad_frac * self.pad_ratio, 1.0)
                    target = law.wanted_mg(full, hz, 1.0)
                    pad = law.wanted_mg(delivered * full, hz, 1.0) if delivered > 0.0 else 0.0     # (the pad's felt level: the law maps a level to mg, it is not linear in it)
                    engine = (hz, math.sqrt(max(target * target - pad * pad, 0.0)))
        left_low = right_low = None
        wants, mode = (0.0, 0.0), 'both'
        if engine is not None:
            hz, mg = engine
            full = law.wanted_mg(_ss.ENGINE_FULL, hz, 1.0)                          # (the engine at full load: what the cap's compression arrives on)
            both, held_both = law.amplitude('both', hz, mg, full)
            right, held_right = law.amplitude('right', hz, mg, full)
            left, held_left = law.amplitude('left', hz, mg, full)
            self._mode_now = law.mode_at(hz, self._mode_now)                      # (with hysteresis; the change of way is crossfaded below)
            mode = self._mode_now
            if mode == 'left' and self.left_pin is not None:                     # (a pinned left, the engine check's diagnostic, keeps the two ways it had)
                mode = 'right'

            def ways(way):
                """(left, right) wants of the engine played the `way`."""
                if way == 'left':                                                # the left alone is the stronger where the two actuators partly cancel
                    return min(left, law.cap('left', hz), AMP_CEILING), 0.0
                want_left = 0.0 if way == 'right' else both * (1.0 if self.left_pin is None else self.left_pin)
                left_want = min(want_left, law.cap('both', hz), AMP_CEILING)
                lshare = left_want / both if both > 0.0 else 0.0                  # (the left's share of the engine: the right makes up what it does not play)
                return left_want, min(both * lshare + right * (1.0 - lshare), law.cap('right', hz), AMP_CEILING)
            dt = 0.0 if self._mode_t is None else min(max(now - self._mode_t, 0.0), 0.1)
            self._mode_t = now
            if self._mode_w is None:
                self._mode_w = {w: 1.0 if w == mode else 0.0 for w in ('both', 'right', 'left')}
            else:                                                                 # the weights follow the way chosen (they stay a share: the sum is 1), over MODE_FADE_S
                k = 1.0 - math.exp(-dt / MODE_FADE_S)
                for w in self._mode_w:
                    self._mode_w[w] += ((1.0 if w == mode else 0.0) - self._mode_w[w]) * k
            ends = {w: ways(w) for w, v in self._mode_w.items() if v > 1e-4}
            wants = tuple(sum(self._mode_w[w] * ends[w][i] for w in ends) / max(sum(self._mode_w[w] for w in ends), 1e-9) for i in (0, 1))      # (the sides' wants cross over MODE_FADE_S: linear in amplitude, as a power crossfade would step at the start where a side comes from silence)
            left_want, right_want = wants
        # the events: per channel, (Hz, amplitude) for the left and the right; and the same at the pulse's peak (the room they take from the engine)
        high_left = high_right = None
        budget = (None, None)
        self._weak_new = False
        ev_hz = self._event_hz()
        near = self._event_near(engine[0] if engine else None, ev_hz)
        strong_w = 0.0
        if traction is not None:
            pulse, strength, carrier, tshare, peak = traction
            x = min(max((strength - STRONG) / STRONG_FADE, 0.0), 1.0)
            weak_w, strong_w = min(max(1.0 - 2.0 * x, 0.0), 1.0), min(max(2.0 * x - 1.0, 0.0), 1.0)
            gate = 1.0 if self._first else min(max((strength - FLOOR) / FLOOR, 0.0), 1.0)         # (an event comes in over FLOOR to 2 x FLOOR, not as a step of its feel floor; its first pulse plays whole: an onset)
            weak_w, strong_w = weak_w * gate, strong_w * gate

            def sides(level):
                """The high channel of (left, right) at pulse `level`: (Hz, amplitude) or None each."""
                level *= scale * tshare
                if strong_w > 0.0:
                    hz = ev_hz
                    a = self._felt(hz, level, fade=tshare)
                    if carrier is not None:
                        pos = math.log2(carrier / STRONG_HZ[0])
                        lv = self._felt(carrier, level, fade=tshare)
                        # the tone or its octave, whichever weights() gives the full share (the carrier from the middle of STRONG_HZ up, its octave below), through zero between
                        hz, a = (carrier, lv) if pos >= 0.5 else (2.0 * carrier, lv)
                        a *= min(abs(pos - 0.5) / TONE_DIP, 1.0)
                    gain_both, gain_left, gain_right = law.gain('both', hz), law.gain('left', hz), law.gain('right', hz)
                    felt = a * gain_both                                                   # (mg at the body: both at the old amplitude)
                    a_left = min(felt / gain_left, law.cap('left', hz), AMP_CEILING)
                    rest = math.sqrt(max(felt * felt - (gain_left * a_left) ** 2, 0.0))        # (the right adds what the left could not, as power)
                    a_right = min(rest / gain_right, law.cap('right', hz), AMP_CEILING)
                    return (hz, a_left * strong_w), (hz, a_right * strong_w)
                if weak_w > 0.0:
                    return self._weak_sides(level, weak_w, tshare, engine[0] if engine else None, wants, now, commit[0], peak * scale * tshare)
                return None, None
            commit = [True]
            high_left, high_right = sides(pulse)
            commit[0] = False
            budget = sides(peak)
            if weak_w <= 0.0 or strong_w > 0.0:
                self._weak_end(now)
        else:
            self._weak_end(now)
        clunk_on = False
        if clunk_level > FLOOR:                                  # a gear change's clunk: a pulse at the event tone over what else plays on the high channel, sized by the driveline's shunt
            clunk_on = True
            size = min(clunk_level / (_ss._Shifts.CLUNK_MAX * _ss.ENGINE_PEAK), 1.0)           # (the thump part's amplitude over the biggest clunk's: 0..1; the felt_ratio of the tone would put every clunk over 0.18 at the top)
            gate = min(max((clunk_level - FLOOR) / FLOOR, 0.0), 1.0)                            # (a clunk comes in over FLOOR to 2 x FLOOR and its tail goes out through it, as a traction event does: no step)
            level = size ** CLUNK_CURVE
            cl, cr = self._split_event(ev_hz, self._felt(ev_hz, level) * law.gain('both', ev_hz))
            cl, cr = (cl[0], cl[1] * gate), (cr[0], cr[1] * gate)

            def over(old, new):
                if new is None or new[1] <= 0.0:
                    return old
                if old is None or old[1] <= 0.0:
                    return new
                if abs(math.log2(old[0] / new[0])) < 1e-6:           # (the same tone: they add as power)
                    return (old[0], min(math.hypot(old[1], new[1]), AMP_CEILING))
                return new if new[1] >= old[1] else old
            high_left, high_right = over(high_left, cl), over(high_right, cr)
            budget = (over(budget[0], cl), over(budget[1], cr))
        if high_left is None and high_right is None:           # (an ended weak event's tone dies away over a few packets)
            high_left, high_right = self._weak_tail(now)
            budget = (high_left, high_right)
        ev_left = budget[0][1] if budget[0] else 0.0                # (the event's amplitude where its pulse is on: the room it needs)
        ev_right = budget[1][1] if budget[1] else 0.0
        # the engine yields to an event by the event's STRENGTH: a weak one (strong_w 0) takes only the room the engine leaves; a strong one takes over what it needs over that room, down to
        # the engine's felt floor (ENGINE_KEEP of its amplitude: never a cutout), the yield attacking over EVENT_ATTACK_S (the event itself plays at once, with the room that is there)
        needs = [max(ev + w - AMP_CEILING, 0.0) for ev, w in zip((ev_left, ev_right), wants)]
        active = 1.0 if clunk_on else strong_w
        targets = [min(max(need, (1.0 - ENGINE_KEEP) * w * near * (1.0 if ev > 0.0 else 0.0)), (1.0 - ENGINE_KEEP) * w) * active for need, w, ev in zip(needs, wants, (ev_left, ev_right))]      # (where the engine's tone is near the event's, the engine yields further, by the closeness)
        # a weak event takes what it needs of the engine (at most WEAK_YIELD of it, its carrier more: _carrier_room): at once on the pass its event starts (the room is there with its first
        # pulse), then it rises by at most max(WEAK_STEP, the event's own rise this pass) and falls by at most WEAK_STEP a pass: no step of the engine in mid-event
        step = WEAK_STEP * (1.0 if self._weak_last is None else min(max(now - self._weak_last, 0.0), 0.1) / CARRIER_STEP_S)      # (WEAK_STEP is per 20 ms packet: the mapper is called every 5 ms and on socket data)
        self._weak_last = now
        weak_yields = []
        for i, (need, w, b, ev) in enumerate(zip(needs, wants, budget, (ev_left, ev_right))):
            goal = min(need, max(WEAK_YIELD * w, min(self._carrier_room(b, w) if strong_w <= 0.0 and not clunk_on else 0.0, CARRIER_YIELD * w)))
            now_room = self._weak_room[i]
            if goal > now_room:
                now_room = goal if self._weak_new else min(goal, now_room + max(step, ev - self._weak_ev[i]))
            else:
                now_room = max(goal, now_room - step)
            self._weak_room[i], self._weak_ev[i] = now_room, ev
            weak_yields.append(now_room)
        yields = [min(max(f.step(now, y), wy), (1.0 - ENGINE_KEEP) * w) for f, y, wy, w in zip(self.follow, targets, weak_yields, wants)]      # (never over the floor, even where the want falls faster than the follower releases)
        if engine is not None:
            hz, mg = engine
            left_amp, right_amp = (max(w - y, 0.0) for w, y in zip(wants, yields))
            law.passes += 1
            law.held += (held_left if mode == 'left' else held_right if wants[0] <= 0.5 * both else held_both)
            gate = parts.get('limit_gate') or 1.0                             # (the limiter's cut gates what is SENT, after the felt mapping and the soft cap)
            right_low = (hz, right_amp * gate)
            left_low = (hz, left_amp * gate) if left_amp > 0.0 else None
            room = (max(AMP_CEILING - left_amp, 0.0), max(AMP_CEILING - right_amp, 0.0))
        else:
            room = (AMP_CEILING, AMP_CEILING)
        floor_hf = feel_floor(RESONANCE[1], self.floors.get('high'), 'high')

        def in_room(high, room_side):
            """An event's high channel within the room the engine leaves; the 320 Hz that the room clips under its felt floor is not played (audible, not felt)."""
            if high is None:
                return None
            amp = min(high[1], room_side)
            if high[0] == RESONANCE[1] and amp < high[1] and amp < floor_hf:
                amp = 0.0
            return (high[0], amp)
        high_left, high_right = in_room(high_left, room[0]), in_room(high_right, room[1])
        left_high = high_left if high_left and high_left[1] > 0.0 else None
        right_high = high_right if high_right and high_right[1] > 0.0 else None
        if self.limits:                                 # (protection: under where the response stopped being linear)
            def held(band):
                if band is None:
                    return None
                self.passes += 1
                limit = amp_limit(self.limits, band[0])
                self.held += band[1] > limit
                return (band[0], min(band[1], limit))
            left_low, left_high, right_low, right_high = held(left_low), held(left_high), held(right_low), held(right_high)

        def side(low, high):
            if low is None and high is None:
                return None
            low, high = low or (RESONANCE[0], 0.0), high or (RESONANCE[1], 0.0)
            return (low[0], low[1], high[0], high[1])
        return side(left_low, left_high), side(right_low, right_high)



# -- the device --

SYSFS_HIDRAW = '/sys/class/hidraw'


def _ff_rumble(text):
    """Whether a sysfs capabilities/ff bitmask (words, the highest first) has FF_RUMBLE. Words are one long each."""
    bits = 8 * ctypes.sizeof(ctypes.c_ulong)
    try:
        value = 0
        for word in text.split():
            value = value << bits | int(word, 16)
    except ValueError:
        return False
    return bool(value >> FF_RUMBLE & 1)


def hd_candidates(root=SYSFS_HIDRAW, dev='/dev', access=os.access, served=None):
    """Every Switch Pro Controller here, from sysfs (no device node is opened): dicts of name, hidraw (path), event
    (the input node with FF_RUMBLE; None where there is none), others (its other input nodes: the motion sensors'),
    raw (whether the raw path can be used), reason (why not, a sentence for the window; '' where raw) and hidden
    (the proxy daemon hides it from games and opens it for the shaker: `served`, seat_shaker_gate.served_nodes;
    its nodes are not writable here then, and need not be)."""
    if served is None:
        from .seat_shaker_gate import served_nodes
        served = served_nodes()
    out = []
    try:
        nodes = sorted(n for n in os.listdir(root) if n.startswith('hidraw'))
    except OSError:
        return out
    for node in nodes:
        base = os.path.join(root, node, 'device')
        info = {}
        try:
            with open(os.path.join(base, 'uevent')) as f:
                for line in f:
                    key, _, value = line.strip().partition('=')
                    info[key] = value
            bus, vendor, product = (int(x, 16) for x in info.get('HID_ID', '').split(':'))
        except (OSError, ValueError):
            continue
        if (vendor, product) != (VENDOR, PRODUCT):
            continue
        event, name, nodes_all = None, info.get('HID_NAME') or 'Pro Controller', []
        try:
            inputs = sorted(os.listdir(os.path.join(base, 'input')))
        except OSError:
            inputs = []
        for entry in inputs:
            folder = os.path.join(base, 'input', entry)
            try:
                events = sorted(n for n in os.listdir(folder) if n.startswith('event'))
                nodes_all += [os.path.join(dev, 'input', n) for n in events]
                with open(os.path.join(folder, 'capabilities', 'ff')) as f:
                    if not _ff_rumble(f.read()):
                        continue
                if events and event is None:
                    with open(os.path.join(folder, 'name')) as f:
                        name = f.read().strip() or name
                    event = os.path.join(dev, 'input', events[0])
            except OSError:
                continue
        hidraw = os.path.join(dev, node)
        if info.get('DRIVER') != 'nintendo' or event is None:
            reason = "the kernel's Nintendo driver is not handling it"
        elif bus != BUS_USB:
            reason = "it is connected over Bluetooth, where only the kernel driver can time the packets safely (use the USB cable)"
        elif hidraw in served:
            reason = ''
        elif not access(hidraw, os.W_OK):
            reason = "this system gives no write access to {}".format(hidraw)
        elif not access(event, os.R_OK | os.W_OK):         # (evdev opens the node for reading and writing)
            reason = "this system gives no read and write access to {}".format(event)
        else:
            reason = ''
        out.append({'name': name, 'hidraw': hidraw, 'event': event, 'raw': not reason, 'reason': reason,
                    'others': [n for n in nodes_all if n != event], 'hidden': hidraw in served})
    return out


def pick_hd(candidates, name=None):
    """The candidate named `name` (its name or event node), else the first that can play raw, else the first; None."""
    for c in candidates:
        if name and name in (c['name'], c['event'], c['hidraw']):
            return c
    for c in candidates:
        if c['raw']:
            return c
    return candidates[0] if candidates else None


HELD_NOTE = ("While it is chosen its buttons, sticks and motion sensors are held: no game or other program reads them "
             "from /dev/input. Steam, SDL's HIDAPI driver and Proton read this controller through its raw HID node "
             "instead, which a program without root cannot hold: they still see it and can still make it rumble. "
             "If a game picks it up, switch the controller off for it in Steam's controller settings.")
PAD_HELD_NOTE = ("While ticked, this controller's buttons and sticks are held: programs that read /dev/input (most games, "
                 "joystick tools) get nothing from it, though they may still list it. Programs that read a controller "
                 "through its raw HID node still see it: Steam and SDL do that for PlayStation and Switch controllers, "
                 "and for Xbox controllers on Bluetooth. An Xbox-type pad on USB (the xpad driver) has no raw HID node.")
HIDDEN_NOTE = ("Hidden from games, Steam and the desktop: only Countersteer plays it, through the proxy service "
               "(docs/seat-shaker.md). Its lights are on while it plays.")
FIRST_PAD_NOTE = ("No controller is named yet, so nothing is hidden from games: with the shaker on, the first "
                  "controller with rumble that is connected is taken by name, kept for the shaker alone and hidden "
                  "like any other ticked controller. None is connected now, or the shaker is off.")


def status_text(candidate):
    """The window's line under the output for the controller that would play (pick_hd's)."""
    if candidate is None:
        return "No Switch Pro Controller found: nothing plays. Connect one with its USB cable."
    held = HIDDEN_NOTE if candidate.get('hidden') else HELD_NOTE
    if candidate['raw']:
        return "{}: plays the engine's own frequency (HD rumble). {}".format(candidate['name'], held)
    if candidate['event']:
        return ("{}: plays as an ordinary rumble controller, without frequency control, because {}. {}"
                .format(candidate['name'], candidate['reason'], held))
    return "{}: cannot play, because {}.".format(candidate['name'], candidate['reason'])


def ff_write(dev, code, value):
    """EV_FF `code` = `value` (play: 1, stop: 0) straight to the node's descriptor. python-evdev's InputDevice.write
    refuses a descriptor opened O_WRONLY (the daemon's broker hands those out), though the kernel accepts the event;
    this writes the kernel's struct input_event (timeval, type, code, value) itself. EV_FF needs no SYN."""
    from evdev import ecodes
    os.write(dev.fd, struct.pack('llHHi', 0, 0, ecodes.EV_FF, code, value))


def grab(dev):
    """EVIOCGRAB on an open evdev device: while it is held, no other reader of the input device (a game or SDL on
    its event node, joydev's /dev/input/js) gets its buttons and sticks; a raw HID node of the same controller is not
    covered. Nothing is unbound or re-created; closing the node releases it. It works on a node opened read-only too.
    Returns whether it holds (False: another program holds the grab)."""
    try:
        dev.grab()
        return True
    except (OSError, AttributeError):
        return False


class HdOutput:
    """The raw rumble reports to one controller, with the kernel-side guard (see the module's text).

    set() takes HdMapper.bands()' two sides at most every PERIOD and never waits for the device: a hidraw write is
    synchronous whatever the open flags (usbhid's usb_interrupt_msg: about one endpoint interval, up to 5 s on a
    controller that hangs), so a thread of this output writes, holding only the newest packet (an older one that was
    not sent yet is dropped). close() asks that thread to leave the actuators silent (twice, CLOSE_GAP apart), stop
    the guard and close the nodes; it returns at once unless `wait`. If the thread is stuck in a write, the guard is
    stopped from here so that the driver sends silence itself.
    The controller's input nodes are grabbed while it is open (`grab`): `event` by the guard, `others` read-only."""

    JOIN = 0.5                                         # s close(wait=True) gives the thread to finish

    def __init__(self, hidraw, event, opener=None, raw_opener=None, sleep=None, others=(), writer=None):
        self.path = hidraw
        self.counter = 0
        self.sent_at = -1e9
        self.zeros = 0                                 # neutral packets still to send
        self.tail_at = None                            # when the one more silence after them is due (None: none)
        self.error = None                              # the writer's OSError: set() raises it
        self.grabbed = []                              # the input nodes held
        self._sleep = sleep or time.sleep
        self._write_raw = writer or os.write
        self._opener = opener
        self.guard, self.guard_id, self.fd, self._others = None, -1, None, []
        self._cond = threading.Condition()
        self._slot, self._busy, self._closing = None, False, False
        try:
            self._arm_guard(event, opener)
            self.fd = (raw_opener or self._open_raw)(hidraw)
        except BaseException:
            self._drop_guard()
            raise
        if grab(self.guard):
            self.grabbed.append(event)
        for node in others:                            # (the motion sensors: silent to other programs too)
            try:
                dev = self._open_other(node)
            except OSError:
                continue
            self._others.append(dev)
            if grab(dev):
                self.grabbed.append(node)
        self._thread = threading.Thread(target=self._run, name='seat-shaker-hd', daemon=True)
        self._thread.start()

    @staticmethod
    def _open_raw(path):
        return os.open(path, os.O_WRONLY | os.O_CLOEXEC)

    def motion_fd(self):
        """The descriptor this output holds the controller's motion-sensor node with, or None. The node is grabbed
        here, so only this descriptor gets its samples (seat_shaker_process.HdWatch reads them from it)."""
        for dev in self._others:
            fd = getattr(dev, 'fd', None)
            if isinstance(fd, int) and fd >= 0:
                return fd
        return None

    def _open_other(self, node):
        from evdev import InputDevice
        return (self._opener or InputDevice)(node)

    def _arm_guard(self, event, opener):
        """An endless zero FF_RUMBLE effect, playing: whatever ends this process, the kernel stops it and the driver
        sends silence."""
        from evdev import InputDevice, ecodes, ff
        self.guard = (opener or InputDevice)(event)
        effect = ff.Effect(ecodes.FF_RUMBLE, -1, 0, ff.Trigger(0, 0), ff.Replay(0, 0),
                           ff.EffectType(ff_rumble_effect=ff.Rumble(strong_magnitude=0, weak_magnitude=0)))
        self.guard_id = self.guard.upload_effect(effect)
        ff_write(self.guard, self.guard_id, 1)

    def _drop_guard(self):
        with self._cond:
            guard, self.guard = self.guard, None
        if guard is None:
            return
        try:
            if self.guard_id >= 0:
                ff_write(guard, self.guard_id, 0)                         # (the driver sends its neutral packet)
                guard.erase_effect(self.guard_id)
        except OSError:
            pass
        try:
            guard.close()                                         # (the grab ends with it)
        except OSError:
            pass
        self.guard_id = -1

    def _write(self, left, right):
        data = packet(self.counter, left, right)
        self.counter = (self.counter + 1) & 0x0F
        if self._write_raw(self.fd, data) != len(data):
            raise OSError("short write to {}".format(self.path))

    def _run(self):
        """The writer: the newest packet, one at a time; at the end silence twice, the guard, the nodes."""
        try:
            while True:
                with self._cond:
                    while self._slot is None and not self._closing:
                        self._cond.wait()
                    if self._slot is None:
                        break
                    sides, self._slot, self._busy = self._slot, None, True
                try:
                    self._write(*sides)
                finally:
                    with self._cond:
                        self._busy = False
                        self._cond.notify_all()
            self._write(None, None)
            self._sleep(CLOSE_GAP)
            self._write(None, None)
        except OSError as e:
            self.error = e
        finally:
            fd, self.fd = self.fd, None
            self._drop_guard()
            for dev in self._others:
                try:
                    dev.close()
                except OSError:
                    pass
            if fd is not None:
                try:
                    os.close(fd)
                except OSError:
                    pass
            with self._cond:
                self._busy = False
                self._cond.notify_all()

    def set(self, left, right, now):
        """One packet when PERIOD has passed: the two sides, or silence (ZERO_PACKETS times, and once more after TAIL_GAP: one
        that was lost does not leave the actuators on, then nothing), handed to
        the writer. Returns whether it handed one over. OSError: the controller is gone (the writer's error)."""
        if self.error is not None:
            raise OSError(getattr(self.error, 'errno', None) or 0, "{}: {}".format(self.path, self.error))
        if now - self.sent_at < PERIOD:
            return False
        if packet(0, left, right)[2:10] == NEUTRAL + NEUTRAL:
            if self.zeros <= 0:
                if self.tail_at is None or now < self.tail_at:
                    return False
                self.tail_at = None                      # (the tail: the same silence again, once)
            else:
                self.zeros -= 1
                if self.zeros == 0:
                    self.tail_at = now + TAIL_GAP
            left = right = None
        else:
            self.zeros, self.tail_at = ZERO_PACKETS, None
        with self._cond:
            self._slot = (left, right)                 # (replaces one the writer has not taken yet)
            self._cond.notify_all()
        self.sent_at = now
        return True

    def flush(self, timeout=1.0):
        """Wait until the writer has sent what it was handed (the tests; the process never waits). Whether it has."""
        with self._cond:
            return self._cond.wait_for(lambda: self._slot is None and not self._busy, timeout)

    def close(self, wait=False):
        """Silence, the guard stopped, the grabs released and the nodes closed, by the writer; a packet not sent yet
        is dropped for it. Returns at once; `wait`: up to JOIN s for it (on the way out of the process). A writer
        stuck in the device: the guard is stopped here, so the kernel driver sends silence itself."""
        with self._cond:
            self._closing, self._slot = True, None
            self._cond.notify_all()
        if wait:
            self._thread.join(self.JOIN)
            if self._thread.is_alive():
                self._drop_guard()
