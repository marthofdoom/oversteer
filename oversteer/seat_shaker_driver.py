"""The seat shaker's speaker driver: the lower layer of the "Sonic target" controller system (seat_shaker_sonic is the upper one).

It is built like an audio system's output stage. The driver takes ANY target seat waveform, a stream of samples at RATE, and drives
the emitters (a pad's two motors, the Switch controller's two actuators with two tones each) so that the seat reproduces it as
faithfully as the hardware allows. It knows nothing about cars or events: what it is fed is the interface. A real bass shaker
would be another backend of the same interface (feed(samples) per pass).

THE WAVEFORM. Seat acceleration in units of the full scale: a tone of RMS 1 at REF_HZ is the most the source ever asks for. The
sensation follows velocity above seat_shaker.FELT_CORNER_HZ, so the same felt level at f is an RMS of f / REF_HZ (the source
equalises; the driver weighs what it is fed the same way, by a first-order low-pass at the corner). The band is about 20 to
200 Hz; content above is played for its level only (the models hold no phase there).

WHAT THE DRIVER DOES, each pass:
1. Reads the waveform (`Analyser`): its felt level now (the weighted signal's mean square, FAST_S), the two strongest tones in the
   Switch's range (a windowed spectrum every SCAN_S gives their frequencies, a demodulator at each frequency its level within
   one or two periods). Tones are what the Switch can play; everything else is level.
2. ONE limiter (`Driver.volume`): the felt level asked (0..1 of full scale) becomes what the rig is to deliver (mm/s), on one line
   from the feel threshold to the rig's most with a soft top, and everything in the waveform is scaled by that ONE factor: the
   proportions inside the mix are kept, and what the weakest emitter cannot do never changes another's share.
3. Solves the drive. The Switch plays the tones, each at its own frequency (the low tone the stronger, with the pitch kept on
   the tone that had it): a tone is played at the amplitude that delivers its whole level (1:1) where the actuator reaches it; where it does not, it
   takes REACH times the share of the range that its level is of the full scale (so its level still shows), and the two
   together never more than the range, both scaled alike (their proportion kept). What that
   delivers at the seat is predicted from the emitters' transfer at that frequency (`SwitchModel`: left and right as complex
   emitters; where they cancel, one plays alone, and the handover is a crossfade through which the level is corrected). What
   is then missing of the mix's felt POWER is the pad's: an ERM has no pitch to choose (its speed is its level) and its phase
   runs free, so it adds power (`PadModel`: the strong motor from its floor up, the weak motor under it, nothing below).

SAFETY. The hard rules are enforced on what the driver returns by the output stage it is run in (seat_shaker_process: the
Switch's limits, per-side duty guards and sag watch; the pads' start, kick, weak motor rule, duty guards, load sharing, MAX_ON
and silence on stop). They are the same code for both controller systems and nothing here can go round them. The driver itself
never asks an amplitude over the stored limit or AMP_CEILING, nor two tones of one actuator over its range together.

`plant` predicts the seat's waveform from a drive with the same models (for the driver's own tests and reports, and for a model
fitted from the speaker suite's record to be checked against a recording); `reproduction` compares two waveforms band by band.
"""
import math

from . import seat_shaker as ss

RATE = ss.RATE                               # Hz of the waveform
REF_HZ = ss.PAD_EVENT_HZ                     # Hz: where full scale is an RMS of 1 (the waveform's unit)
BAND = (20.0, 200.0)                         # Hz: the band reproduced as a waveform; above it level only
FLOOR = 1.0                                  # the share of the feel threshold the line starts at (1: whatever plays is felt; 0: the waveform's proportions exactly, down into what is not felt)
ONSET = 0.02                                 # the level (of full scale) by which the feel threshold is reached (it fades in, never a step)
SOFT_TOP = 0.8                               # the line holds to this share of full scale, a tanh rounds the rest (a source over its scale never clips hard)
FAST_S = 0.025                               # s: the felt level's time constant (two periods of the band's bottom would be 0.1 s: the low end's level ripples a little instead)
SCAN_S = 0.010                               # s between two spectra (the tones' frequencies)
WINDOW = 96                                  # samples of a spectrum's window (Hann; its main lobe is 42 Hz wide; longer finds a new tone later)
TONE_HZ = (41.0, 450.0)                      # Hz: where a tone is looked for (the Switch's bottom, the waveform's top)
TONE_APART = 32.0                            # Hz: two tones are at least this far apart
TONE_MIN = 0.12                              # a second tone counts from this share of the first's felt level
TONE_SIDELOBE = 0.06                         # and from this share of its amplitude (the window's own sidelobes are under 0.03)
TONE_LOST_S = 0.06                           # s without its peak after which a tone is let go
TONAL = 4.0                                  # a tone stands this far over the spectrum around it (band noise does not: it is level, never a tone)
TONAL_SPAN = 80.0                            # Hz to each side that "around it" is
TONE_FOLLOW = 0.25                           # octaves: a peak this near a tone's frequency is the same tone moving (its phase goes on)
REACH = 2.0                                  # a tone's share of the actuator's range over its share of the full scale: at half the full scale it may use the whole range to reach its level
LOW_ON = (41.0, 48.0)                        # Hz: the Switch's low tone plays from its lowest frequency, in full a little above (below: the pad's)
HIGH_ON = (82.0, 96.0)                       # Hz: its high tone likewise
MODE_HOLD = 1.1                              # a way of playing (both, left, right) is left for one that delivers this much more
MODE_FADE_S = 0.12                           # s: the crossfade from one to the other
PAD_HOLD = 0.85                              # a motor playing keeps playing down to this share of where it starts
BANDS = ((20.0, 40.0), (40.0, 80.0), (80.0, 140.0), (140.0, 200.0), (200.0, 450.0))     # reproduction's bands


def _sat(x):
    return 0.0 if x <= 0.0 else 1.0 if x >= 1.0 else x


def _ramp(x, span):
    """0 at span[0], 1 at span[1], a smoothstep between."""
    t = _sat((x - span[0]) / (span[1] - span[0]))
    return t * t * (3.0 - 2.0 * t)


# The weighting filter: a first-order low-pass at seat_shaker.FELT_CORNER_HZ. At RATE a plain one-pole stops falling toward half the
# rate and a bilinear one falls too fast, so the filter is MIX of the first and the rest of the second (within 8 % of 1 / f from
# 40 Hz to 450 Hz, and the corner rounded: -13 % at 20 Hz).
_POLE = 1.0 - math.exp(-2.0 * math.pi * ss.FELT_CORNER_HZ / RATE)
_WARP = math.tan(math.pi * ss.FELT_CORNER_HZ / RATE)
_BL = (_WARP / (1.0 + _WARP), (1.0 - _WARP) / (1.0 + _WARP))          # the bilinear one's gain and pole
MIX = 0.6


class Weighting:
    """The weighting filter on a stream: step(x) -> the weighted sample (1 at 0 Hz; felt_weight is its response over that at REF_HZ)."""

    def __init__(self):
        self.a = self.b = self.x = 0.0

    def step(self, x):
        self.a += (x - self.a) * _POLE
        self.b = _BL[0] * (x + self.x) + _BL[1] * self.b
        self.x = x
        return MIX * self.a + (1.0 - MIX) * self.b


def _response(hz):
    z = complex(math.cos(2.0 * math.pi * hz / RATE), -math.sin(2.0 * math.pi * hz / RATE))
    return abs(MIX * _POLE / (1.0 - (1.0 - _POLE) * z) + (1.0 - MIX) * _BL[0] * (1.0 + z) / (1.0 - _BL[1] * z))


def felt_weight(hz):
    """The driver's felt weighting: the sensation of 1 unit of acceleration at `hz` against one at REF_HZ. It is the response of the
    filter the analyser weighs the waveform with (Weighting), so a tone's level is the same read from the stream and computed here:
    seat_shaker.felt_weight with its corner rounded."""
    return _response(min(max(hz, 0.0), 0.5 * RATE)) / _response(REF_HZ)


def felt(mg, hz):
    """Felt level (mm/s of equal sensation) of `mg` at the seat at `hz`: seat_shaker.seat_felt at REF_HZ, the driver's weighting from there."""
    return ss.seat_felt(mg, REF_HZ) * felt_weight(hz)


def felt_mg(level, hz):
    """mg at the seat that feel `level` (mm/s) at `hz` (felt's inverse)."""
    return level / (ss.seat_felt(1.0, REF_HZ) * felt_weight(hz))


def unit_rms(hz):
    """The RMS (waveform units) of a tone at `hz` that feels as full scale does."""
    return 1.0 / felt_weight(hz)


def _interp(rows, x):
    if x <= rows[0][0]:
        return rows[0][1]
    for (x0, y0), (x1, y1) in zip(rows, rows[1:]):
        if x <= x1:
            return y0 + (y1 - y0) * (x - x0) / (x1 - x0) if x1 > x0 else y1
    return rows[-1][1]


class PadModel:
    """A rumble pad as an emitter: each motor's felt level per magnitude (its calibrated mg at the seat at the speed it turns at
    there). An ERM has no pitch to choose and its phase runs free, so it adds POWER to the seat. `curves` (strong, weak):
    [(magnitude, mg)] rising (seat_shaker_cal.erm_curves); `speeds` ((magnitude, Hz), ...) of the strong motor
    (seat_shaker_cal.erm_speeds); `weak_hz` the weak motor's speed (it plays in its top quarter only: one figure)."""

    def __init__(self, curves, speeds, weak_hz=55.0, gain=1.0):
        strong, weak = (list(curves) + [None, None])[:2]
        self.curves, self.speeds, self.weak_hz, self.gain = (strong, weak), speeds, weak_hz, gain
        self.strong = self._table(strong, lambda m: _interp(speeds, m), gain) if strong and speeds else ()
        weak = [p for p in ss.weak_curve(weak) or () if p[0] >= ss.WEAK_MIN] if weak else ()
        self.weak = self._table(weak, lambda m: weak_hz, gain) if len(weak) >= 2 else ()

    @staticmethod
    def _table(curve, hz, gain):
        rows, top = [], 0.0
        for m, mg in curve:
            top = max(top, felt(mg / gain, hz(m)))       # (kept rising: a faster motor's felt level per mg falls)
            rows.append((m, top))
        return tuple(rows)

    @property
    def usable(self):
        return len(self.strong) >= 2

    @property
    def top(self):
        return self.strong[-1][1] if self.strong else 0.0

    @staticmethod
    def _inverse(rows, felt):
        return _interp([(f, m) for m, f in rows], felt)

    def felt(self, strong, weak=0.0):
        """Felt level (mm/s) of the two motors at these magnitudes (power added)."""
        a = _interp(self.strong, strong) if strong > 0.0 and self.strong else 0.0
        b = _interp(self.weak, weak) if weak >= ss.WEAK_MIN and self.weak else 0.0
        return math.hypot(a, b)

    def drive(self, felt, on):
        """(strong, weak) magnitudes for `felt` mm/s; `on` [strong, weak] is which play now (kept by the caller, updated here).
        The strong motor from its floor up; under it the weak motor (its top quarter: a level between the two is played by the
        nearer in ratio); under that nothing. A motor that plays keeps playing down to PAD_HOLD of where it starts (no chatter):
        the handover is the motors' own run-up and run-down."""
        floor = self.strong[0][1]
        w0, w1 = (self.weak[0][1], self.weak[-1][1]) if self.weak else (0.0, 0.0)
        start = math.sqrt(w1 * floor) if self.weak else 0.7 * floor
        on[0] = felt >= start * (PAD_HOLD if on[0] else 1.0)
        if on[0]:
            on[1] = False
            return self._inverse(self.strong, max(felt, floor)), 0.0
        on[1] = bool(self.weak) and felt >= math.sqrt(0.5) * w0 * (PAD_HOLD if on[1] else 1.0)
        return 0.0, self._inverse(self.weak, min(max(felt, w0), w1)) if on[1] else 0.0


class SwitchModel:
    """The Switch controller's two actuators as emitters with a complex transfer to the seat: mg per unit of amplitude of the left
    and of the right at a frequency, and the phase between them there (its cosine: what both together deliver is
    |L + R e^(j phi)|). From an EngineLaw's seated responses (`law`: 'left', 'right' and 'both' rows; the cosine is what 'both'
    implies) until the speaker suite's record gives them directly (`fit`: {'left', 'right': ((Hz, mg per unit), ...),
    'cos': ((Hz, cos phi), ...), 'high': the high tone's gain over the low tone's at the same frequency})."""

    def __init__(self, law, fit=None):
        self.law = law
        self.fit = dict(fit or {})
        self.high_gain = float(self.fit.get('high') or 1.0)

    def gains(self, hz):
        """(left, right mg per unit of amplitude, cos of the phase between them) at `hz`."""
        fit, law = self.fit, self.law
        if fit.get('left') and fit.get('right'):
            left, right = (_loglog(fit[k], hz) for k in ('left', 'right'))
        else:
            left, right = law.gain('left', hz), law.gain('right', hz)
        if fit.get('cos'):
            return left, right, min(max(_interp(fit['cos'], hz), -1.0), 1.0)
        both = law.gain('both', hz)
        cos = (both * both - left * left - right * right) / (2.0 * left * right) if left > 0.0 and right > 0.0 else 0.0
        return left, right, min(max(cos, -1.0), 1.0)

    def cap(self, hz, weights=(1.0, 1.0)):
        """The most amplitude at `hz` for the sides that play (`weights` left, right)."""
        law = self.law
        mode = 'both' if weights[0] > 0.0 and weights[1] > 0.0 else 'left' if weights[0] > 0.0 else 'right'
        return law.cap(mode, hz)

    def delivered(self, hz, weights, high=False):
        """mg at the seat per unit of amplitude with the left at weights[0] and the right at weights[1] of it."""
        left, right, cos = self.gains(hz)
        a, b = weights[0] * left, weights[1] * right
        return math.sqrt(max(a * a + b * b + 2.0 * a * b * cos, 0.0)) * (self.high_gain if high else 1.0)

    def best(self, hz, current=None):
        """The way of playing that delivers the most at `hz` at its cap: 'both', 'left' or 'right'; `current` is kept until
        another delivers MODE_HOLD times it."""
        scores = {mode: self.delivered(hz, w) * self.cap(hz, w) for mode, w in MODES.items()}
        best = max(scores, key=lambda mode: (scores[mode], mode == 'both'))
        if current in scores and scores[best] < scores[current] * MODE_HOLD:
            return current
        return best


MODES = {'both': (1.0, 1.0), 'left': (1.0, 0.0), 'right': (0.0, 1.0)}


def _loglog(rows, x):
    if x <= rows[0][0]:
        return rows[0][1]
    for (x0, y0), (x1, y1) in zip(rows, rows[1:]):
        if x <= x1:
            if y0 <= 0.0 or y1 <= 0.0:
                return y0 + (y1 - y0) * (x - x0) / (x1 - x0)
            return y0 * (y1 / y0) ** (math.log(x / x0) / math.log(x1 / x0))
    return rows[-1][1]


class _Tone:
    """One of the Switch's tones over both sides: the frequency it follows, its demodulator, the way it is played."""

    def __init__(self):
        self.hz, self.phase, self.re, self.im, self.k = 0.0, 0.0, 0.0, 0.0, 0.0
        self.mode, self.weights, self.lost = 'both', [1.0, 1.0], 0.0

    def tune(self, hz, rate, amplitude=None):
        """Follow `hz`; `amplitude` (the spectrum's, where the tone is a new one): the demodulator starts from it."""
        self.hz = hz
        self.k = 1.0 - math.exp(-1.0 / (rate * min(max(2.0 / hz, 0.008), 0.03))) if hz > 0.0 else 0.0
        if amplitude is not None:
            self.re, self.im = 0.5 * amplitude, 0.0

    def level(self):
        """The tone's felt level, in units of full scale."""
        return 2.0 * math.hypot(self.re, self.im) * math.sqrt(0.5) / unit_rms(self.hz) if self.hz > 0.0 else 0.0

    def play(self, model, dt):
        self.mode = model.best(self.hz, self.mode)
        step = dt / MODE_FADE_S
        for i, goal in enumerate(MODES[self.mode]):
            self.weights[i] += min(max(goal - self.weights[i], -step), step)
        return self.weights


class Analyser:
    """What the driver reads of the waveform (the module text, 1): `level` (felt, of full scale) and two `tones`
    (the low tone's, the high tone's)."""

    def __init__(self, rate=RATE):
        from .seat_shaker_hd import LOW_HZ, HIGH_HZ
        self.rate = rate
        self.ranges = (LOW_HZ, HIGH_HZ)
        self.buf = [0.0] * WINDOW
        self.tones = (_Tone(), _Tone())
        self._weighting, self._power, self._since = Weighting(), 0.0, 0.0
        self._unit = felt_weight(0.0)                    # (the filter passes 0 Hz at 1: over its response at REF_HZ)
        self._kp = 1.0 - math.exp(-1.0 / (rate * FAST_S))
        self._window = None
        self.rank = None                                 # Hz -> 0..1: how well the emitters that play tones reach one there (the driver's; None: all alike)

    @property
    def level(self):
        return math.sqrt(self._power)

    def feed(self, samples):
        weigh, power, kp, unit = self._weighting.step, self._power, self._kp, self._unit
        tones, tau = [t for t in self.tones if t.hz > 0.0], 2.0 * math.pi
        steps = [tau * t.hz / self.rate for t in tones]
        for x in samples:
            f = weigh(x) * unit
            power += (f * f - power) * kp
            for t, w in zip(tones, steps):
                t.phase = (t.phase + w) % tau
                t.re += (x * math.cos(t.phase) - t.re) * t.k
                t.im += (-x * math.sin(t.phase) - t.im) * t.k
        self._power = power
        self.buf = (self.buf + list(samples))[-WINDOW:]
        self._since += len(samples) / self.rate
        if self._since >= SCAN_S:
            self._since = 0.0
            self._assign(self.peaks())

    def peaks(self):
        """[(Hz, amplitude, felt level of full scale)]: the strongest tone in the window and a second at least TONE_APART off."""
        import numpy as np
        if self._window is None:
            self._window = np.hanning(WINDOW)
            self._hz = np.fft.rfftfreq(4 * WINDOW, 1.0 / self.rate)
            self._felt = np.array([1.0 / unit_rms(f) if TONE_HZ[0] <= f <= TONE_HZ[1] else 0.0 for f in self._hz])
            self._rank = np.array([self.rank(f) if self.rank is not None and w > 0.0 else 1.0 for f, w in zip(self._hz, self._felt)])
        amp = np.abs(np.fft.rfft(np.asarray(self.buf) * self._window, 4 * WINDOW)) * 2.0 / self._window.sum()
        true = amp * math.sqrt(0.5) * self._felt
        level = true * self._rank                                # (the tones worth a slot: felt level times how well a tone there is reached)
        out, first = [], 0.0                                     # (the first tone's ranked level: a second counts from TONE_MIN of it)
        for _ in range(6):
            i = int(np.argmax(level))
            if len(out) == 2 or level[i] < (0.01 * float(self._rank[i]) if not out else max(0.01 * float(self._rank[i]), TONE_MIN * first)) or i == 0 or i + 1 >= len(level):
                break
            for _step in range(4):                               # (the tone's own crest: the weights lean the weighted one a bin or two)
                if 1 < i < len(amp) - 2 and (amp[i - 1] > amp[i] or amp[i + 1] > amp[i]) and level[i] > 0.0:
                    i += 1 if amp[i + 1] > amp[i - 1] else -1
            a, b, c = amp[i - 1], amp[i], amp[i + 1]
            near = (np.abs(self._hz - self._hz[i]) <= TONAL_SPAN) & (np.abs(self._hz - self._hz[i]) >= TONE_APART)
            for taken in out:                                    # (a tone taken nearby is not this one's surroundings)
                near &= np.abs(self._hz - taken[0]) >= 1.5 * TONE_APART
            noise = float(np.median(amp[near])) if near.any() else 0.0          # (the median: another tone in the span is a few lines of it, band noise is all of it)
            if not (b >= a and b >= c) or (out and amp[i] < TONE_SIDELOBE * out[0][1]) or amp[i] < TONAL * noise:
                # (the skirt or a sidelobe of the tone already taken, or a crest of band noise: not a tone)
                level[i] = 0.0
                level = np.where(np.abs(self._hz - self._hz[i]) < 0.25 * TONE_APART, 0.0, level)
                continue
            shift = 0.5 * (a - c) / (a - 2.0 * b + c) if a - 2.0 * b + c < 0.0 else 0.0
            hz = float(self._hz[i] + shift * (self._hz[1] - self._hz[0]))
            first = first or float(level[i])
            out.append((hz, float(amp[i]), float(true[i])))
            level = np.where(np.abs(self._hz - hz) < TONE_APART, 0.0, level)
        return out

    def _assign(self, peaks):
        """Each peak to a tone: the one that follows it already, else the free one; a tone under the high tone's range is the low tone's."""
        tones, ranges = self.tones, self.ranges

        def cost(tone, hz):
            return abs(math.log2(hz / tone.hz)) if tone.hz > 0.0 else 1.0 + tone.level()

        def fits(slot, hz):
            return ranges[slot][0] <= hz <= ranges[slot][1]
        orders = [o for o in ((0, 1), (1, 0)) if all(fits(slot, peak[0]) for slot, peak in zip(o, peaks))]
        for tone in tones:
            tone.lost += SCAN_S
        if not peaks or not orders:
            peaks, orders = [], [(0, 1)]
        order = min(orders, key=lambda o: sum(cost(tones[slot], peak[0]) for slot, peak in zip(o, peaks)))
        taken = set()
        for slot, (hz, amp, _felt) in zip(order, peaks):
            tone = tones[slot]
            same = tone.hz > 0.0 and abs(math.log2(hz / tone.hz)) <= TONE_FOLLOW
            tone.tune(hz, self.rate, None if same else amp)
            tone.lost = 0.0
            taken.add(slot)
        for slot, tone in enumerate(tones):                # (a tone left without a peak next to the other's frequency would play the same tone twice)
            other = tones[1 - slot]
            if slot not in taken and tone.hz > 0.0 and (tone.lost >= TONE_LOST_S or (other.hz > 0.0 and abs(tone.hz - other.hz) < TONE_APART)):
                tone.hz = tone.re = tone.im = 0.0


class Driver:
    """The solver (the module text). `switch`: a SwitchModel or None (no Switch plays); `pad`: a PadModel or None; `feel_mg`:
    the seat's mg at the feel threshold."""

    def __init__(self, switch=None, pad=None, feel_mg=ss.FEEL_MG, rate=RATE):
        self.switch, self.pad, self.feel_mg, self.rate = switch, pad if pad is not None and pad.usable else None, feel_mg, rate
        self.analyser = Analyser(rate)
        self.capacity = self._capacity()
        if self.switch is not None and self.capacity > 0.0:      # the tones are the Switch's to play: one it reaches is worth a slot before one it hardly plays
            table = [(hz, min(self._reach(hz) / self.capacity, 1.0)) for hz in (TONE_HZ[0] * (TONE_HZ[1] / TONE_HZ[0]) ** (i / 48.0) for i in range(49))]
            self.analyser.rank = lambda hz: _interp(table, hz)
        self.last = {}

    @property
    def usable(self):
        return self.capacity > 0.0

    def _capacity(self):
        """The felt level (mm/s) the rig delivers at its most: the pad's strong motor's; with no pad the Switch's best tone's."""
        if self.pad is not None:
            return self.pad.top
        if self.switch is None:
            return 0.0
        return max(self._reach(TONE_HZ[0] * (BAND[1] / TONE_HZ[0]) ** (i / 32.0)) for i in range(33))

    def _reach(self, hz):
        """The felt level (mm/s) the Switch delivers at `hz` at its most (its best way of playing there)."""
        mode = self.switch.best(hz)
        return felt(self.switch.delivered(hz, MODES[mode]) * self.switch.cap(hz, MODES[mode]), hz)

    def volume(self, level):
        """The felt level (mm/s) the rig is to deliver for a waveform of felt `level` (of full scale): the feel threshold (reached by
        ONSET, and only where the rig has range over it) to the rig's most, a line up to SOFT_TOP and a tanh over it."""
        if level <= 0.0:
            return 0.0
        top = 1.0 - SOFT_TOP
        v = level if level <= SOFT_TOP else SOFT_TOP + top * math.tanh((level - SOFT_TOP) / top)
        floor = felt(self.feel_mg, REF_HZ)
        floor = FLOOR * floor * _sat(v / ONSET) if self.capacity > 2.0 * floor else 0.0
        return floor + (self.capacity - floor) * v

    def feed(self, samples, split=ss.SPLIT_HZ, strengths=(1.0, 1.0)):
        """One pass of the waveform (`samples` at the rate): {'left', 'right': the Switch's sides ((low Hz, amplitude, high Hz,
        amplitude)) or None, 'pad': the felt level (mm/s) the pads are to add, 'target': the felt level the rig is to deliver,
        'level': the waveform's (of full scale), 'unit': mg at the seat per unit of the waveform now (the limiter's factor),
        'tones': ((Hz, felt mm/s asked), ...) the low tone's and the high tone's, 'switch': the felt each is predicted to deliver}.
        `strengths` (pad, Switch) 0..1 scale each output's part."""
        analyser, model, pad = self.analyser, self.switch, self.pad
        analyser.feed(samples)
        dt = len(samples) / self.rate
        level = analyser.level
        target = self.volume(level)
        gain = target / level if level > 0.0 else 0.0            # mm/s per unit of level: the ONE factor
        asked = [min(t.level(), level) * gain for t in analyser.tones]
        over = math.hypot(*asked)
        if over > target > 0.0:                                  # (two tones are never more than the whole)
            asked = [a * target / over for a in asked]
        left = right = None
        delivered = [0.0, 0.0]
        if model is not None and self.capacity > 0.0:
            reach = [_ramp(t.hz, on) for t, on in zip(analyser.tones, (LOW_ON, HIGH_ON))]
            if pad is not None:                                  # beside a pad the crossover's share (as power)
                for i, t in enumerate(analyser.tones):
                    low, high = ss.lr_weights(t.hz, split)
                    reach[i] *= high / math.hypot(low, high)
            shares = [REACH * r * a / self.capacity for r, a in zip(reach, asked)]
            total = max(shares[0] + shares[1], 1.0)
            sides = []
            for slot, tone in enumerate(analyser.tones):
                if tone.hz <= 0.0:
                    sides.append((analyser.ranges[slot][0], 0.0, (0.0, 0.0)))
                    continue
                w = tone.play(model, dt)
                per_unit, cap = model.delivered(tone.hz, w, high=slot == 1), model.cap(tone.hz, w)
                amp = shares[slot] / total * cap
                if per_unit > 0.0:                               # (never more than the tone's own level: 1:1 where the Switch reaches it)
                    amp = min(amp, felt_mg(asked[slot] * reach[slot], tone.hz) / per_unit)
                amp *= strengths[1]
                delivered[slot] = felt(amp * per_unit, tone.hz) if amp > 0.0 else 0.0
                sides.append((tone.hz, amp, w))
            (hz_l, a_l, w_l), (hz_h, a_h, w_h) = sides
            left, right = (hz_l, a_l * w_l[0], hz_h, a_h * w_h[0]), (hz_l, a_l * w_l[1], hz_h, a_h * w_h[1])
        rest = math.sqrt(max(target * target - delivered[0] ** 2 - delivered[1] ** 2, 0.0)) if pad is not None else 0.0
        self.last = {'left': left, 'right': right, 'pad': rest * strengths[0], 'target': target, 'level': level, 'unit': felt_mg(gain, REF_HZ),
                     'tones': tuple((t.hz, a) for t, a in zip(analyser.tones, asked)), 'switch': tuple(delivered)}
        return self.last


def plant(drives, dt, switch=None, pad=None, rate=RATE, rise=0.0, fall=0.0):
    """The seat's waveform (mg, a numpy array) the models predict for `drives` [(left, right, strong, weak)], one per `dt` s: each of
    the Switch's tones through its side's transfer (the right's phase against the left's from the model's cosine), each motor a tone
    at its speed and its level there, following its magnitude with `rise` / `fall` s (63 %) where given. For the tests and reports."""
    import numpy as np
    n = int(round(dt * rate))
    out = np.zeros(n * len(drives))
    phases, tau, root2 = {}, 2.0 * math.pi, math.sqrt(2.0)
    motors = [0.0, 0.0]
    t = np.arange(n) / rate
    for i, (left, right, strong, weak) in enumerate(drives):
        block = np.zeros(n)
        if switch is not None:
            for band in (0, 2):
                hz = (left or right or (0.0,) * 4)[band]
                if hz <= 0.0:
                    continue
                gl, gr, cos = switch.gains(hz)
                high = switch.high_gain if band else 1.0
                a = (left[band + 1] if left else 0.0) * gl * high
                b = (right[band + 1] if right else 0.0) * gr * high
                ph = phases.get(band, 0.0)
                block += root2 * (a * np.sin(tau * hz * t + ph) + b * np.sin(tau * hz * t + ph + math.acos(cos)))
                phases[band] = (ph + tau * hz * dt) % tau
        if pad is not None:
            for k, (asked, curve) in enumerate(zip((strong, weak), pad.curves)):
                tc = rise if asked > motors[k] else fall
                motors[k] = asked if tc <= 0.0 else motors[k] + (asked - motors[k]) * (1.0 - math.exp(-dt / tc))
                if not curve or motors[k] < curve[0][0] * 0.98:
                    continue
                hz = _interp(pad.speeds, motors[k]) if k == 0 else pad.weak_hz
                ph = phases.get(('m', k), 0.0)
                block += root2 * ss.curve_response(curve, motors[k]) / pad.gain * np.sin(tau * hz * t + ph)
                phases[('m', k)] = (ph + tau * hz * dt) % tau
        out[i * n:(i + 1) * n] = block
    return out


def reproduction(target, played, rate=RATE, bands=BANDS):
    """[(band, the target's felt level mm/s, the played one's, played / target in dB or None)] of two waveforms in mg, band by band,
    then ('all', ...) over them all: felt levels (each spectral line weighed by `felt`), over the whole length."""
    import numpy as np
    n = min(len(target), len(played))
    hz = np.fft.rfftfreq(n, 1.0 / rate)
    weight = np.array([felt(1.0, f) for f in hz])
    rows = []
    spectra = [np.abs(np.fft.rfft(np.asarray(x[:n], dtype=float))) * math.sqrt(2.0) / n * weight for x in (target, played)]
    for lo, hi in tuple(bands) + ((bands[0][0], bands[-1][1]),):
        keep = (hz >= lo) & (hz < hi)
        a, b = (float(np.sqrt(np.sum(s[keep] ** 2))) for s in spectra)
        rows.append(((lo, hi), a, b, 20.0 * math.log10(b / a) if a > 0.0 and b > 0.0 else None))
    rows[-1] = ('all',) + rows[-1][1:]
    return rows


def pad_model(pad):
    """The PadModel of an open pad (anything with `curves` and `speeds` as seat_shaker_cal gives them); None where it was not
    calibrated. Its `gain` is what the curves are times the seat's mg (a seated calibration's: 10), its `weak_hz` the weak motor's speed."""
    curves, speeds = getattr(pad, 'curves', None), getattr(pad, 'speeds', None)
    if not (curves and curves[0] and speeds):
        return None
    model = PadModel(curves, speeds, getattr(pad, 'weak_hz', None) or 55.0, getattr(pad, 'gain', None) or 1.0)
    return model if model.usable else None


def blend_sides(old, new, x):
    """The Switch's side through a change of system, `x` 0 (the old) to 1 (the new): two systems' tones are not the same
    frequencies, so the old fades out over the first half and the new in over the second."""
    if x <= 0.0:
        return old
    if x >= 1.0:
        return new
    side, k = (old, 1.0 - 2.0 * x) if x < 0.5 else (new, 2.0 * x - 1.0)
    return None if side is None else (side[0], side[1] * k, side[2], side[3] * k)


def blend_magnitudes(old, new, x, starts):
    """A pad's (strong, weak) through a change of system: the magnitudes' mix, a motor under its start at the start where the
    mix is over half of it, else off (it cannot turn slower)."""
    if x <= 0.0:
        return list(old)
    if x >= 1.0:
        return list(new)
    out = []
    for a, b, start in zip(old, new, starts):
        v = a + (b - a) * x
        out.append(v if v >= start else start if v >= 0.5 * start else 0.0)
    return out
