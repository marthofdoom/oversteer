"""The seat shaker's speaker driver: the lower layer of the "Sonic target" controller system (seat_shaker_sonic is the upper one).

It is built like an audio system's output stage. The driver takes ANY target seat waveform, a stream of samples at RATE, and drives
the emitters (a pad's two motors, the Switch controller's two actuators with two tones each) so that the seat reproduces it as
faithfully as the hardware allows. It knows nothing about cars or events: what it is fed is the interface. A real bass shaker
would be another backend of the same interface (feed(samples) per pass).

THE WAVEFORM. Seat acceleration in units of the full scale: a tone of RMS 1 at REF_HZ is the most the source ever asks for. The
sensation follows velocity above seat_shaker.FELT_CORNER_HZ, so the same felt level at f is an RMS of f / REF_HZ (the source
equalises; the driver weighs what it is fed the same way, by a first-order low-pass at the corner). The band is about 20 to
200 Hz; content above is played for its level only (the models hold no phase there).

THE DRIVER IS A SPEAKER SYSTEM: it plays what it is sent. Nothing in it looks at what the content is; the only processing is
what any audio chain has, the same for every input: the crossover network and each emitter's compensation (both fixed when the
driver is built, from the emitters' measured responses alone: `Driver.configuration`), the encoding of a band onto what its
emitter can represent, and a safety ceiling. (Fitting the content's dynamic range into the rig's is the sound source's, each
component on its own, before the mix: seat_shaker_sonic.Dynamics, with `Driver.threshold`.)

THE EMITTERS, each a fixed mechanical description from the calibration or the speaker suite's fit:
  the Switch's two LRAs  `SwitchModel`: the sensitivity of the left and of the right at a frequency (mg per unit of amplitude) and
                         the phase between them; the linear range (the amplitude cap); what it can represent: per actuator a low
                         and a high channel, ONE tone each. Its way of playing at a frequency (both sides, or the stronger alone
                         where the two cancel at the seat) is a property of the frequency (`SwitchModel.sides`).
  the pad's two ERMs     `PadModel`: felt level over magnitude (a motor's speed is its level: it represents a LEVEL, no pitch);
                         the weak motor plays the levels under the strong motor's start.
THE CROSSOVER NETWORK (`Driver._edges`): the Switch's band is where its most is within EDGE_DB of its best; under and over it the
pad's. Butterworth ways (the emitters' phases are not locked to each other, so it is their POWERS that add: -3 dB each at a
point, flat in power), as steep as the Switch's linear range falls outside its band (`Driver._order`). The Switch alone, or a pad alone, plays the whole waveform.
A PASS: the waveform through the crossover; the pad plays the felt level of its ways; the Switch's band is encoded as its two
strongest components (`Analyser`), each a tone at its own frequency, with the band's felt level kept in them, at the amplitude
level / sensitivity up to the linear range (the two channels of an actuator never over its range together, scaled alike). A
tone's amplitude follows in SLEW_S and one let go fades at its own frequency (RELEASE_S): the encoder never steps. The four
amplitudes sent go through two one-poles each (OUT_TAU): nothing moves them in a step. The level
times the rig's most is what is asked (`Driver.volume`: one line, its soft top the safety ceiling only).

SAFETY. The hard rules are enforced on what the driver returns by the output stage it is run in (seat_shaker_process: the
Switch's limits, per-side duty guards and sag watch; the pads' start, kick, weak motor rule, duty guards, load sharing, MAX_ON
and silence on stop). They are the same code for both controller systems and nothing here can go round them. The driver itself
holds a tone to what its MODEL says the actuator plays linearly there (SwitchModel.cap) and two tones of one actuator to its
range together; the controller's stored amplitude limits and AMP_CEILING are not the driver's to know: the output stage holds
each band and each actuator's two bands together to them after the crossfade (seat_shaker_process.limit_side).

`plant` predicts the seat's waveform from a drive with the same models (for the driver's own tests and reports, and for a model
fitted from the speaker suite's record to be checked against a recording); `reproduction` compares two waveforms band by band.
"""
import math

from . import seat_shaker as ss

RATE = ss.RATE                               # Hz of the waveform
REF_HZ = ss.PAD_EVENT_HZ                     # Hz: where full scale is an RMS of 1 (the waveform's unit)
BAND = (20.0, 200.0)                         # Hz: the band reproduced as a waveform; above it level only
SOFT_TOP = 0.8                               # the line holds to this share of full scale, a tanh rounds the rest (a source over its scale never clips hard)
FAST_S = 0.025                               # s: the felt level's time constant (two periods of the band's bottom would be 0.1 s: the low end's level ripples a little instead)
SCAN_S = 0.005                               # s between two looks at the tones (every pass)
WINDOW = 48                                  # samples of the window a NEW tone is looked for in (Hann; short, so that one shows soon: its frequency is then the follower's to correct)
PAD = 512                                    # the spectrum's length (the window padded: lines 2 Hz apart)
TONE_HZ = (41.0, 450.0)                      # Hz: where a tone is looked for (the Switch's bottom, the waveform's top)
TONE_APART = 32.0                            # Hz: a new tone is at least this far from one followed
TONE_MIN = 0.12                              # a new tone counts from this share of the strongest followed (felt level times how well it is reached)
TONE_LOST_S = 0.06                           # s under half of that after which a tone is let go
REPLACE = 1.5                                # with both tones followed, a new one takes the weaker's place where it is this many times it
PULL_NEAR, PULL_NEAR_HZ = 0.1, 3.0           # and the share once the error read is under PULL_NEAR_HZ
SETTLE_S, STEADY_S = 0.04, 0.03              # s a tone is followed before its demodulator narrows; the narrow one's time constant
PULL = 0.5                                   # the share of the frequency error read in one scan that is corrected in it
LOW_ON = (41.0, 48.0)                        # Hz: the Switch's low tone plays from its lowest frequency, in full a little above (below: the pad's)
HIGH_ON = (82.0, 96.0)                       # Hz: its high tone likewise
SLEW_S = 0.002                               # s (63 %): a tone's amplitude follows what is asked of it (the output's smoothing below is what takes the steps out)
OUT_TAU = 0.004                              # s: each of the four amplitudes sent goes through two one-poles of this (critically damped: no overshoot, 50 % in 7 ms)
OUT_RATE = 28.0                              # per s: and moves at most this fast (full scale in 36 ms: no step over 0.14 in a 5 ms pass)
RELEASE_S = 0.015                            # s: a tone that is let go (its place taken, or gone from the waveform) is faded out at its own frequency
EDGE_DB = 10.0                               # dB under an emitter's most where its band ends: the crossover points
ORDERS = (4, 6, 8, 10, 12)                   # the crossover's Butterworth orders to choose from (Driver._order: from where the Switch's linear range ends)
SIDES_SMOOTH = 2                             # steps (a 24th of an octave) either side over which the Switch's way of playing is blended along the frequency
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
        self._sides = None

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

    def best(self, hz):
        """The way of playing that delivers the most at `hz` at its cap: 'both', 'left' or 'right' (where the two sides cancel at
        the seat, the stronger one alone)."""
        scores = {mode: self.delivered(hz, w) * self.cap(hz, w) for mode, w in MODES.items()}
        return max(scores, key=lambda mode: (scores[mode], mode == 'both'))

    def sides(self, hz):
        """(left, right) weights a tone at `hz` is played with: a fixed property of the two actuators (the way that delivers the
        most at each frequency, `best`), blended along the frequency over SIDES_SMOOTH steps so a tone that glides never
        switches. Nothing in it depends on what is played."""
        if self._sides is None:
            grid = [TONE_HZ[0] * 2.0 ** (k / 24.0) for k in range(int(24 * math.log2(700.0 / TONE_HZ[0])) + 1)]
            raw = [MODES[self.best(f)] for f in grid]
            n = SIDES_SMOOTH
            self._sides = [(f, tuple(sum(raw[min(max(i + d, 0), len(raw) - 1)][side] for d in range(-n, n + 1)) / (2 * n + 1) for side in (0, 1)))
                           for i, f in enumerate(grid)]
        rows = self._sides
        if hz <= rows[0][0]:
            return rows[0][1]
        for (f0, w0), (f1, w1) in zip(rows, rows[1:]):
            if hz <= f1:
                x = math.log(hz / f0) / math.log(f1 / f0)
                return (w0[0] + (w1[0] - w0[0]) * x, w0[1] + (w1[1] - w0[1]) * x)
        return rows[-1][1]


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
    """One of the Switch's tones over both sides: the frequency it follows and its demodulator."""

    def __init__(self):
        self.hz, self.phase, self.re, self.im, self.k = 0.0, 0.0, 0.0, 0.0, 0.0
        self.clear()

    def clear(self):
        self.hz = self.re = self.im = 0.0
        self.angle, self.age, self.low = None, 0.0, 0.0      # the demodulator's phase at the last scan; s followed; s under the release level

    def tune(self, hz, rate, amplitude=None):
        """Follow `hz`; `amplitude` (the spectrum's, where the tone is a new one): the demodulator starts from it."""
        self.hz = hz
        # (a new tone is read within a period or two; one followed for SETTLE_S is read over STEADY_S, a narrower band: what else is in the stream, band noise most of all, then hardly moves its level or its frequency)
        self.k = 1.0 - math.exp(-1.0 / (rate * (STEADY_S if amplitude is None and self.age >= SETTLE_S else min(max(1.5 / hz, 0.006), 0.03))))
        if amplitude is not None:
            self.re, self.im = 0.5 * amplitude, 0.0
            self.angle, self.age, self.low = None, 0.0, 0.0

    def level(self):
        """The tone's felt level, in units of full scale."""
        return 2.0 * math.hypot(self.re, self.im) * math.sqrt(0.5) / unit_rms(self.hz) if self.hz > 0.0 else 0.0

    def wave(self, n, rate):
        """The tone's last `n` samples as the demodulator holds it now (what is taken off the window to look for another tone)."""
        import numpy as np
        phase = self.phase - 2.0 * math.pi * self.hz / rate * np.arange(n - 1, -1, -1)
        return 2.0 * (self.re * np.cos(phase) - self.im * np.sin(phase))


class Analyser:
    """What the driver reads of the waveform (the module text, 1): `level` (felt, of full scale) and two `tones`
    (the low tone's, the high tone's). A tone is FOLLOWED, not found again each time: a demodulator at its frequency gives its level
    within a period or two, and the turning of the demodulator's phase from scan to scan is how far the frequency is off, so the
    frequency is corrected to well under 1 Hz without a long window. A NEW tone is looked for in a short window (WINDOW) from which
    the tones followed are taken off first, so one shows within about 15 ms of starting. The rules are the same for whatever is
    fed: the strongest components by felt level, a new one at least TONE_APART from one followed (nearer, the window cannot tell
    them apart, and two tones of one actuator at one frequency cancel), a tone let go once it has been under TONE_MIN of the
    strongest for TONE_LOST_S, a followed one replaced only by one REPLACE times it (no flutter between two alike). Noise is
    not told from tones: of a noise band the two strongest components are followed like any other, wherever they move."""

    def __init__(self, rate=RATE):
        from .seat_shaker_hd import LOW_HZ, HIGH_HZ
        self.rate = rate
        self.ranges = (LOW_HZ, HIGH_HZ)
        self.buf = [0.0] * WINDOW
        self.tones = [_Tone(), _Tone()]
        self._weighting, self._power, self._since, self._clock = Weighting(), 0.0, 0.0, 0.0
        self._unit = felt_weight(0.0)                    # (the filter passes 0 Hz at 1: over its response at REF_HZ)
        self._kp = 1.0 - math.exp(-1.0 / (rate * FAST_S))
        self._window = None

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
            if len(tones) == 2:                                  # (each demodulator reads the stream less the other tone as it is held: no cross-talk between two near tones)
                a, b = tones
                a.phase, b.phase = (a.phase + steps[0]) % tau, (b.phase + steps[1]) % tau
                ca, sa, cb, sb = math.cos(a.phase), math.sin(a.phase), math.cos(b.phase), math.sin(b.phase)
                xa, xb = x - 2.0 * (b.re * cb - b.im * sb), x - 2.0 * (a.re * ca - a.im * sa)
                a.re += (xa * ca - a.re) * a.k
                a.im += (-xa * sa - a.im) * a.k
                b.re += (xb * cb - b.re) * b.k
                b.im += (-xb * sb - b.im) * b.k
                continue
            for t, w in zip(tones, steps):
                t.phase = (t.phase + w) % tau
                t.re += (x * math.cos(t.phase) - t.re) * t.k
                t.im += (-x * math.sin(t.phase) - t.im) * t.k
        self._power = power
        self.buf = (self.buf + list(samples))[-WINDOW:]
        self._since += len(samples) / self.rate
        self._clock += len(samples) / self.rate
        if self._since >= SCAN_S:
            self._follow(self._since)
            self._since = 0.0
            self._find()

    def _ranked(self, tone):
        return tone.level() if tone.hz > 0.0 else 0.0

    def _follow(self, dt):
        """Each tone followed: its frequency corrected by the demodulator's turning, let go where it has faded."""
        top = max(self._ranked(t) for t in self.tones)
        for slot, tone in enumerate(self.tones):
            if tone.hz <= 0.0:
                continue
            angle = math.atan2(tone.im, tone.re)
            if tone.angle is not None and math.hypot(tone.re, tone.im) > 1e-9:
                off = ((angle - tone.angle + math.pi) % (2.0 * math.pi) - math.pi) / (2.0 * math.pi * dt)       # Hz the tone is off the frequency followed
                lo, hi = self.ranges[slot]
                pull = PULL if abs(off) > PULL_NEAR_HZ else PULL_NEAR      # (gently once it is near: the reading itself wobbles a little)
                tone.tune(min(max(tone.hz + pull * off, max(lo, TONE_HZ[0])), min(hi, TONE_HZ[1])), self.rate)
            tone.angle = angle
            tone.age += dt
            tone.low = tone.low + dt if self._ranked(tone) < max(0.004, 0.5 * TONE_MIN * top) else 0.0
            if tone.low >= TONE_LOST_S:
                tone.clear()
        a, b = self.tones
        if a.hz > 0.0 and b.hz > 0.0 and abs(a.hz - b.hz) < 0.5 * TONE_APART:      # (two that ran into one tone)
            (a if self._ranked(a) < self._ranked(b) else b).clear()

    def peak(self):
        """(Hz, amplitude, ranked felt level) of the strongest tone in the window that is not followed yet, or None."""
        import numpy as np
        if self._window is None:
            self._window = np.hanning(WINDOW)
            self._hz = np.fft.rfftfreq(PAD, 1.0 / self.rate)
            self._felt = np.array([1.0 / unit_rms(f) if TONE_HZ[0] <= f <= TONE_HZ[1] else 0.0 for f in self._hz])
        rest = np.asarray(self.buf)
        for tone in self.tones:
            if tone.hz > 0.0:
                rest = rest - tone.wave(WINDOW, self.rate)
        amp = np.abs(np.fft.rfft(rest * self._window, PAD)) * 2.0 / self._window.sum()
        level = amp * math.sqrt(0.5) * self._felt                    # (the components worth a tone: by felt level)
        for hz, apart in [(t.hz, TONE_APART) for t in self.tones if t.hz > 0.0]:
            level = np.where(np.abs(self._hz - hz) < apart, 0.0, level)
        i = int(np.argmax(level))
        for _step in range(16):                                  # (the tone's own crest: the weights lean the weighted one some lines off it)
            if 1 < i < len(amp) - 2 and (amp[i - 1] > amp[i] or amp[i + 1] > amp[i]) and level[i] > 0.0:
                i += 1 if amp[i + 1] > amp[i - 1] else -1
        if not 0 < i < len(amp) - 1 or level[i] <= 0.0:
            return None
        a, b, c = amp[i - 1], amp[i], amp[i + 1]
        if not (b >= a and b >= c):
            return None
        shift = 0.5 * (a - c) / (a - 2.0 * b + c) if a - 2.0 * b + c < 0.0 else 0.0
        return float(self._hz[i] + shift * (self._hz[1] - self._hz[0])), float(b), float(level[i])

    def _find(self):
        """A new tone taken up: in a free tone, else in place of the weaker one followed where it is REPLACE times that one."""
        found = self.peak()
        if found is None:
            return
        hz, amp, ranked = found
        tones = self.tones
        held = [self._ranked(t) for t in tones]
        if ranked < max(0.01, TONE_MIN * max(held)):
            return
        fits = [slot for slot in (0, 1) if self.ranges[slot][0] <= hz <= self.ranges[slot][1]]
        free = [slot for slot in fits if tones[slot].hz <= 0.0]
        if not free and fits == [0] and tones[1].hz <= 0.0 and tones[0].hz >= self.ranges[1][0]:      # (the low tone's place made free: what it follows fits the high tone too)
            tones[0], tones[1] = tones[1], tones[0]
            free = [0]
        if not free:
            slot = min(fits, key=lambda i: held[i]) if fits else None
            if slot is None or ranked < REPLACE * held[slot]:
                return
            free = [slot]
        tones[free[0]].tune(hz, self.rate, amp)


def butterworth(order):
    """The Qs of an even-order Butterworth's 2nd-order sections (its low and high pass at one point: their POWERS add up to the whole)."""
    return tuple(1.0 / (2.0 * math.cos((2 * k - 1) * math.pi / (2 * order))) for k in range(1, order // 2 + 1))


class _Section(ss._Biquad):
    """A 2nd-order low or high pass section with its own Q (order / 2 of them: a Butterworth, `butterworth`)."""

    def __init__(self, hz, rate, high, q):
        self.q = q
        super().__init__(hz, rate, high)

    def tune(self, hz, rate, high):
        k = math.tan(math.pi * hz / rate)
        norm = 1.0 / (1.0 + k / self.q + k * k)
        self.b0 = (1.0 if high else k * k) * norm
        self.b1 = (-2.0 if high else 2.0) * self.b0
        self.b2 = self.b0
        self.a1 = 2.0 * (k * k - 1.0) * norm
        self.a2 = (1.0 - k / self.q + k * k) * norm


class _Way:
    """One way of a crossover: a Butterworth low or high pass of `order` at `hz` on a stream."""

    def __init__(self, hz, rate, high, order=4):
        self.sections = [_Section(hz, rate, high, q) for q in butterworth(order)]

    def __call__(self, x):
        for section in self.sections:
            x = section(x)
        return x


def way_share(hz, corner, high, order=4):
    """The share of a tone at `hz` that a Butterworth way of `order` at `corner` lets through (low and high: powers add to 1)."""
    x = (hz / corner) ** order
    return (x if high else 1.0) / math.sqrt(1.0 + x * x)


class _Level:
    """The felt level of a stream (of full scale): the weighted signal's mean square over FAST_S."""

    def __init__(self, rate):
        self.weigh, self.power, self.k, self.unit = Weighting(), 0.0, 1.0 - math.exp(-1.0 / (rate * FAST_S)), felt_weight(0.0)

    def feed(self, samples):
        weigh, power, k, unit = self.weigh.step, self.power, self.k, self.unit
        for x in samples:
            f = weigh(x) * unit
            power += (f * f - power) * k
        self.power = power


class Driver:
    """The speaker system (the module text). `switch`: a SwitchModel or None (no Switch plays); `pad`: a PadModel or None;
    `feel_mg`: the seat's mg at the feel threshold. Its configuration is fixed when it is built, from the emitters' models
    alone (`configuration`); a pass only plays what it is fed through it."""

    def __init__(self, switch=None, pad=None, feel_mg=ss.FEEL_MG, rate=RATE):
        self.switch, self.pad, self.feel_mg, self.rate = switch, pad if pad is not None and pad.usable else None, feel_mg, rate
        self.analyser = Analyser(rate)
        self.capacity = self._capacity()
        # (a crossover only where both play: a Switch that reaches nothing, or a rig with no range, leaves the whole waveform to the pad)
        self.edges = self._edges() if self.switch is not None and self.pad is not None and self.capacity > 0.0 and self._best() > 0.0 else None
        self.order = self._order() if self.edges else ORDERS[0]
        if self.edges:                                           # the crossover network: under and over the Switch's band the pad's
            lo, hi = self.edges
            n = self.order
            self._ways = (_Way(lo, rate, False, n), _Way(lo, rate, True, n), _Way(hi, rate, False, n), _Way(hi, rate, True, n))
            self._outer = (_Level(rate), _Level(rate))           # the felt level under the band, and over it
        self._whole = _Level(rate)                               # the pad alone: the whole waveform's
        self.last = {}
        self._sent = ([0.0] * 4, [0.0] * 4)                     # the Switch's four amplitudes (left low, left high, right low, right high): the two one-poles' states
        self._sent_hz = [0.0, 0.0]                               # the frequency each channel was sent last
        self._voices = [{'hz': 0.0, 'amp': 0.0, 'w': (0.0, 0.0), 'felt': 0.0, 'from': 0.0} for _ in (0, 1)]      # what each of the Switch's two bands plays now

    @property
    def usable(self):
        return self.capacity > 0.0

    def _capacity(self):
        """The felt level (mm/s) the rig delivers at its most: the pad's strong motor's; with no pad the Switch's best tone's."""
        if self.pad is not None:
            return self.pad.top
        if self.switch is None:
            return 0.0
        return self._best()

    def _best(self):
        """The felt level (mm/s) the Switch delivers at its best frequency in the band."""
        return max(self._reach(TONE_HZ[0] * (BAND[1] / TONE_HZ[0]) ** (i / 32.0)) for i in range(33))

    def _reach(self, hz):
        """The felt level (mm/s) the Switch delivers at `hz` at its most: its linear range there (the amplitude cap through its
        transfer), the low band's edge counted."""
        w = self.switch.sides(hz)
        return felt(self.switch.delivered(hz, w) * self.switch.cap(hz, w), hz) * _ramp(hz, LOW_ON)

    def _edges(self):
        """(low, high) Hz: the Switch's band beside a pad, where its most falls EDGE_DB under its best (searched outward from the
        best over a 24th-octave grid). The crossover points: nothing but the emitters' measured responses sets them."""
        grid = [TONE_HZ[0] * 2.0 ** (k / 24.0) for k in range(int(24 * math.log2(TONE_HZ[1] / TONE_HZ[0])) + 1)]
        reach = [self._reach(f) for f in grid]
        peak = max(range(len(grid)), key=lambda i: reach[i])
        floor = reach[peak] * 10.0 ** (-EDGE_DB / 20.0)
        lo = hi = peak
        while lo > 0 and reach[lo - 1] >= floor:
            lo -= 1
        while hi < len(grid) - 1 and reach[hi + 1] >= floor:
            hi += 1
        return grid[lo], grid[hi]

    def _order(self):
        """The crossover's slope: the lowest Butterworth order (ORDERS) whose ways fall, over the third of an octave outside each
        point, at least as far as the Switch's linear range falls there (`_reach`). Content just past a point is then never asked of
        the Switch in a larger share of its range than at the point: what it cannot play there is the pad's, by the configuration
        alone. Nothing but the emitters' measured responses sets it."""
        lo, hi = self.edges
        falls = []
        for edge, out in ((lo, lo * 2.0 ** (-1.0 / 3.0)), (hi, hi * 2.0 ** (1.0 / 3.0))):
            at, past = self._reach(edge), self._reach(out)
            falls.append(20.0 * math.log10(at / past) if at > 0.0 and past > 0.0 else float('inf'))
        for order in ORDERS:
            way = [20.0 * math.log10(way_share(lo, lo, True, order) / way_share(lo * 2.0 ** (-1.0 / 3.0), lo, True, order)),
                   20.0 * math.log10(way_share(hi, hi, False, order) / way_share(hi * 2.0 ** (1.0 / 3.0), hi, False, order))]
            if all(w >= f for w, f in zip(way, falls)):
                return order
        return ORDERS[-1]

    def shares(self, hz):
        """(the pad's, the Switch's) share of a tone at `hz` through the crossover network (powers add to 1)."""
        if self.edges is None:
            return (1.0, 0.0) if self.pad is not None else (0.0, 1.0)
        lo, hi = self.edges
        n = self.order
        return (math.hypot(way_share(hz, lo, False, n), way_share(hz, lo, True, n) * way_share(hz, hi, True, n)),
                way_share(hz, lo, True, n) * way_share(hz, hi, False, n))

    def configuration(self):
        """The speaker configuration as rows for a report: [{'emitter', 'band', 'crossover', 'represents', 'compensation'}]."""
        rows = []
        if self.pad is not None:
            pad = self.pad
            rows.append({'emitter': "pad, strong motor (ERM)",
                         'band': "all of the band" if self.edges is None else "under {:.0f} Hz and over {:.0f} Hz".format(*self.edges),
                         'crossover': "none" if self.edges is None else "{:.0f} Hz low pass and {:.0f} Hz high pass, Butterworth of order {} ({} dB per octave, -3 dB at the point: powers add)".format(*self.edges, self.order, 6 * self.order),
                         'represents': "the felt level of its band as its speed ({:.0f} to {:.0f} Hz): no pitch".format(pad.speeds[0][1], pad.speeds[-1][1]),
                         'compensation': "the calibration's curve inverted: {:.2f} to {:.2f} mm/s felt over magnitude {:.2f} to {:.2f}".format(
                             pad.strong[0][1], pad.strong[-1][1], pad.strong[0][0], pad.strong[-1][0])})
            if pad.weak:
                rows.append({'emitter': "pad, weak motor (ERM)", 'band': "the pad's band, levels under the strong motor's start", 'crossover': "by level: under {:.2f} mm/s felt (hold {:.2f})".format(
                                 math.sqrt(pad.weak[-1][1] * pad.strong[0][1]), PAD_HOLD),
                             'represents': "the felt level at {:.0f} Hz".format(pad.weak_hz),
                             'compensation': "its curve inverted: {:.2f} to {:.2f} mm/s felt".format(pad.weak[0][1], pad.weak[-1][1])})
        if self.switch is not None and self.pad is not None and self.edges is None:
            rows.append({'emitter': "Switch, two LRAs (left, right)", 'band': "none", 'crossover': "none", 'represents': "nothing: its model reaches nothing in the band, the pad plays it all",
                         'compensation': "none"})
        elif self.switch is not None:
            from .seat_shaker_hd import LOW_HZ, HIGH_HZ
            lo, hi = self.edges or (LOW_ON[0], TONE_HZ[1])
            marks = [f for f in (60.0, 80.0, 100.0, 120.0, 135.0, 150.0, 165.0, 180.0, 200.0, 250.0, 300.0) if lo * 0.9 <= f <= hi * 1.1]
            alone = [f for f in (TONE_HZ[0] * 2.0 ** (k / 24.0) for k in range(96)) if lo <= f <= hi and min(self.switch.sides(f)) < 0.5]
            rows.append({'emitter': "Switch, two LRAs (left, right)", 'band': "{:.0f} to {:.0f} Hz".format(lo, hi),
                         'crossover': "none (it plays alone)" if self.edges is None else "{:.0f} Hz high pass and {:.0f} Hz low pass, Butterworth of order {}".format(lo, hi, self.order),
                         'represents': "the two strongest components of its band as tones (low channel {:.0f}-{:.0f} Hz, high channel {:.0f}-{:.0f} Hz, at least {:.0f} Hz apart), the band's felt level kept".format(
                             LOW_HZ[0], LOW_HZ[1], HIGH_HZ[0], HIGH_HZ[1], 0.5 * TONE_APART),
                         'compensation': "amplitude = level / sensitivity, up to the linear range; mm/s felt per unit of amplitude (linear range as a share of full scale): " + ', '.join(
                             '{:.0f} Hz {:.2f} ({:.2f})'.format(f, felt(self.switch.delivered(f, self.switch.sides(f)), f), self._reach(f) / self.capacity) for f in marks)
                         + ("; both sides at every frequency" if not alone else "; one side alone around {}".format(', '.join('{:.0f}'.format(f) for f in alone[::4]) + ' Hz'))})
        return rows

    @property
    def threshold(self):
        """The feel threshold as a level of the waveform (of full scale): what the sound source (seat_shaker_sonic.Dynamics) brings
        the quietest engine up to. The rig's usable range is from here to 1."""
        return min(felt(self.feel_mg, REF_HZ) / self.capacity, 0.5) if self.capacity > 0.0 else 0.0

    def volume(self, level):
        """The felt level (mm/s) the rig is to deliver for a waveform of felt `level` (of full scale): the level times the rig's most,
        on a line up to SOFT_TOP, a tanh over it. This is only the SAFETY ceiling (a waveform over its scale is rounded, never
        clipped, and nothing is ever asked over the rig's most): fitting the content's range into the rig's is the source's."""
        if level <= 0.0:
            return 0.0
        top = 1.0 - SOFT_TOP
        return self.capacity * (level if level <= SOFT_TOP else SOFT_TOP + top * math.tanh((level - SOFT_TOP) / top))

    def _voice(self, slot, want, dt, rest_hz):
        """What a band of the Switch plays this pass for what is asked of it (`want`: Hz, amplitude, the sides' weights, mg per unit of amplitude):
        (Hz, amplitude, weights, the felt level it delivers). The amplitude follows what is asked in SLEW_S. A tone that is let
        go (none asked, or another one: over half of TONE_APART away) is faded out at its own frequency, in RELEASE_S, before
        another comes in."""
        voice = self._voices[slot]
        hz, amp, w, per_unit = want
        gone = hz <= 0.0 or amp <= 0.0
        if voice['amp'] > 0.004 and (gone or abs(hz - voice['hz']) > 0.5 * TONE_APART):
            if voice['from'] <= 0.0:
                voice['from'] = voice['amp']                     # (the fade is a line from where it was let go)
            voice['amp'] = max(voice['amp'] - voice['from'] * dt / RELEASE_S, 0.0)
            if voice['amp'] > 0.004:
                return voice['hz'], voice['amp'], voice['w'], felt(voice['amp'] * voice['felt'], voice['hz'])
        if gone:
            voice.update(amp=0.0, hz=0.0)
            voice['from'] = 0.0
            return (hz if hz > 0.0 else rest_hz), 0.0, (0.0, 0.0), 0.0
        if voice['hz'] <= 0.0 or abs(hz - voice['hz']) > 0.5 * TONE_APART:
            voice['amp'] = 0.0                                   # (another tone: from nothing; the same one back keeps where it was)
        voice['from'] = 0.0
        voice['amp'] += (amp - voice['amp']) * (1.0 - math.exp(-dt / SLEW_S))
        voice.update(hz=hz, w=w, felt=per_unit)
        return hz, voice['amp'], w, felt(voice['amp'] * voice['felt'], hz)

    def feed(self, samples, split=None, strengths=(1.0, 1.0)):
        """One pass of the waveform (`samples` at the rate) played: {'left', 'right': the Switch's sides ((low Hz, amplitude, high Hz,
        amplitude)) or None, 'pad': the felt level (mm/s) the pads play, 'target': the felt level the rig is to deliver,
        'level': the waveform's (of full scale), 'unit': mg at the seat per unit of the waveform now (1 unit of level times the
        rig's most, less only what the ceiling takes), 'tones': ((Hz, felt mm/s asked), ...) the low channel's and the high
        channel's, 'switch': the felt each is predicted to deliver}. `strengths` (pad, Switch) 0..1 scale each output's part.
        `split` is not used (the crossover is the configuration's, from the emitters' responses)."""
        analyser, pad = self.analyser, self.pad
        model = self.switch if self.edges or pad is None else None          # (beside a pad the Switch plays only through the crossover)
        dt = len(samples) / self.rate
        if self.edges:                                           # the crossover network
            low_way, rest_way, mid_way, high_way = self._ways
            rest = [rest_way(x) for x in samples]
            self._outer[0].feed([low_way(x) for x in samples])
            self._outer[1].feed([high_way(x) for x in rest])
            analyser.feed([mid_way(x) for x in rest])
            outer, inner = self._outer[0].power + self._outer[1].power, analyser.level
        elif model is not None:
            analyser.feed(samples)
            outer, inner = 0.0, analyser.level
        else:
            self._whole.feed(samples)
            outer, inner = self._whole.power, 0.0
        level = math.sqrt(outer + inner * inner)
        target = self.volume(level)
        gain = target / level if level > 0.0 else 0.0            # mm/s per unit of level: the rig's most, less only what the ceiling takes
        asked = [t.level() for t in analyser.tones]
        held = math.hypot(*asked)
        asked = [a * inner / held * gain for a in asked] if held > 0.0 else [0.0, 0.0]      # the band's felt level kept in its tones (two tones are all an actuator plays)
        left = right = None
        delivered = (0.0, 0.0)
        if model is not None and self.capacity > 0.0:
            sides = []
            for slot, (tone, edge) in enumerate(zip(analyser.tones, (LOW_ON, HIGH_ON))):
                want = (tone.hz, 0.0, (0.0, 0.0), 0.0)           # (Hz, amplitude, the sides' weights, mg per unit of amplitude) asked of this channel now
                if tone.hz > 0.0:
                    w = model.sides(tone.hz)
                    per_unit = model.delivered(tone.hz, w, high=slot == 1)                             # the sensitivity there
                    # level / sensitivity, up to the linear range; the channel comes in over its own bottom edge (a fixed fade along the frequency)
                    amp = min(felt_mg(asked[slot], tone.hz) * _ramp(tone.hz, edge) / per_unit, model.cap(tone.hz, w)) if per_unit > 0.0 else 0.0
                    want = (tone.hz, amp * strengths[1], w, per_unit)
                sides.append(self._voice(slot, want, dt, analyser.ranges[slot][0]))
            (hz_l, a_l, w_l, _fl), (hz_h, a_h, w_h, _fh) = sides
            if a_l + a_h > 1.0:                                  # (the two channels of an actuator never over its range together: both scaled alike)
                a_l, a_h = a_l / (a_l + a_h), a_h / (a_l + a_h)
            # the four amplitudes sent, each through two one-poles: whatever moves them (a side's weight along the frequency, a
            # channel's edge, the cap, the rescale over the range, a release) comes out as a ramp, never a step. The one-poles'
            # outputs are convex mixes of what was asked, so an actuator's two channels stay within its range together
            k = 1.0 - math.exp(-dt / OUT_TAU)
            first, sent = self._sent
            goal = (a_l * w_l[0], a_h * w_h[0], a_l * w_l[1], a_h * w_h[1])
            first = [m + (g - m) * k for m, g in zip(first, goal)]
            most = OUT_RATE * dt
            sent = [y + min(max((m - y) * k, -most), most) for y, m in zip(sent, first)]
            sent = [v if v > 1e-5 else 0.0 for v in sent]       # (a tail under any actuator's resolution is silence)
            self._sent = (first, sent)
            hz = self._sent_hz = [f if goal[slot] + goal[slot + 2] > 0.0 or sent[slot] + sent[slot + 2] <= 0.0 else was      # (a channel let go rings out at its own frequency)
                                  for slot, (f, was) in enumerate(zip((hz_l, hz_h), self._sent_hz))]
            left, right = (hz[0], sent[0], hz[1], sent[1]), (hz[0], sent[2], hz[1], sent[3])
            # what each channel is predicted to deliver: read from what is SENT (after the scaling under the range and the smoothing)
            delivered = tuple(felt(model.delivered(f, (sent[slot], sent[slot + 2]), high=slot == 1), f) if f > 0.0 else 0.0 for slot, f in enumerate(hz))
        self.last = {'left': left, 'right': right, 'pad': math.sqrt(outer) * gain * strengths[0] if pad is not None else 0.0, 'target': target, 'level': level,
                     'unit': felt_mg(gain, REF_HZ), 'tones': tuple((t.hz, a) for t, a in zip(analyser.tones, asked)), 'switch': tuple(delivered)}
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


FIT_FILE = 'seat-shaker-sonic-fit.json'       # beside the calibration: the Switch's emitter model fitted from a speaker suite record
FIT_LOCKED = 25.0                            # degrees: the left/right phase repeats within this: the two add as waveforms there (elsewhere in power)


def fit_switch(results):
    """A SwitchModel fit from a speaker suite record's results (seat_shaker_speaker.summarise): {'left', 'right': ((Hz, a person's mg
    per unit of amplitude), ...), 'cos': ((Hz, cos of the left/right phase), ...), 'high': the high tone's level over the low
    tone's at the same frequency, 'rows': how many transfer rows}. Left and right are each side's own level at each frequency (the
    two bands' rows at one frequency as one). The record showed the phase between the sides free-running at most frequencies, so
    there the two add in POWER (cos 0); where the phase repeated within FIT_LOCKED degrees the cosine is what the measured
    'both' level implies against the two alone. ValueError where the record has fewer than two usable rows."""
    rows = {}
    for r in results.get('transfer') or ():
        if r.get('left_person') and r.get('right_person') and r.get('amp'):
            rows.setdefault(round(r['hz']), []).append(r)
    if len(rows) < 2:
        raise ValueError("the record has no transfer rows to fit")
    left, right, cos, ratios = [], [], [], []
    for hz in sorted(rows):
        group = rows[hz]
        f = sum(r['hz'] for r in group) / len(group)
        a, b = (sum(r[k] / r['amp'] for r in group) / len(group) for k in ('left_person', 'right_person'))
        left.append((f, a))
        right.append((f, b))
        locked = [r for r in group if r.get('both_person') and r.get('phase_spread') is not None and r['phase_spread'] <= FIT_LOCKED]
        c = sum((((r['both_person'] / r['amp']) ** 2 - a * a - b * b) / (2.0 * a * b)) for r in locked) / len(locked) if locked else 0.0
        cos.append((f, min(max(c, -1.0), 1.0)))
        by_band = {r['band']: r['left_person'] + r['right_person'] for r in group}
        if len(by_band) == 2 and by_band['low'] > 0.0:
            ratios.append(by_band['high'] / by_band['low'])
    return {'left': left, 'right': right, 'cos': cos, 'high': sorted(ratios)[len(ratios) // 2] if ratios else 1.0, 'rows': len(rows)}


def fit_path():
    import os
    from . import seat_shaker_cal
    return os.path.join(os.path.dirname(seat_shaker_cal.path()), FIT_FILE)


def load_fit(path=None):
    """The stored fit (fit_switch's, written by `--speaker-fit RECORD`), or None where there is none or it does not read."""
    import json
    try:
        with open(path or fit_path()) as f:
            fit = json.load(f)
        ok = all(len(fit[k]) >= 2 and all(len(row) == 2 for row in fit[k]) for k in ('left', 'right', 'cos'))
        return fit if ok else None
    except (OSError, ValueError, KeyError, TypeError):
        return None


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
