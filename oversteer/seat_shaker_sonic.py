"""Sonic target: the seat shaker's second controller system (the first, "Motor driven", is the mixer of seat_shaker_process).

Two layers, like an audio system, with the WAVEFORM as the only thing between them:

  the sound source (here, `Source`)       telemetry -> the waveform a bass shaker under the seat would play; knows no controller
  the compressor (here, `Compressor`)     the waveform's dynamic range fitted into the rig's usable range; knows neither
  the speaker driver (seat_shaker_driver) any waveform -> the emitters, as faithfully as the hardware allows; knows no car

The waveform is seat_shaker_driver's: seat acceleration in units of the full scale, equalised so that equal levels feel equal at
every frequency (unit_rms), at seat_shaker_driver.RATE.

THE SOURCE. From the synth's parts (seat_shaker.Synth: the telemetry's reading, shared with the other system so both play the same
proportions), each part is a level (of the telemetry's full scale, LEVEL_FULL: the engine at full load beside the strongest
event) and a physical frequency:
  engine        its firing order at the true firing frequency (rpm / 60 x cylinders / 2, 1:1), with the orders an octave and more
                under it down to the half crank order, and its second harmonic;
  spin, lock,   the tyre's tread frequency (the slipping surface's speed / the tread pitch), with its sub-harmonics (a tread's
  abs           blocks are not alike) and second harmonic; the synth's fixed frequency where the wheel hardly turns;
  clunk, surge  the driveline's torque step and the surge at their own frequencies, decaying as the synth sizes them;
  slide, road   band noise (30 to 130 Hz: scrub and road texture).
A shaker's band is about 20 to 200 Hz (`band_weight`, second order at both ends). A part's partials are weighed by the band and
the part's level is then what is IN the band: as an engine's firing order leaves the band at high rpm its lower orders carry the
level, by the band's own slope (a crossfade, no order is ever switched). Levels follow the telemetry with a shaker's sluggish
attack and release (ATTACK_S, RELEASE_S).

Per game (docs/telemetry-channels.md), which channel drives each part and its fallback; the reading itself is the synth's:
  engine      every game sends rpm (the pitch) and throttle. Load: FH6 `torque` (else `power` / rpm); ACR, RBR, DiRT the throttle
              through the torque shape learnt from `accel`; WRC G (no accel) from the speed's slope. Range: `max_rpm` and
              `idle_rpm` where sent (DiRT, WRC G, FH6; ACR max_rpm only), else learnt. Cylinders: FH6 sends them, else the default.
  clunk       every game: the gear's change, sized by the driveline shunt in `accel` (the speed's slope where there is no accel).
  spin, lock  ACR `tyre_slip` per wheel; FH6 `slip_ratio` / `combined_slip`; DiRT and WRC G `wheel_speed` against `speed`;
              RBR each tyre's turning from its segment counter against `speed`.
  abs         ACR `abs_active`; elsewhere derived from the brake and the braked wheels' slip oscillating.
  slide       ACR `tyre_slip` with `tyre_fy`; FH6 `slip_angle`; elsewhere the car's own motion (velocity against heading).
  road        `susp` (every game sends it): the travel's rate.

`System` puts a source and a driver together for the process.
"""
import math

from . import seat_shaker as ss
from . import seat_shaker_driver as driver

SYSTEMS = ('motor', 'sonic')                 # the controller systems: 'motor' is "Motor driven" (the default), 'sonic' is "Sonic target"
SYSTEM_FADE_S = 0.4                          # s: the crossfade from one system to the other in a drive
LEVEL_FULL = math.hypot(ss.ENGINE_PEAK, ss.TRACTION_PEAK)       # the telemetry's full scale: the engine at full load beside the strongest event
BAND = driver.BAND
ATTACK_S, RELEASE_S = 0.010, 0.040           # s: a level's rise and fall (on top of the synth's own 2 and 20 ms)
PARTIALS = ((-3, 0.125), (-2, 0.25), (-1, 0.5), (0, 1.0), (1, 0.4))      # (octaves from the part's frequency, share) before the band's weight
NOISE_BAND = (30.0, 130.0)                   # Hz: the band noise of a slide and of the road
TONE_PARTS = ('engine', 'spin', 'lock', 'abs')
BANDS = 1                                    # the compressor's bands (Compressor)
NOISE_PARTS = ('slide', 'road')


def band_weight(hz, band=BAND):
    """The shaker's band: second-order high-pass at band[0] and low-pass at band[1] (magnitudes)."""
    if hz < 0.5:                                                 # (nothing a seat is shaken at; and a frequency dying away toward 0)
        return 0.0
    lo, hi = (band[0] / hz) ** 2, (hz / band[1]) ** 2
    return 1.0 / math.sqrt((1.0 + lo * lo) * (1.0 + hi * hi))


def partials(hz, least=0.0):
    """[(octaves, share)] of a part at `hz`: PARTIALS at `least` Hz or more, each weighed by the band, the shares' power 1 (the
    part's level is what is in the band); [] where nothing of it is."""
    rows = [(k, w * band_weight(hz * 2.0 ** k)) for k, w in PARTIALS if hz * 2.0 ** k >= least]
    norm = math.sqrt(sum(w * w for _k, w in rows))
    return [(k, w / norm) for k, w in rows if w / norm > 0.02] if norm > 1e-3 else []


def levels(parts):
    """{part: (level of full scale, Hz)} of the synth's `parts` now (the source's reading: the module text)."""
    hz = ss.part_frequencies(parts)
    surge = parts.get('surge') or 0.0
    out = {'engine': ((parts.get('engine') or 0.0) * parts.get('limit_gate', 1.0), parts.get('hz_fire') or 0.0),     # (the limiter's cut is the engine's own)
           'clunk': (max((parts.get('thump') or 0.0) - surge, 0.0), ss.CLUNK_HZ), 'surge': (surge, hz['surge'])}
    out.update({part: (parts.get(part) or 0.0, hz[part]) for part in ss.TRACTION_PARTS})
    return {part: (level / LEVEL_FULL, f) for part, (level, f) in out.items()}


class Source:
    """The sound source: update(parts) as the telemetry comes, render(n) the next n samples of the waveform."""

    def __init__(self, rate=driver.RATE, seed=0x2545F491):
        self.rate = rate
        self._goal = {}
        self._now = {part: 0.0 for part in ss.PARTS}
        self._hz = {part: 0.0 for part in ss.PARTS}
        self._phase = {part: 0.0 for part in ss.PARTS}
        self._least = 0.0
        self._noise = seed
        self._filters = {part: (ss._Biquad(NOISE_BAND[0], rate, True), ss._Biquad(NOISE_BAND[1], rate, False)) for part in NOISE_PARTS}
        self._noise_unit = self._measure()

    def _rand(self):
        x = self._noise
        x ^= (x << 13) & 0xFFFFFFFF
        x ^= x >> 17
        x ^= (x << 5) & 0xFFFFFFFF
        self._noise = x
        return x / 2147483648.0 - 1.0

    def _measure(self, n=4000):
        """What the band noise is multiplied by to feel as full scale does (its felt level through the driver's own weighting)."""
        high, low = ss._Biquad(NOISE_BAND[0], self.rate, True), ss._Biquad(NOISE_BAND[1], self.rate, False)
        weigh, total = driver.Weighting().step, 0.0
        for i in range(n):
            y = weigh(low(high(self._rand())))
            total += (y * driver.felt_weight(0.0)) ** 2 if i >= n // 4 else 0.0
        return 1.0 / math.sqrt(total / (n - n // 4))

    def update(self, parts):
        self._goal = levels(parts)
        fire, cylinders = parts.get('hz_fire') or 0.0, parts.get('cylinders') or ss.CYLINDERS_DEFAULT
        self._least = 0.99 * fire / cylinders                    # the half crank order: (rpm / 60) / 2

    def render(self, n):
        dt = 1.0 / self.rate
        ka, kr = 1.0 - math.exp(-dt / ATTACK_S), 1.0 - math.exp(-dt / RELEASE_S)
        tau, root2 = 2.0 * math.pi, math.sqrt(2.0)
        now, hz, phase, goal = self._now, self._hz, self._phase, self._goal
        tones = []
        for part in ss.PARTS:
            level, f = goal.get(part, (0.0, 0.0))
            if f >= 0.5:
                hz[part] = f                                     # (a part that ends rings out at its last frequency)
            if part in NOISE_PARTS or hz[part] < 0.5 or (level <= 0.0 and now[part] < 1e-4):
                continue
            rows = partials(hz[part], self._least if part == 'engine' else 0.0) if part in TONE_PARTS else [(0, band_weight(hz[part]))]
            tones.append((part, tau * hz[part] * dt, [(2.0 ** k, w * driver.unit_rms(hz[part] * 2.0 ** k) * root2) for k, w in rows]))
        noises = [part for part in NOISE_PARTS if goal.get(part, (0.0,))[0] > 0.0 or now[part] >= 1e-4]
        out = []
        for _ in range(n):
            for part in ss.PARTS:
                target = goal.get(part, (0.0,))[0]
                now[part] += (target - now[part]) * (ka if target > now[part] else kr)
            x = 0.0
            for part, step, rows in tones:
                ph = phase[part] = (phase[part] + step) % (8.0 * tau)
                a = now[part]
                for mult, w in rows:
                    x += a * w * math.sin(mult * ph)
            for part in noises:
                high, low = self._filters[part]
                x += now[part] * self._noise_unit * low(high(self._rand()))
            out.append(x)
        return out


class Compressor:
    """The stage between the source and the driver: the waveform's dynamic range fitted into the rig's usable range, as a mastering
    compressor does. It knows neither cars nor controllers: it is given the rig's `threshold` (the feel threshold as a level of the
    waveform, seat_shaker_driver.Driver.threshold; the range is from there to 1) and measures the content itself.

    The detector is the RMS of the felt-weighted waveform (the driver's own weighting), rising in ATTACK_S, slower than an event's
    onset, so a jolt or a lock-up punches through before the gain comes down, and falling in RELEASE_S, so the engine does not
    pump. The curve, in dB: the quietest content played (`quiet`: the detector's low mark, followed down in QUIET_DOWN_S and up in
    QUIET_UP_S, QUIET at first) arrives at the threshold (the makeup gain) and full scale at 1, so the ratio is the content's
    range over the rig's, never under 1; a soft knee of KNEE_DB around the quiet level, and under it the gain is constant (a
    fade goes out to silence, it is not held up). Content already over the threshold is left as it is.

    `bands` 2 splits the waveform at SPLIT_HZ (Linkwitz-Riley, 24 dB per octave: the two add back flat) and compresses each with its own detector
    and low mark: an event below does not then turn down an engine above. One band is the default: process(samples) -> samples."""

    MEAN_S, ATTACK_S, RELEASE_S = 0.008, 0.02, 0.2      # (the mean square's own 8 ms and the attack's 20: about 25 ms to the gain coming down)
    KNEE_DB = 6.0
    QUIET, QUIET_DOWN_S, QUIET_UP_S, GATE = 0.12, 0.5, 30.0, 0.02
    SPLIT_HZ = 100.0

    def __init__(self, threshold, bands=1, rate=driver.RATE):
        self.threshold, self.rate, self.bands = threshold, rate, bands
        self._split = [[ss._Biquad(self.SPLIT_HZ, rate, high) for _ in range(2)] for high in (False, True)]      # Linkwitz-Riley, 4th order: low, high
        self._state = [{'weigh': driver.Weighting(), 'power': 0.0, 'mean': 0.0, 'quiet': self.QUIET, 'gain': None} for _ in range(bands)]
        self.gain = [1.0] * bands                        # each band's gain now (for the reports)

    def curve(self, level, quiet):
        """The level out for a detector `level`, with the content's low mark `quiet` (both of full scale)."""
        if level <= 0.0:
            return 0.0
        floor = max(self.threshold, quiet)               # (content over the threshold already: no makeup, no ratio)
        span = -20.0 * math.log10(quiet)
        ratio = max(span / max(-20.0 * math.log10(floor), 1e-6), 1.0) if span > 0.0 else 1.0
        over, knee = 20.0 * math.log10(level / quiet), self.KNEE_DB
        if over >= 0.5 * knee:
            over /= ratio
        elif over > -0.5 * knee:
            over += (1.0 / ratio - 1.0) * (over + 0.5 * knee) ** 2 / (2.0 * knee)
        return floor * 10.0 ** (over / 20.0)

    def _band(self, state, samples, index):
        dt = 1.0 / self.rate
        ka, kr = 1.0 - math.exp(-dt / self.ATTACK_S), 1.0 - math.exp(-dt / self.RELEASE_S)
        km = 1.0 - math.exp(-dt / self.MEAN_S)
        weigh, power, mean, unit = state['weigh'].step, state['power'], state['mean'], driver.felt_weight(0.0)
        for x in samples:
            f = weigh(x) * unit
            mean += (f * f - mean) * km                    # the mean square first (a rise-and-fall follower on the squares themselves would read a tone's crests)
            now = math.sqrt(mean)
            power += (now - power) * (ka if now > power else kr)      # (the rise and fall are the LEVEL's: a fall of the squares would take twice as long)
        state['power'], state['mean'] = power, mean
        level, span = power, len(samples) * dt
        if level > self.GATE:                             # the content's low mark: down soon, up slowly, and hardly moved by what is far over it (an event is not the quietest content)
            tc = self.QUIET_DOWN_S if level < state['quiet'] else self.QUIET_UP_S * (1.0 if level < 2.0 * state['quiet'] else 10.0)
            state['quiet'] += (level - state['quiet']) * (1.0 - math.exp(-span / tc))
        goal = self.curve(level, state['quiet']) / level if level > 1e-6 else (state['gain'] or 1.0)
        start = state['gain'] if state['gain'] is not None else goal
        state['gain'] = self.gain[index] = goal
        n = len(samples)
        return [x * (start + (goal - start) * (i + 1) / n) for i, x in enumerate(samples)]

    def process(self, samples):
        if self.bands == 1:
            return self._band(self._state[0], samples, 0)
        (l1, l2), (h1, h2) = self._split
        a = self._band(self._state[0], [l2(l1(x)) for x in samples], 0)
        b = self._band(self._state[1], [h2(h1(x)) for x in samples], 1)
        return [x + y for x, y in zip(a, b)]


class System:
    """Sonic target for the process: a Source through a Compressor into a Driver. `law`: the Switch's EngineLaw (None: no Switch plays); `pad`: the
    pad's PadModel (None: no pad plays); `fit`: a SwitchModel fit from the speaker suite's record."""

    def __init__(self, law=None, pad=None, feel_mg=ss.FEEL_MG, fit=None):
        self.source = Source()
        self.driver = driver.Driver(driver.SwitchModel(law, fit) if law is not None else None, pad, feel_mg)
        self.compressor = Compressor(self.driver.threshold, BANDS)
        self.pad = self.driver.pad
        self.on = {}                                             # pad id -> [strong, weak] playing

    @property
    def usable(self):
        return self.driver.usable

    def step(self, parts, n, split=ss.SPLIT_HZ, strengths=(1.0, 1.0)):
        """One pass of `n` samples: the driver's answer (seat_shaker_driver.Driver.feed)."""
        self.source.update(parts)
        return self.driver.feed(self.compressor.process(self.source.render(n)), split, strengths)

    def magnitudes(self, pid, model=None, scale=1.0):
        """(strong, weak) of the pad `pid` for the last pass (`model`: its own PadModel where it is not the driver's; `scale`: its strength)."""
        return (model or self.pad).drive((self.driver.last.get('pad') or 0.0) * scale, self.on.setdefault(pid, [False, False]))
