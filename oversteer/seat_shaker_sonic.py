"""Sonic target: the seat shaker's second controller system (the first, "Motor driven", is the mixer of seat_shaker_process).

Two layers, like an audio system, with the WAVEFORM as the only thing between them:

  the sound source (here, `Source`)       telemetry -> the waveform a bass shaker under the seat would play, already mastered to
                                          the rig's range (each component compressed on its own: `Dynamics`); knows no controller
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
attack and release (ATTACK_S, RELEASE_S). Each part's level is then compressed on its own (`Dynamics`: one static curve for all,
each part its own detector) and the parts are rendered at their compressed levels and summed: the waveform comes out mastered to
the rig's range, and the driver's ceiling is only a ceiling.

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
GAIN_S = 0.005                               # s between two readings of a part's gain (a line between them)
PARTIALS = ((-3, 0.125), (-2, 0.25), (-1, 0.5), (0, 1.0), (1, 0.4))      # (octaves from the part's frequency, share) before the band's weight
NOISE_BAND = (30.0, 130.0)                   # Hz: the band noise of a slide and of the road
TONE_PARTS = ('engine', 'spin', 'lock', 'abs')
ALIAS = 0.45                                 # of the rate: no partial is rendered at or over this
NOISE_PARTS = ('slide', 'road')


def band_weight(hz, band=BAND):
    """The shaker's band: second-order high-pass at band[0] and low-pass at band[1] (magnitudes)."""
    if hz < 0.5:                                                 # (nothing a seat is shaken at; and a frequency dying away toward 0)
        return 0.0
    lo, hi = (band[0] / hz) ** 2, (hz / band[1]) ** 2
    return 1.0 / math.sqrt((1.0 + lo * lo) * (1.0 + hi * hi))


def partials(hz, least=0.0, most=ALIAS * driver.RATE):
    """[(octaves, share)] of a part at `hz`: PARTIALS at `least` Hz or more and under `most` (nothing is rendered near half the
    rate: it would fold back into the band), each weighed by the band, the shares' power 1 (the part's level is what is in the
    band); [] where nothing of it is."""
    rows = [(k, w * band_weight(hz * 2.0 ** k)) for k, w in PARTIALS if least <= hz * 2.0 ** k < most]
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

    def __init__(self, rate=driver.RATE, seed=0x2545F491, dynamics=None):
        self.rate = rate
        self.dynamics = dynamics                                 # Dynamics, or None: the levels as the telemetry gives them (the source alone)
        self._engine = 0.0                                       # the engine's level before the rev limiter's cut (the quietest engine is followed on it)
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
        self._engine = (parts.get('engine') or 0.0) / LEVEL_FULL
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
            rows = partials(hz[part], self._least if part == 'engine' else 0.0, ALIAS * self.rate) if part in TONE_PARTS else [(0, band_weight(hz[part]))]
            tones.append((part, tau * hz[part] * dt, [(2.0 ** k, w * driver.unit_rms(hz[part] * 2.0 ** k) * root2) for k, w in rows]))
        noises = [part for part in NOISE_PARTS if goal.get(part, (0.0,))[0] > 0.0 or now[part] >= 1e-4]
        dyn = self.dynamics
        if dyn is not None:
            detector = dyn.detector
            da, dr_ = 1.0 - math.exp(-dt / dyn.ATTACK_S), 1.0 - math.exp(-dt / dyn.RELEASE_S)
            chunk = max(int(round(GAIN_S * self.rate)), 1)
        out = []
        for i in range(n):
            for part in ss.PARTS:
                target = goal.get(part, (0.0,))[0]
                now[part] += (target - now[part]) * (ka if target > now[part] else kr)
            if dyn is not None:
                if i % chunk == 0:                               # each part's gain: a line from the last one to what its detector gives now, every GAIN_S
                    start, ahead = dyn.gain, dyn.gains()
                    dyn.gain, span, k = ahead, min(chunk, n - i), 0
                k += 1
                for part in ss.PARTS:
                    v = now[part]
                    detector[part] += (v - detector[part]) * (da if v > detector[part] else dr_)
                level = {part: now[part] * (start[part] + (ahead[part] - start[part]) * k / span) for part in ss.PARTS}
            else:
                level = now
            x = 0.0
            for part, step, rows in tones:
                ph = phase[part] = (phase[part] + step) % (8.0 * tau)
                a = level[part]
                for mult, w in rows:
                    x += a * w * math.sin(mult * ph)
            for part in noises:
                high, low = self._filters[part]
                x += level[part] * self._noise_unit * low(high(self._rand()))
            out.append(x)
        if dyn is not None:
            dyn.follow(self._engine, n * dt)
        return out


class Dynamics:
    """Each component's dynamic range fitted into the rig's usable range, in the source, before the mix (the user's decision,
    2026-12-09: per component, so an event never turns the engine down). A component is one part of the synth: the engine, each
    event kind (spin, lock, abs, slide), the road, the clunk and the surge. It knows no controller: it is given the rig's range
    (`threshold`, the feel threshold as a level of the waveform: seat_shaker_driver.Driver.threshold; `top`, where the driver's
    line ends: its SOFT_TOP).

    ONE static curve for every component, in dB with a soft knee (KNEE_DB): the quietest engine (`quiet`, the engine's own low
    mark, followed down in QUIET_DOWN_S and up in QUIET_UP_S, QUIET at first) arrives at the threshold (the makeup) and full scale
    at the top, so the ratio is the content's range over the rig's, never under 1. Under the knee the gain is the makeup alone: a
    fade goes out to silence as it is.

    Each component has its own detector: its level, followed up in ATTACK_S and down in RELEASE_S; the component's gain is the
    curve over that. The gain multiplies the component's level as it is now, so the component's own shape (a clunk's decay, the
    ABS's pulses, the engine's load) is kept inside the gain's slow movement, and an onset is played at the gain it found before
    it comes down. Nothing is shared: one component's level never moves another's gain."""

    ATTACK_S, RELEASE_S = 0.025, 0.2
    KNEE_DB = 6.0
    QUIET, QUIET_DOWN_S, QUIET_UP_S, GATE = 0.12, 0.5, 30.0, 0.02

    def __init__(self, threshold, top=driver.SOFT_TOP):
        self.threshold, self.top = threshold, top
        self.quiet = self.QUIET
        self.detector = {part: 0.0 for part in ss.PARTS}
        self.gain = {part: self.makeup() for part in ss.PARTS}           # each component's gain now (the last block's end)

    def curve(self, level, quiet=None):
        """The level out for a component's detector `level` (both of full scale), with the content's low mark `quiet`."""
        quiet = self.quiet if quiet is None else quiet
        if level <= 0.0:
            return 0.0
        floor = max(self.threshold, quiet)                               # (content over the threshold already: no makeup)
        span, room = -20.0 * math.log10(quiet), 20.0 * math.log10(max(self.top / floor, 1.0))
        ratio = min(max(span / max(room, 1e-6), 1.0), 20.0) if span > 0.0 else 1.0
        over, knee = 20.0 * math.log10(level / quiet), self.KNEE_DB
        if over >= 0.5 * knee:
            over /= ratio
        elif over > -0.5 * knee:
            over += (1.0 / ratio - 1.0) * (over + 0.5 * knee) ** 2 / (2.0 * knee)
        return floor * 10.0 ** (over / 20.0)

    def makeup(self):
        """The gain under the knee (a component that is quiet or silent)."""
        least = 1e-3 * self.quiet
        return self.curve(least) / least

    def gains(self):
        """{part: gain} from the detectors now."""
        least = 1e-3 * self.quiet
        return {part: self.curve(max(d, least)) / max(d, least) for part, d in self.detector.items()}

    def follow(self, engine, dt):
        """The quietest engine: its level (before the rev limiter's cut, which is the engine's own) followed down soon and up slowly."""
        if engine > self.GATE:
            tc = self.QUIET_DOWN_S if engine < self.quiet else self.QUIET_UP_S * (1.0 if engine < 2.0 * self.quiet else 10.0)
            self.quiet += (engine - self.quiet) * (1.0 - math.exp(-dt / tc))


class System:
    """Sonic target for the process: a Source (its parts compressed to the driver's range) into a Driver. `law`: the Switch's EngineLaw
    (None: no Switch plays); `pad`: the pad's PadModel (None: no pad plays); `fit`: a SwitchModel fit from the speaker suite's record."""

    def __init__(self, law=None, pad=None, feel_mg=ss.FEEL_MG, fit=None):
        self.driver = driver.Driver(driver.SwitchModel(law, fit) if law is not None else None, pad, feel_mg)
        self.source = Source(dynamics=Dynamics(self.driver.threshold))
        self.pad = self.driver.pad
        self.on = {}                                             # pad id -> [strong, weak] playing

    @property
    def usable(self):
        return self.driver.usable

    def step(self, parts, n, split=ss.SPLIT_HZ, strengths=(1.0, 1.0)):
        """One pass of `n` samples: the driver's answer (seat_shaker_driver.Driver.feed)."""
        self.source.update(parts)
        return self.driver.feed(self.source.render(n), split, strengths)

    def magnitudes(self, pid, model=None, scale=1.0):
        """(strong, weak) of the pad `pid` for the last pass (`model`: its own PadModel where it is not the driver's; `scale`: its strength)."""
        return (model or self.pad).drive((self.driver.last.get('pad') or 0.0) * scale, self.on.setdefault(pid, [False, False]))
