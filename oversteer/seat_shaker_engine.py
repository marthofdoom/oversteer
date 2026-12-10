"""Seat shaker engine on the Switch controller: its pitch, its felt level, its split between the two actuators, and the torque curve it follows (pure,
no I/O; seat_shaker_hd.HdMapper plays them, seat_shaker.Synth learns the torque curve).

The problem (the seated engine check, 2026-12-09): the pad plays the engine from idle to about 4900 rpm at 18 to 29 mg; the Switch takes over at the
137 Hz crossover with the engine at its true firing frequency (140 to 270 Hz), where its actuators are weak (9 to 37 mg, one tone at 186 Hz 130 mg) and
the sensation, which follows velocity a / (2 pi f) above 16 Hz, is 5 to 10 times weaker than the pad's. So the Switch plays the engine as a tone of its
own, in the band where its actuators work, at the level that FEELS like the engine does elsewhere.

Pitch (EngineLaw.played_hz): the engine's rpm must read true, so the played tone is the engine's own order at its own frequency (1:1 in log frequency) wherever the
band allows: in [lo x 1.1, hi / 1.1] the identity, outside it exponential knees (slope 1 at the joins): the upper lands the redline exactly on hi, the lower the idle on
lo; monotonic and continuous in rpm, within [lo, hi]. Which order is played is chosen ONCE per car (engine_order): the true firing order where its redline frequency fits
under hi x ORDER_FIT, else the highest real sub-order (k / 2 per revolution) that does, so the pitch stays exactly proportional to rpm over the identity region (the half
order for a V8, 2 for a V6 at 7000 rpm, 1.5 for a four at 8500). The band is TARGET_BAND (127 to 195 Hz: about 1.5 times the pitch) cut at the highest frequency, from the
response's best, where the right actuator alone, at its amplitude ceiling, still reaches BAND_REACH of BAND_FELT (the felt level the engine has at full load) times the
Switch's crossover share at that frequency (reach_band): the top of it is where the engine is the Switch's whole. Where 1:1 puts low and mid rpm on the weak 127 to 140 Hz
region the Switch cannot deliver its crossover share: its share follows its reach (EngineLaw.reach, HdMapper.switch_share) and the pad keeps the rest, so the total felt level
stays on target. The response is the seated sweep's, with the rows over the phone's Nyquist that continue the true-frequency ones (seat_shaker_cal.hd_responses); where
the data cannot support the top the band stops at the last supported frequency (engine_law says so).
Felt level (EngineLaw.amplitude): the engine's intended level x (the synth's engine part: idle floor, rpm share and load, the load being the throttle
times the torque curve) is the same vibration on every output: 1 + slope x feel thresholds (the rig's line, seat_shaker.feel_curve below its knee) as the pad
plays it at about PAD_EVENT_HZ, in felt units (velocity): a tone at f needs f / PAD_EVENT_HZ times the acceleration (seat_shaker.felt_ratio). The amplitude
is that many mg over the seated response at f (mg per unit of amplitude, from the sweep), soft-capped at the actuator's limit (the line up to SOFT_KNEE
of it, then a tanh that arrives at the limit): where the band cannot reach the target it is capped and counted, nothing else is changed.
Channels (docs/telemetry-channels.md): the engine's rpm, max_rpm / idle_rpm (ACR, FH6 send max_rpm, FH6 and DiRT idle_rpm; RBR neither: learnt, as the synth
does), throttle and torque (FH6 only) drive it; the synth's own fallbacks stand where a game lacks one.

Split: the engine plays on the LOW channel of both actuators (the same tone), at the amplitude that gives the felt level (both: each actuator at that amplitude; the right
alone where it gives more). An event plays on the HIGH channel of each actuator (a free channel: the engine never hops channels and nothing is gated: an onset is
immediate): the left at min(E / gL, cap), E the felt level the old chain gave (both actuators at the event's amplitude) and gL the left's response; the right the rest,
sqrt(E^2 - (gL aL)^2) / gR (powers add). Per actuator the low and high amplitudes together stay under AMP_CEILING (no two-tone stroke data exists): the engine yields
what the event's smoothed peak takes (PeakFollower: instant attack, EVENT_RELEASE_S release), the left's engine first. Everything is continuous in the event's strength.
"""
import functools
import math

from . import seat_shaker as ss

TARGET_BAND = (127.0, 230.0)     # Hz: the band the engine is played in where the actuators allow it (a choice: 1.5 x from low to high, over the 113 Hz where the seat starts to feel the tone)
BAND_FELT = 1.1                  # mm/s: the engine's felt level at full load (docs/seat-shaker.md, the engine sweep) the right actuator alone must reach, times the Switch's share
BAND_REACH = 0.9                 # the share of that it must reach for a frequency to be in the band
ENGINE_SHARE = 0.5               # the most of the Switch's capacity at its played pitch the engine uses (the amplitude a side plays it at: the actuator's ceiling x this), so an event always has room above it (the seated replay,
                                 # 2026-12-09: the engine alone came through; the user accepts a bit less engine for the balance); the engine's whole range is compressed into it by a logarithm (`compress`: a slope of 1 at
                                 # silence, the engine at full load arriving at the share), so load and throttle keep showing; it is not clipped
BOTH_BIAS = 1.1                  # a side alone is played over both only where it feels this much more (no flapping where the two are close)
MODE_HOLD = 0.8                  # the way of playing now is kept until another feels 1/MODE_HOLD (25 %) more than it: BOTH_BIAS to take a side, this to leave it, so a pitch gliding over the boundary does not flap
BAND_STEPS = 200                 # the frequencies checked along the band (log spaced)
BAND_MIN_RATIO = 1.1             # a band narrower than this (hi / lo) is no band: the engine keeps its true pitch there
KNEE = 1.1                       # the identity region is [lo x KNEE, hi / KNEE]; the knees' compression is spent in the KNEE beyond each end
PITCH_RISE = 1.4                 # the Switch's played pitch must rise at least this over its working range (the redline of the chosen order reaches this x the band's low end)
ORDER_GAIN = 0.10                # a lower engine order is taken only when it plays this much more of the rpm range 1:1 than the firing order (the highest within it of the best)
EVENT_ATTACK_S = 0.015          # s over which the engine gives way to an event's strength (the event itself plays at once)
EVENT_RELEASE_S = 0.05           # s over which the engine takes back the room an event leaves (the yield's release; its attack is EVENT_ATTACK_S)
SOFT_KNEE = 0.8                  # the share of an actuator's limit up to which an amplitude is played as asked; above it a tanh arrives at the limit
HD_SIDE_DUTY = 0.5               # the mean square amplitude of one actuator over DutyGuard.TAU from which its guard holds it (no published figure for these
                                 # actuators: the vibration motors' 50 % duty rule, seat_shaker.DutyGuard)


def loglog(table, hz):
    """The value of `table` ((Hz, value), ... rising, both positive) at `hz`: straight lines in log-log, held at the ends."""
    if hz <= table[0][0]:
        return table[0][1]
    for (f0, v0), (f1, v1) in zip(table, table[1:]):
        if hz <= f1:
            return math.exp(math.log(v0) + (math.log(v1) - math.log(v0)) * math.log(hz / f0) / math.log(f1 / f0))
    return table[-1][1]


def soft_cap(amplitude, limit, knee=SOFT_KNEE):
    """`amplitude` as played under `limit`: as asked up to knee x limit, then limit x (knee + (1 - knee) tanh((a / limit - knee) / (1 - knee))): continuous
    in value and slope at the knee, monotonic, arriving at the limit. (amplitude played, whether it is held)."""
    if limit <= 0.0:
        return 0.0, amplitude > 0.0
    u = amplitude / limit
    if u <= knee:
        return amplitude, False
    return limit * (knee + (1.0 - knee) * math.tanh((u - knee) / (1.0 - knee))), True


@functools.lru_cache(maxsize=4096)
def _log_scale(cap, full):
    """b where b ln(1 + full / b) = cap (it rises from 0 at b -> 0 to full at b -> inf: bisect)."""
    lo, hi = 1e-6 * cap, 1e6 * cap
    for _ in range(60):
        b = math.sqrt(lo * hi)
        if b * math.log1p(full / b) < cap:
            lo = b
        else:
            hi = b
    return b


def compress(x, cap, full):
    """`x` (the engine's felt mg) compressed so that `full` (its level at full load) arrives at `cap`: cap x ln(1 + x / b) / ln(1 + full / b), b where the slope at 0 is 1 (b ln(1 + full / b) = cap): the
    engine as asked where it stays under the cap, a logarithm over it, so each step of load keeps showing instead of being flat at the cap. (felt played, whether `x` is over the cap.)"""
    if cap <= 0.0:
        return 0.0, x > 0.0
    if full <= cap:
        return min(x, cap), x > cap
    b = _log_scale(round(cap, 5), round(full, 5))
    return min(cap * math.log1p(x / b) / math.log1p(full / b), cap), x > cap       # (never over the share: above the full load there is nothing more to show)


def engine_pos(hz, hz_idle, hz_top):
    """Where the firing frequency `hz` is between the idle's and the redline's, 0..1, by the logarithm (equal pitch ratios are equal steps)."""
    if not (hz > 0.0 and hz_idle > 0.0 and hz_top > hz_idle * 1.05):
        return 0.0
    return min(max(math.log(hz / hz_idle) / math.log(hz_top / hz_idle), 0.0), 1.0)


def reach_ratio(response, cap, hz, felt=BAND_FELT, reach=BAND_REACH):
    """How much of the engine's felt level `felt` (mm/s at the body) the actuator reaches at `hz` at its ceiling (`response` ((Hz, mg per unit of amplitude), rising) x `cap(Hz)`),
    over `reach` of it: 1 where it does, less where it falls short."""
    return min(ss.seat_felt(loglog(response, hz) * cap(hz), hz) / (reach * felt), 1.0)


def reach_band(response, cap, split, target=TARGET_BAND):
    """(lo, hi) Hz of the Switch's engine band from a seated `response` of the right actuator and `cap(Hz)` (the most amplitude played there): lo the target's low end (or the
    response's), hi the end of the run of frequencies, upward from where the actuator reaches the most, in which its reach (reach_ratio) is at least the Switch's crossover share
    there (lr_weights at that frequency, the pad's `split`): the engine is the Switch's whole at the top of the band and it must deliver it there. Under it the Switch's share
    follows its reach (HdMapper.switch_share) and the pad keeps the rest. None where there is no band of BAND_MIN_RATIO."""
    if not response or len(response) < 2:
        return None
    lo = max(target[0], response[0][0])
    top = min(target[1], response[-1][0])
    if top < lo * BAND_MIN_RATIO:
        return None
    grid = [lo * (top / lo) ** (i / BAND_STEPS) for i in range(BAND_STEPS + 1)]
    ratio = [reach_ratio(response, cap, hz) for hz in grid]
    best = max(range(len(grid)), key=lambda i: ratio[i])
    if ratio[best] < 0.2:
        return None
    hi = best
    while hi < len(grid) - 1 and ratio[hi + 1] >= ss.lr_weights(grid[hi + 1], split)[1]:
        hi += 1
    return (lo, grid[hi]) if grid[hi] / lo >= BAND_MIN_RATIO else None


def identity_span(order, hz_idle, hz_top, lo, hi, pad=True, knee=KNEE):
    """The share of the rpm range (idle to redline, the firing frequencies `hz_idle`..`hz_top` of the true engine; rpm is proportional) the engine order `order` plays 1:1
    across pad and Switch together: where the order's own frequency is under hi / knee (the Switch's identity region ends there), and, with a pad (it plays the order's true
    pitch wherever the crossover gives it the content, never clamped), from the bottom; without one over lo x knee too. Uniform in rpm: the law levels the engine to one felt
    level at every rpm, so a felt weight would be the same everywhere."""
    if not (hz_top > hz_idle > 0.0 and order > 0.0):
        return 0.0
    f0 = hz_idle if pad else max(hz_idle, lo * knee / order)
    f1 = min(hz_top, hi / knee / order)
    return max(f1 - f0, 0.0) / (hz_top - hz_idle)


def switch_span(order, hz_idle, hz_top, lo, hi, knee=KNEE):
    """The share of the rpm range (uniform in rpm) over which the Switch plays the engine order `order` 1:1: the order's own frequency inside the identity region [lo x knee, hi / knee]
    (the pad plays what is under it, true; where the Switch's tone is clamped at `lo` its pitch does not read, so that is not counted)."""
    if not (hz_top > hz_idle > 0.0 and order > 0.0):
        return 0.0
    f0 = max(hz_idle, lo * knee / order)
    f1 = min(hz_top, hi / knee / order)
    return max(f1 - f0, 0.0) / (hz_top - hz_idle)


def engine_order(cylinders, hz_idle, hz_top, lo, hi, pad=True, gain=ORDER_GAIN, rise=PITCH_RISE):
    """The multiplier on the firing frequency of the engine order played by BOTH actuators (chosen once per car): among the real orders (k / 2 per revolution, k = cylinders down to 1, so
    k / cylinders) the ones whose redline reaches `rise` x the band's low end (the Switch's tone then rises that much over its working range: a lower order puts the whole range under the band,
    where the tone sits flat at `lo` and the revs do not read), the highest whose 1:1 span in the band (switch_span) is within `gain` of the best. 1 where no range is known or none reaches."""
    if not (hz_top > hz_idle > 0.0 and cylinders >= 1):
        return 1.0
    orders = [k / cylinders for k in range(int(cylinders), 0, -1)]
    reaching = [o for o in orders if o * hz_top >= rise * lo and min(hi, o * hz_top) >= rise * lo]
    if not reaching:
        return 1.0
    spans = {o: switch_span(o, hz_idle, hz_top, lo, hi) for o in reaching}
    best = max(spans.values())
    return next(o for o in reaching if spans[o] >= best - gain)


def _knee_scale(span, drop):
    """T of the knee y = T (1 - exp(-x / T)) that has dropped `drop` (log units) at x = `span`: g(T) = drop. None where span <= drop (no knee needed)."""
    if span <= drop * 1.0001:
        return None
    lo, hi = 1e-6, 1e6
    for _ in range(80):
        mid = math.sqrt(lo * hi)
        if mid * (1.0 - math.exp(-span / mid)) < drop:
            lo = mid
        else:
            hi = mid
    return math.sqrt(lo * hi)


def pitch_law(hz, hz_idle, hz_top, lo, hi, knee=KNEE):
    """The tone played for the (order-scaled) frequency `hz` of an engine from `hz_idle` to `hz_top`: the identity in [lo x knee, hi / knee], an exponential knee with slope 1
    at each join above and below, the upper landing `hz_top` on `hi`, the lower `hz_idle` on `lo`; held within [lo, hi]. Monotonic in `hz`."""
    if not hz > 0.0:
        return lo
    a, b, u = math.log(lo * knee), math.log(hi / knee), math.log(hz)
    if a <= u <= b:
        return hz
    if u > b:
        t = _knee_scale(math.log(hz_top) - b, math.log(hi) - b) if hz_top > hi else None
        y = u if t is None else b + t * (1.0 - math.exp(-(u - b) / t))
        return min(math.exp(y), hi)
    t = _knee_scale(a - math.log(hz_idle), a - math.log(lo)) if 0.0 < hz_idle < lo else None
    y = u if t is None else a - t * (1.0 - math.exp(-(a - u) / t))
    return max(math.exp(y), lo)


class EngineLaw:
    """The Switch's engine: pitch and amplitude for a firing frequency and an intended level, from the seated response.
    `responses` {'both', 'right', 'left': ((Hz, mg per unit of amplitude), ...)} (seat_shaker_cal.hd_responses; 'both' is needed); `limits` {mode: clean_limits
    tuple} the amplitude limits of each way of playing (seat_shaker_cal.hd_limits(item) for 'both' and `side=` for the others); `feel_mg` the seat's mg at one feel
    threshold (seat_shaker_cal.hd_feel_mg); `slope` the rig's line (seat_shaker.feel_slope; None: this controller's own, from its strongest response); `split` the pad/Switch
    crossover (Hz) the band and the pitch's onset are laid out for (set_split follows it)."""

    def __init__(self, responses, limits=None, feel_mg=ss.FEEL_MG, slope=None, split=ss.SPLIT_HZ):
        from .seat_shaker_hd import AMP_CEILING, amp_limit
        self.responses = {mode: tuple(rows) for mode, rows in (responses or {}).items() if rows and len(rows) >= 2}
        self.limits = {mode: tuple(rows or ()) for mode, rows in (limits or {}).items()}
        self.feel_mg = feel_mg
        self._amp_limit, self._ceiling = amp_limit, AMP_CEILING
        self.split = split
        self.band = self._band()
        self._order = {}                                      # car key -> the engine order chosen for it (kept)
        best = max((gain * self.cap('both', hz) for hz, gain in self.responses.get('both', ())), default=0.0) / feel_mg
        self.own_slope = ss.feel_slope(best)                 # this controller's own line (its strongest response at its ceiling)
        self.slope = slope or self.own_slope
        self.held = self.passes = 0                          # engine passes and those where the band could not reach the level asked (soft-capped)
        self.limit_hz = self.responses['both'][-1][0] if 'both' in self.responses else None

    def _best_table(self):
        """The strongest way of playing's response ((Hz, mg at the body at the cap), rising) over every frequency any mode was measured at (mode_at at each)."""
        hzs = sorted({hz for rows in self.responses.values() for hz, _g in rows})
        return tuple((hz, self.best_gain(hz)) for hz in hzs) if 'both' in self.responses else ()

    def _band(self):
        table = self._best_table()
        return reach_band(table, lambda hz: 1.0, self.split) if len(table) >= 2 else None

    def set_split(self, split):
        """Follow the pad/Switch crossover (it glides): the band and the onset are laid out again once it has moved by 2 %."""
        if split and abs(split / self.split - 1.0) > 0.02:
            self.split = split
            self.band = self._band() or self.band

    def reach(self, hz):
        """How far the strongest way of playing (mode_at), at its ceiling, reaches the engine's felt level at the tone `hz`, 0..1 (reach_ratio): the Switch's share of the engine cannot be
        more than this where a pad can carry the rest. The engine is played at ENGINE_SHARE of that at most, so the pad carries what is above the share."""
        return min(ss.seat_felt(self.best_gain(hz), hz) * (ENGINE_SHARE or 1.0) / (BAND_REACH * BAND_FELT), 1.0)

    @property
    def usable(self):
        return self.band is not None and self.slope is not None

    def cap(self, mode, hz):
        """The most amplitude played at `hz` in `mode`: its stored limit or AMP_CEILING."""
        return min(self._amp_limit(self.limits.get(mode) or self.limits.get('both') or (), hz), self._ceiling)

    def gain(self, mode, hz):
        """mg at the body per unit of amplitude of `mode` at `hz` (the 'both' response where this mode has none)."""
        return loglog(self.responses.get(mode) or self.responses['both'], hz)

    def played_hz(self, hz, hz_idle, hz_top):
        """The tone the Switch plays for the played engine frequency `hz` (the synth's: the chosen order's, for both outputs) of an engine from `hz_idle` to `hz_top` (see the
        module text): the frequency itself where it is in the band, the knees' compression outside (it only affects the Switch's share: the pad plays `hz` as it is)."""
        lo, hi = self.band
        if not (hz_idle > 0.0 and hz_top > hz_idle * 1.05):
            return min(max(hz, lo), hi)
        return pitch_law(hz, hz_idle, hz_top, lo, hi)

    def order_for(self, cylinders, hz_idle, hz_top, key=None, pad=True, log=None):
        """The engine order to play (engine_order) from the true firing range, chosen once per `key` (the car) and kept; logged once (`log`) with the span it plays 1:1."""
        if key not in self._order:
            lo, hi = self.band
            order = engine_order(cylinders, hz_idle, hz_top, lo, hi, pad)
            self._order[key] = order
            if len(self._order) > 64:
                self._order.pop(next(iter(self._order)))
            if log is not None:
                log.info("Seat shaker: engine order %.3g x the firing order (%.3g per revolution) for this car (%d cylinders, %.0f to %.0f Hz firing), %.0f %% of its rpm range played "
                         "1:1 by the Switch (the firing order alone: %.0f %%), its tone rising %.2g x over the working range", order, order * cylinders / 2.0, cylinders, hz_idle, hz_top,
                         100.0 * switch_span(order, hz_idle, hz_top, lo, hi), 100.0 * switch_span(1.0, hz_idle, hz_top, lo, hi),
                         pitch_law(order * hz_top, order * hz_idle, order * hz_top, lo, hi) / pitch_law(max(order * hz_idle, lo), order * hz_idle, order * hz_top, lo, hi))
        return self._order[key]

    def mode_at(self, hz, current=None):
        """Which way of playing gives the most felt level at `hz` for the same per-actuator amplitude: 'both' (on both actuators), 'right' or 'left' alone. (The sweep's 'both' reading is each
        actuator at that amplitude together: where it is under either one alone, the two partly cancel, as the seated sweep measured at 113 to 144 Hz, left 53 mg, both 36 at 126 Hz.) 'both' keeps
        a tie, and a side alone must beat it by BOTH_BIAS. `current`: the way now, kept until another beats it by 1 / MODE_HOLD (hysteresis: the caller crossfades the change)."""
        scores = {name: self.gain(name, hz) * self.cap(name, hz) for name in ('both', 'left', 'right') if name in self.responses}
        both = scores.get('both', 0.0)
        sides = {n: v for n, v in scores.items() if n != 'both'}
        side = max(sides, key=sides.get, default=None)
        if current == 'both':                                                   # leaving 'both' takes a side that beats it by BOTH_BIAS / MODE_HOLD
            return side if side is not None and sides[side] > both * BOTH_BIAS / MODE_HOLD else 'both'
        if current in sides and sides[current] > both * BOTH_BIAS * MODE_HOLD and all(sides[current] >= v * MODE_HOLD for v in sides.values()):
            return current                                                      # a side stays while it still beats 'both' by about BOTH_BIAS (less MODE_HOLD) and no other side beats it by 1 / MODE_HOLD
        return side if side is not None and sides[side] > both * BOTH_BIAS else 'both'

    def best_gain(self, hz):
        """mg per unit of amplitude (at the cap) of the strongest way of playing at `hz` (mode_at)."""
        return max(self.gain(m, hz) * self.cap(m, hz) for m in ('both', 'right', 'left') if m in self.responses)

    def wanted_mg(self, level, hz, floor=1.0):
        """mg at the body for the intended level `level` (the engine's units): (floor + slope x level) thresholds as the pad plays it at PAD_EVENT_HZ, in felt units
        at `hz` (felt_ratio). `floor`: the threshold's share (1, less where this output carries a minor share of the part)."""
        return self.feel_mg * (floor + self.slope * level) * ss.felt_ratio(ss.PAD_EVENT_HZ, hz)

    def amplitude(self, mode, hz, mg, full=None):
        """(the per-actuator amplitude that delivers `mg` at the body at `hz` in `mode`, the engine's range compressed (compress) so that `full` (the mg of its level at full load) arrives at
        ENGINE_SHARE of the actuator's capacity there, the load below it still showing; whether `mg` is over that share). Without `full` (or no share) the line up to SOFT_KNEE of the limit, then a tanh."""
        if mg <= 0.0:
            return 0.0, False
        if ENGINE_SHARE and full:
            gain = self.gain(mode, hz)
            felt, held = compress(mg, gain * self.cap(mode, hz) * ENGINE_SHARE, full)
            return felt / gain, held
        return soft_cap(mg / self.gain(mode, hz), self.cap(mode, hz))


class PeakFollower:
    """A level followed with an attack of EVENT_ATTACK_S and a release of EVENT_RELEASE_S: `step(now, x)` returns the level moved toward x (a rise by the attack's first-order
    step, a fall by the release's). The room an event takes from the engine follows its peak, not its pulses (a pulse off between two on would otherwise give the room back and take it
    again), and the engine gives way over a few ms, not in one packet. `attack` 0: instant."""

    def __init__(self, release=EVENT_RELEASE_S, attack=EVENT_ATTACK_S):
        self.release, self.attack, self.value, self._last = release, attack, 0.0, None

    def step(self, now, x):
        dt = 0.0 if self._last is None else min(max(now - self._last, 0.0), 0.1)
        self._last = now
        if x > self.value:
            self.value = x if self.attack <= 0.0 else self.value + (x - self.value) * (1.0 - math.exp(-dt / self.attack))
        else:
            self.value = max(x, self.value * math.exp(-dt / self.release)) if self.release > 0.0 else x
        return self.value


# -- the torque curve --

ACCEL_LEARN = False              # whether the torque curve is learnt from the acceleration (ACR, RBR). Off: it was no better than the generic shape on the FH6 captures (rms 0.165 either way over
                                 # 11 cars, docs/seat-shaker.md), so it ships disabled until it beats it; the code and its tests stay
TORQUE_BIN = 250.0               # rpm per bin of a learnt curve
TORQUE_FULL = 0.9                # throttle from which a sample is the full-load torque
POWER_STEP = 1.25                # a rated power this much over the curve's is another engine (an engine swap): a new curve
ACCEL_MIN_SPEED = 4.0            # m/s under which a sample is not read for the shape (the force is not the engine's)
ACCEL_QUIET_S = 0.4              # s of no gear change (nor clutch) either side of a sample read for the shape (the signal is read after it: ACCEL_LAG_S)
ACCEL_LAG_S = 0.4                # s a sample waits before it is used, for a gear change that follows it
ACCEL_RATE = 20.0                # Hz of the samples kept
ACCEL_LAMBDA = 10.0              # the penalty on the learnt curve's departure from the generic shape and its roughness, per sample per bin (ridge)
ACCEL_BINS = 40                  # bins of a learnt curve (TORQUE_BIN each: up to 10000 rpm; a sample over it is not read)
ACCEL_MIN_BINS = 8               # bins both halves must have for the two to be compared
ACCEL_MIN_COUNT = 15             # samples a bin must have in each half
ACCEL_AGREE = 0.10               # rms of the two halves' difference (shapes at their maxima) under which the learnt shape is used
RATIO_FADE = 1000.0              # rpm over which a learnt shape's ratio to the generic one returns to 1 beyond the bins that were driven
ACCEL_SOLVE_S = 5.0              # s between solutions
ACCEL_BLOCK_S = 20.0             # s per block: the samples go to half A and half B in turn


def generic_shape(rpm, idle, top):
    """The torque curve's shape where nothing better is known: 0.55 at the ends rising to 1 in the middle of the range (the synth's own, 0.8 where no top is known)."""
    if not top:
        return 0.8
    return 0.55 + 0.45 * math.sin(math.pi * min(max((rpm - idle) / max(top - idle, 1.0), 0.0), 1.0))


def _cholesky_solve(a, b):
    """x of a x = b for a symmetric positive definite matrix (lists); None where it is not."""
    n = len(b)
    low = [[0.0] * n for _ in range(n)]
    for i in range(n):
        for j in range(i + 1):
            s = a[i][j] - sum(low[i][k] * low[j][k] for k in range(j))
            if i == j:
                if s <= 1e-12:
                    return None
                low[i][i] = math.sqrt(s)
            else:
                low[i][j] = s / low[j][j]
    y = [0.0] * n
    for i in range(n):
        y[i] = (b[i] - sum(low[i][k] * y[k] for k in range(i))) / low[i][i]
    x = [0.0] * n
    for i in reversed(range(n)):
        x[i] = (y[i] - sum(low[k][i] * x[k] for k in range(i + 1, n))) / low[i][i]
    return x


class _Accel:
    """The engine's torque by rpm from the car's own acceleration (ACR and RBR send no torque: docs/telemetry-channels.md), one half of ACCEL's two. With the engine's
    angular speed w, the speed v, the longitudinal acceleration a and the driveline's ratio g (w r / v = g: the gear's and the wheel's, never needed):
    a v / w = T eta / m - (d0 + d2 v^2) v / w with the drag d (per mass). So the sample's y = a v / w is the torque (a constant times) less a drag whose terms
    are fitted with it: y = s G(rpm) + u(rpm) - d0 v / w - d2 v^3 / w by ridge least squares, G the generic shape (what an unseen bin keeps), u the learnt departure
    (penalised by its size and its roughness), d0, d2 >= 0. Streaming: the normal equations are summed (a sample touches two bins and two drag terms)."""

    def __init__(self, bins):
        self.n = 1 + bins + 2
        self.bins = bins
        self.ata = [[0.0] * self.n for _ in range(self.n)]
        self.aty = [0.0] * self.n
        self.count = [0] * bins
        self.samples = 0

    def add(self, g, rpm, v, ax, base):
        w = rpm * math.pi / 30.0
        y = ax * v / w
        pos = (rpm - base) / TORQUE_BIN - 0.5
        i0 = min(max(int(math.floor(pos)), 0), self.bins - 1)
        i1 = min(i0 + 1, self.bins - 1)
        f = min(max(pos - i0, 0.0), 1.0)
        row = {0: g, 1 + i0: 1.0 - f, 1 + self.bins: -(v / w), 2 + self.bins: -(v ** 3 / w)}
        row[1 + i1] = row.get(1 + i1, 0.0) + f
        for i, ri in row.items():
            self.aty[i] += ri * y
            for j, rj in row.items():
                self.ata[i][j] += ri * rj
        self.count[i0 if f < 0.5 else i1] += 1
        self.samples += 1

    def solve(self, generic):
        """(the curve in bin centres: s G + u, drag terms) or None. `generic`: G at the bin centres."""
        n, bins = self.n, self.bins
        if self.samples < 50:
            return None
        scale = max(self.aty[0] / max(self.ata[0][0], 1e-12), 1e-9)       # (a first guess of s, for the normalisation of y)
        a = [row[:] for row in self.ata]
        b = self.aty[:]
        lam = ACCEL_LAMBDA * self.samples / bins
        for i in range(bins):
            a[1 + i][1 + i] += lam
        for i in range(bins - 2):                                          # the roughness: second differences
            for (j, c) in ((i, 1.0), (i + 1, -2.0), (i + 2, 1.0)):
                for (k, d) in ((i, 1.0), (i + 1, -2.0), (i + 2, 1.0)):
                    a[1 + j][1 + k] += lam * c * d
        for i in range(n):
            a[i][i] += 1e-9 * (1.0 + abs(a[i][i])) + 1e-12
        x = _cholesky_solve(a, b)
        if x is None:
            return None
        drag = [max(x[1 + bins], 0.0), max(x[2 + bins], 0.0)]
        if x[1 + bins] < 0.0 or x[2 + bins] < 0.0:                         # (a negative drag is none: the other terms again with it fixed at 0)
            keep = [i for i in range(n) if not (i == 1 + bins and x[i] < 0.0) and not (i == 2 + bins and x[i] < 0.0)]
            sub = _cholesky_solve([[a[i][j] for j in keep] for i in keep], [b[i] for i in keep])
            if sub is None:
                return None
            x = [0.0] * n
            for i, v in zip(keep, sub):
                x[i] = v
            drag = [max(x[1 + bins], 0.0), max(x[2 + bins], 0.0)]
        curve = [x[0] * generic[i] + x[1 + i] for i in range(bins)]
        return curve, drag, scale


class TorqueShape:
    """One engine's torque curve (an engine, not a car: the store keys it by car, cylinders and rated power), as a shape against rpm: 1 at its peak.
    Sources, in order of trust (`source`):
      'torque'   a game that sends the torque (FH6): the highest at over TORQUE_FULL throttle per TORQUE_BIN rpm, the curve a driver can reach.
      'table'    the car table's full-load curve (data/telemetry/cars: ACR, RBR where the car is in it).
      'accel'    (ACCEL_LEARN: off) learnt from the car's acceleration (_Accel) by two halves of the drive (alternate ACCEL_BLOCK_S blocks): used only where the halves agree
                 within ACCEL_AGREE over ACCEL_MIN_BINS bins that each has ACCEL_MIN_COUNT samples. Checked against FH6's own torque on the captures
                 of 2026-11-05 (docs/seat-shaker.md): it agrees about as well as the generic shape does, so it is a refinement where the two halves
                 agree, never a replacement the drive has not confirmed.
      'generic'  generic_shape.
    shape(rpm, idle, top) is the shape and `peak` the curve's highest value in its own units (Nm for 'torque' and 'table')."""

    def __init__(self, table=None):
        self.bins = {}                                  # bin -> highest torque seen (source 'torque')
        self.table = tuple(table) if table else None    # ((rpm, Nm), ...)
        self.peak = max(t for _r, t in self.table) if self.table else 0.0
        self._halves = [None, None]
        self._learnt = None                             # (centres' first bin, [shape per bin]) once the halves agree
        self._solved_at = -1e9
        self._pending = []                              # (due, rpm, v, ax, throttle) samples waiting out ACCEL_LAG_S
        self._gear = (None, -1e9)                       # the gear and when it last changed
        self._kept_at = -1e9
        self.agreement = None                           # the last halves' rms difference (diagnostics)
        self.source = 'table' if self.table else 'generic'

    # -- FH6: the torque sent --

    def add_torque(self, rpm, torque, throttle):
        if torque is None or torque <= 0.0 or throttle < TORQUE_FULL or rpm <= 0.0:
            return
        b = int(rpm // TORQUE_BIN)
        if torque > self.bins.get(b, 0.0):
            self.bins[b] = torque
        if len(self.bins) >= 4:
            self.source, self.peak = 'torque', max(self.bins.values())

    def _from_bins(self, rpm):
        centres = sorted(self.bins)
        x = rpm / TORQUE_BIN - 0.5
        if x <= centres[0]:
            return self.bins[centres[0]]
        for b0, b1 in zip(centres, centres[1:]):
            if x <= b1:
                if b1 - b0 > 4:                                              # (a gap of a kilo-rpm: no line across it is known; the nearer bin)
                    return self.bins[b0] if x - b0 < b1 - x else self.bins[b1]
                f = (x - b0) / (b1 - b0)
                return self.bins[b0] + (self.bins[b1] - self.bins[b0]) * f
        return self.bins[centres[-1]]

    # -- ACR, RBR: the acceleration --

    def add_accel(self, now, rpm, v, ax, throttle, brake, clutch, gear, spin, idle, top):
        """One update's sample. Read for the shape only at full throttle, no brake, the clutch in, the gear unchanged ACCEL_QUIET_S either side, no wheelspin."""
        if not ACCEL_LEARN or self.source in ('torque', 'table'):
            return
        if gear != self._gear[0]:
            self._gear = (gear, now)
            self._pending = []
        if now - self._kept_at < 1.0 / ACCEL_RATE:
            return
        ok = (throttle is not None and throttle >= 0.95 and (brake or 0.0) < 0.05 and (clutch or 0.0) < 0.05 and gear is not None and gear >= 1
              and v is not None and v >= ACCEL_MIN_SPEED and ax is not None and rpm > 500.0 and (spin or 0.0) < 0.3
              and now - self._gear[1] >= ACCEL_QUIET_S)
        self._kept_at = now
        if not ok:
            self._pending = []
            return
        if rpm >= ACCEL_BINS * TORQUE_BIN:
            return
        self._pending.append((now + ACCEL_LAG_S, rpm, v, ax, idle, top))
        while self._pending and self._pending[0][0] <= now:
            _due, r, vv, a, i, t = self._pending.pop(0)
            block = int(now // ACCEL_BLOCK_S) % 2
            if self._halves[block] is None:
                self._halves[block] = _Accel(ACCEL_BINS)
            self._halves[block].add(generic_shape(r, i, t), r, vv, a, 0.0)
        if now - self._solved_at >= ACCEL_SOLVE_S:
            self._solved_at = now
            self._solve(idle, top)

    def _solve(self, idle, top):
        halves = []
        for h in self._halves:
            if h is None:
                return
            used = [i for i, c in enumerate(h.count) if c >= ACCEL_MIN_COUNT]
            if len(used) < ACCEL_MIN_BINS:
                return
            lo, hi = min(used), max(used)
            centres = [(i + 0.5) * TORQUE_BIN for i in range(h.bins)]
            sol = h.solve([generic_shape(c, idle, top) for c in centres])
            if sol is None:
                return
            halves.append((h, sol[0]))
        common = [i for i in range(halves[0][0].bins) if halves[0][0].count[i] >= ACCEL_MIN_COUNT and halves[1][0].count[i] >= ACCEL_MIN_COUNT]
        if len(common) < ACCEL_MIN_BINS:
            return
        a, b = ([c[i] for i in common] for c in (halves[0][1], halves[1][1]))
        ma, mb = max(a), max(b)
        if ma <= 0.0 or mb <= 0.0:
            return
        self.agreement = math.sqrt(sum((x / ma - y / mb) ** 2 for x, y in zip(a, b)) / len(common))
        if self.agreement > ACCEL_AGREE:
            self._learnt = None
            return
        pooled = {}
        for (h, curve) in halves:
            for i in range(h.bins):
                if h.count[i] >= ACCEL_MIN_COUNT:
                    pooled.setdefault(i, []).append(curve[i])
        values = {i: sum(v) / len(v) for i, v in pooled.items() if sum(v) > 0.0}
        peak = max(values.values(), default=0.0)
        if peak > 0.0:
            # kept as the ratio to the generic shape, the two scaled to meet at the highest covered bin: outside what was driven the generic shape stands
            top_bin = max(values, key=values.get)
            g = lambda i: generic_shape((i + 0.5) * TORQUE_BIN, idle, top)
            self._learnt = {i: (v / peak) / (g(i) / g(top_bin)) for i, v in values.items()}
            self.source = 'accel'

    def _ratio(self, rpm):
        """The learnt shape over the generic one at `rpm`: between the covered bins' centres a line, 1 a RATIO_FADE rpm beyond the first and last covered bin."""
        centres = sorted(self._learnt)
        x = rpm / TORQUE_BIN - 0.5
        if x < centres[0]:
            return 1.0 + (self._learnt[centres[0]] - 1.0) * max(1.0 - (centres[0] - x) * TORQUE_BIN / RATIO_FADE, 0.0)
        if x > centres[-1]:
            return 1.0 + (self._learnt[centres[-1]] - 1.0) * max(1.0 - (x - centres[-1]) * TORQUE_BIN / RATIO_FADE, 0.0)
        for b0, b1 in zip(centres, centres[1:]):
            if x <= b1:
                if b1 - b0 > 4:                                              # (a gap of a kilo-rpm: not driven there)
                    return 1.0
                return self._learnt[b0] + (self._learnt[b1] - self._learnt[b0]) * (x - b0) / (b1 - b0)
        return self._learnt[centres[-1]]

    def shape(self, rpm, idle, top):
        """The torque at `rpm` over the curve's peak (about 0..1.1), generic where no better is known at this rpm."""
        if self.source == 'torque' and self.bins and self.peak > 0.0:
            return self._from_bins(rpm) / self.peak
        if self.table:
            from . import car_data
            return car_data.torque({'torque_curve': self.table}, min(max(rpm, self.table[0][0]), self.table[-1][0])) / self.peak if self.peak > 0.0 else generic_shape(rpm, idle, top)
        if self.source == 'accel' and self._learnt:
            return min(max(generic_shape(rpm, idle, top) * self._ratio(rpm), 0.2), 1.2)
        return generic_shape(rpm, idle, top)


def power_key(power):
    """The rated power's bin in POWER_STEP steps (None where not known): another bin is another engine."""
    if not power or power <= 0.0:
        return None
    return int(round(math.log(power) / math.log(POWER_STEP)))
