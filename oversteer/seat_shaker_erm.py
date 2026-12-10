"""A DualShock 4's ERM motors as a dynamic system, for rendering vibration rhythms faster than their natural response (pure: no I/O).

A motor's rotor speed w (0..1 of its full-drive speed) moves toward the steady speed g(u) of the drive u with a time constant that
depends on the direction: dw/dt = (g(u) - w) / tau_up while it speeds up, / tau_down while it slows down (the pad can only drive 0..1:
a fall is a coast-down, there is no braking). The vibration an eccentric mass makes goes with the square of the speed: envelope =
c x w^2 (c: the envelope at full drive, in whatever unit it was measured in; the pitch is w x the full-drive frequency). g is zero
under `floor` (the drive the motor starts from rest at: its measured start; the weak motor is only ever driven at 0 or 0.75..1), and
a command reaches the motion `delay` s later (nominal: the pad's latency with, mixed in, each recording's alignment error of the phone, about 10 ms;
the learnt lead corrects what is left per rhythm).

That is for a mount that does not resonate; on a seat that does (a measured pad: more vibration at 0.6 drive than at 1.0), the vibration is a measured
function of the speed, S(w), a table from the ladder (the phone's level at each drive against that step's spin frequency over the full drive's): the
dynamics are of the speed and S is only what the phone sees of it, and a rhythm is never driven above the drive of S's peak (`u_top`: beyond it more
drive gives less vibration and more heat); the target envelope (0..1) is the share of the vibration at that peak.

ErmModel is that system, fit_steps() fits it to recorded steps, ErmInverse is the online inverse (the drive that brings the
speed to a target envelope: more than the steady drive to rise faster, nothing to coast down faster; the extra bounded to
OVERDRIVE_S per rise), plan() runs it over a known rhythm, achievable_depth() says what depth that reaches on a model, and
measure_trial() / ilc_update() are the iterative learning from a recorded trial (per rhythm rate: the lead of the target in time and the
gain of the inverse). best_pattern() / pattern_drive() are the drive where the motor's slow coast-down (the pad cannot brake) leaves the inverse no beat: a full-power pulse shorter than the beat and an early cut-off, judged by the share of the beat under the felt level. Calibration: seat_shaker_calrun.erm_model_step; stored under 'erm_model' (seat_shaker_cal.erm_model reads it)."""

import math

from .seat_shaker_cal import KICK_MAX_S

OVERDRIVE_S = KICK_MAX_S         # s: the longest a drive above what the target asks may last per rise (the kick's limit)
REARM_S = 0.03                   # s without overdrive before the next rise gets its allowance again (and the speed has caught up, or coasts)
CAUGHT = 0.03                    # a speed this near the target's (of full speed) has caught up
WEAK_FLOOR = 0.75                # the weak motor is driven at 0 or from here to 1 only
DIP = 0.5                        # a speed asked between 0 and the floor's: under this share of the floor's it coasts, over it the floor is driven
DT = 0.005                       # s: the shaker's pass period (5-10 ms)
HORIZON = 0.04                   # s: the time the inverse takes to bring the speed to the target at gain 1 (gain 2: 20 ms, ...)
GAIN_RANGE, LEAD_RANGE = (0.25, 8.0), (-0.05, 0.2)
LEAD_STEP = 0.05                 # s: the most one update moves the lead (a lateness is a noisy reading: it cannot swing it 0 -> 200 ms)
GAIN_START = 2.0                 # the learning starts from this gain (the simulation's depth at 1 is well short of what 2 reaches)
TAU_RANGE = (0.02, 1.0)          # s: what a fit may find
DELAY_MAX = 0.15
DELAY_MIN = -0.15                # s: a recording's alignment can be off by more than the pad's latency (35 ms): the fitted delay (latency + that error) goes under 0 then
FIT_RMS_MAX = 0.1                # a fit over this error (share of the envelope at full vibration) is not believed
FRAME_S = 0.02                   # s: an envelope frame (the Hilbert envelope averaged over it)
SPIN_RANGE = (15.0, 120.0)       # Hz: where a motor's phone-read spin line is believed
RISING = 0.97                    # a speed table never falls by more than this share as the drive rises (as seat_shaker_cal.erm_speeds)
PHONE_RATE_MIN = 150.0           # Hz: a phone recording under this cannot hold the motors' lines and harmonics
BAND = (15.0, 100.0)             # Hz: the accelerometer is band-passed here around the motors' spin lines (27-56 Hz) and their harmonics
LAG_BACK = 0.03                  # s: a lateness this early is still taken as early (the rest of a cycle's range is late)
TARGET_LOW, TARGET_HIGH = 0.3, 1.0   # the rhythms' envelope between these shares of the full vibration
SNR_MIN = 8.0                    # the vibration at the top of a motor's range over the recording's noise floor (both in the envelope): under it the dynamics are not fitted (a motor that barely clears the
                                 # phone's noise gives a fit that runs to a bound: the seated weak motor's 6..10 mg over a 1.3..3 mg floor)
FELT_PEAK = 2.0                  # a pattern's peak is at least this many times the felt level (a gap is no use beside a beat that is barely felt)
PATTERN_PEAK_MIN = 0.5           # without a felt level: a pattern's peak is at least this share of the full vibration


def _lerp(x, xs, ys):
    """Piecewise-linear y at x over ascending xs (flat outside)."""
    if x <= xs[0]:
        return ys[0]
    if x >= xs[-1]:
        return ys[-1]
    for i in range(1, len(xs)):
        if x <= xs[i]:
            span = xs[i] - xs[i - 1]
            return ys[i - 1] + (ys[i] - ys[i - 1]) * ((x - xs[i - 1]) / span if span > 0.0 else 1.0)
    return ys[-1]


class ErmModel:
    """tau_up, tau_down (s), delay (s), c (the envelope at the peak of S, the most a rhythm asks), floor (drive), g ((drive, speed share) ascending ending
    at (1.0, 1.0)), s (the output map: ((speed share, vibration share of the peak's) ascending, or None: the speed squared), u_top (the highest
    drive a rhythm uses: S's peak; 1 without a map), rates ({Hz: {'lead', 'gain', ...}}: what the learning found per rhythm rate; carried, not used here)."""

    def __init__(self, tau_up, tau_down, g, floor, delay=0.0, c=1.0, rates=None, fit=None, motor='strong', s=None, u_top=1.0):
        """ValueError where the table is not a speed table (drive 0..1 rising, speed 0..1 not falling by more than RISING, ending at (1, 1)),
        the output map is not a map, or the floor or u_top is out of range (the weak motor's floor under WEAK_FLOOR): nothing is clipped to fit."""
        g = [(float(u), float(v)) for u, v in g]
        if len(g) < 2 or any(not (0.0 <= u <= 1.0 and 0.0 <= v <= 1.0 + 1e-6) for u, v in g) or any(b[0] <= a[0] for a, b in zip(g, g[1:])):
            raise ValueError("not a speed table")
        if any(b[1] < RISING * a[1] for a, b in zip(g, g[1:])) or abs(g[-1][0] - 1.0) > 1e-6 or abs(g[-1][1] - 1.0) > 1e-6:
            raise ValueError("a speed table rises with the drive and ends at (1, 1)")
        if not 0.0 < floor <= 1.0 or (motor == 'weak' and floor < WEAK_FLOOR - 1e-9) or not floor <= u_top <= 1.0 + 1e-9:
            raise ValueError("the floor or the top drive is out of range")
        top, self.g = 0.0, []
        for u, v in g:                                   # (a dip within RISING is flat: the speed never falls with the drive)
            top = max(top, v)
            self.g.append((u, min(top, 1.0)))
        if s is not None:
            s = [(float(w), float(v)) for w, v in s]
            if len(s) < 2 or any(not (0.0 < w <= 1.0 + 1e-6 and v >= 0.0 and math.isfinite(v)) for w, v in s) or any(b[0] <= a[0] for a, b in zip(s, s[1:])):
                raise ValueError("not an output map")
        self.s = s
        self.motor = motor
        self.tau_up, self.tau_down, self.delay, self.c = float(tau_up), float(tau_down), float(delay), float(c)
        self.floor, self.u_top = float(floor), min(float(u_top), 1.0)
        self.rates = dict(rates or {})
        self.fit = dict(fit or {})
        self._us, self._ss = [p[0] for p in self.g], [p[1] for p in self.g]
        self._at_floor = self._steady(self.floor, True)
        # the inverse of g over [floor, 1]
        self._inv_s = [self._at_floor] + [v for u, v in self.g if u > self.floor + 1e-9]
        self._inv_u = [self.floor] + [u for u, v in self.g if u > self.floor + 1e-9]
        for i in range(1, len(self._inv_s)):             # (strictly rising for the interpolation)
            self._inv_s[i] = max(self._inv_s[i], self._inv_s[i - 1] + 1e-9)
        self.w_top = self._steady(self.u_top, True)      # the speed a rhythm may reach
        # the rising part of the map up to there, for the inverse: vibration share -> speed
        if self.s is None:
            self._top_level, self._map_x, self._map_y = 1.0, None, None
        else:
            part = [(0.0, 0.0)] + [(w, v) for w, v in self.s if w < self.w_top - 1e-9] + [(self.w_top, self.level(self.w_top))]
            for i in range(1, len(part)):
                part[i] = (part[i][0], max(part[i][1], part[i - 1][1] + 1e-9))
            self._top_level = part[-1][1]
            self._map_x, self._map_y = [v for _w, v in part], [w for w, _v in part]

    def level(self, w):
        """The vibration share the speed `w` makes (of the peak's with a map; w squared without one)."""
        if self.s is None:
            return w * w
        w0, v0 = self.s[0]
        if w < w0:
            return v0 * (w / w0) ** 2
        return _lerp(w, [p[0] for p in self.s], [p[1] for p in self.s])

    def level_array(self, w):
        import numpy as np
        w = np.asarray(w, float)
        if self.s is None:
            return w * w
        xs, ys = np.asarray([p[0] for p in self.s]), np.asarray([p[1] for p in self.s])
        return np.where(w < xs[0], ys[0] * (w / xs[0]) ** 2, np.interp(w, xs, ys))

    def speed_for(self, a):
        """The speed that makes envelope share `a` (0..1 of the vibration at the top of the rhythms' range), on the rising part of the map."""
        a = min(max(a, 0.0), 1.0)
        if self._map_x is None:
            return math.sqrt(a)
        return _lerp(a * self._top_level, self._map_x, self._map_y)

    def _steady(self, u, above=False):
        if not above and u < self.floor - 1e-9:
            return 0.0
        if len(self.g) >= 2 and u < self._us[0]:         # (between the floor and the first measured step: the first two steps' line)
            (u0, s0), (u1, s1) = self.g[0], self.g[1]
            return min(max(s0 + (s1 - s0) * (u - u0) / (u1 - u0), 0.0), s0) if u1 > u0 else s0
        return _lerp(u, self._us, self._ss)

    def speed(self, u):
        """The steady speed share at drive `u` (0 under the floor)."""
        return self._steady(u)

    def drive(self, speed):
        """The drive that holds speed share `speed` (at least the floor's, at most 1)."""
        return _lerp(speed, self._inv_s, self._inv_u)

    def step(self, w, u, dt):
        """The speed after `dt` s at drive `u` (exact for a constant drive)."""
        g = self.speed(u)
        tau = self.tau_up if g > w else self.tau_down
        return g + (w - g) * math.exp(-dt / tau)

    def envelope(self, w):
        return self.c * self.level(w)

    def to_dict(self):
        return {'motor': self.motor, 'tau_up': self.tau_up, 'tau_down': self.tau_down, 'delay': self.delay, 'c': self.c, 'floor': self.floor,
                'g': [[u, v] for u, v in self.g], 's': None if self.s is None else [[w, v] for w, v in self.s], 'u_top': self.u_top, 'rates': {str(k): v for k, v in self.rates.items()}, 'fit': self.fit}

    @classmethod
    def from_dict(cls, d):
        """The model of a stored dict, or None where it is not whole or not in range (the taus within TAU_RANGE, the table a speed table, a
        weak motor's floor from WEAK_FLOOR, every rate's lead and gain within their ranges)."""
        try:
            number = lambda v: isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
            tau_up, tau_down, delay, c, floor = (d[k] for k in ('tau_up', 'tau_down', 'delay', 'c', 'floor'))
            motor = d.get('motor', 'strong')
            if motor not in ('strong', 'weak') or not all(number(v) for v in (tau_up, tau_down, delay, c, floor)):
                return None
            if not (TAU_RANGE[0] <= tau_up <= TAU_RANGE[1] and TAU_RANGE[0] <= tau_down <= TAU_RANGE[1]):
                return None
            if not (DELAY_MIN <= delay <= DELAY_MAX and c > 0.0):
                return None
            g = [(u, s) for u, s in d['g']]
            if not all(number(u) and number(s) for u, s in g):
                return None
            rates = {}
            for k, v in (d.get('rates') or {}).items():
                if not (isinstance(v, dict) and number(v.get('lead')) and number(v.get('gain')) and float(k) > 0.0
                        and LEAD_RANGE[0] <= v['lead'] <= LEAD_RANGE[1] and GAIN_RANGE[0] <= v['gain'] <= GAIN_RANGE[1]):
                    return None
                if v.get('pattern') is not None and not (number(v['pattern']) and REARM_S - 1e-9 <= v['pattern'] <= min(OVERDRIVE_S, 0.5 / float(k)) + 1e-9):
                    return None                       # (pattern_drive's bound: a kick of REARM_S to the overdrive limit, no longer than the rest of the beat)
                rates[float(k)] = v
            s = d.get('s')
            if s is not None:
                s = [(w, v) for w, v in s]
                if not all(number(w) and number(v) for w, v in s):
                    return None
            u_top = d.get('u_top', 1.0)
            if not number(u_top):
                return None
            return cls(tau_up, tau_down, g, floor, delay, c, rates, d.get('fit') if isinstance(d.get('fit'), dict) else None, motor, s, u_top)
        except (KeyError, TypeError, ValueError, AttributeError):
            return None


def ladder_g(steps, floor):
    """The speed table ((drive, speed share) ascending, 1.0 at the top) from the ladder's steps ({'m', 'hz', 'hz_imu' (there where the
    phone read the spin), ...}) at or over `floor`: the phone's spin frequency over the full drive's. None (no model) unless every such step has
    its spin read on the phone within SPIN_RANGE, they reach the full drive, and the frequency rises with the drive (RISING: a table that
    falls mixes two sensors' readings, or is a harmonic or an alias)."""
    rows = [s for s in sorted(steps, key=lambda s: s['m']) if floor - 1e-9 <= s['m'] <= 1.0 + 1e-9]
    if len(rows) < 2 or rows[-1]['m'] < 1.0 - 1e-9:
        return None
    if not all('hz_imu' in s and s.get('hz') and SPIN_RANGE[0] <= s['hz'] <= SPIN_RANGE[1] for s in rows):
        return None
    values = [float(s['hz']) for s in rows]
    if any(b < RISING * a for a, b in zip(values, values[1:])):
        return None
    return [(float(s['m']), v / values[-1]) for s, v in zip(rows, values)]


def _rising_map(rows, level, floor, full):
    """(pairs, peak row) of an output map from `rows` (each with 'm', 'hz', and its level under key `level`), `full`'s spin the unit: from `floor` up
    while the level rises (a dip of RISING is flat; the first fall ends it); None where fewer than two drivable steps rise. The peak is the step
    of the most vibration in that run: beyond it more drive gives less vibration."""
    drivable = [s for s in rows if s['m'] >= floor - 1e-9]
    if len(drivable) < 2:
        return None
    last = 0
    while last + 1 < len(drivable) and drivable[last + 1][level] >= RISING * drivable[last][level]:
        last += 1
    peak = max(drivable[:last + 1], key=lambda s: s[level])
    if last < 1 or peak['m'] <= floor + 1e-9:
        return None
    pairs = sorted({(float(s['hz']) / float(full['hz']), float(s[level]) / float(peak[level])) for s in rows})
    return pairs, peak


def _read_rows(steps, level):
    return sorted((s for s in steps if isinstance(s, dict) and s.get('m') and s.get('hz') and s.get(level) and SPIN_RANGE[0] <= s['hz'] <= SPIN_RANGE[1]),
                  key=lambda s: s['m'])


def seated_map(steps, floor):
    """{'s', 'u_top', 'peak_m', 'peak_seat'} of the output map from a seated pass's steps ({'m', 'seat' (mg), 'hz', ...}: the phone's readings with a
    driver on the seat, where the mount's resonance is damped), or None (not usable: no full drive read, or no rise)."""
    rows = _read_rows(steps or (), 'seat')
    full = next((s for s in rows if s['m'] >= 1.0 - 1e-9), None)
    got = _rising_map(rows, 'seat', floor, full) if full is not None else None
    if got is None:
        return None
    pairs, peak = got
    return {'s': pairs, 'u_top': float(peak['m']), 'peak_m': float(peak['m']), 'peak_seat': float(peak['seat'])}


def ladder_map(steps, floor, seated=None):
    """{'g': the speed table (ladder_g), 's': the output map, 'u_top': the drive of its peak, 'source': 'seated' or 'empty'} from the ladder's steps, or
    None (no model). The map pairs each phone-read step's seat level with its spin over the full drive's, as a share of the level at the peak of the part
    a rhythm may use. It is the seated pass's (`seated`: its steps) where there is a usable one: with a driver on it the seat's response is
    what the shaker plays into; otherwise the empty chair's ('phone_net'), whose mount resonance shows as a peak below full drive."""
    g = ladder_g(steps, floor)
    if g is None:
        return None
    mapped = seated_map(seated, floor) if seated else None
    if mapped is not None:
        return {'g': g, 's': mapped['s'], 'u_top': mapped['u_top'], 'source': 'seated'}
    rows = _read_rows((s for s in steps if 'hz_imu' in s), 'phone_net')
    full = next((s for s in rows if s['m'] >= 1.0 - 1e-9), None)
    got = _rising_map(rows, 'phone_net', floor, full) if full is not None else None
    if got is None:
        return None
    return {'g': g, 's': got[0], 'u_top': float(got[1]['m']), 'source': 'empty'}


def with_seated(model, empty_steps, seated):
    """`model` with its output map and top drive from a seated pass's steps (seated_map), or `model` itself where that cannot be: no usable seated
    map, no empty-chair step at the seated peak to scale by (c is in the empty record's units: the seated peak's level over the empty chair's at that
    drive, times the empty envelope there), or the table is not one of this model's."""
    mapped = seated_map(seated, model.floor)
    if mapped is None:
        return model
    empty = next((s for s in empty_steps or () if isinstance(s, dict) and s.get('seat') and abs(float(s.get('m', -1)) - mapped['peak_m']) < 1e-6), None)
    if empty is None:
        return model
    try:
        c = model.c * model.level(model.speed(mapped['peak_m'])) * mapped['peak_seat'] / float(empty['seat'])
        return ErmModel(model.tau_up, model.tau_down, model.g, model.floor, model.delay, c, model.rates, dict(model.fit, map='seated'), model.motor,
                        mapped['s'], mapped['u_top'])
    except (ValueError, ZeroDivisionError):
        return model


# -- the fit --

def band_envelope(t, a, t0, t1, floor=0.0, frame=FRAME_S, band=BAND):
    """(frame centres, the envelope) per `frame` s over [t0, t1) of an accelerometer record (t s, a n x 3): the band-passed axes' analytic
    magnitude (Hilbert; zero-phase filter, both on the whole record), averaged per frame, the noise `floor`'s power taken off; (None, None)
    where the record is too short. (Not a windowed RMS: its smoothing nulls a rhythm of 6 Hz at 50 ms.)"""
    import numpy as np
    from scipy import signal
    t, a = np.asarray(t, float), np.asarray(a, float)
    if len(t) < 64:
        return None, None
    rate = (len(t) - 1) / max(float(t[-1] - t[0]), 1e-9)
    sos = signal.butter(4, [band[0], min(band[1], 0.45 * rate)], 'bandpass', fs=rate, output='sos')
    x = signal.sosfiltfilt(sos, a, axis=0)
    power = (np.abs(signal.hilbert(x, axis=0)) ** 2).sum(axis=1)
    edges = np.arange(t0, t1 + 1e-9, frame)
    index = np.searchsorted(edges, t, side='right') - 1
    keep = (index >= 0) & (index < len(edges) - 1)
    total = np.bincount(index[keep], weights=power[keep], minlength=len(edges) - 1)
    count = np.bincount(index[keep], minlength=len(edges) - 1)
    mean = np.where(count > 0, total / np.maximum(count, 1), np.nan)
    ok = np.isfinite(mean)
    return (edges[:-1] + frame / 2.0)[ok], np.sqrt(np.maximum(mean[ok] - floor * floor, 0.0))


def _speeds(model, holds, t, tau_up, tau_down, delay):
    """The speed at times `t` for a sequence of holds [(start, drive)] from rest (the last hold runs on)."""
    import numpy as np
    w = np.zeros(len(t))
    w0 = 0.0
    for i, (ts, u) in enumerate(holds):
        te = holds[i + 1][0] if i + 1 < len(holds) else math.inf
        g = model.speed(u)
        tau = tau_up if g > w0 else tau_down
        sel = (t >= ts + delay) & (t < te + delay)
        w[sel] = g + (w0 - g) * np.exp(-(t[sel] - ts - delay) / tau)
        if math.isfinite(te):
            w0 = g + (w0 - g) * math.exp(-(te - ts) / tau)
    return w


def fit_steps(sequences, model):
    """`model`'s taus, delay and c fitted to recorded steps: `sequences` [{'holds': [(t, drive)] (the last one the rest, drive 0),
    'frames': (t, envelope)}], each from a rest. `model` gives g, floor and the output map (the envelope is c x its level at the speed; the
    speed squared without a map). Returns an ErmModel (its 'fit': {'rms': the root-mean-square error in shares of the envelope at full
    vibration c, 'n': frames}) or None where there is nothing to fit."""
    import numpy as np
    data = []
    for s in sequences:
        t, env = (np.asarray(x, float) for x in s['frames'])
        if len(t) >= 6:
            data.append((s['holds'], t, env))
    if not data or not any(max(h[1] for h in holds) > 0.0 for holds, _t, _y in data):
        return None

    def cost(p):
        tu, td, d = math.exp(p[0]), math.exp(p[1]), p[2]
        num = den = 0.0
        shapes = []
        for holds, t, y in data:
            x = model.level_array(_speeds(model, holds, t, tu, td, d))
            shapes.append(x)
            num += float((x * y).sum())
            den += float((x * x).sum())
        k = num / den if den > 0.0 else 0.0
        return sum(float(((k * x - y) ** 2).sum()) for x, (_h, _t, y) in zip(shapes, data)), k
    lo = [math.log(TAU_RANGE[0]), math.log(TAU_RANGE[0]), DELAY_MIN]
    hi = [math.log(TAU_RANGE[1]), math.log(TAU_RANGE[1]), DELAY_MAX]
    best = None
    for sizes in ((14, 14, 8), (7, 7, 5), (7, 7, 5)):
        grids = [np.linspace(l, h, n) for l, h, n in zip(lo, hi, sizes)]
        for x in grids[0]:
            for y in grids[1]:
                for z in grids[2]:
                    c, k = cost((x, y, z))
                    if best is None or c < best[0]:
                        best = (c, (x, y, z), k)
        steps = [(g[1] - g[0]) if len(g) > 1 else 0.0 for g in grids]
        lo = [max(b - s, l0) for b, s, l0 in zip(best[1], steps, (math.log(TAU_RANGE[0]), math.log(TAU_RANGE[0]), DELAY_MIN))]
        hi = [min(b + s, h0) for b, s, h0 in zip(best[1], steps, (math.log(TAU_RANGE[1]), math.log(TAU_RANGE[1]), DELAY_MAX))]
    c, (lu, ld, d), k = best
    n = sum(len(t) for _h, t, _y in data)
    if not k > 0.0:
        return None
    rms = math.sqrt(c / n) / k
    return ErmModel(math.exp(lu), math.exp(ld), model.g, model.floor, d, k, model.rates, {'rms': round(rms, 4), 'n': n}, model.motor, model.s, model.u_top)


def fit_problem(model, noise=None):
    """Why a fit is not believed (the vibration at the motor's top under SNR_MIN x the recording's noise floor `noise` (envelope units; None: not asked, 0: refused),
    a tau on a search bound, an error over FIT_RMS_MAX of the full speed), or None."""
    if model is None:
        return "nothing to fit"
    if noise is not None and not noise > 0.0:
        return "the recording's rest window gave no noise floor to judge the vibration against"
    if noise is not None and model.c < SNR_MIN * noise:
        return "its vibration is only {:.1f} x the recording's noise (needs {:.0f}): too weak on the phone to read its dynamics".format(model.c / noise, SNR_MIN)
    for name in ('tau_up', 'tau_down'):
        v = getattr(model, name)
        if v <= TAU_RANGE[0] * 1.05 or v >= TAU_RANGE[1] / 1.05:
            return "{} {:.3f} s is at the end of what is searched".format(name, v)
    if model.fit.get('rms', 1.0) > FIT_RMS_MAX:
        return "the error is {:.0f} % of the full vibration".format(100.0 * model.fit['rms'])
    return None


# -- the inverse --

class ErmInverse:
    """Online: step(target) takes the envelope asked now (0..1 of the full vibration) and returns the drive request (0..1; a weak motor's never
    between 0 and its floor). It follows the model's speed from its own outputs (open loop; the learning corrects what the motor does
    differently). The speed is brought to the target's within HORIZON / gain s (the model's exact exponential): a target above the model's
    speed asks more than the steady drive (to 1 at most), a lower one coasts or asks less. A drive above the steady drive of the target
    (an overdrive) lasts at most OVERDRIVE_S per rise: the allowance is back after REARM_S without overdrive once the speed has caught up
    or the motor coasts. The shaker's duty guard comes after this, on the request."""

    def __init__(self, model, dt=DT, gain=1.0, horizon=HORIZON):
        self.model, self.dt = model, dt
        self.h = max(horizon / min(max(gain, GAIN_RANGE[0]), GAIN_RANGE[1]), 1e-3)
        self.reset()

    def reset(self, w=0.0):
        self.w, self.credit, self.quiet = w, OVERDRIVE_S, REARM_S

    def step(self, target):
        m = self.model
        wt = m.speed_for(target)
        tau = m.tau_up if wt > self.w else m.tau_down
        e = math.exp(-self.h / tau)
        need = (wt - self.w * e) / (1.0 - e)             # the steady speed that brings the speed to the target in h
        g_floor = m.speed(m.floor)
        if need <= 0.0:
            u = 0.0
        elif need < g_floor:                             # (a speed no steady drive holds: the nearer of 0 and the floor's)
            u = m.floor if need >= DIP * g_floor else 0.0
        else:
            u = m.u_top if need >= m.w_top else m.drive(need)
        limit = m.drive(wt) if wt >= g_floor else m.floor   # what the target asks as a steady drive
        if u > limit + 1e-9:
            if self.credit > 0.0:
                self.credit -= self.dt
                self.quiet = 0.0
            else:
                u = limit
        else:
            self.quiet += self.dt
            if self.quiet >= REARM_S and (u == 0.0 or self.w >= wt - CAUGHT):
                self.credit = OVERDRIVE_S
        self.w = m.step(self.w, u, self.dt)
        return u


def plain_drive(model, target):
    """The drive without the inverse: the steady drive of the target's speed (0 or the floor where no steady drive holds it)."""
    wt = model.speed_for(target)
    g_floor = model.speed(model.floor)
    if wt >= g_floor:
        return model.drive(wt)
    return model.floor if wt >= DIP * g_floor else 0.0


def rhythm(rate, low=TARGET_LOW, high=TARGET_HIGH, shape='sine'):
    """The target envelope as a function of time: from `low` to `high` `rate` times a second, starting at `low`."""
    def target(t):
        phase = (t * rate) % 1.0
        if shape == 'square':
            return high if phase >= 0.5 else low
        return low + (high - low) * 0.5 * (1.0 - math.cos(2.0 * math.pi * phase))
    return target


def plan(model, target, seconds, dt=DT, lead=0.0, gain=GAIN_START):
    """The drive requests of the inverse over `seconds` for `target(t)`: the target is read `max(model.delay, 0) + lead` s ahead (the command reaches
    the motion that much later). A known rhythm only: the shaker has no preview."""
    inverse = ErmInverse(model, dt, gain)
    shift = max(model.delay, 0.0) + lead              # (a fitted delay under 0 is a recording's alignment error, not a command arriving early)
    return [inverse.step(target(k * dt + shift)) for k in range(int(round(seconds / dt)))]


def play(model, drive, dt=DT):
    """The model's envelope (c x the output map of the speed) for the drive requests, per `dt` (the command's delay is not in it)."""
    w, out = 0.0, []
    for u in drive:
        w = model.step(w, u, dt)
        out.append(model.envelope(w))
    return out


def model_trial(model, drive, t0, rate, seconds, tail=0.5, dt=DT, frame=FRAME_S, seat=True):
    """What measure_trial would read of the model's own envelope for the drive requests `drive` played from t0 (frame-averaged as a recording's is, the
    coast-down after it in): the model's prediction of a trial, to set beside the measured one (a gap is the model's or the measurement's). `seat` False: what the pad's own
    sensor would read, the speed squared with no seat map (the phone's is through it)."""
    import numpy as np
    if seat:
        env = np.asarray(play(model, list(drive) + [0.0] * int(tail / dt), dt))
    else:
        w, env = 0.0, []
        for u in list(drive) + [0.0] * int(tail / dt):
            w = model.step(w, u, dt)
            env.append(w * w)
        env = np.asarray(env)
    frames = np.arange(t0 - 0.1, t0 + seconds + tail, frame)
    values = []
    for f in frames:                                     # (the mean over the frame, `delay` after the drive)
        k0, k1 = int(round((f - t0 - max(model.delay, 0.0)) / dt)), int(round((f + frame - t0 - max(model.delay, 0.0)) / dt))
        values.append(0.0 if k1 <= 0 else float(env[max(k0, 0):max(k1, 1)].mean()) if k0 < len(env) else float(env[-1]))
    return measure_trial(frames + frame / 2.0, values, model.c if seat else 1.0, t0, rate, seconds, frame=frame)


def depth_of(values):
    """1 - min / max of an envelope (0: flat, 1: it goes to nothing)."""
    top = max(values)
    return 0.0 if top <= 0.0 else 1.0 - min(values) / top


def achievable_depth(model, rate_hz, low=0.0, high=1.0, shape='sine', plain=False, lead=0.0, gain=GAIN_START, dt=DT, cycles=6):
    """The modulation depth the inverse reaches in simulation on `model` for a target between `low` and `high` of the full vibration at
    `rate_hz` (`plain`: the drive without it), over the last two cycles of `cycles`."""
    target = rhythm(rate_hz, low, high, shape)
    seconds = cycles / rate_hz
    if plain:
        drive = [plain_drive(model, target(k * dt)) for k in range(int(round(seconds / dt)))]
    else:
        drive = plan(model, target, seconds, dt, lead, gain)
    env = play(model, drive, dt)
    tail = env[len(env) - int(round(2.0 / rate_hz / dt)):]
    return depth_of([e / model.c for e in tail])


# -- rhythms the plain inverse cannot make: on/off patterns, and what is felt --

def felt_gap(levels, felt):
    """The share of `levels` (vibration shares of the peak's) under `felt` (the felt level as that share): the part of a beat that is a gap."""
    return sum(1 for v in levels if v < felt) / len(levels) if len(levels) else 0.0


def _cycle_levels(model, rate, on, dt, drive=None):
    """The model's levels over the last cycle of a periodic kick (the top drive for `on` s from the start of each beat, nothing after) once it has settled."""
    u = model.u_top if drive is None else drive
    period = 1.0 / rate
    n, per = int(round(max(4.0 * period, 5.0 * model.tau_down) / dt)), int(round(period / dt))   # (long enough for the slow coast to settle)
    w, levels = 0.0, []
    for k in range(n):
        w = model.step(w, u if (k % per) * dt < on - 1e-9 else 0.0, dt)
        levels.append(model.level(w))
    return levels[-per:]


def best_pattern(model, rate, felt=None, dt=DT):
    """The kick that makes the clearest beat at `rate` Hz: the top drive for `on` s at the start of each beat and nothing for the rest of it (an early
    cut-off and a full-power pulse shorter than the beat: the motor can only coast down, so the drive stops early and the beat is what is left of the
    coast). With `felt` (the felt level as a share of the peak's vibration): the kick with the largest share of the beat under it whose peak is over FELT_PEAK x felt;
    without it the deepest kick whose peak is over PATTERN_PEAK_MIN. {'on', 'depth', 'gap', 'peak', 'trough', 'peak_at' (s after the start of the kick)} or None
    where no kick reaches that peak."""
    period = 1.0 / rate
    best = None
    longest = min(OVERDRIVE_S, 0.5 / rate)               # (a kick is a full-power overdrive: at most the kick's limit, and no longer than the rest of the beat, which is at least REARM_S)
    for k in range(int(math.ceil(REARM_S / dt - 1e-9)), int(longest / dt + 1e-9) + 1):
        on = k * dt
        levels = _cycle_levels(model, rate, on, dt)
        peak, trough = max(levels), min(levels)
        if peak <= 0.0 or peak < (FELT_PEAK * felt if felt else PATTERN_PEAK_MIN):
            continue
        gap = felt_gap(levels, felt) if felt else 0.0
        depth = 1.0 - trough / peak
        if best is None or (gap, depth) > (best['gap'], best['depth']):
            best = {'on': on, 'depth': depth, 'gap': gap, 'peak': peak, 'trough': trough, 'peak_at': levels.index(peak) * dt}
    return best


def pattern_drive(model, rate, pattern, seconds, lead=0.0, dt=DT):
    """The drive requests of the kick `pattern` (best_pattern's) over `seconds`: each kick starts so that the vibration's peak falls on the beat's (the target's
    peak, half a beat in), `max(delay, 0) + lead` s ahead as plan reads its target."""
    period = 1.0 / rate
    assert REARM_S - 1e-9 <= pattern['on'] <= min(OVERDRIVE_S, 0.5 * period) + 1e-9, "a kick is a pulse of REARM_S to the overdrive limit, no longer than the rest of the beat"
    start = (0.5 * period - pattern['peak_at'] - max(model.delay, 0.0) - lead) % period
    return [model.u_top if ((k * dt - start) % period) < pattern['on'] - 1e-9 else 0.0 for k in range(int(round(seconds / dt)))]


def onoff_levels(model, rate, dt=DT):
    """The model's levels over the last cycle of the plain on/off drive: the top drive for half a beat, then nothing."""
    return _cycle_levels(model, rate, 0.5 / rate, dt)


def prefer_pattern(model, rate, pattern, felt=None, gain=GAIN_START, dt=DT):
    """Whether the kick pattern makes a clearer beat than the inverse's first plan at `rate` (the felt gap where there is a felt level, over 5 points of the beat; else the depth,
    over 2 points): what the learning then plays at that rate."""
    if pattern is None:
        return False
    drive = plan(model, rhythm(rate), max(4.0 / rate, 5.0 * model.tau_down), dt, 0.0, gain)
    env = play(model, drive, dt)
    tail = env[len(env) - int(round(1.0 / rate / dt)):]
    levels = [e / model.c for e in tail]
    if felt:
        gap = felt_gap(levels, felt)
        return pattern['gap'] > gap + 0.05 or (abs(pattern['gap'] - gap) <= 0.05 and pattern['depth'] > depth_of(levels) + 0.02)
    return pattern['depth'] > depth_of(levels) + 0.02


# -- the iterative learning --

def measure_trial(t, env, c, t0, rate, seconds, low=TARGET_LOW, high=TARGET_HIGH, frame=FRAME_S):
    """One recorded trial of the rhythm started at run time `t0` and played `seconds`: envelope frames (t, env) and c (the envelope at full
    vibration). Only the frames before t0 + seconds count (the coast-down after the drive is no part of the rhythm), over whole cycles
    that end there and start at least half a cycle in. The envelope as a share of full, a + p sin + q cos at the rhythm rate fitted by least
    squares (a lock-in, the frame average's attenuation given back): 'depth' of the fitted fundamental (1 - min/max; a pulse train's fundamental can be over its mean: at most 1), 'lag' (s it is late against the target, within one cycle from LAG_BACK early: a motor is later than its model more often than earlier), 'err'
    (RMS of the envelope against the target as played, shares of full), 'n'; None where there are too few frames."""
    import numpy as np
    t, env = np.asarray(t, float), np.asarray(env, float)
    cycles = int(math.floor((seconds - 0.5 / rate) * rate + 1e-9))
    start = t0 + seconds - cycles / rate
    keep = (t >= start) & (t < t0 + seconds)
    if cycles < 1 or keep.sum() < 5 * cycles:
        return None
    t, a = t[keep], env[keep] / c
    w = 2.0 * math.pi * rate
    basis = np.stack([np.ones_like(t), np.sin(w * (t - t0)), np.cos(w * (t - t0))], axis=1)
    mean, p, q = np.linalg.lstsq(basis, a, rcond=None)[0]
    x = math.pi * rate * frame
    p, q = p * x / math.sin(x), q * x / math.sin(x)      # (a frame's average takes sinc of the rhythm off its fundamental)
    amp = math.hypot(p, q)
    target = rhythm(rate, low, high)
    want = np.asarray([target(x - t0) for x in t])
    # the target's fundamental is -amp_t cos: a lateness s turns it by w s (p = -amp sin(w s), q = -amp cos(w s))
    return {'depth': float(min(2.0 * amp / (mean + amp), 1.0)) if mean + amp > 0.0 else 0.0, 'lag': float((math.atan2(-p, -q) / w + LAG_BACK) % (1.0 / rate) - LAG_BACK),
            'err': float(np.sqrt(((a - want) ** 2).mean())), 'n': int(len(t)), 'mean': float(mean), 'amp': float(amp)}


def ilc_update(lead, gain, trial, low=TARGET_LOW, high=TARGET_HIGH):
    """The next (lead, gain) from a trial's measurement: the lead moves by the lateness; the gain by how short of (or over) the target's depth
    the trial's was (more gain: a harder drive)."""
    wanted = 1.0 - low / high
    ratio = min(max(wanted / max(trial['depth'], 0.05), 0.6), 1.6)
    return (min(max(lead + min(max(trial['lag'], -LEAD_STEP), LEAD_STEP), LEAD_RANGE[0]), LEAD_RANGE[1]),
            min(max(gain * ratio, GAIN_RANGE[0]), GAIN_RANGE[1]))
