"""A DualShock 4's ERM motors as a dynamic system, for rendering vibration rhythms faster than their natural response (pure: no I/O).

A motor's rotor speed w (0..1 of its full-drive speed) moves toward the steady speed g(u) of the drive u with a time constant that
depends on the direction: dw/dt = (g(u) - w) / tau_up while it speeds up, / tau_down while it slows down (the pad can only drive 0..1:
a fall is a coast-down, there is no braking). The vibration an eccentric mass makes goes with the square of the speed: envelope =
c x w^2 (c: the envelope at full drive, in whatever unit it was measured in; the pitch is w x the full-drive frequency). g is zero
under `floor` (the drive the motor starts from rest at: its measured start; the weak motor is only ever driven at 0 or 0.75..1), and
a command reaches the motion `delay` s later (the pad's latency and the phone's alignment).

ErmModel is that system, fit_steps() fits it to recorded steps, ErmInverse is the online inverse (the drive that brings the
speed to a target envelope: more than the steady drive to rise faster, nothing to coast down faster; the extra bounded to
OVERDRIVE_S per rise), plan() runs it over a known rhythm, achievable_depth() says what depth that reaches on a model, and
measure_trial() / ilc_update() are the iterative learning from a recorded trial (per rhythm rate: the lead of the target in time and the
gain of the inverse). Calibration: seat_shaker_calrun.erm_model_step; stored under 'erm_model' (seat_shaker_cal.erm_model reads it)."""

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
GAIN_START = 2.0                 # the learning starts from this gain (the simulation's depth at 1 is well short of what 2 reaches)
TAU_RANGE = (0.02, 1.0)          # s: what a fit may find
DELAY_MAX = 0.15
FRAME_S = 0.05                   # s: an envelope frame
BAND = (15.0, 100.0)             # Hz: the accelerometer is band-passed here around the motors' spin lines (27-56 Hz) and their harmonics
TARGET_LOW, TARGET_HIGH = 0.3, 1.0   # the rhythms' envelope between these shares of the full vibration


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
    """tau_up, tau_down (s), delay (s), c (the envelope at full drive), floor (drive), g ((drive, speed share) ascending ending at (1.0, 1.0)),
    rates ({Hz: {'lead', 'gain', ...}}: what the learning found per rhythm rate; carried, not used here)."""

    def __init__(self, tau_up, tau_down, g, floor, delay=0.0, c=1.0, rates=None, fit=None):
        pairs = sorted((float(u), float(s)) for u, s in g)
        top = 0.0
        self.g = []
        for u, s in pairs:                               # (a speed that never falls with the drive)
            top = max(top, min(max(s, 0.0), 1.0))
            self.g.append((u, top))
        self.tau_up, self.tau_down, self.delay, self.c = float(tau_up), float(tau_down), float(delay), float(c)
        self.floor = float(floor)
        self.rates = dict(rates or {})
        self.fit = dict(fit or {})
        self._us, self._ss = [p[0] for p in self.g], [p[1] for p in self.g]
        self._at_floor = self._steady(self.floor, True)
        # the inverse of g over [floor, 1]
        self._inv_s = [self._at_floor] + [s for u, s in self.g if u > self.floor + 1e-9]
        self._inv_u = [self.floor] + [u for u, s in self.g if u > self.floor + 1e-9]
        for i in range(1, len(self._inv_s)):             # (strictly rising for the interpolation)
            self._inv_s[i] = max(self._inv_s[i], self._inv_s[i - 1] + 1e-9)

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
        return self.c * w * w

    def to_dict(self):
        return {'tau_up': self.tau_up, 'tau_down': self.tau_down, 'delay': self.delay, 'c': self.c, 'floor': self.floor,
                'g': [[u, s] for u, s in self.g], 'rates': {str(k): v for k, v in self.rates.items()}, 'fit': self.fit}

    @classmethod
    def from_dict(cls, d):
        """The model of a stored dict, or None where it is not whole or not in range."""
        try:
            number = lambda v: isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
            tau_up, tau_down, delay, c, floor = (d[k] for k in ('tau_up', 'tau_down', 'delay', 'c', 'floor'))
            g = [(float(u), float(s)) for u, s in d['g']]
            if not all(number(v) for v in (tau_up, tau_down, delay, c, floor)) or len(g) < 2:
                return None
            if not (TAU_RANGE[0] / 2 <= tau_up <= 2 * TAU_RANGE[1] and TAU_RANGE[0] / 2 <= tau_down <= 2 * TAU_RANGE[1]):
                return None
            if not (0.0 <= delay <= 2 * DELAY_MAX and c > 0.0 and 0.0 < floor <= 1.0):
                return None
            if not all(0.0 <= u <= 1.0 and 0.0 <= s <= 1.0 and math.isfinite(u + s) for u, s in g):
                return None
            rates = {}
            for k, v in (d.get('rates') or {}).items():
                if isinstance(v, dict) and number(v.get('lead')) and number(v.get('gain')) and float(k) > 0.0:
                    rates[float(k)] = v
            return cls(tau_up, tau_down, g, floor, delay, c, rates, d.get('fit') if isinstance(d.get('fit'), dict) else None)
        except (KeyError, TypeError, ValueError, AttributeError):
            return None


def ladder_g(steps, floor):
    """The speed table ((drive, speed share) ascending, 1.0 at the top) from the ladder's steps ({'m', 'hz', 'phone_net' or 'seat', ...}) at
    or over `floor`: the spin frequency over the full drive's where every such step has one, else the root of the vibration's share (it
    goes with the speed squared). None where fewer than two steps are usable."""
    rows = [s for s in sorted(steps, key=lambda s: s['m']) if s['m'] >= floor - 1e-9 and s['m'] <= 1.0 + 1e-9]
    level = lambda s: s.get('phone_net') or s.get('seat')
    if len(rows) < 2 or rows[-1]['m'] < 1.0 - 1e-9:
        return None
    if all(s.get('hz') for s in rows):
        values = [float(s['hz']) for s in rows]
    elif all(level(s) for s in rows):
        values = [math.sqrt(float(level(s))) for s in rows]
    else:
        return None
    return [(float(s['m']), v / values[-1]) for s, v in zip(rows, values)]


# -- the fit --

def band_envelope(t, a, t0, t1, floor=0.0, frame=FRAME_S, band=BAND):
    """(frame centres, RMS of the three axes band-passed over `band`) per `frame` s over [t0, t1) of an accelerometer record (t s, a n x 3),
    the noise `floor`'s power taken off; (None, None) where the record is too short. The filter runs on the whole record (zero phase)."""
    import numpy as np
    from scipy import signal
    t, a = np.asarray(t, float), np.asarray(a, float)
    if len(t) < 64:
        return None, None
    rate = (len(t) - 1) / max(float(t[-1] - t[0]), 1e-9)
    high = min(band[1], 0.45 * rate)
    sos = signal.butter(4, [band[0], high], 'bandpass', fs=rate, output='sos')
    power = (signal.sosfiltfilt(sos, a, axis=0) ** 2).sum(axis=1)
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
    'frames': (t, envelope)}], each from a rest. `model` gives g and floor. Returns an ErmModel (its 'fit': {'rms': the root-mean-square
    error in speed as a share of the full speed, 'n': frames}) or None where there is nothing to fit."""
    import numpy as np
    data = []
    for s in sequences:
        t, env = (np.asarray(x, float) for x in s['frames'])
        if len(t) >= 6:
            data.append((s['holds'], t, np.sqrt(np.maximum(env, 0.0))))
    if not data or not any(max(h[1] for h in holds) > 0.0 for holds, _t, _y in data):
        return None

    def cost(p):
        tu, td, d = math.exp(p[0]), math.exp(p[1]), p[2]
        num = den = 0.0
        ws = []
        for holds, t, y in data:
            w = _speeds(model, holds, t, tu, td, d)
            ws.append(w)
            num += float((w * y).sum())
            den += float((w * w).sum())
        k = num / den if den > 0.0 else 0.0
        return sum(float(((k * w - y) ** 2).sum()) for w, (_h, _t, y) in zip(ws, data)), k
    lo = [math.log(TAU_RANGE[0]), math.log(TAU_RANGE[0]), 0.0]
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
        lo = [max(b - s, l0) for b, s, l0 in zip(best[1], steps, (math.log(TAU_RANGE[0]), math.log(TAU_RANGE[0]), 0.0))]
        hi = [min(b + s, h0) for b, s, h0 in zip(best[1], steps, (math.log(TAU_RANGE[1]), math.log(TAU_RANGE[1]), DELAY_MAX))]
    c, (lu, ld, d), k = best
    n = sum(len(t) for _h, t, _y in data)
    if not k > 0.0:
        return None
    rms = math.sqrt(c / n) / k
    return ErmModel(math.exp(lu), math.exp(ld), model.g, model.floor, d, k * k, model.rates, {'rms': round(rms, 4), 'n': n})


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
        wt = math.sqrt(min(max(target, 0.0), 1.0))
        tau = m.tau_up if wt > self.w else m.tau_down
        e = math.exp(-self.h / tau)
        need = (wt - self.w * e) / (1.0 - e)             # the steady speed that brings the speed to the target in h
        g_floor = m.speed(m.floor)
        if need <= 0.0:
            u = 0.0
        elif need < g_floor:                             # (a speed no steady drive holds: the nearer of 0 and the floor's)
            u = m.floor if need >= DIP * g_floor else 0.0
        else:
            u = 1.0 if need >= 1.0 else m.drive(need)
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
    wt = math.sqrt(min(max(target, 0.0), 1.0))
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
    """The drive requests of the inverse over `seconds` for `target(t)`: the target is read `model.delay + lead` s ahead (the command reaches
    the motion that much later). A known rhythm only: the shaker has no preview."""
    inverse = ErmInverse(model, dt, gain)
    shift = model.delay + lead
    return [inverse.step(target(k * dt + shift)) for k in range(int(round(seconds / dt)))]


def play(model, drive, dt=DT):
    """The model's envelope (c x speed squared) for the drive requests, per `dt` (the command's delay is not in it)."""
    w, out = 0.0, []
    for u in drive:
        w = model.step(w, u, dt)
        out.append(model.envelope(w))
    return out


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


# -- the iterative learning --

LAG_SEARCH = (-0.05, 0.25, 0.005)   # s: a measured envelope's lateness against the target, searched (within half a period of the rhythm: a lag is no more than that)


def measure_trial(t, env, c, t0, rate, low=TARGET_LOW, high=TARGET_HIGH):
    """One recorded trial of the rhythm started at run time `t0`: frames (t, envelope) and c (the envelope at full vibration).
    Returns {'depth' (1 - min/max of the settled part, from half a cycle in), 'lag' (s the envelope is late against the target: where
    its error is least), 'err' (RMS error against the target at no shift, in shares of the full vibration), 'n'} or None
    where there are too few frames."""
    import numpy as np
    t, env = np.asarray(t, float), np.asarray(env, float)
    keep = t - t0 >= 0.5 / rate
    t, a = t[keep], env[keep] / c
    if len(t) < 8:
        return None
    a = np.convolve(a, np.ones(3) / 3.0, mode='same')[1:-1]
    t = t[1:-1]
    target = rhythm(rate, low, high)
    want = lambda s: np.asarray([target(x - t0 - s) for x in t])
    lags = np.arange(max(LAG_SEARCH[0], -0.3 / rate), min(LAG_SEARCH[1], 0.45 / rate) + 1e-9, LAG_SEARCH[2])
    errs = [float(np.sqrt(((a - want(s)) ** 2).mean())) for s in lags]
    return {'depth': depth_of(list(np.maximum(a, 0.0))), 'lag': float(lags[int(np.argmin(errs))]),
            'err': float(np.sqrt(((a - want(0.0)) ** 2).mean())), 'n': len(t)}


def ilc_update(lead, gain, trial, low=TARGET_LOW, high=TARGET_HIGH):
    """The next (lead, gain) from a trial's measurement: the lead moves by the lateness; the gain by how short of (or over) the target's depth
    the trial's was (more gain: a harder drive)."""
    wanted = 1.0 - low / high
    ratio = min(max(wanted / max(trial['depth'], 0.05), 0.6), 1.6)
    return (min(max(lead + trial['lag'], LEAD_RANGE[0]), LEAD_RANGE[1]),
            min(max(gain * ratio, GAIN_RANGE[0]), GAIN_RANGE[1]))
