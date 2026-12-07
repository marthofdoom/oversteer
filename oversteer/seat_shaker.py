"""Seat shaker, layer 1 and the output mapping: the vibration a car puts through the seat, made from telemetry (pure, no
I/O: seat_shaker_process is the process and the device around it).

    Sample --update()--> Synth --render(n)--> waveform (rate Hz) --ErmMapper.feed()--> (strong, weak) magnitudes 0..1

What is synthesised, and why (reality is the baseline; the pad's motors only decide how much of it is delivered):
- Engine: a 4-stroke engine fires cylinders / 2 times per revolution, so the fundamental is f = rpm / 60 * cylinders / 2
  (Sample.cylinders where sent, Forza; else 4), with its 2nd harmonic. Amplitude grows with the load: engine torque
  over the largest seen where the game sends it, else throttle x a torque curve that falls off at the rev ends. A
  floor keeps it felt on a closed throttle (engine braking is still the engine), and rises at idle, where the engine
  is rough: an idle lope (uneven firing, ~2.7 Hz). A gear change is a decaying 32 Hz thump (the driveline's torque
  step); the rev limiter cuts fuel and spark ~11 times a second (the amplitude gate).
- Traction, in units of the tyre's own peak (1 = at the limit, so the figures of every game mean the same):
  wheelspin (a driven wheel faster than the ground: shudder, 38 Hz), lock-up (a wheel slower than the ground under the
  brake: judder, 17 Hz), ABS (the game's flag: 14 Hz on/off pulses), sliding (slip angle past the peak: broadband
  scrub noise, only at speed), and the road (Forza's surface_rumble, noise).
  Sources: ACR wheel_rot x radius against the speed (the radius learnt from free rolling: none until then), tyre_slip_angle; Forza
  slip_ratio / slip_angle / combined_slip, already normalised (slip_kind 'normalised': 1 at the peak); RBR
  wheels_speed (the speed the wheels read, wheelspin included) against speed. Raw slip ratios are divided by
  PEAK_RATIO, raw angles (rad) by PEAK_ANGLE. A channel a game lacks is skipped (None-safe).
- Band split: below SPLIT_HZ goes to the strong (heavy, slow) motor, above it to the weak (light, fast) one. Each
  band's amplitude is the root mean square of the band times sqrt 2 (the amplitude of the sine of that power)."""
import math

RATE = 1000.0                    # Hz of the waveform: enough for the pad; render() takes any rate (48 kHz for audio)
PEAK_RATIO = 0.15                # raw slip ratio at a tyre's peak force
PEAK_ANGLE = 0.12                # rad (about 7 degrees): raw slip angle at the peak
V_FLOOR = 3.0                    # m/s: slip ratio's denominator never smaller (a launch is not an infinite ratio)
RADIUS_RANGE = (0.2, 0.45)
SPLIT_HZ = 80.0
ERM_START = 0.20                 # magnitude a pad's motor needs to turn at all (xpad: ~13000 of 65535)
ERM_FLOOR = 0.08                 # below this amplitude: off
RPM_ALIVE = 300.0                # below: the engine is not running
IDLE_DEFAULT = 900.0
CYLINDERS_DEFAULT = 4

ENGINE_PEAK = 0.55               # waveform amplitude (1 = the full range of a motor) of full load
TRACTION_PEAK = 0.8

# What a Sample must carry for the synth (Frame is those and nothing else, cheap to send to the shaker process)
FIELDS = ('rpm', 'max_rpm', 'idle_rpm', 'throttle', 'brake', 'gear', 'speed', 'drivetrain', 'cylinders', 'torque',
          'running', 'handbrake', 'wheel_rot', 'wheels_speed', 'slip_ratio', 'slip_kind', 'slip_angle',
          'tyre_slip_angle', 'tyre_slip_ratio', 'combined_slip', 'surface_rumble', 'abs_active', 'car', 'yaw_rate', 'steer')


class Frame:
    """The FIELDS of a Sample (None where it has none)."""
    __slots__ = FIELDS

    def __init__(self, values=None):
        for name, value in zip(FIELDS, values or ()):
            setattr(self, name, value)
        for name in FIELDS[len(values or ()):]:
            setattr(self, name, None)


def frame_of(sample):
    """The tuple of a Sample's FIELDS, to send; Frame(tuple) on the other side."""
    return tuple(getattr(sample, name, None) for name in FIELDS)


def _num(x):
    return x if isinstance(x, (int, float)) and math.isfinite(x) else None


def _worst(values, key=abs):
    """The largest of a per-wheel tuple's numbers (None where there are none)."""
    best = None
    for v in values or ():
        v = _num(v)
        if v is not None and (best is None or key(v) > key(best)):
            best = v
    return best


def _sat(x):
    return 0.0 if x <= 0.0 else 1.0 if x >= 1.0 else x


class Synth:
    """The seat's vibration from a stream of Samples. update() takes the newest; render(n) makes the next n points."""

    def __init__(self, rate=RATE):
        self.rate = float(rate)
        self.engine_level = 1.0
        self.traction_level = 1.0
        self._radius = [None] * 4
        self._car = None
        self._reset_car()
        self._gear = None
        self._thump = 0.0                  # the gear change's thump: its amplitude now (decays while rendering)
        self._thump_t = 0.0
        # targets (set by update), the smoothed values (moved by render)
        self.engine_hz = 0.0               # Hz: the firing frequency now
        self.target = {'hz': 0.0, 'engine': 0.0, 'spin': 0.0, 'lock': 0.0, 'abs': 0.0, 'slide': 0.0, 'road': 0.0}
        self._now = dict(self.target)
        self.idleness = 0.0
        self.limiter = False
        self._phase = {'engine': 0.0, 'spin': 0.0, 'lock': 0.0, 'abs': 0.0, 'lope': 0.0, 'limit': 0.0}
        self._noise = 0x2545F491
        self._lp = 0.0
        self.traction = {'spin': 0.0, 'lock': 0.0, 'slide': 0.0}      # the last update's units of peak (diagnostics)
        # What the last render() block was made of, for an output that plays frequencies itself (seat_shaker_hd): the
        # firing frequency (Hz), the block's mean engine amplitude (lope and limiter cut included), the gear thump's
        # and each traction part's amplitude, all with their levels applied
        self.parts = {'hz': 0.0, 'engine': 0.0, 'thump': 0.0, 'spin': 0.0, 'lock': 0.0, 'abs': 0.0, 'slide': 0.0, 'road': 0.0}
        # The speeds behind the traction parts (m/s; the last update's): the ground's under the car, the surface speed
        # of a spinning driven wheel (ground + slip; 0: none spins) and of a braked wheel past its peak (ground - slip;
        # 0: none, or it stands still), and the lock-and-release cycle's rate (Hz; None: none measured)
        self.motion = {'ground': 0.0, 'spinning': 0.0, 'braked': 0.0, 'lock_rate': None}

    def _reset_car(self):
        """What was learnt about the last car (its radius, torque, rpm range, limiter) does not carry to another."""
        self._radius = [None] * 4
        self._torque_max = 0.0
        self._rpm_max = 0.0
        self._rpm_min = None
        self._limit = None                 # the limiter's rpm, learnt from cuts where the game sends no max_rpm
        self._peaks = []                   # rpm of the recent cuts: a fall from a peak with the throttle held, no gear change
        self._peak = 0.0
        self._gear_at = -1e9
        self._clock = 0.0
        self._locked, self._lock_at, self._lock_rate = False, None, None

    def set_levels(self, engine, traction):
        """Each 0..1 (the settings' % / 100)."""
        self.engine_level = min(max(float(engine), 0.0), 1.0)
        self.traction_level = min(max(float(traction), 0.0), 1.0)

    # -- Sample -> targets --

    def update(self, s):
        """Take a Sample or Frame (None: silence: nothing arriving, a menu or a pause)."""
        t = self.target
        if s is None or getattr(s, 'running', None) is False:
            for k in t:
                t[k] = 0.0
            self.engine_hz = 0.0
            self.traction = dict.fromkeys(self.traction, 0.0)
            self.motion = {'ground': 0.0, 'spinning': 0.0, 'braked': 0.0, 'lock_rate': None}
            self.limiter = False
            self._gear = None
            return
        car = getattr(s, 'car', None)
        if car != self._car:
            if self._car is not None:
                self._reset_car()
            self._car = car
        self._engine(s)
        self._traction(s)

    def _learn_limit(self, rpm, throttle, gear):
        """A game that sends no max_rpm (RBR): the limiter is where the rpm is cut again and again with the throttle
        held and no gear change: three cuts within 1 % of each other."""
        if throttle > 0.9 and rpm >= self._peak:
            self._peak = rpm
        elif self._peak > 0.0:
            if throttle > 0.9 and rpm < 0.99 * self._peak and gear == self._gear and self._clock - self._gear_at > 0.5:
                self._peaks = (self._peaks + [self._peak])[-3:]
                if len(self._peaks) == 3 and max(self._peaks) < 1.01 * min(self._peaks):
                    self._limit = sum(self._peaks) / 3.0
            self._peak = 0.0

    def _engine(self, s):
        t = self.target
        rpm = _num(getattr(s, 'rpm', None))
        if rpm is None or rpm < RPM_ALIVE:
            t['hz'] = t['engine'] = 0.0
            self.engine_hz = 0.0
            self.limiter = False
            self._gear = getattr(s, 'gear', None)
            return
        self._rpm_max = max(self._rpm_max, rpm)
        self._rpm_min = rpm if self._rpm_min is None else min(self._rpm_min, rpm)
        max_rpm = _num(getattr(s, 'max_rpm', None))
        throttle0 = _num(getattr(s, 'throttle', None)) or 0.0
        if not (max_rpm and max_rpm > 1000.0):
            self._learn_limit(rpm, throttle0, getattr(s, 'gear', None))
        limit = max_rpm if max_rpm and max_rpm > 1000.0 else self._limit
        top = limit or (self._rpm_max if self._rpm_max > 3000.0 else None)
        idle = _num(getattr(s, 'idle_rpm', None)) or (self._rpm_min if self._rpm_min and self._rpm_min < 1500.0 else IDLE_DEFAULT)
        cylinders = _num(getattr(s, 'cylinders', None))
        cylinders = cylinders if cylinders and 1 <= cylinders <= 16 else CYLINDERS_DEFAULT
        throttle = _num(getattr(s, 'throttle', None)) or 0.0
        frac = min(rpm / top, 1.0) if top else min(rpm / 8000.0, 1.0)
        torque = _num(getattr(s, 'torque', None))
        if torque is not None and torque > 0.0:
            self._torque_max = max(self._torque_max, torque, 50.0)
            load = min(torque / self._torque_max, 1.0)
        elif torque is not None:
            load = 0.0
        else:
            curve = 0.55 + 0.45 * math.sin(math.pi * min(max((rpm - idle) / max(top - idle, 1.0), 0.0), 1.0)) if top else 0.8
            load = throttle * curve
        self.idleness = _sat(1.0 - (rpm - idle) / (0.35 * idle)) if rpm < 1.35 * idle else 0.0
        t['hz'] = rpm / 60.0 * cylinders / 2.0
        t['engine'] = (0.06 + 0.14 * self.idleness + 0.08 * frac + 0.40 * load) / 0.72 * ENGINE_PEAK
        self.limiter = bool(limit and rpm >= 0.985 * limit and throttle > 0.8)
        gear = getattr(s, 'gear', None)
        if self._gear is not None and gear is not None and gear != self._gear:
            self._thump, self._thump_t = 0.9, 0.0
            self._gear_at = self._clock
        self._gear = gear
        self.engine_hz = t['hz']

    def _traction(self, s):
        t = self.target
        v = _num(getattr(s, 'speed', None))
        throttle = _num(getattr(s, 'throttle', None)) or 0.0
        brake = max(_num(getattr(s, 'brake', None)) or 0.0, _num(getattr(s, 'handbrake', None)) or 0.0)   # (a handbrake locks too)
        spin = lock = slide = 0.0
        units = self._slip_units(s, v, throttle, brake)         # per wheel, signed (+ spin, - lock), units of peak
        if units:
            drive = getattr(s, 'drivetrain', None)
            driven = (0, 1) if drive == 'fwd' else (2, 3) if drive == 'rwd' else (0, 1, 2, 3)
            for i in driven:
                if i < len(units) and units[i] is not None:
                    spin = max(spin, units[i])
            if brake > 0.05 and v is not None and v > V_FLOOR:
                lock = max([0.0] + [-u for u in units if u is not None])
        angle = self._angle_units(s)
        if angle is not None and v is not None:
            slide = angle * _sat((v - 2.0) / 6.0)                # no scrub standing still
        self.traction = {'spin': spin, 'lock': lock, 'slide': slide}
        ground = max(v or 0.0, 0.0)
        self.motion = {'ground': ground,
                       'spinning': ground + spin * PEAK_RATIO * max(ground, V_FLOOR) if spin > 0.0 else 0.0,
                       'braked': ground * (1.0 - min(lock * PEAK_RATIO, 1.0)) if lock > 0.0 else 0.0,
                       'lock_rate': self._lock_cycle(lock)}
        t['spin'] = _sat((spin - 1.0) / 1.5) * TRACTION_PEAK
        t['lock'] = _sat((lock - 1.0) / 1.5) * TRACTION_PEAK * 0.8
        t['slide'] = _sat((slide - 1.0) / 1.5) * TRACTION_PEAK * 0.7
        t['abs'] = 0.5 if getattr(s, 'abs_active', None) is True else 0.0
        rumble = _worst(getattr(s, 'surface_rumble', None)) if isinstance(getattr(s, 'surface_rumble', None), (tuple, list)) \
            else _num(getattr(s, 'surface_rumble', None))
        t['road'] = _sat(abs(rumble or 0.0)) * 0.35 * _sat(((v or 0.0) - 1.0) / 5.0)

    def _lock_cycle(self, lock):
        """The rate (Hz) at which a braked wheel locks and is released again (ABS, or the driver's own pumping), from
        the times it passes its peak: the last full cycle, where it is 4 to 25 Hz and not older than 0.3 s; else None."""
        locked = lock > 1.0
        if locked and not self._locked:
            period = self._clock - self._lock_at if self._lock_at is not None else 0.0
            self._lock_rate = 1.0 / period if 0.04 <= period <= 0.25 else None
            self._lock_at = self._clock
        self._locked = locked
        if self._lock_at is None or self._clock - self._lock_at > 0.3:
            self._lock_rate = None
        return self._lock_rate

    def _slip_units(self, s, v, throttle, brake):
        """Per wheel FL, FR, RL, RR (or one for all): slip ratio in units of the peak, + wheelspin, - lock; None where
        the game gives none."""
        ratio = getattr(s, 'slip_ratio', None)
        if isinstance(ratio, (tuple, list)) and len(ratio) == 4:
            scale = 1.0 if getattr(s, 'slip_kind', None) == 'normalised' else 1.0 / PEAK_RATIO
            return [None if _num(r) is None else r * scale for r in ratio]
        ratio = getattr(s, 'tyre_slip_ratio', None)             # the game's own, raw (ACR): + wheelspin, - lock
        if isinstance(ratio, (tuple, list)) and len(ratio) == 4:
            return [None if _num(r) is None else r / PEAK_RATIO for r in ratio]
        rot = getattr(s, 'wheel_rot', None)
        if v is not None and isinstance(rot, (tuple, list)) and len(rot) == 4:
            free = throttle < 0.03 and brake < 0.03 and not getattr(s, 'handbrake', None) and v > 6.0
            out = []
            for i, w in enumerate(rot):
                w = _num(w)
                if w is None:
                    out.append(None)
                    continue
                if free and abs(w) > 1.0:
                    r = v / abs(w)
                    if RADIUS_RANGE[0] <= r <= RADIUS_RANGE[1]:
                        self._radius[i] = r if self._radius[i] is None else self._radius[i] + 0.02 * (r - self._radius[i])
                radius = self._radius[i]
                if radius is None:                              # (not learnt yet: no ratio rather than a wrong one)
                    out.append(None)
                    continue
                out.append((abs(w) * radius - v) / max(v, V_FLOOR) / PEAK_RATIO)
            for a, b in ((0, 1), (2, 3)):                       # an axle's mean: in a corner the outer wheel runs fast
                if out[a] is not None and out[b] is not None:
                    out[a] = out[b] = 0.5 * (out[a] + out[b])
            return out
        wheels = _num(getattr(s, 'wheels_speed', None))
        if v is not None and wheels is not None:
            u = (wheels - v) / max(v, V_FLOOR) / PEAK_RATIO
            if u < 0.0:                    # slower than the ground: a lock-up only on the brake and in a straight line;
                yaw, steer = _num(getattr(s, 'yaw_rate', None)), _num(getattr(s, 'steer', None))   # sideways on gravel, it is the slide
                if brake < 0.3 or (yaw is not None and abs(yaw) > 0.3) or (steer is not None and abs(steer) > 0.5):
                    u = 0.0
            return [u] * 4
        return None

    @staticmethod
    def _angle_units(s):
        """The worst slip angle (or the game's combined slip) in units of the peak; None where there is none."""
        normalised = getattr(s, 'slip_kind', None) == 'normalised'
        angle = _worst(getattr(s, 'slip_angle', None))
        if angle is not None:
            return abs(angle) if normalised else abs(angle) / PEAK_ANGLE
        combined = _worst(getattr(s, 'combined_slip', None))
        if combined is not None and normalised:
            return abs(combined)
        raw = _worst(getattr(s, 'tyre_slip_angle', None))
        return None if raw is None else abs(raw) / PEAK_ANGLE

    # -- targets -> waveform --

    def _rand(self):
        x = self._noise
        x ^= (x << 13) & 0xFFFFFFFF
        x ^= x >> 17
        x ^= (x << 5) & 0xFFFFFFFF
        self._noise = x
        return x / 2147483648.0 - 1.0

    def render(self, n):
        """The next n points of the waveform (rate Hz): engine and traction, each at its level, about -1..1."""
        dt = 1.0 / self.rate
        k = 1.0 - math.exp(-dt / 0.02)                            # amplitudes' smoothing, 20 ms
        kf = 1.0 - math.exp(-dt / 0.03)                           # the firing frequency's, 30 ms
        kn = 1.0 - math.exp(-dt / 0.0012)                         # the scrub noise's low-pass (~130 Hz)
        now, tgt, ph = self._now, self.target, self._phase
        self._clock += n * dt
        tau = 2.0 * math.pi
        out = []
        amp_sum = 0.0
        for _ in range(n):
            for key in ('engine', 'spin', 'lock', 'abs', 'slide', 'road'):
                now[key] += (tgt[key] - now[key]) * k
            now['hz'] += (tgt['hz'] - now['hz']) * kf
            hz = min(now['hz'], 0.45 * self.rate)
            for key, f in (('engine', hz), ('spin', 38.0), ('lock', 17.0), ('abs', 14.0), ('lope', 2.7), ('limit', 11.0)):
                ph[key] = (ph[key] + tau * f * dt) % tau
            amp = now['engine']
            if self.idleness > 0.0:
                amp *= 1.0 - 0.28 * self.idleness * (0.5 + 0.5 * math.sin(ph['lope']))
            if self.limiter:
                amp *= 1.0 if ph['limit'] < 0.55 * tau else 0.15
            amp_sum += amp
            wave = math.sin(ph['engine'])
            if 2.0 * hz < 0.45 * self.rate:
                wave = (wave + 0.4 * math.sin(2.0 * ph['engine'] + 0.6)) / 1.2
            engine = amp * wave
            if self._thump > 0.01:
                self._thump_t += dt
                self._thump *= math.exp(-dt / 0.11)
                engine += self._thump * math.sin(tau * 32.0 * self._thump_t) * ENGINE_PEAK
            noise = self._rand()
            self._lp += (noise - self._lp) * kn
            traction = (now['spin'] * math.sin(ph['spin']) + now['lock'] * math.sin(ph['lock'])
                        + now['abs'] * (1.0 if math.sin(ph['abs']) > 0.0 else -1.0)
                        + now['slide'] * self._lp * 4.0 + now['road'] * noise)
            out.append(engine * self.engine_level + traction * self.traction_level)
        if n > 0:
            el, tl = self.engine_level, self.traction_level
            self.parts = {'hz': now['hz'], 'engine': amp_sum / n * el,
                          'thump': self._thump * ENGINE_PEAK * el if self._thump > 0.01 else 0.0,
                          'spin': now['spin'] * tl, 'lock': now['lock'] * tl, 'abs': now['abs'] * tl,
                          'slide': now['slide'] * tl, 'road': now['road'] * tl,
                          'v_spinning': self.motion['spinning'], 'v_braked': self.motion['braked'],
                          'lock_rate': self.motion['lock_rate']}
        return out


class _Biquad:
    """A 2nd-order Butterworth section (low or high pass) by the bilinear transform."""

    def __init__(self, hz, rate, high):
        k = math.tan(math.pi * hz / rate)
        q = 1.0 / math.sqrt(2.0)
        norm = 1.0 / (1.0 + k / q + k * k)
        self.b0 = (1.0 if high else k * k) * norm
        self.b1 = (-2.0 if high else 2.0) * self.b0
        self.b2 = self.b0
        self.a1 = 2.0 * (k * k - 1.0) * norm
        self.a2 = (1.0 - k / q + k * k) * norm
        self.z1 = self.z2 = 0.0

    def __call__(self, x):
        y = self.b0 * x + self.z1
        self.z1 = self.b1 * x - self.a1 * y + self.z2
        self.z2 = self.b2 * x - self.a2 * y
        return y


class ErmMapper:
    """The waveform to an ERM pad's two motors, magnitude only: strong (heavy rotor: slow) below SPLIT_HZ, weak
    (light rotor: fast) above, by a Linkwitz-Riley 4th-order split (two cascaded Butterworth sections each side: -6 dB
    at SPLIT_HZ, the two bands sum flat). Each band's amplitude is its smoothed power's root x sqrt 2; ERM_START lifts
    the small values over the motor's stall (nothing below ERM_FLOOR, with a hysteresis so a motor does not chatter)."""

    STEPS = 32                  # magnitudes are quantised to 1/STEPS: a change smaller than that is not sent
    HYSTERESIS = 0.7            # a motor that is on stays on down to this share of ERM_FLOOR

    def __init__(self, rate=RATE, split=SPLIT_HZ, window=0.04):
        self.k = 1.0 - math.exp(-1.0 / (window * rate))
        self.low = (_Biquad(split, rate, False), _Biquad(split, rate, False))
        self.high = (_Biquad(split, rate, True), _Biquad(split, rate, True))
        self.p = [0.0, 0.0]
        self._on = [False, False]

    def feed(self, block):
        """Take a block of the waveform; (strong, weak) amplitudes 0..1 after it (before the stall lift)."""
        k, p = self.k, self.p
        l1, l2, h1, h2 = self.low[0], self.low[1], self.high[0], self.high[1]
        for x in block:
            low = l2(l1(x))
            high = h2(h1(x))
            p[0] += (low * low - p[0]) * k
            p[1] += (high * high - p[1]) * k
        return min(math.sqrt(2.0 * p[0]), 1.0), min(math.sqrt(2.0 * p[1]), 1.0)

    @classmethod
    def magnitude(cls, amplitude, on=False):
        """One band's amplitude to the motor's magnitude 0..1: off below ERM_FLOOR (`on`: a motor already running goes
        off only below HYSTERESIS of it), else ERM_START up to 1, quantised."""
        if amplitude < ERM_FLOOR * (cls.HYSTERESIS if on else 1.0):
            return 0.0
        m = ERM_START + (1.0 - ERM_START) * min(amplitude, 1.0)
        return round(m * cls.STEPS) / cls.STEPS

    def magnitudes(self, strong, weak):
        """(strong, weak) amplitudes to the two motors' magnitudes, with this mapper's hysteresis state."""
        out = [self.magnitude(a, self._on[i]) for i, a in enumerate((strong, weak))]
        self._on = [m > 0.0 for m in out]
        return out[0], out[1]
