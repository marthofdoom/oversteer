"""Seat shaker, layer 1 and the output mapping: the vibration a car puts through the seat, made from telemetry (pure, no
I/O: seat_shaker_process is the process and the device around it).

    Sample --update()--> Synth --render(n)--> waveform (rate Hz) --ErmMapper.feed()--> (strong, weak) magnitudes 0..1

What is synthesised, and why (reality is the baseline; the pad's motors only decide how much of it is delivered):
- Engine: a 4-stroke engine fires cylinders / 2 times per revolution, so the fundamental is f = rpm / 60 * cylinders / 2
  (Sample.cylinders where sent, Forza; else 4), with its 2nd harmonic. Amplitude grows with the load: engine torque
  over the largest seen where the game sends it, else throttle x a torque curve that falls off at the rev ends. A
  floor keeps it felt on a closed throttle (engine braking is still the engine), and rises at idle, where the engine
  is rough: an idle lope (uneven firing, ~2.7 Hz). A gear change is a decaying 32 Hz clunk (the driveline's torque
  step) played at every gear change, fixed (_Shifts: a size estimate is used only where seat_shaker_games shows it to track
  the game's own jolt: none does today), with a decaying ~4.5 Hz driveline surge where the data shows the ring; a throttle
  reversal is a smaller lash clunk likewise; the rev limiter cuts fuel and spark ~11
  times a second (the amplitude gate).
- Traction, in units of the tyre's own peak (1 = at the limit, so the figures of every game mean the same):
  wheelspin (a driven wheel faster than the ground: shudder, 38 Hz), lock-up (a wheel slower than the ground under the
  brake: judder, 17 Hz), ABS (the game's flag: 14 Hz on/off pulses), sliding (slip angle past the peak: broadband
  scrub noise, only at speed), and the road (Forza's surface_rumble, noise).
  Sources: ACR wheel_rot x radius against the speed (the radius learnt from free rolling: none until then), tyre_slip_angle; Forza
  slip_ratio / slip_angle / combined_slip, already normalised (slip_kind 'normalised': 1 at the peak); RBR
  wheels_speed (the speed the wheels read, wheelspin included) against speed, and a slip angle derived from vel, yaw rate and steer. Raw slip ratios are divided by
  PEAK_RATIO, raw angles (rad) by PEAK_ANGLE. A channel a game lacks is skipped (None-safe).
- Band split: below SPLIT_HZ goes to the strong (heavy, slow) motor, above it to the weak (light, fast) one. Each
  band's amplitude is the root mean square of the band times sqrt 2 (the amplitude of the sine of that power)."""
import functools
import math
import time
from collections import deque
from statistics import median

from .seat_shaker_games import game_entry

RATE = 1000.0                    # Hz of the waveform: enough for the pad; render() takes any rate (48 kHz for audio)
PEAK_RATIO = 0.15                # raw slip ratio at a tyre's peak force
PEAK_ANGLE = 0.12                # rad (about 7 degrees): raw slip angle at the peak
V_FLOOR = 3.0                    # m/s: slip ratio's denominator never smaller (a launch is not an infinite ratio)
RADIUS_RANGE = (0.2, 0.45)
LOW_WHEELS = 5.0                 # m/s of wheel speed below which RBR's segment counter is read for its spread only
TIMING_SIGMA = 0.41              # steps: the sigma of a window's length, two edges each timed to one step
SPLIT_HZ = 80.0
ERM_START = 0.20                 # magnitude a pad's motor needs to turn at all (xpad: ~13000 of 65535)
# Per-device feel threshold of a motor (0 strong, 1 weak), keyed (vendor, product, motor); anything not listed: ERM_START.
ERM_STARTS = {
    # DualShock 4 (v1, v2) strong motor: steps of 0.15 to 0.80 played on the chair on 2026-12-07; 0.35 is the first that
    # turns it, 0.45 to 0.80 is the range felt. Its weak motor is barely noticeable and unmeasured: the default.
    (0x054c, 0x05c4, 0): 0.45,
    (0x054c, 0x09cc, 0): 0.45,
}


def erm_start(ids, motor, measured=None):
    """The magnitude where `motor` of the device `ids` (vendor, product; None unknown) starts to be felt. `measured`:
    that unit's own starts as its calibration found them ((strong, weak), None where a motor was not measured:
    seat_shaker_cal.erm_starts), which come first."""
    if measured is not None and measured[motor] is not None:
        return measured[motor]
    return ERM_STARTS.get((ids[0], ids[1], motor), ERM_START) if ids else ERM_START


# The response curve: what an amplitude (0..1, the synth's) delivers at the seat, the same on every calibrated
# actuator. In units of the feel threshold (FEEL_MG at the seat, seat_shaker_cal.seat: 1 is just felt):
# - the smallest amplitude delivers 1, and from there a straight line of one slope for every actuator of the rig, so
#   an amplitude is the same vibration whichever actuator plays it;
# - an actuator follows the line up to its knee, KNEE of the way from the threshold to the most it delivers (`top`);
# - above the knee the rest of the amplitudes go into the rest of its range by a logarithm that leaves the knee at
#   the line's slope and arrives at `top` exactly at amplitude 1: knee + c ln(1 + slope (x - x_knee) / c), c solved
#   for that. Nothing clips, the largest events still differ (the slope at 1 is not 0), and a step of amplitude is
#   nearer an equal ratio of vibration, which is how a vibration's strength is told apart (Weber's law). A tanh or an
#   exponential only approaches `top`: either some of the range is never used or the top is flat.
# The slope is the rig's strongest actuator's (feel_slope of its top): its knee is at the amplitude KNEE_AT. A
# weaker actuator has the same line and its knee earlier; one too strong to reach its knee by amplitude 1 plays the
# line alone. An actuator that never reaches the threshold plays its most.
FEEL_MG = 100.0                  # mg (3-axis RMS at the seat): the least that is felt (the user's figure, 2026-12-08); flat over
                                 # frequency: Verrillo's Pacinian curve converted to acceleration is about flat from 40 to 250 Hz
KNEE = 0.75                      # the share of an actuator's range above the threshold that is the straight line's
KNEE_AT = 0.67                  # the amplitude at which the rig's strongest actuator reaches its knee


def feel_slope(top):
    """The line's slope (thresholds per unit of amplitude) from the strongest actuator's `top` (its most over the
    threshold's level); None where it has no range."""
    return KNEE * (top - 1.0) / KNEE_AT if top and top > 1.0 else None


KNEE_SHARES = (0.5, 1.0)         # the share of the range played 1:1 is never under half (a calibration chooses within it: knee_share)


def knee_share(capability, demand):
    """The share of an output's range above the threshold that is played 1:1 with the telemetry: the highest level it
    delivers while still linear (`capability`, mg at the seat, from the phone) over the level the telemetry asks for at its
    p99 (`demand`, mg), clamped to KNEE_SHARES. 1.0: the output can deliver the demand linearly, no compression; under it the
    bottom `share` of the range is 1:1 and the rest is compressed into the headroom up to the output's most. None where
    either is unknown (the shipped KNEE then)."""
    if not (capability and demand and capability > 0 and demand > 0):
        return None
    return min(max(capability / demand, KNEE_SHARES[0]), KNEE_SHARES[1])


@functools.lru_cache(maxsize=512)
def _knee(top, slope, share=KNEE, xmax=1.0):
    """(amplitude at the knee, level there, c of the logarithm or None where the line alone fits under `top`). The logarithm
    ends at `top` at the amplitude `xmax` (1 where nothing over the device's range is asked for)."""
    level = 1.0 + share * (top - 1.0)
    at = (level - 1.0) / slope
    rest, span = top - level, slope * (xmax - at)
    if at >= xmax or rest <= 0.0 or span <= rest * (1.0 + 1e-9):
        return at, level, None
    low, high = 1e-9 * rest, rest
    while high * math.log1p(span / high) < rest:        # c ln(1 + span / c) rises with c, to span
        low, high = high, high * 2.0
    for _ in range(60):
        c = 0.5 * (low + high)
        low, high = (c, high) if c * math.log1p(span / c) < rest else (low, c)
    return at, level, 0.5 * (low + high)


SOFT_TOP = 0.1                  # the share of the range over the threshold that the line's last stretch before `top` is rounded over


def feel_curve(amplitude, top, slope=None, share=None, xmax=None):
    """What `amplitude` (0..1) delivers on an actuator whose most is `top`, both in thresholds (the text above):
    1 at 0, `top` at 1 at the most. `slope`: the rig's (feel_slope of its strongest actuator); None: this actuator's
    own. `share`: the linear share the calibration chose for this output (knee_share; None: KNEE). Monotonic, and
    continuous in value and slope at the knee (the logarithm leaves it with the line's slope and ends at `top`). `xmax`: the
    amplitude at which it ends there (the top of the demand, from 1 up: what the synth asks for over the device's range is
    compressed into the headroom, the bottom of the range staying 1:1; None: 1)."""
    if not top > 1.0:
        return top
    slope = slope or feel_slope(top)
    xm = max(xmax or 1.0, 1.0)
    x = min(max(amplitude, 0.0), xm)
    at, level, c = _knee(round(top, 4), round(slope, 4), round(share if share else KNEE, 4), round(xm, 4))
    if c is not None and x >= xm:
        return top
    if c is not None and x <= at:
        return min(1.0 + slope * x, top)                 # (the line below the knee: a logarithm follows, the top is not near)
    if c is None:
        # (no logarithm: the line reaches `top` before the end, as with a share of 1.0: it would have a corner there, so it is rounded
        # over SOFT_TOP of the range over the threshold either side of `top`: a parabola leaving the line at top - b with its slope and
        # arriving flat at `top` at top + b: continuous in value and slope, monotonic, never over `top`)
        v = 1.0 + slope * x
        b = SOFT_TOP * (top - 1.0)
        if v <= top - b:
            return v
        if v >= top + b:
            return top
        return v - (v - (top - b)) ** 2 / (4.0 * b)
    return min(level + c * math.log1p(slope * (x - at) / c), top)


def curve_top(curve, feel=None):
    """An ERM motor's most in thresholds, from its response curve (clean_curve). `feel`: the threshold in the curve's
    units (FEEL_MG for a calibration's, which is in mg at the seat); None: what the motor delivers at its start."""
    return curve[-1][1] / (feel or curve[0][1])


def curve_magnitude(curve, amplitude, slope=None, feel=None, share=None, xmax=None):
    """The magnitude at which a motor delivers `amplitude` (0..1) through the response curve above (feel_curve), from
    its measured response `curve`: ((magnitude, response), ...) from its start to 1.0, both rising. The response
    asked for is the threshold x feel_curve(amplitude) (`feel`, `slope`: curve_top, feel_curve), never under what
    the motor delivers at its start (one that is over the threshold from its first turn)."""
    want = max((feel or curve[0][1]) * feel_curve(amplitude, curve_top(curve, feel), slope, share, xmax), curve[0][1])
    if want >= curve[-1][1] * (1.0 - 1e-9):
        return next(m for m, r in curve if r >= curve[-1][1] * (1.0 - 1e-9))     # (the lowest magnitude that reaches the top: the same felt level, less heat)
    for (m0, r0), (m1, r1) in zip(curve, curve[1:]):
        if want <= r1:
            return m0 + (m1 - m0) * (want - r0) / (r1 - r0) if r1 > r0 else m0
    return curve[-1][0]


def clean_curve(points):
    """A response curve fit for curve_magnitude from ((magnitude, response), ...): sorted, the magnitudes in 0..1 and
    rising, the response made non-decreasing (a point under the one before is lifted to it); None where fewer than two
    points remain or the response does not rise at all."""
    out = []
    try:
        for m, r in sorted((float(m), float(r)) for m, r in points or ()):
            if not (0.0 < m <= 1.0 and math.isfinite(r) and r > 0.0) or (out and m <= out[-1][0]):
                continue
            out.append((m, max(r, out[-1][1]) if out else r))
    except (TypeError, ValueError):
        return None
    return tuple(out) if len(out) >= 2 and out[-1][1] > out[0][1] else None


ERM_FLOOR = 0.08                 # below this amplitude: off
RPM_ALIVE = 300.0                # below: the engine is not running
IDLE_DEFAULT = 900.0
IDLE_MIN = 400.0                 # rpm: above cranking
IDLE_RATE = 20.0                 # Hz of the settled samples kept
IDLE_KEEP = 240                  # settled idle samples kept; their median is the idle where the game sends none
IDLE_STEADY_S, IDLE_STEADY = 1.0, 0.05    # the rpm within this share over this long: settled
CYLINDERS_DEFAULT = 4

ENGINE_PEAK = 0.55               # waveform amplitude (1 = the full range of a motor) of full load
TRACTION_PEAK = 0.8


def engine_part(idleness, frac, load):
    """The engine part's amplitude (the engine's units) from the idle share, the rpm share and the load share, all 0..1."""
    return (0.06 + 0.14 * idleness + 0.08 * frac + 0.40 * load) / 0.72 * ENGINE_PEAK


# Where a real car puts each part: (seat, pedals) weights. The mono mix (pads, HD, an audio channel on 'both') is every
# part at 1, as before zones; docs/seat-shaker-physics.md gives the reasons.
ZONES = ('seat', 'pedals')
ZONE_WEIGHTS = {'engine': (1.0, 0.5), 'clunk': (1.0, 0.5), 'surge': (1.0, 0.3), 'spin': (1.0, 0.0), 'lock': (0.4, 1.0),
                'abs': (0.25, 1.0), 'slide': (1.0, 0.0), 'road': (1.0, 0.0)}
# The frequency each traction part is rendered at (render() below; slide and road are noise low-passed at about 130 Hz,
# weighted at half that): what a crossover weighs a part by where no physical carrier is known
TRACTION_HZ = {'spin': 38.0, 'lock': 17.0, 'abs': 14.0, 'slide': 65.0, 'road': 65.0}
ENGINE_PARTS = ('engine', 'clunk', 'surge')
TRACTION_PARTS = ('spin', 'lock', 'abs', 'slide', 'road')
PARTS = ENGINE_PARTS + TRACTION_PARTS
PAD_GATED = ('spin', 'lock', 'slide')
PAD_PARTS = ('pad_strong', 'pad_gate')      # the pad's own events (render_parts): the strong motor's wave, and how much of the plain spin, lock and slide parts the pad still plays (1 - the events' level)
TREAD = 0.030                    # m: a road tyre's tread pitch; assumed (about 64 blocks round 1.9 m), not from a checked source
BELIEVABLE = 20.0                # Hz: a tread frequency under this (hardly any speed) is not used
CLUNK_HZ = 32.0                  # the driveline's torque step (gear change, lash)
SURGE_HZ = 4.5                   # the surge's frequency and decay where the ring's own were not measured (3 to 6 Hz in real cars)
SURGE_TAU = 0.45                 # s: 2 to 3 visible cycles

# What a Sample must carry for the synth (Frame is those and nothing else, cheap to send to the shaker process)
FIELDS = ('rpm', 'max_rpm', 'idle_rpm', 'throttle', 'brake', 'gear', 'speed', 'drivetrain', 'cylinders', 'torque',
          'running', 'handbrake', 'wheel_rot', 'wheels_speed', 'slip_ratio', 'slip_kind', 'slip_angle',
          'tyre_slip_angle', 'tyre_slip_ratio', 'combined_slip', 'surface_rumble', 'abs_active', 'car', 'yaw_rate', 'steer',
          'clutch', 'accel', 'game', 'vel', 'tyre_contact', 'steps', 'susp', 'susp_norm', 'tyre_load', 'susp_vel',
          'tyre_fx', 'tyre_fy', 'power', 'pos', 'game_time', 'firing')


_LOCKS = {}


def _road_lock(car):
    """The road wheels' lock (rad, centre to full of steer -1..1) as the FFB engine takes it for RBR: the car table's steering
    wheel lock over its ratio, else RbrRack.ALIGN_LOCK."""
    if car not in _LOCKS:
        from . import car_data, ffb_carprops, ffb_engine
        entry = car_data.entry(car) if car is not None else None
        ratio = ffb_carprops.table_ratio(entry)
        _LOCKS[car] = math.radians(entry['steering_wheel_lock_deg']) / ratio if ratio else ffb_engine.RbrRack.ALIGN_LOCK
    return _LOCKS[car]


def pad_pitch(fire, order, top=None, knee=None, goal=None, switch=False):
    """The frequency the pad's engine wave plays for the true firing frequency `fire` with the engine order `order` and the redline's firing frequency `top`: the true one up to `knee`
    (the pad's level and ripple are as before any order there, the whole range of an engine that stays under it), over it knee x (fire / knee) ** p, p the order (<= 1) and no more
    than puts the redline at PAD_PITCH_TOP: continuous, rising, always inside the pad's low path (under the crossover), so the pad can carry what the Switch cannot reach.
    While the order moves to its goal (`goal`, the order chosen: default the order itself) p follows the move's progress, (1 - order) / (1 - goal), from 1 to that p: the pad glides
    with the Switch, it does not step. Order 1 (no Switch): the true frequency. `switch`: a Switch beside it (the engine law is on): even order 1 (the firing order itself)
    is compressed over `knee` into the pad's low path, or the pad would play nothing where the Switch's tone is over its crossover and the pad is what carries what the Switch's share leaves."""
    knee = PAD_PITCH_KNEE if knee is None else knee
    goal = order if goal is None else goal
    if fire <= knee or (not switch and (order >= 1.0 or goal >= 1.0)):
        return fire
    p = min(goal, 1.0)
    if top and top > knee * 1.01:
        p = min(p, math.log(PAD_PITCH_TOP / knee) / math.log(top / knee))
    progress = 1.0 if goal >= 1.0 else min(max((1.0 - order) / (1.0 - goal), 0.0), 1.0)
    return knee * (fire / knee) ** (1.0 - progress * (1.0 - p))


class _Segments:
    """RBR sends no wheel speed, but each tyre's currentSegment (0..7, the eighth of the turn on the road) counts its
    turns: the net change of the count over a window, per game step, is the wheel's rotation (rad/s, forward positive;
    marth's captures 2026-12-07: 4.07 changes per m/s of the packet's wheel speed, every wheel; the count rises on the
    left wheels and falls on the right ones going forward). Changes are signed modulo 8, so a wheel rocking across an
    edge at a standstill nets nothing and a packet that skips segments counts them all.
    A change is timed to one step (1/720 s), so a window of 4 changes at 20 m/s is good to 1.7 % of its length (0.4 %
    at 5 m/s), but the segments are not turned evenly (the tread's load and the suspension): the window is the whole turn
    (8 net segments) while that takes under MAX_S, shorter down to MIN_SPAN net segments as the wheel gets slower. A
    wheel that has stopped changing is read over the time since its last change once that is longer than the last
    interval: its rate falls as 1 / time."""
    MIN_SPAN, MAX_SPAN = 4, 8          # net segment changes averaged
    MAX_S = 0.1                        # the latency bound of a window longer than MIN_SPAN changes
    STEP_S = 1.0 / 720.0               # NGP's physics step, every one sent
    GAP = 12                           # steps lost between packets beyond which the count starts again
    KEEP = 48                          # changes remembered per wheel
    SIGN = (1, -1, 1, -1)              # FL, FR, RL, RR: forward is up on the left, down on the right
    FAST_CONFIRM = 1.15                # each of the newest two intervals must be this much quicker than the window's rate for them to lead it
    FAST_CAP = 1.5                     # and they lead it by no more than this: the window's rate bounds the level (the tread is not turned evenly)

    def __init__(self):
        self.last = None
        self.step = None
        self.pos = [0] * 4
        self.hist = [deque(maxlen=self.KEEP) for _ in range(4)]     # (step, net position) at each change
        self.error = [0.0] * 4          # each wheel's rate's relative sigma (timing)
        self.slack = [0.0] * 4          # and, for a wheel that has stopped changing, the rad/s of one segment more or less (else 0: a window from change to change counts exactly)

    def feed(self, contact, step):
        """Rotation (rad/s, forward positive) of FL, FR, RL, RR; None for a wheel before its history is long enough."""
        if not (isinstance(contact, (tuple, list)) and len(contact) == 4 and _num(step) is not None):
            return None
        if self.last is None or step < self.step or step - self.step > self.GAP:
            self.pos = [0] * 4
            self.hist = [deque(maxlen=self.KEEP) for _ in range(4)]
        else:
            for i in range(4):
                d = (contact[i] - self.last[i] + 4) % 8 - 4
                if d:
                    self.pos[i] += self.SIGN[i] * d
                    self.hist[i].append((step, self.pos[i]))
        self.last, self.step = tuple(contact), step
        out, errors, slack = [], [], []
        for h in self.hist:
            h = list(h)
            if len(h) < 2:
                out.append(None)
                errors.append(0.0)
                slack.append(0.0)
                continue
            top = len(h) - 1
            first = 0
            for j in range(top - 1, -1, -1):                   # the window: a turn of net change within MAX_S, or 4 net
                dp = abs(h[top][1] - h[j][1])
                if dp >= self.MAX_SPAN or (dp >= self.MIN_SPAN and (h[top][0] - h[j][0]) * self.STEP_S > self.MAX_S):
                    first = j
                    break
            up = h[top][1] >= h[first][1]
            last = max(range(first, top + 1), key=lambda k: (h[k][1] if up else -h[k][1], k))   # (rocking after it is not turning)
            net = abs(h[last][1] - h[first][1])
            span = max(h[last][0] - h[first][0], 1)
            idle = step - h[last][0]
            hold = 0.0
            if net < 2:
                rate = 0.0
            elif idle > 2.0 * span / net:                      # no net change within two intervals of its rate: it slows
                rate = min(net / span, net / (span + idle), 1.0 / idle)
                hold = 2.0 * math.pi / 8.0 / ((span + idle) * self.STEP_S)   # and it is known to a segment only
            else:
                rate = net / span
            sigma_span = span                                  # (the length the rate's timing error is relative to)
            if rate > 0.0 and not hold and len(h) >= 3:        # (a wheel that is speeding up: the newest two intervals lead the window, which lags an onset by up to MAX_S)
                d1, d2 = h[-1][1] - h[-2][1], h[-2][1] - h[-3][1]
                i1, i2 = h[-1][0] - h[-2][0], h[-2][0] - h[-3][0]
                if d1 == d2 == (1 if up else -1) and i1 > 0 and i2 > 0 and min(1.0 / i1, 1.0 / i2) > self.FAST_CONFIRM * rate:
                    rate = min(2.0 / (i1 + i2), self.FAST_CAP * rate)       # (confirmed by both intervals; the window still bounds the level)
                    sigma_span = i1 + i2                                  # (and it is only as good as two intervals: the error widens, so a coasting wheel's false spin is not read from it)
            out.append(math.copysign(rate / self.STEP_S, 1.0 if up else -1.0) * (2.0 * math.pi / 8.0))
            errors.append(TIMING_SIGMA / sigma_span)
            slack.append(hold)
        self.error, self.slack = errors, slack
        return out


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


# A traction part's level from the slip in units of the tyre's peak: a line from 1 (0) to SLIP_BEND (1, the old saturated level),
# then a logarithm that carries on rising: 1 + SLIP_A ln(1 + (x - SLIP_BEND) / SLIP_B). Sliding friction power keeps growing with
# the sliding speed (force x speed), and the perceived intensity of a vibration grows about logarithmically with its energy
# (Stevens, Weber-Fechner), so a wheel at 10 x the peak slip feels harder than one at 2.5 x, but each doubling adds the same, not
# more. Continuous in value and slope at the join (SLIP_A / SLIP_B = 1 / 1.5, the line's slope), monotonic, and SLIP_B is set so that
# 10 x the peak gives 1.5 x the old saturated level; SLIP_MAX is a safety bound far over anything real (1.85 there).
SLIP_BEND = 2.5
SLIP_B = 0.20747172
SLIP_A = SLIP_B / 1.5
SLIP_MAX = 100.0
# The pad's own events. A DualShock beside the Switch controller (or alone) plays wheelspin, lock-up and a slide apart on its own motors,
# in addition to the Switch's tread-frequency shares: each event's level from its slip in units of the tyre's peak is
# 1 - exp(-(x - 1) / PAD_TAU) up to 1.5 units (0 at the peak, 0.86 at 1.5, 0.33 at 1.1), then rises on to 1.0 at the top of what that
# kind's slip reaches in the recordings (PAD_TOP: its demand's p99.95, scripts/dev/shaker-demand.py) by the logarithm of the slip.
# The strongest event plays; the rhythm on it is the car's own: the slip itself (spin and lock: the driven or braked wheel's,
# glimpses of grip included), the sliding axle's load hop (slide).
PAD_TAU = 0.25
PAD_TOP = {'spin': 84.0, 'lock': 6.75, 'slide': 10.3}     # units of the peak: p99.95 of each kind's slip over 24 ACR and RBR captures (>1 unit)
ATTACK_S = 0.004                             # s: the amplitude smoothing's attack (the release is 20 ms): an onset reaches 63 % of its level within 4 ms
PAD_MARGIN = 1.02                            # the strong wave's over-run, so the smoothed level reaches the response curve's top exactly
# The traction events' strength from power. A slide, a lock-up or a wheelspin is friction dragging a tyre over the road: it dissipates
# the sum over the wheels of friction force x slip speed (W); the engine delivers torque x angular speed (W). One law gives the
# vibration amplitude of a power (its power follows the source's: the amplitude goes with the square root), and one physical anchor
# sets the level against the engine: slip power equal to the car's rated engine power plays as the engine at full load does
# (ENGINE_FULL, 0.41: what _engine plays at rated power, not ENGINE_PEAK), in FELT units at the seat. An output is levelled in felt
# units, not in acceleration: a pad's strong motor (about 33 Hz) feels the stronger for the same mg than the Switch (around 160 Hz),
# the sensation following velocity a / 2 pi f above 16 Hz (felt_weight, felt_ratio). So each output plays an event at the amplitude
# that feels as much as the engine's part of that power does at the engine's current playing frequency (engine_play_hz): the pad
# at PAD_EVENT_HZ, the Switch's plain parts at SWITCH_EVENT_HZ. The anchor is the engine at its rated power, not its power now: the
# engine part's own load shape (an idle floor, an rpm share) is not a square root of the power.
# Channels per game (docs/telemetry-channels.md), the friction force: ACR sends `tyre_fx` and `tyre_fy` per wheel: used as sent
# (past the peak |F| / Fz has a median of 0.79: no constant mu is assumed). RBR and FH6 send none: Newton's total, mass x |accel|
# (accel[0] longitudinal for spin and lock, accel[1] lateral for a slide), shared over the wheels past their peak by their load.
# Load: ACR and RBR `tyre_load`; FH6 none: the car's weight over four. Mass: the car table's `mass_kg` where it has the car (ACR,
# RBR), FH6 the mass ffb_forza.MassLearner derives from `power`, `rpm` and `pos`, else MASS_DEFAULT. Slip speed: spin and lock,
# the slip ratio in units x PEAK_RATIO x the ground speed (ACR `tyre_slip_ratio`, FH6 `slip_ratio`, RBR's wheel turning); slide, the
# slip angle in units x PEAK_ANGLE as an angle, v sin: ACR `tyre_slip_angle` and FH6 `slip_angle` per wheel, RBR derives the worse
# axle's only (all four wheels count at it, AXLE_SHARE). A frame with neither force nor acceleration: MU_PAST_PEAK x the load. FH6 sends both normalised (1 = the tyre's peak): the units
# are read as they are and converted with ACR's PEAK_RATIO and PEAK_ANGLE, an assumption that the same raw peaks hold there (FH6's
# own slip speeds are not sent). Rated power: FH6 sends `power`: the highest seen, no less than POWER_DEFAULT until full throttle has
# been held (a drive's first seconds); ACR and RBR the car table's torque curve (max torque x angular speed), else POWER_DEFAULT.
# Spin never dissipates more than the engine can deliver at the wheel (ETA x its power now). Where there is no ground speed the old
# logarithm of the slip plays (pad_level, slip_target).
GRAVITY = 9.81
MU_PAST_PEAK = 0.79              # |F| / Fz of ACR's tyres past their peak (median over its captures): the fallback where a frame has no force and no acceleration
MASS_DEFAULT = 1400.0            # kg: a car with no table entry and no learnt mass
POWER_DEFAULT = 150e3            # W: the rated power of a car with no table entry and no power channel
POWER_FLOOR = 50e3               # W: the rated power is never under this
ORDER_FADE_S = 0.3               # s: time constant of the pitch's move to the engine order once it is chosen (about 1 s to settle); the first update of a car snaps
PAD_PITCH_KNEE = 90.0            # Hz: the pad's wave plays the engine at its true firing frequency up to here (its level and ripple as before any order); over it the order lowers the pitch
PAD_PITCH_TOP = 100.0            # Hz: where the redline lands on the pad's wave (under the crossover: the pad's low path passes it)
LIMIT_GATE = 0.15                # the limiter's cut: the sent amplitude is this fraction of itself in the cut part of each cycle (LIMIT_HZ)
LIMIT_PIN = 0.005                # rpm within this share of the highest seen, with the throttle over LIMIT_THROTTLE for LIMIT_PIN_S, is the limiter (where a game's limit is not known)
LIMIT_THROTTLE = 0.9
LIMIT_PIN_S = 0.15
ABS_BRAKE = 0.5                  # brake over which ABS is looked for where a game sends no abs_active (FH6)
ABS_SPEED = 3.0                  # m/s
ABS_WINDOW_S = 0.5               # s over which the braked wheels' slip reversals are counted
ABS_REVERSALS = 4                # reversals of its direction within the window that say the slip oscillates around the peak (the packet rate folds a 15 to 25 Hz cycle, so sign and size flip packet to packet)
ABS_STEP = 0.2                   # a change of the braked slip (units of the peak) under this share of its level is not a reversal
ABS_CEIL = 2.5                   # units of the peak: a braked wheel slipping over this in the window is locked past the peak, not held around it by ABS
ABS_HOLD_S = 0.15                # s ABS stays on after its last evidence (a fold leaves gaps)
POWER_WINDOW_RANGE = 0.8         # the share of the redline's firing frequency the window's rpm must have reached for a weaker engine to be taken as one
POWER_WINDOW_S = 45.0           # s of full throttle over which a weaker engine than the rating is noticed (an engine swap down: POWER_STEP under it for the whole window)
FULL_THROTTLE_N = 100            # updates over 0.9 throttle after which the highest power seen is taken as the rating
ETA = 0.9                        # the driveline's share of the engine's power that reaches the wheels
ENGINE_FULL = engine_part(0.0, 1.0, 1.0)     # the engine part at full load and rpm, no idle term (what _engine plays at rated power): 0.41, ENGINE_PEAK is 0.55
AXLE_SHARE = 1.0                 # RBR sends the worse axle's slip only: the lateral force at its slip speed is an upper bound (the other axle slips less), half a lower one; a rally slide has both axles over the peak
SLIDE_ANGLE_MAX = 1.2            # rad: the slip angle's bound (tan), far over anything real


def power_amplitude(power, rated):
    """The amplitude (the engine's units) of a source of `power` W for an output that plays it like the engine: ENGINE_FULL at the
    car's `rated` engine power, the square root of the power's ratio elsewhere (the one physical anchor: slip power equal to the
    engine's power plays as the engine does, in felt units)."""
    if power <= 0.0 or rated <= 0.0:
        return 0.0
    return ENGINE_FULL * math.sqrt(power / rated)


# Felt units. A seated body feels a vibration of equal acceleration the less the higher its frequency: above about 16 Hz the sensation
# follows velocity, a / (2 pi f) (ISO 2631-1's Wk weighting falls about 1/f there; Morioka and Griffin 2006). A pad's strong motor
# (24 to 43 Hz) and the Switch controller (the engine at 41 to 300 Hz, events around 160 Hz) are therefore only comparable in felt
# units, mm/s at the seat, never in acceleration. The calibration's mg per unit at the output's playing frequency gives the
# acceleration; felt_weight and seat_felt turn it into felt units; felt_ratio is what an output plays of a part at one frequency
# to feel as much as the engine does at another.
FELT_CORNER_HZ = 16.0            # Hz: under it the sensation follows acceleration, over it velocity (the weighting's corner)
PAD_ENGINE_KEEP = 0.35           # the share of its level the pad's engine keeps under the strongest traction event (the Switch's ENGINE_KEEP: an event displaces the engine by its strength, never to a cutout)
PAD_DISPLACE_REF = 0.3           # a traction event of this amplitude (0..1) pushes the engine back all the way to PAD_ENGINE_KEEP
PAD_DISPLACE_S = 0.06            # s: the displacement follows an event's strength with this time constant
PAD_EVENT_HZ = 33.0              # Hz: the pad's strong motor playing an event (the seated calibration's 24 Hz at 0.45 to 43 Hz at 1.0, geometric mean)
SWITCH_EVENT_HZ = 160.0          # Hz: the Switch playing an event (the low resonance the events take, seat_shaker_hd.RESONANCE)
ENGINE_PLAY_HZ = (41.0, 300.0)   # Hz: what an output plays of the engine's firing frequency (seat_shaker_hd.ENGINE_HZ): above, the half order
EVENT_ANCHOR_HZ = PAD_EVENT_HZ   # Hz: the playing frequency the events' level is anchored at (the engine's part of the power, felt there): the constant reference the engine law levels the Switch's engine in
                                 # (EngineLaw.wanted_mg: felt units at PAD_EVENT_HZ at every rpm), so an event keeps its proportion to the engine at every rpm. None: the engine's own, engine_play_hz of its firing
                                 # frequency (it made an event relatively weaker the higher the rpm, as the law plays the engine at the same felt level at all of them)
ENGINE_HZ_DEFAULT = 110.0        # Hz: the engine's playing frequency where no engine runs (the range's geometric mean)


def felt_weight(hz):
    """The sensation of a vibration of 1 unit of acceleration at `hz` against one at the corner: 1 up to FELT_CORNER_HZ, then
    FELT_CORNER_HZ / hz (a / (2 pi f) is the velocity)."""
    return 1.0 if hz <= FELT_CORNER_HZ else FELT_CORNER_HZ / hz


def seat_felt(mg, hz):
    """Felt level (mm/s of equal sensation) of `mg` at the seat at `hz`: the velocity a / (2 pi f), f held at least at the corner
    (under it the sensation follows acceleration: the level stays that of the corner)."""
    return mg * 9.80665e-3 / (2.0 * math.pi * max(hz, FELT_CORNER_HZ)) * 1000.0


def felt_ratio(reference_hz, hz):
    """How many times the acceleration (and, with a linear output, the amplitude) a part at `hz` needs to feel as much as the
    same part at `reference_hz`: f / f_ref above the corner."""
    return felt_weight(reference_hz) / felt_weight(hz)


def engine_play_hz(hz):
    """The frequency an output plays the engine at: its firing frequency, the half order above ENGINE_PLAY_HZ[1], at least its bottom."""
    if not hz > 0.0:
        return ENGINE_HZ_DEFAULT
    while hz > ENGINE_PLAY_HZ[1]:
        hz *= 0.5
    return max(hz, ENGINE_PLAY_HZ[0])


def clean_firing(value, cylinders):
    """The engine's firing intervals over its cycle (two revolutions), as fractions that add up to 1, one per cylinder, in firing order: `value` (Sample.firing, a
    list of the crank angles between successive firings, any unit) where it has `cylinders` positive numbers, else even firing (1 / cylinders each). The hook for
    uneven engines (V twins, flat-plane V8s, 5 cylinders): the synth keeps it as Synth.firing; today's waveform is the even one at the mean firing
    frequency."""
    try:
        values = [float(v) for v in value]
        if len(values) == cylinders and all(math.isfinite(v) and v > 0.0 for v in values):
            total = sum(values)
            return tuple(v / total for v in values)
    except (TypeError, ValueError):
        pass
    return (1.0 / cylinders,) * int(cylinders)


def onset(x):
    """A traction event's onset from its slip in units of the peak: 0 at the peak, 0.86 at 1.5, 0.98 at 2 (PAD_TAU)."""
    return 0.0 if x <= 1.0 else 1.0 - math.exp(-(x - 1.0) / PAD_TAU)


WEAK_MIN, WEAK_ON, WEAK_OFF = 0.75, 0.35, 0.25   # the weak motor is used in its top quarter only: 0 or 0.75..1.0, a spin from level WEAK_ON (1.1 units) to WEAK_OFF
HOP_BAND = (0.5, 3.0)                        # Hz: the slide's load/travel fluctuation the strong motor can render
HOP_DEPTH = 0.6                              # the deepest dip of a slide's level with the axle unloaded
# The band's rms (N, m/s, m, travel share) under which a trace is flat and not a rhythm; a fifth or less of the slides' own p5 in
# marth's captures (tyre_load 750 N ACR / 480 N RBR, susp_vel 0.10 m/s RBR, susp 0.021 m ACR); susp_norm is in none of them: a guess
HOP_FLOOR = {'tyre_load': 200.0, 'susp_vel': 0.02, 'susp': 0.005, 'susp_norm': 0.02}


class WeakDrive:
    """The pad's weak motor's magnitude for a spin's level 0..1: 0 until WEAK_ON, then WEAK_MIN rising to 1.0 with the level
    (never between 0 and WEAK_MIN: only reliable in its top quarter), off again under WEAK_OFF."""

    def __init__(self):
        self.on = False

    def step(self, level, strength=1.0):
        """`strength`: the output's, which scales the drive within WEAK_MIN..1.0 (0: off); the level's threshold is not scaled."""
        self.on = level >= WEAK_ON or (self.on and level >= WEAK_OFF)
        if not self.on or strength <= 0.0:
            return 0.0
        drive = WEAK_MIN + (1.0 - WEAK_MIN) * _sat((level - WEAK_ON) / (1.0 - WEAK_ON)) * min(strength, 1.0)
        return round(drive * ErmMapper.STEPS) / ErmMapper.STEPS


def weak_motor(other, own):
    """The pad's weak motor's final magnitude: the larger of the spin's own drive and the other content's (a pad alone plays
    its engine's high band there: `other` is its amplitude through the motor's own start and curve), which plays only where it
    maps to WEAK_MIN or more: under that is not felt, and not played."""
    return max(own, other if other >= WEAK_MIN else 0.0)


def weak_curve(curve):
    """The weak motor's response curve as the sharing sees it: starting at WEAK_MIN, so the load is never handed to it below."""
    if not curve:
        return curve
    return [(WEAK_MIN, curve_response(curve, WEAK_MIN))] + [p for p in curve if p[0] > WEAK_MIN]


def pad_level(x, kind='spin'):
    """A pad event's level 0..1 from its slip in units of the peak."""
    if x <= 1.0:
        return 0.0
    if x <= 1.5:
        return 1.0 - math.exp(-(x - 1.0) / PAD_TAU)
    top = PAD_TOP[kind]
    return 1.0 - math.exp(-0.5 / PAD_TAU) * (1.0 - min(1.0, math.log(x / 1.5) / math.log(top / 1.5))) if x < top else 1.0


def slip_target(x):
    """The part's level (1.0 = the old saturated one) for a slip of `x` in units of the tyre's peak (the formula above)."""
    if x <= 1.0:
        return 0.0
    if x <= SLIP_BEND:
        return (x - 1.0) / 1.5
    return 1.0 + SLIP_A * math.log1p((min(x, SLIP_MAX) - SLIP_BEND) / SLIP_B)


class _Ring:
    """Whether the band-passed longitudinal acceleration rings after an event: at least two consecutive alternating
    half-cycles, each peaking over `limit` (NOISE times the band's rms before the event), each lasting like a half cycle
    of a 1.5 to 7 Hz tone. The ring's frequency, size and decay are the measured ones."""

    NOISE = 3.0
    FLOOR = 0.4                  # m/s2: the smallest limit
    HALF = (0.07, 0.33)          # s: a half-cycle of 7 Hz to 1.5 Hz

    def __init__(self, noise, t):
        self.limit = max(self.NOISE * noise, self.FLOOR)
        self.sign, self.t0, self.peak_now = None, t, 0.0
        self.half = []                     # [(duration, peak)] of the consecutive qualifying half-cycles so far
        self.ok = False
        self.hz, self.peak, self.tau = None, 0.0, None

    def feed(self, band, t):
        sign = band > 0.0
        if self.sign is None:
            self.sign, self.t0 = sign, t
        elif sign != self.sign:
            dur, peak = t - self.t0, self.peak_now
            if peak >= self.limit and self.HALF[0] <= dur <= self.HALF[1]:
                self.half.append((dur, peak))
            else:
                self.half = []
            self.sign, self.t0, self.peak_now = sign, t, 0.0
            if len(self.half) >= 2:
                self.ok = True
                last = self.half[-3:]
                self.hz = 1.0 / (2.0 * sum(d for d, _ in last) / len(last))
                self.peak = max(p for _, p in self.half)
                (d1, p1), (d2, p2) = self.half[-2], self.half[-1]
                self.tau = min(max(0.5 * (d1 + d2) / math.log(p1 / p2), 0.15), 1.0) if p2 < 0.95 * p1 else None
        self.peak_now = max(self.peak_now, abs(band))


class _Shifts:
    """What a real driveline puts through the seat at a gear change and at a throttle reversal, from what the telemetry
    shows happened (nothing is played that the data does not show).

    Each gear's overall ratio (rpm per m/s of the speed the driven wheels turn at) is learnt per car: the median of the
    in-gear samples with the clutch engaged and the speed over 3 m/s. That speed is what the wheels read where the game
    sends it (RBR's wheels_speed), else the driven wheels' rotation x a nominal 0.33 m (the radius cancels: the ratio
    is only ever used against the same figure), else the ground speed, where the tyres must also not slip (under 0.3 of
    their peak). A rigid driveline keeps rpm / wheel speed fixed even in wheelspin. A shift is a gear change, through
    neutral (gear 0: no drive torque, the time there is kept) or direct. Every gear change plays the clunk (the gear channel
    is delivered), at the change, fixed: a size estimate (the step of the longitudinal acceleration GROWTH after the
    change, the drive torque before it, or the rpm the new gear forces) is used only where seat_shaker_games names it for
    the game (its played value, against the car's own median, correlates per capture at r >= 0.7 with the jolt after the
    estimate's window); none does today. The engagement (the rpm
    tracking the input within TRACK, or the clutch, where it was used, back; at most WAIT_S, past that a slow shift)
    only completes the event's label. The surge is the game's own longitudinal acceleration ringing after it
    (_Ring: the 1.5 to 7 Hz band, two alternating half-cycles over 3 times its noise of the 0.5 s before), with the
    measured frequency, size and decay; a game whose shifts do not ring more often than random stretches of driving do
    (rings()) gets none. Throttle reversal with a gear in (the drive torque changes sign, sent or estimated) is a lash
    clunk only when the same ring follows it. The class is a label for the log and the check script (clean, engage, missed, over-rev,
    unblipped down, rough, flat); it sizes nothing."""

    MIN_N = 12                   # samples of a gear before its ratio is trusted
    KEEP = 240
    SETTLE_S = 0.04
    WAIT_S = 0.50
    MISSED_S = 0.6
    NEUTRAL_MAX = 3.0            # a neutral longer than this is not a shift
    TOL_RPM, TOL_FRAC = 250.0, 0.07
    REF_RPM = 1500.0             # the mismatch that is a full jolt
    R_NOM = 0.33                 # m: the nominal rolling radius that turns a wheel's rad/s into the reference speed
    LASH_GAP = 0.4               # s between lash clunks, and after a gear change
    BAND_FAST, BAND_SLOW = 0.03, 0.25      # s: the acceleration band's two means
    WINDOW_S = 0.4               # s after a shift or reversal in which its ringing is looked for
    HIST_S = 1.5
    STEP_PRE = (0.28, 0.03)      # s before the change: the acceleration before it
    STEP_W = 0.30                # s from the gear change over which the game's real jolt (its peak step) is measured, to validate
    GROWTH = 0.02                # s after the gear change that the acceleration's step is read for an estimate sized from it
    SHUNT_S = 0.06               # s after the gear change at which the clunk plays, sized from the driveline's shunt the telemetry shows by then (the longitudinal acceleration's step and jerk), where a_x is sent
    JERK_W = 0.03                # s: the jerk (m/s3) counted as this much of acceleration (m/s2) in the shunt's size
    SHUNT_REF = 4.0              # m/s2: a shunt of this size is a median clunk until the car's own median is known (SIZES_MIN shifts)
    CLUNK_MEDIAN, CLUNK_MAX = 0.6, 1.7      # the clunk of a median step of the car, and the most
    CLUNK_MIN = 0.08             # a smooth shift with no shunt still clunks (the gear channel is delivered), this small
    CLUNK_FIXED = 0.3            # where no delivered estimate tracks the game's jolt: the gear change alone
    SIZES_MIN = 8                # of the car's own clunk sizes before their median is the scale
    NOISE_S = 0.5                # s: the band's noise memory
    TRACK = 0.04                 # the rpm tracks the new gear within this share of its input rpm
    RING_REF = 8.0               # m/s2 of ringing that is a full surge

    def __init__(self):
        self.reset()

    def reset(self):
        self.samples = {}                  # gear -> recent ratios
        self._learnt_at = {}
        self.pending = None
        self.neutral = None                # (t0, the gear left, throttle at the start)
        self.last_gear = None              # the forward gear last in (None: reverse or none yet)
        self.change_at = -1e9
        self.gear = None
        self._rpm = self._t = None
        self._clutch = None
        self._release = (0.0, -1e9)        # the clutch's fastest release (per s) and when
        self._state = 0                    # sign of the drive torque, with hysteresis: +1 on, -1 off, 0 unknown
        self._slow = 0.0                   # its slow mean
        self._lash_at = -1e9
        self.events = deque(maxlen=256)
        self.count = 0
        self._fast = self._slow_a = None   # the acceleration's means
        self._a = None                     # the longitudinal acceleration now
        self._hist = deque()               # (time, longitudinal acceleration) of the last HIST_S
        self._sizes = deque(maxlen=60)     # this car's estimates at its shifts (their median is the scale)
        self._sw = None                    # the step window of the gear change now: {'t0', 'before', 'step', 'peak_t', 'fired', 'ev'}
        self._car_name = None
        self._drive_seen = 0.0             # the drive torque (-1..1) at the update before
        self.game = None
        self._noise = 0.0                  # the band's mean square on the road (m/s2)^2
        self._block = None                 # a random stretch being watched with the same test as after an event
        self.ring = 0.0                    # the band now (m/s2)
        self.window = None                 # {'until', 'ring', 'lash': the reversal's size or None, 'ev', 't'}
        self.surge_hz, self.surge_tau = SURGE_HZ, SURGE_TAU
        self.surge = 0.0                   # the surge to play now (0: the data shows none)
        self.fired = None                  # a lash event this update fired (shifts are returned)

    sink = None                            # a diagnostic's callback(kind, rang) for every window's ring test (kept over resets)

    def _flag(self, kind, ok):
        if self.sink is not None:
            self.sink(kind, ok)

    def _band(self, s, dt):
        """The acceleration's 1.5 to 7 Hz band (m/s2, signed) from the car's longitudinal acceleration; None where the
        game sends none."""
        acc = getattr(s, 'accel', None)
        a = _num(acc[0]) if isinstance(acc, (tuple, list)) and acc else None
        if a is None:
            self._a = None
            return None
        self._a = a
        if self._fast is None:
            self._fast = self._slow_a = a
        if dt > 0.0:
            self._fast += (a - self._fast) * (1.0 - math.exp(-dt / self.BAND_FAST))
            self._slow_a += (a - self._slow_a) * (1.0 - math.exp(-dt / self.BAND_SLOW))
        return self._fast - self._slow_a

    def _reference(self, s):
        """(the speed behind the gearing in m/s or None, whether it is the driven wheels' own)."""
        wheels = _num(getattr(s, 'wheels_speed', None))
        if wheels is not None:
            return abs(wheels), True
        rot = getattr(s, 'wheel_rot', None)
        if isinstance(rot, (tuple, list)) and len(rot) == 4:
            vals = [abs(r) for r in rot if _num(r) is not None]
            if len(vals) == 4:
                drive = getattr(s, 'drivetrain', None)
                if drive in ('fwd', 'rwd'):
                    pair = vals[:2] if drive == 'fwd' else vals[2:]
                    return sum(pair) / 2.0 * self.R_NOM, True
                vals.sort()
                return 0.5 * (vals[1] + vals[2]) * self.R_NOM, True      # all driven or unknown: the median wheel
        v = _num(getattr(s, 'speed', None))
        return (abs(v), False) if v is not None else (None, False)

    def ratio(self, gear):
        v = self.samples.get(gear)
        return median(v) if v is not None and len(v) >= self.MIN_N else None

    def ratios(self):
        """{gear: (ratio, samples)} of the gears learnt."""
        return {g: (median(v), len(v)) for g, v in sorted(self.samples.items()) if len(v) >= self.MIN_N}

    def _learn(self, g, ratio):
        v = self.samples.setdefault(g, deque(maxlen=self.KEEP))
        known = median(v) if len(v) >= self.MIN_N else None
        if known is None or abs(ratio - known) < 0.25 * known:        # (a slipping tyre or clutch is not the gearing)
            v.append(ratio)

    def update(self, s, c):
        """s: the Sample; c: the Synth's context (clock, rpm, limit, load, drive, spin, lock, torque_max). Returns an event
        dict where one fired (also kept in events), else None."""
        g = getattr(s, 'gear', None)
        t, rpm = c['clock'], c['rpm']
        self.fired = None
        self.game = getattr(s, 'game', None)
        self._car_name = getattr(s, 'car', None)
        v, rigid = self._reference(s)
        thr = _num(getattr(s, 'throttle', None)) or 0.0
        clutch = _num(getattr(s, 'clutch', None))
        dt = t - self._t if self._t is not None else 0.0
        rate = abs(rpm - self._rpm) / dt if dt > 1e-3 and self._rpm is not None else 0.0
        if clutch is not None and self._clutch is not None and dt > 1e-3:
            drop = (self._clutch - clutch) / dt
            if drop > self._release[0] or t - self._release[1] > 0.6:
                self._release = (max(drop, 0.0), t)
        self._clutch = clutch
        self._rpm, self._t = rpm, t
        self._watch(self._band(s, dt), t, dt, v)
        self._track_steps(t)
        if g is None:
            self.gear = None
            return None
        event = None
        if self.gear is not None and g != self.gear:
            event = self._changed(self.gear, g, t, thr, clutch, v)
        self._drive_seen = c['drive']
        self.gear = g
        if self.pending is not None and g >= 1:
            p = self.pending
            waited = t - p['t']
            ratio = self.ratio(g)
            inp = ratio * v if ratio is not None and v is not None and v >= 2.0 else None
            if inp is not None:                                   # (the last 50 ms before the engagement: for the label)
                p.setdefault('mm_hist', []).append((t, rpm - inp))
                p['mm_hist'] = [x for x in p['mm_hist'] if t - x[0] <= 0.05]
            if clutch is not None and clutch > 0.3:
                p['clutch_in'] = True
            tracking = inp is not None and abs(rpm - inp) <= max(self.TRACK * inp, 100.0)
            back = p.get('clutch_in') and clutch is not None and clutch < 0.15
            if p.get('eng') is None and (waited >= self.WAIT_S or (waited >= self.SETTLE_S and (
                    tracking or back or (inp is None and (clutch is None or clutch < 0.15))))):
                p['eng'] = t
                p['slow'] = waited >= self.WAIT_S and not (tracking or back)
                p['mm'] = max((m for _, m in p.get('mm_hist', [])), key=abs, default=None)
            if p.get('eng') is not None:
                event = self._measure(p, s, c, v, rpm, thr, clutch, p['slow'])
                self.pending = None
        elif self.pending is None and g >= 1 and v is not None and v >= 3.0 and (clutch is None or clutch < 0.1) \
                and (rigid or (c['spin'] < 0.3 and c['lock'] < 0.3)) and rate < 2500.0 and t - self.change_at > 0.3:
            if t - self._learnt_at.get(g, -1e9) >= 0.05:
                self._learn(g, rpm / v)
                self._learnt_at[g] = t
        if event is None and g >= 1 and self.pending is None and self.window is None and t - self.change_at > self.LASH_GAP:
            self._lash(s, c, t, clutch, v)
        return event

    def _before(self, t):
        """The longitudinal acceleration before t: the median over STEP_PRE s before (None where none was sent)."""
        vals = [a for ta, a in self._hist if t - self.STEP_PRE[0] <= ta <= t - self.STEP_PRE[1]]
        return median(vals) if len(vals) >= 3 else None

    def _track_steps(self, t):
        """The acceleration's history, and the step of the gear change now (|a_x - a_x before|): read GROWTH s after the
        change as the estimate of a game whose table says the step tracks its jolt, and its peak over STEP_W kept as the
        game's real jolt (a non-causal figure, for the check script's validation only)."""
        a = self._a
        if a is None:
            return
        prev = self._hist[-1] if self._hist else None
        self._hist.append((t, a))
        while self._hist and t - self._hist[0][0] > self.HIST_S:
            self._hist.popleft()
        w = self._sw
        if w is None:
            return
        if t - w['t0'] > self.STEP_W + 0.1:                     # a gap in the samples: the window is stale, dropped
            self._sw = None
            return
        d = abs(a - w['before'])
        if d > w['step']:
            w['step'], w['peak_t'] = d, t
        if w['fired'] and t > w['t_est']:                        # (the jolt after the estimate's own window)
            w['late'] = max(w['late'], d)
        if prev is not None and 1e-3 < t - prev[0] < 0.1:
            w['jerk'] = max(w.get('jerk', 0.0), abs(a - prev[1]) / (t - prev[0]))
        if 'est' not in w and t >= w['t0'] + self.GROWTH:
            w['est'] = True
            w['ev']['est']['accel'] = w['step']
        if not w['fired'] and t >= w['t0'] + self.SHUNT_S:           # the clunk plays when the shunt shows (a_x sent), sized by it (delivered forces only); without a_x it played at the change, fixed
            w['fired'], w['t_est'] = True, t
            self._fire(w['ev'], self._shunt(w), t - w['t0'])
        if t - w['t0'] >= self.STEP_W:
            w['ev']['step'], w['ev']['peak_dt'], w['ev']['late'] = w['step'], w['peak_t'] - w['t0'], w['late']
            self._sw = None

    def _shunt(self, w):
        """The driveline's shunt across a gear change in m/s2: the longitudinal acceleration's step from before it, and its jerk over the window (JERK_W s of it)."""
        return w['step'] + self.JERK_W * w.get('jerk', 0.0)

    def _fire(self, ev, size, delay):
        """The clunk of the gear change `ev`: from `size`, the game's chosen estimate, against this car's own median of it
        (a median one plays CLUNK_MEDIAN, at most CLUNK_MAX), or the fixed one (size None)."""
        if size is None:
            clunk = self.CLUNK_FIXED
        else:
            z = size / max(median(self._sizes), 1e-6) if len(self._sizes) >= self.SIZES_MIN else size / self.SHUNT_REF
            clunk = min(max(self.CLUNK_MEDIAN * z ** 0.6, self.CLUNK_MIN), self.CLUNK_MAX)
            self._sizes.append(size)
        ev.update(clunk=clunk, tau=0.11, delay=delay, size=size)
        self.fired = ev

    def rings(self, kind):
        """Whether this game's `kind` windows ('shift', 'lash') are known to ring after the event more often than random
        stretches of driving do: the shipped table (seat_shaker_games, built by scripts/seat-shaker-table.py). A game that
        does not gets no surge and no lash clunk."""
        return bool(game_entry(self.game)['rings'].get(kind))

    def _open(self, t, lash=None):
        self.window = {'until': t + self.WINDOW_S, 'ring': _Ring(self._noise ** 0.5, t), 'lash': lash, 'ev': None, 't': t}
        self.surge = 0.0

    def _watch(self, band, t, dt, v):
        """The band's noise on the road; the ring test over a shift's or reversal's window and over random stretches. A
        ring, once seen and where the game's windows ring (rings()): the surge from its measured frequency, size and decay,
        and a reversal's lash clunk at the first sight of it."""
        w = self.window
        self.ring = abs(band) if band is not None else 0.0
        if band is None:
            return
        if w is not None and t > w['until']:
            self._flag('lash' if w['lash'] is not None else 'shift', w['ring'].ok)
            w = self.window = None
        if w is None:
            if dt > 0.0:
                self._noise += (band * band - self._noise) * (1.0 - math.exp(-dt / self.NOISE_S))
            if v is not None and v >= 3.0 and self.sink is not None:
                if self._block is None:
                    self._block = (t + self.WINDOW_S, _Ring(self._noise ** 0.5, t))
                until, ring = self._block
                ring.feed(band, t)
                if t > until:
                    self._flag('road', ring.ok)
                    self._block = None
            return
        self._block = None
        r = w['ring']
        r.feed(band, t)
        if not r.ok or not self.rings('lash' if w['lash'] is not None else 'shift'):
            return
        size = min(r.peak / self.RING_REF, 1.0)
        if w['lash'] is not None and w['ev'] is None:
            ev = {'t': w['t'], 'kind': 'lash', 'from': None, 'to': self.gear, 'neutral': 0.0, 'class': 'lash',
                  'rpm': self._rpm, 'input': None, 'mismatch': 0.0, 'load': w['lash'], 'release': 0.0,
                  'clunk': 0.1 + 0.4 * size, 'surge': 0.0, 'tau': 0.09, 'ring': r.peak, 'ring_hz': r.hz}
            w['ev'] = ev
            self._push(ev)
            self.fired = ev
        if w['ev'] is not None:
            w['ev'].update(ring=r.peak, ring_hz=r.hz, surge=max(w['ev']['surge'], 0.5 * size))
        self.surge = max(self.surge, 0.5 * size)
        self.surge_hz, self.surge_tau = r.hz, r.tau or SURGE_TAU

    def _changed(self, old, new, t, thr, clutch, v):
        self.change_at = t
        w, self._sw = self._sw, None
        if w is not None and not w['fired']:                    # a change before the last one was sized: its step so far
            w['fired'] = True
            self._fire(w['ev'], self._shunt(w), t - w['t0'])
        if new == 0:
            if old >= 1:
                self.neutral = (t, old, thr)
            elif self.pending is not None:
                self.neutral = (t, self.pending['from'], self.pending['thr'])
            self.pending = None
            return None
        # a gear is in: from the neutral just left, a direct change, or from reverse / a standstill neutral
        if self.pending is not None:
            came, dwell, from_thr = self.pending['from'], self.pending['neutral'], max(self.pending['thr'], thr)
            self.pending['ev']['class'] = 'superseded'
        else:
            came, dwell, from_thr = None, 0.0, thr
            if old >= 1:
                came = old
            elif old == 0 and self.neutral is not None and t - self.neutral[0] < self.NEUTRAL_MAX:
                came, dwell, from_thr = self.neutral[1], t - self.neutral[0], max(thr, self.neutral[2])
        if new >= 1 and self.neutral is not None and old == 0:
            self.neutral = None
        ev = {'t': t, 'kind': 'shift', 'from': came, 'to': new, 'neutral': dwell, 'class': None, 'rpm': self._rpm,
              'input': None, 'mismatch': 0.0, 'load': 0.0, 'release': 0.0, 'clunk': None, 'surge': 0.0, 'tau': 0.11,
              'ring': 0.0, 'ring_hz': None, 'step': None, 'peak_dt': None, 'delay': None, 'size': None, 'est': {}, 'late': None, 'car': self._car_name}
        ratio = self.ratio(new)
        if ratio is not None and v is not None and v >= 2.0 and self._rpm is not None:
            ev['est']['mismatch'] = abs(self._rpm - ratio * v)             # the rpm drop (or rise) the new gear forces
        ev['est']['drive'] = abs(self._drive_seen)                           # the torque the engine was passing
        self.pending = {'from': came, 'to': new, 't': t, 'neutral': dwell, 'thr': from_thr, 'ev': ev}
        self._push(ev)
        self._open(t)
        self.window['ev'] = ev
        before = self._before(t)
        if before is not None and self._a is not None:                         # the real jolt is measured wherever a_x is sent
            self._sw = {'t0': t, 'before': before, 'step': 0.0, 'peak_t': t, 'fired': False, 't_est': t, 'late': 0.0, 'ev': ev}
        if self._sw is None:                                                    # no a_x sent (or none before it): the fixed small clunk, at the change
            self._fire(ev, None, 0.0)
        return None

    def _measure(self, p, s, c, v, rpm, thr, clutch, slow=False):
        t = c['clock']
        to, frm = p['to'], p['from']
        p['release'] = self._release[0] if t - self._release[1] < 0.6 else 0.0      # (the clutch comes back after the change)
        ratio = self.ratio(to)
        inp = ratio * v if ratio is not None and v is not None and v >= 2.0 else None
        mm = p['mm'] if p.get('mm') is not None else 0.0          # the largest from the change to the engagement
        load = c['load']
        limit = c['limit']
        tol = max(self.TOL_RPM, self.TOL_FRAC * (inp or 0.0))
        down = frm is not None and to < frm
        if frm is None:
            cls = 'engage'
        elif p['neutral'] > self.MISSED_S or slow:
            cls = 'missed'
        elif inp is None:
            cls = 'clean'
        elif down and limit and inp > limit:
            cls, mm = 'over-rev', inp - limit + abs(mm)
        elif down and -mm > tol:
            cls = 'unblipped down'
        elif abs(mm) > tol:
            cls = 'rough'
        elif frm is not None and to > frm and p['thr'] >= 0.8 and (clutch is None or clutch < 0.15) and p['release'] < 1.0:
            cls = 'flat'
        else:
            cls = 'clean'
        ev = p['ev']
        ev.update(**{'class': cls, 'rpm': rpm, 'input': inp, 'mismatch': mm, 'load': load, 'release': p['release']})
        w = self.window
        if w is not None and w['lash'] is None:
            w['ev'] = ev
            if w['ring'].ok and self.rings('shift'):
                ev.update(ring=w['ring'].peak, ring_hz=w['ring'].hz, surge=0.5 * min(w['ring'].peak / self.RING_REF, 1.0))
        return None

    def _lash(self, s, c, t, clutch, v):
        """The drive torque's sign changes with a gear in: a window opens in which the band must ring for the clunk."""
        d = c['drive']
        slow, self._slow = self._slow, self._slow + 0.08 * (d - self._slow)
        if clutch is not None and clutch > 0.3 or v is None or v < 2.0:
            self._state = 0
            self._slow = d
            return
        new = 1 if d > 0.06 else -1 if d < -0.04 else self._state
        old, self._state = self._state, new
        if old == 0 or new == old or t - self._lash_at < self.LASH_GAP or c['limiter']:
            return
        size = min(abs(d - slow), 1.0)
        if size < 0.12:
            return
        self._lash_at = t
        self._open(t, size)

    def _push(self, ev):
        self.events.append(ev)
        self.count += 1


class Synth:
    """The seat's vibration from a stream of Samples. update() takes the newest; render(n) makes the next n points."""

    def __init__(self, rate=RATE):
        self.rate = float(rate)
        self.engine_level = 1.0
        self.traction_level = 1.0
        self._radius = [None] * 4
        self._segments = _Segments()
        self._tyre_radius = None
        self._car = None
        self._shapes = {}                  # (car, cylinders, rated power bin) -> its seat_shaker_engine.TorqueShape (kept across cars: a car met again keeps its curve)
        self.firing = None                 # the engine's firing intervals over its cycle (clean_firing); even where the game sends none
        self.cylinders, self.car_serial = CYLINDERS_DEFAULT, 0     # the engine's cylinders, and a count that rises with each car (the Switch's engine order is chosen once per car)
        self.order, self.order_hook = 1.0, None       # the engine order played now (a multiplier on the firing frequency) and the hook that chooses it once per car: order_hook(cylinders, idle Hz, redline Hz, car_serial), asked once the car's range is KNOWN (sent or learnt), never from a partial one
        self.pad_engine_share = 1.0                 # the engine's share (of power) in the pad's strong motor drive of the last pad_feed
        self._order_to, self._order_at, self._order_fresh, self._pad_goal = 1.0, 0.0, True, None
        self.hz_range = (0.0, 0.0)         # the true firing frequency at the idle and at the redline now (Hz): what the Switch's pitch law maps between
        self._reset_car()
        self.line = _Shifts()
        self._gear = None
        self._thump = 0.0                  # the gear change's (or lash's) clunk: its amplitude now (decays while rendering)
        self._thump_t = 0.0
        self._thump_tau = 0.11
        self._surge = 0.0                  # the driveline surge after a rough shift (decays while rendering)
        self._surge_t = 0.0
        self._surge_set = 0.0              # the surge amplitude the data last asked for
        self._surge_hz, self._surge_tau = SURGE_HZ, SURGE_TAU        # and its measured frequency and decay
        self._load = self._drive = 0.0
        self._limit_now = None
        # targets (set by update), the smoothed values (moved by render)
        self.engine_hz = 0.0               # Hz: the firing frequency now
        self.target = {'hz': 0.0, 'fire': 0.0, 'engine': 0.0, 'spin': 0.0, 'lock': 0.0, 'abs': 0.0, 'slide': 0.0, 'road': 0.0}
        self.target.update({'pad_spin': 0.0, 'pad_lock': 0.0, 'pad_slide': 0.0, 'cue_spin': 0.0, 'pad_on': 0.0})
        self._now = dict(self.target)
        self._lead = None                  # which event the pad plays now (spin, lock, slide): the strongest, with hysteresis
        self.rhythm = {'slide': 1.0}       # the pad's slide rhythm factor now (diagnostics)
        self.pad = {'spin': 0.0, 'lock': 0.0, 'slide': 0.0}         # the pad's events' levels now (0 with the traction level)
        self.cue = {'spin': 0.0}           # the weak motor's cue: the spin's onset alone (WeakDrive), not its power-scaled strength
        self._hop = {'last': 0.0, 'lo': [0.0] * 4, 'mid': [0.0] * 4, 'mean': [None] * 4, 'rms': 0.0, 'z': 0.0, 'have': False}
        self.idleness = 0.0
        self.limiter = False
        self._pinned_at = None             # since when the rpm has been pinned at its highest with the throttle open (the limiter where no limit is known)
        self._abs_hist, self._abs_peak, self._abs_dir, self._abs_last, self._abs_until = [], [], [0] * 4, [None] * 4, -1e9      # the derived ABS (_abs_derived)
        self._phase = {'engine': 0.0, 'spin': 0.0, 'lock': 0.0, 'abs': 0.0, 'lope': 0.0, 'limit': 0.0}
        self._noise = 0x2545F491
        self._lp = 0.0
        self.traction = {'spin': 0.0, 'lock': 0.0, 'slide': 0.0}      # the last update's units of peak (diagnostics)
        self.power = {'engine': 0.0, 'rated': POWER_DEFAULT, 'spin': 0.0, 'lock': 0.0, 'slide': 0.0}   # W, the last update's (diagnostics)
        # What the last render() block was made of, for an output that plays frequencies itself (seat_shaker_hd): the
        # firing frequency (Hz), the block's mean engine amplitude (lope and limiter cut included), the gear thump's
        # and each traction part's amplitude, all with their levels applied
        self.parts = {'hz': 0.0, 'engine': 0.0, 'thump': 0.0, 'spin': 0.0, 'lock': 0.0, 'abs': 0.0, 'slide': 0.0, 'road': 0.0}
        # The speeds behind the traction parts (m/s; the last update's): the ground's under the car, the surface speed
        # of a spinning driven wheel (ground + slip; 0: none spins) and of a braked wheel past its peak (ground - slip;
        # 0: none, or it stands still), and the lock-and-release cycle's rate (Hz; None: none measured)
        self.motion = {'ground': 0.0, 'spinning': 0.0, 'braked': 0.0, 'lock_rate': None}

    idle_time = staticmethod(time.monotonic)    # the idle learner's clock (tests set an instance's)

    def _reset_car(self):
        """What was learnt about the last car (its radius, torque, rpm range, limiter) does not carry to another."""
        self.car_serial = vars(self).get('car_serial', 0) + 1
        self._order_to, self._order_fresh, self._pad_goal = 1.0, True, None      # (the next car's order is chosen once its range is known; its first update snaps to it)
        self._max_sent = None              # the highest max_rpm the game sent (ACR sends it in about half its packets: latched)
        self._pinned_at, self._pin_ref = None, 0.0
        self._radius = [None] * 4
        self._segments = _Segments()
        self._tyre_radius = None
        self._torque_max = 0.0
        self._shape, self._shape_key = None, None      # the engine's torque curve (seat_shaker_engine.TorqueShape) and its key
        self._power_max = 0.0              # W: the highest engine power seen (FH6's `power`, else torque x rpm)
        self._entry, self._looked = None, False       # the car table's entry (looked up once per car, on every path)
        self._rated = 0.0                  # W: the car table's rated power (0: none)
        self._power_window = None          # [start, highest power, updates, highest firing Hz] over the full-throttle updates of POWER_WINDOW_S (a weaker engine)
        self._full_n = 0                   # updates seen with the throttle over 0.9 (the rating is the highest power seen after FULL_THROTTLE_N)
        self._mass = None                  # ffb_forza.MassLearner (FH6: the mass from power, rpm and pos)
        self._rpm_max = 0.0
        self._idle_seen = deque(maxlen=IDLE_KEEP)   # rpm of the recent settled idling samples (the idle the game does not send)
        self._rpm_recent = deque(maxlen=2048)       # (time, rpm) of the last IDLE_STEADY_S (pruned by time; the bound is a safety)
        self._idle_at = -1e9
        self._limit = None                 # the limiter's rpm, learnt from cuts where the game sends no max_rpm
        self._peaks = []                   # rpm of the recent cuts: a fall from a peak with the throttle held, no gear change
        self._peak = 0.0
        self._gear_at = -1e9
        self._clock = 0.0
        self._locked, self._lock_at, self._lock_rate = False, None, None
        if hasattr(self, 'line'):
            self.line.reset()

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
            self.power.update(engine=0.0, spin=0.0, lock=0.0, slide=0.0)
            self.motion = {'ground': 0.0, 'spinning': 0.0, 'braked': 0.0, 'lock_rate': None}
            self.limiter = False
            self._gear = None
            self.line.gear, self.line.pending, self.line.neutral = None, None, None
            return
        car = getattr(s, 'car', None)
        if car != self._car:
            if self._car is not None:
                self._reset_car()
            self._car = car
        self._engine(s)
        self._traction(s)
        self._driveline(s)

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

    def _learn_idle(self, s, rpm):
        """A game that sends no idle_rpm (RBR): the idle is where the engine settles with the throttle off and the car
        standing or out of gear: a steady rpm (a stall's restart, a bog and engine braking are not)."""
        now = self.idle_time()           # not the render clock: nothing renders where no output is open
        recent = self._rpm_recent
        recent.append((now, rpm))
        while recent and now - recent[0][0] > IDLE_STEADY_S:
            recent.popleft()
        throttle = _num(getattr(s, 'throttle', None))
        clutch = _num(getattr(s, 'clutch', None))
        speed = _num(getattr(s, 'speed', None))
        out = getattr(s, 'gear', None) == 0 or (clutch is not None and clutch > 0.5) or (speed is not None and speed < 0.5)
        if throttle is None or throttle >= 0.05 or not out or rpm < IDLE_MIN:
            return
        lo, hi = min(r for _, r in recent), max(r for _, r in recent)
        if recent[-1][0] - recent[0][0] >= 0.5 * IDLE_STEADY_S and hi - lo <= 2.0 * IDLE_STEADY * rpm:
            if now - self._idle_at >= 1.0 / IDLE_RATE:      # decimated: the store spans seconds at any packet rate
                self._idle_at = now
                self._idle_seen.append(rpm)

    def _engine(self, s):
        t = self.target
        rpm = _num(getattr(s, 'rpm', None))
        if rpm is None or rpm < RPM_ALIVE:
            t['hz'] = t['fire'] = t['engine'] = 0.0
            self.power['engine'] = 0.0
            self.engine_hz = 0.0
            self.limiter = False
            self._gear = getattr(s, 'gear', None)
            return
        self._rpm_max = max(self._rpm_max, rpm)
        self._learn_idle(s, rpm)
        max_rpm = _num(getattr(s, 'max_rpm', None))
        throttle0 = _num(getattr(s, 'throttle', None)) or 0.0
        if max_rpm and max_rpm > 1000.0:
            self._max_sent = max_rpm                    # (ACR sends it in about half its packets: the last one stands)
        if not self._max_sent:
            self._learn_limit(rpm, throttle0, getattr(s, 'gear', None))
        limit = self._max_sent or self._limit
        top = limit or (self._rpm_max if self._rpm_max > 3000.0 else None)
        idle = _num(getattr(s, 'idle_rpm', None)) or (median(self._idle_seen) if self._idle_seen else IDLE_DEFAULT)
        cylinders = _num(getattr(s, 'cylinders', None))
        cylinders = cylinders if cylinders and 1 <= cylinders <= 16 else CYLINDERS_DEFAULT
        throttle = _num(getattr(s, 'throttle', None)) or 0.0
        frac = min(rpm / top, 1.0) if top else min(rpm / 8000.0, 1.0)
        torque = _num(getattr(s, 'torque', None))
        shape = self._torque_shape(s, cylinders)
        if torque is not None:
            shape.add_torque(rpm, torque, throttle)
        else:
            accel = getattr(s, 'accel', None)
            shape.add_accel(self.idle_time(), rpm, _num(getattr(s, 'speed', None)), _num(accel[0]) if isinstance(accel, (tuple, list)) and accel else None,
                            throttle, _num(getattr(s, 'brake', None)), _num(getattr(s, 'clutch', None)), getattr(s, 'gear', None), self.traction['spin'],
                            idle, top)
        if torque is not None and torque > 0.0:
            self._torque_max = max(self._torque_max, torque, 50.0)
            load = min(torque / self._torque_max, 1.0)
        elif torque is not None:
            load = 0.0
        else:
            load = throttle * shape.shape(rpm, idle, top)
        self.firing = clean_firing(getattr(s, 'firing', None), cylinders)
        self.cylinders = cylinders
        self.hz_range = (idle / 60.0 * cylinders / 2.0, (top or 8000.0) / 60.0 * cylinders / 2.0)
        self._move_order(cylinders, limit)
        self.idleness = _sat(1.0 - (rpm - idle) / (0.35 * idle)) if rpm < 1.35 * idle else 0.0
        t['fire'] = rpm / 60.0 * cylinders / 2.0
        t['hz'] = pad_pitch(t['fire'], self.order, self.hz_range[1], goal=self._pad_goal, switch=self.order_hook is not None)
        t['engine'] = engine_part(self.idleness, frac, load)
        self.limiter = bool(limit and rpm >= 0.985 * limit and throttle > 0.8) or (limit is None and self._pinned(rpm, throttle))
        gear = getattr(s, 'gear', None)
        if self._gear is not None and gear is not None and gear != self._gear:
            self._gear_at = self._clock
        self._gear = gear
        if gear == 0:                                           # no drive torque through the box: the engine unloaded
            t['engine'] = engine_part(self.idleness, frac, 0.0)
        self._load = load
        self._learn_power(s, rpm, torque, throttle)
        if torque is not None and self._torque_max > 0.0:
            self._drive = max(-1.0, min(torque / self._torque_max, 1.0))
        else:
            self._drive = load if throttle > 0.05 else -0.1             # off the throttle the engine brakes the car
        self._limit_now = limit
        self.engine_hz = t['hz']

    def _move_order(self, cylinders, limit):
        """The engine order played: 1 until the car's range is KNOWN (`limit`: the game's max_rpm, latched, or the learnt limiter; never the highest rpm seen so far, which
        is a partial range), then the order `order_hook` chooses (once per car: its own cache), reached by a move of about ORDER_FADE_S (the car's first update
        snaps); back to 1 where there is no hook (the Switch closed)."""
        want = 1.0
        if self.order_hook is not None and limit:
            want = self.order_hook(cylinders, self.hz_range[0], self.hz_range[1], self.car_serial) or 1.0
        dt = min(max(self._clock - self._order_at, 0.0), 0.025)     # (a gap in the updates, the engine not running, is not time the pitch moved)
        self._order_at = self._clock
        if self._order_fresh and want != 1.0:
            self.order, self._order_fresh = want, False
        elif want == 1.0 and self.order == 1.0:
            pass
        else:
            self.order += (want - self.order) * (1.0 - math.exp(-dt / ORDER_FADE_S))
            if abs(want - self.order) < 0.002:
                self.order = want
        if want != 1.0:
            self._pad_goal = want                    # (the order the pad's pitch glides to, and from when the Switch closes)
        self._order_fresh = False             # (only a car's very first update snaps: a range that becomes known later is reached by the move)
        self._order_to = want

    def _pinned(self, rpm, throttle):
        """The limiter where the game's limit is not known (RBR learns it from three cuts): the rpm pinned within LIMIT_PIN of the highest seen, the throttle open, for LIMIT_PIN_S."""
        now = self.idle_time()
        if throttle > LIMIT_THROTTLE and self._rpm_max > 3000.0 and rpm >= (1.0 - LIMIT_PIN) * self._rpm_max:
            if self._pinned_at is None or abs(rpm - self._pin_ref) > LIMIT_PIN * self._pin_ref:      # (still rising: not pinned yet)
                self._pinned_at, self._pin_ref = now, rpm
            return now - self._pinned_at >= LIMIT_PIN_S
        self._pinned_at = None
        return False

    def _torque_shape(self, s, cylinders):
        """The engine's torque curve (seat_shaker_engine.TorqueShape), one per engine: the car, its cylinders and its rated power in POWER_STEP bins (an engine swap
        is another curve; the rating is known after FULL_THROTTLE_N full-throttle updates, until then the engine is the car's and its cylinders'). Where a game sends
        the torque (FH6) the curve is learnt from it; ACR and RBR take the car table's, else learn it from the acceleration (the generic shape till the drive
        confirms it); the generic shape is the fallback of all.
        Per game (docs/telemetry-channels.md): forza-fh sends `torque` (and `power`, `cylinders`, `max_rpm`, `idle_rpm`): the curve is learnt from the torque and the
        load is the torque over the highest seen; acr sends `max_rpm`, no torque, power or idle: the car table's curve, else the acceleration (`accel`, `speed`, `gear`,
        `clutch`), else generic; rbr sends none of them (no `max_rpm` either: the limiter and idle are learnt, see _learn_limit and _learn_idle): the same."""
        from .seat_shaker_engine import TorqueShape, power_key
        bin_ = power_key(self._power_max) if self._full_n >= FULL_THROTTLE_N else None
        key = (self._car, cylinders, bin_)
        if key != self._shape_key:
            before = self._shape_key
            if before is not None and before[:2] == key[:2] and before[2] is None and key not in self._shapes and self._shape is not None:
                self._shapes[key] = self._shape                 # (the rating arrived: the same engine, its curve is kept)
            elif key not in self._shapes:
                if len(self._shapes) >= 32:
                    self._shapes.pop(next(iter(self._shapes)))
                entry = self._car_entry(s)
                self._shapes[key] = TorqueShape((entry or {}).get('torque_curve'))
                self._torque_max = 0.0
            else:
                self._torque_max = 0.0
            self._shape, self._shape_key = self._shapes[key], key
            if self._shape.source == 'torque':
                self._torque_max = self._shape.peak
        return self._shape

    def _car_entry(self, s):
        """The car table's entry and its rated power (max torque x angular speed), looked up once per car whatever the game sends."""
        if not self._looked:
            self._looked = True
            from . import car_data
            self._entry = car_data.entry(getattr(s, 'car', None))
            curve = (self._entry or {}).get('torque_curve')
            self._rated = max(t * r * math.pi / 30.0 for r, t in curve) if curve else 0.0
        return self._entry

    def _learn_power(self, s, rpm, torque, throttle):
        """The engine's power now (W) and the car's rated power. FH6: its `power` channel, else `torque` x rpm; the rating is the
        highest seen, no less than POWER_DEFAULT until the throttle has been held over 0.9 for FULL_THROTTLE_N updates. ACR, RBR: the
        car table's torque curve (throttle x full-load torque x rpm; rated: its highest torque x angular speed), none: the generic
        POWER_DEFAULT with the engine part's rpm share."""
        omega = rpm * math.pi / 30.0
        entry = self._car_entry(s)
        power = _num(getattr(s, 'power', None))
        sent = power is not None and power > 0.0
        if sent or torque is not None:
            self.power['engine'] = power if sent else max(torque, 0.0) * omega
            self._power_max = max(self._power_max, self.power['engine'])
            if throttle > 0.9:                                  # (a weaker engine: a whole window at full throttle that never came within POWER_STEP of the rating)
                from .seat_shaker_engine import POWER_STEP
                w = self._power_window = self._power_window or [self._clock, 0.0, 0, 0.0]
                hz = rpm / 60.0 * self.cylinders / 2.0
                w[1], w[2], w[3] = max(w[1], self.power['engine']), w[2] + 1, max(w[3], hz)
                if self._clock - w[0] >= POWER_WINDOW_S:
                    # (only a window that reached up the rev range says anything: under it the power peak may simply not have been visited)
                    if w[2] >= 4 * FULL_THROTTLE_N and w[3] >= POWER_WINDOW_RANGE * self.hz_range[1] and w[1] * POWER_STEP < self._power_max:
                        self._power_max = w[1]
                    self._power_window = None
        elif self._rated > 0.0:
            from . import car_data
            self.power['engine'] = throttle * car_data.torque(entry, rpm) * omega
        else:
            self.power['engine'] = throttle * POWER_DEFAULT * min(rpm / max(self._rpm_max, 3000.0), 1.0)
        if throttle > 0.9:
            self._full_n += 1
        if self._power_max > 0.0:
            floor = POWER_FLOOR if self._full_n >= FULL_THROTTLE_N else POWER_DEFAULT
            self.power['rated'] = max(self._power_max, floor)
        else:
            self.power['rated'] = max(self._rated or POWER_DEFAULT, POWER_FLOOR)

    def _mass_kg(self, s):
        """The car's mass: the car table's, FH6 the MassLearner's (fed here), else MASS_DEFAULT."""
        entry = self._car_entry(s)
        if (entry or {}).get('mass_kg'):
            return float(entry['mass_kg'])
        if str(getattr(s, 'game', None)).startswith('forza'):
            if self._mass is None:
                from . import ffb_carprops, ffb_forza
                try:
                    stored = ffb_carprops.STORE.get_mass(getattr(s, 'car', None))
                except Exception:                               # (an unreadable store: the generic prior)
                    stored = None
                self._mass = ffb_forza.MassLearner(stored) if stored else ffb_forza.MassLearner()
            try:
                self._mass.add(self.idle_time(), s)
            except (TypeError, ValueError, IndexError):
                pass                                            # (a frame the learner cannot read: the prior stays)
            return self._mass.mass
        return MASS_DEFAULT

    def _driveline(self, s):
        """A gear change or throttle reversal's clunk (and surge) from _Shifts."""
        rpm = _num(getattr(s, 'rpm', None))
        if rpm is None or rpm < RPM_ALIVE:
            return
        self.line.update(s, {'clock': self._clock, 'rpm': rpm, 'limit': self._limit_now, 'load': self._load,
                                  'drive': self._drive, 'spin': self.traction['spin'], 'lock': self.traction['lock'],
                                  'limiter': self.limiter})
        ev = self.line.fired
        if ev is not None:
            self._thump, self._thump_t, self._thump_tau = ev['clunk'], 0.0, ev['tau']
        want = self.line.surge
        if want < self._surge_set:
            self._surge_set = want
        elif want > self._surge_set + 0.02:                    # the band rings beyond the road's (sized by its peak)
            self._surge_set = want
            if self._surge < 0.01:
                self._surge_t = 0.0
            self._surge = max(self._surge, want)
            self._surge_hz, self._surge_tau = self.line.surge_hz, self.line.surge_tau

    def _traction(self, s):
        t = self.target
        v = _num(getattr(s, 'speed', None))
        throttle = _num(getattr(s, 'throttle', None)) or 0.0
        brake = max(_num(getattr(s, 'brake', None)) or 0.0, _num(getattr(s, 'handbrake', None)) or 0.0)   # (a handbrake locks too)
        spin = lock = slide = 0.0
        units = self._slip_units(s, v, throttle, brake)         # per wheel, signed (+ spin, - lock), units of peak
        drive = getattr(s, 'drivetrain', None)
        if units:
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
        power = self._slip_power(s, v, units, drive, self._mass_kg(s))
        self.power.update(power or dict.fromkeys(('spin', 'lock', 'slide'), 0.0))
        rated = self.power['rated']
        if power is not None:        # strength from the power the slip dissipates (power_amplitude), each output levelled in felt units
            base = {k: power_amplitude(power[k], rated) for k in power}
            f_engine = engine_play_hz(t['hz']) if EVENT_ANCHOR_HZ is None else EVENT_ANCHOR_HZ
            pad_gain, switch_gain = felt_ratio(f_engine, PAD_EVENT_HZ), felt_ratio(f_engine, SWITCH_EVENT_HZ)
            amps = {k: min(base[k] * pad_gain, 1.0) for k in base}          # the pad's strong motor (the events' own levels)
            plain = {k: min(base[k] * switch_gain, 1.0) for k in base}      # the plain parts (the Switch's, around its resonance)
            ramp = {k: _sat((x - 1.0) / (SLIP_BEND - 1.0)) for k, x in (('spin', spin), ('lock', lock), ('slide', slide))}
            t['spin'] = plain['spin'] * ramp['spin']
            t['lock'] = plain['lock'] * ramp['lock'] * 0.8
            t['slide'] = plain['slide'] * ramp['slide'] * 0.7
        else:
            amps = None
            t['spin'] = slip_target(spin) * TRACTION_PEAK
            t['lock'] = slip_target(lock) * TRACTION_PEAK * 0.8
            t['slide'] = slip_target(slide) * TRACTION_PEAK * 0.7
        hop = self._hop_rhythm(s)
        self.rhythm['slide'] = 1.0 - HOP_DEPTH * _sat(-hop / 3.0) if hop is not None else 1.0
        # The pad plays the strongest of the three, each by its own slip (a mix of them would be mush); the lead changes
        # only where another is 1.2 x its level
        if amps is not None:
            levels = {k: onset(x) * amps[k] for k, x in (('spin', spin), ('lock', lock), ('slide', slide))}
        else:
            levels = {'spin': pad_level(spin, 'spin'), 'lock': pad_level(lock, 'lock'), 'slide': pad_level(slide, 'slide')}
        lead = max(levels, key=levels.get)
        if self._lead is None or levels[self._lead] <= 0.0 or levels[lead] > 1.2 * levels[self._lead]:
            self._lead = lead if levels[lead] > 0.0 else None
        for kind in levels:
            t['pad_' + kind] = levels[kind] if self._lead == kind else 0.0
        t['cue_spin'] = (onset(spin) if amps is not None else levels['spin']) if self._lead == 'spin' else 0.0
        x = {'spin': spin, 'lock': lock, 'slide': slide}.get(self._lead)         # the pad plays an event: the plain parts leave it (by the onset, not the power-scaled level)
        t['pad_on'] = 0.0 if x is None else onset(x) if amps is not None else levels[self._lead]
        # ABS, per game (docs/telemetry-channels.md): ACR sends abs_active (used as sent); FH6 sends none: derived from the foot brake and each braked wheel's slip oscillating around
        # the peak (_abs_derived); RBR's rally cars have no ABS (none, no fallback)
        sent = getattr(s, 'abs_active', None)
        foot = _num(getattr(s, 'brake', None)) or 0.0
        derive = sent is None and str(getattr(s, 'game', None)).startswith('forza')
        t['abs'] = 0.5 if sent is True or (derive and self._abs_derived(foot, v, units or [])) else 0.0
        rumble = _worst(getattr(s, 'surface_rumble', None)) if isinstance(getattr(s, 'surface_rumble', None), (tuple, list)) \
            else _num(getattr(s, 'surface_rumble', None))
        t['road'] = _sat(abs(rumble or 0.0)) * 0.35 * _sat(((v or 0.0) - 1.0) / 5.0)

    def _slip_power(self, s, v, units, drive, mass):
        """{spin, lock, slide: W} the tyres dissipate: the sum over the wheels past their peak of friction force x slip speed;
        None without a ground speed. Spin: the driven wheels, lock: the braked ones (slip ratio units x PEAK_RATIO x the ground
        speed), slide: v sin of the slip angle (units x PEAK_ANGLE). The force: the game's own per-wheel `tyre_fx`, `tyre_fy` (ACR),
        else Newton's total, mass x |accel|, shared by load over the wheels that carry that force (all four for a lateral force and a
        foot brake, the rears for a handbrake alone, the driven for a drive force), then summed over those past their peak (see the
        constants' comment)."""
        if v is None:
            return None
        v = max(v, 0.0)
        load = getattr(s, 'tyre_load', None)
        if isinstance(load, (tuple, list)) and len(load) == 4 and all(_num(x) is not None for x in load):
            loads = [max(float(x), 0.0) for x in load]
        else:
            loads = [mass * GRAVITY / 4.0] * 4
        fx, fy = (getattr(s, k, None) for k in ('tyre_fx', 'tyre_fy'))
        sent = all(isinstance(f, (tuple, list)) and len(f) == 4 and all(_num(x) is not None for x in f) for f in (fx, fy))
        accel = getattr(s, 'accel', None)
        newton = [None, None]                                   # the car's total longitudinal and lateral force, m |a|
        if not sent and isinstance(accel, (tuple, list)) and len(accel) > 1 and _num(accel[0]) is not None and _num(accel[1]) is not None:
            newton = [mass * abs(accel[0]), mass * abs(accel[1])]

        def force(i, axis, carriers):
            """Wheel i's friction force on an axis (0 longitudinal, 1 lateral): the game's, else its load's share of Newton's total
            over the `carriers` of that force."""
            if sent:
                return abs((fx, fy)[axis][i])
            if newton[axis] is None:
                return MU_PAST_PEAK * loads[i]                   # (no force and no acceleration sent)
            total = sum(loads[j] for j in carriers)
            return newton[axis] * (loads[i] / total if total > 0.0 else 1.0 / len(carriers))

        out = {'spin': 0.0, 'lock': 0.0, 'slide': 0.0}
        every = (0, 1, 2, 3)
        if units:
            driven = (0, 1) if drive == 'fwd' else (2, 3) if drive == 'rwd' else every
            pedal, hand = _num(getattr(s, 'brake', None)) or 0.0, _num(getattr(s, 'handbrake', None)) or 0.0
            braking = (2, 3) if hand > 0.05 and pedal <= 0.05 else every      # (a handbrake alone brakes the rears)
            for i in driven:
                if i < len(units) and units[i] is not None and units[i] > 1.0:
                    out['spin'] += force(i, 0, driven) * units[i] * PEAK_RATIO * max(v, V_FLOOR)
            if max(pedal, hand) > 0.05 and v > V_FLOOR:
                for i in braking:
                    if i < len(units) and units[i] is not None and units[i] < -1.0:
                        out['lock'] += force(i, 0, braking) * -units[i] * PEAK_RATIO * v
            engine, rated = self.power['engine'], self.power['rated']
            out['spin'] = min(out['spin'], ETA * max(engine, 0.1 * rated))      # (never more than the wheels are given)
        angles, share = self._wheel_angles(s)
        gate = _sat((v - 2.0) / 6.0)                            # (no scrub standing still: the same fade as the slide's units, once)
        for i, a in enumerate(angles):
            if a is not None and a * gate > 1.0:
                out['slide'] += share * force(i, 1, every) * math.sin(min(a * PEAK_ANGLE, SLIDE_ANGLE_MAX)) * v
        return out

    @staticmethod
    def _wheel_angles(s):
        """([FL, FR, RL, RR] slip angle in units of the peak, the share of the weight each carries): per wheel where the game
        sends them (ACR `tyre_slip_angle`, FH6 `slip_angle`), else the worse axle's alone (RBR's derived angle) on all four
        with AXLE_SHARE."""
        normalised = getattr(s, 'slip_kind', None) == 'normalised'
        for name, scale in (('slip_angle', 1.0 if normalised else 1.0 / PEAK_ANGLE), ('tyre_slip_angle', 1.0 / PEAK_ANGLE)):
            raw = getattr(s, name, None)
            if isinstance(raw, (tuple, list)) and len(raw) == 4:
                return [None if _num(a) is None else abs(a) * scale for a in raw], 1.0
        one = Synth._angle_units(s)
        return ([one] * 4, AXLE_SHARE) if one is not None else ([None] * 4, 1.0)

    def _hop_rhythm(self, s):
        """The sliding axle's vertical rhythm (the stick-slip and hop under a slide), as a signed z (-3..3; 0 at the band's
        own rms, which has a floor in physical units, HOP_FLOOR, so a flat trace is no rhythm): the sum of the leading axle's
        two wheels' band-passed (HOP_BAND: what the strong motor renders) load (tyre_load, N: ACR and RBR send it), else
        suspension velocity (susp_vel, m/s), travel (susp, m) or travel share (susp_norm). The axle is the one with the larger
        slip angle (all four wheels where the game sends none: RBR). Every wheel's filters run on every pass. None where the
        game sends none of the channels (the slide stays steady). Several updates between two renders (the live shaker's)
        leave it as it was: time passes in the render."""
        h = self._hop
        for name in ('tyre_load', 'susp_vel', 'susp', 'susp_norm'):
            ch = getattr(s, name, None)
            if isinstance(ch, (tuple, list)) and len(ch) == 4 and all(_num(c) is not None for c in ch):
                break
        else:
            h['have'] = False
            return None
        if h.get('name') != name:
            h['have'], h['name'] = False, name                       # (another channel: other units, the filters start over)
        dt = self._clock - h['last']
        if h['have'] and dt <= 0.0:
            return h['z']
        h['last'] = self._clock
        if dt > 0.5 or not h['have']:
            h['have'] = True
            for i in range(4):
                h['mean'][i], h['lo'][i], h['mid'][i] = ch[i], 0.0, 0.0
            h['rms'], h['z'] = 0.0, 0.0
            return 0.0
        a_lo, a_mid = 1.0 - math.exp(-dt * 2.0 * math.pi * HOP_BAND[1]), 1.0 - math.exp(-dt * 2.0 * math.pi * HOP_BAND[0])
        band = []
        for i in range(4):
            h['mean'][i] += (ch[i] - h['mean'][i]) * (1.0 - math.exp(-dt / 2.0))
            x = ch[i] - h['mean'][i]
            h['lo'][i] += (x - h['lo'][i]) * a_lo                 # (the band: below 3 Hz, minus below 0.5 Hz)
            h['mid'][i] += (x - h['mid'][i]) * a_mid
            band.append(h['lo'][i] - h['mid'][i])
        angles = getattr(s, 'tyre_slip_angle', None) or getattr(s, 'slip_angle', None)
        if not isinstance(angles, (tuple, list)) or len(angles) != 4 or None in angles:
            axle = (0, 1, 2, 3)
        else:
            axle = (0, 1) if abs(angles[0]) + abs(angles[1]) >= abs(angles[2]) + abs(angles[3]) else (2, 3)
        mix = sum(band[i] for i in axle)
        h['rms'] += (mix * mix - h['rms']) * (1.0 - math.exp(-dt / 3.0))
        h['z'] = max(-3.0, min(3.0, mix / math.sqrt(h['rms'] + HOP_FLOOR[name] ** 2)))
        return h['z']

    def _abs_derived(self, brake, v, units):
        """Whether ABS works, for a game that sends no abs_active (FH6 only: ACR sends the flag, RBR's rally cars have no ABS): the FOOT brake pressed (ABS_BRAKE, the handbrake
        is not ABS), the car moving (ABS_SPEED) and ONE braked wheel's slip (`units`, + spin, - lock, units of the peak) reversing its direction ABS_REVERSALS times within
        ABS_WINDOW_S while it stays around the peak (never over ABS_CEIL units in the window: a wheel locked deep is the driver's lock, not ABS releasing it). Each wheel is counted
        on its own: a mean over the wheels hides the cycle. A cycle of 15 to 25 Hz is folded by a packet rate of 60: the slip's size and sign flip from packet to packet, which is a
        reversal each. Held ABS_HOLD_S past the last evidence. The part then plays at the lock cycle's rate where one is measured, else its own."""
        now = self.idle_time()
        if not self._abs_hist:
            self._abs_hist = [deque() for _ in range(4)]
            self._abs_peak = [deque() for _ in range(4)]
            self._abs_last, self._abs_dir = [None] * 4, [0] * 4
        evidence = False
        for i in range(4):
            u = units[i] if i < len(units) else None
            lock = max(-u, 0.0) if u is not None else 0.0
            hist, peak = self._abs_hist[i], self._abs_peak[i]
            last = self._abs_last[i]
            if last is not None:
                d = lock - last
                if abs(d) > ABS_STEP * max(lock, last, 1.0):
                    way = 1 if d > 0.0 else -1
                    if self._abs_dir[i] and way != self._abs_dir[i]:
                        hist.append(now)
                    self._abs_dir[i] = way
            self._abs_last[i] = lock
            peak.append((now, lock))
            while hist and now - hist[0] > ABS_WINDOW_S:
                hist.popleft()
            while peak and now - peak[0][0] > ABS_WINDOW_S:
                peak.popleft()
            if len(hist) >= ABS_REVERSALS and lock > 0.5 and max(x for _t, x in peak) <= ABS_CEIL:
                evidence = True
        if evidence and brake > ABS_BRAKE and v is not None and v > ABS_SPEED:
            self._abs_until = now + ABS_HOLD_S
        return now < self._abs_until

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

    def _segment_units(self, s, v, brake=0.0):
        """RBR: slip ratio in units of the peak per wheel from each tyre's turning (_Segments) against the car's shipped
        tyre radius (the segment counter's own geometry gives 0.313 m against the table's 0.315, and coasting wheels read
        0.98 of the ground speed, as the game's own wheel speed does: no radius is learnt). A wheel's deviation counts
        beyond 3 sigma of its timing (and one segment where it has stopped changing) only. None where the car has no radius or a wheel has not turned enough."""
        rot = self._segments.feed(getattr(s, 'tyre_contact', None), getattr(s, 'steps', None))
        if self._tyre_radius is None:
            from . import car_data
            entry = car_data.entry(getattr(s, 'car', None))
            radii = [r for pair in ((entry or {}).get('tyre_radius_m') or {}).values() for r in pair]
            self._tyre_radius = sum(radii) / len(radii) if radii else 0.0
        if not self._tyre_radius or not rot or None in rot:
            return None
        out = []
        rot = [abs(w) for w in rot]                             # (reversing turns them the other way)
        mean = sum(rot) / 4.0 * self._tyre_radius
        wheels = _num(getattr(s, 'wheels_speed', None))
        scale = 1.0
        if wheels is not None and 0.0 < mean and wheels < LOW_WHEELS:   # a few segments a second: the window lags the mean, so the
            scale = wheels / mean                                       # game's own mean wheel speed sets it, the segments the spread
        for w, rel, slack in zip(rot, self._segments.error, self._segments.slack):
            w *= scale
            u = (w * self._tyre_radius - v) / max(v, V_FLOOR) / PEAK_RATIO
            noise = (3.0 * rel * w + slack) * self._tyre_radius / max(v, V_FLOOR) / PEAK_RATIO
            out.append(math.copysign(max(abs(u) - noise, 0.0), u))
        for a, b in ((0, 1), (2, 3)):                           # an axle's mean: in a corner the outer wheel runs fast
            out[a] = out[b] = 0.5 * (out[a] + out[b])
        if wheels is not None:                                  # the game's own mean wheel speed is delivered too: wheelspin it
            spin = (wheels - v) / max(v, V_FLOOR) / PEAK_RATIO  # shows, no wheel reads under (the window lags, the radius is 1 % out)
            if spin > 0.0:                                      # (on the brake or the handbrake a locking wheel keeps its own)
                free = brake <= 0.05 and not getattr(s, 'handbrake', None)
                out = [max(u, spin) if free or u >= 0.0 else u for u in out]
        return out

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
        if rot is None and v is not None and getattr(s, 'game', None) == 'rbr':
            out = self._segment_units(s, v, brake)                     # RBR: each tyre's turning from its segment counter
            if out is not None:
                return out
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
        if raw is not None:
            return abs(raw) / PEAK_ANGLE
        if getattr(s, 'game', None) == 'rbr' and all(getattr(s, n, None) is None for n in
                                                     ('slip_angle', 'combined_slip', 'tyre_slip_angle')):
            return Synth._derived_angle_units(s)                # RBR sends no slip angle: derived from the car's motion
        return None

    @staticmethod
    def _derived_angle_units(s):
        """The worse axle's slip angle in units of the peak, from the car's own motion (RBR: vel in the car frame, y to the
        left, the yaw rate and steer positive left): front delta - atan2(vy + a r, |vx|), rear -atan2(vy - b r, |vx|), a and
        b the axles' distances to the centre of mass. delta is steer x the road wheels' lock (the car table's steering lock
        over its ratio, else RbrRack's ALIGN_LOCK), a + b the assumed wheelbase (ffb_carprops.WHEELBASE: telemetry has none)
        split by the drivetrain's weight prior (ffb_forza.front_share), as the FFB engine's own front slip. Checked
        against ACR's sent tyre slip angles (per wheel r2 0.87-0.99, worst axle p95 0.013-0.034 rad, firing agreement 97 %; the front with a fitted lock, so the lock itself is unvalidated); None under 2 m/s or without the channels."""
        vel, yaw, steer = getattr(s, 'vel', None), _num(getattr(s, 'yaw_rate', None)), _num(getattr(s, 'steer', None))
        if not isinstance(vel, (tuple, list)) or len(vel) < 2 or yaw is None or steer is None:
            return None
        vx, vy = _num(vel[0]), _num(vel[1])
        if vx is None or vy is None or abs(vx) < 2.0:
            return None
        from . import ffb_carprops, ffb_forza
        length = ffb_carprops.WHEELBASE
        b = length * ffb_forza.front_share(getattr(s, 'drivetrain', None))
        a = length - b
        front = steer * _road_lock(getattr(s, 'car', None)) - math.atan2(vy + a * yaw, abs(vx))
        rear = -math.atan2(vy - b * yaw, abs(vx))
        return max(abs(front), abs(rear)) / PEAK_ANGLE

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
        return self._render(n, False)

    def render_zones(self, n):
        """(mono, seat, pedals): the same n points, and the seat's and the pedals' own mix of the parts (ZONE_WEIGHTS)."""
        return self._render(n, True)

    def render_parts(self, n):
        """{part: wave}: the same n points as render() split into the engine, the gear clunk, the surge and each traction
        part (spin, lock, abs, slide, road), each at its level: for an output that weighs each part by its own
        frequency (the pad beside the Switch controller)."""
        split = {k: [] for k in PARTS + PAD_PARTS}
        self._render(n, False, split)
        return split

    def _render(self, n, zones, split=None):
        dt = 1.0 / self.rate
        k = 1.0 - math.exp(-dt / 0.02)                            # amplitudes' release smoothing, 20 ms
        ka = 1.0 - math.exp(-dt / ATTACK_S)                       # their attack: fast, an onset must not wait for the smoothing
        kf = 1.0 - math.exp(-dt / 0.03)                           # the firing frequency's, 30 ms
        kn = 1.0 - math.exp(-dt / 0.0012)                         # the scrub noise's low-pass (~130 Hz)
        now, tgt, ph = self._now, self.target, self._phase
        self._clock += n * dt
        tau = 2.0 * math.pi
        out, seat, pedals = [], [], []
        amp_sum = 0.0
        w = ZONE_WEIGHTS
        el, tl = self.engine_level, self.traction_level
        for _ in range(n):
            for key in ('engine', 'spin', 'lock', 'abs', 'slide', 'road', 'pad_spin', 'pad_lock', 'pad_slide', 'cue_spin', 'pad_on'):
                now[key] += (tgt[key] - now[key]) * (ka if tgt[key] > now[key] else k)
            now['hz'] += (tgt['hz'] - now['hz']) * kf
            now['fire'] += (tgt['fire'] - now['fire']) * kf
            hz = min(now['hz'], 0.45 * self.rate)
            for key, f in (('engine', hz), ('spin', 38.0), ('lock', 17.0), ('abs', 14.0), ('lope', 2.7), ('limit', 11.0)):
                ph[key] = (ph[key] + tau * f * dt) % tau
            amp = now['engine']
            if self.idleness > 0.0:
                amp *= 1.0 - 0.28 * self.idleness * (0.5 + 0.5 * math.sin(ph['lope']))
            gate = (1.0 if ph['limit'] < 0.55 * tau else LIMIT_GATE) if self.limiter else 1.0       # (the limiter's cut: for the audio and the seat zones here; the pad and the Switch gate what they SEND)
            amp_sum += amp
            wave = math.sin(ph['engine'])
            if 2.0 * hz < 0.45 * self.rate:
                wave = (wave + 0.4 * math.sin(2.0 * ph['engine'] + 0.6)) / 1.2
            raw = amp * wave
            base = engine = raw * gate
            clunk = surge = 0.0
            if self._thump > 0.01:
                self._thump_t += dt
                self._thump *= math.exp(-dt / self._thump_tau)
                clunk = self._thump * math.sin(tau * CLUNK_HZ * self._thump_t) * ENGINE_PEAK
                engine += clunk
            if self._surge > 0.01:
                self._surge_t += dt
                self._surge *= math.exp(-dt / self._surge_tau)
                surge = self._surge * math.sin(tau * self._surge_hz * self._surge_t) * ENGINE_PEAK
                engine += surge
            noise = self._rand()
            self._lp += (noise - self._lp) * kn
            spin = now['spin'] * math.sin(ph['spin'])
            lock = now['lock'] * math.sin(ph['lock'])
            absw = now['abs'] * (1.0 if math.sin(ph['abs']) > 0.0 else -1.0)
            slide = now['slide'] * self._lp * 4.0
            road = now['road'] * noise
            traction = spin + lock + absw + slide + road
            out.append(engine * el + traction * tl)
            if split is not None:
                for key, value in (('engine', raw * el), ('clunk', clunk * el), ('surge', surge * el), ('spin', spin), ('lock', lock), ('abs', absw), ('slide', slide), ('road', road)):
                    split[key].append(value if key in ENGINE_PARTS else value * tl)
                events = now['pad_on']
                # (power only: a constant wave of c has the amplitude c x sqrt 2 in the pad's mapping, so the level is exact)
                split['pad_strong'].append((now['pad_spin'] + now['pad_lock'] + now['pad_slide'] * self.rhythm['slide']) * PAD_MARGIN * math.sqrt(0.5) * tl)
                split['pad_gate'].append(1.0 - _sat(4.0 * events))
            if zones:
                for i, dest in ((0, seat), (1, pedals)):
                    dest.append(el * (w['engine'][i] * base + w['clunk'][i] * clunk + w['surge'][i] * surge)
                                + tl * (w['spin'][i] * spin + w['lock'][i] * lock + w['abs'][i] * absw
                                        + w['slide'][i] * slide + w['road'][i] * road))
        if n > 0:
            self.pad = {k: now['pad_' + k] * (1.0 if tl > 0.0 else 0.0) for k in ('spin', 'lock', 'slide')}
            self.cue = {'spin': now['cue_spin'] * (1.0 if tl > 0.0 else 0.0)}
            self.parts = {'hz': now['hz'], 'hz_fire': now['fire'], 'order': self.order, 'limit_gate': gate, 'hz_idle': self.hz_range[0], 'hz_top': self.hz_range[1], 'cylinders': self.cylinders, 'car_serial': self.car_serial,
                          'engine': amp_sum / n * el,
                          'thump': (self._thump + self._surge) * ENGINE_PEAK * el if self._thump + self._surge > 0.01 else 0.0,
                          'surge': self._surge * ENGINE_PEAK * el if self._surge > 0.01 else 0.0, 'surge_hz': self._surge_hz,
                          'spin': now['spin'] * tl, 'lock': now['lock'] * tl, 'abs': now['abs'] * tl,
                          'slide': now['slide'] * tl, 'road': now['road'] * tl,
                          'v_spinning': self.motion['spinning'], 'v_braked': self.motion['braked'],
                          'lock_rate': self.motion['lock_rate']}
        return (out, seat, pedals) if zones else out


class _Biquad:
    """A 2nd-order Butterworth section (low or high pass) by the bilinear transform."""

    def __init__(self, hz, rate, high):
        self.z1 = self.z2 = 0.0
        self.tune(hz, rate, high)

    def tune(self, hz, rate, high):
        """New corner frequency; the delay lines are kept, so a running signal goes on without a click."""
        k = math.tan(math.pi * hz / rate)
        q = 1.0 / math.sqrt(2.0)
        norm = 1.0 / (1.0 + k / q + k * k)
        self.b0 = (1.0 if high else k * k) * norm
        self.b1 = (-2.0 if high else 2.0) * self.b0
        self.b2 = self.b0
        self.a1 = 2.0 * (k * k - 1.0) * norm
        self.a2 = (1.0 - k / q + k * k) * norm

    def __call__(self, x):
        y = self.b0 * x + self.z1
        self.z1 = self.b1 * x - self.a1 * y + self.z2
        self.z2 = self.b2 * x - self.a2 * y
        return y


def lr_weights(hz, split=SPLIT_HZ):
    """(low, high) amplitude shares 0..1 of a component at `hz` through a Linkwitz-Riley 4th-order crossover at `split`
    (ErmMapper's own split): 1 / (1 + x^4) and x^4 / (1 + x^4) with x = hz / split, -6 dB each at the split, flat sum."""
    x4 = (max(hz, 0.0) / split) ** 4
    return 1.0 / (1.0 + x4), x4 / (1.0 + x4)


def traction_frequency(parts, part):
    """The ONE frequency a crossover weighs a traction part by: the tread frequency (surface speed / TREAD) where a tyre
    rolls (wheelspin: the spinning wheel's, lock-up and ABS: the braked wheel's), else the frequency the synth renders
    the part at (TRACTION_HZ)."""
    speed = parts.get({'spin': 'v_spinning', 'lock': 'v_braked', 'abs': 'v_braked'}.get(part, ''), None) or 0.0
    hz = speed / TREAD
    return hz if hz >= BELIEVABLE else TRACTION_HZ[part]


def glide_split(now, target, dt, octaves_per_s=2.0):
    """`now` Hz moved toward `target` by at most octaves_per_s octaves per second over `dt` s."""
    step = 2.0 ** (octaves_per_s * dt)
    return min(max(target, now / step), now * step)


def minor_fade(share):
    """The fade of the device that carries the smaller share of a part: 0 at a share of 0.1 or less, a smoothstep
    (3t^2 - 2t^3) rise to 1 at 0.3, 1 beyond (the dominant device, share 0.5 or more, is never faded)."""
    t = min(max((share - 0.1) / 0.2, 0.0), 1.0)
    return t * t * (3.0 - 2.0 * t)


def part_frequencies(parts):
    """{part: Hz}: the ONE frequency a crossover weighs each part by: the engine's firing frequency, the clunk's CLUNK_HZ,
    the surge's own, each traction part's (traction_frequency)."""
    out = {'engine': parts.get('hz') or 0.0, 'clunk': CLUNK_HZ, 'surge': parts.get('surge_hz') or SURGE_HZ}
    out.update({part: traction_frequency(parts, part) for part in TRACTION_PARTS})
    return out


def content_hz(parts, split=SPLIT_HZ):
    """The frequency of what the low device (the pad) mostly plays now: that of the part with the largest level times
    its low share at `split` (part_frequencies); None where nothing plays. What a pad's guard takes off is this
    content, and another actuator may only play it at this frequency."""
    levels = {'engine': parts.get('engine'), 'clunk': parts.get('thump'), 'surge': parts.get('surge')}
    levels.update({part: parts.get(part) for part in TRACTION_PARTS})
    best, at = 0.0, None
    for part, hz in part_frequencies(parts).items():
        size = (levels.get(part) or 0.0) * lr_weights(hz, split)[0]
        if size > best:
            best, at = size, hz
    return at


def pad_traction(gains, waves, n):
    """(low, high) traction waves for the pad's two motors: each traction part by its share (part_gains), the plain spin,
    lock and slide parts only as far as the pad is not playing an event of its own (waves['pad_gate']: they would beat
    against it), and the pad's own events (waves['pad_strong']: spin, lock or slide by the strongest, at the level and rhythm
    of its slip) added in power to the strong motor."""
    gate, own = waves['pad_gate'], waves['pad_strong']
    low = [sum(gains[p][0] * waves[p][i] * (gate[i] if p in PAD_GATED else 1.0) for p in TRACTION_PARTS) + own[i] for i in range(n)]
    high = [sum(gains[p][1] * waves[p][i] for p in TRACTION_PARTS) for i in range(n)]
    return low, high


def full_gains(split=SPLIT_HZ):
    """part_gains for a pad that plays alone: each traction part by the crossover's shares at the frequency it is rendered
    at (TRACTION_HZ), nothing faded, the engine parts whole to both bands (the pad's own filters split them)."""
    out = {p: (1.0, 1.0) for p in ENGINE_PARTS}
    out.update({p: lr_weights(TRACTION_HZ[p], split) for p in TRACTION_PARTS})
    return out


def pad_feed(synth, xo, n, split, route='low', clunk_high=False, engine_gain=None):
    """(strong, weak) amplitudes of a pad after `n` points of `synth`: the engine and traction parts by their shares at
    the crossover (route 'low', beside the Switch controller: part_gains) or whole (route 'full', alone: full_gains),
    through `xo` (an ErmMapper). `engine_gain`: the engine's gain into the low path (the felt law's level, independent of
    the engine order, with what the Switch cannot reach of its share: seat_shaker_hd.HdMapper.pad_engine_gain); None: the part gains' own."""
    waves = synth.render_parts(n)
    gains = part_gains(synth.parts, split, clunk_high) if route == 'low' else full_gains(split)
    if engine_gain is not None and 'engine' in gains:
        gains = dict(gains, engine=(engine_gain, gains['engine'][1]))
    rows = range(n)
    low = [sum(gains[p][0] * waves[p][i] for p in ENGINE_PARTS) for i in rows]
    high = [sum(gains[p][1] * waves[p][i] for p in ENGINE_PARTS) for i in rows]
    traction_low, traction_high = pad_traction(gains, waves, n)
    event = min(math.sqrt(2.0 * sum(x * x for x in traction_low) / n) / PAD_DISPLACE_REF, 1.0)             # (the strong motor's traction event, as an amplitude 0..1: what pushes the engine back)
    xo.displace += (event * event * (3.0 - 2.0 * event) - xo.displace) * (1.0 - math.exp(-n / RATE / PAD_DISPLACE_S))
    keep = 1.0 - (1.0 - PAD_ENGINE_KEEP) * xo.displace                                  # (the engine is a background while an event plays; idle to high is untouched when none does)
    if keep < 1.0:
        low = [x * keep for x in low]
    engine_power, traction_power = sum(x * x for x in low) / n, sum(x * x for x in traction_low) / n
    synth.pad_engine_share = engine_power / (engine_power + traction_power) if engine_power + traction_power > 0.0 else 1.0     # (what the limiter's cut gates on the pad: its engine, not its events)
    return xo.feed_split(low, high, traction_low, traction_high)


def part_gains(parts, split=SPLIT_HZ, clunk_high=False):
    """{part: (low device gain, high device gain)} for two outputs that share the content by frequency. Each part's level
    is split linearly (low(f), high(f), f its own frequency), and the device that carries the smaller share of THAT part
    is faded by minor_fade (the other is not): the gains are applied to the part's waveform (engine, clunk, surge: the
    pad's filters then do the frequency weighting) or are the weights themselves (traction parts, which bypass them).
    `clunk_high`: the clunk goes to the high device whole (the pad's motor was measured too slow to play an event that
    short: seat_shaker_cal.clunk_on_erm), at its own level."""
    out = {}
    for part, hz in part_frequencies(parts).items():
        if clunk_high and part == 'clunk':
            out[part] = (0.0, 1.0)
            continue
        low, high = lr_weights(hz, split)
        fade_low = minor_fade(low) if low < 0.5 else 1.0
        fade_high = minor_fade(high) if high < 0.5 else 1.0
        out[part] = (low * fade_low, high * fade_high) if part in TRACTION_PARTS else (fade_low, fade_high)
    return out


def route_magnitudes(magnitudes, route='full'):
    """An ERM pad's (strong, weak) magnitudes for its place among the outputs: 'full' unchanged, 'low' only the strong
    (heavy, slow) motor, which reproduces the content under the crossover, 'high' only the weak one."""
    strong, weak = magnitudes
    return (strong, 0.0) if route == 'low' else (0.0, weak) if route == 'high' else (strong, weak)


class ErmMapper:
    """The waveform to an ERM pad's two motors, magnitude only: strong (heavy rotor: slow) below SPLIT_HZ, weak
    (light rotor: fast) above, by a Linkwitz-Riley 4th-order split (two cascaded Butterworth sections each side: -6 dB
    at SPLIT_HZ, the two bands sum flat). Each band's amplitude is its smoothed power's root x sqrt 2; ERM_START lifts
    the small values over the motor's stall (nothing below ERM_FLOOR, with a hysteresis so a motor does not chatter)."""

    STEPS = 32                  # magnitudes are quantised to 1/STEPS: a change smaller than that is not sent
    HYSTERESIS = 0.7            # a motor that is on stays on down to this share of ERM_FLOOR

    def __init__(self, rate=RATE, split=SPLIT_HZ, window=0.04):
        self.rate, self.split, self._pt = rate, split, [0.0, 0.0]
        self.k = 1.0 - math.exp(-1.0 / (window * rate))
        self.low = (_Biquad(split, rate, False), _Biquad(split, rate, False))
        self.high = (_Biquad(split, rate, True), _Biquad(split, rate, True))
        self.p = [0.0, 0.0]
        self._on = [False, False]
        self.displace = 0.0             # how far a traction event has pushed the engine back in the strong motor's drive (0..1, smoothed: pad_feed)
        self.cap = 1.0                  # the most an amplitude may reach (above 1: the demand's top, for an output whose curve takes it)

    GLIDE_OCTAVES_PER_S = 2.0           # the crossover moves at most this fast (glide_split)

    def feed_split(self, low_block, high_block, traction_low, traction_high):
        """Two outputs share the content by frequency. `low_block` and `high_block`: the engine-like parts (each already
        faded for its device) through the crossover's low and high filters; `traction_low` and `traction_high`: the
        traction parts weighted and faded per part (they bypass the filters), their power added to the strong and the
        weak motor. (strong, weak) amplitudes 0..1; the ERM motor power is the sum of the parts' powers."""
        k, p = self.k, self.p
        pl, ph = self._pt
        l1, l2, h1, h2 = self.low[0], self.low[1], self.high[0], self.high[1]
        for x, y, tl, th in zip(low_block, high_block, traction_low, traction_high):
            low = l2(l1(x))
            high = h2(h1(y))
            p[0] += (low * low - p[0]) * k
            p[1] += (high * high - p[1]) * k
            pl += (tl * tl - pl) * k
            ph += (th * th - ph) * k
        self._pt = [pl, ph]
        return min(math.sqrt(2.0 * (p[0] + pl)), self.cap), min(math.sqrt(2.0 * (p[1] + ph)), self.cap)

    def set_split(self, split):
        """Move the split live: new coefficients, the filters' and the power smoothers' state kept."""
        self.split = split
        for section in self.low:
            section.tune(split, self.rate, False)
        for section in self.high:
            section.tune(split, self.rate, True)

    def feed(self, block):
        """Take a block of the waveform; (strong, weak) amplitudes 0..1 after it (before the stall lift)."""
        k, p = self.k, self.p
        l1, l2, h1, h2 = self.low[0], self.low[1], self.high[0], self.high[1]
        for x in block:
            low = l2(l1(x))
            high = h2(h1(x))
            p[0] += (low * low - p[0]) * k
            p[1] += (high * high - p[1]) * k
        return min(math.sqrt(2.0 * p[0]), self.cap), min(math.sqrt(2.0 * p[1]), self.cap)

    @classmethod
    def magnitude(cls, amplitude, on=False, start=ERM_START, curve=None, slope=None, feel=None, share=None, xmax=None):
        """One band's amplitude to the motor's magnitude 0..1: off below ERM_FLOOR (`on`: a motor already running goes
        off only below HYSTERESIS of it), else `start` (the device's, ERM_START by default) up to 1, quantised.
        `curve`: the motor's measured response (clean_curve), through which the amplitude is delivered by the shared
        response curve (curve_magnitude; `slope`: the rig's line, `feel`: the threshold in the curve's units, `share`: the calibration's linear share) instead of as equal steps of magnitude; its first
        point is the start."""
        if amplitude < ERM_FLOOR * (cls.HYSTERESIS if on else 1.0):
            return 0.0
        m = curve_magnitude(curve, amplitude, slope, feel, share, xmax) if curve else start + (1.0 - start) * min(amplitude, 1.0)
        return round(m * cls.STEPS) / cls.STEPS

    def magnitudes(self, strong, weak, starts=(ERM_START, ERM_START)):
        """(strong, weak) amplitudes to the two motors' magnitudes, with this mapper's hysteresis state; `starts`: each
        motor's start (erm_start of the device)."""
        out = [self.magnitude(a, self._on[i], start=starts[i]) for i, a in enumerate((strong, weak))]
        self._on = [m > 0.0 for m in out]
        return out[0], out[1]


def delivered_amplitude(magnitude, start=ERM_START, curve=None, slope=None, feel=None, share=None, xmax=None):
    """The amplitude that ErmMapper.magnitude maps to `magnitude` (its inverse): what a pad's motor DELIVERS of the level asked, as an amplitude. 0 where the motor is off; over the
    amplitude asked where its start lifts a small one."""
    if not magnitude > 0.0:
        return 0.0
    lo, hi = 0.0, 4.0
    for _ in range(24):
        mid = 0.5 * (lo + hi)
        if ErmMapper.magnitude(mid, True, start, curve, slope, feel, share, xmax) < magnitude:
            lo = mid
        else:
            hi = mid
    return hi


def curve_response(curve, magnitude):
    """What a motor delivers at `magnitude`, from its measured response `curve` (clean_curve): 0 under its start,
    straight lines between the points, the last point's from there up."""
    if magnitude < curve[0][0]:
        return 0.0
    for (m0, r0), (m1, r1) in zip(curve, curve[1:]):
        if magnitude <= m1:
            return r0 + (r1 - r0) * (magnitude - m0) / (m1 - m0)
    return curve[-1][1]


def response_magnitude(curve, response):
    """The magnitude at which a motor delivers `response`: None under what it delivers at its start (it cannot play
    so little), the last point's magnitude for anything over its most."""
    if response < curve[0][1]:
        return None
    for (m0, r0), (m1, r1) in zip(curve, curve[1:]):
        if response <= r1:
            return m0 + (m1 - m0) * (response - r0) / (r1 - r0) if r1 > r0 else m0
    return curve[-1][0]


class DutyGuard:
    """Protection of one ERM motor against hours of sustained high output; not shaping. `heat` is the mean of the
    DELIVERED level squared over about TAU seconds (a first-order average: the winding's heating goes with the square
    of the drive). While it is under LIMIT x (1 - BAND) nothing is changed. Above that a ceiling comes down from 1,
    reaching sqrt(LIMIT) at LIMIT, and a level over the ceiling is held to it: a level at or under sqrt(LIMIT) (0.71)
    always passes, so a motor is never taken under its start and a quiet passage after a hot one plays as asked. Held
    at full from cold the ceiling starts down after about 0.6 TAU (18 s); a clunk, a lock-up, seconds of wheelspin or
    limiter never move it.

    LIMIT is the published figure: the life of rumble-type vibration motors is tested and stated at 50 % duty at rated
    voltage (Precision Microdrives' life tests run 2 s on, 2 s off, about 1780 h mean time to failure for their
    307-103; the usual industry test is 1 s on, 1 s off), a mean square of 0.5 of full drive. Driving does reach it
    (the strong motor's 30 s mean square peaks at 0.56 in marth's ACR captures with the shipped starts), so what the
    guard takes off a motor is given to the other actuators where the calibration says how (share_load): the seat
    gets the same vibration, each motor less of the work. TAU is a choice with no source (no thermal time constant is
    published for these motors): long enough that every event of a few seconds passes whole.
    docs/seat-shaker.md, "Protection"."""

    LIMIT = 0.5
    BAND = 0.1
    TAU = 30.0

    def __init__(self, limit=LIMIT, tau=TAU, minimum=0.0):
        """`minimum`: a motor that cannot play under this magnitude (the pad's weak motor, WEAK_MIN): where the ceiling falls under it
        the motor is off (ceiling 0) until the heat is back under LIMIT x (1 - BAND), so it cycles, never chattering below its start."""
        self.limit, self.tau, self.minimum = limit, tau, minimum
        self._off = False
        self.heat = 0.0
        self.engaged = False            # the level asked for was held down on the last pass
        self.passes = self.held = 0     # passes with a level asked for, and those where it was held down

    def _raw(self):
        low = self.limit * (1.0 - self.BAND)
        if self.heat <= low:
            return 1.0
        floor = math.sqrt(self.limit)
        return 1.0 - (1.0 - floor) * min((self.heat - low) / (self.limit - low), 1.0)

    def ceiling(self):
        raw = self._raw()
        return 0.0 if self.minimum and (self._off or raw < self.minimum) else raw

    def account(self, asked, delivered, dt):
        """What was delivered for the level asked for (share_load decides it), `dt` s since the last call."""
        self.heat += (delivered * delivered - self.heat) * (1.0 - math.exp(-max(dt, 0.0) / self.tau))
        if self.minimum:
            self._off = self._off and self.heat > self.limit * (1.0 - self.BAND) or self._raw() < self.minimum
        self.engaged = delivered < asked
        if asked > 0.0:
            self.passes += 1
            self.held += self.engaged
        return delivered

    def feed(self, level, dt):
        """The level (0..1) to deliver for the one asked for, `dt` s since the last call."""
        return self.account(level, min(level, self.ceiling()), dt)


def add_by(a, b, law=2.0):
    """Two vibrations' levels together by the exponent they add with (2: powers, unrelated vibrations; 1: amplitudes)."""
    return (max(a, 0.0) ** law + max(b, 0.0) ** law) ** (1.0 / law)


def share_load(levels, guards, curves, dt, steps=32, law=2.0, weak_min=0.0):
    """A pad's two motors' magnitudes ((strong, weak), after all mapping) through their DutyGuards, the load shared:
    what a guard takes off one motor is given to the other where both have a measured response curve (`curves`:
    clean_curve or None each, in the same units: the pad's own sensor), so that the vibration delivered is the same.
    Two motors' vibrations add as powers (they do not turn in step; `law` 2, or 1 where this pad's were measured to
    add as amplitudes: seat_shaker_cal.interaction_use), so the other motor is raised until its response to that
    power has grown by what the held one's lost; never over its own ceiling, and a motor that is off is only
    started where the missing vibration is at least what it delivers at its start (nothing is added). Returns
    (magnitudes, info): info['engaged'] a guard held a motor, info['wanted'] the vibration asked for and
    info['lost'] what is still missing after the sharing (both to the power `law`, in the curves' units: the caller may
    hand the rest to another output), info['blind'] a held motor has no curve (its loss cannot be made up). `weak_min`: the
    weak motor plays 0 or this and more: a hold that leaves it between is 0, and what it asked for is lost (once), so the guard
    accounts what is really sent."""
    ceilings = [g.ceiling() for g in guards]
    out = [int(min(l, c) * steps) / steps if l > c else l for l, c in zip(levels, ceilings)]
    if weak_min and 0.0 < out[1] < weak_min:
        out[1] = 0.0
    engaged = [o < l for o, l in zip(out, levels)]
    lost, blind = 0.0, False
    wanted = sum(curve_response(c, l) ** law for c, l in zip(curves, levels) if c)
    for i in (0, 1):
        if engaged[i] and curves[i]:
            lost += curve_response(curves[i], levels[i]) ** law - curve_response(curves[i], out[i]) ** law
        elif engaged[i]:
            blind = True
    for j in (0, 1):
        if lost <= 0.0 or engaged[j] or not curves[j]:
            continue
        have = curve_response(curves[j], out[j])
        want = min((have ** law + lost) ** (1.0 / law), curve_response(curves[j], min(ceilings[j], 1.0)))
        m = response_magnitude(curves[j], want)
        if m is None:
            continue
        m = min(int(m * steps + 1e-9) / steps, int(min(ceilings[j], 1.0) * steps) / steps)      # (down: never more than was lost)
        gained = curve_response(curves[j], m) ** law - have ** law
        if m > out[j] and gained > 0.0:
            out[j] = m
            lost = max(lost - gained, 0.0)
    for i in (0, 1):
        guards[i].account(levels[i], out[i], dt)
    return (out[0], out[1]), {'engaged': any(engaged), 'wanted': wanted, 'lost': lost if any(engaged) else 0.0, 'blind': blind}
