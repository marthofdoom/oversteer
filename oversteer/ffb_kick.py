"""Kickback: the sharp onset of the scrub couple at the moment of contact, in one direction only.

A one-sided kerb hit, a lifted inside wheel or a dirt edge steps Fx_FL - Fx_FR, and a real wheel tugs at that moment
the way the new drag pulls (the sign of -(the Fx step), front_torque's scrub-term convention), then releases back
toward the steady value, never past it. The steady part of the couple is "Drive pull" (RackForce.pull_scrub); this
module adds only the onset. (The first Kickback played the high-pass of the couple: 88 % of its events reversed,
a push followed by an opposite pull, and felt like tugs in the opposite direction.)

A trigger is a front contact-normal angle step of NORMAL_STEP within WINDOW, or a lift onset (one front load under
LIFT_LOW, the other over LIFT_HIGH), together with a step of Fx_FL - Fx_FR of FX_STEP within the same window, over
MIN_SPEED. The pulse is a raised-cosine rise over RISE to an amplitude A = KICK_K * SCRUB * |dFx| / ratio * (1 -
boost slope) (driver Nm), then an exponential decay with DECAY. It never crosses zero: a trigger during a pulse may
only raise the amplitude in the same direction; an opposite one is ignored until the pulse is under REVERSE_OK of
its amplitude. A pulse ends under END of its amplitude; the next fresh one waits GAP more. A gap in the samples
or a new car resets it.

A caller with no Fx and contact normals (Forza, RBR) injects its own trigger: `update(..., trigger=dfx)` takes `dfx`, the
step of Fx_FL - Fx_FR (N, signed), for the event in place of the Fx and contact-normal test; `share` asks the rack's
`kick_trigger(sample)` for it (None: no event, and then the Fx and normal test runs as usual).
"""
import collections
import math

from . import ffb_carprops
from . import wheel_torque

SCRUB = 0.0155                           # m: the physical scrub radius (ffb_engine.SCRUB)
KICK_K = 0.20                            # share of the couple's step (1 - boost slope) the driver feels (the old K_FAST)
KICK_CAP = 0.25                          # share of full scale the pulse may add (rally setups keep steady cornering under the
                                         # peak: headroom for the spikes; the 12 ms rise and 60 ms decay keep the thermal mean small)
TOTAL_CAP = 1.0                          # the steering share plus the pulse is clamped here: full scale
HIT_SLOPE = -0.0492                      # Fx_FL - Fx_FR per N of Fz_FL - Fz_FR, over WINDOW: a wheel rolling over a bump or into a rut takes
                                         # a longitudinal force of its load step times the tangent of the contact's slope, backwards (c = -tan, 2.8 deg).
                                         # Fitted on ACR's true tyre_fx against tyre_load (scripts/ffb-hit-fit.py: five drives, held out by drive, c -0.038 to -0.055,
                                         # sign right in 53-94 % of the steps, r2 0.0-0.2: the rest of Fx is the drive and brake torque); for a game with no Fx
HIT_DIRECTION = False                    # OFF: the sign of a one-sided hit from the struts' load step is not reliable. ACR's sign agreement of
                                         # c * dFz with the true dFx by step size: the Alpine 0.60 rising to 0.95 with size, the Fabia, the Quattro and
                                         # 20261121-203413 0.51-0.65 at every size, and no gate by wheel or step type moves it more than 0.05. And as a Kickback
                                         # trigger it is not derivable: RBR's strut force is not a contact-load step (12-19 % of the time on against ACR's 0-1 %).
                                         # The code stays (hit_couple, RbrRack.kick_trigger, the impact pulse's sign) for a better estimate
OVERALL_KICK = True                      # "Kickback" default
OVERALL_KICK_LEVEL = 100                 # ... and its level, % of the amplitude (100 = the physically derived KICK_K)


def hit_couple(sample):
    """The front couple Fx_FL - Fx_FR (N) of a game that sends the wheels' vertical load and no Fx (RBR: the strut force): HIT_SLOPE times
    Fz_FL - Fz_FR, so its step over a window is the one-sided hit's force. None without the loads, or while HIT_DIRECTION is off."""
    if not HIT_DIRECTION:
        return None
    load = getattr(sample, 'tyre_load', None)
    try:
        left, right = float(load[0]), float(load[1])
    except (TypeError, IndexError, ValueError):
        return None
    if not (math.isfinite(left) and math.isfinite(right)) or abs(left) > 1e6 or abs(right) > 1e6:
        return None
    return HIT_SLOPE * (left - right)


class Kick:
    RISE = 0.012                         # s: raised-cosine rise
    DECAY = 0.060                        # s: exponential decay time constant
    WINDOW = 0.050                       # s: the span the steps are taken over
    NORMAL_STEP = 0.15                   # rad: step of the front contact normals' angle
    LIFT_LOW, LIFT_HIGH = 150.0, 1500.0  # N: one front load under / the other over: a lift onset
    FX_STEP = 1500.0                     # N: step of Fx_FL - Fx_FR within the window
    MIN_SPEED = 8.0                      # m/s
    REVERSE_OK = 0.10                    # an opposite trigger counts once the pulse is under this share of its amplitude
    END = 0.01                           # the pulse has ended under this share of its amplitude
    GAP = 0.10                           # s: refractory after a pulse ends
    SAMPLE_GAP = 0.05                    # s without a sample: everything starts again

    def __init__(self):
        self._car = None
        self.pulses = 0                  # fresh pulses started (a raise or a restart in the decay is the same pulse)
        self.reset()

    def reset(self):
        self._t = None
        self._hist = collections.deque()  # (t, normal angle, Fx_FL - Fx_FR, lifted)
        self._active = False
        self._t0 = 0.0
        self._v0 = 0.0                   # the value the rise starts from (signed)
        self._amp = 0.0                  # the amplitude (signed Nm)
        self._quiet_until = -math.inf

    @staticmethod
    def _angle(sample):
        normals = getattr(sample, 'contact_normal', None)
        try:
            a, b = normals[0], normals[1]
            na, nb = math.sqrt(sum(c * c for c in a)), math.sqrt(sum(c * c for c in b))
            if na > 1e-9 and nb > 1e-9:
                return math.acos(min(max(sum(x * y for x, y in zip(a, b)) / (na * nb), -1.0), 1.0))
        except (TypeError, IndexError, ValueError):
            pass
        return None

    def _step(self, t, sample, dfx):
        """The step of Fx_FL - Fx_FR over the window if this sample is a one-sided event, else None."""
        load = getattr(sample, 'tyre_load', None)
        lifted = False
        if load is not None and len(load) >= 2 and load[0] is not None and load[1] is not None:
            lifted = (load[0] < self.LIFT_LOW and load[1] > self.LIFT_HIGH) or (load[1] < self.LIFT_LOW and load[0] > self.LIFT_HIGH)
        angle = self._angle(sample)
        hist = self._hist
        hist.append((t, angle, dfx, lifted))
        while len(hist) > 1 and t - hist[1][0] >= self.WINDOW:
            hist.popleft()               # (the oldest kept is the latest sample at least WINDOW back, if any)
        old = hist[0]
        if t - old[0] < self.WINDOW * 0.5 or t - old[0] > self.WINDOW * 3.0:
            return None
        step = dfx - old[2]
        if abs(step) < self.FX_STEP:
            return None
        normal = angle is not None and old[1] is not None and angle - old[1] >= self.NORMAL_STEP
        if normal or (lifted and not old[3]):
            return step
        return None

    def _value(self, t):
        if not self._active:
            return 0.0
        tau = t - self._t0
        if tau < self.RISE:
            return self._v0 + (self._amp - self._v0) * 0.5 * (1.0 - math.cos(math.pi * tau / self.RISE))
        return self._amp * math.exp(-(tau - self.RISE) / self.DECAY)

    def update(self, t, sample, car, ratio, slope, trigger=None, scrub=None):
        """The pulse (driver Nm, signed like the front torque) for this sample. `slope`: a callable returning the boost
        curve's slope at the sample's column torque (called only when a trigger is taken). `trigger`: an injected
        step of Fx_FL - Fx_FR (N) standing for the event; given, the sample's own Fx and normals are not looked at. `scrub`: the car's
        scrub radius (m) where it is known (SCRUB otherwise)."""
        if car != self._car or self._t is None or not 0.0 <= t - self._t <= self.SAMPLE_GAP:
            self.reset()
            self._car = car
        self._t = t
        if trigger is not None:
            step = trigger if math.isfinite(trigger) and trigger else None
        else:
            fx = getattr(sample, 'tyre_fx', None)
            try:
                dfx = fx[0] - fx[1]
            except (TypeError, IndexError):
                dfx = math.nan
            if not math.isfinite(dfx):
                return self._value(t)
            step = self._step(t, sample, dfx)
        y = self._value(t)
        if self._active and t - self._t0 >= self.RISE and abs(y) < self.END * abs(self._amp):
            self._active = False
            self._quiet_until = t + self.GAP
            y = 0.0
        speed = getattr(sample, 'speed', None)
        if step is not None and speed is not None and abs(speed) > self.MIN_SPEED and ratio:
            sign = -1.0 if step > 0 else 1.0
            if self._active:
                # (same direction: may raise; opposite: only once the pulse is down)
                allowed = sign * self._amp > 0 or abs(y) < self.REVERSE_OK * abs(self._amp)
            else:
                allowed = t >= self._quiet_until
            if allowed:
                amp = KICK_K * (SCRUB if scrub is None else scrub) * abs(step) / ratio * (1.0 - slope()) * sign
                if self._active and sign * self._amp > 0:
                    if abs(amp) > abs(self._amp):
                        if t - self._t0 < self.RISE:
                            self._amp = amp          # still rising: the target moves
                        else:
                            self._v0, self._t0, self._amp = y, t, amp
                elif abs(amp) > 0.0:
                    self._v0 = y if self._active else 0.0
                    self._t0, self._amp, self._active = t, amp, True
                    self.pulses += 1
                y = self._value(t)
        return y

    def share(self, rack, sample, share, ratio, assist):
        """The steering share (of full scale) plus the pulse, clamped at TOTAL_CAP; `share` itself while the kickback
        is off, at level 0 or without a wheel peak. `rack` is the RackForce (its settings and car)."""
        level = rack.kick_level
        if not rack.kick_on or level <= 0.0:
            self.reset()
            return share
        ratio = rack.ratio if ratio is None else ratio
        cls = rack.assist if assist is None else assist
        peak = rack.wheel_peak or wheel_torque.DEFAULT_PEAK_NM
        speed = getattr(sample, 'speed', None)

        def slope():
            mz = rack_front_torque(rack, sample)
            column = mz / ratio if mz is not None else getattr(rack, 'column', None)      # (RBR: the game's recovered column torque)
            if column is None:
                return 1.0
            c = 0.0 if rack.power_steering() == 'off' else cls * rack.assist_level()
            return ffb_carprops.driver_slope(column, speed, c, not rack.classic())

        kick_trigger = getattr(rack, 'kick_trigger', None)
        nm = self.update(rack._now, sample, rack.car, ratio, slope, kick_trigger(sample) if kick_trigger else None, getattr(rack, 'kick_scrub', None))
        add = max(-KICK_CAP, min(KICK_CAP, nm / peak * rack.strength * level))
        if add == 0.0:
            return share
        return max(-TOTAL_CAP, min(TOTAL_CAP, share + add))


def rack_front_torque(rack, sample):
    from . import ffb_engine
    front = getattr(rack, '_front', None)
    if front is not None:
        return front(sample, rack.trail, 0.0)
    return ffb_engine.front_torque(sample, rack.trail, 0.0, clamp=True)
