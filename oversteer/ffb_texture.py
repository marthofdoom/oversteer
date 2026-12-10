"""Countersteer FFB texture: small vibrations from the telemetry, added on
top of the steering force (ffb_engine.RackForce) while Countersteer plays
it. marth: "any rumble very subtle, it is disruptive if strong": every
part is capped at a few % of full scale, their sum at TOTAL_CAP and at a
quarter of the steering force now (plus a small floor), and it all goes
through a master level (default 30 %).

Four parts, each from the sample in hand (ACR through bridge version 5,
333 a second, one per physics step):

- road: the front struts' vertical forces (RBR's strut force, ACR's tyre_load) band-passed 6-30 Hz through the front axle's two
  laws, the scrub couple of the left-right difference and the load sensitivity of the sum times ay / g (RoadTexture: fitted on
  ACR's true tyre forces, no cap, no tanh), through the rack's chain to the hands. Forza has no loads: its hand-shaped road
  stays (ShapedRoadTexture, travel velocity, tanh to a cap).
- impact: a landing or a hit, from the front wheels' load rising by more
  than its mean within 35 ms, either out of the air (the load under 15 %
  of its mean first) or with the contact normals stepping (a ledge, a
  rock): one pulse, rate-limited, of zero net area (it never pulls): a short half-sine toward the wheel
  that came down (the step of Fx_FL - Fx_FR gives the side) and a slow return.
- lock: the front wheels locking under braking (slip ratio past 0.3 with
  the brake on): a 40 Hz sine only while they lock. From the wheels'
  speed against the car's (1 - wheel speed / speed, a ratio whatever the
  game's slip unit; the radius learnt while they roll free), the game's
  own slip ratio until then. ACR leaves its ABS and kerb vibrations at 0:
  not used.
- engine: the engine's firing vibration through the column, from the rpm
  (class EngineHum). Rev-aware: its frequency is the firing frequency
  rpm / 60 * cylinders / 2 (a four-stroke fires every cylinder once in two
  turns), its amplitude highest at idle and with the throttle open, lowest
  at the top of the revs on a closed throttle. It stays while the car
  stands (a real idle shakes the column) and goes when the engine is off.
- surface (gravel, kerbs): not built; ACR sends no surface. It would be
  one more part here.

No DC: the sum of the parts goes through a DC blocker (DC_HZ high-pass)
before the limiter. The parts alone need not average to zero: tanh after
the road's band-pass turns a lopsided input (a kerb's sawtooth under one
wheel) into a steady pull, which the blocker takes out. The limiter is a
gain (a peak follower), not clipping, so it adds no DC of its own; its
limit is also kept within the headroom FULL - |steering force|, so the
engine's clamp never cuts one side of it. No steps: it ramps in over ONSET after any start (or a gap), and the level
and the parts' switches slew over SLEW.

Games: TEXTURE_GAMES only. The hook for others is that list: a game whose
telemetry arrives at 60 a second would have it 16 ms late and alias the
road band, so it needs its own parts (or none) first. Richard Burns Rally:
the road part from the strut load and the impact
from the tyre load, stepped with each telemetry sample; no lock part (it has
no wheel speeds); the engine hum from the rpm.

Forza Horizon ('forza-fh', ForzaCues): its telemetry is 60 a second, so the parts that live above 20 Hz are made by
oscillators the engine steps every pass (1 ms) from the newest sample, and the sample-driven ones are band-limited to
20 Hz: the road from the FL - FR travel rate, 4 to 20 Hz only; the surface (surface_rumble) as 20 to 40 Hz noise; a
rumble strip under a front wheel as a sawtooth at the speed over the strip pitch (to 70 Hz); landings from the
suspension travel (all four under 0.02 of travel, then the fronts rising); the lock from the wheels' rotation against the
car's speed (LockCue, its target once per sample, its 40 Hz sine every pass; the game's normalised slip_ratio is not a
ratio and is not used). The engine hum is the same."""
import math

from . import ffb_kick

FULL = 32767                             # ext_force full scale (ffb_engine.FULL)

TEXTURE_GAMES = ('acr', 'rbr', 'forza-fh')   # the games it is tuned for (the hook for others)
NO_LOCK_GAMES = ('rbr',)                 # ... of which these send no wheel speeds: the lock part is off
FORZA_GAMES = ('forza-fh',)              # ... and these are Forza's, 60 a second (ForzaCues)
SUSP_VEL_GAMES = ('rbr',)                # ... and these send the strut velocity itself (no travel to differentiate)

PARTS = ('road', 'impact', 'lock', 'engine')
LEVEL = 0.30                             # the master level's default (0..1)
TOTAL_CAP = 0.08                         # share of full scale: the sum of every part, at level 100 %
STEER_SHARE = 0.25                       # ... and never past this share of |steering force| now ...
FLOOR = 0.015                            # ... plus this (of full scale), so a straight keeps a little
DC_HZ = 4.0                              # Hz: the sum's DC blocker (after every nonlinearity but the limiter)
LIMIT_RELEASE = 0.3                      # s: the limiter's peak follower lets go over this
ONSET = 0.3                              # s: it ramps in after a start or a gap
SLEW = 0.3                               # s: the level and the switches move 0 -> 1 in this
GAP = 0.05                               # s between samples: the longest step the filters take (a longer gap up to GAP_HOLD counts as one step of this)
GAP_FADE = 0.15                          # s: the texture ramps back in over this after a held gap (the restarted filters' own transient is not played)
GAP_HOLD = 0.25                          # s between samples past which everything starts again (a frame hitch or a rate dip is shorter: the texture holds its state
                                         # and carries on; it used to start again after 50 ms: 0.3 s ramp-in on a 0.3 s level, about 0.4 s of silence)
G = 9.80665                              # m/s^2
MIN_SPEED = 2.0                          # m/s: no texture standing (it ramps with speed up to 2x this)


def _finite_num(x):
    return x is not None and math.isfinite(x)


def _finite(values, n):
    """The first n values as a tuple of finite floats, or None."""
    if values is None or len(values) < n:
        return None
    out = tuple(float(v) for v in values[:n])
    return out if all(math.isfinite(v) for v in out) else None


class _HighPass:
    """First-order high-pass, dt-aware (the engine may skip samples)."""

    def __init__(self, hz):
        self.rc = 1.0 / (2.0 * math.pi * hz)
        self.reset()

    def reset(self):
        self.x = None
        self.y = 0.0

    def step(self, x, dt):
        if self.x is None:
            self.x, self.y = x, 0.0
            return 0.0
        a = self.rc / (self.rc + dt)
        self.y = a * (self.y + x - self.x)
        self.x = x
        return self.y


class _LowPass:
    def __init__(self, hz):
        self.rc = 1.0 / (2.0 * math.pi * hz)
        self.reset()

    def reset(self):
        self.y = None

    def step(self, x, dt):
        if self.y is None:
            self.y = x
        else:
            self.y += (x - self.y) * dt / (self.rc + dt)
        return self.y


class _Band:
    """The road's band, ROAD_BAND Hz: two first-order high-passes and two low-passes."""

    def __init__(self, lo, hi):
        self._hp = (_HighPass(lo), _HighPass(lo))
        self._lp = (_LowPass(hi), _LowPass(hi))

    def reset(self):
        for f in self._hp + self._lp:
            f.reset()

    def step(self, x, dt):
        for f in self._hp + self._lp:
            x = f.step(x, dt)
        return x


class RoadTexture:
    """The road, kerbs and gravel at the front wheels, from the vertical forces the road puts in: Newtons of strut or tyre load (RBR's strut
    force, ACR's tyre_load), band-passed ROAD_BAND, through the front axle's two laws. Fitted and validated on ACR's true tyre forces
    (scripts/ffb-hit-fit.py: five drives, held out by drive; r2 0.18-0.53, the derived rms 0.4-0.8 of the true band's):
      the scrub couple  tau = -scrub * HIT_SLOPE * bp(Fz_FL - Fz_FR)  (a one-sided load step is a longitudinal force of its slope's tangent,
          acting on the scrub radius: the same estimate as the hit direction, ffb_kick.HIT_SLOPE), and
      the load sensitivity  tau = -ROAD_TRAIL * (ay / g) * bp(Fz_FL + Fz_FR)  (a tyre's side force is the load times its use, which is the
          axle's ay / g: a load ripple is a side-force ripple, and the pneumatic plus the caster trail turn it into torque).
    The fit is on ACR's contact load; its transfer to RBR's strut force is not validated. It plays only where the game sends no tyre forces and
    only on the derived force source (ACR's own Mz and Drive pull already carry this band, and RBR's game source has the game's texture).
    Kingpin Nm in, ext_force out through the rack's chain (ratio, boost curve, hand-force mapping: RackForce.road_gain). No cap and no tanh:
    the sum is only limited by the Texture's headroom limiter."""

    BAND = (6.0, 30.0)                   # Hz: where ACR's true column torque was fitted (the body's 1-3 Hz is 20+ dB down)
    AY_HZ = 2.0                          # Hz: the axle's side-force use ay / g is the slow part
    TRAIL = 0.0276                       # m: -w of the load-sensitivity fit (ACR, pooled; held out by drive -0.021 .. -0.031 ~ the caster trail 0.027)
    MAX_LOAD = 1e6                       # N: past any car: a glitch (NaN, a reset)

    def __init__(self):
        self._diff, self._sum = _Band(*self.BAND), _Band(*self.BAND)
        self._ay = _LowPass(self.AY_HZ)
        self.reset()

    def reset(self):
        self._diff.reset()
        self._sum.reset()
        self._ay.reset()

    def step(self, dt, sample, gain=None):
        """ext_force units. `gain`: (scrub m, ext_force per Nm of kingpin torque) from the rack, None: no model, no texture."""
        load = _finite(sample.tyre_load, 2)
        if load is None or abs(load[0]) > self.MAX_LOAD or abs(load[1]) > self.MAX_LOAD:
            self.reset()
            return 0.0
        accel = getattr(sample, 'accel', None)
        ay = self._ay.step(accel[1] / G if accel is not None and _finite_num(accel[1]) else 0.0, dt)
        diff = self._diff.step(load[0] - load[1], dt)
        total = self._sum.step(load[0] + load[1], dt)
        if gain is None:
            return 0.0
        scrub, per_nm = gain
        return per_nm * (-scrub * ffb_kick.HIT_SLOPE * diff - self.TRAIL * ay * total)


class ShapedRoadTexture:
    """Forza's road, still SHAPED, not derived: its telemetry is 60 a second with no vertical forces, so the front suspension travel rate
    (FL minus FR, band-passed) is all there is: through tanh to a hand cap. The derived road (RoadTexture) needs the loads."""

    HP_HZ = 8.0                          # two first-order stages: body motion (1-3 Hz) is 20+ dB down
    LP_HZ = 60.0                         # the float travel's step noise, differentiated, above this
    V_MAX = 3.0                          # m/s: a per-sample velocity past this is a reset or a teleport (seen: 89)
    V_REF = 0.25                         # m/s band-passed for tanh(1) of the cap
    CAP = 0.04

    def __init__(self, hp_hz=None, lp_hz=None):
        self._hp1, self._hp2 = _HighPass(hp_hz or self.HP_HZ), _HighPass(hp_hz or self.HP_HZ)
        self._lp = _LowPass(lp_hz or self.LP_HZ)
        self.reset()

    def reset(self):
        self._prev = None
        self._hp1.reset()
        self._hp2.reset()
        self._lp.reset()

    def step(self, dt, sample):
        if sample.game in SUSP_VEL_GAMES:
            vel = _finite(sample.susp_vel, 2)
            if vel is None:
                self.reset()
                return 0.0
            vl = min(max(vel[0], -self.V_MAX), self.V_MAX)
            vr = min(max(vel[1], -self.V_MAX), self.V_MAX)
        else:
            travel = _finite(sample.susp, 2)
            if travel is None:
                self.reset()
                return 0.0
            prev, self._prev = self._prev, travel
            if prev is None:
                return 0.0
            vl = min(max((travel[0] - prev[0]) / dt, -self.V_MAX), self.V_MAX)
            vr = min(max((travel[1] - prev[1]) / dt, -self.V_MAX), self.V_MAX)
        x = self._lp.step(self._hp2.step(self._hp1.step(vl - vr, dt), dt), dt)
        return self.CAP * FULL * math.tanh(x / self.V_REF)


class ImpactPulse:
    """A landing or a hit: one pulse of zero net area. Its direction is the step of Fx_FL - Fx_FR at the event
    (the landing wheel's spin-up drag pulls the rack toward that wheel: the sign of the front torque's scrub term,
    -SCRUB * (Fx_FL - Fx_FR), with SCRUB > 0): a one-sided half-sine of LEAD s, then a slow half-sine of RETURN s
    the other way with the same area, so the opposite part is spread thin (its peak LEAD / RETURN of the first
    lobe). Without a step of at least FX_STEP N (or without Fx) the sign is not known: a symmetric pair of
    half-sines, NEUTRAL of the size. (The earlier damped 25 Hz zero-area shape had its largest lobe against its
    sign, and the sign was chance: audit of 20261102-235822.)"""

    WINDOW = 0.035                       # s: the load rise is measured over this
    RISE = 1.0                           # front load rising by its mean (x1) within WINDOW ...
    AIR = 0.15                           # ... from under this share of its mean (a landing) ...
    NORMAL_STEP = 0.15                   # ... or with the contact normals turning this far (rad): a ledge, a rock
    MEAN_TAU = 2.0                       # s: the front load's mean
    MIN_LOAD = 500.0                     # N: no mean this low is a car on its wheels
    HOLD = 0.4                           # s from one pulse to the next at the soonest
    LEAD = 0.018                         # s: the first lobe
    RETURN = 0.10                        # s: the slow return (peak LEAD / RETURN of the first lobe)
    LENGTH = LEAD + RETURN
    FX_STEP = 150.0                      # N: the step of Fx_FL - Fx_FR that gives the pulse a direction
    NEUTRAL = 0.5                        # share of the size of the symmetric pulse without one
    CAP = 0.05
    LOW = 0.3                            # share of the cap at RISE; full at RISE + 2

    def __init__(self):
        self._car = None
        self.reset()
        self.count = 0                   # pulses (tests, the log)

    def reset(self):
        self._window = []                # (t, front load, FL, FR, normal, Fx_FL - Fx_FR or None) over WINDOW
        self._mean = None
        self._last = None
        self._t = 0.0
        self._pulse = None               # (start, amplitude with its sign)

    def step(self, dt, sample):
        if sample.car != self._car:
            self._car = sample.car
            self.reset()                 # another car: another mean front load
        self._t = t = self._t + dt
        load = _finite(sample.tyre_load, 2)
        normals = sample.contact_normal
        normal = None
        if normals is not None and len(normals) >= 2:
            a, b = _finite(normals[0], 3), _finite(normals[1], 3)
            if a is not None and b is not None:
                n = tuple(x + y for x, y in zip(a, b))
                size = math.sqrt(sum(x * x for x in n))
                if size > 1e-6:
                    normal = tuple(x / size for x in n)
        fx = _finite(sample.tyre_fx, 2) if getattr(sample, 'tyre_fx', None) is not None else None
        couple = fx[0] - fx[1] if fx is not None else ffb_kick.hit_couple(sample)      # (no Fx, RBR: HIT_SLOPE x the load difference)
        if load is not None:
            front = max(load[0], 0.0) + max(load[1], 0.0)
            if front > 1e6:              # past any car: a glitch (NaN, a reset)
                load = None
        if load is None:
            self._window = []
        else:
            self._mean = front if self._mean is None else self._mean + (front - self._mean) * dt / (self.MEAN_TAU + dt)
            window = self._window
            window.append((t, front, load[0], load[1], normal, couple))
            while window[0][0] < t - self.WINDOW:
                window.pop(0)
            self._detect(t, front, load)
        return self._value(t)

    def _detect(self, t, front, load):
        mean = self._mean
        if mean is None or mean < self.MIN_LOAD or (self._last is not None and t - self._last < self.HOLD):
            return
        window = self._window
        low = min(w[1] for w in window)
        rise = (front - low) / mean
        if rise < self.RISE:
            return
        landing = low < self.AIR * mean
        edge = False
        first, now = window[0][4], window[-1][4]
        if first is not None and now is not None:
            dot = min(max(sum(x * y for x, y in zip(first, now)), -1.0), 1.0)
            edge = math.acos(dot) >= self.NORMAL_STEP
        if not (landing or edge):
            return
        share = min(max(self.LOW + (1.0 - self.LOW) * (rise - self.RISE) / 2.0, self.LOW), 1.0)
        # Its direction from the step of Fx_FL - Fx_FR over the window (the largest departure from its start): the
        # landing wheel's spin-up drag, sign -SCRUB * step like the front torque's scrub term
        sign = 0.0
        couples = [w[5] for w in window]
        if couples[0] is not None:
            steps = [c - couples[0] for c in couples if c is not None]
            step = max(steps, key=abs)
            if abs(step) >= self.FX_STEP:
                sign = -1.0 if step > 0 else 1.0
        self._pulse = (t, sign, share * self.CAP * FULL)
        self._last = t
        self.count += 1

    def _value(self, t):
        if self._pulse is None:
            return 0.0
        start, sign, amplitude = self._pulse
        age = t - start
        if age >= self.LENGTH:
            self._pulse = None
            return 0.0
        if sign == 0.0:                  # direction unknown: two equal lobes, one each way
            amplitude *= self.NEUTRAL
            if age < self.LEAD:
                return amplitude * math.sin(math.pi * age / self.LEAD)
            return -amplitude * math.sin(math.pi * (age - self.LEAD) / self.LEAD) if age < 2 * self.LEAD else 0.0
        if age < self.LEAD:
            return sign * amplitude * math.sin(math.pi * age / self.LEAD)
        # Same area as the first lobe, over RETURN
        return -sign * amplitude * (self.LEAD / self.RETURN) * math.sin(math.pi * (age - self.LEAD) / self.RETURN)


class ForzaImpact(ImpactPulse):
    """A landing in Forza, from the suspension travel (susp_norm, 0..1 of the travel): all four wheels under AIR for
    AIR_TIME s is airborne; when one comes down and the fronts' mean travel then rises by RISE_MIN within ARM s, one
    pulse (ImpactPulse's shape, no known direction: the symmetric pair), rate-limited by HOLD. Stepped every pass
    (`dt`), judged on each new sample (`sdt`: the sample interval)."""

    AIR = 0.02
    AIR_TIME = 0.05
    ARM = 0.15                           # s after touching down in which the fronts' rise counts
    RISE_MIN = 0.02                      # of the travel, from one sample to the next
    RISE_REF = 0.20                      # the rise for the full cap

    def reset(self):
        super().reset()
        self._air = 0.0
        self._armed = None               # time until which a rise of the fronts is a landing
        self._front = None

    def step(self, dt, sample, new=False, sdt=0.0):
        if sample.car != self._car:
            self._car = sample.car
            self.reset()
        self._t += dt
        if new:
            self._detect_forza(sdt, sample)
        return self._value(self._t)

    def _detect_forza(self, sdt, sample):
        t = self._t
        travel = _finite(sample.susp_norm, 4)
        if travel is None:
            self._air, self._armed, self._front = 0.0, None, None
            return
        front = 0.5 * (travel[0] + travel[1])
        before, self._front = self._front, front
        if max(travel) < self.AIR:
            self._air += sdt
            return
        if self._air >= self.AIR_TIME:
            self._armed = t + self.ARM   # down again after a flight
        self._air = 0.0
        if self._armed is None or t > self._armed or before is None:
            return
        rise = front - before
        if rise < self.RISE_MIN or (self._last is not None and t - self._last < self.HOLD):
            return
        share = min(max(self.LOW + (1.0 - self.LOW) * rise / self.RISE_REF, self.LOW), 1.0)
        self._pulse = (t, 0.0, share * self.CAP * FULL)
        self._last = t
        self._armed = None
        self.count += 1


class ForzaCues:
    """Forza Horizon's road, surface, kerb and landings (see the module's docstring), for a stream of 60 a second.

    - road: ShapedRoadTexture on the travel (FL - FR rate), 4 to 20 Hz, from each new sample, then a low-pass each pass so the
      60/s staircase does not buzz.
    - surface: noise in 20 to 40 Hz (a sum of SURFACE_HZ sines), amplitude surface_rumble (the fronts' mean) x
      min(1, speed / SURFACE_SPEED), at most SURFACE_CAP of full scale.
    - kerb: a front wheel's rumble flag on: a sawtooth at speed / KERB_PITCH Hz (at most KERB_MAX_HZ) of KERB_CAP.
    - landings: ForzaImpact.
    - lock: LockCue's target from each new sample (the radius learns from it once, with the samples' dt), its envelope
      and 40 Hz sine stepped every pass.
    The oscillators run on the engine's pass time, so the 60/s packets only set their amplitude and rate."""

    SURFACE_CAP = 0.02
    SURFACE_SPEED = 15.0                 # m/s at which the surface is at full amplitude
    SURFACE_HZ = (21.3, 24.7, 28.1, 31.9, 35.2, 38.6)
    KERB_CAP = 0.03
    KERB_PITCH = 0.45                    # m
    KERB_MAX_HZ = 70.0
    ENV_TAU = 0.02                       # s: the surface and kerb envelopes
    ROAD_SMOOTH_HZ = 30.0
    GAP = 0.1                            # s between samples past which the road starts again

    def __init__(self):
        self.road = ShapedRoadTexture(4.0, 20.0)
        self.impact = ForzaImpact()
        self.lock = LockCue()
        self._smooth = _LowPass(self.ROAD_SMOOTH_HZ)
        self.reset()

    def reset(self):
        self.road.reset()
        self.impact.reset()
        self.lock.reset()
        self._smooth.reset()
        self._sample = self._gt = None
        self._lock_target = 0.0
        self._road = 0.0
        self._surface_target = 0.0
        self._kerb_target = 0.0
        self._kerb_hz = 0.0
        self._surface_env = self._kerb_env = 0.0
        self._surface_phase = [i * 1.7 for i in range(len(self.SURFACE_HZ))]
        self._kerb_phase = 0.0
        self.kerb_hz = 0.0               # Hz as played (tests, the log)

    def _targets(self, sample):
        speed = sample.speed if _finite_num(sample.speed) else 0.0
        rumble = _finite(sample.surface_rumble, 2)
        level = 0.5 * (rumble[0] + rumble[1]) if rumble is not None else 0.0
        self._surface_target = min(max(level, 0.0) * min(speed / self.SURFACE_SPEED, 1.0), self.SURFACE_CAP)
        flags = sample.rumble
        self._kerb_target = 1.0 if flags is not None and len(flags) > 1 and (flags[0] or flags[1]) else 0.0
        if self._kerb_target:
            self._kerb_hz = min(max(speed, 0.0) / self.KERB_PITCH, self.KERB_MAX_HZ)

    def step(self, t, dt, sample):
        """(road part, landing part, lock part) in ext_force units for the pass `dt` after the last."""
        new = sample is not self._sample
        sdt = 0.0
        if new:
            gt = sample.game_time if _finite_num(sample.game_time) else t
            last, self._gt, self._sample = self._gt, gt, sample
            sdt = None if last is None else gt - last
            if sdt is None or not 0.0 < sdt <= self.GAP:
                self.road.reset()
                self._road = 0.0
                sdt = 0.0
            else:
                self._road = self.road.step(sdt, sample)
            self._targets(sample)
            self._lock_target = self.lock.target(sample, sdt)
        k = dt / (self.ENV_TAU + dt)
        self._surface_env += (self._surface_target - self._surface_env) * k
        self._kerb_env += (self._kerb_target - self._kerb_env) * k
        total = self._smooth.step(self._road, dt)
        if self._surface_env > 1e-6:
            noise = 0.0
            for i, hz in enumerate(self.SURFACE_HZ):
                self._surface_phase[i] = (self._surface_phase[i] + 2.0 * math.pi * hz * dt) % (2.0 * math.pi)
                noise += math.sin(self._surface_phase[i])
            total += FULL * self._surface_env * min(max(noise / 3.0, -1.0), 1.0)
        if self._kerb_env > 1e-6:
            self._kerb_phase = (self._kerb_phase + self._kerb_hz * dt) % 1.0
            self.kerb_hz = self._kerb_hz
            total += self.KERB_CAP * FULL * self._kerb_env * (2.0 * self._kerb_phase - 1.0)
        else:
            self.kerb_hz = 0.0
        return total, self.impact.step(dt, sample, new, sdt), self.lock.advance(dt, self._lock_target)


class LockCue:
    """The front wheels locking under braking: a FREQ Hz sine whose
    envelope follows how far past SLIP_START they slip (attack, release).

    The slip is 1 - wheel speed / car speed, the larger of the fronts.
    ACR leaves the tyre radius empty, so the wheel speed is the wheels'
    rotation times a radius learnt here while they roll free (off the
    brake, the two fronts turning together); the game's own slip ratio
    (its unit unconfirmed) is used only until that is learnt."""

    BRAKE = 0.1                          # brake pedal (0..1) at or past this
    SPEED = 5.0                          # m/s: slower, a ratio to the car's speed is noise
    # Past a tyre's peak braking slip (tarmac 0.1-0.15, gravel 0.2-0.3). marth's ACR gravel capture
    # (2026-10-05, 26 min, 60/s): braking at 0.5 the median front slip is 0.30, at full brake 0.73
    SLIP_START = 0.3
    SLIP_FULL = 0.8
    FREQ = 40.0
    ATTACK = 0.03                        # s
    RELEASE = 0.06
    CAP = 0.03
    LEARN_SPEED = 8.0                    # m/s: the radius is learnt above this ...
    LEARN_BRAKE = 0.05                   # ... off the brake ...
    LEARN_SAME = 0.03                    # ... with the fronts turning within 3 % of each other
    LEARN_TAU = 3.0                      # s
    LEARN_TIME = 1.0                     # s of rolling before the learnt radius is used
    RADIUS = (0.15, 0.6)                 # m: a car's

    def __init__(self):
        self._car = None
        self._forget()
        self.reset()

    def _forget(self):
        self.radius = None
        self._learnt = 0.0

    def reset(self):
        self._env = 0.0
        self._phase = 0.0

    def _learn(self, dt, sample, speed, rot):
        brake = sample.brake
        if speed < self.LEARN_SPEED or brake is None or not brake < self.LEARN_BRAKE:
            return
        mean = (rot[0] + rot[1]) / 2.0
        if mean <= 0.0 or abs(rot[0] - rot[1]) > self.LEARN_SAME * mean:
            return
        radius = speed / mean
        if not self.RADIUS[0] <= radius <= self.RADIUS[1]:
            return
        self.radius = radius if self.radius is None else self.radius + (radius - self.radius) * dt / (self.LEARN_TAU + dt)
        self._learnt += dt

    @staticmethod
    def ground(sample):
        """The car's speed along itself (m/s): the local velocity's forward
        part where the game sends it (in a slide the wheels roll at that,
        not at the speed), else the speed; None if neither."""
        vel = _finite(sample.vel, 1)
        if vel is not None:
            return vel[0]
        speed = sample.speed
        return speed if speed is not None and math.isfinite(speed) else None

    def slip(self, sample, dt=0.0):
        """The fronts' lock as a ratio (0 rolling, 1 locked), the larger of
        the two, or None. `dt`: learn the radius from this sample too."""
        if sample.car is not None and sample.car != self._car:     # a pause or menu packet has no car: not a change
            self._car = sample.car
            self._forget()
        speed = self.ground(sample)
        if speed is None or speed < self.SPEED:
            return None
        loaded = (True, True)
        if sample.game in FORZA_GAMES:
            # A wheel in the air (travel under ForzaImpact.AIR) has no tyre force: a braked one stops and would read
            # locked, the driven pair spins up together and would pull the learnt radius low
            travel = _finite(sample.susp_norm, 2)
            if travel is not None:
                loaded = tuple(x >= ForzaImpact.AIR for x in travel)
                if not any(loaded):
                    return None
        wheels = _finite(sample.wheel_speed, 2)
        if wheels is None:
            rot = _finite(sample.wheel_rot, 2)
            if rot is not None:
                if dt > 0.0 and all(loaded):
                    self._learn(dt, sample, speed, rot)
                if self.radius is not None and self._learnt >= self.LEARN_TIME:
                    wheels = tuple(r * self.radius for r, up in zip(rot, loaded) if up)
        if wheels is not None:
            return max(1.0 - abs(w) / speed for w in wheels)
        ratio = _finite(sample.tyre_slip_ratio, 2)
        if ratio is not None:
            return max(abs(r) for r in ratio)
        return None

    def target(self, sample, dt=0.0):
        slip = self.slip(sample, dt)                 # first: it learns off the brake too
        brake = sample.brake
        if slip is None or brake is None or not math.isfinite(brake) or brake < self.BRAKE:
            return 0.0
        return min(max((slip - self.SLIP_START) / (self.SLIP_FULL - self.SLIP_START), 0.0), 1.0)

    def step(self, dt, sample):
        return self.advance(dt, self.target(sample, dt))

    def advance(self, dt, target):
        """The envelope and the sine for the pass `dt`, toward `target` (ForzaCues makes it once per sample)."""
        tau = self.ATTACK if target > self._env else self.RELEASE
        self._env += (target - self._env) * dt / (tau + dt)
        if self._env < 1e-3 and target == 0.0:
            self._env = 0.0
            self._phase = 0.0            # a fresh lock starts its sine at 0
            return 0.0
        self._phase = (self._phase + 2.0 * math.pi * self.FREQ * dt) % (2.0 * math.pi)
        return self.CAP * FULL * self._env * math.sin(self._phase)


class EngineHum:
    """The engine's firing vibration, rev-aware and zero-mean (a sine).

    - Frequency: rpm / 60 * cylinders / 2 (firing frequency of a
      four-stroke); the cylinders from the telemetry where the game sends
      them (Forza), else CYLINDERS. A 4-cylinder idles at ~27 Hz and
      reaches 200 Hz at 6000 rpm.
    - What the wheel can render: the driver writes the force on a 2 ms
      timer (250 Hz sample rate, 125 Hz Nyquist) and the telemetry steps at
      3 ms, so anything above RENDER_MAX_HZ is folded down by whole octaves
      (200 Hz plays as 50 Hz) rather than aliased to a beat; the phase is
      continuous across a fold, so there is no step. The G29's motors and
      its gears are mushy past ~100 Hz anyway, and the amplitude is already
      low there. Below RENDER_MIN_HZ (a cranking engine) nothing plays.
    - Amplitude: CAP * shape(rpm) * load. shape is 1 at idle falling to
      REV_FLOOR at the redline (idle roughness is the strongest shake a
      real column carries; at speed the mounts and the balance shafts take
      it out); load is LOAD_FLOOR with the throttle shut up to 1 fully open.
      Smoothed over AMP_TAU so a blip of the pedal is not a click.
    - Standing: it plays at speed 0 (Texture does not gate it by speed). Off
      when the sample says the engine is not running, or has no rpm."""

    CAP = 0.012                          # share of full scale at idle, throttle open (~1.2 % of the wheel's force)
    CYLINDERS = 4
    RENDER_MAX_HZ = 50.0                 # a gear drive carries this band best: at 100 the G29 showed nothing the owner could feel at 300 % (a direct drive could take more)
    RENDER_MIN_HZ = 8.0
    IDLE_FRACTION = 0.12                 # of max rpm, when the game sends no idle rpm
    MAX_RPM = 7000.0                     # when the game sends no max rpm
    REV_FLOOR = 0.7                      # (0.35 left the revs that matter, 5000-6500 rpm, at about half the cap)
    LOAD_FLOOR = 0.6
    AMP_TAU = 0.15                       # s
    FEEL_MAX = 6.0                       # the owner's "Engine feel" (1.0 = CAP as above), at most this

    def __init__(self):
        self.reset()
        self.feel = 1.0                  # the owner's "Engine feel" as a factor of CAP (0 = off); the Texture total limiter still caps the sum
        self.freq = 0.0                  # Hz as rendered (tests, the log)

    def reset(self):
        self._phase = 0.0
        self._amp = 0.0

    def frequency(self, sample):
        """The firing frequency (Hz) of the sample's rpm, or None."""
        rpm = sample.rpm
        if not _finite_num(rpm) or rpm <= 0.0:
            return None
        cylinders = getattr(sample, 'cylinders', None)
        if not cylinders or not 0 < cylinders < 32:
            cylinders = self.CYLINDERS
        return rpm / 60.0 * cylinders / 2.0

    @classmethod
    def render_frequency(cls, hz):
        """Folded down by octaves to at most RENDER_MAX_HZ."""
        while hz > cls.RENDER_MAX_HZ:
            hz /= 2.0
        return hz

    def target(self, sample):
        """The amplitude (share of CAP) the sample asks for, 0 when the engine is off."""
        hz = self.frequency(sample)
        if hz is None or sample.running is False or self.render_frequency(hz) < self.RENDER_MIN_HZ:
            return 0.0
        rpm = sample.rpm
        top = sample.max_rpm if _finite_num(sample.max_rpm) and sample.max_rpm > 0.0 else self.MAX_RPM
        idle = sample.idle_rpm if _finite_num(sample.idle_rpm) and sample.idle_rpm > 0.0 else self.IDLE_FRACTION * top
        span = max(top - idle, 1.0)
        rev = min(max((rpm - idle) / span, 0.0), 1.0)
        shape = 1.0 - (1.0 - self.REV_FLOOR) * rev
        throttle = sample.throttle if _finite_num(sample.throttle) else 0.0
        return shape * (self.LOAD_FLOOR + (1.0 - self.LOAD_FLOOR) * min(max(throttle, 0.0), 1.0))

    def step(self, dt, sample):
        target = self.target(sample)
        self._amp += (target - self._amp) * dt / (self.AMP_TAU + dt)
        if target == 0.0 and self._amp < 1e-3:
            self._amp = 0.0
            self.freq = 0.0
            return 0.0
        hz = self.frequency(sample)
        if hz is not None:
            self.freq = self.render_frequency(hz)
        self._phase = (self._phase + 2.0 * math.pi * self.freq * dt) % (2.0 * math.pi)
        return self.CAP * self.feel * FULL * self._amp * math.sin(self._phase)


class Texture:
    """The parts, summed, limited and levelled. force() per
    sample while Countersteer plays; 0.0 exactly when off (the steering
    force then goes out bit for bit as it did without it)."""

    def __init__(self):
        self.road, self.impact, self.lock = RoadTexture(), ImpactPulse(), LockCue()
        self.engine = EngineHum()
        self.forza = ForzaCues()
        self._env = 0.0                  # the limiter's peak follower of |sum|
        self._dc = _HighPass(DC_HZ)
        self.level = LEVEL               # requests (the GUI's thread); read here per sample
        self.parts = dict.fromkeys(PARTS, True)
        self._gains = dict.fromkeys(PARTS, 0.0)
        self._level = 0.0                # the slewed level
        self._last = None
        self._since = None               # when it last started (the onset ramp)
        self._resume = None              # when it last carried on after a held gap
        self._out = 0.0                  # the last value sent
        self.peak = 0.0                  # the largest |texture| sent (tests, the log)

    def set(self, level=None, parts=None):
        """The master level (0..1) and which parts are on (a dict); applied smoothly."""
        if level is not None:
            self.level = min(max(float(level), 0.0), 1.0) if math.isfinite(level) else 0.0
        if parts is not None:
            self.parts = {name: bool(parts.get(name, self.parts.get(name, True))) for name in PARTS}

    def describe(self):
        """For the log: 'off' or the level and the parts on."""
        if not self.enabled():
            return 'off'
        return '%.0f %% (%s)' % (self.level * 100.0, ', '.join(name for name in PARTS if self.parts.get(name)))

    def enabled(self):
        return self.level > 0.0 and any(self.parts.values())

    def reset(self):
        self.road.reset()
        self.impact.reset()
        self.lock.reset()
        self.engine.reset()
        self.forza.reset()
        self._env = 0.0
        self._dc.reset()
        self._last = self._since = self._resume = None
        self._out = 0.0
        self._level = 0.0
        self._gains = dict.fromkeys(PARTS, 0.0)

    def force(self, t, sample, steering, rack=None):
        """The texture to add to `steering` (ext_force units, before the
        engine's fade gain) for this sample at time t. `rack`: the RackForce the road part's kingpin torque goes through
        (RackForce.road_gain); without it (or not ready) that part is 0."""
        if sample.game not in TEXTURE_GAMES or not (self.enabled() or self._level > 0.0):
            self.reset()
            return 0.0
        last, self._last = self._last, t
        dt = None if last is None else t - last
        if dt is None or not 0.0 < dt <= GAP:
            if dt is not None and dt <= 0.0 and self._since is not None:
                self._last = last
                return self._out         # the same instant again: the value stands (no drop to 0)
            if dt is not None and dt <= GAP_HOLD and self._since is not None:
                dt = GAP                 # a short gap: carry on (the level, gains and onset stand) but the parts' filters and
                self.road.reset()        # differentiators start again: their last sample is up to GAP_HOLD old, and a difference
                self.impact.reset()      # across it against a step of dt = GAP plays a spike (60 x the steady peak on body roll)
                self.lock.reset()
                self.forza.reset()
                self._dc.reset()
                self._resume = t
            else:
                self.reset()
                self._last = self._since = t
                return 0.0
        step = dt / SLEW
        self._level += min(max(self.level - self._level, -step), step)
        for name in PARTS:
            want = 1.0 if self.parts.get(name) else 0.0
            self._gains[name] += min(max(want - self._gains[name], -step), step)
        gains = self._gains
        speed = sample.speed if sample.speed is not None and math.isfinite(sample.speed) else 0.0
        moving = min(max((speed - MIN_SPEED) / MIN_SPEED, 0.0), 1.0)
        onset = min((t - self._since) / ONSET, 1.0)
        if self._resume is not None:
            onset = min(onset, (t - self._resume) / GAP_FADE)
        # The road, the landings and the lock need the car rolling; the engine's idle shake does not
        if sample.game in FORZA_GAMES:
            road, impact, lock = self.forza.step(t, dt, sample)
            total = (gains['road'] * road + gains['impact'] * impact + gains['lock'] * lock) * moving
        else:
            lock = 0.0 if sample.game in NO_LOCK_GAMES else gains['lock'] * self.lock.step(dt, sample)
            gain = rack.road_gain(sample) if rack is not None and gains['road'] > 0.0 else None
            total = (gains['road'] * self.road.step(dt, sample, gain) + gains['impact'] * self.impact.step(dt, sample)
                     + lock) * moving
        engine = gains['engine'] * self.engine.step(dt, sample)       # zero-mean, and outside the limiter: the road's peaks and a small steering force left it nothing to feel
        steering = abs(steering) if math.isfinite(steering) else 0.0
        total = self._dc.step(total, dt)
        # Within the headroom left by the steering force, so the engine's clamp never cuts one side
        limit = min(TOTAL_CAP * FULL, STEER_SHARE * steering + FLOOR * FULL, max(FULL - steering, 0.0))
        # The limiter: a gain from the peak follower, so the shape is kept and |value| <= limit
        self._env = max(abs(total), self._env * math.exp(-dt / LIMIT_RELEASE))
        gain = limit / self._env if self._env > limit else 1.0     # limit 0: env > 0 gives 0, env 0 gives total 0
        room = max(FULL - steering, 0.0)
        value = min(max((total * gain + engine) * self._level * onset, -room), room)
        if not math.isfinite(value):
            self.reset()
            return 0.0
        if abs(value) > self.peak:
            self.peak = abs(value)
        self._out = value
        return value
