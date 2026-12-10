"""A simulated chair for the speaker suite's tests (tests/test_seat_shaker_speaker.py): a rig on a virtual clock that plays nothing, and a phone whose record is
the waveform a known set of emitters would make of what the rig was asked to play. No device, no network."""
import cmath
import math

import numpy as np

from oversteer import seat_shaker_cal as cal
from oversteer import seat_shaker_calrun as run

RATE = 414.3
SLOW = 0.986                                 # the Switch plays about 1.4 % low
AXES = {'left': np.array([0.2, 0.3, 1.0]), 'right': np.array([0.25, 0.2, 1.0])}         # how each actuator moves the seat (nearly one direction: they can cancel)
ERM = {'strong': {'top_hz': 42.0, 'mg': 60.0, 'rise': 0.13, 'fall': 0.4, 'axis': np.array([1.0, 0.3, 0.6])},
       'weak': {'top_hz': 56.0, 'mg': 14.0, 'rise': 0.10, 'fall': 0.3, 'axis': np.array([0.3, 1.0, 0.5])}}


def response(hz):
    """A resonance at 178 Hz: the fake actuators' mg per unit of amplitude."""
    return 260.0 / math.hypot(1.0 - (hz / 178.0) ** 2, hz / 178.0 / 4.0) * (hz / 178.0) ** 2 / 4.0


def transfer(side, band, hz):
    """The complex transfer (mg per unit of amplitude on the three axes) of a Switch actuator's tone: the right leads the left by a phase that passes 180 degrees
    near 127 Hz (they cancel there) and is small at the resonance."""
    lead = math.radians(180.0 - 150.0 * min(max((hz - 127.0) / 60.0, 0.0), 1.0)) if side == 'right' else 0.0
    gain = response(hz) * (1.0 if side == 'right' else 0.7) * (0.8 if band == 'high' else 1.0)
    axis = AXES[side] / np.linalg.norm(AXES[side])
    return gain * cmath.exp(1j * (lead + (0.4 if band == 'high' else 0.0))) * axis * math.sqrt(2.0)       # (x sqrt 2: `gain` is the RMS over the axes)


class Seat:
    """What the phone reads of a list of events [(t0, t1, strong, weak, left, right)]: `locked` False gives every tone a random phase when it starts (a tone
    that runs on keeps its phase); `knee`: the amplitude over which the actuators give less than the line; `intermod`: the share of a product line at
    f2 - f1 where an actuator plays two tones; `lag`: s the vibration starts after the command."""

    def __init__(self, locked=True, knee=None, intermod=0.0, noise_mg=0.6, seed=4, lag=0.004):
        self.locked, self.knee, self.intermod, self.noise_mg, self.lag = locked, knee, intermod, noise_mg, lag
        self.rng = np.random.RandomState(seed)

    def _amp(self, amp):
        return amp if self.knee is None or amp <= self.knee else self.knee + 0.5 * (amp - self.knee)

    def record(self, events, zero, seconds):
        t_p = np.arange(0.0, seconds, 1.0 / RATE)
        t = zero + t_p
        a = self.rng.normal(0.0, self.noise_mg / math.sqrt(3.0), (len(t), 3))
        phases, last = {}, {}                              # per (side, band): the phase accumulated at the end of the last event, and that event's end and frequency
        for t0, t1, _strong, _weak, left, right in events:
            on = (t >= t0 + self.lag) & (t < t1 + self.lag)
            for side, tones in (('left', left), ('right', right)):
                played = []
                for band, hz, amp in (('low', tones[0], tones[1]), ('high', tones[2], tones[3])) if tones else ():
                    if amp <= 0.0:
                        continue
                    f = hz * SLOW
                    key = (side, band)
                    if key in last and abs(last[key][0] - t0) < 1e-6:
                        start = phases[key]                # (the tone runs on: its phase is continuous, also through a change of frequency)
                    else:
                        start = 2.0 * math.pi * f * t0 if self.locked else self.rng.uniform(0.0, 2.0 * math.pi)
                    phases[key], last[key] = start + 2.0 * math.pi * f * (t1 - t0), (t1, f)
                    c = transfer(side, band, hz) * self._amp(amp)
                    a[on] += np.real(c[None, :] * np.exp(1j * (start + 2.0 * math.pi * f * (t[on] - self.lag - t0)))[:, None])
                    played.append((f, level_of(c)))
                if len(played) == 2 and self.intermod and abs(played[0][0] - played[1][0]) > 1.0:
                    size = self.intermod * max(p[1] for p in played) * math.sqrt(2.0 / 3.0)
                    a[on] += size * np.cos(2.0 * math.pi * abs(played[1][0] - played[0][0]) * t[on])[:, None]
        fine = np.arange(zero, zero + seconds, 0.001)
        for motor, index in (('strong', 2), ('weak', 3)):
            model, speed, angle = ERM[motor], 0.0, self.rng.uniform(0.0, 6.28)
            drive = np.zeros(len(fine))
            for event in events:
                drive[(fine >= event[0] + self.lag) & (fine < event[1] + self.lag)] = event[index]
            if not drive.any():
                continue
            speeds, angles = np.zeros(len(fine)), np.zeros(len(fine))
            for k, u in enumerate(drive):
                target = 0.0 if u <= 0.0 else 0.62 + 0.38 * u             # (the motor's speed as a share of its top: 27 of 42 Hz at the bottom)
                speed += (target - speed) * 0.001 / (model['rise'] if target > speed else model['fall'])
                angle += 2.0 * math.pi * model['top_hz'] * speed * 0.001
                speeds[k], angles[k] = speed, angle
            axis = model['axis'] / np.linalg.norm(model['axis']) * math.sqrt(2.0)
            a += (model['mg'] * np.interp(t, fine, speeds) ** 2 * np.cos(np.interp(t, fine, angles)))[:, None] * axis[None, :]
        a = a * cal.G / 1000.0
        a[:, 2] += cal.G
        return {'t': t_p, 'a': a}


def level_of(c):
    return math.sqrt(0.5 * sum(abs(v) ** 2 for v in c))


class FakePhone:
    def __init__(self, rig, seat, refuse=()):
        self.rig, self.seat, self.refuse = rig, seat, set(refuse)
        self.started = self.last = None
        self.starts = 0

    def start(self):
        self.starts += 1
        t = self.rig.now
        self.rig.now += 0.1
        self.started = (t, t + 0.1)
        self.zero = t + 0.07
        return True

    def measured_rate(self):
        return RATE

    def finish(self):
        events = [e for e in self.rig.events if e[1] > self.zero]
        if self.starts in self.refuse:                    # (a block the phone slept through: nothing in its record)
            events = []
        self.last = self.seat.record(events, self.zero, self.rig.now - self.zero + 1.0)
        return self.last


class FakeRig:
    def __init__(self, seat=None, pad=True, hd=True, fail_at=None, refuse=()):
        self.now, self.events, self.drive_log, self.weak_min = 500.0, [], [], run.SEATED_WEAK_MIN
        self.erm, self.hd = (object() if pad else None), (object() if hd else None)
        self.phone = FakePhone(self, seat or Seat(), refuse)
        self.silenced, self.fail_at = 0, fail_at

    def has(self, which):
        return (self.erm if which == 'erm' else self.hd) is not None

    def stream(self, which):
        return None

    def hold(self, seconds, strong=0.0, weak=0.0, side=None, pair=None):
        driven = bool(strong or weak or side or pair)
        if driven and seconds > run.MAX_ON:
            raise ValueError("a test signal longer than MAX_ON")
        run.Rig._weak_ok(self, weak)
        if self.fail_at is not None and driven and len(self.drive_log) >= self.fail_at:
            raise OSError(19, "the controller is gone")
        start = self.now
        if driven:
            self.drive_log.append((start, start + seconds, 'erm' if strong or weak else 'lra'))
        left, right = pair or (side, side)
        self.events.append((start, start + seconds, strong, weak, left, right))
        self.now += seconds
        return start

    def silence(self):
        self.silenced += 1
