"""Seat shaker calibration, the run: test signals through the shaker's own outputs, both controllers' motion sensors
read meanwhile, the result stored (seat_shaker_cal has the analysis and the file).

    scripts/seat-shaker-calibrate.py            (or the window's "Calibrate shaker (chair empty)")

With the chair EMPTY and the seat shaker off (the run plays the controllers itself; the window's button stops the
shaker for it). The controllers are the ones the shaker is set up with: those of the installed 'shaker' spec (the
hidden ones), opened through the proxy daemon as the shaker opens them, their motion sensors read-only
(shaker_broker's "mode": "read").

What is played (`run`), gentle on the motors (PLAN's times; nothing is ever held longer than MAX_ON, and an ERM motor
rests at least as long as it ran: the 50 % duty its makers' life tests run at):
1. REST_S of silence: each sensor's rate and noise.
2. Each ERM motor on its own (strong, then weak), each step from rest: ERM_ON s on, ERM_OFF s off, magnitudes rising
   in tenths to 1.0, then the tenth below the first step that showed again in steps of 0.025 (the start), then 1.0
   once more (how well a run repeats). The last MEASURE_S of each step is the settled vibration; the step's start and
   end give the rise and the fall.
3. The Switch's actuators: the low band at ten frequencies (seven of them from 41 to 200 Hz), the high band at
   three, HD_ON s on and HD_OFF s off, the amplitude rising through HD_AMPS and the ladder ending at the first step
   whose response is no longer linear (seat_shaker_cal.hd_onset: the amplitude limit); then HD_REPEATS bursts of one
   signal first (the repeat spread; a step that is not linear is played once more before it counts). A frequency is first moved off the folds that a
   sensor cannot read (seat_shaker_cal.clear_frequency) and measured as the frequency the controller really plays
   (its 1/32-octave step).
About three minutes. Ctrl-C (or any error) silences everything on the way out.

Without a sensor (an old proxy service, a controller without one) the outputs that have none are measured on the
other controller's sensor only; with no sensor at all nothing is stored."""
import fcntl
import logging
import math
import os
import select
import signal
import struct
import threading
import time

from . import seat_shaker_cal as cal

LOG = os.path.expanduser('~/.cache/seat-shaker-calibrate/latest.log')
MAX_ON = 1.5                     # s: nothing is driven longer than this in one go
REST_S = 3.0
ERM_ON, ERM_OFF, MEASURE_S = 1.0, 1.0, 0.5
ERM_COARSE = tuple(round(0.1 * i, 3) for i in range(1, 11))
ERM_FINE = 0.025
HD_ON, HD_OFF, HD_MEASURE_S = 0.5, 0.25, 0.3
HD_AMPS = (0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 0.98)       # rising gently; a frequency's ladder ends at the first step that is not linear
HD_REPEATS, HD_REPEAT_AMP = 3, 0.2                # (before the sweep: an amplitude every ladder passes early)
HD_LOW = (41.0, 50.0, 63.0, 80.0, 100.0, 126.0, 160.0, 200.0, 250.0, 320.0)
HD_HIGH = (160.0, 320.0, 640.0)

# the check before a calibration (check): short and gentle
CHECK_STAMP = os.path.expanduser('~/.cache/seat-shaker-calibrate/check-passed')
CHECK_VALID = 600.0              # s a passed check lets a calibration start
CHECK_REST, CHECK_ON, CHECK_OFF, CHECK_MEASURE_S = 2.0, 0.7, 1.3, 0.3      # (the rest: a motor's spin-down and the seat's ringing take 0.6 s; silence is read from 0.9 s on)
CHECK_ERM = ((0, 0.30), (0, 0.45), (0, 0.60), (1, 0.45), (1, 0.70))       # (motor, magnitude)
CHECK_HD, CHECK_HD_AMP = (60.0, 120.0, 160.0, 250.0), 0.4            # (160 Hz: the actuators' resonance, where they show best)
CHECK_GAP = 0.25                 # s without a sample from the LRA controller's sensor: its input reports stopped
INTERACT_ON, INTERACT_OFF, INTERACT_MEASURE_S = 0.9, 0.9, 0.6       # (long enough for a beat of 2 Hz to show)
INTERACT_STRONG, INTERACT_WEAK, INTERACT_LOW = 0.6, 0.7, 0.45       # magnitudes: each motor, and the strong one for the split
INTERACT_AMP, INTERACT_HALF = 0.3, 0.2                              # the Switch's amplitude, and for the split
KICK_TARGETS = (0.30, 0.45)                                         # one a motor may not start at by itself, one it starts slowly at
KICK_LEVELS, KICK_SECONDS = (0.8, 1.0), (0.02, 0.04, 0.06)
KICK_ON, KICK_OFF, KICK_SETTLED_S = 0.5, 0.6, 0.25                  # s at the target, of rest, and of the end the settled level is read from
INTERACT_REPEATS = 3             # times every condition is played
DUTY_WINDOW, DUTY_NEAR, COOL_S = 30.0, 0.4, 8.0                    # the ERM motors' mean magnitude over this many s; a cool-down from here (the guard: 0.5)
INTERACT_STEP = 0.7                                                  # s at each level of the step from a turning motor
INTERACT_AWAY = 160.0                                               # Hz: the Switch's tone away from the motor's speed
BEAT_DEPTH = 0.2                 # a throb this deep (of the mean power), and this much over each part's own, is a beat
DELAY_STEP = 0.020               # s: a difference in onset under one packet period is not worth a delay
CHECK_LAG = 0.25                 # s from a command to 10 % of the motion it makes, at most: later, the sensor's clock is not the commands'
CHECK_EARLY = (0.25, 0.05)       # s before a command: the stretch that has to be still (half the step's level there: the clock runs ahead)
CHECK_LATE = 0.1                 # s the newest samples may still be on their way when a window is read
CHECK_RATE = 100.0               # Hz a motion sensor sends at least (the DualShock 250, the Switch about 200)

EV_SYN, EV_ABS, EV_MSC = 0x00, 0x03, 0x04
SYN_REPORT, SYN_DROPPED, MSC_TIMESTAMP = 0, 3, 5
EVENT = struct.Struct('llHHi')
ABSINFO = struct.Struct('6i')                    # value, minimum, maximum, fuzz, flat, resolution
EVIOCGRAB = 0x40044590
EVIOCSCLOCKID = 0x400445a0        # the clock the kernel stamps this descriptor's events with
CLOCK_MONOTONIC = 1
# units per g and per deg/s where a node reports no resolution: (vendor) -> (accelerometer, gyro); the kernel's own


def _eviocgabs(axis):
    return 0x80184540 + axis


def _eviocsabs(axis):
    return 0x401845c0 + axis


class Busy(Exception):
    """Something else plays or holds the controllers (the seat shaker is on)."""


class ImuReader:
    """A motion-sensor event node, read on a thread: samples (time on this process's monotonic clock, acceleration in
    m/s2, rotation in deg/s), one per SYN_REPORT. The time is the device's own MSC_TIMESTAMP placed on the clock by
    the smallest recent delay between it and the arrival (the kernel's own time of the event where the node gives
    it on our clock: kernel_clock; else when it was read) (a report's three samples arrive together; their stamps
    tell them apart), followed slowly (SLEW): the spacing of the samples stays the device's own. The node is grabbed (EBUSY: the shaker holds it -> Busy) and its axes' fuzz set to 0 while open,
    put back on close. `fd`: an open read-only, non-blocking descriptor; closed here."""

    def __init__(self, fd, vendor=None, clock=time.monotonic):
        self.fd, self.clock = fd, clock
        self._lock = threading.Lock()
        self._t, self._a, self._g = [], [], []
        self._stop = False
        self.dropped = 0
        self._fuzz = {}
        self._state = [0] * 6
        self._res = [1.0] * 6
        fallback = cal.imu_resolution(vendor)
        try:
            fcntl.ioctl(fd, EVIOCGRAB, 1)
        except OSError as e:
            if e.errno == 16:
                os.close(fd)
                raise Busy("the motion sensor is held by another program (the seat shaker is on: turn it off first)") from e
        self._thread = None
        # The kernel stamps each event as it is made, on the clock asked for: CLOCK_MONOTONIC, the clock the commands
        # are timed on (time.monotonic). The samples are then placed by when they happened, not by when this thread
        # got round to reading them. (Not an evdev node, or another clock than ours in use: the reading time.)
        self.kernel_clock = False
        if clock is time.monotonic:
            try:
                fcntl.ioctl(fd, EVIOCSCLOCKID, struct.pack('i', CLOCK_MONOTONIC))
                self.kernel_clock = True
            except OSError:
                pass
        try:
            for axis in range(6):
                try:
                    info = list(ABSINFO.unpack(fcntl.ioctl(fd, _eviocgabs(axis), bytes(ABSINFO.size))))
                except OSError:
                    info = [0, 0, 0, 0, 0, 0]
                self._state[axis] = info[0]
                self._res[axis] = float(info[5] or fallback[axis // 3])
                if info[3]:
                    try:                                     # no fuzz: the input core passes every change
                        fcntl.ioctl(fd, _eviocsabs(axis), ABSINFO.pack(info[0], info[1], info[2], 0, info[4], info[5]))
                        self._fuzz[axis] = info
                    except OSError:
                        pass
            self.fuzz = {axis: info[3] for axis, info in self._fuzz.items()}
            if self.kernel_clock:
                # (changing a descriptor's clock empties its queue and leaves a SYN_DROPPED in it, which is no
                # overrun of ours: what waits now is read away, and the count starts with the thread)
                try:                                     # (never waited for: the descriptor may block)
                    while select.select([fd], [], [], 0)[0] and os.read(fd, EVENT.size * 64):
                        pass
                except (OSError, ValueError):
                    pass
            self.dropped = 0
            thread = threading.Thread(target=self._run, name='seat-shaker-imu', daemon=True)
            thread.start()
            self._thread = thread
        except BaseException:                            # (not left with the fuzz changed or the node held)
            self.close()
            raise

    SLEW = 0.005                 # s per s: how fast the device's clock is re-placed on ours (it drifts, and hid-nintendo's is made up)
    RESYNC = 0.05                # s: a jump larger than this is a new start, not drift

    def _run(self):
        offset, last_stamp, stamp, last_now = None, None, None, None
        delays = []                                      # (when, arrival - the newest stamp) of the reports of the last 2 s
        while not self._stop:
            try:
                if not select.select([self.fd], [], [], 0.2)[0]:
                    continue
                data = os.read(self.fd, EVENT.size * 64)
            except (OSError, ValueError):
                break
            now = self.clock()
            batch = []                                   # (stamp or None, the six axes) per SYN_REPORT read together
            for sec, usec, kind, code, value in EVENT.iter_unpack(data[:len(data) - len(data) % EVENT.size]):
                if self.kernel_clock and kind == EV_SYN and code == SYN_REPORT:
                    now = sec + usec * 1e-6                  # (the newest report's own time)
                if kind == EV_ABS and code < 6:
                    self._state[code] = value
                elif kind == EV_MSC and code == MSC_TIMESTAMP:
                    stamp = (value & 0xFFFFFFFF) * 1e-6
                elif kind == EV_SYN and code == SYN_DROPPED:
                    self.dropped += 1
                elif kind == EV_SYN and code == SYN_REPORT:
                    batch.append((stamp, tuple(self._state)))
            stamps = [st for st, _v in batch if st is not None]
            if stamps:
                # The newest sample of what arrived together is the one that just happened: its delay places the
                # device's clock. The smallest delay of the last 2 s is the clock's place; it is followed slowly.
                if last_stamp is None or stamps[0] < last_stamp or stamps[0] - last_stamp > 1.0:
                    offset, delays = None, []            # (the device's clock started again, or a gap)
                last_stamp = stamps[-1]
                delays = [(t, d) for t, d in delays if now - t < 2.0] + [(now, now - stamps[-1])]
                target = min(d for _t, d in delays)
                if offset is None or abs(target - offset) > self.RESYNC:
                    offset = target
                else:
                    step = self.SLEW * (now - last_now)
                    offset += min(max(target - offset, -step), step)
                last_now = now
            r = self._res
            with self._lock:
                for st, v in batch:
                    self._t.append(now if st is None or offset is None else st + offset)
                    self._a.append((v[0] / r[0] * cal.G, v[1] / r[1] * cal.G, v[2] / r[2] * cal.G))
                    self._g.append((v[3] / r[3], v[4] / r[4], v[5] / r[5]))

    def stream(self):
        with self._lock:
            return cal.Stream(list(self._t), list(self._a), list(self._g))

    def close(self):
        self._stop = True
        if self._thread is not None:
            self._thread.join(1.0)
        for axis, info in self._fuzz.items():
            try:
                fcntl.ioctl(self.fd, _eviocsabs(axis), ABSINFO.pack(*info))
            except OSError:
                pass
        try:
            os.close(self.fd)                            # (the grab ends with it)
        except OSError:
            pass


class ImuTap:
    """A motion-sensor event node read without a thread, for the shaker's own loop: read() takes what has arrived
    (never waits; `fd` is non-blocking) and returns the samples completed, [(time on our clock, (ax, ay, az) in
    m/s2)]. The axes' fuzz is 0 while it is open, as in the calibration (the figures are compared), and put back on
    close. `fd` is made non-blocking; it is closed here unless `keep` (the shaker's output owns it: it holds the
    node's grab, and only the descriptor that holds the grab gets the samples)."""

    CHUNK = EVENT.size * 512

    def __init__(self, fd, vendor=None, clock=time.monotonic, keep=False):
        self.fd, self.clock, self.keep = fd, clock, keep
        os.set_blocking(fd, False)
        self._fuzz = {}
        self._state, self._res = [0] * 3, [1.0] * 3
        self._dropping, self.dropped = False, 0          # inside a SYN_DROPPED batch; how many there were
        fallback = cal.imu_resolution(vendor)[0]
        try:
            for axis in range(3):
                try:
                    info = list(ABSINFO.unpack(fcntl.ioctl(fd, _eviocgabs(axis), bytes(ABSINFO.size))))
                except OSError:
                    info = [0, 0, 0, 0, 0, 0]
                self._state[axis] = info[0]
                self._res[axis] = float(info[5] or fallback)
                if info[3]:
                    try:
                        fcntl.ioctl(fd, _eviocsabs(axis), ABSINFO.pack(info[0], info[1], info[2], 0, info[4], info[5]))
                        self._fuzz[axis] = info
                    except OSError:
                        pass
        except BaseException:
            self.close()
            raise

    def read(self):
        try:
            data = os.read(self.fd, self.CHUNK)
        except BlockingIOError:
            return []
        out, now, state, res = [], self.clock(), self._state, self._res
        for _sec, _usec, kind, code, value in EVENT.iter_unpack(data[:len(data) - len(data) % EVENT.size]):
            if kind == EV_SYN and code == SYN_DROPPED:   # the kernel's buffer overran: what follows, up to and with the
                self._dropping = True                    # next SYN_REPORT, is no whole sample (evdev's rule)
                self.dropped += 1
            elif self._dropping:
                if kind == EV_SYN and code == SYN_REPORT:
                    self._dropping = False
                    self._resync()
            elif kind == EV_ABS and code < 3:            # the accelerometer's axes
                state[code] = value
            elif kind == EV_SYN and code == SYN_REPORT:  # a sample (the arrival is near enough for a mean)
                out.append((now, (state[0] / res[0] * cal.G, state[1] / res[1] * cal.G, state[2] / res[2] * cal.G)))
        if len(out) > 1:                                 # (a report's samples arrive together: spread over the gap)
            span = min(now - getattr(self, '_then', now), 0.1)
            out = [(now - span * (len(out) - 1 - i) / len(out), a) for i, (_t, a) in enumerate(out)]
        self._then = now
        return out

    def _resync(self):
        """The axes as the kernel has them now (after a dropped batch the changes that were lost are not sent again)."""
        for axis in range(3):
            try:
                self._state[axis] = ABSINFO.unpack(fcntl.ioctl(self.fd, _eviocgabs(axis), bytes(ABSINFO.size)))[0]
            except OSError:
                pass

    def close(self):
        for axis, info in self._fuzz.items():
            try:
                fcntl.ioctl(self.fd, _eviocsabs(axis), ABSINFO.pack(*info))
            except OSError:
                pass
        self._fuzz = {}
        if not self.keep:
            try:
                os.close(self.fd)
            except OSError:
                pass


class Rig:
    """The real controllers: `erm` a PadOutput or None, `hd` an HdOutput or None, `imus` {'erm': ImuReader or None,
    'hd': ...}. What `run` needs of it: has(), hold(), stream(), silence()."""

    def __init__(self, erm=None, hd=None, imus=None, clock=time.monotonic):
        self.erm, self.hd, self.imus, self.clock = erm, hd, dict(imus or {}), clock

    def has(self, which):
        return (self.erm if which == 'erm' else self.hd) is not None

    def stream(self, which):
        reader = self.imus.get(which)
        return reader.stream() if reader is not None else None

    def hold(self, seconds, strong=0.0, weak=0.0, side=None):
        """Drive for `seconds`: the ERM motors at (strong, weak), the Switch's actuators at `side` ((low Hz, amplitude,
        high Hz, amplitude) or None: silent). Returns when it started."""
        if (strong or weak or side) and seconds > MAX_ON:
            raise ValueError("a test signal longer than MAX_ON")
        start = self.clock()
        if self.erm is not None:
            self.erm.set(strong, weak, start)
        end = start + seconds
        while True:
            now = self.clock()
            if now >= end:
                return start
            if self.erm is not None:
                self.erm.set(strong, weak, now)              # (unchanged: nothing is written, but an off is sent again once)
            if self.hd is not None:
                self.hd.set(side, side, now)
            time.sleep(min(0.004, end - now))

    def silence(self):
        for stop in ((lambda: self.erm.set(0.0, 0.0, self.clock())) if self.erm is not None else None,
                     (lambda: self.hd.set(None, None, self.clock() + 1.0)) if self.hd is not None else None):
            try:
                if stop is not None:
                    stop()
            except OSError:
                pass

    def close(self):
        self.silence()
        if self.erm is not None:
            self.erm.close()
        if self.hd is not None:
            self.hd.close(wait=True)
        for reader in self.imus.values():
            if reader is not None:
                reader.close()


def played_hz(hz, band):
    """The frequency the controller really plays for `hz` on a band (the encoding's 1/32-octave step, clamped to it)."""
    from . import seat_shaker_hd as hd
    if band == 'low':
        return hd.code_hz(hd.encode_low(hz) + 0x40)
    return hd.code_hz(hd.encode_high(hz) // 4 + 0x60)


def _views(rig, t0, t1, measure):
    """{sensor: Stream of the window} for the sensors there are."""
    out = {}
    for which in ('erm', 'hd'):
        stream = rig.stream(which)
        if stream is not None:
            out[which] = measure(stream.cut(t0, t1))
    return out


def _erm_step(rig, index, magnitude, noise, rates, out):
    levels = (magnitude, 0.0) if index == 0 else (0.0, magnitude)
    t_on = rig.hold(ERM_ON, *levels)
    t_off = rig.hold(ERM_OFF)
    window = (t_off - MEASURE_S, t_off)
    own, far = rig.stream('erm'), rig.stream('hd')
    step = {'m': magnitude, 'own': None, 'own_g': None, 'far': None, 'hz': None, 'sure': False}
    lines = []
    if own is not None:
        cut = own.cut(*window)
        step['own'], step['own_g'] = cal.rms(cut, 'a'), cal.rms(cut, 'g')
        lines.append((cal.peak_hz(cut, rates.get('erm')), rates.get('erm')))
    if far is not None:
        cut = far.cut(*window)
        step['far'] = cal.rms(cut, 'a')
        lines.append((cal.peak_hz(cut, rates.get('hd')), rates.get('hd')))
    timed, floor = (own, noise.get('erm')) if own is not None else (far, noise.get('hd'))
    settled = step['own'] if own is not None else step['far']
    if timed is not None and settled and floor and settled > cal.DETECT * floor['a_max']:
        step['hz'], step['sure'] = cal.resolve_hz(lines)
        net = cal.above(settled, floor['a'])
        rise, fall = cal.envelope_times(timed, t_on, t_off, net, floor['a'])
        step['rise'] = {str(k): v for k, v in rise.items()}
        step['fall'] = fall
        step['clunk'] = cal.envelope_at(timed, t_on, cal.clunk_window()[0], net, floor['a'])
    out("  {} {:.3f}: own {} far {} m/s2, gyro {} deg/s, {} Hz{}, rise 63 % {} s, fall {} s".format(
        cal.MOTORS[index], magnitude, _f(step['own']), _f(step['far']), _f(step['own_g']), _f(step['hz'], 1),
        '' if step['sure'] or step['hz'] is None else ' (one sensor: may be folded)',
        _f((step.get('rise') or {}).get('0.63')), _f(step.get('fall'))))
    return step


def _f(value, digits=3):
    return '-' if value is None else '{:.{}f}'.format(value, digits)


def _erm_motor(rig, index, noise, rates, out):
    """One motor's sweep; its entry (seat_shaker_cal.erm_motor) with 'clunk_share', 'rise_63' and 'fall_37' at its start."""
    own_noise = {'own': noise.get('erm'), 'far': noise.get('hd')}
    steps = [_erm_step(rig, index, m, noise, rates, out) for m in ERM_COARSE]
    coarse = cal.erm_motor(steps, own_noise)
    # fine steps under the first step that is felt (FEEL_MG at the seat; the first that shows where none is): the
    # start lies between two of them
    first = coarse['reached'] if coarse['reached'] is not None else coarse['turns']
    if first is not None:
        fine, m = [], round(first - 0.1 + ERM_FINE, 3)
        while m < first - 1e-9:
            if m > 0.0:
                fine.append(m)
            m = round(m + ERM_FINE, 3)
        steps += [_erm_step(rig, index, m, noise, rates, out) for m in fine]
    again = _erm_step(rig, index, 1.0, noise, rates, out) if first is not None else None
    which = 'own' if own_noise['own'] else 'far'
    repeat = [s[which] for s in steps if s['m'] == 1.0] + ([again[which]] if again else [])
    motor = cal.erm_motor(steps, own_noise, repeat=[r for r in repeat if r])
    at_start = next((s for s in motor['steps'] if motor['start'] is not None and s['m'] >= motor['start'] - 1e-9), {})
    motor.update(clunk_share=at_start.get('clunk'), rise_63=(at_start.get('rise') or {}).get('0.63'),
                 fall_37=at_start.get('fall'))
    return motor


def _hd_band(rig, band, frequencies, rest, noise, rates, spread, out):
    """[(Hz played, seat_shaker_cal.hd_point, the ladder, the amplitude the response stopped being linear from or
    None)] of one band. Each frequency's amplitude goes up step by step and stops at the first step whose response
    is no longer linear (seat_shaker_cal.hd_onset, on the Switch's own sensor where it is read): nothing is played
    over it."""
    from .seat_shaker_hd import RESONANCE
    rows, done = [], set()
    for wanted in frequencies:
        hz = played_hz(cal.clear_frequency(played_hz(wanted, band), list(rates.values())), band)
        if hz in done:
            continue
        done.add(hz)
        # (the noise a step's fit must clear: from pieces of the rest as long as a step's window)
        floor = {which: cal.tone_noise(stream, hz, HD_MEASURE_S) for which, stream in rest.items()}
        judge = 'hd' if 'hd' in rest else 'erm'
        ladder, whole, onset = [], [], None
        def step(amp):
            side = (hz, amp, RESONANCE[1], 0.0) if band == 'low' else (RESONANCE[0], 0.0, hz, amp)
            rig.hold(HD_ON, side=side)
            t_off = rig.hold(HD_OFF)
            return (_views(rig, t_off - HD_MEASURE_S, t_off, lambda cut: cal.tone(cut, hz)),
                    _views(rig, t_off - HD_MEASURE_S, t_off, cal.rms).get(judge))

        def judged():
            return cal.hd_onset([(a, v.get(judge), w) for (a, v), w in zip(ladder, whole)],
                                floor.get(judge), (noise.get(judge) or {}).get('a_max'), spread)
        for amp in HD_AMPS:
            views, rms = step(amp)
            ladder.append((amp, views))
            whole.append(rms)
            onset = judged()
            if onset is not None:                        # (once more, the same step: one noisy burst is no limit)
                views, rms = step(amp)
                ladder[-1], whole[-1] = (amp, views), rms
                onset = judged()
                if onset is not None:
                    break
        point = cal.hd_point(ladder[:-1] if onset is not None else ladder, floor)
        out("  {} band {:.0f} Hz: response per unit {}  shows from {}  {}".format(
            band, hz, ' '.join('{} {}'.format(s, _f(g, 4)) for s, g in sorted(point['gain'].items())),
            _f(point['seen_from'], 2),
            "linear to the top" if onset is None else "NOT linear from {:.2f}: stopped there".format(onset)))
        rows.append((hz, point, [[a, v] for a, v in ladder], onset))
    return rows


def _hd_repeat(rig, rates, out):
    """HD_REPEATS bursts of one signal, before the sweep: what the Switch's own sensor (else the pad's) sees each
    time. How far they are apart is what a change of the response must clear to mean anything (the sweep's linearity,
    the live watch, the wear watch)."""
    from .seat_shaker_hd import RESONANCE
    hz = played_hz(cal.clear_frequency(played_hz(RESONANCE[0], 'low'), list(rates.values())), 'low')
    amp = HD_REPEAT_AMP
    values = []
    for _ in range(HD_REPEATS):
        rig.hold(HD_ON, side=(hz, amp, RESONANCE[1], 0.0))
        t_off = rig.hold(HD_OFF)
        views = _views(rig, t_off - HD_MEASURE_S, t_off, lambda cut: cal.tone(cut, hz))
        values.append(views.get('hd') or views.get('erm'))
        rig.hold(HD_OFF)
    out("  repeat at {:.0f} Hz, amplitude {:.2f}: {}".format(hz, amp, ' '.join(_f(v, 4) for v in values)))
    return values


def _hd_limits(bands):
    """[[Hz, amplitude limit or None, the amplitude the response stopped being linear from or None]] rising, from
    both bands' ladders (the same actuators play both: the lower limit where two share a frequency)."""
    from .seat_shaker_hd import LIMIT_MARGIN
    table = {}
    for rows in bands.values():
        for hz, _point, _ladder, onset in rows:
            if hz not in table or (onset is not None and (table[hz] is None or onset < table[hz])):
                table[hz] = onset
    return [[hz, None if onset is None else round(LIMIT_MARGIN * onset, 3), onset] for hz, onset in sorted(table.items())]


def run(rig, out=print):
    """The whole run on `rig`; returns (results {'erm': entry, 'hd': entry} for the outputs there are, the pair's
    result or None, notes). Nothing is stored here."""
    notes = []
    out("Rest: {:.0f} s of silence".format(REST_S))
    t0 = rig.hold(REST_S)
    rest = {which: rig.stream(which).cut(t0, t0 + REST_S) for which in ('erm', 'hd') if rig.stream(which) is not None}
    noise = {which: cal.noise_of(stream) for which, stream in rest.items()}
    for which in [w for w, n in noise.items() if n is None]:
        notes.append("the {} controller's sensor sent no samples: left out".format('pad' if which == 'erm' else 'Switch'))
        del noise[which], rest[which]
    if not noise:
        raise RuntimeError("no motion sensor sent samples: nothing can be measured")
    rates = {which: n['rate'] for which, n in noise.items()}
    for which, n in noise.items():
        out("  {} sensor: {:.1f} Hz, noise {:.4f} m/s2 (largest part {:.4f}), gyro {:.3f} deg/s; gravity reads {:.3f} g "
            "(scale {:.3f})".format(which, n['rate'], n['a'], n['a_max'], n['g'],
                                    sum(v * v for v in n.get('gravity') or (0.0,)) ** 0.5, cal.scale_of(n)))
    results, pair = {}, None
    if rig.has('erm'):
        out("ERM motors: each step {:.1f} s on, {:.1f} s off".format(ERM_ON, ERM_OFF))
        motors = {cal.MOTORS[i]: _erm_motor(rig, i, noise, rates, out) for i in (0, 1)}
        strong = motors['strong']
        results['erm'] = {'kind': 'erm', 'imu': noise.get('erm'), 'motors': motors,
                          'clunk': cal.clunk_view(strong.get('clunk_share'), strong.get('rise_63'), strong.get('fall_37')),
                          'coupling': {name: cal.coupling(m['full'].get('own'), m['full'].get('far')) for name, m in motors.items()}}
    if rig.has('hd'):
        out("Switch actuators: each step {:.2f} s on, {:.2f} s off".format(HD_ON, HD_OFF))
        repeat = _hd_repeat(rig, rates, out)
        spread = cal._spread(repeat)
        bands = {'low': _hd_band(rig, 'low', HD_LOW, rest, noise, rates, spread, out),
                 'high': _hd_band(rig, 'high', HD_HIGH, rest, noise, rates, spread, out)}
        limits = _hd_limits(bands)
        # the floors: the amplitude that delivers FEEL_MG at the seat, as each sensor would read it
        reference = cal.feel_reference({which: cal.scale_of(n) for which, n in noise.items()})
        strong = (results.get('erm') or {}).get('motors', {}).get('strong')
        points = {band: [(hz, point) for hz, point, _l, _o in rows] for band, rows in bands.items()}
        floors = cal.hd_floors_from(points, reference, rates)
        results['hd'] = {'kind': 'hd', 'imu': noise.get('hd'),
                         'floors': {band: [[hz, a] for hz, a, _f in table] for band, table in floors.items()},
                         'floor_notes': {band: [[hz, flags] for hz, _a, flags in table if flags] for band, table in floors.items()},
                         'ladder': {band: [[hz, point, ladder] for hz, point, ladder, _o in rows] for band, rows in bands.items()},
                         'limits': limits, 'repeat': repeat,
                         'own': sorted({hz: point['gain'].get('hd') for band in ('high', 'low') for hz, point in points[band]
                                        if point['gain'].get('hd')}.items()),
                         'response': [[hz, point['gain'].get('hd') or point['gain'].get('erm')] for hz, point in points['low']],
                         'coupling': [[hz, cal.coupling(point['gain'].get('hd'), point['gain'].get('erm'))] for hz, point in points['low']]}
        if strong and strong['start'] is not None:
            pair = cal.pair_result({'erm': strong['full'].get('own'), 'hd': strong['full'].get('far')},
                                   strong['full'].get('hz'), points['low'], rates)
    return results, pair, notes


def _mg(value):
    return '-' if value is None else '{:.1f}'.format(value / cal.G * 1000.0)


def _sysfs_state(found):
    """(hidden, lights) of the controllers in `found`, from sysfs and the nodes' modes (nothing is opened): each
    (ok, text). Hidden: every node root's alone (shaker_broker.nodes_hidden). Lights: every LED off, as the driver
    has it (the shaker is off)."""
    from .proxy.shaker_broker import device_of, lights_values, nodes_hidden
    hidden, lit, names = [], [], []
    for target in [t for t in found.values() if t]:
        dev = device_of(target['event'])
        names.append(target['name'])
        if dev is None or not nodes_hidden(dev):
            hidden.append(target['name'])
        # (only lights that are ours to set: a layout the daemon does not know is left alone, and not judged)
        for path in sorted(lights_values(dev, False) if dev is not None else ()):
            name = os.path.basename(os.path.dirname(path))
            try:
                with open(path) as f:
                    if int(f.read().strip() or 0):
                        lit.append('{} {}'.format(target['name'], name))
            except (OSError, ValueError):
                lit.append('{} {} (not read)'.format(target['name'], name))
    return ((not hidden, "every node root-only" if not hidden else "open to others: " + ', '.join(hidden)),
            (not lit, "all off" if not lit else "lit with the shaker off: " + ', '.join(lit)))


def check(rig, out=print, state=None):
    """The check before a calibration, about 20 s, gentle, nothing stored: the sensors at rest, a few steps of each
    ERM motor, three tones of the LRA controller through the path the shaker plays it by, and the
    health of it all. Returns [(item, passed, text)]; each is also said through `out` as PASS or FAIL. `state`:
    () -> ((hidden ok, text), (lights ok, text)), the hiding and the lights (None: not looked at)."""
    from .seat_shaker_hd import RESONANCE
    items = []

    def say(name, ok, text):
        items.append((name, bool(ok), text))
        out("{}  {}: {}".format("PASS" if ok else "FAIL", name, text))
    began = rig.hold(0.0)
    t0 = rig.hold(CHECK_REST)
    rest = {which: rig.stream(which) for which in ('erm', 'hd') if rig.stream(which) is not None}
    rest = {which: stream.cut(t0, t0 + CHECK_REST) for which, stream in rest.items()}
    noise = {which: cal.noise_of(stream) for which, stream in rest.items()}
    wanted = [which for which in ('erm', 'hd') if rig.has(which)]
    parts, ok = [], True
    for which in wanted:
        n = noise.get(which)
        if n is None:
            parts.append("{} sensor: no samples".format(which))
            ok = False
            continue
        gravity = math.sqrt(sum(v * v for v in n.get('gravity') or (0.0,)))
        good = (n['rate'] or 0.0) >= CHECK_RATE and cal.SCALE_RANGE[0] <= gravity <= cal.SCALE_RANGE[1]
        ok = ok and good
        parts.append("{} sensor {:.0f} Hz, noise {} mg (largest part {}), gravity {:.3f} g".format(
            which, n['rate'] or 0.0, _mg(n['a']), _mg(n['a_max']), gravity))
    say("Sensors at rest", ok and bool(wanted), '; '.join(parts) or "no controller")
    noise = {which: n for which, n in noise.items() if n}
    scales = {which: cal.scale_of(n) for which, n in noise.items()}
    quiet = []                                           # steps after which a sensor still saw the motor
    tones = {}                                           # tone -> {sensor: (the fitted sine, the noise it has to clear)}
    lags = {}                                            # sensor -> [(step, s command to motion, s stop to gone, moving before the command, its level)]

    def step(label, hz=None, **drive):
        """Play one step and rest; ({sensor: net m/s2 while it played}, whether any sensor saw it). `hz`: a tone, which
        is looked for as a sine of that frequency fitted to the window, as the calibration does (an LRA at a gentle
        amplitude delivers a few mg: under the sensors' whole noise, far over the noise at its own frequency)."""
        t_on = rig.hold(CHECK_ON, **drive)
        t_off = rig.hold(CHECK_OFF)
        on = _views(rig, t_off - CHECK_MEASURE_S, t_off, cal.rms)
        t_end = t_off + CHECK_OFF - CHECK_LATE               # (the newest samples may not have been read yet)
        after = _views(rig, t_end - CHECK_MEASURE_S, t_end, cal.rms)
        # when each sensor saw the motion start and go, against the commands: the clocks' alignment (below)
        for which, level in on.items():
            if level is not None and which in noise and level > cal.DETECT * noise[which]['a_max']:
                net = cal.above(level, noise[which]['a'])
                rise, fall = cal.envelope_times(rig.stream(which), t_on, t_off, net, noise[which]['a'])
                # (and just before the command: a sensor whose clock runs ahead shows the motion there already)
                before = cal.rms(rig.stream(which).cut(t_on - CHECK_EARLY[0], t_on - CHECK_EARLY[1]))
                lags.setdefault(which, []).append((label, rise.get(0.1), fall, before is not None and before > 0.5 * level, level))
        seen = any(v is not None and which in noise and v > cal.DETECT * noise[which]['a_max'] for which, v in on.items())
        loud = [which for which, v in after.items() if v is not None and which in noise and v > cal.DETECT * noise[which]['a_max']]
        net = {which: cal.above(v, noise[which]['a']) for which, v in on.items() if v is not None and which in noise}
        if hz is not None:
            floor = {which: cal.tone_noise(stream, hz, CHECK_MEASURE_S) for which, stream in rest.items()}
            fit = _views(rig, t_off - CHECK_MEASURE_S, t_off, lambda cut: cal.tone(cut, hz))
            left = _views(rig, t_end - CHECK_MEASURE_S, t_end, lambda cut: cal.tone(cut, hz))
            shows = lambda views: [w for w, v in views.items() if v is not None and floor.get(w) is not None and v > cal.TONE_DETECT * floor[w]]
            seen = seen or bool(shows(fit))
            loud = sorted(set(loud) | set(shows(left)))
            after = {w: max(v for v in (after.get(w), left.get(w)) if v is not None) for w in loud}
            net = {which: fit[which] for which in net if fit.get(which) is not None}      # (the tone itself)
            tones[label] = {which: (fit.get(which), floor.get(which)) for which in sorted(fit)}
        if loud:
            quiet.append("{} ({} mg after)".format(label, ', '.join('{} {}'.format(w, _mg(after[w])) for w in loud)))
        return net, seen
    if rig.has('erm'):
        top, parts = {}, []
        for motor, magnitude in CHECK_ERM:
            label = '{} {:.2f}'.format(cal.MOTORS[motor], magnitude)
            net, seen = step(label, **{cal.MOTORS[motor]: magnitude})
            top[motor] = seen                            # (the last, largest step of each motor must show)
            parts.append("{}: {} mg at the seat ({})".format(label, _f(cal.seat(net, scales), 0),
                                                           ', '.join('{} {}'.format(w, _mg(v)) for w, v in sorted(net.items()))))
        say("ERM motors", all(top.get(m) for m in (0, 1)), '; '.join(parts))
    if rig.has('hd'):
        parts, shown, failed = [], 0, None
        rates = [n['rate'] for n in noise.values() if n.get('rate')]
        for wanted_hz in CHECK_HD:
            hz = played_hz(cal.clear_frequency(played_hz(wanted_hz, 'low'), rates), 'low') if rates else played_hz(wanted_hz, 'low')
            try:
                label = 'LRA {:.0f} Hz'.format(hz)
                net, seen = step(label, hz=hz, side=(hz, CHECK_HD_AMP, RESONANCE[1], 0.0))
            except OSError as e:
                failed = e
                break
            shown += seen
            parts.append("{:.0f} Hz at {:.1f}: {}{}".format(
                hz, CHECK_HD_AMP, ("plays (relative only over {:.0f} Hz)".format(cal.TRUST_HZ) if hz > cal.TRUST_HZ else "plays") if seen else "too weak to show at this amplitude (an LRA is weak away from its resonance)",
                ''.join(', {} {} mg (to clear: {})'.format(w, _mg(v), '-' if f is None else '{:.1f}'.format(cal.TONE_DETECT * f / cal.G * 1000.0))
                        for w, (v, f) in tones.get(label, {}).items())))
        # (the tone as a fitted sine against the noise at its frequency x TONE_DETECT; most of the tones have to show)
        # (a tone that does not show is a fact about the actuator, weak far from its resonance, and is said; the
        # path fails only where none shows at all)
        say("LRA tones (played path)", failed is None and shown > 0,
            "the output failed: {}".format(failed) if failed is not None else '; '.join(parts) + "; {} of {} play. Over {:.0f} Hz the sensors' own low-pass takes the level down: the mg there say that it plays, not how strongly".format(shown, len(parts), cal.TRUST_HZ))
        stream = rig.stream('hd')
        if stream is None or len(stream) < 2:
            say("LRA input reports", False, "its sensor sent nothing: not measured")
        else:
            ended = rig.hold(0.0)                        # (a hang near the end: no sample since)
            t = rig.stream('hd').cut(began, float('inf')).t
            gap = float(max(t[1:] - t[:-1])) if len(t) > 1 else float('inf')
            tail = float(ended - t[-1]) if len(t) else float('inf')
            say("LRA input reports", max(gap, tail) < CHECK_GAP, "longest gap {:.0f} ms over {:.0f} s, the last sample {:.0f} ms before the end".format(
                gap * 1000.0, float(t[-1] - t[0]) if len(t) else 0.0, tail * 1000.0))
    dropped = {which: reader.dropped for which, reader in (getattr(rig, 'imus', None) or {}).items() if reader is not None}
    say("Sensor overruns", not any(dropped.values()), ', '.join('{} {}'.format(w, n) for w, n in sorted(dropped.items())) or "none read")
    parts, ok = [], bool(lags)
    for which in sorted(lags):
        # the steps this sensor saw plainly (half its largest or more): a faint one's start and end are noise's, and
        # the tail of the step before it is as large as it is
        most = max(row[4] for row in lags[which])
        mine = [row for row in lags[which] if row[4] >= 0.5 * most]
        onsets = sorted(row[1] for row in mine if row[1] is not None)
        falls = sorted(row[2] for row in mine if row[2] is not None)
        early = sum(1 for row in mine if row[3])
        onset = onsets[len(onsets) // 2] if onsets else None
        good = onset is not None and onset <= CHECK_LAG and 2 * early <= len(mine)
        ok = ok and good
        parts.append("{} sensor: motion {} ms after the command (median of {}), gone {} ms after the stop, moving before the command in {} of {}{}".format(
            which, '-' if onset is None else '{:.0f}'.format(1000.0 * onset), len(onsets),
            '-' if not falls else '{:.0f}'.format(1000.0 * falls[len(falls) // 2]), early, len(mine),
            "" if good else ": NOT in step with the commands (motion within {:.0f} ms of the command, none before it)".format(1000.0 * CHECK_LAG)))
    kernel = {which: getattr(reader, 'kernel_clock', None) for which, reader in (getattr(rig, 'imus', None) or {}).items() if reader is not None}
    say("Sensor timing", ok, '; '.join(parts) + (
        "" if not kernel else "; samples timed by {}".format(', '.join('{}: {}'.format(w, "the kernel's event time" if k else "their reading") for w, k in sorted(kernel.items()))))
        if parts else "no step showed: not measured")
    say("Silent after each step", not quiet, "all" if not quiet else "still moving after: " + '; '.join(quiet))
    if state is not None:
        (hidden_ok, hidden_text), (lights_ok, lights_text) = state()
        say("Hidden from games", hidden_ok, hidden_text)
        say("Lights", lights_ok, lights_text)
    return items


LAWS = {'amplitude': "they add in amplitude (in step)", 'power': "their powers add", 'less': "less than their powers together",
        'cancel': "less than the stronger alone: they cancel", 'unclear': "one is too small against the other to tell",
        None: "not measured"}


def FEEL_MG():
    from . import seat_shaker as ss
    return ss.FEEL_MG


def _stat(values):
    """(mean, spread) of the values that are there (the spread: the sample's standard deviation, 0 with one); (None,
    None) with none."""
    values = [float(v) for v in values if v is not None]
    if not values:
        return None, None
    mean = sum(values) / len(values)
    return mean, (math.sqrt(sum((v - mean) ** 2 for v in values) / (len(values) - 1)) if len(values) > 1 else 0.0)


def _pm(stat, digits=0, scale=1.0):
    return '-' if stat[0] is None else '{:.{d}f} +/- {:.{d}f}'.format(stat[0] * scale, stat[1] * scale, d=digits)


def interact(rig, out=print, record=None, seed=None, repeats=None):
    """How an ERM pad and an LRA controller act together, about three minutes, gentle. Every condition is played
    `repeats` times (INTERACT_REPEATS) in an order drawn at random within its section (`seed`: said, for a rerun), so
    that warming and drift do not line up with one condition; what is reported is the mean and the spread over the
    repeats, and every decision needs a clear margin over the spread. Each burst is followed by a rest at least as
    long, the ERM motors' mean magnitude over the last DUTY_WINDOW s is watched and a cool-down taken where it nears
    DUTY_NEAR (the guard holds 0.5). Nothing here knows the devices: 'erm' is whatever plays FF_RUMBLE, 'hd'
    whatever plays a tone of a chosen frequency.
    Sections: how the actuators add (each combination alone and together, compared at each sensor), their timing
    (from rest, and from a motor that already turns), the weak motor under an LRA tone, and a kick-start per ERM
    motor (seat_shaker_cal.kick_verdict).
    Returns what is stored (seat_shaker_cal.store_interaction; the synth's part: interaction_use): {'sum': {'motors'
    | 'near' | 'pair' | 'split' | 'fill': [law, both over the power sum, amplitude confirmed]}, 'beat': {the same
    keys: {sensor: [Hz, depth]}}, 'delay': {'erm', 'hd': [s to 10 %, s to 63 %], 'gap', 'gap_sd' (s the LRA starts
    ahead from rest), 'erm_running', 'running', 'running_sd' (the same with the motor already turning)}, 'fill':
    {'gain', 'gain_sd', 'tone', 'same_line', 'useful'}, 'kick': {motor: {'use', 'why', 'rows'}}, 'repeats', 'seed',
    'seconds', 'duty'}. `record`: a path the pass's raw samples of every sensor and every burst's times are
    written to (.npz: <sensor>_t, _a, _g and 'meta', JSON), for looking again without another run."""
    import json
    import random
    import numpy as np
    from .seat_shaker_hd import RESONANCE
    repeats = max(int(repeats or INTERACT_REPEATS), 1)
    seed = int(time.time()) % 100000 if seed is None else seed
    rng = random.Random(seed)
    found = {'sum': {}, 'beat': {}, 'delay': {}, 'fill': {}, 'kick': {}, 'repeats': repeats, 'seed': seed}
    began = rig.hold(0.0)
    t0 = rig.hold(CHECK_REST)
    noise = {which: cal.noise_of(rig.stream(which).cut(t0, t0 + CHECK_REST)) for which in ('erm', 'hd') if rig.stream(which) is not None}
    noise = {which: n for which, n in noise.items() if n}
    rates = {which: n['rate'] for which, n in noise.items()}
    scales = {which: cal.scale_of(n) for which, n in noise.items()}
    if not noise:
        out("Interaction: no motion sensor sent samples: nothing measured.")
        return found
    erm, hd = rig.has('erm'), rig.has('hd')
    own = {'erm': 'erm' if 'erm' in noise else next(iter(noise)), 'hd': 'hd' if 'hd' in noise else next(iter(noise))}
    trials, played, log = {}, [], []                     # key -> [[each part's start..., the end]]; (t, s, strong, weak); the record's list
    duty = {'most': 0.0, 'cooled': 0}

    def tone(hz, amp):
        return {'side': (hz, amp, RESONANCE[1], 0.0)}

    def spent(parts):
        on = sum(seconds for seconds, _drive in parts)
        return on, max(on, INTERACT_OFF if on > KICK_ON + max(KICK_SECONDS) else KICK_OFF)

    def play(section, key, parts):
        """One burst: its parts one after the other, then a rest at least as long (a cool-down first where the
        motors' mean magnitude over the last DUTY_WINDOW s nears DUTY_NEAR)."""
        now = rig.hold(0.0)
        mean = max((sum(seconds * level[i] for t, seconds, *level in played if t >= now - DUTY_WINDOW) / DUTY_WINDOW for i in (0, 1)), default=0.0)
        duty['most'] = max(duty['most'], mean)
        if mean >= DUTY_NEAR:
            duty['cooled'] += 1
            out("  (cooling down {:.0f} s: the motors' mean magnitude over the last {:.0f} s is {:.2f})".format(COOL_S, DUTY_WINDOW, mean))
            rig.hold(COOL_S)
        times = []
        for seconds, drive in parts:
            times.append(rig.hold(seconds, **drive))
            played.append((times[-1], seconds, drive.get('strong', 0.0), drive.get('weak', 0.0)))
        times.append(rig.hold(spent(parts)[1]))
        trials.setdefault(key, []).append(times)
        log.append({'section': section, 'key': str(key), 't': times, 'parts': [[seconds, {k: list(v) if isinstance(v, tuple) else v for k, v in drive.items()}] for seconds, drive in parts]})

    def section(title, conditions):
        order = [key for key in conditions for _ in range(repeats)]
        rng.shuffle(order)
        out("{}: {} bursts, about {:.0f} s".format(title, len(order), repeats * sum(sum(spent(parts)) for parts in conditions.values())))
        for key in order:
            play(title, key, conditions[key])

    # the plan (the tone near the strong motor's speed needs that speed: one burst first)
    speed = None
    hz_away = played_hz(cal.clear_frequency(played_hz(INTERACT_AWAY, 'low'), list(rates.values())), 'low') if hd else None
    hz_near = None
    if erm and hd:
        t_on = rig.hold(INTERACT_ON, strong=INTERACT_STRONG)
        played.append((t_on, INTERACT_ON, INTERACT_STRONG, 0.0))
        t_off = rig.hold(INTERACT_OFF)
        speed = cal.resolve_hz([(cal.peak_hz(rig.stream(w).cut(t_off - INTERACT_MEASURE_S, t_off), rates[w]), rates[w]) for w in noise])[0]
        hz_near = played_hz(cal.clear_frequency(played_hz(min(max(speed or 50.0, 41.0), 300.0), 'low'), list(rates.values())), 'low')
    adding = {}
    if erm:
        adding.update(strong=[(INTERACT_ON, {'strong': INTERACT_STRONG})], weak=[(INTERACT_ON, {'weak': INTERACT_WEAK})],
                      motors=[(INTERACT_ON, {'strong': INTERACT_STRONG, 'weak': INTERACT_WEAK})])
    if hd:
        adding['away'] = [(INTERACT_ON, tone(hz_away, INTERACT_AMP))]
    if erm and hd:
        adding.update(
            near_tone=[(INTERACT_ON, tone(hz_near, INTERACT_AMP))],
            near=[(INTERACT_ON, dict(tone(hz_near, INTERACT_AMP), strong=INTERACT_STRONG))],
            pair=[(INTERACT_ON, dict(tone(hz_away, INTERACT_AMP), strong=INTERACT_STRONG))],
            low=[(INTERACT_ON, {'strong': INTERACT_LOW})], half=[(INTERACT_ON, tone(hz_near, INTERACT_HALF))],
            split=[(INTERACT_ON, dict(tone(hz_near, INTERACT_HALF), strong=INTERACT_LOW))],
            fill=[(INTERACT_ON, dict(tone(hz_away, INTERACT_AMP), weak=INTERACT_WEAK))],
            step=[(INTERACT_STEP, {'strong': INTERACT_LOW}), (INTERACT_STEP, {'strong': INTERACT_STRONG})])
    kicks = {motor: {(motor, target, level, seconds): ([(seconds, {motor: level})] if level else []) + [(KICK_ON, {motor: target})]
                     for target in KICK_TARGETS for level, seconds in [(0.0, 0.0)] + [(l, d) for l in KICK_LEVELS for d in KICK_SECONDS]}
             for motor in (cal.MOTORS if erm else ())}
    plan = [("How the actuators add, and their timing", adding)] + [("Kick-start, {} motor".format(m), k) for m, k in kicks.items()]
    plan = [(title, conditions) for title, conditions in plan if conditions]
    expected = CHECK_REST + sum(repeats * sum(sum(spent(parts)) for parts in conditions.values()) for _title, conditions in plan)
    out("This pass takes about {:.0f} min {:02.0f} s ({} sections, every burst {} times in a random order, seed {}). Keep the chair empty until it says it is done.".format(
        expected // 60, expected % 60, len(plan), repeats, seed))
    for number, (title, conditions) in enumerate(plan, 1):
        section("[{}/{}] {}".format(number, len(plan), title), conditions)
    ended = rig.hold(0.0)
    found['seconds'], found['duty'] = ended - began, duty['most']
    streams = {which: rig.stream(which) for which in noise}
    out("Done playing after {:.0f} min {:02.0f} s; the motors' mean magnitude over any {:.0f} s was {:.2f} at most ({} cool-down{}).".format(
        (ended - began) // 60, (ended - began) % 60, DUTY_WINDOW, duty['most'], duty['cooled'], '' if duty['cooled'] == 1 else 's'))

    # -- what each burst measured --
    def cuts(key, which):
        return [streams[which].cut(t[-1] - INTERACT_MEASURE_S, t[-1]) for t in trials.get(key, ())]

    def nets(key, which):
        return [cal.above(cal.rms(cut) or 0.0, noise[which]['a']) for cut in cuts(key, which)]

    def seat(key):
        return cal.seat({which: _stat(nets(key, which))[0] for which in noise}, scales)

    def together(key, name, a, b, both, what):
        """Say how the bursts `a` and `b` add in `both`. The law is judged on one sensor, the one that sees the two
        parts most alike (a law holds at a place: the seat's level, a mean over two places, does not keep it), on
        the means; 'amplitude' only where EVERY repeat of `both` is clearly there (clearly_amplitude): unrelated
        vibrations add as powers, and it takes more than one burst to say otherwise."""
        level = {k: {which: _stat(nets(k, which)) for which in noise} for k in (a, b, both)}

        def balance(which):
            x, y = level[a][which][0] or 0.0, level[b][which][0] or 0.0
            return min(x, y) / max(x, y) if max(x, y) > 0.0 else 0.0
        judge = max(sorted(noise), key=balance)
        x, y = level[a][judge][0], level[b][judge][0]
        law, ratio = cal.summing(x, y, level[both][judge][0])
        said = ''
        if law == 'amplitude':
            each = nets(both, judge)
            if len(each) >= 2 and all(cal.clearly_amplitude(x, y, v) for v in each):
                said = " (clearly, in each of {})".format(len(each))
            else:
                law, said = 'power', " (the mean looked like amplitudes, but not clearly in every repeat: powers kept)"
        found['sum'][key] = [law, ratio, law == 'amplitude']
        depth = {k: {which: [cal.beat(cut, rates[which]) for cut in cuts(k, which)] for which in noise} for k in (a, b, both)}
        deep = {}
        for which in noise:
            part = max([_stat([d for _hz, d in depth[k][which]])[0] or 0.0 for k in (a, b)])
            mine = [d for _hz, d in depth[both][which]]
            if mine and min(mine) >= BEAT_DEPTH and min(mine) >= part + BEAT_DEPTH:      # (in every repeat)
                deep[which] = [float(np.median([hz for hz, _d in depth[both][which] if hz is not None])), _stat(mine)[0]]
        found['beat'][key] = deep
        out("{}: {} alone {} mg, {} mg; together {} mg at the seat ({}): {}{}. {}".format(
            name, what, _f(seat(a), 0), _f(seat(b), 0), _f(seat(both), 0),
            ', '.join('{} {} + {} -> {} mg'.format(w, _pm(level[a][w], 1, 1000.0 / cal.G), _pm(level[b][w], 1, 1000.0 / cal.G),
                                                    _pm(level[both][w], 1, 1000.0 / cal.G)) for w in sorted(noise)),
            LAWS[law] + said, '' if ratio is None else ", {:.2f} +/- {:.2f} of the power sum on the {} sensor".format(
                ratio, (level[both][judge][1] or 0.0) / math.hypot(x, y), judge),
            "No beat." if not deep else "Beat: " + ', '.join('{:.1f} Hz, depth {:.2f} ({} sensor)'.format(hz, d, w) for w, (hz, d) in sorted(deep.items())) + "."))
        return law, ratio
    if erm:
        law, _r = together('motors', "ERM strong + weak", 'strong', 'weak', 'motors', "strong {:.2f}, weak {:.2f}".format(INTERACT_STRONG, INTERACT_WEAK))
        out("  -> " + {'amplitude': "the two motors add as amplitudes: the load sharing between them counts with that (exponent 1)",
                       'power': "the load sharing between the two motors (powers added) holds",
                       'less': "the load sharing between the two motors makes up less than it counts on",
                       'cancel': "the motors work against each other at these speeds: sharing between them loses vibration",
                       'unclear': "the weak motor adds too little beside the strong one to matter in the sharing"}.get(law, "not measured"))
    if erm and hd:
        out("ERM strong motor's speed at {:.2f}: {} Hz; the LRA near it at {:.0f} Hz, away at {:.0f} Hz".format(
            INTERACT_STRONG, _f(speed, 0), hz_near, hz_away))
        law_near, _r = together('near', "ERM strong + LRA near its speed", 'strong', 'near_tone', 'near',
                                "strong {:.2f}, LRA {:.0f} Hz at {:.1f}".format(INTERACT_STRONG, hz_near, INTERACT_AMP))
        law_away, _r = together('pair', "ERM strong + LRA away from it", 'strong', 'away', 'pair',
                                "strong {:.2f}, LRA {:.0f} Hz at {:.1f}".format(INTERACT_STRONG, hz_away, INTERACT_AMP))
        out("  -> " + ("near the motor's speed the two beat or cancel: keep the LRA's tone off the motor's speed where both play (the crossover does)"
                       if found['beat'].get('near') or law_near == 'cancel'
                       else "the ERM pad and the LRA add as unrelated vibrations at both frequencies" if law_near == law_away == 'power'
                       else "near: {}; away: {}".format(LAWS[law_near], LAWS[law_away])))
        law, ratio = together('split', "Crossover split (a share on each)", 'low', 'half', 'split',
                              "strong {:.2f}, LRA {:.0f} Hz at {:.1f}".format(INTERACT_LOW, hz_near, INTERACT_HALF))
        out("  -> " + ("not measured" if ratio is None else
                       "a split between the two controllers delivers {:.0f} % of what the sharing counts on (powers added){}".format(
                           100.0 * ratio, ": it holds" if 0.85 <= ratio <= 1.2 else ": more than counted" if ratio > 1.2
                           else ": the crossover region is weaker than either controller alone would be")))
        # timing: each one's onset on its own sensor, from rest; and the motor's answer when it already turns, as it
        # mostly does while driving (a step up from a low level)
        def onsets(key, which, mark):
            return [cal.envelope_times(streams[which], t[0], t[-1], net, noise[which]['a'])[0].get(mark)
                    for t, net in zip(trials[key], nets(key, which))]
        first = {'erm': _stat(onsets('strong', own['erm'], 0.1)), 'hd': _stat(onsets('away', own['hd'], 0.1))}
        late = {'erm': _stat(onsets('strong', own['erm'], 0.63)), 'hd': _stat(onsets('away', own['hd'], 0.63))}
        stepped = _stat([cal.step_time(streams[own['erm']], t[1], t[2], noise[own['erm']]['a']) for t in trials['step']])
        found['delay'] = {'erm': [first['erm'][0], late['erm'][0]], 'hd': [first['hd'][0], late['hd'][0]], 'erm_running': stepped[0]}
        out("Timing, command to motion ({} each): ERM strong motor {} ms to 10 %, {} ms to 63 %; LRA {} ms to 10 %, {} ms to 63 %; the motor already turning ({:.2f} -> {:.2f}) {} ms to 10 % of the step".format(
            repeats, _pm(first['erm'], 0, 1000.0), _pm(late['erm'], 0, 1000.0), _pm(first['hd'], 0, 1000.0), _pm(late['hd'], 0, 1000.0),
            INTERACT_LOW, INTERACT_STRONG, _pm(stepped, 0, 1000.0)))
        if first['erm'][0] is None or first['hd'][0] is None:
            out("  -> an onset was not found: nothing is held back")
        else:
            gap, gap_sd = first['erm'][0] - first['hd'][0], math.hypot(first['erm'][1], first['hd'][1])
            found['delay'].update(gap=gap, gap_sd=gap_sd)
            if stepped[0] is not None:
                found['delay'].update(running=stepped[0] - first['hd'][0], running_sd=math.hypot(stepped[1], first['hd'][1]))
            held = cal.interaction_use(found)['delay']
            out("  -> from rest the LRA is {:+.0f} +/- {:.0f} ms ahead, with the motor turning {}: {}".format(
                1000.0 * gap, 1000.0 * gap_sd,
                "not measured" if stepped[0] is None else "{:+.0f} +/- {:.0f} ms".format(1000.0 * found['delay']['running'], 1000.0 * found['delay']['running_sd']),
                "the synth holds the LRA's start back {:.0f} ms, only when the motor starts from off".format(1000.0 * held) if held
                else "nothing is held back (it takes both gaps to be {:.0f} ms or more beyond their spread: a motor that already turns answers in time, and a hold would part the two more often than join them)".format(1000.0 * cal.DELAY_MIN)))
        # the ERM pad's light motor beside the LRA's tone: more vibration, and is the tone still the tone?
        law, ratio = together('fill', "ERM weak motor filling the LRA", 'weak', 'away', 'fill',
                              "weak {:.2f}, LRA {:.0f} Hz at {:.1f}".format(INTERACT_WEAK, hz_away, INTERACT_AMP))
        which = own['hd']
        base, alone = seat('away'), _stat([cal.tone(cut, hz_away) for cut in cuts('away', which)])[0]
        gain = _stat([cal.seat({w: v for w, v in zip(sorted(noise), row)}, scales) / base
                      for row in zip(*(nets('fill', w) for w in sorted(noise)))] if base else [])
        kept = _stat([cal.tone(cut, hz_away) / alone for cut in cuts('fill', which)] if alone else [])
        line = _stat([cal.peak_hz(cut, rates[which]) for cut in cuts('away', which)])[0]
        same = line is not None and all(v is not None and abs(v - line) <= 3.0 for v in (cal.peak_hz(cut, rates[which]) for cut in cuts('fill', which)))
        useful = gain[0] is not None and kept[0] is not None and gain[0] - gain[1] >= 1.1 and same and 0.85 <= kept[0] <= 1.15
        found['fill'] = {'gain': gain[0], 'gain_sd': gain[1], 'tone': kept[0], 'same_line': bool(same), 'useful': bool(useful)}
        out("  the seat gets {} x the LRA alone; the tone itself ({} sensor) is {} x what it was; the strongest line {}".format(
            _pm(gain, 2), which, _pm(kept, 2), "is still the LRA's in every repeat" if same else "is not the LRA's in every repeat"))
        out("  -> " + ("not measured" if gain[0] is None or kept[0] is None else
                       "useful: the light motor adds vibration under the LRA's tone without displacing it; the synth lets it make up what the LRA's protection takes off" if useful
                       else "it adds, but it takes the tone over: only where the pitch does not matter" if gain[0] - gain[1] >= 1.1
                       else "it adds nothing worth its noise beside the LRA"))
    if kicks:
        # a kick: a short high magnitude before a low one, from rest. Does it start the motor lower or sooner, and
        # is it felt as a bump of its own? (seat_shaker_cal.kick_verdict; levels in mg on the judging sensor)
        which = own['erm']
        unit, floor = scales.get(which, 1.0) / cal.G * 1000.0, noise[which]['a']
        out("Kick-start (a short high magnitude, then the target; mg on the {} sensor, {} starts each; a kick's highest peak may be {:.0f} % over the level without it, or stay under {:.0f} mg):".format(
            which, repeats, 100.0 * (cal.KICK_OVER - 1.0), FEEL_MG()))
        for motor, conditions in kicks.items():
            rows = []
            for (_motor, target, level, seconds) in conditions:
                runs = []
                for t in trials[(motor, target, level, seconds)]:
                    settled = cal.above(cal.rms(streams[which].cut(t[-1] - KICK_SETTLED_S, t[-1])) or 0.0, floor)
                    started = settled > cal.DETECT * noise[which]['a_max']
                    rise = cal.envelope_times(streams[which], t[0], t[-1], settled, floor, marks=(0.63, 0.9))[0] if started else {}
                    runs.append((started, settled, cal.peak_level(streams[which], t[0], t[-1], floor), rise.get(0.63), rise.get(0.9)))
                ran = sum(1 for r in runs if r[0])
                t63, t90 = _stat([r[3] for r in runs]), _stat([r[4] for r in runs])
                peaks = [r[2] for r in runs if r[2] is not None]
                settled = _stat([r[1] for r in runs])
                rows.append({'target': target, 'level': level, 'seconds': seconds, 'n': len(runs), 'ran': ran, 'started': ran == len(runs),
                             'settled': settled[0] * unit, 'settled_sd': settled[1] * unit, 'peak': max(peaks) * unit if peaks else None,
                             'peak_mid': float(np.median(peaks)) * unit if peaks else None,
                             't63': t63[0] if ran == len(runs) else None, 't63_sd': t63[1], 't90': t90[0] if ran == len(runs) else None,
                             'cost': max(level - target, 0.0) * seconds})
                r = rows[-1]
                out("  {} {:.2f}, {}: runs in {} of {}, settled {} mg, highest peak {} mg, 63 % after {} ms, 90 % after {} ms{}".format(
                    motor, target, "no kick" if not level else "kick {:.2f} for {:.0f} ms".format(level, 1000.0 * seconds), ran, len(runs),
                    _pm(settled, 0, unit), _f(r['peak'], 0), _pm(t63, 0, 1000.0), _pm(t90, 0, 1000.0),
                    "" if not level else "; costs {:.3f} magnitude-seconds a start".format(r['cost'])))
            use, why = cal.kick_verdict(rows, FEEL_MG())
            found['kick'][motor] = {'use': use, 'why': why, 'rows': rows}
            out("  -> {} motor: {}".format(motor, "kick {:.2f} for {:.0f} ms at a start from off ({}); it goes through the duty guard like any magnitude (the guard holds a mean of 0.5)".format(
                use['level'], 1000.0 * use['seconds'], why) if use else why))
    use = cal.interaction_use(found)
    out("For the synth: the ERM motors add by exponent {:.0f}, the two controllers by {:.0f} (2: powers, 1: amplitudes); {}; the weak motor {} under the LRA; kick: {}.".format(
        use['motors'], use['pair'],
        "no start is held back" if not use['delay'] else "the LRA's start is held back {:.0f} ms when the motor starts from off".format(1000.0 * use['delay']),
        "fills in" if use['fill'] else "does not fill in",
        ', '.join("{} {}".format(m, "none" if k is None else "{:.2f} for {:.0f} ms".format(k[0], 1000.0 * k[1])) for m, k in zip(cal.MOTORS, use['kick']))))
    if record:
        try:
            arrays = {}
            for which, stream in streams.items():
                arrays.update({which + '_t': stream.t, which + '_a': stream.a, which + '_g': stream.g})
            meta = {'seed': seed, 'repeats': repeats, 'noise': noise, 'scales': scales, 'rates': rates, 'bursts': log, 'found': found,
                    'hz': {'speed': speed, 'near': hz_near, 'away': hz_away}}
            np.savez_compressed(record, meta=json.dumps(meta, default=lambda v: list(v) if isinstance(v, (tuple, set)) else float(v)), **arrays)
            out("Raw samples of the whole pass: {}".format(record))
        except (OSError, TypeError, ValueError) as e:
            out("The raw samples were not written ({})".format(e))
    return found


OFF_METHODS = ('both', 'upload', 'stop')
OFF_AB = (0.30, 0.45, 0.60)      # the strong motor's steps for comparing the ways of switching off
OFF_WINDOWS = ((0.1, 0.4), (0.3, 0.6), (0.6, 0.9))      # s after the off the rest is read over


def off_ab(rig, out=print, methods=OFF_METHODS, repeats=2):
    """The ways of switching a pad's motors off, compared in one session (PadOutput.OFF_METHOD: 'both' the zero
    upload and its stop 20 ms later, 'upload' the zero alone, 'stop' the stop alone): the strong motor at OFF_AB,
    0.7 s on and 1.0 s off, `repeats` times per method, the methods in turn; what is left in the rest, per sensor,
    over OFF_WINDOWS. About 40 s, gentle, nothing stored. Returns {method: {sensor: [mean net mg per window]}}."""
    pad = getattr(rig, 'erm', None)
    t0 = rig.hold(CHECK_REST)
    noise = {which: cal.noise_of(rig.stream(which).cut(t0, t0 + CHECK_REST)) for which in ('erm', 'hd') if rig.stream(which) is not None}
    noise = {which: n for which, n in noise.items() if n}
    if pad is None or not noise:
        out("Off A/B: no pad, or no motion sensor: nothing measured.")
        return {}
    rows = {method: {which: [[] for _ in OFF_WINDOWS] for which in noise} for method in methods}
    on = {method: {which: [] for which in noise} for method in methods}
    before = getattr(pad, 'OFF_METHOD', None)
    try:
        for _ in range(repeats):
            for method in methods:
                pad.OFF_METHOD = method
                for magnitude in OFF_AB:
                    rig.hold(CHECK_ON, strong=magnitude)
                    t_off = rig.hold(OFF_WINDOWS[-1][1] + CHECK_LATE)
                    for which in noise:
                        stream = rig.stream(which)
                        on[method][which].append(cal.above(cal.rms(stream.cut(t_off - CHECK_MEASURE_S, t_off)) or 0.0, noise[which]['a']))
                        for i, (a, b) in enumerate(OFF_WINDOWS):
                            rows[method][which][i].append(cal.above(cal.rms(stream.cut(t_off + a, t_off + b)) or 0.0, noise[which]['a']))
    finally:
        if before is not None:
            pad.OFF_METHOD = before
        else:
            del pad.OFF_METHOD
    found = {}
    out("Off A/B: what is left after the off (mean net mg over the strong motor at {}, {} times each; the sensors' noise: {})".format(
        ', '.join('{:.2f}'.format(m) for m in OFF_AB), repeats, ', '.join('{} {} mg'.format(w, _mg(n['a'])) for w, n in sorted(noise.items()))))
    for method in methods:
        found[method] = {which: [sum(v) / len(v) / cal.G * 1000.0 for v in rows[method][which]] for which in noise}
        out("  {:<6} {}".format(method, '; '.join("{} sensor: on {} mg, then {}".format(
            which, _mg(sum(on[method][which]) / len(on[method][which])),
            ', '.join('{:.1f} mg at {:.1f}-{:.1f} s'.format(v, a, b) for v, (a, b) in zip(found[method][which], OFF_WINDOWS)))
            for which in sorted(noise))))
    return found


def check_passed(now=None):
    """Whether a check passed within CHECK_VALID (the stamp file's time)."""
    try:
        return 0.0 <= (time.time() if now is None else now) - os.stat(CHECK_STAMP).st_mtime <= CHECK_VALID
    except OSError:
        return False


def report(results, pair, notes, out=print):
    """The run's findings, in sentences."""
    erm, hd = results.get('erm'), results.get('hd')
    if erm:
        for name in cal.MOTORS:
            motor = erm['motors'][name]
            if motor['start'] is None:
                out("{} motor: never showed on the sensor; the shipped start stays.".format(name.capitalize()))
                continue
            out("{} motor: delivers {:.0f} mg at the seat (the feel threshold) at {:.3f}; first turns at {}; at full {} mg "
                "at {} Hz; rise to 63 % {} s, fall to 37 % {} s (at its start).{}".format(
                    name.capitalize(), cal.ss.FEEL_MG, motor['start'], _f(motor.get('turns')), _f(motor['full'].get('seat'), 0),
                    _f(motor['full'].get('hz'), 0), _f(motor.get('rise_63')), _f(motor.get('fall_37')),
                    ''.join(' ' + flag.capitalize() + '.' for flag in motor.get('flags') or ())))
            if motor['curve']:
                out("  response from the start to 1.0 (magnitude: mg at the seat): " + '  '.join('{:.3f}: {:.0f}'.format(m, r) for m, r in motor['curve']))
        view = erm['clunk']
        out("Gear-change clunk ({:.0f} ms on the motor): {}; {}.".format(
            view['window_s'] * 1000.0, view['why'],
            "left as it is" if view['on_erm'] is None else "the pad's strong motor plays it" if view['on_erm']
            else "too short for the pad's motor: it goes to the Switch controller where one plays"))
        out("Coupling, pad to the Switch's sensor: " + ', '.join('{} {}'.format(k, _f(v)) for k, v in erm['coupling'].items()))
    if hd:
        for band in ('low', 'high'):
            notes_of = dict(map(tuple, ((hz, ' '.join(flags)) for hz, flags in hd['floor_notes'][band])))
            out("Switch {} band floors (the amplitude for the feel threshold): ".format(band) + '  '.join(
                '{:.0f} Hz {:.2f}{}'.format(hz, a, ' ({})'.format(notes_of[hz]) if hz in notes_of else '') for hz, a in hd['floors'][band]))
        out("Switch amplitude limits (x{} of where the response stopped being linear): ".format(_margin()) + ('  '.join(
            '{:.0f} Hz {:.2f}'.format(hz, limit) for hz, limit, _onset in hd['limits'] if limit is not None)
            or "none needed: linear up to the top at every frequency"))
        out("Switch repeat spread: {}".format(_f(cal.hd_spread(hd))))
        out("Coupling, Switch to the pad's sensor: " + '  '.join('{:.0f} Hz {}'.format(hz, _f(c)) for hz, c in hd['coupling']))
    if pair:
        out("Switch at full over the pad's strong motor at full: " + '  '.join(
            '{:.0f} Hz {:.2f}{}'.format(hz, r, '*' if folded else '') for hz, r, folded in pair['ratios']) + "   (* folded view)")
        out("Crossover: {} Hz ({}). At full, pad {} % against Switch {} % (levelled by the response curve: the strength "
            "settings are left alone). {}".format(
            pair['crossover'], {'measured': "where the two deliver the same", 'low': "the Switch is the stronger over the whole range",
                                'high': "the Switch never reaches the pad in the range", 'none': "not found"}[pair['crossover_how']],
            pair['strengths']['erm'], pair['strengths']['hd'], '; '.join(pair['flags'])))
    for note in notes:
        out("Note: " + note)


def _margin():
    from .seat_shaker_hd import LIMIT_MARGIN
    return LIMIT_MARGIN


# -- the real controllers --

def shaker_running(proc='/proc'):
    """Whether the seat shaker's process ('countersteer-shaker') runs."""
    for entry in os.listdir(proc):
        if entry.isdigit():
            try:
                with open(os.path.join(proc, entry, 'comm')) as f:
                    if f.read().strip() == 'countersteer-shaker':
                        return True
            except OSError:
                continue
    return False


def find(pad=None, use_pad=True, use_hd=True):
    """The controllers to calibrate, from sysfs (nothing is opened): {'erm': {...} or None, 'hd': {...} or None}, each
    {'name', 'event', 'imu' (its motion-sensor node or None), 'ids' (vendor, product, uniq), 'key'}, the Switch also
    'hidraw'. The pad: `pad` by name, else the one rumble pad that belongs to the installed 'shaker' spec (a pad that
    is not the shaker's is never played)."""
    from . import seat_shaker_hd as hd
    from .proxy.shaker_broker import device_of
    from .seat_shaker_gate import shaker_sources
    from .seat_shaker_process import node_ids, pad_candidates

    def target(event, name, **more):
        dev = device_of(event)
        ids = node_ids(event)
        if dev is None or ids is None:
            return None
        return dict(name=name, event=event, imu=min(dev.motion) if dev.motion else None, ids=ids, key=cal.key_of(*ids), **more)
    found = {'erm': None, 'hd': None}
    candidate = hd.pick_hd(hd.hd_candidates()) if use_hd else None
    if candidate and candidate['raw'] and candidate['event']:
        found['hd'] = target(candidate['event'], candidate['name'], hidraw=candidate['hidraw'])
    taken = {candidate['event']} if candidate else set()
    sources = shaker_sources()
    for path, name in pad_candidates() if use_pad else ():
        if path in taken:
            continue
        dev = device_of(path)
        if dev is None:
            continue
        if (name == pad or path == pad) if pad else any(dev.matches(s) for s in sources):
            found['erm'] = target(path, name)
            break
    return found


def open_rig(found, gate=None):
    """The outputs and the sensors of `found`, opened as the shaker opens them."""
    from .seat_shaker_gate import Gate
    from .seat_shaker_hd import HdOutput
    from .seat_shaker_process import PadOutput
    gate = gate or Gate()
    erm, hd = found.get('erm'), found.get('hd')
    gate.fetch([t['event'] for t in (erm, hd) if t], [hd['hidraw']] if hd else [])
    rig = Rig()
    try:
        for which, target in (('erm', erm), ('hd', hd)):
            if target and target['imu']:
                try:
                    rig.imus[which] = ImuReader(gate.open_motion(target['imu']), target['ids'][0])
                except Busy:
                    raise
                except OSError as e:
                    logging.warning("%s: its motion sensor is not read (%s)", target['name'], e)
        if erm:
            rig.erm = PadOutput(erm['event'], gate.open_event, hold=True)
        if hd:
            rig.hd = HdOutput(hd['hidraw'], hd['event'], gate.open_event, gate.open_raw)
    except BaseException:
        rig.close()
        gate.close()
        raise
    rig.gate = gate
    return rig


def main(argv=None):
    import argparse
    parser = argparse.ArgumentParser(description="Calibrate the seat shaker with the controllers' own motion sensors (chair empty).")
    parser.add_argument('--pad', help="the rumble pad's name (default: the seat shaker's hidden pad)")
    parser.add_argument('--no-pad', action='store_true')
    parser.add_argument('--no-hd', action='store_true')
    parser.add_argument('--list', action='store_true', help="say which controllers and sensors would be used; nothing is opened")
    parser.add_argument('--no-store', action='store_true', help="measure and report only")
    parser.add_argument('--check', action='store_true', help="the 20 s check only: sensors, a few gentle steps, the Switch's path, hiding, lights")
    parser.add_argument('--check-first', action='store_true', help="run the check, then the calibration if it passed")
    parser.add_argument('--interact', action='store_true', help="how the actuators act together (about 3 min, after a passed check): summing, beats, timing; stored for the synth")
    parser.add_argument('--off-method', choices=OFF_METHODS, help="how the pad's motors are switched off in this run (default: both, as the shaker does)")
    parser.add_argument('--off-ab', action='store_true', help="compare the three ways of switching the pad's motors off (about 40 s, gentle; nothing stored)")
    parser.add_argument('--no-check', action='store_true', help="calibrate without a check passed in the last ten minutes")
    args = parser.parse_args(argv)
    os.makedirs(os.path.dirname(LOG), exist_ok=True)
    with open(LOG, 'w') as log:
        def out(line):
            print(line, flush=True)
            log.write(line + '\n')
            log.flush()
        logging.basicConfig(level=logging.INFO, format='%(message)s', handlers=[logging.StreamHandler(), logging.StreamHandler(log)], force=True)
        out("Seat shaker calibration, {}".format(time.strftime('%Y-%m-%d %H:%M:%S')))
        found = find(args.pad, not args.no_pad, not args.no_hd)
        for which, label in (('erm', "ERM pad (FF_RUMBLE)"), ('hd', "LRA controller (HD rumble)")):
            target = found[which]
            info = cal.device_info(target['ids'][0], target['ids'][1], 'erm' if which == 'erm' else 'lra') if target else None
            out("{}: {}".format(label, "none" if target is None else "{} ({}), sensor {}, key {}; {}".format(
                target['name'], target['event'], target['imu'] or "none", target['key'],
                "measured on this model over {}".format(info['verified']) if info['verified']
                else "this model was never measured by us: it is calibrated by what it plays, from its own sensor")))
        if args.list:
            return 0
        if not any(found.values()):
            out("No seat-shaker controller found: tick the controllers on the seat shaker page first (or name one with --pad).")
            return 2
        if not any(t and t['imu'] for t in found.values()):
            out("Neither controller has a motion sensor node: nothing can be measured.")
            return 2
        if shaker_running():
            out("The seat shaker is running: switch it off in the app first (the calibration plays the controllers itself).")
            return 2
        if not (args.check or args.check_first or args.no_check or args.off_ab or check_passed()):
            out("Stopped: no check passed in the last {:.0f} minutes. Run it first (--check, or --check-first to go on "
                "by itself), or --no-check to calibrate anyway.".format(CHECK_VALID / 60.0))
            return 3
        rig, kept = None, None                           # (what a stop leaves stored)

        def terminated(_signum, _frame):                 # (SIGTERM, the app's stop: the cleanup below runs as for Ctrl-C)
            raise KeyboardInterrupt
        try:
            before = signal.signal(signal.SIGTERM, terminated)
        except ValueError:                               # (not the main thread: no handler can be set)
            before = None
        try:
            rig = open_rig(found)
            for which in ('erm', 'hd'):
                reader = rig.imus.get(which)
                out("  {} sensor: {}".format(which, "not read" if reader is None else "open, fuzz {} set to 0".format(reader.fuzz or "none")))
            if not any(r is not None for r in rig.imus.values()):
                out("No motion sensor could be opened (see above): nothing can be measured.")
                return 2
            if args.off_method and rig.erm is not None:
                rig.erm.OFF_METHOD = args.off_method
                out("The pad's motors are switched off by: {}".format(args.off_method))
            if args.off_ab:
                off_ab(rig, out)
                return 0
            if args.check or args.check_first:
                out("Check before the calibration (gentle, about 20 s; nothing is stored):")
                items = check(rig, out, lambda: _sysfs_state(found))
                failed = [name for name, ok, _text in items if not ok]
                if failed:
                    out("Check FAILED ({}): no calibration until it passes.".format(', '.join(failed)))
                    return 3
                with open(CHECK_STAMP, 'w') as stamp:
                    stamp.write(time.strftime('%Y-%m-%d %H:%M:%S\n'))
                out("Check passed: a calibration may run for the next {:.0f} minutes.".format(CHECK_VALID / 60.0))
                if args.check and not args.interact:
                    return 0
            if args.interact or args.check_first:
                out("How the actuators act together (gentle; about three minutes):")
                acting = interact(rig, out, record=None if args.no_store else os.path.join(
                    os.path.dirname(LOG), time.strftime('interact-%Y%m%d-%H%M%S.npz')))
                if found.get('erm') and acting['sum'] and not args.no_store:
                    cal.store_interaction(found['erm']['key'], (found.get('hd') or {}).get('key'), acting)
                    out("Stored in {}".format(cal.path()))
                    kept = "the calibration was not stored; the interaction pass already was ({})".format(cal.path())
                if args.interact:
                    return 0
            results, pair, notes = run(rig, out)
        except Busy as e:
            out("Stopped: {}".format(e))
            return 2
        except KeyboardInterrupt:
            out("Stopped; {}.".format(kept or "nothing stored"))
            return 130
        except (OSError, RuntimeError) as e:
            out("Stopped: {}; {}.".format(e, kept or "nothing stored"))
            return 1
        finally:
            try:
                if rig is not None:
                    rig.close()                          # (motors silent, the sensors' fuzz put back)
                    rig.gate.close()
            finally:
                if before is not None:
                    signal.signal(signal.SIGTERM, before)
        report(results, pair, notes, out)
        if args.no_store:
            return 0
        keyed = {found[which]['key']: dict(item, name=found[which]['name']) for which, item in results.items()}
        data = cal.store(keyed, ((found['erm']['key'], found['hd']['key']), pair) if pair else None)
        for which in results:
            for line in data['devices'][found[which]['key']].get('wear') or ():
                out("Wear watch, {}: {}".format(found[which]['name'], line))
        out("Stored in {}".format(cal.path()))
    return 0
