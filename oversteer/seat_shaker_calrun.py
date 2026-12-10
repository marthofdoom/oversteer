"""Seat shaker calibration, the run: test signals through the shaker's own outputs, both controllers' motion sensors
read meanwhile, the result stored (seat_shaker_cal has the analysis and the file).

    scripts/seat-shaker-calibrate.py            (or the window's "Calibrate shaker (seated)")

SEATED by default (you sit still on the chair; `run(seated=True)`), with the chair EMPTY for --empty, and the seat shaker off (the run plays the controllers itself; the window's button stops the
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
4. With the phone (always, in a calibration): the Switch's low band at 0.9 over 40 to 340 Hz in sixth-octave steps, each actuator alone and both
   (the tones the phone would refuse are not played), the top of the ladder (1.0) per side at the ladder's frequencies, 178 and 260 Hz, and a
   pitch step of each ERM motor (PITCH_SEGMENTS, one MAX_ON of drive and as long a rest); all read on the phone's accelerometer afterwards.
About five minutes. Ctrl-C (or any error) silences everything on the way out.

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
from . import seat_shaker_engine
from . import seat_shaker_phone as phone_module

LOG = os.path.expanduser('~/.cache/seat-shaker-calibrate/latest.log')
MAX_ON = 1.5                     # s: nothing is driven longer than this in one go
REST_S = 3.0
ERM_ON, ERM_OFF, MEASURE_S = 1.0, 1.0, 0.5
ERM_COARSE = tuple(round(0.1 * i, 3) for i in range(1, 11))
ERM_FINE = 0.025
HD_ON, HD_OFF, HD_MEASURE_S = 0.5, 0.25, 0.3
HD_AMPS = (0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0)       # rising gently; a frequency's ladder ends at the first step that is not linear
HD_REPEATS, HD_REPEAT_AMP = 3, 0.2                # (before the sweep: an amplitude every ladder passes early)
HD_LOW = (41.0, 50.0, 63.0, 80.0, 100.0, 126.0, 160.0, 200.0, 250.0, 320.0)
HD_HIGH = (160.0, 320.0, 640.0)
# the phone's accelerometer beyond its Nyquist frequency: the Switch's low band at a fixed amplitude over the whole playable range, each actuator
# alone and both, fitted at the true frequency with the real sample times; a motor's spin frequency from it, and the time its pitch takes to settle after a step of its drive
SWEEP_AMP = 0.9                                   # the sweep's amplitude: the ladder's in-game level (under a measured limit where there is one)
SWEEP_GRID = tuple(40.0 * 2.0 ** (i / 6.0) for i in range(19)) + (340.0,)       # 40 .. 340 Hz in 1/6 octaves (the ladder's own frequencies are added)
SWEEP_NEAR = 1.03                                 # two frequencies this close are one tone
SWEEP_READ = (0.3, 0.1)                           # s into a tone the reading starts, and s before its end it stops
TOP_READ = (0.15, 0.05)                           # the same for a tone at the ladder's top (HD_ON long)
LIMIT_AT = (178.0, 260.0)                          # Hz added to the ladder's frequencies for the top check (the resonance, and one over Nyquist)
SWEEP_MODES = ('left', 'right', 'both')           # the Switch's actuators played alone and together (their phases are free-running: both is not their sum)
PITCH_STEPS = ((0.4, 1.0), (0.7, 1.0))            # (low, high) drive of the strong and the weak motor for the pitch step
PITCH_SEGMENTS = (0.4, 0.6, 0.5)                  # s low, high, low again: together MAX_ON (one run of drive), then as long a rest

# the check before a calibration (check): short and gentle
CHECK_STAMP = os.path.expanduser('~/.cache/seat-shaker-calibrate/check-passed')
CHECK_VALID = 600.0              # s a passed check lets a calibration start
CHECK_REST, CHECK_ON, CHECK_OFF, CHECK_MEASURE_S = 2.0, 0.7, 1.3, 0.3      # (the rest: a motor's spin-down and the seat's ringing take 0.6 s; silence is read from 0.9 s on)
# (motor, magnitude): up to what a drive plays (0.8), so that each motor has a step every sensor can measure (cal.SNR_MIN)
CHECK_ERM = ((0, 0.30), (0, 0.45), (0, 0.60), (0, 0.80), (1, 0.45), (1, 0.60), (1, 0.80))
CHECK_HD, CHECK_HD_AMP = (60.0, 120.0, 160.0, 250.0), 0.4            # (160 Hz: the actuators' resonance, where they show best)
CHECK_HD_UP = ((160.0, 0.7), (160.0, 0.9), (60.0, 0.9), (250.0, 0.9))     # and up to what a drive plays (under the measured limit where there is one)
CHECK_ERM_SEATED = ((0, 0.30), (0, 0.45), (0, 0.60), (0, 0.80), (1, 0.80), (1, 1.0))   # the seated check: the weak motor only from 0.75
LADDER_ERM = (0.45, 0.6, 0.8)                                        # --replay's ladder: each motor, as a drive plays it
LADDER_HD, LADDER_HD_AMPS = (160.0, 60.0, 320.0), (0.4, 0.7, 0.9)    # the resonance, one low, one high
REPLAY_S, REPLAY_LEAD = 120.0, 4.0  # s of a capture played back; s of standstill kept before the launch it starts at
REPLAY_OPEN = 8.0                 # s the shaker's process gets to open its outputs
REPLAY_EVENTS = 14                # events listed one by one (all of them are counted)
CHECK_GAP = 0.25                 # s without a sample from the LRA controller's sensor: its input reports stopped
INTERACT_ON, INTERACT_OFF, INTERACT_MEASURE_S = 0.9, 1.2, 0.6       # (long enough for a beat of 2 Hz to show)
INTERACT_STRONG, INTERACT_WEAK, INTERACT_LOW = 0.7, 0.8, 0.6        # magnitudes at in-game levels: each motor, and the strong one for the split
INTERACT_AMP, INTERACT_HALF = 0.9, 0.7                              # the Switch's amplitude (under the 1.0 cap), and for the split
SWEEP_HZ, SWEEP_AMP, SWEEP_S = (40.0, 60.0, 80.0, 100.0, 120.0, 160.0), 0.9, 0.5      # the LRA's sweep for where it is measurable
SWEEP_BELOW = 100.0              # Hz: the tone near the motor's speed is looked for under this
KICK_TARGETS = {'strong': (0.30, 0.45), 'weak': (0.6, 0.8)}         # per motor: where it starts slowly or not at all, and where the weak one starts
KICK_LEVELS, KICK_SECONDS = (1.0,), (0.06, 0.10, 0.15, 0.20)         # long enough to change a spin-up of 160-360 ms
KICK_ON, KICK_OFF, KICK_SETTLED_S = 1.3, 0.8, 0.3                   # s at the target (a kick of up to 0.2 s and this stay within MAX_ON; long enough for the plain motor to settle), of rest, and of the end the settled level is read from
KICK_FULL_S = 0.6                # s of full drive in the spin-up burst (the crossing time is read from its start)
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

EV_SYN, EV_REL, EV_ABS, EV_MSC = 0x00, 0x02, 0x03, 0x04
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


class MouseReader:
    """A mouse's event node read on a thread as a vibration sensor (a developer's aid: docs/dev/sensor-mouse.md): each
    report's counts with the kernel's own time of it on our clock. The node is NOT grabbed and nothing is written to
    it: the mouse stays the desktop's, this reads along. `fd`: an open read-only, non-blocking descriptor; closed
    here. `cpi`: its counts per inch; `said`: where that figure is from."""

    def __init__(self, fd, cpi=cal.MOUSE_CPI, said="assumed", clock=time.monotonic):
        self.fd, self.clock, self.cpi, self.said = fd, clock, float(cpi), said
        self._lock = threading.Lock()
        self._t, self._x, self._y = [], [], []
        self._stop, self.dropped = False, 0
        self.kernel_clock = False
        if clock is time.monotonic:
            try:
                fcntl.ioctl(fd, EVIOCSCLOCKID, struct.pack('i', CLOCK_MONOTONIC))
                self.kernel_clock = True
                while select.select([fd], [], [], 0)[0] and os.read(fd, EVENT.size * 64):
                    pass                                 # (the clock's change leaves a SYN_DROPPED: read away)
            except (OSError, ValueError):
                pass
        self.began = clock()
        self._thread = threading.Thread(target=self._run, name='seat-shaker-mouse', daemon=True)
        self._thread.start()

    def _run(self):
        dx = dy = 0
        lost = False                                     # after a SYN_DROPPED the report in progress is not kept
        while not self._stop:
            try:
                if not select.select([self.fd], [], [], 0.2)[0]:
                    continue
                data = os.read(self.fd, EVENT.size * 256)
            except (OSError, ValueError):
                break
            now = self.clock()
            rows = []
            for sec, usec, kind, code, value in EVENT.iter_unpack(data[:len(data) - len(data) % EVENT.size]):
                if kind == EV_SYN and code == SYN_DROPPED:
                    self.dropped += 1
                    lost, dx, dy = True, 0, 0
                elif kind == EV_REL and code == 0 and not lost:
                    dx += value
                elif kind == EV_REL and code == 1 and not lost:
                    dy += value
                elif kind == EV_SYN and code == SYN_REPORT:
                    if (dx or dy) and not lost:
                        rows.append((sec + usec * 1e-6 if self.kernel_clock else now, dx, dy))
                    dx = dy = 0
                    lost = False
            with self._lock:
                for t, x, y in rows:
                    self._t.append(t)
                    self._x.append(x)
                    self._y.append(y)

    def stream(self):
        with self._lock:
            return cal.mouse_stream(list(self._t), list(self._x), list(self._y), self.cpi, self.began, self.clock())

    def raw(self):
        """(times, x counts, y counts) of every report so far, as read."""
        with self._lock:
            return list(self._t), list(self._x), list(self._y)

    def close(self):
        self._stop = True
        self._thread.join(1.0)
        try:
            os.close(self.fd)
        except OSError:
            pass


BTN_MISC, BTN_LEFT = 0x100, 0x110
# Razer mice whose resolution can be asked for: product -> the transaction id its "get DPI" takes (openrazer's
# razermouse_driver.c, razer_attr_read_dpi: the Abyssus Essential is with the 0xFF models, razer_chroma_misc_get_dpi_xy)
RAZER_VENDOR, RAZER_DPI = 0x1532, {0x006b: 0xFF}
RAZER_LEN, RAZER_GET, RAZER_OK, RAZER_BUSY = 90, 0x80, 0x02, 0x01


def _sys_bits(path):
    """A sysfs capability bitmask (hex words of a long each, the highest first) as one number; 0 where unreadable."""
    try:
        with open(path) as f:
            words = f.read().split()
        value = 0
        for word in words:
            value = value << (8 * struct.calcsize('l')) | int(word, 16)
        return value
    except (OSError, ValueError):
        return 0


def find_mouse(spec, sysroot='/sys', devroot='/dev'):
    """The mouse `spec` ('vvvv:pppp') names, from sysfs (nothing is opened): {'name', 'event', 'hidraw', 'ids'} of
    its plain-mouse input device (relative X and Y, a left button, no keyboard key, no absolute axis: never a
    combined device's keyboard interface) and that interface's raw node, or None. ValueError where `spec` is no id."""
    try:
        vendor, product = (int(part, 16) for part in spec.split(':'))
    except (AttributeError, ValueError):
        raise ValueError("--mouse takes vendor:product in hex, as in 1532:006b")
    root = os.path.join(sysroot, 'class', 'input')
    for node in sorted(os.listdir(root) if os.path.isdir(root) else ()):
        if not node.startswith('event') or not node[5:].isdigit():
            continue
        folder = os.path.dirname(os.path.realpath(os.path.join(root, node)))
        try:
            with open(os.path.join(folder, 'id', 'vendor')) as f:
                v = int(f.read().strip(), 16)
            with open(os.path.join(folder, 'id', 'product')) as f:
                q = int(f.read().strip(), 16)
            with open(os.path.join(folder, 'name')) as f:
                name = f.read().strip()
        except (OSError, ValueError):
            continue
        key = _sys_bits(os.path.join(folder, 'capabilities', 'key'))
        if (v, q) != (vendor, product) or _sys_bits(os.path.join(folder, 'capabilities', 'rel')) & 3 != 3 \
                or not key >> BTN_LEFT & 1 or key & ((1 << BTN_MISC) - 2) or _sys_bits(os.path.join(folder, 'capabilities', 'abs')):
            continue
        base = os.path.dirname(os.path.dirname(folder))             # (the HID device: .../<it>/input/inputN)
        raws = sorted(n for n in (os.listdir(os.path.join(base, 'hidraw')) if os.path.isdir(os.path.join(base, 'hidraw')) else ())
                      if n.startswith('hidraw'))
        return {'name': name, 'event': os.path.join(devroot, 'input', node), 'ids': (vendor, product),
                'hidraw': os.path.join(devroot, raws[0]) if len(raws) == 1 else None}
    return None


def razer_report(transaction, command_class, command_id, size, arguments=b''):
    """A Razer report to send (RAZER_LEN bytes: status, transaction id, two of remaining packets, protocol, size,
    class, id, 80 arguments, the xor of bytes 2..87, 0). Only a query: an id without the protocol's "get" bit is
    refused, so nothing on the mouse is ever set from here."""
    if not command_id & RAZER_GET:
        raise ValueError("only a query is ever sent to the mouse")
    body = bytes((0, transaction, 0, 0, 0, size, command_class, command_id)) + bytes(arguments).ljust(80, b'\0')[:80]
    crc = 0
    for value in body[2:]:
        crc ^= value
    return body + bytes((crc, 0))


def razer_dpi(fd, product, sleep=time.sleep, ioctl=fcntl.ioctl):
    """(x, y) counts per inch a Razer mouse is set to, asked through its raw HID node `fd`: one "get DPI" (class
    0x04, id 0x85, the setting in use) sent as feature report 0 and read back (HIDIOCSFEATURE, HIDIOCGFEATURE). OSError
    where the mouse does not answer it."""
    request = razer_report(RAZER_DPI[product], 0x04, 0x85, 0x07)
    feature = lambda number: 3 << 30 | (RAZER_LEN + 1) << 16 | ord('H') << 8 | number      # (_IOC(read | write, 'H', number, length))
    answer = b''
    for attempt in range(3):
        ioctl(fd, feature(6), b'\0' + request)
        sleep(0.02 * (attempt + 1))
        answer = bytes(ioctl(fd, feature(7), bytes(RAZER_LEN + 1)))[1:]
        if len(answer) >= RAZER_LEN and answer[0] == RAZER_OK and answer[6:8] == request[6:8]:
            x, y = answer[9] << 8 | answer[10], answer[11] << 8 | answer[12]
            if not 50 <= x <= 50000:
                break
            return x, y
        if not answer or answer[0] != RAZER_BUSY:
            break
    raise OSError("the mouse did not answer the query (status {})".format(answer[0] if answer else 'none'))


def open_mouse(target, cpi=None, out=print):
    """A MouseReader on `target` (find_mouse), its node opened directly and read-only (the access is the developer's
    own: scripts/dev-sensor-mouse.sh). Its counts per inch: `cpi` where given, else asked of the mouse (a Razer of
    RAZER_DPI), else MOUSE_CPI, assumed. None, with the reason said, where the node cannot be opened."""
    try:
        fd = os.open(target['event'], os.O_RDONLY | os.O_NONBLOCK | os.O_CLOEXEC)
    except OSError as e:
        out("  mouse sensor: {} cannot be opened ({}); run scripts/dev-sensor-mouse.sh {:04x}:{:04x} once as root".format(
            target['event'], e.strerror or e, *target['ids']))
        return None
    asked = None
    vendor, product = target['ids']
    if vendor == RAZER_VENDOR and product in RAZER_DPI and target.get('hidraw'):
        try:
            raw = os.open(target['hidraw'], os.O_RDONLY | os.O_CLOEXEC)      # (a raw HID node's requests do not need it writable)
            try:
                asked = razer_dpi(raw, product)
            finally:
                os.close(raw)
        except OSError as e:
            out("  mouse sensor: its resolution could not be asked for ({})".format(e.strerror or e))
    if cpi:
        said = "given (--mouse-cpi)" + ("; the mouse itself says {} x {}".format(*asked) if asked else "")
    elif asked:
        cpi, said = asked[0], "asked of the mouse ({} x {})".format(*asked)
    else:
        cpi, said = cal.MOUSE_CPI, "ASSUMED: the mouse was not asked and no --mouse-cpi was given"
    reader = MouseReader(fd, cpi, said)
    out("  mouse sensor: {} ({}), read along and not grabbed, {:.0f} counts per inch ({}): one count is {:.1f} um; timed by {}".format(
        target['name'], target['event'], reader.cpi, said, cal.INCH / reader.cpi * 1e6,
        "the kernel's event time" if reader.kernel_clock else "its reading"))
    return reader


class Rig:
    """The real controllers: `erm` a PadOutput or None, `hd` an HdOutput or None, `imus` {'erm': ImuReader or None,
    'hd': ...}. What `run` needs of it: has(), hold(), stream(), silence()."""

    def __init__(self, erm=None, hd=None, imus=None, clock=time.monotonic, mouse=None):
        self.erm, self.hd, self.imus, self.clock = erm, hd, dict(imus or {}), clock
        self.mouse = mouse                               # a MouseReader or None (a developer's third sensor)
        self.hd_cap = None                               # (Hz, amplitude) -> the amplitude under this controller's measured limit
        self.phone = None                                # a seat_shaker_phone.Phone or None (a developer's extra sensor)
        self.weak_min = 0.0                              # a seated run sets WEAK_MIN: the pad's weak motor is then never driven between 0 and it (hold and play refuse)
        self.drive_log = []                              # [(start, end, 'erm' | 'lra')] of everything driven, on `clock`: the phone is aligned to it (seat_shaker_phone.align_schedule)
        self.models = {}                                 # {'erm' | 'hd': 'vvvv:pppp'} of each sensor's controller (cal.IMU_PHONE's keys)

    def has(self, which):
        return (self.erm if which == 'erm' else self.hd) is not None

    def stream(self, which):
        reader = self.mouse if which == 'mouse' else self.imus.get(which)
        return reader.stream() if reader is not None else None

    def release_outputs(self):
        """Silence and close the outputs, keeping the sensors: the shaker's own process plays them next (--replay)."""
        self.silence()
        if self.erm is not None:
            self.erm.close()
        if self.hd is not None:
            self.hd.close(wait=True)
        self.erm = self.hd = None

    def hold(self, seconds, strong=0.0, weak=0.0, side=None, pair=None):
        """Drive for `seconds`: the ERM motors at (strong, weak), the Switch's actuators at `side` ((low Hz, amplitude,
        high Hz, amplitude) or None: silent), or `pair` (left's side, right's side: each actuator on its own, the free-running
        phases of the two making 'both' something other than their sum). Returns when it started."""
        if (strong or weak or side or pair) and seconds > MAX_ON:
            raise ValueError("a test signal longer than MAX_ON")
        self._weak_ok(weak)
        start = self.clock()
        if strong or weak or side or pair:
            self.drive_log.append((start, start + seconds, 'erm' if strong or weak else 'lra'))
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
                self.hd.set(*(pair or (side, side)), now)
            time.sleep(min(0.004, end - now))

    def play(self, index, drive, dt):
        """One ERM motor (0 strong, 1 weak) driven by the requests `drive` (0..1), one per `dt` s, the other off; at most MAX_ON in all.
        Returns when it started. (A rhythm: seat_shaker_erm.plan.)"""
        if len(drive) * dt > MAX_ON + 1e-9:
            raise ValueError("a test signal longer than MAX_ON")
        if index == 1:
            for u in drive:
                self._weak_ok(u)
        start = self.clock()
        self.drive_log.append((start, start + len(drive) * dt, 'erm'))
        for k, u in enumerate(drive):
            due = start + k * dt
            while True:
                now = self.clock()
                if now >= due:
                    break
                time.sleep(min(0.002, due - now))
            if now - start >= MAX_ON:                    # (a late pass: the clock, not the count, bounds the drive)
                break
            if self.erm is not None:
                self.erm.set(*((u, 0.0) if index == 0 else (0.0, u)), now)
        return start

    def _weak_ok(self, weak):
        if weak and weak < self.weak_min - 1e-9:
            raise ValueError("the weak motor is never driven between 0 and {}".format(self.weak_min))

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
        for reader in list(self.imus.values()) + [self.mouse]:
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


def _snr(value, floor):
    """' SNR 12' for a line of the log: a reading over its sensor's noise; with what it means where it is under
    cal.SNR_MIN."""
    ratio = cal.snr(value, floor)
    if ratio is None:
        return ''
    return ' SNR {:.0f}'.format(ratio) if ratio >= cal.SNR_MIN else ' SNR {:.1f}: not measurable at this level'.format(ratio)


def _mouse_floor(rig, t0, t1):
    """The displacement (m RMS) a mouse's reading has to be measured against: what it did at rest from t0 to t1, and
    never under what one count's rounding is (a count / sqrt 12). None without a mouse."""
    stream = rig.stream('mouse')
    if stream is None:
        return None
    rest = cal.rms(stream.cut(t0, t1)) or 0.0
    return max(rest, cal.INCH / rig.mouse.cpi / math.sqrt(12.0)) if getattr(rig, 'mouse', None) is not None else max(rest, 1e-9)


def _mouse_step(rig, t0, t1, hz, floor):
    """What the mouse saw from t0 to t1: (text for the log, its SNR or None, cal.mouse_figures). `hz`: the frequency
    played (or the motor's, resolved by the motion sensors), whose sine is fitted to the counts; None: the whole
    displacement only. The SNR is the displacement (the sine's where there is one) over `floor` (_mouse_floor)."""
    stream = rig.stream('mouse')
    if stream is None:
        return None, None, None
    figures = cal.mouse_figures(stream.cut(t0, t1), hz)
    value = figures['tone_um'] if figures['tone_um'] is not None else figures['um']
    ratio = cal.snr(None if value is None else value * 1e-6, floor)
    text = "mouse {} counts/s, {} um RMS".format(_f(figures['counts'], 0), _f(figures['um'], 1))
    if hz and figures['tone_um'] is not None:
        text += ", at {:.0f} Hz {} um = {} mg".format(hz, _f(figures['tone_um'], 2), _mg(figures['accel']))
    return text + _snr(None if value is None else value * 1e-6, floor), ratio, figures


def _attenuation(rig, curve, label, hz, window, readings, figures, mouse_ratio, out=None):
    """One tone step's contribution to each sensor's attenuation curve against the mouse (cal.attenuation): where
    the mouse's fitted sine and the sensor's are both measurable. `readings`: {sensor: (its sine, its noise)}.
    Appended to `curve` as (Hz, sensor, ratio); one line in the log."""
    if curve is None or not figures or not hz or figures.get('accel') is None or mouse_ratio is None or mouse_ratio < cal.SNR_MIN:
        return
    said = []
    for w, (v, f) in sorted(readings.items()):
        if not cal.measurable(v, f):
            continue
        ratio = cal.attenuation(hz, v, figures['accel'])
        if ratio is not None:
            curve.append((hz, w, ratio))
            said.append("{} reads {:.2f} of it".format(w, ratio))
    if said and out is not None:
        out("    attenuation at {:.0f} Hz (against the mouse): {}".format(hz, ', '.join(said)))


def _attenuation_table(curve, out):
    """The curve of each sensor against frequency (what the mouse is for), from the steps `_attenuation` kept."""
    table = cal.attenuation_curve(curve)
    if not table:
        out("Attenuation against the mouse: no tone was measurable on both a sensor and the mouse (SNR {:.0f}).".format(cal.SNR_MIN))
        return table
    out("Attenuation against the mouse (sensor's sine / mouse's acceleration; 1.0 = read as it is), per frequency:")
    for sensor, rows in sorted(table.items()):
        out("  {}: {}".format(sensor, '; '.join("{:.0f} Hz {:.2f} (n={})".format(hz, r, n) for hz, r, n in rows)))
    return table


def _erm_step(rig, index, magnitude, noise, rates, out):
    levels = (magnitude, 0.0) if index == 0 else (0.0, magnitude)
    t_on = rig.hold(ERM_ON, *levels)
    t_off = rig.hold(ERM_OFF)
    window = (t_off - MEASURE_S, t_off)
    own, far = rig.stream('erm'), rig.stream('hd')
    step = {'m': magnitude, 'own': None, 'own_g': None, 'far': None, 'hz': None, 'sure': False, 'window': [round(w, 3) for w in window]}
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
    if timed is not None and settled and floor and cal.measurable(settled, floor['a']):      # (timed and resolved only as a number)
        step['hz'], step['sure'] = cal.resolve_hz(lines)
        net = cal.above(settled, floor['a'])
        rise, fall = cal.envelope_times(timed, t_on, t_off, net, floor['a'])
        step['rise'] = {str(k): v for k, v in rise.items()}
        step['fall'] = fall
        step['clunk'] = cal.envelope_at(timed, t_on, cal.clunk_window()[0], net, floor['a'])
    out("  {} {:.3f}: own {}{} far {}{} m/s2, gyro {} deg/s, {} Hz{}, rise 63 % {} s, fall {} s".format(
        cal.MOTORS[index], magnitude, _f(step['own']), _snr(step['own'], (noise.get('erm') or {}).get('a')),
        _f(step['far']), _snr(step['far'], (noise.get('hd') or {}).get('a')), _f(step['own_g']), _f(step['hz'], 1),
        '' if step['sure'] or step['hz'] is None else ' (one sensor: may be folded)',
        _f((step.get('rise') or {}).get('0.63')), _f(step.get('fall'))))
    return step


def _f(value, digits=3):
    return '-' if value is None else '{:.{}f}'.format(value, digits)


def _erm_motor(rig, index, noise, rates, out):
    """One motor's sweep; its entry (seat_shaker_cal.erm_motor) with 'clunk_share', 'rise_63' and 'fall_37' at its start; with the
    phone's accelerometer each step's spin frequency is its own and a pitch step is played (_pitch_step; read after the run in run())."""
    own_noise = {'own': noise.get('erm'), 'far': noise.get('hd')}
    # (seated, the pad's weak motor is never driven under SEATED_WEAK_MIN: its ladder is SEATED_WEAK, with no fine steps; the strong motor's fine steps
    # are played under SEATED_FINE_AT where the controllers' own sensors, damped by the body, see no first step)
    seated = bool(getattr(rig, 'weak_min', 0.0))
    steps = [_erm_step(rig, index, m, noise, rates, out) for m in (SEATED_WEAK if seated and index == 1 else ERM_COARSE)]
    coarse = cal.erm_motor(steps, own_noise)
    # fine steps under the first step that is felt (FEEL_MG at the seat; the first that shows where none is): the
    # start lies between two of them
    first = coarse['reached'] if coarse['reached'] is not None else coarse['turns']
    if seated and index == 0 and first is None:
        # (the previous seated calibration's start for this motor, where there is one, else SEATED_FINE_AT: the fine steps bracket where it starts)
        known = (getattr(rig, 'seated_start', None) or {}).get(index)
        first = min(max(math.ceil(known * 10.0 - 1e-9) / 10.0, 0.2), 1.0) if known else SEATED_FINE_AT
    if first is not None and not (seated and index == 1):
        fine, m = [], round(first - 0.1 + ERM_FINE, 3)
        while m < first - 1e-9:
            if m > 0.0:
                fine.append(m)
            m = round(m + ERM_FINE, 3)
        steps += [_erm_step(rig, index, m, noise, rates, out) for m in fine]
    again = _erm_step(rig, index, 1.0, noise, rates, out) if first is not None or seated else None
    which = 'own' if own_noise['own'] else 'far'
    repeat = [s[which] for s in steps if s['m'] == 1.0] + ([again[which]] if again else [])
    motor = cal.erm_motor(steps, own_noise, repeat=[r for r in repeat if r])
    if getattr(rig, 'erm_inputs', None) is None:
        rig.erm_inputs = {}
    rig.erm_inputs[index] = (list(steps), own_noise, [r for r in repeat if r])        # (to be read again with the phone's levels: _live_phone)
    at_start = next((s for s in motor['steps'] if motor['start'] is not None and s['m'] >= motor['start'] - 1e-9), {})
    motor.update(clunk_share=at_start.get('clunk'), rise_63=(at_start.get('rise') or {}).get('0.63'),
                 fall_37=at_start.get('fall'))
    if getattr(rig, 'phone', None) is not None:
        _pitch_step(rig, index, out)
    return motor


def _pitch_step(rig, index, out):
    """Plays a motor's pitch step: PITCH_STEPS' low drive, then high, then low again (PITCH_SEGMENTS s each, together one MAX_ON of drive), then a rest as
    long as it ran (the duty its makers' life tests run at); the times are kept in rig.pitch_steps[index] for the phone's record (_pitch_results).
    The motors are silenced where anything raises."""
    low, high = PITCH_STEPS[index]
    low = max(low, getattr(rig, 'weak_min', 0.0)) if index == 1 else low        # (seated: the weak motor never under SEATED_WEAK_MIN)
    drive = lambda m: {'strong': m, 'weak': 0.0} if index == 0 else {'strong': 0.0, 'weak': m}
    try:
        starts = [rig.hold(seconds, **drive(m)) for seconds, m in zip(PITCH_SEGMENTS, (low, high, low))]
        rig.hold(sum(PITCH_SEGMENTS))
    finally:
        _silence(rig)
    if getattr(rig, 'pitch_steps', None) is None:
        rig.pitch_steps = {}
    rig.pitch_steps[index] = {'starts': starts, 'end': starts[-1] + PITCH_SEGMENTS[-1], 'drive': (low, high)}
    out("  {} pitch step {:.2f} -> {:.2f} -> {:.2f} played".format(cal.MOTORS[index], low, high, low))


def _silence(rig):
    """The outputs silent (a rig without the method, a test's, has nothing to silence)."""
    stop = getattr(rig, 'silence', None)
    if stop is not None:
        stop()


def _pitch_results(rig, phone, out):
    """{motor index: {'pitch_settle': {'up', 'down'} (s to within cal.PITCH_BAND of the final pitch, None where not seen), 'pitch_settle_s': the larger of
    the two or None}} from the phone's record of the pitch steps, in windows of cal.PITCH_WINDOW_S (0.25 s: the 27 Hz of the strong motor needs it, and
    blurs the time by about that much). Validated on synthetic motors only: the figure is trusted after a hardware run."""
    done = {}
    for index, step in sorted((getattr(rig, 'pitch_steps', None) or {}).items()):
        track = cal.pitch_track(phone['stream'], step['starts'][0], step['end'])
        settle = {'up': cal.pitch_settle(track, step['starts'][1], step['starts'][2]), 'down': cal.pitch_settle(track, step['starts'][2])}
        seen = [v for v in settle.values() if v is not None]
        done[index] = {'pitch_settle': settle, 'pitch_settle_s': max(seen) if seen else None}
        out("  {} pitch step {:.2f} -> {:.2f} -> {:.2f}: {} Hz at the start, settles in {} s going up, {} s coming down ({} frames)".format(
            cal.MOTORS[index], step['drive'][0], step['drive'][1], step['drive'][0], _f(track[0][1] if track else None, 1), _f(settle['up'], 2),
            _f(settle['down'], 2), len(track)))
    return done


def _hd_band(rig, band, frequencies, rest, noise, rates, spread, out):
    """[(Hz played, seat_shaker_cal.hd_point, the ladder, the amplitude the response stopped being linear from or
    None)] of one band. Each frequency's amplitude goes up step by step and stops at the first step whose response
    is no longer linear (seat_shaker_cal.hd_onset, on the Switch's own sensor where it is read): nothing is played
    over it."""
    from .seat_shaker_hd import RESONANCE
    models = getattr(rig, 'models', None) or {}
    scales = {w: cal.scale_of(n) for w, n in noise.items()}
    rows, done = [], set()
    for wanted in frequencies:
        hz = played_hz(cal.clear_frequency(played_hz(wanted, band), list(rates.values())), band)
        if hz in done:
            continue
        done.add(hz)
        # (the noise a step's fit must clear: from pieces of the rest as long as a step's window)
        floor = {which: cal.tone_noise(stream, hz, HD_MEASURE_S) for which, stream in rest.items()}
        judge = 'hd' if 'hd' in rest else 'erm'
        # (where the phone table covers the sensors: linearity is judged on the one that under-reads least, whose level
        # is the nearest the phone's; the Switch's own sensor at 160 Hz said 'not linear from 0.90' where the phone saw it linear to 0.9)
        factors = {w: cal.phone_factor(models.get(w), hz) for w in rest}
        known = {w: f for w, f in factors.items() if f}
        if len(known) == len(rest) and known:
            judge = min(known, key=lambda w: abs(math.log(known[w])))
        ladder, whole, onset = [], [], None
        def step(amp):
            side = (hz, amp, RESONANCE[1], 0.0) if band == 'low' else (RESONANCE[0], 0.0, hz, amp)
            rig.hold(HD_ON, side=side)
            t_off = rig.hold(HD_OFF)
            views = _views(rig, t_off - HD_MEASURE_S, t_off, lambda cut: cal.tone(cut, hz))
            if getattr(rig, 'hd_steps', None) is None:
                rig.hd_steps = []
            rig.hd_steps.append({'band': band, 'hz': hz, 'amp': amp, 'window': (t_off - HD_MEASURE_S, t_off), 'views': views})
            return views, _views(rig, t_off - HD_MEASURE_S, t_off, cal.rms).get(judge)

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
        point = cal.anchor_point(cal.hd_point(ladder[:-1] if onset is not None else ladder, floor), hz, models, scales)
        out("  {} band {:.0f} Hz: response per unit {}{}  measurable from {}  top step {}  {}".format(
            band, hz, ' '.join('{} {}'.format(s, _f(g, 4)) for s, g in sorted(point['gain'].items())),
            '' if not point['true'] else " (at the seat, phone-true: {} mg per unit; linearity judged on {})".format(
                ' '.join('{} {:.0f}'.format(s, g / cal.G * 1000.0) for s, g in sorted(point['true'].items())), judge),
            _f(point['seen_from'], 2),
            ' '.join('{}{}'.format(s, _snr(ladder[-1][1].get(s), floor.get(s)) or ' -') for s in sorted(point['gain'])),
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


def _phone_rate(rig):
    """The phone's accelerometer rate as it records now, or None (Phone.measured_rate)."""
    ask = getattr(getattr(rig, 'phone', None), 'measured_rate', None)
    try:
        return ask() if ask is not None else None
    except Exception:
        return None


def _sweep_frequencies(rate=None):
    """The Switch's low band frequencies the sweep plays, played_hz, rising: SWEEP_GRID, HD_LOW and LIMIT_AT, those within SWEEP_NEAR of the one before left
    out, and (with the phone's measured `rate`) those it would refuse (phone_module.tone_line: near half the rate or the rate), which are not played."""
    out = []
    for hz in sorted({played_hz(h, 'low') for h in SWEEP_GRID + HD_LOW + LIMIT_AT}):
        if (not out or hz > out[-1] * SWEEP_NEAR) and not (rate and phone_module.tone_line(hz, rate)[1]):
            out.append(hz)
    return out


def _sweep_amp(limits, hz):
    """SWEEP_AMP, or the limit of the nearest frequency of the ladder's `limits` ([[Hz, limit or None, onset]]) where that is lower."""
    near = min(((abs(math.log(hz / f)), a) for f, a, _o in limits or ()), key=lambda row: row[0], default=None)
    return SWEEP_AMP if near is None or near[1] is None else min(SWEEP_AMP, near[1])


def _tone_sweep(rig, limits, out, rate=None):
    """The Switch's low band at a fixed amplitude (SWEEP_AMP, under the ladder's limit near that frequency) at every _sweep_frequencies(rate), each of
    SWEEP_MODES (left alone, right alone, both), one tone of MAX_ON each with HD_OFF between. Then the top of the ladder per side: one tone of HD_ON at
    AMP_CEILING at the ladder's frequencies and LIMIT_AT (is 0.9 to 1.0 linear on this unit?), except where the sweep's own amplitude is held under a
    ladder limit (`limits` [[Hz, limit, onset]]: _sweep_amp, the nearest ladder frequency, the ladder plays cleared ones). Returns [{'hz', 'mode', 'amp', 'window' (the part of the tone that is read: SWEEP_READ, TOP_READ), 'top'}]; the
    phone reads them after the run. The outputs are silenced where anything raises."""
    from .seat_shaker_hd import AMP_CEILING, RESONANCE
    sweep = []
    freqs = _sweep_frequencies(rate)

    def play(hz, amp, mode, seconds, read, **extra):
        side = (hz, amp, RESONANCE[1], 0.0)
        t_on = rig.hold(seconds, pair=(side if mode != 'right' else None, side if mode != 'left' else None))
        rig.hold(HD_OFF)
        sweep.append(dict({'hz': hz, 'mode': mode, 'amp': amp, 'window': (t_on + read[0], t_on + seconds - read[1])}, **extra))
    try:
        for hz in freqs:
            for mode in SWEEP_MODES:
                play(hz, round(_sweep_amp(limits, hz), 3), mode, MAX_ON, SWEEP_READ)
        wanted = [hz for hz in freqs if any(max(hz, h) / min(hz, h) < 1.04 for h in tuple(played_hz(x, 'low') for x in HD_LOW) + LIMIT_AT)
                  and _sweep_amp(limits, hz) >= SWEEP_AMP]           # (where the sweep's own tone is already held under a limit, the top is no question)
        for hz in wanted:
            for mode in SWEEP_MODES:
                play(hz, AMP_CEILING, mode, HD_ON, TOP_READ, top=True)
    finally:
        _silence(rig)
    out("  sweep: {} tones played ({} frequencies x {}, and {} at the top, {:.2f}), read on the phone".format(
        len(sweep), len(freqs), len(SWEEP_MODES), len(wanted) * len(SWEEP_MODES), AMP_CEILING))
    return sweep


def _read_tone(item, phone):
    """(mg RMS or None, SNR or None, why not: 'nyquist' or 'noise' or None) of a sweep tone on the phone: the fit at its true frequency."""
    hz, window = item['hz'], item['window']
    if item.get('noisy'):                                # (the seated pass: the rests around it were louder than the chair's: sit still)
        return None, None, 'sitting'
    if phone_module.tone_line(hz, phone['rate'])[1]:
        return None, None, 'nyquist'
    fitted = cal.tone(phone['stream'].cut(*window), hz, search=cal.SWEEP_SEARCH, tries=cal.SWEEP_TRIES)
    floor = cal.tone_noise(phone['rest'], hz, window[1] - window[0], search=cal.SWEEP_SEARCH, tries=cal.SWEEP_TRIES)
    ratio = cal.snr(fitted, floor)
    if fitted is not None and cal.measurable(fitted, floor):
        return fitted / cal.G * 1000.0, ratio, None
    return None, ratio, 'noise'


def _encoded(amplitude):
    """The amplitude the controller really plays for `amplitude` (its nearest step, never over AMP_CEILING)."""
    from .seat_shaker_hd import amp_step, amp_step_amplitude
    return amp_step_amplitude(amp_step(amplitude))


def _sweep_limits(sweep, mode, phone, out):
    """[[Hz, amplitude limit or None, the amplitude the response stopped being linear from or None, [mg at SWEEP_AMP, mg at AMP_CEILING] or None]] of one
    way of playing: the response at AMP_CEILING against SWEEP_AMP's, on the line through 0: under it by more than cal.NONLINEAR, the onset is
    AMP_CEILING and the limit LIMIT_MARGIN x that (seat_shaker_hd); None where either tone is not read."""
    from .seat_shaker_hd import AMP_CEILING, LIMIT_MARGIN
    top = {i['hz']: i for i in sweep if i['mode'] == mode and i.get('top')}
    base = {i['hz']: i for i in sweep if i['mode'] == mode and not i.get('top')}
    table = []
    for hz in sorted(top):
        low, high = _read_tone(base[hz], phone)[0] if hz in base else None, _read_tone(top[hz], phone)[0]
        if not low or not high:
            table.append([hz, None, None, None])
            continue
        expected = _encoded(AMP_CEILING) / _encoded(base[hz]['amp'])           # (the controller plays steps: 1.0 is 0.981)
        onset = AMP_CEILING if high < (1.0 - cal.NONLINEAR) * low * expected else None
        table.append([hz, None if onset is None else round(LIMIT_MARGIN * onset, 3), onset, [round(low, 1), round(high, 1)]])
        out("  limit {} {:.0f} Hz: {:.0f} mg at {:.2f}, {:.0f} mg at {:.2f}: {}".format(
            mode, hz, low, base[hz]['amp'], high, AMP_CEILING, "linear to the top" if onset is None else "NOT linear from {:.2f}".format(onset)))
    return table


def _sweep_side(items, mode, phone, out):
    """One way of playing (`mode`)'s part of the sweep read on the phone's accelerometer: each tone fitted at its true frequency (x0.97 .. 1.03: the
    Switch plays about 1.4 % low) with the real sample times, so a tone over half the phone's rate reads as well as one under it; refused near half the rate and
    near the rate (phone_module.tone_line, 'nyquist') and under cal.SNR_MIN x the phone's fit at that frequency at rest ('unseen'). {'amp', 'table' [[Hz, mg at
    amp, source]], 'rows' [Hz, amp, mg, SNR, why not], 'floors' (cal.acc_floors), 'unfeelable' [Hz]}."""
    rate = phone['rate']
    points, rows = [], []
    for item in items:
        hz = item['hz']
        acc, ratio, why = _read_tone(item, phone)
        points.append({'hz': hz, 'amp': item['amp'], 'acc': acc, 'why': why})
        rows.append([hz, item['amp'], acc, ratio, why])
    table = cal.acc_table(points, SWEEP_AMP, rate)
    floors = cal.acc_floors(table, SWEEP_AMP, rate / 2.0)
    for (hz, mg, source), row in zip(table, rows):
        out("  response {} {:.0f} Hz at {:.2f}: {} mg [{}]; SNR {}{}".format(
            mode, hz, SWEEP_AMP, '-' if mg is None else '{:.0f}'.format(mg), source, _f(row[3], 1), '' if not row[4] else ' ({})'.format(row[4])))
    unfeel = [hz for hz, _a, flags in floors if 'unfeelable' in flags]
    if unfeel:
        out("Not felt even at the floor limit, {} (under {:.0f} mg at amplitude {}): {}".format(
            mode, cal.ss.FEEL_MG, SWEEP_AMP, ', '.join('{:.0f} Hz'.format(h) for h in unfeel)))
    return {'amp': SWEEP_AMP, 'table': table, 'rows': rows, 'floors': floors, 'unfeelable': unfeel}


def _sweep_results(sweep, phone, out):
    """_sweep_side per mode: {'sides': {mode: that}, 'limit_hz' (half the phone's rate), and the keys of 'both' ('amp', 'table', 'rows', 'floors',
    'unfeelable': what the shaker plays, and what the readers of the earlier keys expect)} or None."""
    if not sweep or phone is None or not phone.get('rate'):
        return None
    main = [i for i in sweep if not i.get('top')]
    sides = {mode: _sweep_side([i for i in main if i['mode'] == mode], mode, phone, out) for mode in SWEEP_MODES if any(i['mode'] == mode for i in main)}
    for mode, side in sides.items():
        side['limits'] = _sweep_limits(sweep, mode, phone, out)
    if 'both' not in sides:
        return None
    return dict(sides['both'], sides=sides, limit_hz=phone['rate'] / 2.0)


def _merge_floors(table, sweep_floors, limit):
    """The low band's floors ([[Hz, floor, flags]]) with the sweep's (cal.acc_floors) over `limit`: the controller's own ones there go where a
    sweep one is within SWEEP_NEAR of them."""
    keep = [row for row in table if row[0] < limit or not any(max(row[0], m[0]) / min(row[0], m[0]) < SWEEP_NEAR for m in sweep_floors)]
    return sorted(keep + sweep_floors, key=lambda row: row[0])


TICK_HZ = (99.0, 160.0)                                  # Hz of the single pulses (the LRA's low band)
TICK_FRAMES = (1, 2, 3)                                  # lengths in HD frames (the relay's PERIOD each: 20, 40, 60 ms)
TICK_AMP = 0.9
TICK_REPEATS = 3
TICK_REST = 0.7                                          # s of silence either side of a pulse
TICK_WINDOW = (0.05, 0.4)                                # s before the pulse starts and after it ends that the phone's peak and energy are read over


def _ticks(rig, out):
    """The Switch's single pulses, for the phone (a later clunk design: an LRA one-frame tick for the onset): each of TICK_HZ at
    TICK_AMP for 1, 2 and 3 HD frames, TICK_REPEATS times with rests. Measures only; nothing is routed from it.
    Returns [(Hz played, frames, t start, t end)]."""
    from .seat_shaker_hd import PERIOD, RESONANCE
    log = []
    out("Switch single pulses for the phone: {} Hz, {} frames of {:.0f} ms at amplitude {}, {} times each".format(
        '/'.join('{:.0f}'.format(h) for h in TICK_HZ), '/'.join(str(n) for n in TICK_FRAMES), PERIOD * 1000.0, TICK_AMP, TICK_REPEATS))
    for hz in TICK_HZ:
        played = played_hz(hz, 'low')
        for frames in TICK_FRAMES:
            for _ in range(TICK_REPEATS):
                rig.hold(TICK_REST)
                t_on = rig.hold((frames - 0.5) * PERIOD, side=(played, TICK_AMP, RESONANCE[1], 0.0))
                rig.hold(TICK_REST)
                log.append((played, frames, t_on, t_on + frames * PERIOD))
    return log


def _tick_rows(stream, log, noise_a):
    """Per pulse the phone's peak (mg, the largest net vector over the pulse's window after its rest's mean is taken off) and
    energy (mg2 s over the window), from the phone's `stream`: [{'hz', 'frames', 'peak_mg', 'energy', 'clears'}]."""
    import numpy as np
    rows = []
    for hz, frames, t0, t1 in log:
        before = stream.cut(t0 - TICK_WINDOW[0], t0)
        cut = stream.cut(t0 - TICK_WINDOW[0], t1 + TICK_WINDOW[1])
        if len(before) < 4 or len(cut) < 8:
            continue
        net = cut.a - before.a.mean(axis=0)
        mag = np.sqrt((net * net).sum(axis=1)) / cal.G * 1000.0
        dt = float(np.median(np.diff(cut.t)))
        peak = float(mag.max())
        rows.append({'hz': hz, 'frames': frames, 'peak_mg': peak, 'energy': float((mag * mag).sum() * dt), 'clears': peak >= cal.ss.FEEL_MG})
    return rows


def _live_phone(rig, noise, models, out):
    """The phone's reading of this run, fetched and aligned once, after the measurements: {'stream', 'noise', 'rate', 'live': {model:
    ((Hz, factor), ...)}, 'ticks': [...]} or None (said: the run then goes on with the shipped table, stated).
    Every logged step is read on the phone (a tone fitted at the played frequency within phone_module.TONE_SEARCH, its SNR against
    the phone's rest at that frequency; a tone over its Nyquist is read at its true frequency, but its factor is left to the shipped
    table) and said beside the IMUs'. The factors, phone over each IMU's level on the common gravity scale, are the medians per
    played frequency over the steps both read."""
    got = phone_module.attach(rig, {w: rig.stream(w) for w in ('erm', 'hd') if rig.stream(w) is not None}, out)
    if got is None:
        return None
    stream, rate = got['stream'], got['rate']
    rest = phone_module.quiet_window(stream)
    scales = {w: cal.scale_of(n) for w, n in noise.items()}
    per = {}                                             # (sensor, Hz) -> [phone over IMU]
    for step in getattr(rig, 'hd_steps', None) or ():
        hz = step['hz']
        shown, lower = phone_module.tone_line(hz, rate)
        cut = stream.cut(*step['window'])
        fitted = cal.tone(cut, shown, search=phone_module.TONE_SEARCH)
        floor = cal.tone_noise(rest, shown, HD_MEASURE_S, search=phone_module.TONE_SEARCH)
        clear = fitted is not None and cal.measurable(fitted, floor)
        if lower:                                        # (near half the rate or the rate: refused, no factor, no level)
            fitted, clear = None, False
        over = bool(rate) and hz >= rate / 2.0           # (read at its true frequency, but the controllers' sensors' factors are only measured under it)
        text = ["phone {}".format("refused at {:.0f} Hz (nyquist: within {:.0f} Hz of half its {:.0f} Hz, or {:.0f} Hz of its rate)".format(
            hz, cal.NYQUIST_BAND, rate, cal.RATE_BAND) if lower else
                                  "{} mg SNR {}{}".format(_mg(fitted), _f(cal.snr(fitted, floor), 0), " (over its Nyquist: read at the true frequency)" if over else ''))]
        for which, value in sorted((step['views'] or {}).items()):
            text.append("{} {} mg".format(which, _mg(None if value is None else value * scales.get(which, 1.0))))
            if clear and not lower and not over and value:
                per.setdefault((which, hz), []).append(fitted / (value * scales.get(which, 1.0)))
        out("  step {} band {:.0f} Hz amp {:.2f}: {}".format(step['band'], hz, step['amp'], '; '.join(text)))
    live = {}
    for (which, hz), values in sorted(per.items()):
        model = models.get(which)
        if model:
            values = sorted(values)
            live.setdefault(model, []).append((hz, values[len(values) // 2]))
    live = {m: tuple(rows) for m, rows in live.items()}
    for m, rows in sorted(live.items()):
        out("  phone over the sensor ({}), measured in this run: {}".format(m, '  '.join('{:.0f} Hz x{:.2f}'.format(h, f) for h, f in rows)))
    if not live:
        out("  phone: no tone read by both: the shipped table of phone factors stays ({})".format(
            ', '.join(sorted(cal.IMU_PHONE)) or 'none'))
    got.update(live=live, floor=got['noise']['a'], rest=rest)
    return got


def _hd_knees(bands, erm_knee, strong, out):
    """{band: seat_shaker_cal.knee_entry} of the Switch: per frequency the highest level it delivers while still linear (the
    highest amplitude played before its response stopped being linear, times its phone-true response per unit, mg at the seat; the
    controller's own sensor through the table where the phone did not read it) against the band's demand p99, the band's share the
    median over its frequencies."""
    slope = None
    if strong and strong.get('curve'):
        slope = cal.ss.feel_slope(cal.ss.curve_top(cal.ss.clean_curve(strong['curve']), cal.ss.FEEL_MG))
    out = out or print
    knees = {}
    for band, rows in bands.items():
        shares, caps, maxima, by_hz = [], [], [], []
        for hz, point, ladder, onset in rows:
            true = [g for g in (point.get('true') or {}).values() if g]
            if not true:
                continue
            gain = math.exp(sum(math.log(g) for g in true) / len(true))              # m/s2 at the seat per unit of amplitude
            amps = [a for a, _v in ladder][:-1] if onset is not None else [a for a, _v in ladder]
            if not amps:
                continue
            caps.append(amps[-1] * gain / cal.G * 1000.0)
            by_hz.append((hz, caps[-1]))
            maxima.append(min(max(a for a, _v in ladder), 1.0) * gain / cal.G * 1000.0)
        if not caps:
            knees[band] = cal.knee_entry('hd_' + band, None, None)
            continue
        top_slope = slope or cal.ss.feel_slope(max(maxima) / cal.ss.FEEL_MG)
        middle = sorted(caps)[len(caps) // 2]
        entry = cal.knee_entry('hd_' + band, middle, max(maxima), slope=top_slope)
        entry['by_hz'] = [[hz, round(c, 1)] for hz, c in by_hz]
        knees[band] = entry
        out("Response curve's linear share, Switch {} band: {} {}".format(band, '-' if entry['share'] is None else '{:.2f}'.format(entry['share']), entry['why']))
    return knees


def _tick_results(phone, ticks, out):
    """The single pulses on the phone, said and kept: per frequency and length the repeats' median peak (mg) and energy and
    whether the peak clears the feel threshold; None without a phone."""
    if phone is None:
        out("Switch single pulses: no phone reading, not measured.")
        return None
    rows = _tick_rows(phone['stream'], ticks, phone['noise']['a'])
    table = []
    for hz in sorted({r['hz'] for r in rows}):
        for frames in sorted({r['frames'] for r in rows if r['hz'] == hz}):
            same = [r for r in rows if r['hz'] == hz and r['frames'] == frames]
            peaks, energy = sorted(r['peak_mg'] for r in same), sorted(r['energy'] for r in same)
            entry = {'hz': hz, 'frames': frames, 'n': len(same), 'peak_mg': peaks[len(peaks) // 2], 'energy': energy[len(energy) // 2],
                     'clears': peaks[len(peaks) // 2] >= cal.ss.FEEL_MG}
            table.append(entry)
            out("  pulse {:.0f} Hz, {} frame{} ({:.0f} ms): phone peak {:.0f} mg (n={}), energy {:.0f} mg2 s: {} {:.0f} mg".format(
                hz, frames, '' if frames == 1 else 's', frames * 20.0, entry['peak_mg'], entry['n'], entry['energy'],
                "clears" if entry['clears'] else "does NOT clear", cal.ss.FEEL_MG))
    return table


def _noise_bounded(noise_hp):
    """The phone's high-passed noise at rest (m/s2) over cal.SEATED_NOISE_MAX_MG: the driver is not still or the phone is loose or noisy: nothing is stored."""
    mg = 1000.0 * noise_hp / cal.G
    if mg > cal.SEATED_NOISE_MAX_MG:
        raise RuntimeError("the phone's noise at rest is {:.1f} mg, over {:.0f} mg: you were not still in the opening rest, or the phone is loose or noisy: nothing is stored".format(
            mg, cal.SEATED_NOISE_MAX_MG))


def _felt_range(out, label, start_mg, top_mg):
    out("  felt range, {}: {} mg at its start .. {} mg at its top (equal phone mg is equal felt; the feel level {:.0f} mg)".format(
        label, '-' if start_mg is None else '{:.0f}'.format(start_mg), '-' if top_mg is None else '{:.0f}'.format(top_mg), cal.SEATED_FEEL_MG))


def run(rig, out=print, seated=False, record=None):
    """The whole run on `rig`; returns (results {'erm': entry, 'hd': entry} for the outputs there are, the pair's
    result or None, notes). Nothing is stored here. `seated`: the driver sits on the chair (the default calibration): every step is read on the phone
    under the driver, a reading counts from cal.SEATED_SNR_MIN x its noise and the feel level is the seated one (cal.seated_feel_mg: the empty chair's
    100 mg is a bare seat's; the curves and floors are the measured seated shape against it, stored in the shaker's units), the pad's weak motor is never driven
    between 0 and SEATED_WEAK_MIN, and each entry has 'conditions' {'seated': True, 'feel_mg', 'gain'}."""
    import contextlib
    if seated:
        rig.weak_min = SEATED_WEAK_MIN
    with contextlib.ExitStack() as units:
        return _run(rig, out, units if seated else None, record)


def _run(rig, out, units, record=None):
    """run's body; `units` (an ExitStack) is where the seated units are entered once the phone's rest gives the seated feel level, None for the empty chair."""
    notes = []
    _phone_begin(rig)                                    # (the phone records the whole run: its record is read once, after the measurements)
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
    models = getattr(rig, 'models', None) or {}
    motors, bands, ticks, sweep = None, None, [], None
    if rig.has('erm'):
        out("ERM motors: each step {:.1f} s on, {:.1f} s off".format(ERM_ON, ERM_OFF))
        motors = {cal.MOTORS[i]: _erm_motor(rig, i, noise, rates, out) for i in (0, 1)}
    if rig.has('hd'):
        out("Switch actuators: each step {:.2f} s on, {:.2f} s off".format(HD_ON, HD_OFF))
        repeat = _hd_repeat(rig, rates, out)
        spread = cal._spread(repeat)
        bands = {'low': _hd_band(rig, 'low', HD_LOW, rest, noise, rates, spread, out),
                 'high': _hd_band(rig, 'high', HD_HIGH, rest, noise, rates, spread, out)}
        if getattr(rig, 'phone', None) is not None:
            ticks = _ticks(rig, out)
        if getattr(rig, 'phone', None) is not None:
            out("Switch low band over the whole range, amplitude {:.2f} (under a limit), each actuator alone and both, {:.1f} s a tone".format(SWEEP_AMP, MAX_ON))
            sweep = _tone_sweep(rig, _hd_limits(bands), out, _phone_rate(rig))
    # the phone's reading of every step (the absolute reference: calibration needs it, run() is only called with one in the
    # tool; a rig without one, a test's, keeps to the controllers' sensors and the shipped table, said)
    phone = _live_phone(rig, noise, models, out) if getattr(rig, 'phone', None) is not None else None
    if getattr(rig, 'phone', None) is not None and phone is None:
        raise RuntimeError("the phone gave no usable record (it never answered, its record could not be fetched, or it could not be "
                           "aligned with the run: see the lines above): a calibration without the phone's levels would store "
                           "guesses, so nothing is stored. Check that phyphox is running with remote access on, the phone awake, "
                           "and strapped to the seat, then run again")
    if record and phone is not None:
        _seated_save(record, phone['raw'], getattr(rig.phone, 'started', None), phone['drives'], {'kind': 'run'}, out)
    gain, conditions = 1.0, None
    if units is not None and phone is not None:
        noise_hp = cal.rms(cal.highpass(phone['rest'])) or phone['noise']['a']
        _noise_bounded(noise_hp)
        feel = cal.seated_feel_mg()
        units.enter_context(cal.seated_units(feel))
        gain = cal.FEEL_UNIT / feel
        conditions = {'seated': True, 'feel_mg': round(feel, 2), 'gain': round(gain, 3), 'snr_min': cal.SEATED_SNR_MIN, 'noise_mg': round(1000.0 * noise_hp / cal.G, 2)}
        out("Seated: the feel level is the constant SEATED_FEEL_MG = {:.0f} mg at the body (the phone between body and seat: equal phone mg is equal felt; the noise {:.2f} mg at rest only decides "
            "whether a reading is valid, from SNR {:.0f}); curves and floors are built so that equal levels give equal phone mg, stored in the shaker's units (x{:.1f}).".format(
                feel, 1000.0 * noise_hp / cal.G, cal.SEATED_SNR_MIN, gain))
    heard = _sweep_results(sweep, phone, out)
    pitch = _pitch_results(rig, phone, out) if phone is not None else {}
    live = (phone or {}).get('live') or {}
    scales = {which: cal.scale_of(n) for which, n in noise.items()}
    if phone is None:
        out("No phone reading: every level is the controllers' own sensors', the Switch's through the shipped table of phone factors "
            "({}). Uncalibrated levels are a best guess.".format(', '.join(sorted(cal.IMU_PHONE))))
    else:
        out("Levels at the seat are the phone's ({} Hz, noise {:.2f} mg); the controllers' sensors give the timing, and the Switch's own "
            "tones where the phone is refused (within {:.0f} Hz of half its rate, {:.0f} Hz) or cannot see them through the table.".format(
                _f(phone['rate'], 0), 1000.0 * phone['noise']['a'] / cal.G, cal.NYQUIST_BAND, (phone['rate'] or 0.0) / 2.0))
    phone_noise = ({'a': phone['noise']['a'], 'a_hp': cal.rms(cal.highpass(phone['rest'])) if phone.get('rest') is not None else None, 'rate': phone['rate']}
                   if phone is not None else None)      # (what the seated pass's rests are held against)
    strong = None
    if motors:
        if phone is not None:
            for index, (steps, own_noise, repeat) in sorted((getattr(rig, 'erm_inputs', None) or {}).items()):
                for step in steps:
                    cut = phone['stream'].cut(*step['window']) if step.get('window') else None
                    step['phone'] = cal.rms(cut) if cut is not None else None
                    out("  {} {:.3f}: phone {} mg SNR {}; own {} mg, far {} mg".format(
                        cal.MOTORS[index], step['m'], _mg(cal.above(step['phone'], phone['noise']['a']) if step['phone'] else None),
                        _f(cal.snr(step['phone'], phone['noise']['a']), 0), _mg(step.get('own')), _mg(step.get('far'))))
                    spin, spin_snr = cal.spin_hz(cut) if cut is not None and cal.measurable(step['phone'], phone['noise']['a']) else (None, None)
                    if spin is not None:                 # (the phone reads the spin where the controllers' own sensors only fold it)
                        step['hz_imu'], step['hz'], step['sure'] = step.get('hz'), spin, True
                        out("    spin on the phone: {:.1f} Hz (height {:.0f}; the controllers' sensors: {} Hz)".format(spin, spin_snr, _f(step['hz_imu'], 1)))
                if any('hz_imu' in step for step in steps):
                    for step in steps:                   # (one source of speed per motor: a folded controller reading beside the phone's would make a table that falls)
                        if 'hz_imu' not in step and step.get('hz') is not None:
                            step['hz_imu'], step['hz'], step['sure'] = step['hz'], None, False
                old = motors[cal.MOTORS[index]]
                new = cal.erm_motor(steps, dict(own_noise, phone=phone['noise']), repeat=repeat)
                for key in ('clunk_share', 'rise_63', 'fall_37'):
                    new[key] = old.get(key)
                new.update(pitch.get(index) or {})
                motors[cal.MOTORS[index]] = new
        strong = motors['strong']
        slope = None
        if strong.get('curve'):
            slope = cal.ss.feel_slope(cal.ss.curve_top(cal.ss.clean_curve(strong['curve']), cal.ss.FEEL_MG))
        knee = cal.knee_entry('erm_strong', strong['full'].get('seat'), strong['full'].get('seat'), slope=slope)       # (a motor is linear up to its most)
        out("Response curve's linear share, pad: {} {}".format('-' if knee['share'] is None else '{:.2f}'.format(knee['share']), knee['why']))
        if conditions is not None and 'weak' in motors:      # (seated, the weak motor plays from its floor to 1.0 whatever the feel level: its measured shape is its curve)
            weak = dict(motors['weak'])
            curve, start, why = cal.seated_weak(weak['steps'], SEATED_WEAK_MIN)
            if why:
                out("  seated weak motor: " + why)
            if (weak.get('start') is None or weak['start'] > SEATED_WEAK_MIN) and curve:
                weak.update(start=SEATED_WEAK_MIN, curve=curve, flags=list(weak.get('flags') or ()) + ["seated: plays from its floor {:.2f}, its measured shape from there is its curve".format(SEATED_WEAK_MIN)])
                motors = dict(motors, weak=weak)
        if gain != 1.0:                                  # (the knee above is a ratio of mg at the seat in the seated units; what is stored is in the shaker's)
            motors = {name: cal.scale_levels(m, gain) for name, m in motors.items()}
        model = erm_model_step(rig, motors, out, own_seated=conditions is not None) if phone is not None else None
        results['erm'] = {'kind': 'erm', 'imu': noise.get('erm'), 'phone_noise': phone_noise, 'motors': motors, 'knee': knee, **({'erm_model': model} if model else {}),
                          'clunk': cal.clunk_view(strong.get('clunk_share'), strong.get('rise_63'), strong.get('fall_37')),
                          'coupling': {name: cal.coupling(m['full'].get('own'), m['full'].get('far')) for name, m in motors.items()}}
    if bands:
        for rows in bands.values():                      # (anchored again, now with the phone's own factors where it read the step)
            for hz, point, _ladder, _onset in rows:
                cal.anchor_point(point, hz, models, scales, live)
        limits = _hd_limits(bands)
        # the floors: the amplitude that delivers FEEL_MG at the seat, as each sensor would read it
        reference = cal.feel_reference(scales)
        points = {band: [(hz, point) for hz, point, _l, _o in rows] for band, rows in bands.items()}
        floors = cal.hd_floors_from(points, reference, rates)
        if heard and heard['floors']:                  # (over half the phone's rate: from the sweep's table)
            floors['low'] = _merge_floors(floors.get('low') or [], heard['floors'], heard['limit_hz'])
        knees = _hd_knees(bands, (results.get('erm') or {}).get('knee'), strong, out)
        results['hd'] = {'kind': 'hd', 'imu': noise.get('hd'), 'phone_noise': phone_noise, 'knee': knees, 'ticks': ticks and _tick_results(phone, ticks, out),
                         'floors': {band: [[hz, a] for hz, a, _f in table] for band, table in floors.items()},
                         'floor_notes': {band: [[hz, flags] for hz, _a, flags in table if flags] for band, table in floors.items()},
                         'ladder': {band: [[hz, point, ladder] for hz, point, ladder, _o in rows] for band, rows in bands.items()},
                         'limits': limits, 'repeat': repeat,
                         'own': sorted({hz: point['gain'].get('hd') for band in ('high', 'low') for hz, point in points[band]
                                        if point['gain'].get('hd')}.items()),
                         'response': [[hz, point['gain'].get('hd') or point['gain'].get('erm')] for hz, point in points['low']],
                         'coupling': [[hz, cal.coupling(point['gain'].get('hd'), point['gain'].get('erm'))] for hz, point in points['low']]}
        if heard:                                      # (alongside the keys above, which stay as they were; the sweep's own are 'both')
            rounded = lambda table: [[hz, None if mg is None else round(mg, 1), source] for hz, mg, source in table]
            results['hd'].update(sweep_response=rounded(heard['table']), sweep_response_amp=heard['amp'], sweep_rows=heard['rows'],
                                 sweep_unfeelable=heard['unfeelable'], sweep_limits=heard['limits'], sweep_limit_hz=heard['limit_hz'],
                                 sweep_sides={mode: {'response': rounded(side['table']), 'rows': side['rows'], 'unfeelable': side['unfeelable'],
                                                     'floors': side['floors'], 'limits': side['limits']} for mode, side in heard['sides'].items()})
        if strong and strong['start'] is not None:
            full = strong['full']
            pad_true = full.get('phone') and full['phone'] * (phone and cal.scale_of(phone['noise']) or 1.0)
            pair = cal.pair_result({'erm': full.get('own'), 'hd': full.get('far')}, full.get('hz'), points['low'], rates, scales,
                                   pad_true=pad_true)
    if conditions:
        for item in results.values():
            item['conditions'] = conditions
        if results.get('erm'):
            for name, motor in results['erm']['motors'].items():
                curve = motor.get('curve') or []
                _felt_range(out, "pad {} motor (from {})".format(name, _f(motor.get('start'), 2)), curve[0][1] / gain if curve else None, curve[-1][1] / gain if curve else None)
        if results.get('hd'):
            top = [mg for _hz, mg, _s in (heard or {}).get('table') or () if mg]
            floors = [a for _hz, a in (results['hd'].get('floors') or {}).get('low') or ()]
            _felt_range(out, "Switch low band (floors {}..{}, response at {:.1f})".format(_f(min(floors), 2) if floors else '-', _f(max(floors), 2) if floors else '-', SWEEP_AMP),
                        cal.SEATED_FEEL_MG if floors else None, max(top) if top else None)
    return results, pair, notes


def _mouse_cross(rig, cross, out):
    """Say the mouse's scale as the motion sensors give it: `cross` is [(step, Hz, the mouse's sine in m, {sensor: its
    sine in m/s2})] of the steps under cal.TRUST_HZ that both measured (cal.mouse_cross), beside the counts per inch
    the mouse is read with."""
    rows = []
    for label, hz, mouse, sines in cross:
        for which, value in sorted(sines.items()):
            found = cal.mouse_cross(mouse, value, hz, rig.mouse.cpi)
            if found:
                rows.append((label, hz, which, found))
    if not rows:
        out("  mouse scale against the motion sensors: no step under {:.0f} Hz was measurable on both (SNR {:.0f}): not cross-checked".format(
            cal.TRUST_HZ, cal.SNR_MIN))
        return None
    values = sorted(found['cpi'] for _l, _hz, _w, found in rows)
    middle = values[len(values) // 2]
    out("  mouse scale against the motion sensors (same vibration assumed at both; steps under {:.0f} Hz): {}".format(
        cal.TRUST_HZ, '; '.join("{} at {:.0f} Hz, {} sensor: {:.1f} um per count = {:.0f} counts per inch".format(
            label, hz, which, found['um_per_count'], found['cpi']) for label, hz, which, found in rows)))
    out("  -> median {:.0f} counts per inch against {:.0f} ({}): {}".format(
        middle, rig.mouse.cpi, rig.mouse.said,
        "they agree within a third" if 0.75 <= middle / rig.mouse.cpi <= 1.33
        else "they do NOT agree: the mouse and the sensors do not move alike on this mount, or the figure is wrong"))
    return middle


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


def check(rig, out=print, state=None, seated=False):
    """The check before a calibration, about 35 s, nothing stored: the sensors at rest, each ERM motor in steps up
    to what a drive plays (0.8), the LRA controller's tones through the path the shaker plays it by, up to 0.9 (under
    its measured limit), and the health of it all. Every reading is said with its SNR (over its sensor's noise); an
    actuator passes where at least one of its steps is measurable (cal.SNR_MIN) on at least one sensor, a mouse
    read along (rig.mouse) among them. Returns [(item, passed, text)]; each is also said through `out` as PASS or FAIL. `state`:
    () -> ((hidden ok, text), (lights ok, text)), the hiding and the lights (None: not looked at). `seated`: the driver sits on the chair: the controllers'
    own sensors are damped by the body, so a motor or tone they cannot measure is no fault where the phone reads it (cal.SEATED_SNR_MIN x its noise); what fails is
    a dead sensor, an actuator nothing reads, a step that does not end, overruns, not hidden, lights; the pad's weak motor is only driven from SEATED_WEAK_MIN."""
    from .seat_shaker_hd import RESONANCE
    items, deferred = [], []

    def say(name, ok, text):
        items.append((name, bool(ok), text))
        out("{}  {}: {}".format("PASS" if ok else "FAIL", name, text))
    _phone_begin(rig)
    phone_log = []                                       # (label, Hz, t_on, t_off) of each step, for the phone's readings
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
    mouse_floor = _mouse_floor(rig, t0, t0 + CHECK_REST)
    if mouse_floor is not None:
        out("  {} (its floor: {:.2f} um)".format(_mouse_step(rig, t0, t0 + CHECK_REST, None, None)[0] + " at rest", mouse_floor * 1e6))
    cross = []                                           # (Hz, the mouse's sine in m, {sensor: its sine in m/s2}) of the steps both measured
    rates_now = {which: n['rate'] for which, n in noise.items() if n.get('rate')}
    tones = {}                                           # tone -> {sensor: (the fitted sine, the noise it has to clear)}
    curve = []                                           # (Hz, sensor, sensor's sine over the mouse's) of the tones both measured
    lags = {}                                            # sensor -> [(step, s command to motion, s stop to gone, moving before the command, its level)]

    def step(label, hz=None, **drive):
        """Play one step and rest; ({sensor: net m/s2 while it played, of the sensors that measured it}, whether any
        sensor measured it (cal.SNR_MIN), the readings' text with each one's SNR). `hz`: a tone, which is looked for
        as a sine of that frequency fitted to the window, as the calibration does (an LRA at a gentle amplitude
        delivers a few mg: under the sensors' whole noise, far over the noise at its own frequency)."""
        t_on = rig.hold(CHECK_ON, **drive)
        t_off = rig.hold(CHECK_OFF)
        phone_log.append((label, hz, t_on, t_off))
        on = _views(rig, t_off - CHECK_MEASURE_S, t_off, cal.rms)
        t_end = t_off + CHECK_OFF - CHECK_LATE               # (the newest samples may not have been read yet)
        after = _views(rig, t_end - CHECK_MEASURE_S, t_end, cal.rms)
        # when each sensor saw the motion start and go, against the commands: the clocks' alignment (below)
        for which, level in on.items():
            if level is not None and which in noise and cal.measurable(level, noise[which]['a']):     # (timed only as a number)
                net = cal.above(level, noise[which]['a'])
                rise, fall = cal.envelope_times(rig.stream(which), t_on, t_off, net, noise[which]['a'])
                # (and just before the command: a sensor whose clock runs ahead shows the motion there already)
                before = cal.rms(rig.stream(which).cut(t_on - CHECK_EARLY[0], t_on - CHECK_EARLY[1]))
                lags.setdefault(which, []).append((label, rise.get(0.1), fall, before is not None and before > 0.5 * level, level))
        ratios = {which: (v, noise[which]['a']) for which, v in on.items() if v is not None and which in noise}
        loud = [which for which, v in after.items() if v is not None and which in noise and v > cal.DETECT * noise[which]['a_max']]
        net = {which: cal.above(v, noise[which]['a']) for which, v in on.items() if v is not None and which in noise}
        mouse_hz = hz
        if hz is None and rates_now:                     # (a motor: its speed as the sensors resolve it, for the mouse's sine)
            lines = [(cal.peak_hz(rig.stream(w).cut(t_off - CHECK_MEASURE_S, t_off), r), r) for w, r in rates_now.items()
                     if w in ratios and cal.measurable(*ratios[w])]
            mouse_hz = cal.resolve_hz(lines)[0] if lines else None
        if hz is not None:
            floor = {which: cal.tone_noise(stream, hz, CHECK_MEASURE_S) for which, stream in rest.items()}
            fit = _views(rig, t_off - CHECK_MEASURE_S, t_off, lambda cut: cal.tone(cut, hz))
            left = _views(rig, t_end - CHECK_MEASURE_S, t_end, lambda cut: cal.tone(cut, hz))
            shows = lambda views: [w for w, v in views.items() if v is not None and floor.get(w) is not None and v > cal.TONE_DETECT * floor[w]]
            ratios = {which: (fit[which], floor[which]) for which in fit if fit[which] is not None and floor.get(which)}
            loud = sorted(set(loud) | set(shows(left)))
            after = {w: max(v for v in (after.get(w), left.get(w)) if v is not None) for w in loud}
            net = {which: fit[which] for which in net if fit.get(which) is not None}      # (the tone itself)
            tones[label] = {which: (fit.get(which), floor.get(which)) for which in sorted(fit)}
        if loud:
            quiet.append("{} ({} mg after)".format(label, ', '.join('{} {}'.format(w, _mg(after[w])) for w in loud)))
        seen = any(cal.measurable(v, f) for v, f in ratios.values())
        text = ', '.join('{} {} mg{}'.format(w, _mg(v), _snr(v, f)) for w, (v, f) in sorted(ratios.items()))
        said, ratio, figures = _mouse_step(rig, t_off - CHECK_MEASURE_S, t_off, mouse_hz, mouse_floor)
        if said:
            text += ', ' + said
            seen = seen or (ratio is not None and ratio >= cal.SNR_MIN)
            if hz is not None:
                _attenuation(rig, curve, label, hz, None, ratios, figures, ratio, out=out)
            if mouse_hz and mouse_hz <= cal.TRUST_HZ and ratio is not None and ratio >= cal.SNR_MIN and figures['tone_um']:
                sines = {w: cal.tone(rig.stream(w).cut(t_off - CHECK_MEASURE_S, t_off), mouse_hz) for w in ratios if cal.measurable(*ratios[w])}
                cross.append((label, mouse_hz, figures['tone_um'] * 1e-6, {w: v for w, v in sines.items() if v}))
        return {which: v for which, v in net.items() if which in ratios and cal.measurable(*ratios[which])}, seen, text
    if rig.has('erm'):
        top, parts = {}, []
        labels = {}
        for motor, magnitude in CHECK_ERM_SEATED if seated else CHECK_ERM:
            label = '{} {:.2f}'.format(cal.MOTORS[motor], magnitude)
            labels[label] = motor
            net, seen, text = step(label, **{cal.MOTORS[motor]: magnitude})
            top[motor] = top.get(motor) or seen          # (each motor needs one step that some sensor measures)
            parts.append("{}: {} mg at the seat ({})".format(label, _f(cal.seat(net, scales), 0), text))

        def erm_item(phone_seen=None):
            got_it = dict(top)
            for label, was in (phone_seen or {}).items():
                if was and label in labels:
                    got_it[labels[label]] = True
            say("ERM motors", all(got_it.get(m) for m in (0, 1)), '; '.join(parts) + "; a motor passes with one step at SNR {:.0f} or more on a sensor{}{}".format(
                cal.SNR_MIN, " (the controllers', or seated the phone's at SNR {:.0f})".format(cal.SEATED_SNR_MIN) if phone_seen is not None else '',
                '' if all(got_it.get(m) for m in (0, 1)) else ": the {} motor has none".format(' and '.join(cal.MOTORS[m] for m in (0, 1) if not got_it.get(m)))))
        if seated and getattr(rig, 'phone', None) is not None:
            deferred.append(erm_item)
        else:
            erm_item()
    if rig.has('hd'):
        parts, shown, failed = [], 0, None
        rates = [n['rate'] for n in noise.values() if n.get('rate')]
        cap = getattr(rig, 'hd_cap', None) or (lambda _hz, amp: amp)
        for wanted_hz, wanted_amp in [(hz, CHECK_HD_AMP) for hz in CHECK_HD] + list(CHECK_HD_UP):
            hz = played_hz(cal.clear_frequency(played_hz(wanted_hz, 'low'), rates), 'low') if rates else played_hz(wanted_hz, 'low')
            amp = round(min(wanted_amp, cap(hz, wanted_amp)), 3)
            try:
                label = 'LRA {:.0f} Hz at {:.2f}'.format(hz, amp)
                net, seen, text = step(label, hz=hz, side=(hz, amp, RESONANCE[1], 0.0))
            except OSError as e:
                failed = e
                break
            shown += seen
            parts.append("{:.0f} Hz at {:.2f}{}: {}".format(hz, amp, '' if amp == wanted_amp else " (its measured limit; {:.1f} asked)".format(wanted_amp),
                                                         text or "no sensor read it"))
        # (each tone as a fitted sine against the noise at its frequency. One that is not measurable is a fact about
        # the actuator, weak far from its resonance and at a gentle amplitude, and is said; the path fails only where
        # no step is measurable at all)
        hd_labels = [l for l, _hz, _on, _off in phone_log if l.startswith('LRA')]

        def hd_item(phone_seen=None):
            extra = sum(1 for l in hd_labels if (phone_seen or {}).get(l))
            say("LRA tones (played path)", failed is None and (shown > 0 or extra > 0),
                "the output failed: {}".format(failed) if failed is not None else '; '.join(parts) + "; {} of {} steps are measurable (SNR {snr:.0f} or more on a sensor; one is enough{}). Over {:.0f} Hz the sensors' own low-pass takes the level down: the mg there say that it plays, not how strongly".format(
                    shown + extra, len(parts),
                    "" if phone_seen is None else "; seated, the phone's at SNR {:.0f} counts too: {} of them".format(cal.SEATED_SNR_MIN, extra), cal.TRUST_HZ, snr=cal.SNR_MIN))
        if seated and getattr(rig, 'phone', None) is not None and failed is None:
            deferred.append(hd_item)
        else:
            hd_item()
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
    over = any(dropped.values())
    warn = over and seated and getattr(rig, 'phone', None) is not None         # (seated, the phone is the reading sensor: a controller's overrun is a warning, an empty chair's a failure)
    say("Sensor overruns", not over or warn, (', '.join('{} {}'.format(w, n) for w, n in sorted(dropped.items())) or "none read") + ("; a warning only: the phone is the reading sensor" if warn else ""))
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
    timing = lambda: say("Sensor timing", ok, '; '.join(parts) + (
        "" if not kernel else "; samples timed by {}".format(', '.join('{}: {}'.format(w, "the kernel's event time" if k else "their reading") for w, k in sorted(kernel.items()))))
        if parts else "no step showed: not measured")
    if seated and not parts and getattr(rig, 'phone', None) is not None:
        def timing(phone_seen=None):                    # (no controller sensor saw a step: the body damps them; the phone's reading of the steps stands for it)
            say("Sensor timing", any((phone_seen or {}).values()), "not measured on the controllers' sensors (the body damps them); the phone read {} of {} steps".format(
                sum(1 for v in (phone_seen or {}).values() if v), len(phone_seen or {})))
        deferred.append(timing)
    else:
        timing()
    say("Silent after each step", not quiet, "all" if not quiet else "still moving after: " + '; '.join(quiet))
    if rig.stream('mouse') is not None:
        _mouse_cross(rig, cross, out)
        _attenuation_table(curve, out)
    if state is not None:
        (hidden_ok, hidden_text), (lights_ok, lights_text) = state()
        say("Hidden from games", hidden_ok, hidden_text)
        say("Lights", lights_ok, lights_text)
    if getattr(rig, 'phone', None) is not None:
        phone_seen = _phone_steps(rig, phone_log, out, cal.SEATED_SNR_MIN if seated else None)
        if seated and phone_seen is None:
            say("Phone alignment", False, "the phone's record could not be laid on the run's clock by what the run played (see above): the seated check reads the steps on the phone and "
                "cannot without it")
        for late in deferred:
            late(phone_seen or {})
    return items


LAWS_UNMEASURED = "not measurable at this level"
LAWS = {'unmeasured': LAWS_UNMEASURED, 'amplitude': "they add in amplitude (in step)", 'power': "their powers add", 'less': "less than their powers together",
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
    """How an ERM pad and an LRA controller act together, about six minutes, at in-game levels. Every condition is played
    `repeats` times (INTERACT_REPEATS) in an order drawn at random within its section (`seed`: said, for a rerun), so
    that warming and drift do not line up with one condition; what is reported is the mean and the spread over the
    repeats, and every decision needs a clear margin over the spread. Each burst is followed by a rest at least as
    long, the ERM motors' mean magnitude over the last DUTY_WINDOW s is watched and a cool-down taken where it nears
    DUTY_NEAR (the guard holds 0.5). Nothing here knows the devices: 'erm' is whatever plays FF_RUMBLE, 'hd'
    whatever plays a tone of a chosen frequency.
    Sections: how the actuators add (each combination alone and together, compared at each sensor; the LRA's tone
    near the motor's speed is at the frequency a sweep at the start found measurable), their timing (from rest, and
    from a motor that already turns), the weak motor under an LRA tone, and per ERM motor its spin-up (full drive and
    each target) and a kick-start (full magnitude for KICK_SECONDS, and an overdrive for the time the full-drive spin-up takes to cross each
    target's level; seat_shaker_cal.kick_verdict).
    Returns what is stored (seat_shaker_cal.store_interaction; the synth's part: interaction_use): {'sum': {'motors'
    | 'near' | 'pair' | 'split' | 'fill': [law, both over the power sum, amplitude confirmed]}, 'beat': {the same
    keys: {sensor: [Hz, depth]}}, 'delay': {'erm', 'hd': [s to 10 %, s to 63 %], 'gap', 'gap_sd' (s the LRA starts
    ahead from rest), 'erm_running', 'running', 'running_sd' (the same with the motor already turning)}, 'fill':
    {'gain', 'gain_sd', 'tone', 'same_line', 'useful'}, 'kick': {motor: {'use', 'why', 'rows', 'start' (the lowest target
    that ran every time), 'spin' ({'full', 'latency', 'overdrive': {target: s}})}}, 'repeats', 'seed',
    'seconds', 'duty'}. `record`: a path the pass's raw samples of every sensor and every burst's times are
    written to (.npz: <sensor>_t, _a, _g and 'meta', JSON), for looking again without another run."""
    import json
    import random
    import numpy as np
    from .seat_shaker_hd import RESONANCE
    repeats = max(int(repeats or INTERACT_REPEATS), 1)
    weak_min = getattr(rig, 'weak_min', 0.0)
    # (seated, the pad's weak motor is never driven under weak_min: its kick targets are lifted to it, the strong motor's stay)
    kick_targets = {m: tuple(sorted({max(t, weak_min) if m == 'weak' else t for t in ts})) for m, ts in KICK_TARGETS.items()}
    seed = int(time.time()) % 100000 if seed is None else seed
    rng = random.Random(seed)
    found = {'sum': {}, 'beat': {}, 'delay': {}, 'fill': {}, 'kick': {}, 'repeats': repeats, 'seed': seed}
    _phone_begin(rig)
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

    def spent(parts, short=False):
        """(s on, s of rest after): at least as long as it was on, and the rest of a kick or a sweep burst at least KICK_OFF, else INTERACT_OFF."""
        on = sum(seconds for seconds, _drive in parts)
        return on, max(on, KICK_OFF if short else INTERACT_OFF)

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
        times.append(rig.hold(spent(parts, section.startswith(('Kick', 'Sweep')))[1]))
        trials.setdefault(key, []).append(times)
        log.append({'section': section, 'key': str(key), 't': times, 'parts': [[seconds, {k: list(v) if isinstance(v, tuple) else v for k, v in drive.items()}] for seconds, drive in parts]})

    def section(title, conditions):
        order = [key for key in conditions for _ in range(repeats)]
        rng.shuffle(order)
        if getattr(rig, 'phone', None) is not None:
            rig.phone.ping()                               # (a phone that stopped answering is said here, once)
        out("{}: {} bursts, about {:.0f} s".format(title, len(order), repeats * sum(sum(spent(parts, title.startswith('Kick'))) for parts in conditions.values())))
        for key in order:
            play(title, key, conditions[key])

    # the plan (the tone near the strong motor's speed needs that speed: one burst first; and the frequency where the
    # LRA is measurable: a sweep)
    speed = None
    hz_away = played_hz(cal.clear_frequency(played_hz(INTERACT_AWAY, 'low'), list(rates.values())), 'low') if hd else None
    hz_near = None
    swept, swept_hz = 0.0, []
    if erm and hd:
        t_on = rig.hold(INTERACT_ON, strong=INTERACT_STRONG)
        played.append((t_on, INTERACT_ON, INTERACT_STRONG, 0.0))
        t_off = rig.hold(INTERACT_OFF)
        speed = cal.resolve_hz([(cal.peak_hz(rig.stream(w).cut(t_off - INTERACT_MEASURE_S, t_off), rates[w]), rates[w]) for w in noise])[0]
        out("The LRA at {:.1f}, {} Hz, {:.1f} s each, for where it is measurable:".format(SWEEP_AMP, '/'.join('{:.0f}'.format(h) for h in SWEEP_HZ), SWEEP_S))
        measurable = []
        for hz in SWEEP_HZ:
            sent = played_hz(cal.clear_frequency(played_hz(hz, 'low'), list(rates.values())), 'low')
            play('Sweep', ('sweep', hz), [(SWEEP_S, tone(sent, SWEEP_AMP))])
            t = trials[('sweep', hz)][-1]
            snr = {w: cal.snr(cal.rms(rig.stream(w).cut(t[0] + 0.1, t[-1])), noise[w]['a']) for w in noise}
            seen = any(v is not None and v >= cal.SNR_MIN for v in snr.values())
            swept += sum(spent([(SWEEP_S, None)], True))
            swept_hz.append((hz, sent))
            out("  {:.0f} Hz (played {:.0f}): {}{}".format(hz, sent, ', '.join('{} SNR {}'.format(w, _f(v, 0)) for w, v in sorted(snr.items())),
                                                           "" if seen else "  not measurable"))
            if seen:
                measurable.append(sent)
        under = [h for h in measurable if h < SWEEP_BELOW]
        if under:
            hz_near = min(under, key=lambda h: abs(h - (speed or 50.0)))
        elif measurable:
            hz_near = min(measurable)
            out("  no frequency under {:.0f} Hz is measurable: 'near' runs at {:.0f} Hz, the lowest that is".format(SWEEP_BELOW, hz_near))
        else:
            hz_near = hz_away
            out("  no frequency is measurable at this level: 'near' and 'split' run at {:.0f} Hz and will read as not measurable".format(hz_near))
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
    # a kick-start: per motor first its spin-up (full drive, and each target, for the time constant and the levels the
    # overdrive's time comes from), then every kick at every target in a random order
    kicks, spin = {}, {}
    ekey = own['erm']

    def settled_of(key):
        """The mean settled level (the noise taken off) of a key's bursts on the pad's sensor, or None."""
        values = [cal.above(cal.rms(rig.stream(ekey).cut(t[-1] - KICK_SETTLED_S, t[-1])) or 0.0, noise[ekey]['a']) for t in trials.get(key, ())]
        return _stat(values)[0]

    def kick_conditions(motor, overdrive):
        found_c = {}
        for target in kick_targets[motor]:
            found_c[(motor, target, 0.0, 0.0)] = [(KICK_ON, {motor: target})]
            for level in KICK_LEVELS:
                for seconds in KICK_SECONDS:
                    found_c[(motor, target, level, seconds)] = [(seconds, {motor: level}), (KICK_ON, {motor: target})]
            if target in overdrive:
                found_c[(motor, target, 1.0, overdrive[target])] = [(overdrive[target], {motor: 1.0}), (KICK_ON, {motor: target})]
        return found_c

    def spin_up(motor):
        return {(motor, 'full'): [(KICK_FULL_S, {motor: 1.0})], **{(motor, 'pre', target): [(KICK_ON, {motor: target})] for target in kick_targets[motor]}}

    def kick_plan(motor):
        """From the spin-up just played: per target that ran, how long full drive takes to bring the pad's vibration
        to that target's settled level (the full-drive bursts' running RMS first reaching it), less the latency of a motor
        that already turns (the step's time to 10 %, which holds the RMS window's half already): that long a kick, then the
        target. A time over the longest kick (KICK_MAX_S), or under a packet, is not tried."""
        floor, stream = noise[ekey]['a'], rig.stream(ekey)
        full = settled_of((motor, 'full'))
        steps = [cal.step_time(stream, t[1], t[2], floor) for t in trials.get('step', ())] if motor == cal.MOTORS[0] else []
        latency, borrowed = (_stat(steps)[0] if steps and all(v is not None for v in steps) else None), False
        if latency is None:                                      # (the step is played on the strong motor only: another motor takes its latency)
            latency, borrowed = (spin.get(cal.MOTORS[0]) or {}).get('latency'), motor != cal.MOTORS[0]
        latency = latency or 0.0
        info = {'full': full, 'latency': latency, 'overdrive': {}, 'latency_borrowed': borrowed}
        overdrive = {}
        if full is not None and cal.measurable(full, floor):
            for target in kick_targets[motor]:
                level = settled_of((motor, 'pre', target))
                if level is None or not cal.measurable(level, floor):
                    continue
                crossed = [cal.envelope_times(stream, t[0], t[-1], level, floor, marks=(1.0,))[0].get(1.0) for t in trials[(motor, 'full')]]
                if not crossed or any(v is None for v in crossed):
                    continue
                seconds = round(_stat(crossed)[0] - latency, 3)
                if 0.01 <= seconds <= cal.KICK_MAX_S:
                    overdrive[target] = info['overdrive'][str(target)] = seconds
        spin[motor] = info
        out("  {} motor's spin-up: full drive reaches {} mg; a motor that turns answers in {} ms{}; full drive takes this long to reach the target's level (the overdrive): {}".format(
            motor, _f(None if full is None else full * scales.get(ekey, 1.0) / cal.G * 1000.0, 0), _f(None if latency is None else 1000.0 * latency, 0), " (the strong motor's: this one was not stepped)" if borrowed else '',
            ', '.join('{:.2f}: {:.0f} ms'.format(float(k), 1000.0 * v) for k, v in info['overdrive'].items()) or "none"))
        kicks[motor] = kick_conditions(motor, overdrive)
        return kicks[motor]
    plan = [("How the actuators add, and their timing", adding)]
    for m in (cal.MOTORS if erm else ()):
        plan += [("Kick-start, {} motor: spin-up".format(m), spin_up(m)), ("Kick-start, {} motor".format(m), (lambda m=m: kick_plan(m)))]
    plan = [(title, conditions) for title, conditions in plan if conditions]
    longest = {m: {t: max(KICK_SECONDS) for t in kick_targets[m]} for m in cal.MOTORS}
    expected = CHECK_REST + swept + sum(repeats * sum(sum(spent(parts, title.startswith('Kick'))) for parts in c.values()) for title, c in plan if not callable(c))
    expected += sum(repeats * sum(sum(spent(parts, True)) for parts in kick_conditions(m, longest[m]).values()) for m in (cal.MOTORS if erm else ()))
    out("This pass takes about {:.0f} min {:02.0f} s ({} sections, every burst {} times in a random order, seed {}). Keep the chair empty until it says it is done.".format(
        expected // 60, expected % 60, len(plan), repeats, seed))
    for number, (title, conditions) in enumerate(plan, 1):
        section("[{}/{}] {}".format(number, len(plan), title), conditions() if callable(conditions) else conditions)
    ended = rig.hold(0.0)
    found['seconds'], found['duty'] = ended - began, duty['most']
    streams = {which: rig.stream(which) for which in noise}
    phone = phone_module.attach(rig, streams, out)       # (developer's phone: reported, never an input of a decision)
    phone_fit = phone and dict(phone['fit'], raw=phone['raw'])
    out("Done playing after {:.0f} min {:02.0f} s; the motors' mean magnitude over any {:.0f} s was {:.2f} at most ({} cool-down{}).".format(
        (ended - began) // 60, (ended - began) % 60, DUTY_WINDOW, duty['most'], duty['cooled'], '' if duty['cooled'] == 1 else 's'))

    # -- what each burst measured --
    def cuts(key, which):
        return [streams[which].cut(t[-1] - INTERACT_MEASURE_S, t[-1]) for t in trials.get(key, ())]

    def nets(key, which):
        return [cal.above(cal.rms(cut) or 0.0, noise[which]['a']) for cut in cuts(key, which)]

    def ratio(key, which):
        """The burst's mean reading over that sensor's noise (None: not played, or not read)."""
        return cal.snr(_stat([cal.rms(cut) for cut in cuts(key, which)])[0], noise[which]['a'])

    def clear(key, which):
        value = ratio(key, which)
        return value is not None and value >= cal.SNR_MIN

    def seat(key):
        """The seat's level from the sensors that measured the burst (cal.SNR_MIN); None where none did."""
        return cal.seat({which: _stat(nets(key, which))[0] for which in noise if clear(key, which)}, scales)

    # every burst's reading over its sensor's noise: only the measurable ones are used as numbers below
    mouse = rig.stream('mouse')
    mouse_floor = _mouse_floor(rig, t0, t0 + CHECK_REST)
    out("Readings over the sensors' noise (SNR; under {:.0f} a reading is not measurable at this level and is not used):".format(cal.SNR_MIN))
    for key in sorted(trials, key=str):
        cells = ['{}{}'.format(which, _snr(_stat([cal.rms(cut) for cut in cuts(key, which)])[0], noise[which]['a']) or ' -') for which in sorted(noise)]
        if phone:
            cells.append('phone{}'.format(_snr(_stat([cal.rms(phone['stream'].cut(t[-1] - INTERACT_MEASURE_S, t[-1])) for t in trials[key]])[0], phone['noise']['a']) or ' -'))
        if mouse is not None:
            moved = _stat([cal.rms(mouse.cut(t[-1] - INTERACT_MEASURE_S, t[-1])) for t in trials[key]])[0]
            cells.append('mouse {} um{}'.format(_f(None if moved is None else moved * 1e6, 1), _snr(moved, mouse_floor) or ' -'))
        out("  {}: {}".format(key if isinstance(key, str) else ' '.join(str(v) for v in key), ', '.join(cells)))

    if phone:
        # (the phone's absolute levels of the bursts it measured, SNR_MIN x its noise: for the report only, nothing stored or decided from them)
        levels = []
        for key in sorted(k for k in trials if k in ('away', 'near_tone', 'half', 'near', 'pair', 'split', 'fill', 'strong', 'weak', 'motors', 'low')):
            reads = [cal.rms(phone['stream'].cut(t[-1] - INTERACT_MEASURE_S, t[-1])) for t in trials[key]]
            mean = _stat(reads)[0]
            if cal.measurable(mean, phone['noise']['a']):
                levels.append("{} {} mg".format(key, _mg(cal.above(mean, phone['noise']['a']))))
        out("Phone (developer's sensor, absolute; the pass decides nothing from it): {}".format(', '.join(levels) or "no burst measurable"))
    if phone and swept_hz:
        floor_rest = phone_module.quiet_window(phone['stream'])
        cells = []
        for requested, sent in swept_hz:
            t = trials[('sweep', requested)][-1]
            shown, lower = phone_module.tone_line(sent, phone['rate'])
            cut = phone['stream'].cut(t[0] + 0.1, t[-1])
            fitted = cal.tone(cut, shown, search=phone_module.TONE_SEARCH)
            snr = cal.snr(fitted, cal.tone_noise(floor_rest, shown, SWEEP_S - 0.1, search=phone_module.TONE_SEARCH))
            cells.append("{:.0f} Hz{}: {} mg, SNR {}{}".format(sent, "" if not lower else " (near half the phone's rate: refused)", _mg(None if lower else fitted), _f(None if lower else snr, 0),
                                                              "" if snr is not None and snr >= cal.SNR_MIN else " (not measurable)"))
        out("Phone (developer's sensor, absolute) on the LRA sweep at {:.1f}: {}".format(SWEEP_AMP, '; '.join(cells)))

    def together(key, name, a, b, both, what):
        """Say how the bursts `a` and `b` add in `both`. The law is judged on one sensor, the one that sees the two
        parts most alike (a law holds at a place: the seat's level, a mean over two places, does not keep it), on
        the means; 'amplitude' only where EVERY repeat of `both` is clearly there (clearly_amplitude): unrelated
        vibrations add as powers, and it takes more than one burst to say otherwise."""
        level = {k: {which: _stat(nets(k, which)) for which in noise} for k in (a, b, both)}

        def balance(which):
            x, y = level[a][which][0] or 0.0, level[b][which][0] or 0.0
            return min(x, y) / max(x, y) if max(x, y) > 0.0 else 0.0
        judges = [which for which in sorted(noise) if clear(a, which) and clear(b, which)]
        if not judges:                                   # (no sensor measured both parts: no law is read from noise)
            found['sum'][key], found['beat'][key] = ['unmeasured', None, False], {}
            out("{}: {}: {} on any sensor ({}): nothing decided".format(name, what, LAWS_UNMEASURED, ', '.join(
                '{} {}/{}'.format(w, _f(ratio(a, w), 1), _f(ratio(b, w), 1)) for w in sorted(noise))))
            return 'unmeasured', None
        judge = max(judges, key=balance)
        x, y = level[a][judge][0], level[b][judge][0]
        law, summed = cal.summing(x, y, level[both][judge][0])
        said = ''
        if law == 'amplitude':
            each = nets(both, judge)
            if len(each) >= 2 and all(cal.clearly_amplitude(x, y, v) for v in each):
                said = " (clearly, in each of {})".format(len(each))
            else:
                law, said = 'power', " (the mean looked like amplitudes, but not clearly in every repeat: powers kept)"
        found['sum'][key] = [law, summed, law == 'amplitude']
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
            LAWS[law] + said, '' if summed is None else ", {:.2f} +/- {:.2f} of the power sum on the {} sensor".format(
                summed, (level[both][judge][1] or 0.0) / math.hypot(x, y), judge),
            "No beat." if not deep else "Beat: " + ', '.join('{:.1f} Hz, depth {:.2f} ({} sensor)'.format(hz, d, w) for w, (hz, d) in sorted(deep.items())) + "."))
        return law, summed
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
        law, split_ratio = together('split', "Crossover split (a share on each)", 'low', 'half', 'split',
                              "strong {:.2f}, LRA {:.0f} Hz at {:.1f}".format(INTERACT_LOW, hz_near, INTERACT_HALF))
        out("  -> " + ("not measured" if split_ratio is None else
                       "a split between the two controllers delivers {:.0f} % of what the sharing counts on (powers added){}".format(
                           100.0 * split_ratio, ": it holds" if 0.85 <= split_ratio <= 1.2 else ": more than counted" if split_ratio > 1.2
                           else ": the crossover region is weaker than either controller alone would be")))
        # timing: each one's onset on its own sensor, from rest; and the motor's answer when it already turns, as it
        # mostly does while driving (a step up from a low level)
        def onsets(key, which, mark):
            return [cal.envelope_times(streams[which], t[0], t[-1], net, noise[which]['a'])[0].get(mark)
                    if cal.measurable(net, noise[which]['a']) else None      # (an onset is timed only on a measurable burst)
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
        law, fill_ratio = together('fill', "ERM weak motor filling the LRA", 'weak', 'away', 'fill',
                              "weak {:.2f}, LRA {:.0f} Hz at {:.1f}".format(INTERACT_WEAK, hz_away, INTERACT_AMP))
        which = own['hd']
        # (on the sensors that measured the tone alone, and its sine only where that sensor measured it)
        heard = [w for w in sorted(noise) if clear('away', w)]
        base = seat('away')
        alone = _stat([cal.tone(cut, hz_away) for cut in cuts('away', which)])[0] if which in heard else None
        together_mg = [cal.seat({w: v for w, v in zip(heard, row)}, scales) for row in zip(*(nets('fill', w) for w in heard))] if base else []
        gain = _stat([v / base for v in together_mg if v is not None])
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
        # a kick: full magnitude for a while before a low one, from rest (and an overdrive for the time the spin-up's time constant asks). Does it start the motor lower or sooner, and
        # is it felt as a bump of its own? (seat_shaker_cal.kick_verdict; levels in mg on the judging sensor)
        which = own['erm']
        unit, floor = scales.get(which, 1.0) / cal.G * 1000.0, noise[which]['a']
        out("Kick-start (full magnitude for a while, then the target; mg on the {} sensor, {} starts each; a kick's highest peak may be {:.0f} % over the level without it, or stay under {:.0f} mg):".format(
            which, repeats, 100.0 * (cal.KICK_OVER - 1.0), FEEL_MG()))
        for motor, conditions in kicks.items():
            rows = []

            def settled_run(t):
                return cal.above(cal.rms(streams[which].cut(t[-1] - KICK_SETTLED_S, t[-1])) or 0.0, floor)
            # (the level each target settles at WITHOUT a kick, over the last KICK_SETTLED_S of its long burst: the
            # reference for the overshoot and for the times to 63 % and 90 % of every start at that target)
            reference = {target: _stat([settled_run(t) for t in trials[(motor, target, 0.0, 0.0)]])[0] for target in kick_targets[motor]}
            for (_motor, target, level, seconds) in conditions:
                runs = []
                for t in trials[(motor, target, level, seconds)]:
                    settled = settled_run(t)
                    started = cal.measurable(settled, floor)         # (it runs where its settled level is a number)
                    steady = reference[target] if reference[target] is not None and cal.measurable(reference[target], floor) else settled
                    rise = cal.envelope_times(streams[which], t[0], t[-1], steady, floor, marks=(0.63, 0.9))[0] if started else {}
                    runs.append((started, settled, cal.peak_level(streams[which], t[0], t[-1], floor), rise.get(0.63), rise.get(0.9)))
                ran = sum(1 for r in runs if r[0])
                t63, t90 = _stat([r[3] for r in runs]), _stat([r[4] for r in runs])
                peaks = [r[2] for r in runs if r[2] is not None]
                settled = _stat([r[1] for r in runs])
                over = bool(level) and seconds == spin[motor]['overdrive'].get(str(target))
                rows.append({'target': target, 'level': level, 'seconds': seconds, 'overdrive': bool(over), 'n': len(runs), 'ran': ran, 'started': ran == len(runs),
                             'settled': settled[0] * unit, 'settled_sd': settled[1] * unit, 'peak': max(peaks) * unit if peaks else None,
                             'peak_mid': float(np.median(peaks)) * unit if peaks else None,
                             't63': t63[0] if ran == len(runs) else None, 't63_sd': t63[1], 't90': t90[0] if ran == len(runs) else None,
                             'cost': max(level - target, 0.0) * seconds})
                r = rows[-1]
                ref = reference[target] * unit if reference[target] is not None and cal.measurable(reference[target], floor) else r['settled']
                r['overshoot'] = (r['peak'] / ref - 1.0) if r['started'] and r['peak'] is not None and ref else None
                out("  {} {:.2f}, {}: runs in {} of {}, settled {} mg, highest peak {} mg ({} over), 63 % after {} ms, 90 % after {} ms{}".format(
                    motor, target, "no kick" if not level else "{} {:.2f} for {:.0f} ms".format("overdrive" if over else "kick", level, 1000.0 * seconds), ran, len(runs),
                    _pm(settled, 0, unit), _f(r['peak'], 0), '-' if r['overshoot'] is None else '{:+.0f} %'.format(100.0 * r['overshoot']), _pm(t63, 0, 1000.0), _pm(t90, 0, 1000.0),
                    "" if not level else "; costs {:.3f} magnitude-seconds a start".format(r['cost'])))
            use, why = cal.kick_verdict(rows, FEEL_MG())
            up = [r['target'] for r in rows if not r['level'] and r['started']]
            found['kick'][motor] = {'use': use, 'why': why, 'rows': rows, 'start': min(up) if up else None, 'spin': spin[motor]}
            out("  {} motor by itself: {}".format(motor, "runs every time from {:.2f} up, of the {} tested".format(
                min(up), ', '.join('{:.2f}'.format(t) for t in kick_targets[motor])) if up else "did not run every time at any of {}".format(
                ', '.join('{:.2f}'.format(t) for t in kick_targets[motor]))))
            out("  -> {} motor: {}".format(motor, "full magnitude for {} at a start from off, by the magnitude commanded ({}); it goes through the duty guard like any magnitude (the guard holds a mean of 0.5)".format(
                ', '.join('{:.2f}: {:.0f} ms'.format(t, 1000.0 * v) for t, v in sorted(use['times'].items())), why) if use else why))
    use = cal.interaction_use(found)
    out("For the synth: the ERM motors add by exponent {:.0f}, the two controllers by {:.0f} (2: powers, 1: amplitudes); {}; the weak motor {} under the LRA; kick: {}.".format(
        use['motors'], use['pair'],
        "no start is held back" if not use['delay'] else "the LRA's start is held back {:.0f} ms when the motor starts from off".format(1000.0 * use['delay']),
        "fills in" if use['fill'] else "does not fill in",
        ', '.join("{} {}".format(m, "none" if k is None else '/'.join("{:.2f}: {:.0f} ms".format(t, 1000.0 * v) for t, v in k)) for m, k in zip(cal.MOTORS, use['kick']))))
    if record:
        try:
            arrays = {}
            for which, stream in streams.items():
                arrays.update({which + '_t': stream.t, which + '_a': stream.a, which + '_g': stream.g})
            if getattr(rig, 'mouse', None) is not None:      # (the mouse's reports as read: times and counts)
                arrays.update(zip(('mouse_t', 'mouse_x', 'mouse_y'), (np.asarray(v, float) for v in rig.mouse.raw())))
            if phone_fit:
                arrays.update(phone_raw_t=phone_fit['raw']['t'], phone_raw_a=phone_fit['raw']['a'], phone_t=phone['stream'].t, phone_a=phone['stream'].a)
            meta = {'seed': seed, 'phone': phone_fit and {k: phone_fit[k] for k in ('offset', 'scale', 'score')}, 'mouse_cpi': getattr(getattr(rig, 'mouse', None), 'cpi', None), 'repeats': repeats, 'noise': noise, 'scales': scales, 'rates': rates, 'bursts': log, 'found': found,
                    'hz': {'speed': speed, 'near': hz_near, 'away': hz_away}}
            np.savez_compressed(record, meta=json.dumps(meta, default=lambda v: list(v) if isinstance(v, (tuple, set)) else float(v)), **arrays)
            out("Raw samples of the whole pass: {}".format(record))
        except (OSError, TypeError, ValueError) as e:
            out("The raw samples were not written ({})".format(e))
    return found


def _rest(rig, out):
    """The sensors at rest for CHECK_REST: (noise {sensor: noise_of}, rest {sensor: Stream}, the mouse's floor or None,
    when it began), each said."""
    t0 = rig.hold(CHECK_REST)
    rest = {which: rig.stream(which).cut(t0, t0 + CHECK_REST) for which in ('erm', 'hd') if rig.stream(which) is not None}
    noise = {which: cal.noise_of(stream) for which, stream in rest.items()}
    noise = {which: n for which, n in noise.items() if n}
    for which, n in sorted(noise.items()):
        out("  {} sensor at rest: {:.0f} Hz, noise {} mg: a reading counts from {} mg (SNR {:.0f})".format(
            which, n['rate'] or 0.0, _mg(n['a']), _mg(cal.SNR_MIN * n['a']), cal.SNR_MIN))
    floor = _mouse_floor(rig, t0, t0 + CHECK_REST)
    if floor is not None:
        out("  {} at rest: a reading counts from {:.1f} um (SNR {:.0f} over its floor of {:.2f} um)".format(
            _mouse_step(rig, t0, t0 + CHECK_REST, None, None)[0], cal.SNR_MIN * floor * 1e6, cal.SNR_MIN, floor * 1e6))
    return noise, {which: stream for which, stream in rest.items() if which in noise}, floor, t0


def _phone_begin(rig):
    """Start the developer's phone (--phone) recording afresh, where there is one: False without it."""
    phone = getattr(rig, 'phone', None)
    return bool(phone) and phone.start()


def _phone_steps(rig, log, out, minimum=None):
    """After a check: each step's reading on the phone (developer's sensor; informational, no item of the check), the
    steps of `log` [(label, hz, t_on, t_off)]. A tone is fitted at its true frequency, also over half the phone's rate; near half the rate or the rate it is refused."""
    got = phone_module.attach(rig, {w: rig.stream(w) for w in ('erm', 'hd') if rig.stream(w) is not None}, out)
    if got is None:
        return None
    stream, floor, rate = got['stream'], got['noise']['a'], got['rate']
    rest = phone_module.quiet_window(stream)
    minimum = cal.SNR_MIN if minimum is None else minimum
    seen = {}
    for label, hz, _t_on, t_off in log:
        cut = stream.cut(t_off - CHECK_MEASURE_S, t_off)
        level = cal.rms(cut)
        ratio = cal.snr(level, floor)
        seen[label] = ratio is not None and ratio >= minimum
        text = "{} mg, SNR {}".format(_mg(cal.above(level, floor) if level is not None else None), _f(ratio, 0))
        if hz is not None:
            shown, lower = phone_module.tone_line(hz, rate)
            fitted = cal.tone(cut, shown, search=phone_module.TONE_SEARCH)
            noise_tone = cal.tone_noise(rest, shown, CHECK_MEASURE_S, search=phone_module.TONE_SEARCH)
            text += "; the tone at {:.0f} Hz{}: {} mg, SNR {}".format(
                shown, " (near half the phone's rate: refused)" if lower else (" (over its Nyquist: read at the true frequency)" if rate and hz >= rate / 2.0 else ""),
                _mg(None if lower else fitted), _f(None if lower else cal.snr(fitted, noise_tone), 0))
            seen[label] = not lower and cal.snr(fitted, noise_tone) is not None and cal.snr(fitted, noise_tone) >= minimum
        out("  phone  {}: {}".format(label, text))
    return seen


def ladder(rig, out=print):
    """--replay's strength ladder, up to what a drive plays: each ERM motor at LADDER_ERM, the LRA controller at
    LADDER_HD x LADDER_HD_AMPS (under its measured limit where it has one), CHECK_ON s each with CHECK_OFF s of rest
    (at 0.8 with 0.7 s on and 1.3 s off the motors' mean magnitude is about 0.28, the mean square about 0.22, under
    the 0.25 duty limit). Every reading with its SNR; under cal.SNR_MIN it is "not
    measurable at this level". Returns {'rows': [{'label', 'drive', 't_on', 't_off', 'hz', 'readings': {sensor:
    [value in m/s2, its noise, SNR]}, 'mouse': cal.mouse_figures or None, 'seen'}], 'noise', 'rest', 'mouse_floor',
    'clear': {actuator: whether a step of it was measurable on some sensor}}."""
    from .seat_shaker_hd import RESONANCE
    noise, rest, mouse_floor, _t0 = _rest(rig, out)
    rates = {which: n['rate'] for which, n in noise.items() if n.get('rate')}
    scales = {which: cal.scale_of(n) for which, n in noise.items()}
    rows, clear, cross, curve = [], {}, [], []
    cap = getattr(rig, 'hd_cap', None) or (lambda _hz, amp: amp)
    plan = []
    if rig.has('erm'):
        plan += [(cal.MOTORS[motor], '{} {:.2f}'.format(cal.MOTORS[motor], m), None, {cal.MOTORS[motor]: m}) for motor in (0, 1) for m in LADDER_ERM]
    if rig.has('hd'):
        for wanted in LADDER_HD:
            band = 'low' if wanted <= RESONANCE[0] else 'high'
            hz = played_hz(cal.clear_frequency(played_hz(wanted, band), list(rates.values())), band) if rates else played_hz(wanted, band)
            for wanted_amp in LADDER_HD_AMPS:
                amp = round(min(wanted_amp, cap(hz, wanted_amp)), 3)
                side = (hz, amp, RESONANCE[1], 0.0) if band == 'low' else (RESONANCE[0], 0.0, hz, amp)
                plan.append(('LRA', 'LRA {:.0f} Hz at {:.2f}{}'.format(hz, amp, '' if amp == wanted_amp else ' (its measured limit; {:.1f} asked)'.format(wanted_amp)),
                             hz, {'side': side}))
    out("Strength ladder, up to what a drive plays: {} steps of {:.1f} s, about {:.0f} s".format(len(plan), CHECK_ON, len(plan) * (CHECK_ON + CHECK_OFF)))
    for actuator, label, hz, drive in plan:
        t_on = rig.hold(CHECK_ON, **drive)
        t_off = rig.hold(CHECK_OFF)
        window = (t_off - CHECK_MEASURE_S, t_off)
        if hz is None:
            values = _views(rig, window[0], window[1], cal.rms)
            readings = {w: (v, noise[w]['a']) for w, v in values.items() if v is not None and w in noise}
            lines = [(cal.peak_hz(rig.stream(w).cut(*window), rates[w]), rates[w]) for w in readings if w in rates and cal.measurable(*readings[w])]
            tone_hz = cal.resolve_hz(lines)[0] if lines else None
        else:
            values = _views(rig, window[0], window[1], lambda cut: cal.tone(cut, hz))
            floors = {w: cal.tone_noise(stream, hz, CHECK_MEASURE_S) for w, stream in rest.items()}
            readings = {w: (v, floors[w]) for w, v in values.items() if v is not None and floors.get(w)}
            tone_hz = hz
        said, mouse_ratio, figures = _mouse_step(rig, window[0], window[1], tone_hz, mouse_floor)
        seen = any(cal.measurable(v, f) for v, f in readings.values()) or (mouse_ratio is not None and mouse_ratio >= cal.SNR_MIN)
        clear[actuator] = clear.get(actuator, False) or seen
        net = {w: (cal.above(v, f) if hz is None else v) for w, (v, f) in readings.items() if cal.measurable(v, f)}
        text = ', '.join('{} {} mg{}'.format(w, _mg(v), _snr(v, f)) for w, (v, f) in sorted(readings.items()))
        out("  {}: {} mg at the seat{}; {}{}".format(
            label, _f(cal.seat(net, scales), 0) if net else '-',
            '' if hz is None else (" (relative only over {:.0f} Hz)".format(cal.TRUST_HZ) if hz > cal.TRUST_HZ else ''),
            text or "no motion sensor read it", '' if not said else ', ' + said))
        if hz is not None:
            _attenuation(rig, curve, label, hz, window, readings, figures, mouse_ratio, out=out)
        if figures and tone_hz and tone_hz <= cal.TRUST_HZ and mouse_ratio is not None and mouse_ratio >= cal.SNR_MIN and figures['tone_um']:
            sines = {w: cal.tone(rig.stream(w).cut(*window), tone_hz) for w in readings if cal.measurable(*readings[w])}
            cross.append((label, tone_hz, figures['tone_um'] * 1e-6, {w: v for w, v in sines.items() if v}))
        rows.append({'label': label, 'drive': {k: list(v) if isinstance(v, tuple) else v for k, v in drive.items()}, 't_on': t_on, 't_off': t_off,
                     'hz': tone_hz, 'readings': {w: [v, f, cal.snr(v, f)] for w, (v, f) in readings.items()}, 'mouse': figures, 'seen': seen})
    for actuator, ok in sorted(clear.items()):
        out("  -> {}: {}".format(actuator, "measurable (SNR {:.0f} or more on a sensor) at a step of this ladder".format(cal.SNR_MIN) if ok
                                 else "NOT measurable on any sensor even at the levels a drive plays"))
    if rig.stream('mouse') is not None:
        _mouse_cross(rig, cross, out)
        _attenuation_table(curve, out)
    return {'rows': rows, 'noise': noise, 'rest': rest, 'mouse_floor': mouse_floor, 'clear': clear}


# -- the ERM motors' model and rhythms (seat_shaker_erm): step recordings, then iterative learning per rhythm rate; needs the phone --
# (the calibration's own plays bypass the shaker's duty guard: the duty is kept by the schedule, a rest as long as each drive ran, 50 % at most)
ERM_LEAD_S, ERM_START_S = 0.5, 1.0   # s of rest before the first drive of a phone recording (the noise window); s at most waited for the phone to report samples
ERM_RATES, ERM_RHYTHM_S = (2.0, 4.0, 6.0, 8.0, 10.0), 1.4         # Hz of the rhythms the learning tries; s of each (under MAX_ON; a rest as long follows)
ERM_ITERATIONS, ERM_GAIN_MIN = 4, 1.05                       # recordings of the learning at most; a rate stops once its depth gains less than 5 %
ERM_DELAY_WARN = -0.05           # s: a fitted delay under this is an alignment error worth saying
ERM_LAG_DIFF = 0.03              # s: the pad sensor's lateness this far (modulo a beat) from the model's prediction is said; the phone's this far from its record's other trials: the trial is not used
ERM_SCORE_MIN = 0.7              # an alignment of the phone's record under this correlation is not trusted for timing: the pad's own sensor's lateness is used


def _erm_sequences(index, floor):
    """The step recordings of a motor: [[(drive, s) ...]], each at most MAX_ON in all and followed by a rest as long as it ran (from rest to
    full and the fall back; a middle level to full; full to the middle level: the weak motor's middle is its floor, 0.75)."""
    mid = floor if index == 1 else (0.5 if floor + 0.03 <= 0.5 else round((floor + 1.0) / 2.0, 2))
    return [[(1.0, 1.0)], [(mid, 0.6), (1.0, 0.8)], [(1.0, 0.7), (mid, 0.7)]]


def _erm_sequence(rig, index, holds):
    """One step sequence played and its rest: ([(start, drive) ..., (rest's start, 0)], the rest's end). The drive stops where the clock says it has run MAX_ON
    (a late pass), the rest is as long as it really ran; the motors are silenced where anything raises."""
    log, first = [], None
    try:
        for u, s in holds:
            if first is not None and rig.clock() - first + s > MAX_ON + 1e-6:
                break
            t = rig.hold(s, *((u, 0.0) if index == 0 else (0.0, u)))
            first = t if first is None else first
            log.append((t, u))
        on = rig.clock() - first
        rest = rig.hold(on)                              # (a rest as long as it ran: the fall's tail)
    finally:
        _silence(rig)
    log.append((rest, 0.0))
    return log, rest + on


def _erm_record(rig, play, out, taus=None, delay=0.0):
    """`play()` between the start and the end of a phone recording (after the phone reports samples, then ERM_LEAD_S of rest); returns the frames (t, envelope)
    of the Hilbert envelope of the band-passed record on the run's clock with the rest's noise taken off, or None (said): the phone's record is aligned to
    the run's clock by the pad's sensor; a phone under seat_shaker_erm.PHONE_RATE_MIN refuses. Returns {'t', 'env' (the phone's), 'imu_noise' (the pad sensor's rest floor, taken off its envelope), 'noise' (its envelope at rest, the
    fit's noise floor), 'score' (the alignment's correlation), 'imu': (t, env) of the pad's own sensor over the same stretch or None}."""
    phone = getattr(rig, 'phone', None)
    if phone is None or not phone.start():
        return None
    from . import seat_shaker_erm as erm
    ask, waited, rate = getattr(phone, 'measured_rate', None), 0.0, None
    while waited < ERM_START_S - 1e-9:                   # (its buffer is empty just after the start: the noise window is of a recording that runs)
        rig.hold(0.25)
        waited += 0.25
        rate = ask() if ask is not None else None
        if rate:
            break
    if rate and rate < erm.PHONE_RATE_MIN:
        phone.finish()
        out("  phone: records at {:.0f} Hz, under {:.0f} Hz: the motors' model is left out".format(rate, erm.PHONE_RATE_MIN))
        return None
    t0 = rig.hold(ERM_LEAD_S)
    play()
    t1 = rig.clock()
    refs = {w: rig.stream(w).cut(t0 - 0.5, t1 + 1.0) for w in ('erm', 'hd') if rig.stream(w) is not None}
    got = phone_module.attach(rig, refs, out, taus=taus, delay=delay)
    if got is None:
        return None
    if got.get('rate') and got['rate'] < erm.PHONE_RATE_MIN:
        out("  phone: records at {:.0f} Hz, under {:.0f} Hz: the motors' model is left out".format(got['rate'], erm.PHONE_RATE_MIN))
        return None
    stream = got['stream']
    t, env = erm.band_envelope(stream.t, stream.a, t0 - 0.2, float(stream.t[-1]) - 0.1)
    if t is None:
        return None
    rest = env[(t >= t0) & (t < t0 + ERM_LEAD_S)]
    floor = float(math.sqrt((rest ** 2).mean())) if len(rest) else 0.0
    imu = rig.stream('erm')
    own = erm.band_envelope(imu.t, imu.a, t0 - 0.2, t1 + 1.0) if imu is not None and len(imu) > 64 else (None, None)
    imu, imu_floor = None, 0.0
    if own[0] is not None:                               # (the pad's sensor: its rest floor from the same stretch the phone's came from, taken off the same way)
        it, ie = own
        rest_imu = ie[(it >= t0) & (it < t0 + ERM_LEAD_S)]
        imu_floor = float(math.sqrt((rest_imu ** 2).mean())) if len(rest_imu) else 0.0
        imu = (it, [math.sqrt(max(e * e - imu_floor * imu_floor, 0.0)) for e in ie])
    return {'t': t, 'env': [math.sqrt(max(e * e - floor * floor, 0.0)) for e in env], 'score': (got.get('fit') or {}).get('score'), 'noise': floor,
            'imu': imu, 'imu_noise': imu_floor}


def _erm_frames(frames, t0, t1):
    """The frames (t, envelope) of a record's phone envelope, or of a pair given, from t0 to t1."""
    import numpy as np
    t, env = (np.asarray(frames['t']), np.asarray(frames['env'])) if isinstance(frames, dict) else (np.asarray(frames[0]), np.asarray(frames[1]))
    keep = (t >= t0) & (t < t1)
    return t[keep], env[keep]


def _erm_fit(rig, protos, out):
    """Every motor's step recordings in one phone record: {name: ErmModel fitted} (None per motor where it did not fit or the fit is not believed)."""
    from . import seat_shaker_erm as erm
    logs = {name: [] for name in protos}

    def play():
        for name, proto in protos.items():
            index = cal.MOTORS.index(name)
            for holds in _erm_sequences(index, proto.floor):
                logs[name].append(_erm_sequence(rig, index, holds))
    got = _erm_record(rig, play, out)
    if got is None:
        return {name: None for name in protos}
    fitted = {}
    for name, proto in protos.items():
        sequences = [{'holds': log, 'frames': _erm_frames(got, log[0][0] - 0.1, end)} for log, end in logs[name]]
        # the delay from the pad's own sensor (on the run's clock, the speed squared: no seat map), where its record is strong enough to fit; the phone gives the taus and
        # the level (its fit takes the schedule's offset into its delay, which the taus need: that shift stays in the phone's lateness, which is judged against its own record's
        # other trials). Else the phone's delay is the model's, relative to this record's alignment (the schedule cannot tell the pad's latency from its offset).
        delay, absolute = None, False
        if got.get('imu') is not None:
            pad = erm.ErmModel(proto.tau_up, proto.tau_down, proto.g, proto.floor, proto.delay, proto.c, proto.rates, None, proto.motor, None, proto.u_top)
            seq_pad = [{'holds': log, 'frames': _erm_frames(got['imu'], log[0][0] - 0.1, end)} for log, end in logs[name]]
            mp = erm.fit_steps(seq_pad, pad)
            if mp is not None and erm.fit_problem(mp, got.get('imu_noise') or 0.0) is None and 0.0 <= mp.delay < erm.DELAY_MAX * 0.98:
                delay, absolute = mp.delay, True
        m = erm.fit_steps(sequences, proto)
        why = erm.fit_problem(m, got.get('noise') or 0.0)
        if not why and absolute:
            m = erm.ErmModel(m.tau_up, m.tau_down, m.g, m.floor, delay, m.c, m.rates, dict(m.fit, delay='pad sensor'), m.motor, m.s, m.u_top)
        if not why and not absolute and m.delay < ERM_DELAY_WARN:
            out("  {} model: ALIGNMENT WARNING: the fitted delay {:.0f} ms is under {:.0f} ms (the phone's clock in this record is that far ahead of the run's): the lead learning that follows relies on the pad's own sensor".format(
                name, 1000.0 * m.delay, 1000.0 * ERM_DELAY_WARN))
        out("  {} model: {}".format(name, "not believed ({})".format(why) if why else
                                    "rise {} s, fall {} s, delay {} s ({}), vibration at the top {} mg (drive up to {:.2f}), error {:.1f} % of it".format(
                                        _f(m.tau_up), _f(m.tau_down), _f(m.delay), "from the pad sensor" if absolute else "delay relative to the alignment, not absolute", _f(m.c / cal.G * 1000.0, 0), m.u_top, 100.0 * m.fit['rms'])))
        fitted[name] = None if why else m
    return fitted


def _erm_patterns(models, felts):
    """{(name, rate): the kick pattern (seat_shaker_erm.best_pattern) where it makes a clearer beat than the inverse's, else None}: the motor coasts down slowly
    (the pad cannot brake), so at the higher rates the drive is a full-power kick shorter than the beat with an early cut-off, and the learning only moves it in time."""
    from . import seat_shaker_erm as erm
    patterns = {}
    for name, model in models.items():
        felt = (felts or {}).get(name)
        for rate in ERM_RATES:
            pattern = erm.best_pattern(model, rate, felt)
            patterns[(name, rate)] = pattern if erm.prefer_pattern(model, rate, pattern, felt) else None
    return patterns


def _erm_learn(rig, models, out, felts=None):
    """The learning: per motor and rate the lead and gain of the inverse (or the lead of the kick pattern where that makes the clearer beat: _erm_patterns), up to
    ERM_ITERATIONS recordings of ERM_RHYTHM_S rhythms (each followed by a rest as long as it ran). Returns {name: {rate: {'lead', 'gain', 'depth', 'err',
    'iterations', 'pattern' (the kick's 'on' s where one is played)}}}: the try of each rate with the smallest error against the rhythm (empty where no recording came)."""
    from . import seat_shaker_erm as erm
    patterns = _erm_patterns(models, felts)
    state = {(name, rate): {'lead': 0.0, 'gain': erm.GAIN_START, 'tries': [], 'done': False} for name in models for rate in ERM_RATES}
    for iteration in range(ERM_ITERATIONS):
        active = [k for k, s in state.items() if not s['done']]
        if not active:
            break
        started, drives = {}, {}

        def play():
            for name, rate in active:
                s = state[(name, rate)]
                pattern = patterns[(name, rate)]
                drive = (erm.pattern_drive(models[name], rate, pattern, ERM_RHYTHM_S, lead=s['lead']) if pattern else
                         erm.plan(models[name], erm.rhythm(rate), ERM_RHYTHM_S, lead=s['lead'], gain=s['gain']))
                try:
                    drives[(name, rate)] = drive
                    started[(name, rate)] = rig.play(cal.MOTORS.index(name), drive, erm.DT)
                    on = rig.clock() - started[(name, rate)]
                finally:
                    _silence(rig)
                rig.hold(on)                             # (a rest as long as it ran)
        got = _erm_record(rig, play, out, taus={'erm': (sum(m.tau_up for m in models.values()) / len(models), sum(m.tau_down for m in models.values()) / len(models)),
                                                'lra': phone_module.SCHEDULE_TAUS['lra']},
                          delay=sum(m.delay for m in models.values()) / len(models) if all(m.fit.get('delay') == 'pad sensor' for m in models.values()) else 0.0)        # (the template follows the motors just fitted)
        if got is None:
            out("  rhythms: no phone record{}".format(" in try {}".format(iteration + 1) if iteration else ""))
            break
        measured = {}
        for key in active:
            name, rate = key
            s = state[key]
            t0 = started[key]
            t, env = _erm_frames(got, t0 - 0.1, t0 + ERM_RHYTHM_S + 0.3)
            trial = erm.measure_trial(t, env, models[name].c, t0, rate, ERM_RHYTHM_S)
            if trial is None:
                s['done'] = True
                continue
            # what the model says of the drive that was played (the gap is the model's or the measurement's), and the pad's own sensor's lateness
            model_says = erm.model_trial(models[name], drives[key], t0, rate, ERM_RHYTHM_S)
            imu_lag = None
            if got.get('imu') is not None:
                it, ie = _erm_frames(got['imu'], t0 - 0.1, t0 + ERM_RHYTHM_S + 0.3)
                top = float(sorted(ie)[int(0.95 * len(ie))]) if len(ie) else 0.0
                own = erm.measure_trial(it, ie, top, t0, rate, ERM_RHYTHM_S) if top > 0.0 else None
                imu_lag = own['lag'] if own else None
            trial['phone_lag'] = trial['lag']
            # each sensor against what the model predicts it reads (the pad's: the speed squared, no seat map; the phone's: through the map), modulo the beat
            period = 1.0 / rate
            off = lambda got_lag, says: None if not says else (got_lag - says['lag'] + 0.5 * period) % period - 0.5 * period
            pad_says = erm.model_trial(models[name], drives[key], t0, rate, ERM_RHYTHM_S, seat=False) if imu_lag is not None else None
            measured[key] = (trial, model_says, imu_lag, off(imu_lag, pad_says) if imu_lag is not None else None, off(trial['phone_lag'], model_says))
        # the phone's lateness is judged against the other trials of its own record (a constant gap to the model is the pad's latency or the schedule's offset, the same in
        # all of them): one that sits off the record's median is a misaligned or drifting phone. Under three trials there is nothing to compare.
        phone_offs = sorted(m[4] for m in measured.values() if m[4] is not None)
        common = phone_offs[len(phone_offs) // 2] if len(phone_offs) >= 3 else None
        for key in active:
            if key not in measured:
                continue
            name, rate = key
            s = state[key]
            trial, model_says, imu_lag, pad_off, phone_off = measured[key]
            score = got.get('score')
            if imu_lag is not None:
                trial['lag'] = imu_lag                   # (the pad's sensor is on the run's clock: its lateness is the one used; the phone's reading is for the depth)
            if common is not None and phone_off is not None:
                period = 1.0 / rate
                spread = (phone_off - common + 0.5 * period) % period - 0.5 * period
                if abs(spread) > ERM_LAG_DIFF:
                    out("  {} {:.0f} Hz, try {}: the phone's lateness is {:+.0f} ms from the other trials' of its record (over {:.0f}): the alignment is off, the trial is not used".format(
                        name, rate, iteration + 1, 1000.0 * spread, 1000.0 * ERM_LAG_DIFF))
                    s['done'] = True
                    continue
            if imu_lag is not None and pad_off is not None and abs(pad_off) > ERM_LAG_DIFF:
                out("  {} {:.0f} Hz, try {}: the pad sensor's lateness is {:+.0f} ms from what the model predicts (over {:.0f}); the pad sensor's is used for the lead".format(
                    name, rate, iteration + 1, 1000.0 * pad_off, 1000.0 * ERM_LAG_DIFF))
            s['tries'].append((s['lead'], s['gain'], trial))
            out("  {} {:.0f} Hz, try {}: depth {:.2f} (model {}), lag {:.0f} ms (phone {:.0f}, pad sensor {}, model {}), alignment {}; lead {:+.0f} ms, gain {:.2f}, error {:.2f}".format(
                name, rate, iteration + 1, trial['depth'], _f(model_says and model_says['depth'], 2), 1000.0 * trial['lag'], 1000.0 * trial['phone_lag'],
                '-' if imu_lag is None else '{:.0f} ms'.format(1000.0 * imu_lag), '-' if not model_says else '{:.0f} ms'.format(1000.0 * model_says['lag']),
                _f(score, 2), 1000.0 * s['lead'], s['gain'], trial['err']))
            if len(s['tries']) > 1 and trial['depth'] < s['tries'][-2][2]['depth'] * ERM_GAIN_MIN:
                s['done'] = True
            else:
                s['lead'], s['gain'] = erm.ilc_update(s['lead'], s['gain'], trial)
    found = {name: {} for name in models}
    for (name, rate), s in state.items():
        if s['tries']:
            lead, gain, trial = min(s['tries'], key=lambda x: x[2]['err'])
            found[name][rate] = {'lead': round(lead, 4), 'gain': round(gain, 3), 'depth': round(trial['depth'], 3),
                                 'err': round(trial['err'], 3), 'iterations': len(s['tries'])}
            if patterns[(name, rate)]:
                found[name][rate]['pattern'] = round(patterns[(name, rate)]['on'], 3)
    return found


def _felt_share(motor, u_top):
    """The felt level as a share of the vibration at the motor's top drive `u_top` (cal.FEEL_UNIT over that step's 'seat' level, both in the shaker's units), or None where
    that step has no seat level."""
    peak = next((s.get('seat') for s in motor.get('steps') or () if abs(float(s.get('m', -1.0)) - u_top) < 1e-6), None)
    return min(cal.FEEL_UNIT / peak, 1.0) if peak else None


def erm_model_step(rig, motors, out=print, seated=None, own_seated=False):
    """The ERM motors' model and rhythm corrections ('erm_model' of the pad's entry) from the ladder's `motors` ({name: seat_shaker_cal.erm_motor}),
    with the phone: {name: model dict (seat_shaker_erm.ErmModel.to_dict, the per-rate corrections in 'rates')} or None (said). The seat's response (the output map) is
    the ladder's own where it was played seated (`own_seated`: the default calibration, whose ladder is the seated response, its levels in the shaker's units), else the
    empty chair's (a seated top-up pass's steps, `seated`: {name: steps}, replace it). A motor too faint on the phone to read its dynamics is refused, said (no model).
    Each motor's line says what the beat is at each rate: the model's plain on/off drive against the kick pattern, as depth and the share of the beat under the felt level.
    About 90 s; call it once the run's own phone record has been read (it starts the phone afresh). The motors are silent after it, whatever raises;
    an OSError (the controller re-enumerating) goes on to the caller's restart, anything else is said and nothing is stored."""
    from . import seat_shaker_erm as erm
    try:
        protos, felts = {}, {}
        for name, motor in motors.items():
            index = cal.MOTORS.index(name)
            start = motor.get('start')
            floor = max(start, erm.WEAK_FLOOR) if (start is not None and index == 1) else start
            steps = motor.get('steps') or ()
            mapped = erm.ladder_map(steps, floor, steps if own_seated else (seated or {}).get(name)) if floor else None
            if mapped is None:
                out("  {}: the ladder has no speed table read on the phone that rises with the drive, or no rising part of the seat's response: no model".format(name))
                continue
            try:
                protos[name] = erm.ErmModel(0.1, 0.1, mapped['g'], floor, motor=name, s=mapped['s'], u_top=mapped['u_top'])
                if own_seated or mapped['source'] == 'empty':
                    felts[name] = _felt_share(motor, mapped['u_top'])
                out("  {}: the seat's response is the {} chair's, rhythms up to drive {:.2f}{}".format(
                    name, 'seated' if own_seated or mapped['source'] == 'seated' else 'empty', mapped['u_top'],
                    '' if not felts.get(name) else "; felt from {:.0f} % of the vibration there".format(100.0 * felts[name])))
            except ValueError as e:
                out("  {}: the speed table is refused ({}): no model".format(name, e))
        if not protos:
            return None
        out("ERM motors' dynamics: steps, then rhythms of {} Hz".format(', '.join('{:.0f}'.format(r) for r in ERM_RATES)))
        fitted = {name: m for name, m in _erm_fit(rig, protos, out).items() if m is not None}
        if not fitted:
            out("  no step fitted: no model")
            return None
        found = _erm_learn(rig, fitted, out, felts)
        result = {}
        for name, model in fitted.items():
            felt = felts.get(name)
            for rate, row in found[name].items():
                kick = erm.best_pattern(model, rate, felt)
                if row.get('pattern') and kick:           # (the depth of what was played, read as the recording's is)
                    row['sim_depth'] = round(erm.model_trial(model, erm.pattern_drive(model, rate, kick, ERM_RHYTHM_S, lead=row['lead']), 0.0, rate, ERM_RHYTHM_S)['depth'], 3)
                else:
                    row['sim_depth'] = round(erm.achievable_depth(model, rate, erm.TARGET_LOW, erm.TARGET_HIGH, lead=row['lead'], gain=row['gain']), 3)
                row['sim_plain_depth'] = round(erm.achievable_depth(model, rate, erm.TARGET_LOW, erm.TARGET_HIGH, plain=True), 3)
                onoff = erm.onoff_levels(model, rate)
                row['sim_onoff'] = {'depth': round(erm.depth_of(onoff), 3), 'gap': None if not felt else round(erm.felt_gap(onoff, felt), 3)}
                if kick:
                    row['sim_kick'] = {k: round(v, 3) for k, v in kick.items()}
                out("  {} {:.0f} Hz: measured depth {:.2f}, simulated {:.2f} (plain drive {:.2f}){}".format(
                    name, rate, row['depth'], row['sim_depth'], row['sim_plain_depth'], "; the kick pattern is played" if row.get('pattern') else ""))
                out("    on/off drive: depth {:.2f}, {} of the beat under the felt level; kick pattern: {}".format(
                    row['sim_onoff']['depth'], '-' if felt is None else '{:.0f} %'.format(100.0 * row['sim_onoff']['gap']),
                    "none reaches a peak of {:.0f} x the felt level".format(erm.FELT_PEAK) if not kick else
                    "{:.0f} ms of drive at full, depth {:.2f}, {} of the beat under the felt level, peak {:.0f} % of the full vibration".format(
                        1000.0 * kick['on'], kick['depth'], '-' if felt is None else '{:.0f} %'.format(100.0 * kick['gap']), 100.0 * kick['peak'])))
            model.rates = found[name]
            model.fit = dict(model.fit, felt=None if felt is None else round(felt, 4))
            result[name] = model.to_dict()
        return result
    except OSError:
        raise
    except Exception as e:                                # (nothing here may stop a pass: the phone and the motors are no input of a decision)
        out("  the motors' model failed ({}): none stored".format(e))
        return None
    finally:
        _silence(rig)


def erm_model_stored(rig, item, out=print):
    """The ERM model step alone, for the pad's stored calibration `item` (the ladder's motors as stored, its conditions say whether it was made seated): about 2 minutes with the
    phone on the seat and the driver sitting still. {name: model dict} or None (said)."""
    motors = {name: m for name, m in (item.get('motors') or {}).items() if name in cal.MOTORS and isinstance(m, dict) and m.get('steps')}
    if not motors:
        out("The stored calibration has no ladder of the pad's motors: nothing to model. Run the calibration first.")
        return None
    return erm_model_step(rig, motors, out, own_seated=bool((item.get('conditions') or {}).get('seated')))


def shaker_settings(config_dir):
    """The seat shaker's settings as the app last had them (its app-wide store, seat_shaker.ini in `config_dir`, read
    through the model's own getters), for the process: {'device', 'engine', 'traction', 'output', 'outputs' (the
    pads and the Switch only: no sound output is played here), 'crossover', 'strengths', 'phone' (the stored phone address,
    '' where none)}."""
    from .model import Model
    Model.load_shaker_store(os.path.join(config_dir, 'seat_shaker.ini'))
    model = Model()
    outputs = tuple(o for o in model.get_seat_shaker_outputs() if o != 'audio')
    source, crossover = model.seat_shaker_crossover_source()
    logging.info("seat shaker: crossover in effect %s Hz, from %s", crossover, source)
    return {'crossover_source': source, 'device': model.get_seat_shaker_device(), 'engine': model.get_seat_shaker_engine(), 'traction': model.get_seat_shaker_traction(),
            'output': model.get_seat_shaker_output(), 'outputs': outputs, 'crossover': model.get_seat_shaker_crossover(),
            'strengths': model.get_seat_shaker_output_strengths(), 'phone': model.get_seat_shaker_phone(), 'system': model.get_seat_shaker_system()}


def pick_stretch(samples, seconds=REPLAY_S, start=None):
    """A stretch of a capture to play back: (frames [(s from its start, Sample)], marks [(s, text)], where it starts
    in the capture, what it holds). `samples`: (t, Sample) in order, read only as far as the stretch's end. `start`
    None: REPLAY_LEAD s before the first launch from a standstill (speed over 1 m/s after 2 s under 0.5), so an
    idle, the launch and what follows are in it; the capture's first `seconds` where there is none. The marks are
    the gear changes."""
    kept, head, still, first = [], [], None, None        # the last REPLAY_LEAD s; the capture's first `seconds`; since when it stands
    for t, sample in samples:
        first = t if first is None else first
        if start is None:
            if t < first + seconds:
                head.append((t, sample))
            kept.append((t, sample))
            while kept and kept[0][0] < t - REPLAY_LEAD:
                kept.pop(0)
            speed = getattr(sample, 'speed', None) or 0.0
            if speed < 0.5:
                still = t if still is None else still
            elif speed > 1.0:
                if still is not None and t - still >= 2.0:
                    start = kept[0][0]
                else:
                    still = None
        elif t >= start + seconds:
            break
        elif t >= start:
            kept.append((t, sample))
    if start is None:
        start, kept = (first or 0.0), head
    frames = [(t - start, sample) for t, sample in kept if start <= t < start + seconds]
    marks, gear, top, brake, handbrake = [], None, 0.0, 0.0, 0.0
    for t, sample in frames:
        now = getattr(sample, 'gear', None)
        if gear is not None and now is not None and now != gear:
            marks.append((t, 'gear {}>{}'.format(gear, now)))
        gear = now if now is not None else gear
        top = max(top, getattr(sample, 'speed', None) or 0.0)
        brake = max(brake, getattr(sample, 'brake', None) or 0.0)
        handbrake = max(handbrake, getattr(sample, 'handbrake', None) or 0.0)
    holds = {'seconds': frames[-1][0] if frames else 0.0, 'samples': len(frames), 'gear_changes': len(marks), 'top_speed': top,
             'brake': brake, 'handbrake': handbrake, 'game': getattr(frames[0][1], 'game', None) if frames else None,
             'standstill': sum(1 for _t, sample in frames if (getattr(sample, 'speed', None) or 0.0) < 0.5) / max(len(frames), 1) * (frames[-1][0] if frames else 0.0)}
    return frames, marks, start, holds


def live_player(settings, log=None, out=print, clock=time.monotonic, sleep=time.sleep):
    """() -> play(frames) for `replay`: the stretch through the seat shaker's own process, the one the app starts
    (seat_shaker_process.ShakerProcess: its synth, routing, guards, PadOutput and HdOutput, its calibration and its
    devices opened through the daemon as in a drive), fed each sample at its time as the telemetry listener feeds
    it, with `settings` (shaker_settings). The process writes what it commanded to a trace (seat_shaker_process.Trace).
    play returns (when the stretch started, when it ended, the trace's rows)."""
    import json
    from .seat_shaker_process import ShakerProcess

    def play(frames):
        trace = os.path.join(os.path.dirname(LOG), 'replay-trace-{}.jsonl'.format(os.getpid()))
        process = ShakerProcess(trace=trace, output=log)
        process.set_crossover(settings['crossover'])
        process.set_system(settings.get('system') or 'motor')        # (the controller system: 'motor' or 'sonic')
        process.set_strengths(settings['strengths'])
        process.set_config(True, settings['device'], settings['engine'], settings['traction'], settings['output'], None, settings['outputs'])
        process.start()
        try:
            waited, states = clock(), {}
            while clock() - waited < REPLAY_OPEN:
                states = process.output_states()
                if states and all(states.get(o, (False,))[0] for o in settings['outputs']):
                    break
                sleep(0.1)
            closed = [o for o in settings['outputs'] if not states.get(o, (False,))[0]]
            out("  the shaker's process plays {}{}".format(
                ', '.join(o for o in settings['outputs'] if o not in closed) or "nothing",
                '' if not closed else "; NOT open: " + '; '.join('{} ({})'.format(o, (states.get(o) or (False, 'no answer'))[1] or 'no reason given') for o in closed)))
            start = clock()
            for t, sample in frames:
                wait = start + t - clock()
                if wait > 0.0:
                    sleep(wait)
                process.offer(clock(), sample)
            end = clock()
            sleep(0.6)                                   # (the last sample goes stale: the process fades to silence itself)
        finally:
            process.stop()
        if process.dropped:
            out("  {} samples were not taken by the process in time".format(process.dropped))
        rows = []
        try:
            with open(trace) as f:
                for line in f:
                    try:
                        rows.append(json.loads(line))
                    except ValueError:
                        break                            # (a last line cut short)
            os.remove(trace)
        except OSError as e:
            out("  the process left no trace of what it commanded ({})".format(e))
        return start, end, rows
    return play


def replay(rig, frames, marks, play, out=print, record=None, before=None, info=None):
    """A stretch of a real drive played through the shaker's own live path (`play`: live_player's, or the tests') and
    measured by every sensor of `rig` throughout: what each second delivered at each sensor (with its SNR) against
    what the process commanded per output and per part, and for each event (the gear changes of `marks`, each coming
    of a clunk, a spin, a lock, ABS or a slide in the synth: cal.replay_events) whether the seat shows it, its peak
    and when. `before`: the ladder's result (its rest is the sensors' noise; none: a rest is measured here).
    `record`: a path the raw samples of every sensor, the mouse's reports and the commanded stream are written to
    (npz). Returns {'seconds': rows, 'events': rows, 'rows': the trace, 't0', 't1'}."""
    import json
    import numpy as np
    if before is None:
        noise, _rest_streams, mouse_floor, _t = _rest(rig, out)
        before = {'noise': noise, 'mouse_floor': mouse_floor, 'rows': []}
    noise, mouse_floor = before['noise'], before.get('mouse_floor')
    scales = {which: cal.scale_of(n) for which, n in noise.items()}
    out("Replay: {:.0f} s of the drive through the shaker's process, as in a game".format(frames[-1][0] if frames else 0.0))
    _phone_begin(rig)
    t0, t1, rows = play(frames)
    rig.hold(CHECK_OFF)                                  # (the motors' spin-down belongs to the record)
    streams = {which: rig.stream(which) for which in noise}
    phone = phone_module.attach(rig, streams, out)       # (developer's phone: a column of the report, no part of the seat's level or the events)
    phone_fit = phone and dict(phone['fit'], raw=phone['raw'])
    mouse = rig.stream('mouse')
    seconds = cal.replay_seconds(rows, t0, t1)
    pads = sorted({pid for row in seconds for pid in row['pads']})
    parts = [p for p in ('engine', 'thump', 'road', 'spin', 'lock', 'abs', 'slide') if any(row['parts'].get(p) for row in seconds)]
    out("Per second: commanded (mean; peak) per output and the synth's parts (mean level), then delivered at each sensor (mg RMS, SNR):")
    out("    s | {}{} | {} | {}{}".format(
        ' | '.join('{} strong weak peak'.format(p) for p in pads), ' | hd low high peak' if any(row['hd'] for row in seconds) else '',
        ' '.join(parts) or 'no part played', ' | '.join('{} mg SNR'.format(w) for w in sorted(streams)) + ' | seat mg' + (' | phone mg SNR' if phone else ''),
        ' | mouse counts/s um SNR' if mouse is not None else ''))
    for row in seconds:
        a, b = t0 + row['t'], t0 + row['t'] + 1.0
        levels = {w: cal.rms(streams[w].cut(a, b)) for w in streams}
        net = {w: cal.above(v, noise[w]['a']) for w, v in levels.items() if v is not None and cal.measurable(v, noise[w]['a'])}
        row['delivered'] = {w: [v, cal.snr(v, noise[w]['a'])] for w, v in levels.items()}
        row['seat'] = cal.seat(net, scales) if net else None
        cells = ['{:5d}'.format(row['t'])]
        cells += ['{:.2f} {:.2f} {:.2f}'.format(*row['pads'].get(p, (0.0, 0.0, 0.0))) for p in pads]
        if any(r['hd'] for r in seconds):
            cells.append('{:.2f} {:.2f} {:.2f}'.format(*(row['hd'] or (0.0, 0.0, 0.0))))
        cells.append(' '.join('{:.2f}'.format(row['parts'].get(p) or 0.0) for p in parts))
        cells += ['{} {}'.format(_mg(levels[w]), _f(cal.snr(levels[w], noise[w]['a']), 0)) for w in sorted(streams)]
        cells.append(_f(row['seat'], 0) if row['seat'] is not None else 'not measurable')
        if phone:
            level = cal.rms(phone['stream'].cut(a, b))
            row['phone'] = [level, cal.snr(level, phone['noise']['a'])]
            cells.append('{} {}'.format(_mg(level), _f(row['phone'][1], 0)))
        if mouse is not None:
            figures = cal.mouse_figures(mouse.cut(a, b))
            row['mouse'] = figures
            cells.append('{} {} {}'.format(_f(figures['counts'], 0), _f(figures['um'], 1),
                                           _f(cal.snr(None if figures['um'] is None else figures['um'] * 1e-6, mouse_floor), 0)))
        out('  ' + ' | '.join(cells))
    used = [row for row in seconds if row['seat'] is not None]
    out("  -> {} of {} s measurable at the seat (SNR {:.0f} or more on a sensor){}; commanded at most: {}{}".format(
        len(used), len(seconds), cal.SNR_MIN,
        '' if not used else ", {:.0f} mg mean, {:.0f} mg at most".format(sum(r['seat'] for r in used) / len(used), max(r['seat'] for r in used)),
        ', '.join('{} strong {:.2f} weak {:.2f}'.format(p, max((r['pads'].get(p) or [0, 0, 0])[0] for r in seconds), max((r['pads'].get(p) or [0, 0, 0])[1] for r in seconds)) for p in pads) or "no pad",
        '' if not any(r['hd'] for r in seconds) else ", hd {:.2f}".format(max(r['hd'][2] for r in seconds if r['hd']))))
    if not rows:
        out("  -> the process commanded nothing (no trace): the outputs did not open, see its lines above")
    events = []
    listed = cal.replay_events(rows, [(t0 + t, name) for t, name in marks])
    out("Events ({}: gear changes from the telemetry, the rest from the synth's parts; the first {} one by one):".format(len(listed), REPLAY_EVENTS))
    for t, name in listed:
        seen = {w: cal.event_seen(streams[w], t, noise[w]['a']) for w in streams}
        seen = {w: v for w, v in seen.items() if v is not None}
        best = max(seen.values(), key=lambda v: v['snr'] or 0.0) if seen else None
        events.append({'t': t - t0, 'name': name, 'seen': seen, 'shows': any(v['shows'] for v in seen.values())})
        if len(events) <= REPLAY_EVENTS:
            out("  {:6.2f} s {}: {}".format(t - t0, name, "no sensor read it" if not seen else '; '.join(
                "{} {} -> peak {} mg after {:.0f} ms, SNR {}{}".format(
                    w, _mg(v['before']), _mg(v['peak']), 1000.0 * v['delay'], _f(v['snr'], 0),
                    ": shows" if v['shows'] else ": does not show" if (v['snr'] or 0.0) >= cal.SNR_MIN else ": not measurable at this level")
                for w, v in sorted(seen.items()))))
    for name in sorted({e['name'].split(' ')[0] for e in events}):
        mine = [e for e in events if e['name'].split(' ')[0] == name]
        delays = sorted(v['delay'] for e in mine for v in e['seen'].values() if v['shows'])
        peaks = [max(v['peak'] for v in e['seen'].values() if v['shows']) for e in mine if e['shows']]
        out("  -> {}: shows at the seat in {} of {}{}".format(
            'gear changes' if name == 'gear' else {'thump': 'clunk'}.get(name, name), sum(1 for e in mine if e['shows']), len(mine),
            '' if not peaks else "; peak {} mg (median), {:.0f} ms after it (median)".format(_mg(sorted(peaks)[len(peaks) // 2]), 1000.0 * delays[len(delays) // 2])))
    if record:
        try:
            arrays = {}
            for which, stream in streams.items():
                arrays.update({which + '_t': stream.t, which + '_a': stream.a, which + '_g': stream.g})
            if getattr(rig, 'mouse', None) is not None:
                arrays.update(zip(('mouse_t', 'mouse_x', 'mouse_y'), (np.asarray(v, float) for v in rig.mouse.raw())))
            names = sorted({pid for row in rows for pid in (row.get('pads') or {})})
            part_names = sorted({p for row in rows for p in (row.get('parts') or {})})
            arrays['cmd_t'] = np.asarray([row['t'] for row in rows], float)
            arrays['cmd_split'] = np.asarray([row.get('split') or 0.0 for row in rows], float)
            arrays['cmd_scale'] = np.asarray([row.get('scale') or 0.0 for row in rows], float)
            arrays['cmd_hd'] = np.asarray([row.get('hd') or (0.0, 0.0, 0.0, 0.0) for row in rows], float).reshape(-1, 4)
            for i, pid in enumerate(names):
                arrays['cmd_pad{}'.format(i)] = np.asarray([(row.get('pads') or {}).get(pid) or (0.0, 0.0) for row in rows], float).reshape(-1, 2)
            arrays['cmd_parts'] = np.asarray([[(row.get('parts') or {}).get(p) or 0.0 for p in part_names] for row in rows], float).reshape(-1, len(part_names))
            if phone_fit:
                arrays.update(phone_raw_t=phone_fit['raw']['t'], phone_raw_a=phone_fit['raw']['a'], phone_t=phone['stream'].t, phone_a=phone['stream'].a)
            meta = {'phone': phone_fit and {k: phone_fit[k] for k in ('offset', 'scale', 'score')}, 't0': t0, 't1': t1, 'pads': names, 'parts': part_names, 'noise': noise, 'scales': scales, 'marks': marks, 'info': info,
                    'mouse_cpi': getattr(getattr(rig, 'mouse', None), 'cpi', None), 'mouse_floor': mouse_floor,
                    'ladder': before.get('rows'), 'seconds': seconds, 'events': events, 'snr_min': cal.SNR_MIN}
            np.savez_compressed(record, meta=json.dumps(meta, default=lambda v: list(v) if isinstance(v, (tuple, set)) else float(v)), **arrays)
            out("Raw samples of every sensor and the commanded stream: {}".format(record))
        except (OSError, TypeError, ValueError) as e:
            out("The raw samples were not written ({})".format(e))
    return {'seconds': seconds, 'events': events, 'rows': rows, 't0': t0, 't1': t1}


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


# -- the seated pass (--seated): the empty chair's readings again with a driver on the seat, stored beside them (cal.store_seated) --

SEATED_GRID = tuple(40.0 * 2.0 ** (i / 4.0) for i in range(13)) + (340.0,)      # 40 .. 340 Hz in 1/4 octaves (the empty run's 1/6 octave and its ladder's own frequencies are not added); the engine's top band reads over the phone's Nyquist: two rows placed from the phone's measured rate (_nyquist_rows)
SEATED_WEAK_MIN = 0.75               # the weak motor is played only at 0 or from here to 1.0 (never between)
SEATED_WEAK = (0.75, 0.8, 0.9, 1.0)  # its steps where the empty chair's run stored none in that range (and the seated run's ladder)
SEATED_FINE_AT = 0.5                 # the strong motor's fine steps run under this where nothing else says where it starts (the seated run: the controllers' own sensors are damped; rig.seated_start, the last seated calibration's start, comes first)
SEATED_ERM_OFF = 1.3                 # s of rest after an ERM step (the empty run's 1.0: the rotor and the seat ring for about 0.6 s, so the noise is read from SEATED_REST_ERM on)
SEATED_REST_ERM = (0.85, 1.15)       # s after the off that the ERM rest's noise is read over (0.15 s short of the next step: the phone's alignment is good to about 0.1 s)
SEATED_HD_OFF = 0.9                  # s of rest after a Switch tone (the empty run's 0.25: the actuator rings for about 0.6 s)
SEATED_REST_TONE = (0.6, 0.75)       # s after the tone that its rest's noise is read over (0.15 s short of the next tone)
SEATED_MARGIN = 0.3                  # s either side of a window that the high-pass reads (the ends of a short piece ring)


NYQUIST_ROWS_DEFAULT = (200.0, 213.0)             # the rows over the engine's top where the phone's rate is not known (a 412 Hz phone would refuse both)


def _nyquist_rows(rate=None):
    """The two extra rows of the seated sweep that read the Switch's response around the phone's Nyquist (the engine's top band is there): the played (quantized) frequencies nearest under
    rate / 2 - NYQUIST_BAND and over rate / 2 + NYQUIST_BAND, the nearest the phone's reading is not refused (phone_module.tone_line); NYQUIST_ROWS_DEFAULT with no rate. They are picked
    from the codes the Switch can play, so no row is quantized into the refused band."""
    if not rate:
        return NYQUIST_ROWS_DEFAULT
    nyquist = rate / 2.0
    codes = sorted({played_hz(nyquist - 4.0 * cal.NYQUIST_BAND + 0.25 * k, 'low') for k in range(0, int(8.0 * cal.NYQUIST_BAND / 0.25) + 1)})
    below = [hz for hz in codes if hz <= nyquist - cal.NYQUIST_BAND]
    above = [hz for hz in codes if hz >= nyquist + cal.NYQUIST_BAND]
    return (below[-1] if below else nyquist - 2.0 * cal.NYQUIST_BAND, above[0] if above else nyquist + 2.0 * cal.NYQUIST_BAND)


def _seated_frequencies(rate=None):
    """The Switch frequencies the seated sweep plays, played_hz, rising: SEATED_GRID and the two rows around the phone's Nyquist (_nyquist_rows), those within SWEEP_NEAR of the one before left out and
    (with the phone's measured `rate`) those it would refuse (phone_module.tone_line)."""
    out = []
    for hz in sorted({played_hz(h, 'low') for h in SEATED_GRID + _nyquist_rows(rate)}):
        if (not out or hz > out[-1] * SWEEP_NEAR) and not (rate and phone_module.tone_line(hz, rate)[1]):
            out.append(hz)
    return out


def _seated_steps(item, index):
    """The magnitudes the seated pass plays on a motor: the ones the empty chair's run played (item['motors'][name]['steps']), from one step under the
    motor's first turn (the steps under it show nothing); the weak motor's only from SEATED_WEAK_MIN (none stored there: SEATED_WEAK). Never above 1.0."""
    motor = (((item or {}).get('motors') or {}).get(cal.MOTORS[index])) or {}
    try:
        steps = sorted({round(float(s['m']), 3) for s in motor.get('steps') or () if isinstance(s, dict) and s.get('m')})
        turns = float(motor['turns']) if motor.get('turns') is not None else None
    except (TypeError, ValueError, KeyError):
        steps, turns = [], None
    if turns is not None:
        steps = [m for m in steps if m >= turns - 0.1 - 1e-9]
    steps = [m for m in steps if 0.0 < m <= 1.0]
    if index == 1:
        steps = [m for m in steps if m >= SEATED_WEAK_MIN - 1e-9] or list(SEATED_WEAK)
    return steps or list(ERM_COARSE)


def _hp_cut(stream, t0, t1, margin=SEATED_MARGIN):
    """`stream` over t0..t1 with what is under cal.SEATED_HP_HZ taken off (read with margins: cal.highpass). A rest is read with none (`margin` 0): its margins
    would hold the next step's start, whose leakage through the filter would be read as noise."""
    return cal.highpass(stream.cut(t0 - margin, t1 + margin)).cut(t0, t1)


def _empty_response(item, mode, hz):
    """The empty chair's sweep response (mg at SWEEP_AMP) of `mode` at `hz`, interpolated between its neighbours on log frequency and log level; None
    where it has none there (outside its readings, or a file without the per-side sweep)."""
    try:
        rows = ((item.get('sweep_sides') or {}).get(mode) or {}).get('response') or (item.get('sweep_response') if mode == 'both' else None) or ()
        rows = sorted((float(f), float(mg)) for f, mg, _src in rows if mg)
    except (TypeError, ValueError, AttributeError):
        return None
    for (f0, a0), (f1, a1) in zip(rows, rows[1:]):
        if f0 <= hz <= f1:
            x = 0.0 if f1 == f0 else math.log(hz / f0) / math.log(f1 / f0)
            return math.exp(math.log(a0) + x * (math.log(a1) - math.log(a0)))
    return next((a for f, a in rows if abs(f - hz) < 1e-6), None)


def seated(rig, stored, out=print, record=None, keys=None):
    """The seated pass on `rig`: the Switch's per-side sweep (SEATED_GRID, SWEEP_AMP under the stored limits, no top tones: nothing is driven harder than the
    empty chair's ladder and sweep were) and the pad's ladder (the magnitudes of the empty chair's run, the weak motor only from SEATED_WEAK_MIN; ERM_ON of drive and
    ERM_OFF of rest each), read on the phone (the same fits as the run's; the pad's levels through a high-pass over cal.SEATED_HP_HZ). `stored` {'erm': the stored
    calibration of the pad or None, 'hd': of the Switch controller or None}. `record`: a path the raw phone record and the schedule are written to (.npz:
    seated_reanalyse reads it again, so a mistake in the reading never needs another sit). Returns ({'erm': entry or None, 'hd': entry or None} for
    cal.store_seated, notes); see _seated_read for the rules of the reading. Nothing is stored here; the outputs are silenced where anything raises."""
    from .seat_shaker_hd import RESONANCE
    hd_item, erm_item = stored.get('hd'), stored.get('erm')
    play_hd, play_erm = rig.has('hd') and hd_item is not None, rig.has('erm') and erm_item is not None
    if not (play_hd or play_erm):
        raise RuntimeError("the seated pass needs the empty-chair calibration of these controllers first")
    if not _phone_begin(rig):
        raise RuntimeError("the phone did not start recording (check that phyphox is running with remote access on and the phone awake): nothing was played")
    sweep, steps = [], []
    freqs = _seated_frequencies(_phone_rate(rig)) if play_hd else []
    limit_rows = [[hz, a, None] for hz, a in cal.hd_limits(hd_item)] if play_hd else []
    out("Seated pass: sit still, with the phone where it was. Each step is played at a level a drive plays, none above the empty chair's.")
    try:
        t_rest = rig.hold(REST_S)
        if play_hd:
            out("Switch low band, {} frequencies (1/4 octave, 40 to 340 Hz) x {}, amplitude {:.2f} (under a limit), {:.1f} s a tone".format(
                len(freqs), len(SWEEP_MODES), SWEEP_AMP, MAX_ON))
            for hz in freqs:
                for mode in SWEEP_MODES:
                    amp = round(_sweep_amp(limit_rows, hz), 3)
                    side = (hz, amp, RESONANCE[1], 0.0)
                    t_on = rig.hold(MAX_ON, pair=(side if mode != 'right' else None, side if mode != 'left' else None))
                    t_off = rig.hold(SEATED_HD_OFF)
                    sweep.append({'hz': hz, 'mode': mode, 'amp': amp, 'window': (t_on + SWEEP_READ[0], t_on + MAX_ON - SWEEP_READ[1]),
                                  'rest': (t_off + SEATED_REST_TONE[0], t_off + SEATED_REST_TONE[1])})
        if play_erm:
            for index in (0, 1):
                for m in _seated_steps(erm_item, index):
                    if not 0.0 < m <= 1.0 or (index == 1 and m < SEATED_WEAK_MIN - 1e-9):
                        raise ValueError("a seated step the weak motor is never played at")
                    t_on = rig.hold(ERM_ON, *((m, 0.0) if index == 0 else (0.0, m)))
                    t_off = rig.hold(SEATED_ERM_OFF)
                    steps.append({'index': index, 'm': m, 'window': (t_off - MEASURE_S, t_off), 'rest': (t_off + SEATED_REST_ERM[0], t_off + SEATED_REST_ERM[1])})
    finally:
        _silence(rig)
    phone = getattr(rig, 'phone', None)
    streams = {w: rig.stream(w) for w in ('erm', 'hd') if rig.stream(w) is not None}
    got = phone_module.attach(rig, streams, out)
    started = getattr(phone, 'started', None)
    if record:
        _seated_save(record, getattr(phone, 'last', None), started, [w for w in rig.drive_log if started and w[0] >= started[0]],
                     {'t_rest': t_rest, 'sweep': sweep, 'steps': steps, 'freqs': freqs, 'stored': stored, 'play_hd': play_hd, 'play_erm': play_erm, 'keys': keys or {}}, out)
    if got is None:
        raise RuntimeError("the phone gave no usable record (see the lines above): the seated pass is read on it, so nothing is stored")
    return _seated_read(got, t_rest, sweep, steps, freqs, stored, play_hd, play_erm, out)


def _seated_save(path, data, started, drives, schedule, out):
    """The pass's raw phone record and everything needed to read it again (the schedule on the run's clock, the stored calibrations the pass is read against)
    to `path` (.npz: phone_t, phone_a, meta as JSON). Said; a failure is said and goes on (it is no part of the measurement)."""
    import json
    import numpy as np
    if data is None:
        out("  raw record: the phone gave none: nothing saved")
        return
    try:
        meta = dict(schedule, **{'kind': schedule.get('kind', 'seated')}, started=list(started) if started else None, drives=[list(w) for w in drives])
        os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
        np.savez_compressed(path, phone_t=data['t'], phone_a=data['a'], meta=json.dumps(meta, default=list))
        out("  raw record saved: {} (scripts/seat-shaker-calibrate.py --reanalyse reads it again)".format(path))
    except (OSError, TypeError, ValueError) as e:
        out("  raw record could not be saved ({})".format(e))


def seated_reanalyse(path, out=print):
    """Read a pass saved by _seated_save again with today's code (alignment, readings, rules): (results, notes) as seated returns them. Nothing is played or stored."""
    import json
    import numpy as np
    with np.load(path, allow_pickle=False) as z:
        data, meta = {'t': z['phone_t'], 'a': z['phone_a']}, json.loads(str(z['meta']))
    if meta.get('kind') == 'run':
        return _run_reanalyse(data, meta, out)
    if meta.get('kind') != 'seated':
        raise ValueError("{} is not a seated pass's record".format(path))
    fix = lambda rows, keys: [dict(r, **{k: tuple(r[k]) for k in keys if r.get(k) is not None}) for r in rows]
    sweep, steps = fix(meta['sweep'], ('window', 'rest')), fix(meta['steps'], ('window', 'rest'))
    drives = [tuple(w) for w in meta['drives']]
    got = phone_module.prepare(data, None, drives, tuple(meta['started']) if meta.get('started') else None, out, strict=True)
    if got is None:
        raise RuntimeError("the record could not be aligned with the schedule: nothing to read")
    stored = meta['stored']
    return _seated_read(got, meta['t_rest'], sweep, steps, meta['freqs'], stored, meta['play_hd'], meta['play_erm'], out)


def _run_reanalyse(data, meta, out):
    """A seated calibration's saved phone record read again: its alignment with the drives the run played and the phone's level (high-passed) in each drive
    against its rest, in the order played. The run's own analysis needs the controllers' sensors too (not saved): this is what a reading bug in the phone side
    would have shown. ({}, [])"""
    drives = [tuple(w) for w in meta['drives']]
    got = phone_module.prepare(data, None, drives, tuple(meta['started']) if meta.get('started') else None, out, strict=True)
    if got is None:
        raise RuntimeError("the record could not be aligned with the schedule: nothing to read")
    stream = got['stream']
    rest = cal.rms(cal.highpass(phone_module.quiet_window(stream))) or got['noise']['a']
    out("  {} drives; the phone's high-passed rest {:.2f} mg:".format(len(drives), 1000.0 * rest / cal.G))
    for i, (a, b, *_kind) in enumerate(drives):
        level = cal.rms(_hp_cut(stream, a + 0.3, b - 0.1)) if b - a > 0.6 else None
        out("  drive {:3d}: {:.1f} s at {:.1f}: {} mg, SNR {}".format(i + 1, b - a, a - drives[0][0], '-' if level is None else '{:.1f}'.format(1000.0 * level / cal.G), _f(cal.snr(level, rest), 1)))
    return {}, []


def _reanalyse(path, store, out, detail=None):
    """--reanalyse: a saved record read with today's code, printed; stored (a seated top-up pass only) with --store. Returns the exit code."""
    from . import seat_shaker_engchk, seat_shaker_speaker
    if seat_shaker_speaker.is_record(path):
        return seat_shaker_speaker.reanalyse_main(path, out, detail)
    if seat_shaker_engchk.is_record(path):
        return seat_shaker_engchk.reanalyse_main(path, out)
    try:
        results, notes = seated_reanalyse(path, out)
    except (OSError, ValueError, RuntimeError, KeyError) as e:
        out("Stopped: {}; nothing stored.".format(e))
        return 1
    for note in notes:
        out("Note: " + note)
    if not store:
        out("Nothing stored (--store stores what a seated pass would have).")
        return 0
    import json
    import numpy as np
    with np.load(path, allow_pickle=False) as z:
        keys = json.loads(str(z['meta'])).get('keys') or {}
    if not results or not any(results.values()):
        out("This record is not a seated pass's: nothing to store.")
        return 1
    try:
        cal.store_seated({keys[which]: item for which, item in results.items() if item and keys.get(which)})
    except (OSError, ValueError, KeyError) as e:
        out("Could not be stored ({}).".format(e))
        return 1
    out("Stored beside the empty-chair calibration in {}".format(cal.path()))
    return 0


def _seated_read(got, t_rest, sweep, steps, freqs, stored, play_hd, play_erm, out):
    """The seated pass's readings from the aligned phone record `got` (phone_module.prepare) and the schedule (`sweep`, `steps` as seated played them).
    The analysis runs in the seated units (cal.seated_units): a reading counts from cal.SEATED_SNR_MIN x the phone's noise, and the feel level is the
    seated one (cal.seated_feel_mg: the seat surface of a driver moves about a tenth of the bare seat's, so the empty chair's 100 mg is no seated
    threshold; the floors and the curves are the measured seated shape against that level). A reading is refused where the rests around it (their median) are louder than
    cal.SEATED_NOISE_X x the chair's own phone noise ('sit still'; where the stored calibration has none, the opening rest's), and the whole pass where over half are."""
    hd_item, erm_item = stored.get('hd'), stored.get('erm')
    stream, rate = got['stream'], got['rate']
    rest = stream.cut(t_rest, t_rest + REST_S)
    noise = cal.noise_of(rest)
    if noise is None:
        raise RuntimeError("the phone recorded no opening rest: nothing is stored")
    # (the rests are read in the readings' own band: high-passed at cal.SEATED_HP_HZ, against the empty chair's phone noise high-passed the same way; a calibration
    # made before that was stored has none: this pass's own opening rest, high-passed, stands for it)
    stored_noise = [((i or {}).get('phone_noise') or {}).get('a_hp') for i in (hd_item, erm_item)]
    stored_noise = [a for a in stored_noise if isinstance(a, (int, float)) and a > 0.0]
    opening = cal.rms(_hp_cut(stream, t_rest + 0.2, t_rest + REST_S - 0.3, margin=0.0)) or noise['a']      # (ends 0.3 s short: the first step's start must not read as noise)
    reference = min(stored_noise) if stored_noise else opening
    noise = dict(noise, a=opening)
    ceiling = cal.SEATED_NOISE_X * reference
    out("  phone: {:.0f} Hz, noise at rest {:.2f} mg; the empty chair's {} ({:.2f} mg): a rest over {:.2f} mg is 'sit still'".format(
        rate or 0.0, 1000.0 * noise['a'] / cal.G, "was" if stored_noise else "is not stored (calibrated before the seated pass existed): this pass's own opening rest stands for it",
        1000.0 * reference / cal.G, 1000.0 * ceiling / cal.G))
    notes = []
    if noise['a'] > ceiling:
        raise RuntimeError("sit still: the opening rest was {:.1f} x the chair's noise (limit {:.0f} x): nothing is stored".format(noise['a'] / reference, cal.SEATED_NOISE_X))
    refused = 0
    for group in (sweep, steps):
        # (a person's movement lasts: a rest counts as noisy where the middle of it and its neighbours' is over the ceiling, so one stray window does not refuse a reading)
        levels = [cal.rms(_hp_cut(stream, *item['rest'], margin=0.0)) or 0.0 for item in group]
        for i, item in enumerate(group):
            near = sorted(levels[max(i - 1, 0):i + 2])
            level = near[len(near) // 2] if len(near) == 3 else near[0]
            item['noisy'] = level > ceiling
            refused += bool(item['noisy'])
            if item['noisy']:
                out("  refused ({}): the rests around it read {:.2f} mg, {:.1f} x the chair's".format(
                    '{} {:.0f} Hz'.format(item['mode'], item['hz']) if 'mode' in item else '{} {:.3f}'.format(cal.MOTORS[item['index']], item['m']),
                    1000.0 * level / cal.G, level / reference))
    total = len(sweep) + len(steps)
    if refused * 2 > total:
        raise RuntimeError("sit still: {} of {} readings were over {:.0f} x the chair's noise at rest: nothing is stored".format(refused, total, cal.SEATED_NOISE_X))
    if refused:
        notes.append("{} of {} seated readings were refused (sit still): those frequencies and steps keep the empty chair's".format(refused, total))
    phone = {'stream': stream, 'rest': rest, 'rate': rate, 'noise': noise}
    _noise_bounded(opening)
    feel = cal.seated_feel_mg()
    out("  seated feel level: the constant {:.0f} mg at the body (the phone's noise at rest, {:.2f} mg, only decides whether a reading is valid); floors and curves are the measured seated shape against it, "
        "equal phone mg is equal felt, stored in the shaker's units (x{:.1f})".format(feel, 1000.0 * opening / cal.G, cal.FEEL_UNIT / feel))
    results = {'erm': None, 'hd': None}
    with cal.seated_units(feel):
        if play_hd:
            results['hd'] = _seated_hd(sweep, phone, hd_item, freqs, ceiling, reference, refused, out)
        if play_erm:
            results['erm'] = _seated_erm(steps, phone, erm_item, ceiling, reference, out, gain=cal.FEEL_UNIT / feel)
    for item in results.values():
        if item:
            item['feel'] = {'mg': round(feel, 2), 'gain': round(cal.FEEL_UNIT / feel, 3)}
    return results, notes


def _seated_hd(sweep, phone, item, freqs, ceiling, reference, refused, out):
    """The Switch's seated entry from its sweep (see seated): 'sweep_sides' {mode: _sweep_side's keys, 'ratio' [[Hz, seated / empty]]}, 'floors' {'low': [[Hz,
    floor]]} from the both-actuators table (cal.seated_floors; this is what the shaker plays), 'limits' [] (no top tone is played: the limits stay the
    empty chair's), 'phone_noise', 'sweep_grid'."""
    sides = {mode: _sweep_side([i for i in sweep if i['mode'] == mode], mode, phone, out) for mode in SWEEP_MODES}
    rounded = lambda table: [[hz, None if mg is None else round(mg, 1), source] for hz, mg, source in table]
    ratios = {}
    for mode, side in sides.items():
        ratios[mode] = []
        for hz, mg, _source in side['table']:
            empty = _empty_response(item, mode, hz) if mg else None
            if empty:
                ratios[mode].append([hz, round(mg / empty, 3)])
                out("  seated / empty {} {:.0f} Hz: {:.0f} mg against {:.0f} mg: x{:.2f}".format(mode, hz, mg, empty, mg / empty))
        values = sorted(r for _hz, r in ratios[mode])
        out("Seated over empty, {}: {}".format(mode, "median x{:.2f} over {} frequencies (x{:.2f} .. x{:.2f})".format(
            values[len(values) // 2], len(values), values[0], values[-1]) if values else "no frequency read on both"))
    # the seated floor is the empty floor over the both-actuators response ratio (phone against phone) where both neighbouring tones were read, else the empty chair's
    floors = cal.seated_floors(((item or {}).get('floors') or {}).get('low'), ratios['both'], freqs)
    out("Switch floors seated (the amplitude for the feel threshold; the empty chair's floor over the seated / empty response, the empty chair's where that was not read): "
        + ('  '.join('{:.0f} Hz {:.2f}{}{}'.format(hz, a, ' (unfeelable)' if flags else '', '' if r is None else ' (x{:.2f})'.format(r)) for hz, a, flags, r in floors) or "none (the empty chair stored no low-band floors)"))
    return {'kind': 'hd', 'phone_noise': {'a': phone['noise']['a'], 'rate': phone['rate'], 'reference': reference, 'ceiling': ceiling},
            'sweep_amp': SWEEP_AMP, 'sweep_grid': list(freqs), 'refused': refused,
            'sweep_sides': {mode: {'response': rounded(side['table']), 'rows': side['rows'], 'unfeelable': side['unfeelable'], 'ratio': ratios[mode]}
                            for mode, side in sides.items()},
            'floors': {'low': [[hz, a] for hz, a, _flags, _r in floors]} if floors else {},
            'floor_notes': {'low': [[hz, flags] for hz, _a, flags, _r in floors if flags]} if floors else {},
            'limits': []}


def _seated_erm(steps, phone, item, ceiling, reference, out, gain=1.0):
    """The pad's seated entry from its steps (see seated): per motor 'steps' [{'m', 'seat' (mg at the seat, the phone's, through the high-pass, or None),
    'snr', 'hz' (the spin frequency), 'why'}], 'curve' and 'start' (cal.seated_curve), 'full' (the seat level at its top step), 'ratio' [[m, seated / empty]];
    'knee' of the strong motor (cal.knee_entry, as the empty run's). Judged against the seated feel level (the caller's cal.seated_units); the levels stored
    ('seat', 'curve', 'full') are times `gain` (the shaker's units: the seated feel level is the shaker's FEEL_MG there), 'ratio' is the true seated / empty."""
    stream, noise = phone['stream'], phone['noise']
    quiet = cal.rms(cal.highpass(phone['rest']))
    scale = cal.scale_of(noise)
    motors = {}
    for index in (0, 1):
        name, rows = cal.MOTORS[index], []
        empty = {round(float(s['m']), 3): s.get('seat') for s in (((item.get('motors') or {}).get(name) or {}).get('steps') or ()) if isinstance(s, dict) and s.get('m')}
        for step in [s for s in steps if s['index'] == index]:
            cut = _hp_cut(stream, *step['window'])
            level = cal.rms(cut)
            row = {'m': step['m'], 'seat': None, 'snr': cal.snr(level, quiet), 'hz': None, 'why': None}
            if step.get('noisy'):
                row['why'] = 'sitting'
            elif level is None or not cal.measurable(level, quiet):
                row['why'] = 'noise'
            else:
                row['seat'] = cal.seat({'phone': cal.above(level, quiet)}, {'phone': scale})
                spin = cal.spin_hz(cut)[0]
                row['hz'] = spin
            before = empty.get(step['m'])
            row['ratio'] = round(row['seat'] / before, 3) if row['seat'] and before else None
            out("  seated {} {:.3f}: {} mg at the seat{}{}{}".format(
                name, step['m'], '-' if row['seat'] is None else '{:.0f}'.format(row['seat']),
                '' if row['hz'] is None else ', spin {:.1f} Hz'.format(row['hz']),
                '' if row['ratio'] is None else ' (the empty chair: {:.0f} mg: x{:.2f})'.format(before, row['ratio']),
                '' if not row['why'] else ' ({})'.format(row['why'])))
            rows.append(row)
        curve, start, why = cal.seated_curve(rows)
        if index == 1 and (start is None or start > SEATED_WEAK_MIN):       # (the weak motor plays from 0.75 whatever the seat shows: its measured shape is its curve)
            curve, start, why = cal.seated_weak(rows, SEATED_WEAK_MIN)
        full = next((r['seat'] for r in reversed(rows) if r['seat']), None)
        read = sum(1 for r in rows if r['seat'])
        motors[name] = {'steps': rows, 'curve': curve, 'start': start, 'full': full, 'flags': [why] if why else [], 'read': read, 'of': len(rows),
                        'ratio': [[r['m'], r['ratio']] for r in rows if r['ratio']]}
        out("Seated {} motor: {} of {} steps read{}".format(name, read, len(rows), "; the unread ones between read ones are interpolated in its curve" if read < len(rows) else ''))
        values = sorted(r['ratio'] for r in rows if r['ratio'])
        out("Seated over empty, {} motor: {}".format(name, "median x{:.2f} over {} steps (x{:.2f} .. x{:.2f})".format(
            values[len(values) // 2], len(values), values[0], values[-1]) if values else "no step read on both"))
        if why:
            out("  seated {} motor: {}: its empty-chair response curve stays".format(name, why))
    strong = motors['strong']
    knee = None
    if strong['curve'] and strong['full']:
        slope = cal.ss.feel_slope(cal.ss.curve_top(cal.ss.clean_curve(strong['curve']), cal.ss.FEEL_MG))
        knee = cal.knee_entry('erm_strong', strong['full'], strong['full'], slope=slope)
        out("Response curve's linear share seated, pad: {} {}".format('-' if knee['share'] is None else '{:.2f}'.format(knee['share']), knee['why']))
    for motor in motors.values():
        motor['steps'] = [dict(r, **({'seat': r['seat'] * gain} if r.get('seat') else {})) for r in motor['steps']]
        motor['curve'] = [[m, mg * gain] for m, mg in motor['curve']] if motor['curve'] else motor['curve']
        motor['full'] = motor['full'] * gain if motor['full'] else motor['full']
    return {'kind': 'erm', 'phone_noise': {'a': noise['a'], 'rate': phone['rate'], 'reference': reference, 'ceiling': ceiling}, 'motors': motors, 'knee': knee}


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
        if pair.get('full_mg'):
            out("The Switch at full amplitude, phone-true, mg at the seat: " + '  '.join('{:.0f} Hz {:.0f}'.format(hz, mg) for hz, mg in pair['full_mg']))
        out("Crossover: {} Hz ({}: {}). Strengths: pad {} %, Switch {} % (each plays its own band; neither is turned down to the other's ceiling, "
            "the response curve levels them, and the user's strength settings are left alone){}".format(
            pair['crossover'], pair['crossover_how'], pair.get('why') or "-", pair['strengths']['erm'], pair['strengths']['hd'],
            ''.join('. ' + f for f in pair['flags'])))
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


def open_rig(found, gate=None, mouse=None, cpi=None, out=print):
    """The outputs and the sensors of `found`, opened as the shaker opens them. `mouse`: find_mouse's, read along as a
    third sensor where its node opens (open_mouse; `cpi`: its counts per inch where given)."""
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
                    rig.models[which] = cal.model_key(target['ids'][0], target['ids'][1])
                except Busy:
                    raise
                except OSError as e:
                    logging.warning("%s: its motion sensor is not read (%s)", target['name'], e)
        if erm:
            rig.erm = PadOutput(erm['event'], gate.open_event, hold=True)
        if hd:
            rig.hd = HdOutput(hd['hidraw'], hd['event'], gate.open_event, gate.open_raw)
            from .seat_shaker_hd import amp_limit
            from .seat_shaker_process import _calibration
            limits = cal.hd_limits(_calibration(hd['ids'], hd['ids'][2]))
            if limits:                                   # (a step never asks for more than this controller's measured limit)
                rig.hd_cap = lambda hz, amp: min(amp, amp_limit(limits, hz))
        if mouse:
            rig.mouse = open_mouse(mouse, cpi, out)
    except BaseException:
        rig.close()
        gate.close()
        raise
    rig.gate = gate
    return rig


def _phone_url(text):
    import argparse
    try:
        return phone_module.check_url(text)
    except ValueError as e:
        raise argparse.ArgumentTypeError(str(e))


REBIND_SETTLE = 6.0              # s after a controller's nodes disappear (the broker's REBIND_CHECK is 5 s) before they are fetched again


SEATED_COUNTDOWN_S = 5.0             # s between "sit still" and the first step
PLAN_S = {'check': 40.0, 'interact': 240.0, 'run': 330.0}      # s of the three parts as the seated plan plays them (their holds x about 1.1: the phone's fetches, the sections' pauses; a test keeps them honest)


def plan_seconds(check=True, interact=False, calibrate=True):
    """{'check', 'interact', 'run', 'total' (s), 'text'} of the seated calibration's parts that are played."""
    parts = [(name, PLAN_S[name]) for name, on in (('check', check), ('interact', interact), ('run', calibrate)) if on]
    names = {'check': 'check', 'interact': 'interactions and kick tests', 'run': 'calibration (ladders, per-side sweeps, pitch, motor model)'}
    return {'total': sum(v for _n, v in parts), 'text': ', '.join('{} about {}'.format(names[n], _minutes(v)) for n, v in parts), **{n: v for n, v in parts}}


def _minutes(seconds):
    return '{:d}:{:02d} min'.format(int(seconds) // 60, int(seconds) % 60)


def rebound(error):
    """Whether `error` is what a controller re-enumerating under the run looks like: a write to or a read of a node that went
    (EPIPE, ENODEV, ENXIO), or a sensor that sent no samples. The proxy daemon rebinds a hung Switch Pro's driver and its nodes
    come back as new ones."""
    import errno
    return (isinstance(error, OSError) and error.errno in (errno.EPIPE, errno.ENODEV, errno.ENXIO)) or \
        (isinstance(error, RuntimeError) and 'sent samples' in str(error))


def main(argv=None, tools=None):
    """The calibration's command line (_main); `--engine-share` (replay's A/B of the Switch engine's cap) is put back as it was when it ends, whatever way it ends."""
    saved = seat_shaker_engine.ENGINE_SHARE
    try:
        return _main(argv, tools)
    finally:
        seat_shaker_engine.ENGINE_SHARE = saved


def _main(argv=None, tools=None):
    """`tools`: () -> an object with walk(path) -> (meta, (t, Sample) in order), capture_path(name), captures_dir()
    and config_dir(), the analysis scripts' own (scripts/seat-shaker-calibrate.py gives them): --replay reads a
    capture and the app's settings with them."""
    import argparse
    parser = argparse.ArgumentParser(description="Calibrate the seat shaker, seated (sit still on the chair; --empty: the developer's chair-empty diagnostic; --seated: the seated top-up pass after an empty calibration).")
    parser.add_argument('--pad', help="the rumble pad's name (default: the seat shaker's hidden pad)")
    parser.add_argument('--no-pad', action='store_true')
    parser.add_argument('--no-hd', action='store_true')
    parser.add_argument('--list', action='store_true', help="say which controllers and sensors would be used; nothing is opened")
    parser.add_argument('--no-store', action='store_true', help="measure and report only")
    parser.add_argument('--check', action='store_true', help="the 35 s check only: sensors, each actuator in steps up to what a drive plays, the Switch's path, hiding, lights")
    parser.add_argument('--replay', nargs='?', const='', metavar='CAPTURE', help="a strength ladder, then about 45 s of a recorded drive played through the shaker's own process with the app's settings, "
                        "measured by every sensor (chair empty; nothing stored; raw samples in replay-<date>.npz). CAPTURE: a capture's name or path (default: the newest)")
    parser.add_argument('--capture', dest='replay', metavar='PATH', help="the capture --replay plays from (the same as giving it to --replay)")
    parser.add_argument('--replay-from', '--start', dest='replay_from', type=float, metavar='S', help="where in the capture the stretch starts (default: 4 s before the first launch from a standstill)")
    parser.add_argument('--replay-seconds', '--seconds', dest='replay_seconds', type=float, metavar='S', help="the stretch's length (default 120; with --speaker-ab 30, 120 at most)")
    parser.add_argument('--engine-share', type=float, metavar='X', help="with --replay: the share of the Switch's capacity its engine is capped at, to compare seated (default {}; 0 or less: no cap)".format(seat_shaker_engine.ENGINE_SHARE))
    parser.add_argument('--mouse', metavar='VID:PID', help="developer's aid: read this mouse along as a third vibration sensor (docs/dev/sensor-mouse.md; scripts/dev-sensor-mouse.sh gives the access)")
    parser.add_argument('--mouse-cpi', type=float, metavar='N', help="the mouse's counts per inch (default: asked of the mouse where it can be, else 800, assumed)")
    parser.add_argument('--phone', metavar='http://HOST:PORT', type=_phone_url, help="developer's aid: a phone running phyphox (remote access on) read along as one more, absolute vibration sensor in --check, --replay and --interact (docs/dev/sensor-phone.md)")
    parser.add_argument('--check-first', action='store_true', help="run the check, then the calibration if it passed")
    parser.add_argument('--interact', action='store_true', help="how the actuators act together (about 3 min, after a passed check): summing, beats, timing; stored for the synth")
    parser.add_argument('--off-method', choices=OFF_METHODS, help="how the pad's motors are switched off in this run (default: both, as the shaker does)")
    parser.add_argument('--off-ab', action='store_true', help="compare the three ways of switching the pad's motors off (about 40 s, gentle; nothing stored)")
    parser.add_argument('--no-check', action='store_true', help="calibrate without a check passed in the last ten minutes")
    parser.add_argument('--empty', action='store_true', help="developer's diagnostic: the whole calibration with the chair EMPTY, as before the seated calibration (the default now: sit on the chair, still, feet down, hands off; "
                        "check and calibration run with you seated, about 6 minutes, and the result is what the shaker reads first)")
    parser.add_argument('--reanalyse', metavar='NPZ', help="read a seated pass's saved record again with the current code and print the readings (nothing played, nothing stored unless --store); "
                        "records are saved to ~/.cache/seat-shaker-calibrate/seated-<date>.npz by every seated pass")
    parser.add_argument('--engine-check', action='store_true', help="the seated engine baseline (about 3 minutes, sit still, the phone under you, needs the Switch and a phone): the shaker's own engine synth at the app's settings "
                        "(rpm 900 to 8000 at full throttle, idle closed) played as the Switch both sides, right only, left only, the pad only and the pad with the Switch, read on the phone; nothing stored, "
                        "raw record in engine-check-<date>.npz (--reanalyse reads it again)")
    parser.add_argument('--engine-legacy', action='store_true', help="with --engine-check: play the old chain (the engine at its own pitch on both actuators) instead of the engine law")
    parser.add_argument('--erm-model', action='store_true', help="the pad's motor model and rhythm learning only (about 2 minutes, sit still with the phone on the seat; needs the pad, the phone and a stored "
                        "calibration of the pad): read from the stored ladder, the result stored into that calibration's 'erm_model' (the rest of it stays)")
    parser.add_argument('--store', action='store_true', help="with --reanalyse: store the recomputed readings (as the pass would have)")
    parser.add_argument('--seated', action='store_true', help="the SEATED pass, started only once you sit on the chair (needs the empty-chair calibration of these controllers, and the phone): "
                        "the Switch's per-side sweep (1/4 octave, 40-340 Hz, no top tones) and the pad's ladder at the levels a drive plays, about 2 minutes, sit still; stored beside the empty chair's "
                        "calibration, which stays: the shaker then maps what is felt by the seated response and keeps the stricter limits of the two")
    parser.add_argument('--speaker', action='store_true', help="the speaker characterization suite (unattended, a water jug on the seat stands in for the driver; the phone under it; about 10 minutes): "
                        "every actuator as an emitter: the Switch's complex transfer per side, band and frequency, linearity, two tones, left + right and pad + Switch summation, attack "
                        "and release, the pad's motors' speed and dynamics; every condition repeated in a random order; nothing stored; raw record in speaker-<date>.npz (--reanalyse reads it again)")
    parser.add_argument('--speaker-ab', nargs=2, metavar=('A', 'B'), help="two builds or settings compared on the phone, interleaved A, B, A, B: each is TREE[@key=value,...] (a source tree, '.' this one, "
                        "and settings beyond the app's), played on --capture PATH [--start S] [--seconds N] through that build's own shaker process; nothing stored")
    parser.add_argument('--speaker-plan', action='store_true', help="print the speaker suite's plan and stop: nothing is opened or played")
    parser.add_argument('--speaker-fit', metavar='RECORD', help="fit Sonic target's model of the Switch's emitters from a speaker suite record (levels as a person's) and write it beside the calibration; nothing played")
    parser.add_argument('--speaker-fit-out', metavar='FILE', help="where --speaker-fit writes (default: seat-shaker-sonic-fit.json beside the calibration)")
    parser.add_argument('--speaker-fit-norm', nargs=2, metavar=('SEATED_NPZ', 'JUG_NPZ'), help="fit the jug-to-person factors again from two --replay records of the same stretch; nothing played or stored")
    parser.add_argument('--speaker-sections', metavar='LIST', help="only these sections of the suite, comma separated (transfer, linearity, twotone, detune, padsum, erm)")
    parser.add_argument('--speaker-repeats', type=int, metavar='N', help="how often every condition is played (default: 2 or 3 by section)")
    parser.add_argument('--speaker-seed', type=int, metavar='N', help="the seed of the suite's random order (default: drawn, printed and stored)")
    parser.add_argument('--speaker-rounds', type=int, metavar='N', help="with --speaker-ab: plays of each variant (default 3)")
    parser.add_argument('--speaker-load', choices=('jug', 'seated', 'empty'), default='jug', help="what is on the seat (default jug: readings are also given as a person's by the fitted "
                        "jug-to-person factors; seated and empty: as read)")
    args = parser.parse_args(argv)
    speaker_run = bool(args.speaker or args.speaker_ab or args.speaker_plan or args.speaker_fit_norm or args.speaker_fit)
    if args.engine_share is not None and args.replay is None:
        parser.error('--engine-share goes with --replay (it is the Switch engine\'s cap for the stretch played)')
    os.makedirs(os.path.dirname(LOG), exist_ok=True)
    # (seated is the default: one calibration, the driver on the chair, still. --empty is the diagnostic; the pass-only flags and --replay keep to themselves)
    default_run = not (args.check or args.check_first or args.interact or args.no_check or args.off_ab or args.seated or args.replay is not None or args.list or args.reanalyse or args.engine_check or args.erm_model or speaker_run)
    seated_run = not (args.empty or args.seated or args.off_ab or args.replay is not None or args.list or args.reanalyse or args.engine_check or args.erm_model or speaker_run)
    if default_run and not args.empty:
        args.check_first = True
    with open(LOG, 'w') as log:
        def out(line):
            print(line, flush=True)
            log.write(line + '\n')
            log.flush()
        logging.basicConfig(level=logging.INFO, format='%(message)s', handlers=[logging.StreamHandler(), logging.StreamHandler(log)], force=True)
        out("Seat shaker calibration, {}".format(time.strftime('%Y-%m-%d %H:%M:%S')))
        def detail(line):                                    # (the log only: a pass that prints a summary keeps its rows here)
            log.write(line + '\n')
            log.flush()
        if args.reanalyse:
            return _reanalyse(args.reanalyse, args.store, out, detail)
        if speaker_run and (args.check or args.check_first or args.interact or args.off_ab or args.seated or args.engine_check or args.erm_model or args.store or args.empty
                            or args.replay is not None and not args.speaker_ab):
            out("The speaker suite is a pass of its own: leave out the other passes' options (--capture, --start and --seconds go with --speaker-ab).")
            return 2
        if args.speaker_fit:
            import json
            from . import seat_shaker_speaker, seat_shaker_driver
            try:
                _plan, results, _readings = seat_shaker_speaker.reanalyse(args.speaker_fit, detail, detail)
                fit = seat_shaker_driver.fit_switch(results)
                fit['source'] = os.path.basename(args.speaker_fit)
                dest = args.speaker_fit_out or seat_shaker_driver.fit_path()
                with open(dest, 'w') as f:
                    json.dump(fit, f)
            except (OSError, ValueError, KeyError, RuntimeError) as e:
                out("Stopped: {}.".format(e))
                return 1
            out("Sonic target's model of the Switch from {}: {} frequencies, {:.0f} to {:.0f} Hz, the sides add as waveforms at {} of them (in power elsewhere), "
                "high tone x{:.2f}; written to {} (the calibration is not touched; delete the file to go back to the calibration's sweep)".format(
                    fit['source'], fit['rows'], fit['left'][0][0], fit['left'][-1][0], sum(1 for _hz, c in fit['cos'] if c), fit['high'], dest))
            return 0
        if args.speaker_fit_norm:
            from . import seat_shaker_speaker
            out("Jug to person, from {} (seated) and {} (jug):".format(*args.speaker_fit_norm))
            try:
                table = seat_shaker_speaker.fit_norm(args.speaker_fit_norm[0], args.speaker_fit_norm[1], out)
            except (OSError, ValueError, KeyError) as e:
                out("Stopped: {}.".format(e))
                return 1
            out("JUG_TO_PERSON = {!r}".format(table))
            return 0
        found = find(args.pad, not args.no_pad, not args.no_hd)
        for which, label in (('erm', "ERM pad (FF_RUMBLE)"), ('hd', "LRA controller (HD rumble)")):
            target = found[which]
            info = cal.device_info(target['ids'][0], target['ids'][1], 'erm' if which == 'erm' else 'lra') if target else None
            out("{}: {}".format(label, "none" if target is None else "{} ({}), sensor {}, key {}; {}".format(
                target['name'], target['event'], target['imu'] or "none", target['key'],
                "measured on this model over {}".format(info['verified']) if info['verified']
                else "this model was never measured by us: it is calibrated by what it plays, from its own sensor")))
        mouse = None
        if args.mouse:
            try:
                mouse = find_mouse(args.mouse)
            except ValueError as e:
                out(str(e))
                return 2
            out("Mouse sensor (developer's aid): {}".format("no mouse {} with a plain mouse interface is plugged in".format(args.mouse) if mouse is None
                else "{} ({}), raw node {}".format(mouse['name'], mouse['event'], mouse['hidraw'] or "none")))
        if args.list:
            return 0
        if args.speaker_plan:
            from . import seat_shaker_speaker
            return seat_shaker_speaker.main(args, found if any(found.values()) else {'erm': True, 'hd': True}, None, tools, out, detail)
        if not any(found.values()):
            out("No seat-shaker controller found: tick the controllers on the seat shaker page first (or name one with --pad).")
            return 2
        if not args.engine_check and not speaker_run and not any(t and t['imu'] for t in found.values()):
            out("Neither controller has a motion sensor node: nothing can be measured.")
            return 2
        phone_url = args.phone
        if not phone_url:
            try:
                phone_url = shaker_settings((tools() if callable(tools) else tools).config_dir() if tools is not None else os.path.join(os.path.expanduser('~'), '.config', 'oversteer'))['phone'] or None
            except Exception:                                # (no stored setting readable: as without one)
                phone_url = None
            if phone_url:
                out("Phone: {} (the address stored in the app's seat_shaker.ini, key seat_shaker_phone)".format(phone_url))
        if shaker_running():
            out("The seat shaker is running: switch it off in the app first (the calibration plays the controllers itself).")
            return 2
        if speaker_run:
            from . import seat_shaker_speaker
            return seat_shaker_speaker.main(args, found, phone_url, tools, out, detail, refind=lambda: find(args.pad, not args.no_pad, not args.no_hd))
        if args.engine_check:
            if args.check or args.check_first or args.interact or args.off_ab or args.seated or args.replay is not None or args.store:
                out("--engine-check is a pass of its own: leave out --check, --check-first, --interact, --off-ab, --seated, --replay and --store.")
                return 2
            from . import seat_shaker_engchk
            return seat_shaker_engchk.main(args, found, phone_url, tools, out)
        stretch = None
        if args.replay is not None:
            if tools is None:
                out("--replay reads a capture with the analysis scripts: run it as scripts/seat-shaker-calibrate.py --replay")
                return 2
            if args.engine_share is not None:
                seat_shaker_engine.ENGINE_SHARE = min(args.engine_share, 1.0) if args.engine_share > 0.0 else None       # (the shaker's thread in this process reads it per pass)
                out("The Switch's engine is capped at {} of its capacity (--engine-share).".format(seat_shaker_engine.ENGINE_SHARE or 'none'))
            kit = tools()
            path = kit.capture_path(args.replay) if args.replay else None
            if path is None:
                import glob
                names = sorted(glob.glob(os.path.join(kit.captures_dir(), '*.ovcap.gz')))
                path = names[-1] if names else None
            if path is None or not os.path.exists(path):
                out("No capture to play back ({}): name one after --replay.".format(path or kit.captures_dir()))
                return 2
            try:
                _meta, samples = kit.walk(path)
                frames, marks, start, holds = pick_stretch(samples, max(min(REPLAY_S if args.replay_seconds is None else args.replay_seconds, 120.0), 5.0), args.replay_from)
            except (OSError, ValueError) as e:
                out("The capture could not be read ({}).".format(e))
                return 2
            if len(frames) < 100:
                out("{} has no stretch to play from {} s.".format(path, _f(args.replay_from, 0)))
                return 2
            settings = shaker_settings(kit.config_dir())
            out("Replay of {} from {:.1f} s: {:.0f} s, {} samples ({}), {} gear changes, {:.1f} s at a standstill, top speed {:.0f} km/h, brake to {:.2f}, handbrake to {:.2f}".format(
                path, start, holds['seconds'], holds['samples'], holds['game'] or "game not said", holds['gear_changes'], holds['standstill'],
                3.6 * holds['top_speed'], holds['brake'], holds['handbrake']))
            out("The app's settings: outputs {}, engine {} %, traction {} %, crossover {} Hz, strengths {}".format(
                ', '.join(settings['outputs']) or "none", settings['engine'], settings['traction'], settings['crossover'],
                ', '.join('{} {} %'.format(k, v) for k, v in sorted(settings['strengths'].items())) or "all 100 %"))
            if not settings['outputs']:
                out("No pad or Switch output is ticked in the app: nothing would play.")
                return 2
            stretch = (frames, marks, settings, dict(holds, path=path, start=start))
        stored, keys = {}, {}
        if args.seated:
            if args.check or args.check_first or args.interact or args.off_ab or args.replay is not None:
                out("--seated is a pass of its own: leave out --check, --check-first, --interact, --off-ab and --replay.")
                return 2
            if not phone_url:
                out("The seated pass is read on the phone: give its address with --phone http://HOST:PORT or in the app's settings (see docs/seat-shaker.md).")
                return 2
            from .seat_shaker_process import _calibration, _unit_uniq
            stored = {which: _calibration(found[which]['ids'], found[which]['ids'][2]) if found[which] else None for which in ('erm', 'hd')}
            data = cal.load(fresh=True)
            keys = {which: cal.entry_key(data, found[which]['ids'][0], found[which]['ids'][1], _unit_uniq(found[which]['ids'][2])) if found[which] else None
                    for which in ('erm', 'hd')}       # (the keys the calibrations were found under: the stored one of the model where the address differs)
            seated_base = [which for which in ('erm', 'hd') if keys.get(which) and ((data['devices'].get(keys[which]) or {}).get('conditions') or {}).get('seated')]
            if seated_base:
                out("Stopped: the stored calibration of {} is already a seated one: the top-up pass is for an empty-chair calibration. Run the default calibration again instead.".format(
                    ' and '.join(seated_base)))
                return 2
            lacking = [label for which, label in (('erm', "the ERM pad"), ('hd', "the LRA controller")) if found[which] and stored[which] is None]
            if lacking or not any(stored.values()):
                out("Stopped: the seated pass needs the empty-chair calibration of these controllers first, and there is none for {}. Run the calibration with the chair empty "
                    "(scripts/seat-shaker-calibrate.py), then sit down and run --seated.".format(' or '.join(lacking) or "any of them"))
                return 2
        if not (args.check or args.check_first or args.no_check or args.off_ab or args.seated or args.erm_model or stretch or check_passed()):
            out("Stopped: no check passed in the last {:.0f} minutes. Run it first (--check, or --check-first to go on "
                "by itself), or --no-check to calibrate anyway.".format(CHECK_VALID / 60.0))
            return 3
        stores = not (args.no_store or args.check and not args.interact and not args.check_first or args.replay is not None or args.off_ab)
        if stores and not phone_url:
            out("Calibration needs a phone: strap a phone running phyphox to the seat (flat on the bare seat, screen up), and give its "
                "address with --phone http://HOST:PORT or in the app's settings; see docs/seat-shaker.md. Until then the shaker runs on "
                "the shipped best-guess defaults.")
            return 2
        for attempt in range(2):                         # (a rebind of the controller under the run: once more, from the start)
            restart = False
            rig, kept = None, None                           # (what a stop leaves stored)

            def terminated(_signum, _frame):                 # (SIGTERM, the app's stop: the cleanup below runs as for Ctrl-C)
                raise KeyboardInterrupt
            try:
                before = signal.signal(signal.SIGTERM, terminated)
            except ValueError:                               # (not the main thread: no handler can be set)
                before = None
            try:
                rig = open_rig(found, mouse=mouse, cpi=args.mouse_cpi, out=out)
                for which in ('erm', 'hd'):
                    reader = rig.imus.get(which)
                    out("  {} sensor: {}".format(which, "not read" if reader is None else "open, fuzz {} set to 0".format(reader.fuzz or "none")))
                if not any(r is not None for r in rig.imus.values()):
                    out("No motion sensor could be opened (see above): nothing can be measured.")
                    return 2
                if phone_url:
                    rig.phone = phone_module.Phone(phone_url, out=out)
                if seated_run or args.seated or args.erm_model:
                    rig.weak_min = SEATED_WEAK_MIN
                if seated_run and found.get('erm'):
                    try:                                         # (the last seated calibration's start of the strong motor: where the fine steps bracket)
                        from .seat_shaker_process import _calibration
                        last = _calibration(found['erm']['ids'], found['erm']['ids'][2]) or {}
                        if (last.get('conditions') or {}).get('seated'):
                            rig.seated_start = {0: float(last['motors']['strong']['start'])}
                    except Exception:
                        pass
                if args.off_method and rig.erm is not None:
                    rig.erm.OFF_METHOD = args.off_method
                    out("The pad's motors are switched off by: {}".format(args.off_method))
                if args.off_ab:
                    off_ab(rig, out)
                    return 0
                if args.erm_model:
                    if not found.get('erm') or getattr(rig, 'phone', None) is None:
                        out("--erm-model needs the pad and the phone (--phone http://HOST:PORT or the app's setting).")
                        return 2
                    item = cal.load(fresh=True)['devices'].get(found['erm']['key'])
                    if not isinstance(item, dict):
                        out("There is no stored calibration of the pad: run the calibration first.")
                        return 2
                    if not (item.get('conditions') or {}).get('seated'):
                        out("The stored calibration of the pad is an empty-chair one: --erm-model models the motors seated, from a seated ladder. Run the default calibration (seated) first.")
                        return 2
                    out("Sit still on the chair, the phone on the seat; starting in {:.0f} s".format(SEATED_COUNTDOWN_S))
                    time.sleep(SEATED_COUNTDOWN_S)
                    model = erm_model_stored(rig, item, out)
                    if not model:
                        out("No model: nothing stored.")
                        return 1
                    if args.no_store:
                        return 0
                    cal.store_erm_model(found['erm']['key'], model)
                    out("Stored in {} (the pad's 'erm_model'; the rest of the calibration is as it was)".format(cal.path()))
                    return 0
                if stretch:
                    frames, marks, settings, info = stretch
                    ladder_res = ladder(rig, out)
                    rig.release_outputs()                    # (the shaker's own process opens and plays them next)
                    time.sleep(1.0)
                    replay(rig, frames, marks, live_player(settings, log, out), out, before=ladder_res, info=info,
                           record=None if args.no_store else os.path.join(os.path.dirname(LOG), time.strftime('replay-%Y%m%d-%H%M%S.npz')))
                    return 0
                if seated_run and (args.check or args.check_first or args.interact or args.no_check or default_run):
                    plan = plan_seconds(bool(args.check or args.check_first), False, not (args.check and not args.check_first) and not (args.interact and not args.check_first))
                    out("Seated calibration plan: {} = {}".format(plan['text'], _minutes(plan['total'])))
                    out("Sit still on the chair, feet down, hands off the controllers and the wheel; starting in {:.0f} s".format(SEATED_COUNTDOWN_S))
                    time.sleep(SEATED_COUNTDOWN_S)
                if args.check or args.check_first:
                    out("Check before the calibration (up to what a drive plays, about 35 s; nothing is stored):")
                    items = check(rig, out, lambda: _sysfs_state(found), seated=seated_run)
                    failed = [name for name, ok, _text in items if not ok]
                    if any('no samples' in text for _name, ok, text in items if not ok):
                        raise RuntimeError("a motion sensor sent samples: none (its controller may have re-enumerated)")
                    if failed:
                        out("Check FAILED ({}): no calibration until it passes.".format(', '.join(failed)))
                        return 3
                    with open(CHECK_STAMP, 'w') as stamp:
                        stamp.write(time.strftime('%Y-%m-%d %H:%M:%S\n'))
                    out("Check passed: a calibration may run for the next {:.0f} minutes.".format(CHECK_VALID / 60.0))
                    if args.check and not args.interact:
                        return 0
                if (args.interact or args.check_first) and seated_run:
                    out("The interactions (how the motors and the Switch add, their timing, the kick tests) are not measured seated: the controllers' own sensors read them and the body damps "
                        "those; the stored ones, measured with the chair empty, stay as they are (run --empty --interact to measure them again).")
                    if args.interact:
                        return 0
                elif args.interact or args.check_first:
                    out("How the actuators act together (in-game levels; about six minutes):")
                    acting = interact(rig, out, record=None if args.no_store else os.path.join(
                        os.path.dirname(LOG), time.strftime('interact-%Y%m%d-%H%M%S.npz')), repeats=None)
                    if found.get('erm') and acting['sum'] and not args.no_store:
                        cal.store_interaction(found['erm']['key'], (found.get('hd') or {}).get('key'), acting)
                        out("Stored in {}".format(cal.path()))
                        kept = "the calibration was not stored; the interaction pass already was ({})".format(cal.path())
                    if args.interact:
                        return 0
                raw = os.path.join(os.path.dirname(LOG), time.strftime('seated-%Y%m%d-%H%M%S.npz'))
                if args.seated:
                    done, notes = seated(rig, stored, out, record=raw, keys=keys)
                else:
                    results, pair, notes = run(rig, out, seated=seated_run, record=raw if seated_run else None)
            except Busy as e:
                out("Stopped: {}".format(e))
                return 2
            except KeyboardInterrupt:
                out("Stopped; {}.".format(kept or "nothing stored"))
                return 130
            except (OSError, RuntimeError) as e:
                if rebound(e) and attempt == 0:
                    out("The Switch Pro Controller re-enumerated under the run ({}: the daemon's hang recovery binds its driver again): "
                        "waiting {:.0f} s for its nodes to settle, fetching them again, and starting over once.".format(e, REBIND_SETTLE))
                    restart = True
                else:
                    out("Stopped: {}; {}.{}".format(e, kept or "nothing stored", " The controller re-enumerated again: giving up." if rebound(e) else ""))
                    return 1
            finally:
                try:
                    if rig is not None:
                        rig.close()                          # (motors silent, the sensors' fuzz put back)
                        rig.gate.close()
                finally:
                    if before is not None:
                        signal.signal(signal.SIGTERM, before)
            if restart:
                time.sleep(REBIND_SETTLE)
                found = find(args.pad, not args.no_pad, not args.no_hd)
                continue
            break
        if args.seated:
            for note in notes:
                out("Note: " + note)
            if args.no_store:
                return 0
            try:
                cal.store_seated({keys[which]: item for which, item in done.items() if item and keys.get(which)})
            except (OSError, ValueError) as e:
                out("The seated pass was measured but could not be stored ({}): nothing stored; run it again.".format(e))
                return 1
            out("Stored beside the empty-chair calibration in {}".format(cal.path()))
            return 0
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
