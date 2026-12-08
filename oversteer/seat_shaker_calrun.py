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
CHECK_REST, CHECK_ON, CHECK_OFF, CHECK_MEASURE_S = 2.0, 0.7, 0.7, 0.3
CHECK_ERM = ((0, 0.30), (0, 0.45), (0, 0.60), (1, 0.45), (1, 0.70))       # (motor, magnitude)
CHECK_HD, CHECK_HD_AMP = (60.0, 120.0, 250.0), 0.3
CHECK_GAP = 0.25                 # s without a sample from the LRA controller's sensor: its input reports stopped
INTERACT_ON, INTERACT_OFF, INTERACT_MEASURE_S = 0.9, 0.9, 0.6       # (long enough for a beat of 2 Hz to show)
INTERACT_STRONG, INTERACT_WEAK, INTERACT_LOW = 0.6, 0.7, 0.45       # magnitudes: each motor, and the strong one for the split
INTERACT_AMP, INTERACT_HALF = 0.3, 0.2                              # the Switch's amplitude, and for the split
INTERACT_AWAY = 160.0                                               # Hz: the Switch's tone away from the motor's speed
BEAT_DEPTH = 0.2                 # a throb this deep (of the mean power), and this much over each part's own, is a beat
DELAY_STEP = 0.020               # s: a difference in onset under one packet period is not worth a delay
CHECK_RATE = 100.0               # Hz a motion sensor sends at least (the DualShock 250, the Switch about 200)

EV_SYN, EV_ABS, EV_MSC = 0x00, 0x03, 0x04
SYN_REPORT, SYN_DROPPED, MSC_TIMESTAMP = 0, 3, 5
EVENT = struct.Struct('llHHi')
ABSINFO = struct.Struct('6i')                    # value, minimum, maximum, fuzz, flat, resolution
EVIOCGRAB = 0x40044590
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
    the smallest recent delay between it and the arrival (a report's three samples arrive together; their stamps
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
            for _s, _u, kind, code, value in EVENT.iter_unpack(data[:len(data) - len(data) % EVENT.size]):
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
    """The check before a calibration, about 15 s, gentle, nothing stored: the sensors at rest, a few steps of each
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

    def step(label, **drive):
        """Play one step and rest; ({sensor: net m/s2 while it played}, whether any sensor saw it)."""
        rig.hold(CHECK_ON, **drive)
        t_off = rig.hold(CHECK_OFF)
        on = _views(rig, t_off - CHECK_MEASURE_S, t_off, cal.rms)
        t_end = t_off + CHECK_OFF
        after = _views(rig, t_end - CHECK_MEASURE_S, t_end, cal.rms)
        seen = any(v is not None and which in noise and v > cal.DETECT * noise[which]['a_max'] for which, v in on.items())
        loud = [which for which, v in after.items() if v is not None and which in noise and v > cal.DETECT * noise[which]['a_max']]
        if loud:
            quiet.append("{} ({} mg after)".format(label, ', '.join('{} {}'.format(w, _mg(after[w])) for w in loud)))
        return {which: cal.above(v, noise[which]['a']) for which, v in on.items() if v is not None and which in noise}, seen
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
                net, seen = step('LRA {:.0f} Hz'.format(hz), side=(hz, CHECK_HD_AMP, RESONANCE[1], 0.0))
            except OSError as e:
                failed = e
                break
            shown += seen
            parts.append("{:.0f} Hz at {:.1f}: {} mg at the seat ({})".format(
                hz, CHECK_HD_AMP, _f(cal.seat(net, scales), 0), ', '.join('{} {}'.format(w, _mg(v)) for w, v in sorted(net.items()))))
        say("LRA tones (played path)", failed is None and shown > 0,
            "the output failed: {}".format(failed) if failed is not None else '; '.join(parts) + ("" if shown else "; none showed"))
        stream = rig.stream('hd')
        if stream is None or len(stream) < 2:
            say("LRA input reports", False, "its sensor sent nothing: not measured")
        else:
            t = stream.cut(began, float('inf')).t
            gap = float(max(t[1:] - t[:-1])) if len(t) > 1 else float('inf')
            say("LRA input reports", gap < CHECK_GAP, "longest gap {:.0f} ms over {:.0f} s".format(gap * 1000.0, float(t[-1] - t[0]) if len(t) else 0.0))
    dropped = {which: reader.dropped for which, reader in (getattr(rig, 'imus', None) or {}).items() if reader is not None}
    say("Sensor overruns", not any(dropped.values()), ', '.join('{} {}'.format(w, n) for w, n in sorted(dropped.items())) or "none read")
    say("Silent after each step", not quiet, "all" if not quiet else "still moving after: " + '; '.join(quiet))
    if state is not None:
        (hidden_ok, hidden_text), (lights_ok, lights_text) = state()
        say("Hidden from games", hidden_ok, hidden_text)
        say("Lights", lights_ok, lights_text)
    return items


LAWS = {'amplitude': "they add in amplitude (in step)", 'power': "their powers add", 'less': "less than their powers together",
        'cancel': "less than the stronger alone: they cancel", 'unclear': "one is too small against the other to tell",
        None: "not measured"}


def interact(rig, out=print):
    """How an ERM pad and an LRA controller act together, about 25 s, gentle: each combination is played alone and
    together and the measured whole compared with its parts, at each sensor and at the seat (seat_shaker_cal.seat).
    Nothing here knows the devices: 'erm' is whatever plays FF_RUMBLE, 'hd' whatever plays a tone of a chosen
    frequency. Returns what is stored (seat_shaker_cal.store_interaction; the synth's part of it:
    interaction_use): {'sum': {'motors' | 'near' | 'pair' | 'split' | 'fill': [law, both over the power sum]},
    'beat': {the same keys: {sensor: [Hz, depth]}}, 'delay': {'erm': [s to 10 %, s to 63 %], 'hd': [...], 'gap': s
    the LRA starts ahead}, 'fill': {'gain', 'tone', 'same_line', 'useful'}}, each finding said with a one-line
    verdict through `out`."""
    from .seat_shaker_hd import RESONANCE
    t0 = rig.hold(CHECK_REST)
    noise = {which: cal.noise_of(rig.stream(which).cut(t0, t0 + CHECK_REST)) for which in ('erm', 'hd') if rig.stream(which) is not None}
    noise = {which: n for which, n in noise.items() if n}
    rates = {which: n['rate'] for which, n in noise.items()}
    scales = {which: cal.scale_of(n) for which, n in noise.items()}
    found = {'sum': {}, 'beat': {}, 'delay': {}, 'fill': {}}
    if not noise:
        out("Interaction: no motion sensor sent samples: nothing measured.")
        return found

    def burst(**drive):
        t_on = rig.hold(INTERACT_ON, **drive)
        t_off = rig.hold(INTERACT_OFF)
        cuts = {which: rig.stream(which).cut(t_off - INTERACT_MEASURE_S, t_off) for which in noise}
        net = {which: cal.above(cal.rms(cut) or 0.0, noise[which]['a']) for which, cut in cuts.items()}
        return {'t': (t_on, t_off), 'cut': cuts, 'net': net, 'seat': cal.seat(net, scales),
                'beat': {which: cal.beat(cut, rates[which]) for which, cut in cuts.items()},
                'hz': cal.resolve_hz([(cal.peak_hz(cut, rates[which]), rates[which]) for which, cut in cuts.items()])[0]}

    def together(key, name, a, b, both, what):
        """Say how `a` and `b` add in `both`. The law is judged on one sensor, the one that sees the two parts most
        alike (a law holds at a place: the seat's level, a mean over two places, does not keep it)."""
        def balance(which):
            x, y = a['net'].get(which) or 0.0, b['net'].get(which) or 0.0
            return min(x, y) / max(x, y) if max(x, y) > 0.0 else 0.0
        judge = max(sorted(noise), key=balance)
        law, ratio = cal.summing(a['net'].get(judge), b['net'].get(judge), both['net'].get(judge))
        found['sum'][key] = [law, ratio]
        deep = {which: (hz, depth) for which, (hz, depth) in both['beat'].items()
                if depth >= BEAT_DEPTH and depth >= max(a['beat'][which][1], b['beat'][which][1]) + BEAT_DEPTH}
        found['beat'][key] = {which: list(v) for which, v in deep.items()}
        out("{}: {} alone {} mg, {} mg; together {} mg at the seat ({}): {}{}. {}".format(
            name, what, _f(a['seat'], 0), _f(b['seat'], 0), _f(both['seat'], 0),
            ', '.join('{} {} + {} -> {} mg'.format(w, _mg(a['net'].get(w)), _mg(b['net'].get(w)), _mg(both['net'].get(w))) for w in sorted(noise)),
            LAWS[law], '' if ratio is None else ", {:.2f} of the power sum on the {} sensor".format(ratio, judge),
            "No beat." if not deep else "Beat: " + ', '.join('{:.1f} Hz, depth {:.2f} ({} sensor)'.format(hz, d, w) for w, (hz, d) in sorted(deep.items())) + "."))
        return law, ratio
    strong = weak = low = away = near = None
    if rig.has('erm'):
        strong, weak = burst(strong=INTERACT_STRONG), burst(weak=INTERACT_WEAK)
        both = burst(strong=INTERACT_STRONG, weak=INTERACT_WEAK)
        law, _r = together('motors', "ERM strong + weak", strong, weak, both, "strong {:.2f}, weak {:.2f}".format(INTERACT_STRONG, INTERACT_WEAK))
        out("  -> " + {'amplitude': "the two motors add more than the load sharing counts on (it adds powers): sharing between them is safe, and a little generous",
                       'power': "the load sharing between the two motors (powers added) holds",
                       'less': "the load sharing between the two motors makes up less than it counts on",
                       'cancel': "the motors work against each other at these speeds: sharing between them loses vibration",
                       'unclear': "the weak motor adds too little beside the strong one to matter in the sharing"}.get(law, "not measured"))
    if rig.has('hd'):
        def tone(hz, amp):
            return burst(side=(hz, amp, RESONANCE[1], 0.0))
        hz_away = played_hz(cal.clear_frequency(played_hz(INTERACT_AWAY, 'low'), list(rates.values())), 'low')
        speed = strong['hz'] if strong else None
        hz_near = played_hz(cal.clear_frequency(played_hz(min(max(speed or 50.0, 41.0), 300.0), 'low'), list(rates.values())), 'low')
        away = tone(hz_away, INTERACT_AMP)
        if strong:
            near = tone(hz_near, INTERACT_AMP)
            out("ERM strong motor's speed at {:.2f}: {} Hz; the LRA near it at {:.0f} Hz, away at {:.0f} Hz".format(
                INTERACT_STRONG, _f(speed, 0), hz_near, hz_away))
            law_near, _r = together('near', "ERM strong + LRA near its speed", strong, near, burst(strong=INTERACT_STRONG, side=(hz_near, INTERACT_AMP, RESONANCE[1], 0.0)),
                                    "strong {:.2f}, LRA {:.0f} Hz at {:.1f}".format(INTERACT_STRONG, hz_near, INTERACT_AMP))
            law_away, _r = together('pair', "ERM strong + LRA away from it", strong, away, burst(strong=INTERACT_STRONG, side=(hz_away, INTERACT_AMP, RESONANCE[1], 0.0)),
                                    "strong {:.2f}, LRA {:.0f} Hz at {:.1f}".format(INTERACT_STRONG, hz_away, INTERACT_AMP))
            out("  -> " + ("near the motor's speed the two beat or cancel: keep the LRA's tone off the motor's speed where both play (the crossover does)"
                           if found['beat'].get('near') or law_near == 'cancel'
                           else "the ERM pad and the LRA add as unrelated vibrations at both frequencies" if law_near == law_away == 'power'
                           else "near: {}; away: {}".format(LAWS[law_near], LAWS[law_away])))
            # the handoff: a part of each (what a split at the crossover plays) against what the sharing counts on
            low, half = burst(strong=INTERACT_LOW), tone(hz_near, INTERACT_HALF)
            law, ratio = together('split', "Crossover split (a share on each)", low, half, burst(strong=INTERACT_LOW, side=(hz_near, INTERACT_HALF, RESONANCE[1], 0.0)),
                                  "strong {:.2f}, LRA {:.0f} Hz at {:.1f}".format(INTERACT_LOW, hz_near, INTERACT_HALF))
            out("  -> " + ("not measured" if ratio is None else
                           "a split between the two controllers delivers {:.0f} % of what the sharing counts on (powers added){}".format(
                               100.0 * ratio, ": it holds" if 0.85 <= ratio <= 1.2 else ": more than counted" if ratio > 1.2
                               else ": the crossover region is weaker than either controller alone would be")))
            # timing: each one's onset on its own sensor, from the bursts above
            delays = {}
            for name, played, which in (('erm', strong, 'erm'), ('hd', away, 'hd')):
                which = which if which in noise else next(iter(noise))
                rise, _fall = cal.envelope_times(rig.stream(which), played['t'][0], played['t'][1], played['net'][which], noise[which]['a'])
                delays[name] = [rise.get(0.1), rise.get(0.63)]
            found['delay'] = delays
            first = {name: d[0] for name, d in delays.items()}
            out("Timing, command to motion: ERM strong motor {} s to 10 %, {} s to 63 %; LRA {} s to 10 %, {} s to 63 %".format(
                _f(delays['erm'][0]), _f(delays['erm'][1]), _f(delays['hd'][0]), _f(delays['hd'][1])))
            if None in first.values():
                out("  -> an onset was not found: no advice on a delay")
            else:
                gap = first['erm'] - first['hd']
                found['delay']['gap'] = gap
                out("  -> " + ("the two start within a packet period of each other ({:+.0f} ms): no delay needed".format(1000.0 * gap)
                               if abs(gap) < DELAY_STEP else
                               "the {} is {:.0f} ms ahead: an event played on both (a clunk, a bump) would be one event with the {} delayed by that".format(
                                   'LRA' if gap > 0 else 'ERM pad', 1000.0 * abs(gap), 'LRA' if gap > 0 else 'ERM pad')
                               + (": the synth holds it back {:.0f} ms".format(1000.0 * min(abs(gap), cal.DELAY_MAX)))))
        if weak:
            # the ERM pad's light motor beside the LRA's tone: more vibration, and is the tone still the tone?
            both = burst(weak=INTERACT_WEAK, side=(hz_away, INTERACT_AMP, RESONANCE[1], 0.0))
            law, ratio = together('fill', "ERM weak motor filling the LRA", weak, away, both,
                                  "weak {:.2f}, LRA {:.0f} Hz at {:.1f}".format(INTERACT_WEAK, hz_away, INTERACT_AMP))
            which = 'hd' if 'hd' in noise else next(iter(noise))
            alone, with_it = cal.tone(away['cut'][which], hz_away), cal.tone(both['cut'][which], hz_away)
            gain = both['seat'] / away['seat'] if both['seat'] and away['seat'] else None
            kept = with_it / alone if alone and with_it else None
            lines = cal.peak_hz(away['cut'][which], rates[which]), cal.peak_hz(both['cut'][which], rates[which])
            same = None not in lines and abs(lines[0] - lines[1]) <= 3.0
            useful = gain is not None and kept is not None and gain >= 1.1 and same and 0.85 <= kept <= 1.15
            found['fill'] = {'gain': gain, 'tone': kept, 'same_line': bool(same), 'useful': bool(useful)}
            out("  the seat gets {} x the LRA alone; the tone itself ({} sensor) is {} x what it was; the strongest line {}".format(
                _f(gain, 2), which, _f(kept, 2), "is still the LRA's" if same else "is no longer the LRA's"))
            out("  -> " + ("not measured" if gain is None or kept is None else
                           "useful: the light motor adds vibration under the LRA's tone without displacing it; the synth lets it make up what the LRA's protection takes off" if useful
                           else "it adds, but it takes the tone over: only where the pitch does not matter" if gain >= 1.1
                           else "it adds nothing worth its noise beside the LRA"))
    use = cal.interaction_use(found)
    out("For the synth: the ERM motors add by exponent {:.0f}, the two controllers by {:.0f} (2: powers, 1: amplitudes); {}; the weak motor {} under the LRA.".format(
        use['motors'], use['pair'],
        "no output is held back" if not use['delay'] else "the {} is held back {:.0f} ms".format('LRA' if use['delay'] > 0 else 'ERM pad', 1000.0 * abs(use['delay'])),
        "fills in" if use['fill'] else "does not fill in"))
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
    parser.add_argument('--check', action='store_true', help="the 15 s check only: sensors, a few gentle steps, the Switch's path, hiding, lights")
    parser.add_argument('--check-first', action='store_true', help="run the check, then the calibration if it passed")
    parser.add_argument('--interact', action='store_true', help="how the actuators act together (about 25 s, after a passed check): summing, beats, timing; stored for the synth")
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
        if not (args.check or args.check_first or args.no_check or check_passed()):
            out("Stopped: no check passed in the last {:.0f} minutes. Run it first (--check, or --check-first to go on "
                "by itself), or --no-check to calibrate anyway.".format(CHECK_VALID / 60.0))
            return 3
        rig = None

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
            if args.check or args.check_first:
                out("Check before the calibration (gentle, about 15 s; nothing is stored):")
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
                out("How the actuators act together (gentle, about 25 s):")
                acting = interact(rig, out)
                if found.get('erm') and acting['sum'] and not args.no_store:
                    cal.store_interaction(found['erm']['key'], (found.get('hd') or {}).get('key'), acting)
                    out("Stored in {}".format(cal.path()))
                if args.interact:
                    return 0
            results, pair, notes = run(rig, out)
        except Busy as e:
            out("Stopped: {}".format(e))
            return 2
        except KeyboardInterrupt:
            out("Stopped; nothing stored.")
            return 130
        except (OSError, RuntimeError) as e:
            out("Stopped: {}; nothing stored.".format(e))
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
