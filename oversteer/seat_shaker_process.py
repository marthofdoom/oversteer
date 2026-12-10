"""Seat shaker in a process of its own (the vibration synth, seat_shaker, to a game controller's rumble motors), so it
keeps going when the GUI is busy and nothing it does can hold up the listener or the FFB engine.

    GUI process                                       shaker process ('countersteer-shaker')
    telemetry listener --offer()--> ShakerProcess     _child_main: select on the socket, a pass every TICK
        a small tuple of the Sample's fields,         the newest samples applied, the synth rendered, the two
        one non-blocking send on a SEQPACKET pair     bands measured, the pad's one FF_RUMBLE effect updated
        (dropped when full: the child is behind)      only when a magnitude changed (ERM pads: ~8 ms USB)
    settings (cfg) -------------------------------->  device, engine and traction level
    supervisor thread: spawns, stops, restarts

- Nothing in the GUI process waits on the child: offer() is one dict-free tuple and a non-blocking send; the
  supervisor thread (the only one that spawns or reaps) polls once a second. Off, there is no child.
- The child dies with the GUI: PR_SET_PDEATHSIG (SIGTERM), and EOF on the socket. Its exit (any way) stops the
  effect and closes the pad; if it is killed outright the kernel stops the effects when the device closes.
- The outputs are a set (ids: 'pad:NAME' a rumble pad by name, 'pad:' the first one, 'audio', 'hd'): every chosen one
  gets the same synth through its own mapping, and each is opened, retried and lost on its own (one unplugged does not
  stop the others). No device node is opened by two outputs: a pad another output already plays is skipped.
- Output 'audio' plays the synth's 48 kHz waveform on a sound output instead (seat_shaker_audio, GStreamer).
- Output 'hd' plays the engine's frequency on a Switch Pro Controller's actuators (seat_shaker_hd: raw rumble reports
  beside the kernel driver, silence guaranteed by a kernel-side effect); where the raw path cannot be used the same
  controller plays through the FF_RUMBLE path above. Only that controller is ever opened for it.
- Silence when no sample arrived for STALE s (the game closed, the GUI hung) or the game says it is not running.
- A real device only: the pad is opened by its event node; no virtual device is ever created. Wheels (they have
  FF_CONSTANT or FF_SPRING) are never chosen."""
import ctypes
import logging
import math
import os
import pickle
import select
import signal
import socket
import sys
import threading
import time

from . import seat_shaker as ss
from . import seat_shaker_cal as _cal

TICK = 0.010                    # s between passes (and between pad updates at most: the pad's USB ~8 ms)
TICK_HD = 0.005                 # s between passes while the Switch controller's raw output is open (seat_shaker_hd.PERIOD)
STALE = 0.5                     # s without a sample: silence
KEEPALIVE = 20.0                # s: the effect's length is 65 s; sent again before it runs out
EFFECT_MS = 0xFFFF
MAX_MESSAGE = 1 << 16
TEST_REASONS = {'off': "Turn the shaker on and choose the sound output first.", 'stopped': "The shaker is not running yet.",
                'silent': "The shaker did not answer.", 'closed': "The audio output is not open."}      # (the web page's wording)
TEST_ANSWER_S = 0.5                                # s the Test button waits for the process to say whether it plays
RESTART_DELAYS = (1.0, 5.0, 30.0)
HEALTHY = 60.0                  # s a child lives before the restart count starts again
PR_SET_PDEATHSIG = 1
PR_SET_NAME = 15

CHILD_CODE = ("import sys, pickle, base64; sys.path[:] = pickle.loads(base64.b64decode(sys.argv[1])); "
              "from oversteer.seat_shaker_process import _child_entry; _child_entry(int(sys.argv[2]), int(sys.argv[3]), *sys.argv[4:5])")


# -- the pad --

def _calibration(ids, uniq=None):
    """The stored calibration of the controller `ids` ((vendor, product), None unknown) with the address `uniq`, or
    None; a file that cannot be read is no calibration."""
    if not ids:
        return None
    try:
        return _cal.entry(_cal.load(), ids[0], ids[1], _unit_uniq(uniq))
    except Exception:
        logging.exception("Seat shaker: reading the calibration")
        return None


def _hd_duty_limit():
    from .seat_shaker_hd import DUTY_LIMIT
    return DUTY_LIMIT


def _unit_uniq(uniq):
    """A device's evdev uniq as the calibration keys it: the same filter as node_ids, which the calibration's run
    names the unit with (a filler serial, the Switch Pro's 000000000001 on USB, is no address: None)."""
    from .proxy.spec import usable_uniq
    return uniq if usable_uniq(uniq) else None


def _interaction(ids, uniq):
    """What the synth takes from this pad's interaction pass (seat_shaker_cal.interaction_use): the defaults where
    there is none."""
    try:
        entry = _cal.interaction_of(_cal.load(), _cal.key_of(ids[0], ids[1], uniq)) if ids else None
        why = _cal.delay_why(entry)
        if why:
            logging.info("Seat shaker: %s", why)
        return _cal.interaction_use(entry)
    except Exception:
        logging.exception("Seat shaker: reading the calibration")
        return _cal.interaction_use(None)


class Kick:
    """Full magnitude for a time at a motor's start from rest, the time by the magnitude commanded (the interaction
    pass measured, per target magnitude, the time the full drive takes to bring the motor to that target's level
    without a bump of its own: seat_shaker_cal.kick_verdict). `table`: ((target, s) ...) ascending. step(magnitude,
    now): at a start the time is read from the table at the commanded magnitude (between two targets: linear; over
    the highest: its time; under the lowest: no kick), and while the magnitude keeps rising in the first
    KICK_MAX_S the longest time asked so far holds, and where it falls the kick ends at the time for the magnitude then; nothing else changes. A start counts only after the motor was
    off for `rest` s (its measured fall, else seat_shaker_cal.KICK_REST): before that the rotor still turns, a kick
    was never measured there and would be a bump of its own, and a magnitude that flickers about the motor's floor
    would be kicked again and again. It is applied before the duty guards, so they count it as any magnitude."""

    def __init__(self, table, rest=None):
        self.table = sorted((float(t), float(s)) for t, s in table)
        self.rest = _cal.KICK_REST if rest is None else rest
        self.until, self.began, self.off_since, self.last, self.kicked = None, None, float('-inf'), 0.0, False

    def seconds(self, magnitude):
        """The kick's time at this commanded magnitude (0: none)."""
        if not self.table or magnitude < self.table[0][0] - 1e-9:
            return 0.0
        for (t0, s0), (t1, s1) in zip(self.table, self.table[1:]):
            if magnitude <= t1:
                return s0 + (s1 - s0) * (magnitude - t0) / (t1 - t0)
        return self.table[-1][1]

    def step(self, magnitude, now):
        if magnitude <= 0.0:
            self.until = self.began = None
            self.last, self.kicked = 0.0, False
            if self.off_since is None:
                self.off_since = now
            return magnitude
        if self.off_since is not None:                       # a start
            if now - self.off_since >= self.rest - 1e-9:
                self.began, self.until = now, now
            self.off_since = None
        if self.began is not None and now - self.began <= _cal.KICK_MAX_S + 1e-9:
            wanted = self.began + self.seconds(magnitude)
            # (rising: the longest asked so far holds; falling: the kick ends at the time for the magnitude now, or now)
            self.until = max(self.until, wanted) if magnitude >= self.last else wanted
        self.last = magnitude
        if self.until is not None and now < self.until - 1e-9:
            self.kicked = True
            return max(magnitude, 1.0)
        if self.kicked:                                      # (a kick that has ended is not begun again: the rotor turns)
            self.began = self.until = None
            self.kicked = False
        return magnitude


def _transfer(ids, uniq):
    try:
        return _cal.pair_ratios(_cal.load(), _cal.key_of(ids[0], ids[1], uniq)) if ids else None
    except Exception:
        logging.exception("Seat shaker: reading the calibration")
        return None


class HdWatch:
    """The Switch controller's own check on its actuators while they play (seat_shaker_hd.SagWatch), fed from its
    motion sensor, read in the loop without waiting (ImuTap). `fd`: the sensor node as the output itself holds it
    (HdOutput.motion_fd: the output grabs the node, so a descriptor opened anew would get no sample); the watch reads
    a duplicate of it, which shares the grab, and closes that itself. `fd` is left to the output.
    Without a calibration of this controller's response on its own sensor, or without the sensor, there is no watch:
    scale stays 1."""

    def __init__(self, item, fd=None):
        from .seat_shaker_hd import SagWatch
        self.tap = self.watch = None
        self._said, self._relearnt = 1.0, 0
        own = _cal.hd_own(item)
        if own is None or fd is None:
            return
        from .seat_shaker_calrun import ImuTap
        try:                                              # (a descriptor of its own to the same open node: the output may
            self.tap = ImuTap(os.dup(fd), 0x057e)         #  close its one at any time, and the number be used again)
        except OSError as e:
            logging.info("Seat shaker: the Switch's motion sensor is not read (%s): no watch on its response", e)
            return
        self.watch = SagWatch(own, _cal.hd_spread(item), ((item or {}).get('imu') or {}).get('a'))
        self._gravity, self._mean, self._seen = ((item or {}).get('imu') or {}).get('gravity'), None, 0     # the mount check
        logging.info("Seat shaker: watching the Switch actuators' response on its own motion sensor")

    def feed(self, side, dt, far=0.0):
        """One pass: what was sent, and the pad's part at the sensor. Returns the scale for the next pass's amplitudes."""
        if self.watch is None:
            return 1.0
        try:
            for t, a in self.tap.read():
                self.watch.sample(t, a)
                self._mount(a)
        except OSError as e:
            logging.info("Seat shaker: the Switch's motion sensor is lost (%s): no watch on its response", e)
            self.close()
            self.watch = None
            return 1.0
        scale = self.watch.drive(side, dt, far)
        if self.watch.relearnt != self._relearnt:
            self._relearnt, self._said = self.watch.relearnt, scale
            logging.info("Seat shaker: the Switch's response stayed down while it was backed off: not heat, the seat "
                         "changed; its figures are learnt again")
        if scale != self._said:
            if scale < self._said:
                logging.warning("Seat shaker: the Switch's actuators deliver %.0f %% less than at the start for the same "
                                "command (taken as heating): amplitudes x%.2f", 100.0 * self.watch.sag, scale)
            else:
                logging.info("Seat shaker: the Switch's actuators' response is back: amplitudes x%.2f", scale)
            self._said = scale
        return scale

    MOUNT_SAMPLES = 2000                                  # about 10 s of the sensor before its mean is taken for gravity

    def _mount(self, a):
        """Say once when the controller sits differently than at its calibration (the mean acceleration against the
        stored gravity vector, seat_shaker_cal.MOUNT_DEG): its figures were measured on another mount."""
        if self._gravity is None:
            return
        self._seen += 1
        self._mean = a if self._mean is None else tuple(m + (v - m) / min(self._seen, self.MOUNT_SAMPLES) for m, v in zip(self._mean, a))
        if self._seen >= self.MOUNT_SAMPLES:
            moved = _cal.tilt(self._gravity, self._mean)
            self._gravity = None                          # (checked once per opening)
            if moved is not None and moved > _cal.MOUNT_DEG:
                logging.warning("Seat shaker: the Switch controller sits %.0f degrees differently than at its calibration: "
                                "its mount moved, calibrate the shaker again (seated)", moved)

    def close(self):
        """The sensor's fuzz is put back and the watch's descriptor closed (the node's grab ends when the output's
        is closed too)."""
        if self.tap is not None:
            self.tap.close()
            self.tap = None


def hand_back(m, pad, share, hz):
    """A pad's magnitudes with the vibration the Switch's protection took off its low band added to the strong motor:
    `share` is what is missing, as a share of that motor at full (the calibration's transfer), `hz` the tone it was
    played at. Added as power, by the motor's measured response. A motor has no pitch of its own choosing: it turns
    at the speed its magnitude gives it, so the content is handed back only where the motor, at the magnitude it
    would get, turns within NEAR_OCTAVES of that tone (its measured speeds); otherwise, and where it has no measured
    response or speeds or would have to start for less than it delivers at its start, nothing is moved and the
    vibration stays missing. The motor's own guard still holds it (share_load, after this)."""
    from .seat_shaker_hd import NEAR_OCTAVES
    curve, speeds = pad.curves[0], getattr(pad, 'speeds', None)
    if share <= 0.0 or not hz:
        return m
    spins = getattr(pad, 'kind', 'erm') == 'erm'            # (only a rotor's pitch is bound to its magnitude)
    if not curve or (spins and not speeds):
        return _fill(m, pad, share)
    want = math.hypot(ss.curve_response(curve, m[0]), share * curve[-1][1])
    level = ss.response_magnitude(curve, want)
    if level is None:
        return _fill(m, pad, share)
    level = int(level * ss.ErmMapper.STEPS) / ss.ErmMapper.STEPS
    if not spins:
        return [level, m[1]] if level > m[0] else m
    turns = ss.curve_response(speeds, min(max(level, speeds[0][0]), speeds[-1][0]))
    if level > m[0] and turns > 0.0 and abs(math.log2(turns / hz)) <= NEAR_OCTAVES:
        return [level, m[1]]
    return _fill(m, pad, share)


def _fill(m, pad, share):
    """The same share on the pad's weak motor, where this rig's interaction pass found it adding under the other
    controller's tone without taking the tone over (rig['fill']): the tone stays the other controller's, reduced,
    and the weak motor makes up the level. Only while that motor already turns (it is not started for it), by its
    measured response; else nothing is moved."""
    curve = pad.curves[1] if len(pad.curves) > 1 else None
    if not (getattr(pad, 'rig', None) or {}).get('fill') or not curve or not pad.curves[0] or m[1] <= 0.0:
        return m
    level = ss.response_magnitude(curve, math.hypot(ss.curve_response(curve, m[1]), share * pad.curves[0][-1][1]))
    if level is None:
        return m
    level = int(level * ss.ErmMapper.STEPS) / ss.ErmMapper.STEPS
    return [m[0], level] if level > m[1] else m


PRESERVED = 0.03                # a delivered vibration within this share of the one asked for counts as made up in full


def _cal_gain(item):
    """What a calibration's curves are times the seat's mg (its conditions' gain; 1 where none)."""
    try:
        return float(((item or {}).get('conditions') or {}).get('gain') or 1.0)
    except (TypeError, ValueError, AttributeError):
        return 1.0


def _weak_hz(item):
    """A calibrated pad's weak motor's speed at full (Hz), None where not measured."""
    try:
        return float(_cal._motor(item, 1)['full']['hz']) or None
    except (TypeError, ValueError, KeyError, AttributeError):
        return None


def _finite(value):
    """Every number in `value` (numbers, sequences and dicts of them, nested) is finite."""
    if isinstance(value, dict):
        return all(_finite(v) for v in value.values())
    if isinstance(value, (list, tuple)):
        return all(_finite(v) for v in value)
    return not isinstance(value, float) or math.isfinite(value)


class SonicStage:
    """The Sonic target system inside the output loop (seat_shaker_sonic.System): built for the outputs that are open, and built again
    when they change. It plays only where EVERY open output has a model (a calibrated pad, a Switch with its engine law): otherwise
    the loop stays Motor driven and `why` says so. `x` is the crossfade, 0 (Motor driven) to 1 (Sonic target)."""

    RESET_S = 1.0                                        # s before it is built again after a value that is no number

    def __init__(self):
        self.x, self.key, self.system, self.models, self.why, self.out = 0.0, None, None, {}, None, None
        self.shares, self.wait, self.resets = {}, 0.0, 0

    def step(self, wanted, parts, n, split, law, hd_open, pads, strengths):
        """One pass: the crossfade moved toward `wanted` ('sonic' or 'motor'), the system stepped while any of it plays. Returns x."""
        from . import seat_shaker_sonic as sonic
        key = (id(law) if hd_open else None, tuple(sorted((pid, id(pad)) for pid, pad in pads.items())))
        self.wait = max(self.wait - n / ss.RATE, 0.0)
        if wanted == 'sonic' and key != self.key and self.wait <= 0.0:
            self.key, self.system, self.why = key, None, None
            self.models = {pid: sonic.driver.pad_model(pad) for pid, pad in pads.items() if pid != 'hd'}
            tops = {pid: m.top for pid, m in self.models.items() if m is not None and m.usable}
            whole = math.sqrt(sum(top * top for top in tops.values()))
            self.shares = {pid: top / whole for pid, top in tops.items()} if whole > 0.0 else {}      # several pads share the pads' part (their powers add up to it), each by what its model reaches
            if 'hd' in pads or (hd_open and law is None) or any(m is None for m in self.models.values()) or not (hd_open or pads):
                self.why = "an output that plays has no calibration to model it by"
            else:
                first = next(iter(self.models.values()), None)
                gain = next((getattr(pad, 'gain', None) or 1.0 for pid, pad in pads.items() if pid != 'hd'), 1.0)
                fit = sonic.driver.load_fit() if hd_open else None        # (the Switch's emitters as a speaker suite record measured them, where one was fitted)
                self.system = sonic.System(law if hd_open else None, first, law.feel_mg if hd_open else ss.FEEL_MG / gain, fit)
                self.why = None if self.system.usable else "the calibration gives the outputs no range"
            if self.why:
                self.system = None
                logging.info("Seat shaker: Sonic target cannot play here (%s): Motor driven plays", self.why)
            else:
                logging.info("Seat shaker: Sonic target plays (the rig's most %.1f mm/s felt; the Switch's model from %s)", self.system.driver.capacity,
                             "the speaker suite's fit" if hd_open and fit else "the calibration's sweep")
        goal = 1.0 if wanted == 'sonic' and self.system is not None and key == self.key else 0.0
        step = n / ss.RATE / sonic.SYSTEM_FADE_S
        self.x += min(max(goal - self.x, -step), step)
        self.out = self.system.step(parts, n, split, (1.0, strengths.get('hd', 1.0))) if self.system is not None and (self.x > 0.0 or goal > 0.0) else None
        if self.out is not None and not (math.isfinite(self.x) and _finite(self.out)):
            # (a figure that is no number would stay in the system's state and reach the guards' accounts: the system is dropped and built again)
            self.resets += 1
            if self.resets <= 3:
                logging.warning("Seat shaker: Sonic target gave a value that is no number: it is built again, Motor driven plays meanwhile")
            self.key, self.system, self.out, self.wait = None, None, None, self.RESET_S
        if self.out is None:
            self.x = 0.0
        return self.x

    def sides(self, left, right):
        """The Switch's sides through the crossfade."""
        from .seat_shaker_driver import blend_sides
        if self.out is None or self.x <= 0.0:
            return left, right
        return blend_sides(left, self.out['left'], self.x), blend_sides(right, self.out['right'], self.x)

    def magnitudes(self, pid, pad, m, scale):
        """A pad's (strong, weak) through the crossfade (`scale`: this output's strength); the weak motor's rule kept (0 or WEAK_MIN up)."""
        from .seat_shaker_driver import blend_magnitudes
        if self.out is None or self.x <= 0.0 or pid not in self.models:
            return m
        own = self.system.magnitudes(pid, self.models[pid], scale * self.shares.get(pid, 1.0))
        out = blend_magnitudes(m, own, self.x, (pad.starts[0], ss.WEAK_MIN))
        return [out[0], out[1] if out[1] >= ss.WEAK_MIN else 0.0]


def rig_slope(pads):
    """The slope of the response curve's line for every actuator playing (ss.feel_slope): the strongest calibrated
    motor's among all the pads open. None with none (the Switch alone plays its own line per frequency: its range is
    not one figure)."""
    return ss.feel_slope(max((getattr(pad, 'top', 0.0) or 0.0 for pad in pads), default=0.0))


def guard_side(guard, side, dt):
    """A Switch actuator's side ((low Hz, amplitude, high Hz, amplitude) or None) through its DutyGuard: the two bands'
    amplitudes together (the root of their squares' sum) are the level, and both are scaled where it is held."""
    if side is None:
        guard.feed(0.0, dt)
        return None
    level = min((side[1] * side[1] + side[3] * side[3]) ** 0.5, 1.0)
    out = guard.feed(level, dt)
    if out >= level or level <= 0.0:
        return side
    return side[0], side[1] * out / level, side[2], side[3] * out / level

def side_level(side):
    """The level of a Switch side ((low Hz, amplitude, high Hz, amplitude) or None) the guard counts: the two bands together (the root of their squares' sum)."""
    return 0.0 if side is None else min((side[1] * side[1] + side[3] * side[3]) ** 0.5, 1.0)


def limit_side(side, limits):
    """A Switch side under the controller's amplitude limits: each band at its frequency's measured limit at most (seat_shaker_hd.amp_limit; the
    encoding's ceiling where none is stored), then the two bands together under AMP_CEILING, scaled alike."""
    from .seat_shaker_hd import AMP_CEILING, amp_limit
    if side is None:
        return None
    low = min(max(side[1], 0.0), amp_limit(limits, side[0]) if limits else AMP_CEILING, AMP_CEILING)
    high = min(max(side[3], 0.0), amp_limit(limits, side[2]) if limits else AMP_CEILING, AMP_CEILING)
    if low + high > AMP_CEILING:
        low, high = low * AMP_CEILING / (low + high), high * AMP_CEILING / (low + high)
    return side[0], low, side[2], high


def clamp_side(guard, side):
    """A Switch side held under its guard's ceiling, both bands scaled alike (nothing is accounted: hd_account does, with what was really sent)."""
    level, ceiling = side_level(side), guard.ceiling()
    if level <= ceiling or level <= 0.0:
        return side
    return side[0], side[1] * ceiling / level, side[2], side[3] * ceiling / level


def hd_side_guards(law=True):
    """One DutyGuard per Switch actuator (left, right): the engine on one and the events on the other do not heat the same coil. The limit is
    seat_shaker_engine.HD_SIDE_DUTY (seat_shaker_hd.DUTY_LIMIT where one is set): no thermal figure is published for these actuators. None without an engine law and
    without a DUTY_LIMIT: the old chain has no guard on the Switch, as before."""
    from .seat_shaker_engine import HD_SIDE_DUTY
    if not law and _hd_duty_limit() is None:
        return None
    guards = [ss.DutyGuard(), ss.DutyGuard()]
    for g in guards:
        g.limit = HD_SIDE_DUTY if _hd_duty_limit() is None else _hd_duty_limit()
    return guards


def merge_sides(left, right):
    """One command for what the Switch's motion sensor and its watch read: they see the controller as a whole. Where the two sides play the same tone in a band
    (the engine on both) the mean of their amplitudes; where they differ the right's, which carries the engine."""
    if left is None or right is None:
        return right if left is None else left
    out = list(right)
    for i in (0, 2):
        if abs(left[i] - right[i]) < 1e-6:
            out[i + 1] = 0.5 * (left[i + 1] + right[i + 1])
    return tuple(out)


def scale_side(side, scale):
    """A side ((low Hz, amplitude, high Hz, amplitude) or None) with both amplitudes times `scale`."""
    return None if side is None else (side[0], side[1] * scale, side[2], side[3] * scale)


def engine_law(item, log=logging, split=None):
    """The Switch's engine law (seat_shaker_engine.EngineLaw) from its stored calibration: the seated (else the empty chair's) per-side sweep response, the amplitude
    limits of each way of playing, the feel level. None where the calibration has no sweep or its band is too narrow to play in (the engine then plays at its own
    pitch on both actuators, as before): said once. `split`: the pad/Switch crossover now (Hz; the default's where none)."""
    from .seat_shaker_engine import EngineLaw, TARGET_BAND
    responses, aliased = _cal.hd_responses_flagged(item)
    if 'both' not in responses:
        log.info("Seat shaker: the Switch's calibration has no per-side sweep: its engine plays at its own pitch on both actuators")
        return None
    law = EngineLaw(responses, {'both': _cal.hd_limits(item), 'right': _cal.hd_limits(item, side='right'), 'left': _cal.hd_limits(item, side='left')},
                    _cal.hd_feel_mg(item), split=split or ss.SPLIT_HZ)
    if not law.usable:
        log.info("Seat shaker: the Switch's seated response has no band that reaches the engine's felt level: its engine plays at its own pitch on both actuators")
        return None
    log.info("Seat shaker: the Switch plays the engine as a tone of its own in %.0f to %.0f Hz (onset to redline), at the level it feels on the pad, on the right "
             "actuator (the left too while no event takes it)", *law.band)
    if aliased.get('right') or aliased.get('both'):
        log.info("Seat shaker: the response over the phone's Nyquist is read from the sweep's rows fitted at the true frequency (%s Hz, 'right' else 'both'): less certain in level",
                 ', '.join('%.0f' % hz for hz in aliased.get('right') or aliased.get('both')))
    if law.band[1] < TARGET_BAND[1] * 0.99:
        log.info("Seat shaker: the band stops at %.0f Hz, the last frequency the right actuator alone supports at the engine's level (the target is %.0f)", law.band[1], TARGET_BAND[1])
    return law


SYSFS_INPUT = '/sys/class/input'


def _ff_codes(text):
    """The set of FF_* codes in a sysfs 'capabilities/ff' bitmask (words of one long each, the highest word first)."""
    word_bits = ctypes.sizeof(ctypes.c_ulong) * 8
    codes = set()
    for index, word in enumerate(reversed(text.split())):
        try:
            value = int(word, 16)
        except ValueError:
            return set()
        codes.update(index * word_bits + bit for bit in range(word_bits) if value >> bit & 1)
    return codes


def pad_candidates(devices=None, root=SYSFS_INPUT):
    """[(path, name)] of every device that can rumble and is not a wheel (FF_RUMBLE and neither FF_CONSTANT nor
    FF_SPRING). Read from sysfs (capabilities/ff and name of each eventN): no device node is opened. `devices`:
    InputDevice-like objects (path, name, capabilities()) instead, for the tests."""
    from evdev import ecodes
    entries = []
    if devices is not None:
        for dev in devices:
            try:
                entries.append((dev.path, dev.name, set(dev.capabilities().get(ecodes.EV_FF, ()))))
            except OSError:
                continue
    else:
        try:
            names = sorted(n for n in os.listdir(root) if n.startswith('event'))
        except OSError:
            names = []
        for node in names:
            base = os.path.join(root, node, 'device')
            try:
                with open(os.path.join(base, 'capabilities', 'ff')) as f:
                    codes = _ff_codes(f.read())
                if ecodes.FF_RUMBLE not in codes:
                    continue
                with open(os.path.join(base, 'name')) as f:
                    name = f.read().strip()
            except OSError:
                continue
            entries.append(('/dev/input/' + node, name, codes))
    return sorted((path, name) for path, name, codes in entries
                  if ecodes.FF_RUMBLE in codes and not codes & {ecodes.FF_CONSTANT, ecodes.FF_SPRING})


def node_ids(path, root=SYSFS_INPUT):
    """(vendor, product, uniq) of the controller behind an event node, from sysfs, where the proxy daemon can hide
    and serve it: a real HID controller (shaker_broker.hid_base; not an xpad-type pad without a HID device, not a
    virtual one). `uniq` is the unit's own address where it tells it from others of its model, else None. None
    where it cannot be hidden."""
    from .proxy.shaker_broker import hid_base
    from .proxy.spec import usable_uniq
    folder = os.path.dirname(os.path.realpath(os.path.join(root, os.path.basename(path))))       # .../input/inputN
    ids = hid_base(os.path.dirname(os.path.dirname(folder)), os.path.dirname(os.path.dirname(os.path.abspath(root))))
    if ids is None:
        return None
    try:
        with open(os.path.join(folder, 'uniq')) as f:
            uniq = f.read().strip()
    except OSError:
        uniq = ''
    return ids[0], ids[1], uniq if usable_uniq(uniq) else None


def pad_ids(candidates=None, root=SYSFS_INPUT):
    """{name: (vendor, product, uniq)} of pad_candidates' pads that can be hidden (node_ids): what a hide rule names."""
    out = {}
    for path, name in pad_candidates(root=root) if candidates is None else candidates:
        ids = node_ids(path, root)
        if ids is not None:
            out.setdefault(name, ids)
    return out


def pick_pad(candidates, name=None):
    """The path of the pad named `name` (exact name, else the path), else the first one; None where there is none."""
    for path, dev_name in candidates:
        if name and name in (dev_name, path):
            return path
    return None if name or not candidates else candidates[0][0]


def legacy_outputs(output, device):
    """The output set of the older single choice (`output` 'controller', 'audio' or 'hd', `device` the pad's name)."""
    return ('audio',) if output == 'audio' else ('hd',) if output == 'hd' else ('pad:' + (device or ''),)


def clean_outputs(outputs):
    """A tuple of valid output ids, in order, each once."""
    out = []
    for item in outputs or ():
        if isinstance(item, str) and (item in ('audio', 'hd') or item.startswith('pad:')) and item not in out:
            out.append(item)
    return tuple(out)


CHANNEL_ZONES = ('both', 'seat', 'pedals', 'off')      # what an audio channel plays: the mono mix, a zone, nothing


def clean_channels(left_zone='both', left_level=100, right_zone='both', right_level=100):
    """((zone, strength 0..1), (zone, strength 0..1)) for the left and right audio channels; anything invalid reads as the
    mono mix at 100 %."""
    out = []
    for zone, level in ((left_zone, left_level), (right_zone, right_level)):
        try:
            level = min(max(float(level), 0.0), 100.0) / 100.0
        except (TypeError, ValueError):
            level = 1.0
        out.append((zone if zone in CHANNEL_ZONES else 'both', level))
    return tuple(out)


def output_options(selected=(), pads=None, hds=None, served=None):
    """[(id, label, note)] for the window and the web page: one entry per output found here (sysfs only, nothing is
    opened) and per chosen one that is not here now. The Switch Pro Controller is listed once, as its HD rumble.
    `served`: the nodes the proxy daemon hides and holds for the shaker (seat_shaker_gate.served_nodes)."""
    from . import seat_shaker_hd as hd
    from .seat_shaker_gate import served_nodes
    hds = hd.hd_candidates() if hds is None else hds
    pads = pad_candidates() if pads is None else pads
    served = served_nodes() if served is None else served
    taken = {c['event'] for c in hds}
    options = [('audio', "Sound output (tactile transducer)", '')]
    if hds or 'hd' in selected:
        chosen = hd.pick_hd(hds)
        options.append(('hd', "Switch HD rumble", hd.status_text(chosen)))
    names = []
    for path, name in pads:
        if path not in taken and name not in names:
            names.append(name)
            options.append(('pad:' + name, name, hd.HIDDEN_NOTE if path in served else hd.PAD_HELD_NOTE))
    for item in selected:
        if item.startswith('pad:') and item not in [o[0] for o in options]:
            if item[4:]:
                options.append((item, item[4:] + " (not connected)", ''))
            else:                                       # the unnamed default: no pad to name yet (gui.name_first_pad)
                first = pick_pad([c for c in pads if c[0] not in taken])
                name = next((n for path, n in pads if path == first), None)
                options.append((item, "The first controller with rumble ({})".format(name or "none connected"), hd.FIRST_PAD_NOTE))
    return options


SYSFS_SOUND = '/sys/class/sound'
REPORT_RETRY = 0.5              # s between tries to send a report the socket would not take
LIGHT_POLL_MS = 1500            # the window's poll of the lights (sysfs reads only)


def sound_present(root=SYSFS_SOUND):
    """Whether the machine has a sound card (sysfs: nothing is opened; a USB sound card appears and goes with its node)."""
    try:
        return any(n.startswith('card') and n[4:].isdigit() for n in os.listdir(root))
    except OSError:
        return False


def output_light(detected, is_open, why=''):
    """(colour, tooltip) of one output's light: green where it is detected and open, amber where it is detected but
    not open (`why`: the reason), grey where it is not detected. An open output with a `why` is amber too: it plays,
    but it should be hidden from games and is not (seat_shaker_gate's notes)."""
    if is_open:
        return ('amber', "Playing; {}.".format(why)) if why else ('green', "Playing.")
    if not detected:
        return 'grey', "Not connected."
    return 'amber', why or "Connected, not open."


ROW_HOLD_S = 10.0               # s a row stays listed after its device disappears (a flapping cable changes the light only)


class RowKeeper:
    """The window's list of outputs through a flapping device: a row that was listed stays for ROW_HOLD_S after it
    disappears (its light grey), and rows keep their first-seen order, so a flap rebuilds nothing."""

    def __init__(self, hold=ROW_HOLD_S):
        self.hold = hold
        self._seen = {}                                  # id -> (option, last time listed)
        self._order = []

    def merge(self, options, now):
        for option in options:
            self._seen[option[0]] = (option, now)
            if option[0] not in self._order:
                self._order.append(option[0])
        for ident in [i for i, (_o, t) in self._seen.items() if now - t > self.hold]:
            del self._seen[ident]
            self._order.remove(ident)
        return [self._seen[i][0] for i in self._order]


def output_scan(selected, enabled, states, pads=None, hds=None, sound_root=SYSFS_SOUND, keeper=None, now=0.0):
    """(options, lights) from one sysfs scan: output_options' entries (through `keeper`, a RowKeeper, if given) and
    {id: (colour, tooltip)} for each. `states`: what the process reported, {id: (open, why)} (empty where it is not
    running). Detection is sysfs only: a rumble pad (capabilities/ff), the Switch controller (hidraw uevent), a sound
    card; a reported open output is detected whatever sysfs says."""
    from . import seat_shaker_hd as hd
    hds = hd.hd_candidates() if hds is None else hds
    pads = pad_candidates() if pads is None else pads
    taken = {c['event'] for c in hds}
    names = {name for path, name in pads if path not in taken}
    selected = tuple(selected)
    options = output_options(selected, pads, hds)
    if keeper is not None:
        options = keeper.merge(options, now)
    sound = None
    out = {}
    for ident, _label, _note in options:
        if ident == 'audio':
            if sound is None:
                sound = sound_present(sound_root)
            detected = sound
        elif ident == 'hd':
            detected = bool(hds)
        else:
            detected = bool(names) if not ident[4:] else ident[4:] in names
        is_open, why = states.get(ident, (False, ''))
        if not is_open and not why:
            why = ("Not ticked." if ident not in selected else "The shaker is off." if not enabled
                   else "Opening (tried every 2 s).")
        out[ident] = output_light(detected or is_open, is_open, why)
    return options, out


def output_lights(selected, enabled, states, pads=None, hds=None, sound_root=SYSFS_SOUND):
    """{id: (colour, tooltip)} for every output output_options lists (output_scan's second part)."""
    return output_scan(selected, enabled, states, pads, hds, sound_root)[1]


class OutputReporter:
    """The child's side of the lights: each output's open state, sent to the parent only when it changed."""

    def __init__(self):
        self._last = None

    def message(self, enabled, outputs, open_ids, why, notes=None):
        """The message to send ('out', {id: (open, why)}), or None where nothing changed since the last one. `notes`:
        {id: text} for an open output that plays but is visible to games (its `why`, the light amber)."""
        notes = notes or {}
        state = {i: (i in open_ids, notes.get(i, '') if i in open_ids else why.get(i, '')) for i in outputs} if enabled else {}
        if state == self._last:
            return None
        self._last = state
        return ('out', state)


class PadOutput:
    """One FF_RUMBLE effect on a real device, updated in place. magnitudes 0..1; set() returns whether it wrote.
    `hold`: the node is grabbed while it is open (seat_shaker_hd.grab: no program reads the pad's buttons and sticks
    from /dev/input; released when it closes), and so are `others` (its other input nodes), opened only for that;
    `grabbed` says whether the pad's own grab holds. Only a pad the user ticked by name is held: the unnamed first pad
    may be the one they drive with, and stays as it is."""

    def __init__(self, path, opener=None, hold=False, others=()):
        from evdev import InputDevice
        from .seat_shaker_hd import grab
        self.dev = (opener or InputDevice)(path)
        self.path = path
        self.grabbed = bool(hold) and grab(self.dev)
        self.others = []
        for node in (others or ()) if hold else ():
            try:
                dev = (opener or InputDevice)(node)
            except OSError:
                continue
            grab(dev)
            self.others.append(dev)
        self.effect_id = -1
        self.last = (0, 0)
        self.sent_at = 0.0
        self._off, self._zero_at, self._sleep = (), -1e9, time.sleep
        self.ids = self._ids(path)
        # each motor's start and response as this unit's calibration measured them (seat_shaker_cal), else the shipped start
        uniq = _unit_uniq(getattr(self.dev, 'uniq', None))
        item = _calibration(self.ids, uniq)
        # (the pad's transfer to the Switch controller it was calibrated with: what its guard takes off may go there)
        self.transfer = _transfer(self.ids, uniq) if item is not None else None
        self.rig = _interaction(self.ids, uniq)              # how its motors and the other controller add, start, fill
        self.kicks = [Kick(k, fall) if k else None for k, fall in zip(self.rig['kick'], _cal.erm_fall(item))]
        # (a voice coil played through FF_RUMBLE has no speed that goes with its magnitude: hand_back)
        self.kind = _cal.device_info(self.ids[0], self.ids[1])['kind'] if self.ids else 'erm'
        self.speeds = _cal.erm_speeds(item)                  # the strong motor's speed per magnitude (hand_back)
        self.weak_hz = _weak_hz(item)                        # the weak motor's speed at full (Sonic target's model of it)
        self.gain = _cal_gain(item)                          # what its curves are times the seat's mg (a seated calibration's are 10 x: its feel level is 10 mg)
        self.far = _cal.erm_far(item)                        # what the Switch's sensor sees of each motor (HdWatch)
        self.shared = [0, 0, 0.0]                            # passes a guard held a motor, those made up in full, the shortfalls' sum
        self.curves = _cal.erm_curves(item)
        self.starts = tuple(self.curves[i][0][0] if self.curves[i] else ss.erm_start(self.ids, i, _cal.erm_starts(item))
                            for i in (0, 1))
        # the response curve every actuator shares (ss.feel_curve): a calibration's curves are in mg at the seat;
        # `top` is this pad's stronger motor's most in thresholds (rig_slope takes the rig's strongest)
        self.feel = ss.FEEL_MG if any(self.curves) else None
        self.top = max([ss.curve_top(c, self.feel) for c in self.curves if c], default=0.0)
        self.xmax = _cal.demand_cap('erm_strong', item) if any(self.curves) else 1.0       # (where its curve ends at its max: the top of the demand)
        self.knee = _cal.erm_knee(item)                      # the calibration's linear share for this pad's motors (None: the shipped one; ss.knee_share)
        self.clunk = _cal.clunk_on_erm(item)                 # whether its strong motor can play the gear change's clunk
        self.guards = (ss.DutyGuard(), ss.DutyGuard(minimum=ss.WEAK_MIN))       # each motor's protection against sustained high output

    def _ids(self, path):
        """(vendor, product) of the device: its evdev info (the broker's descriptor reads it too), else sysfs, else None."""
        try:
            return self.dev.info.vendor, self.dev.info.product
        except AttributeError:
            pass
        try:
            ids = node_ids(path)
        except Exception:
            ids = None
        return ids[:2] if ids else None

    def _effect(self, strong, weak):
        from evdev import ecodes, ff
        effect = ff.Effect(ecodes.FF_RUMBLE, self.effect_id, 0, ff.Trigger(0, 0), ff.Replay(EFFECT_MS, 0),
                           ff.EffectType(ff_rumble_effect=ff.Rumble(strong_magnitude=strong, weak_magnitude=weak)))
        return effect

    OFF_STOP = 0.02              # s after the zero its stop follows: past the tick that plays the zero
    OFF_AGAIN = 0.1              # s after an off the zero is sent once more, started anew, and stopped again
    OFF_SETTLE = 0.03            # s close() gives an uploaded zero to be played before the effect is stopped
    OFF_METHOD = 'both'          # how off is sent: 'both' (below); 'upload', 'stop': each half alone, for comparing them on a device

    def set(self, strong, weak, now=None):
        """Magnitudes 0..1 to the motors; written when they changed (or the effect is about to run out).

        Off is the effect uploaded at magnitude 0, and its stop OFF_STOP later, in a later call. The kernel's rumble
        layer (ff-memless) takes a playing effect out of play when it is uploaded again and plays it anew at its
        next timer tick; a stop that arrives before that tick finds nothing playing and sends the motors NOTHING, so
        they run on at the magnitude they had. That is so for a zero uploaded and stopped at once (how this was
        written until 2026-12-08: the motors ran on after every off, seen on the DualShock 4) and for a stop alone
        within a tick of the last change of magnitude (a late timer under load). The zero upload has no such gap
        (the tick plays it), and the stop after it finds the effect playing and sends zero at once: zero goes out
        both ways. (Compared on the DualShock 4, seat-shaker-calibrate.py --off-ab: the three ways leave the same tail,
        the rotor's spin-down.) OFF_AGAIN after the off the zero is started anew and stopped once more, for a tick that came
        later than OFF_STOP: the effect holds zero from the off on, so nothing but zero is ever played again by it.
        OFF_METHOD picks one half alone, to compare them on a device (seat-shaker-calibrate.py --off-ab)."""
        from .seat_shaker_hd import ff_write
        now = time.monotonic() if now is None else now
        value = (int(round(min(max(strong, 0.0), 1.0) * 0xFFFF)), int(round(min(max(weak, 0.0), 1.0) * 0xFFFF)))
        if value == self.last:
            if value == (0, 0):
                return self._off_step(now)
            if now - self.sent_at < KEEPALIVE:
                return False
        if value == (0, 0):
            if self.effect_id < 0:                            # (nothing was ever played)
                self.last, self.sent_at = value, now
                return False
            if self.OFF_METHOD == 'stop':
                ff_write(self.dev, self.effect_id, 0)
                self._off = ()
            else:
                self.effect_id = self.dev.upload_effect(self._effect(0, 0))
                self._zero_at = time.monotonic()
                # what is still to come, each (s after the off, what): the stop, the zero started anew, its stop
                self._off = ((self.OFF_AGAIN, 'again'),) if self.OFF_METHOD == 'upload' else (
                    (self.OFF_STOP, 'stop'), (self.OFF_AGAIN, 'again'), (self.OFF_AGAIN + self.OFF_STOP, 'stop'))
        else:
            self.effect_id = self.dev.upload_effect(self._effect(*value))
            if self.last == (0, 0) or now - self.sent_at >= KEEPALIVE:
                ff_write(self.dev, self.effect_id, 1)         # (re)start: a playing effect updates in place
            self._off = ()
        self.last, self.sent_at = value, now
        return True

    def _off_step(self, now):
        """The next part of an off that is due (set); whether something was written."""
        from .seat_shaker_hd import ff_write
        if not self._off or now - self.sent_at < self._off[0][0] - 1e-6:
            return False                                      # (off stays off: nothing runs out)
        (_due, what), self._off = self._off[0], self._off[1:]
        if what == 'stop':
            ff_write(self.dev, self.effect_id, 0)
        else:
            self.effect_id = self.dev.upload_effect(self._effect(0, 0))
            self._zero_at = time.monotonic()
            ff_write(self.dev, self.effect_id, 1)             # (playing for sure, at nothing)
        return True

    def close(self):
        """Stop the motors and give the effect back: the zero first, the stop only once its tick has played it (a
        stop right after an upload would leave the motors running: set)."""
        try:
            if self.effect_id >= 0:
                from .seat_shaker_hd import ff_write
                if self.last != (0, 0):
                    self.effect_id = self.dev.upload_effect(self._effect(0, 0))
                    self._zero_at = time.monotonic()
                wait = self.OFF_SETTLE - (time.monotonic() - self._zero_at)
                if wait > 0.0:
                    self._sleep(wait)
                ff_write(self.dev, self.effect_id, 0)
                self.dev.erase_effect(self.effect_id)
        except OSError:
            pass
        for dev in [self.dev] + self.others:
            try:
                dev.close()
            except OSError:
                pass
        self.others = []
        self.effect_id = -1


# -- the GUI's side --

class ShakerProcess:
    """What the GUI holds: settings in, samples in (offer), nothing out. A child exists only while enabled."""

    def __init__(self, executable=None, trace=None, output=None):
        # `trace`: a file the process writes what it commands to, pass by pass (Trace: the calibration's --replay);
        # `output`: where its log goes instead of this process's (a file object)
        self._trace, self._output = trace, output
        self._lock = threading.Lock()
        self._test_lock, self._test_id = threading.Lock(), 0       # one Test at a time; its request number
        # enabled, pad name, engine %, traction %, output (the older single choice), sink, the output set
        self._cfg = (False, None, 100, 100, 'controller', None, ('pad:',))
        self._channels = clean_channels()
        self._crossover = ss.SPLIT_HZ
        self._system = 'motor'
        self._strengths = {}
        self._sock = None
        self._proc = None
        self._executable = executable or sys.executable
        self._stop = threading.Event()
        self._wake = threading.Event()
        self._thread = None
        self._failures = 0
        self._started_at = 0.0
        self.dropped = 0
        self.status = 'off'
        self._out_state = {}                              # {output id: (open, why)} as the process last reported

    @property
    def enabled(self):
        return self._cfg[0]

    def set_config(self, enabled, device=None, engine=100, traction=100, output='controller', audio_device=None,
                   outputs=None):
        """`outputs`: the set of output ids to play on; None: the single `output` (and `device`) of older callers."""
        output = output if output in ('audio', 'hd') else 'controller'
        cfg = (bool(enabled), device or None, int(engine), int(traction), output, audio_device or None,
               legacy_outputs(output, device) if outputs is None else clean_outputs(outputs))
        if cfg[0] != self._cfg[0]:
            self._failures = 0                          # a switch toggled starts afresh after 'failed'
            self._started_at = 0.0
            self.status = 'on' if cfg[0] else 'off'
        with self._lock:
            self._cfg = cfg
            self._send(('cfg',) + cfg)
        self._wake.set()

    def set_channels(self, left_zone='both', left_level=100, right_zone='both', right_level=100):
        """The audio output's two channels: each a zone (seat, pedals, both: the mono mix, off) and a strength in %."""
        channels = clean_channels(left_zone, left_level, right_zone, right_level)
        with self._lock:
            self._channels = channels
            self._send(('chan', channels))

    def set_crossover(self, hz):
        """The crossover (Hz) between a rumble pad and the Switch controller where both play: live, no restart."""
        hz = clean_crossover(hz)
        with self._lock:
            if hz == self._crossover:
                return                                  # (apply_seat_shaker runs for every setting: send only a change)
            self._crossover = hz
            self._send(('xo', hz))

    def set_system(self, system):
        """The controller system, 'motor' (Motor driven) or 'sonic' (Sonic target, seat_shaker_sonic): live, a crossfade from one to the other."""
        system = system if system in ('motor', 'sonic') else 'motor'
        with self._lock:
            if system == self._system:
                return
            self._system = system
            self._send(('sys', system))

    def set_strengths(self, strengths):
        """Each pad and Switch output's strength ({output id: 0..1 or 0..100 %}): live, no restart."""
        strengths = clean_strengths(strengths)
        with self._lock:
            if strengths == self._strengths:
                return
            self._strengths = strengths
            self._send(('str', strengths))

    def test_channel(self, channel):
        """Play the identifiable test signal on one audio channel (0 left, 1 right) and nothing else: through the process's
        audio output only (never a pad or the Switch HD rumble), where the shaker is on with Audio chosen. (True, None)
        where the process started it; (False, reason) where it did not: a key of TEST_REASONS (the process answers whether
        its audio output is open). Waits for the answer outside the lock."""
        if channel not in (0, 1) or not self._cfg[0] or 'audio' not in self._cfg[6]:
            return False, 'off'
        self.output_states()                                  # (reports waiting first: a Test answer never queues behind a backlog)
        with self._test_lock:                                 # one Test at a time (the window's and the web page's)
            with self._lock:
                sock = self._sock
                if sock is None:
                    return False, 'stopped'
                self._test_id += 1
                ident = self._test_id
                self._send(('test', channel, ident))
            end = time.monotonic() + TEST_ANSWER_S
            try:
                while True:                                    # (an answer to an earlier, timed-out test is skipped by its id)
                    left = end - time.monotonic()
                    if left <= 0 or not select.select([sock], [], [], left)[0]:
                        return False, 'silent'
                    answer = pickle.loads(sock.recv(MAX_MESSAGE, socket.MSG_DONTWAIT))
                    self._take_report(answer)
                    if len(answer) > 2 and answer[2] == ident:
                        return (True, None) if answer[1] is None else (False, answer[1])
            except (OSError, ValueError, pickle.UnpicklingError, EOFError):
                return False, 'silent'

    def output_states(self):
        """{output id: (open, why)} as the child last reported (empty while it is not running). Reads what is waiting on
        the socket without blocking; where a Test is waiting for its answer, that reads the reports itself."""
        if self._test_lock.acquire(blocking=False):
            try:
                sock = self._sock
                while sock is not None:
                    try:
                        answer = pickle.loads(sock.recv(MAX_MESSAGE, socket.MSG_DONTWAIT))
                    except (BlockingIOError, InterruptedError):
                        break
                    except (OSError, ValueError, pickle.UnpicklingError, EOFError):
                        break
                    self._take_report(answer)
            finally:
                self._test_lock.release()
        return dict(self._out_state) if self._sock is not None else {}

    def _take_report(self, message):
        if isinstance(message, tuple) and len(message) == 2 and message[0] == 'out' and isinstance(message[1], dict):
            self._out_state = message[1]

    def offer(self, now, sample):
        """The listener thread: the sample's fields to the child, or dropped. Never waits."""
        sock = self._sock
        if sock is None or not self._cfg[0]:
            return
        try:
            sock.send(pickle.dumps(('s', ss.frame_of(sample)), pickle.HIGHEST_PROTOCOL), socket.MSG_DONTWAIT)
        except (BlockingIOError, InterruptedError):
            self.dropped += 1
        except (OSError, pickle.PicklingError, TypeError):
            pass

    def _send(self, message):
        sock = self._sock
        if sock is None:
            return
        try:
            sock.send(pickle.dumps(message, pickle.HIGHEST_PROTOCOL), socket.MSG_DONTWAIT)
        except OSError:
            pass

    def start(self):
        if self._thread is None:
            self._thread = threading.Thread(target=self._supervise, name='seat-shaker', daemon=True)
            self._thread.start()

    def stop(self, timeout=1.5):
        self._stop.set()
        self._wake.set()
        if self._thread is not None:
            self._thread.join(timeout)
        self._reap(timeout)
        self._lights_out()

    def _supervise(self):
        try:
            while not self._stop.is_set():
                wanted = self._cfg[0]
                proc = self._proc
                if proc is not None and proc.poll() is not None:
                    self._died()
                    proc = None
                if wanted and proc is None:
                    delay = RESTART_DELAYS[min(self._failures, len(RESTART_DELAYS)) - 1] if self._failures else 0.0
                    if self._failures > len(RESTART_DELAYS):
                        self.status = 'failed'
                    elif time.monotonic() - self._started_at >= delay:
                        self._spawn()
                elif not wanted and proc is not None:
                    self._reap(1.5)
                    self.status = 'off'
                self._wake.wait(1.0)
                self._wake.clear()
        except Exception:
            logging.exception("Seat shaker: the supervisor")
        finally:
            self._reap(1.5)

    def _spawn(self):
        import base64
        import subprocess
        parent, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        argv = [self._executable, '-c', CHILD_CODE, base64.b64encode(pickle.dumps(list(sys.path))).decode(),
                str(child.fileno()), str(os.getpid())] + ([self._trace] if self._trace else [])
        try:
            proc = subprocess.Popen(argv, pass_fds=(child.fileno(),), stdin=subprocess.DEVNULL, close_fds=True,
                                    stdout=self._output, stderr=self._output)
        except OSError:
            logging.exception("Seat shaker: could not start the process")
            parent.close()
            self._failures += 1
            self._started_at = time.monotonic()
            return
        finally:
            child.close()
        parent.setblocking(False)
        try:
            parent.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 1 << 18)
        except OSError:
            pass
        self._started_at = time.monotonic()
        with self._lock:
            self._proc, self._sock = proc, parent
            self._send(('cfg',) + self._cfg)
            self._send(('chan', self._channels))
            self._send(('xo', self._crossover))
            self._send(('sys', self._system))
            self._send(('str', self._strengths))
        self.status = 'on'
        logging.info("Seat shaker: process %d started", proc.pid)

    def _died(self):
        proc = self._proc
        lived = time.monotonic() - self._started_at
        self._failures = 1 if lived >= HEALTHY else self._failures + 1
        logging.warning("Seat shaker: the process %s ended (code %s)", getattr(proc, 'pid', '?'), getattr(proc, 'returncode', '?'))
        self._close_sock()
        self._proc = None
        self._out_state = {}
        self.status = 'restart'
        self._lights_out()

    @staticmethod
    def _lights_out():
        """The controllers' lights are the process's to put out; one that was killed could not."""
        try:
            from . import seat_shaker_gate
            seat_shaker_gate.lights_out()
        except Exception:
            logging.exception("Seat shaker: putting the controllers' lights out")

    def _close_sock(self):
        with self._lock:
            sock, self._sock = self._sock, None
        if sock is not None:
            try:
                sock.close()                           # EOF: the child stops the motors and exits
            except OSError:
                pass

    def _reap(self, timeout):
        proc = self._proc
        self._close_sock()
        self._proc = None
        self._out_state = {}
        if proc is None:
            return
        try:
            proc.wait(timeout)
        except Exception:
            proc.kill()
            try:
                proc.wait(1.0)
            except Exception:
                pass


# -- the child --

def _prctl(option, arg):
    try:
        ctypes.CDLL(None, use_errno=True).prctl(option, arg, 0, 0, 0)
    except (OSError, AttributeError):
        pass


AUDIO_RETRY = (2.0, 30.0)      # s: the first retry of a dead sound output, doubling to the second
AUDIO_HEALTHY = 10.0           # s it must have run for the next retry to start from the first again
LOG_EVERY = 60.0               # s: the same warning is not repeated sooner


def _warn_limited(last, message, now):
    """Log `message` unless it is the one logged less than LOG_EVERY ago; returns the new (message, time)."""
    if message == last[0] and now - last[1] < LOG_EVERY:
        return last
    logging.warning("Seat shaker: %s", message)
    return message, now


def _close_audio(audio, renderer):
    """Close the sound output after a fade to zero (renderer; None: a dead output, at once)."""
    try:
        audio.close(renderer.fade_out() if renderer is not None else None)
    except Exception:
        logging.debug("Seat shaker: closing the sound output", exc_info=True)


def _open_audio(device):
    from .seat_shaker_audio import AudioOutput
    return AudioOutput(device)


def _audio_max():
    from .seat_shaker_audio import MAX_BLOCK
    return MAX_BLOCK


CROSSOVER_RANGE = (40.0, 200.0)       # Hz (the model's setting range)


def clean_crossover(hz):
    """The crossover in Hz, clamped to CROSSOVER_RANGE; the default (ss.SPLIT_HZ) where it is not a number."""
    try:
        return min(max(float(hz), CROSSOVER_RANGE[0]), CROSSOVER_RANGE[1])
    except (TypeError, ValueError):
        return ss.SPLIT_HZ


def clean_strengths(strengths):
    """{output id: share 0..1} from {output id: percent 0..100} for the pad and Switch outputs (never audio: it has its
    channels); others are dropped. Percent only: 1 is 1 %."""
    out = {}
    for ident, value in (strengths or {}).items():
        if not isinstance(ident, str) or ident == 'audio' or not (ident == 'hd' or ident.startswith('pad:')):
            continue
        try:
            value = float(value)
        except (TypeError, ValueError):
            continue
        out[ident] = min(max(value / 100.0, 0.0), 1.0)
    return out


def route_outputs(erm_open, hd_open):
    """(the ERM pads' route, the Switch controller's) from which of the two kinds are open now: with both, the pads
    reproduce the content under the crossover and the Switch controller the content above it ('low', 'high');
    otherwise each plays the full mix, as does the audio output always. Several pads of one kind all play the same."""
    return ('low', 'high') if erm_open and hd_open else ('full', 'full')


def _laws(pad):
    """(the exponent a pad's two motors add by, the one the pad and the other controller add by): 2, powers, unless
    this pad's interaction pass measured amplitudes (seat_shaker_cal.interaction_use)."""
    use = getattr(pad, 'rig', None) or {}
    return use.get('motors', 2.0), use.get('pair', 2.0)


def _missing(pad, info):
    """What a pad's motors did not make up between them, as a share of its strong motor at full (0 where nothing is
    missing or the strong motor has no measured response to say it in): the level another controller has to add to
    what the pad still delivers, by the law the two add with, for the vibration asked for."""
    full = pad.curves[0][-1][1] if pad.curves[0] else 0.0
    if not (full > 0.0 and info['lost'] > 0.0):
        return 0.0
    own, across = _laws(pad)
    wanted = info['wanted'] ** (1.0 / own)
    delivered = max(info['wanted'] - info['lost'], 0.0) ** (1.0 / own)
    return max(wanted ** across - delivered ** across, 0.0) ** (1.0 / across) / full


def _shortfall(pad, info, missing):
    """The share of the vibration asked for that is not delivered after all sharing (0..1): from what is still
    `missing` (a share of the strong motor at full); 1 where a held motor has no measured response (nothing is known
    of what it lost)."""
    if info['blind'] or not info['wanted'] > 0.0:
        return 1.0 if info['blind'] else 0.0
    full = pad.curves[0][-1][1] if pad.curves[0] else 0.0
    own, across = _laws(pad)
    if not full > 0.0:
        return 1.0 - max(1.0 - info['lost'] / info['wanted'], 0.0) ** (1.0 / own)
    wanted = info['wanted'] ** (1.0 / own)
    return 1.0 - max(1.0 - (missing * full / wanted) ** across, 0.0) ** (1.0 / across)


def _share_log(logged, key, short):
    """Say when a pad's protection starts to share its load, when it has to reduce the output after all (`short`: the
    share of the vibration not delivered), and when it lets go (`short` None). Each once per change. Returns `logged`."""
    state = None if short is None else 'reduced' if short > PRESERVED else 'shared'
    if state == logged.get(key) or (state == 'shared' and logged.get(key) == 'reduced'):
        return logged
    if state == 'reduced':
        logging.warning("Seat shaker: protection reduces %s (%.0f %% of its vibration is not delivered: no other "
                        "actuator can make it up)", key, 100.0 * short)
    elif state == 'shared':
        logging.info("Seat shaker: protection shares the load of %s with the other actuators (same vibration)", key)
    else:
        logging.info("Seat shaker: protection released %s", key)
    logged[key] = state
    return logged


class Trace:
    """What the loop commanded, pass by pass, one JSON line each, for the calibration's --replay to set against what
    the sensors saw: the time (this machine's monotonic clock, the sensors' too), the synth's parts (each one's level
    and the engine's frequency), the crossover in force, each pad's (strong, weak) as written to it, the Switch's
    (low Hz, amplitude, high Hz, amplitude) as written or None, and its watch's scale. Never in the app: only a
    process started with a trace file writes one."""

    def __init__(self, path):
        self._file = open(path, 'w')

    def row(self, now, parts, split, pads, side, scale):
        import json
        self._file.write(json.dumps({'t': now, 'parts': parts, 'split': split, 'pads': pads,
                                     'hd': list(side) if side is not None else None, 'scale': scale}) + '\n')

    def close(self):
        try:
            self._file.close()
        except OSError:
            pass


def _child_entry(fd, parent, trace=None):
    sock = socket.socket(fileno=fd)
    _child_main(sock, parent, trace=Trace(trace) if trace else None)


def _open_hd(candidate, opener, raw_opener=None):
    from .seat_shaker_hd import HdOutput
    return HdOutput(candidate['hidraw'], candidate['event'], opener, raw_opener, others=candidate.get('others') or ())


GATE_WAIT = 0.05               # s before an output whose descriptor the gate is still fetching is looked at again
HD_REFUSED = 30.0              # s before a raw node that could not be opened (though sysfs said it could) is tried again


def _hd_candidate(device):
    from .seat_shaker_hd import hd_candidates, pick_hd
    return pick_hd(hd_candidates(), device)


def _child_main(sock, parent, opener=None, clock=time.monotonic, audio_opener=None, hd_opener=None, hd_finder=None,
                gate=None, motion_opener=None, trace=None):
    """The child's loop until EOF, SIGTERM or the GUI's death; the motors are stopped on the way out.
    Devices are opened through `gate` (seat_shaker_gate.Gate: the proxy daemon's descriptor where it hides the
    controller, the node itself otherwise), which also writes the controllers' lights. The loop never waits for the
    daemon: an output is opened on the pass after the gate has its answer (`want`), tried again GATE_WAIT later until
    then. `opener` (the tests') opens them instead, and then there is no gate unless one is given
    (`motion_opener`: theirs for the Switch's motion sensor, in place of the output's own descriptor). `trace`: a
    Trace that is told what each pass wrote to the outputs."""
    _prctl(PR_SET_PDEATHSIG, signal.SIGTERM)
    _prctl(PR_SET_NAME, b'countersteer-shaker')
    if parent and os.getppid() != parent:
        return
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(SystemExit(0)))
    logging.root.handlers[:] = []
    logging.basicConfig(level=logging.INFO, format='%(message)s')
    synth, mapper = ss.Synth(), ss.ErmMapper()
    renderer = None                                   # the audio output's synth (48 kHz), made when audio is first used
    pads, failed = {}, {}                              # output id -> PadOutput ('hd': its fallback); -> when it failed
    hd, hd_mapper, hd_event, hd_logged = None, None, None, ('', 0.0)     # the Switch Pro Controller's raw output
    order_cache = {}                                                       # car -> its engine order, kept across the Switch's closes and reopens (one order per car)
    hd_refused, hd_checked = {}, 0.0                   # raw node -> when its open failed; the fallback's last recheck
    audio, audio_for, audio_failed_at, audio_opened_at = None, None, 0.0, 0.0
    audio_delay, audio_unavailable, audio_logged = AUDIO_RETRY[0], False, ('', 0.0)
    channels = clean_channels()                       # the audio output's left and right (zone, strength)
    weak_drive = {}                                   # each pad's weak motor's drive state (WeakDrive)
    strengths, pad_on = {}, {}                        # each output's strength 0..1 (id -> share), the pads' motors' hysteresis
    system, sonic_stage = 'motor', SonicStage()        # the controller system asked for ('motor', 'sonic'); Sonic target's stage and its crossfade
    crossover, split_now, xo_mapper = ss.SPLIT_HZ, ss.SPLIT_HZ, None          # the pad/Switch crossover (Hz) and the pad mapper split there
    enabled, device, output, audio_device, outputs = False, None, 'controller', None, ('pad:',)
    engine = traction = 100
    reasons = {}                                    # output id -> why it is not open (the lights' tooltip)
    if gate is None and opener is None:
        from .seat_shaker_gate import Gate
        gate = Gate()
    raw_opener = gate.open_raw if gate is not None and opener is None else None
    want = gate.want if gate is not None and opener is None else (lambda events=(), raws=(): True)
    opener = opener or gate.open_event
    last_frame, running = -1e9, True                # when the newest real sample came, and whether its game is running
    gate_logged, note_logged = False, {}
    reporter = OutputReporter()
    hd_guards = hd_side_guards(False)                 # each actuator's own protection: left, right (None without an engine law: the old chain has none)
    guard_logged = {}                                 # output -> what was last said of its protection
    hd_watch, hd_scale = None, 1.0                    # the Switch's watch on its own response, and what it scales the amplitudes by
    pending, report_retry_at = None, 0.0               # the latest report not sent yet (only the newest is kept)
    last_sample = 0.0
    last_pass = clock()
    try:
        while True:
            try:
                select.select([sock], [], [], TICK if hd is None else TICK_HD)
            except InterruptedError:
                continue
            eof = False
            while True:
                try:
                    blob = sock.recv(MAX_MESSAGE, socket.MSG_DONTWAIT)
                except (BlockingIOError, InterruptedError):
                    break
                except OSError:
                    eof = True
                    break
                if not blob:
                    eof = True
                    break
                try:
                    message = pickle.loads(blob)
                except Exception:
                    continue
                if message[0] == 's':
                    frame = ss.Frame(message[1])
                    synth.update(frame)
                    if renderer is not None:
                        renderer.update(frame)
                    last_sample = last_frame = clock()
                    running = getattr(frame, 'running', None) is not False
                elif message[0] == 'str':
                    strengths = {k: min(max(float(v), 0.0), 1.0) for k, v in dict(message[1]).items()}     # (shares)
                elif message[0] == 'sys':
                    system = message[1] if message[1] in ('motor', 'sonic') else 'motor'      # (the loop crossfades to it)
                elif message[0] == 'xo':
                    crossover = clean_crossover(message[1])      # (the split glides to it, the filters' state kept: no dropout)
                elif message[0] == 'chan':
                    channels = message[1]
                    if renderer is not None:
                        renderer.set_channels(channels)
                elif message[0] == 'test':
                    why = None
                    if not enabled or 'audio' not in outputs:
                        why = 'off'
                    elif audio is None or renderer is None:
                        why = 'closed'
                    else:
                        renderer.start_test(message[1])
                    try:
                        sock.send(pickle.dumps(('test', why, message[2] if len(message) > 2 else None), pickle.HIGHEST_PROTOCOL), socket.MSG_DONTWAIT)
                    except OSError:
                        pass
                elif message[0] == 'cfg':
                    _, enabled, device, engine, traction, *more = message
                    output, audio_device, outputs = (more + ['controller', None, None][len(more):])[:3]
                    outputs = legacy_outputs(output, device) if outputs is None else clean_outputs(outputs)
                    audio_unavailable = False             # (a new choice is tried at once)
                    synth.set_levels(engine / 100.0, traction / 100.0)
                    if renderer is not None:
                        renderer.set_levels(engine / 100.0, traction / 100.0)
            if eof:
                return
            now = clock()
            notes = {}
            if gate is not None:
                try:                                    # a controller kept for the shaker that games can still see: say so
                    notes = {pid: gate.note(pad.path) for pid, pad in pads.items() if pid == 'hd' or pid[4:]}
                    if hd is not None:
                        notes['hd'] = gate.note(hd.path)
                    for pid, note in notes.items():
                        if note and note_logged.get(pid) != note:
                            logging.warning("Seat shaker: %s is %s", pid, note)
                        note_logged[pid] = note
                    # lit while an open output plays: the shaker on and a game sending
                    playing = enabled and now - last_frame <= STALE and running
                    gate.sync_lights({**{pad.path: playing for pad in pads.values()},
                                      **({hd.path: playing} if hd is not None else {})})
                except Exception:
                    if not gate_logged:
                        gate_logged = True
                        logging.exception("Seat shaker: the proxy daemon's channel")
            report = reporter.message(enabled, outputs, set(pads) | ({'hd'} if hd is not None else set())
                                      | ({'audio'} if audio is not None else set()), reasons, notes)
            if report is not None:                         # (only on a change; a newer state replaces one not yet sent)
                pending = pickle.dumps(report, pickle.HIGHEST_PROTOCOL)
            if pending is not None and now >= report_retry_at:
                try:
                    sock.send(pending, socket.MSG_DONTWAIT)
                    pending = None
                except (BlockingIOError, InterruptedError):
                    report_retry_at = now + REPORT_RETRY        # nobody reads: look again in a while, nothing re-pickled
                except OSError:
                    pending = None
            wanted = set(outputs) if enabled else set()
            use_audio, use_hd = 'audio' in wanted, 'hd' in wanted
            pad_ids = [i for i in outputs if i.startswith('pad:')] if enabled else []
            if use_audio and renderer is None:
                from .seat_shaker_audio import AudioRenderer
                renderer = AudioRenderer()
                renderer.set_levels(engine / 100.0, traction / 100.0)
                renderer.set_channels(channels)
            if now - last_sample > STALE:
                synth.update(None)
                if renderer is not None:
                    renderer.update(None)
                last_sample = now - STALE            # (once per stale spell is enough, but it is cheap)
            if audio is not None and audio.failed():            # a dead sound server, a sink unplugged
                audio_logged = _warn_limited(audio_logged, "the sound output stopped: {}".format(audio.failed()), now)
                _close_audio(audio, None)
                audio = None
                audio_delay = AUDIO_RETRY[0] if now - audio_opened_at > AUDIO_HEALTHY else min(audio_delay * 2.0, AUDIO_RETRY[1])
                audio_failed_at = now
            if use_audio and audio is None and not audio_unavailable and now - audio_failed_at > audio_delay:
                try:
                    audio = (audio_opener or _open_audio)(audio_device)
                    audio_for, audio_opened_at = audio_device, now
                    reasons.pop('audio', None)
                    renderer.fade_in()
                    logging.info("Seat shaker: playing on sound output %s", audio_device or 'default')
                except (ImportError, ValueError) as e:     # no gi or GStreamer here: not worth trying again
                    audio_unavailable = True
                    reasons['audio'] = "No GStreamer here."
                    logging.warning("Seat shaker: no GStreamer, the audio output is unavailable: %s", e)
                except Exception as e:                      # no sound server, no such sink
                    audio_logged = _warn_limited(audio_logged, "cannot open the sound output: {}".format(e), now)
                    reasons['audio'] = "Cannot open the sound output: {}".format(e)
                    audio_delay = min(audio_delay * 2.0, AUDIO_RETRY[1])
                    audio_failed_at = now
            if audio is not None and (not use_audio or audio_device != audio_for):
                _close_audio(audio, renderer)               # off, another output or sink: fade to silence first
                audio = None
            if audio is not None:
                m = min(audio.wanted_frames(), _audio_max())
                if m >= 1:
                    audio.push(renderer.render(m))
            n = min(int(round((now - last_pass) * ss.RATE)), 100)
            if n < 1:
                continue
            last_pass += n / ss.RATE
            if not pad_ids and not use_hd and not pads and hd is None:
                continue
            erm_route, hd_route = route_outputs(any(i != 'hd' for i in pads), hd is not None or 'hd' in pads)
            split_now = ss.glide_split(split_now, crossover, n / ss.RATE, ss.ErmMapper.GLIDE_OCTAVES_PER_S)    # (an octave per 0.5 s)
            if xo_mapper is not None and xo_mapper.split != split_now:
                xo_mapper.set_split(split_now)
            if any(i != 'hd' for i in pads):                # a pad: its motors split at the crossover, beside the Switch controller or alone
                if xo_mapper is None:
                    xo_mapper = ss.ErmMapper(split=split_now)
                clunk_high = not all(p.clunk for i, p in pads.items() if i != 'hd')     # (measured: too short for that pad's motor)
                if hd_mapper is not None:
                    hd_mapper.clunk_high = clunk_high
                gain = hd_mapper.pad_engine_gain(synth.parts, hd_route, split_now) if hd is not None and hd_mapper is not None else None   # (the engine's level into the pad is the felt law's, and what the Switch cannot reach of it stays with the pad)
                amplitudes = ss.pad_feed(synth, xo_mapper, n, split_now, erm_route, clunk_high, gain)    # (each part at its own frequency's share and fade)
            else:
                amplitudes = mapper.feed(synth.render(n))
            if use_hd and hd is None and now - (hd_checked if 'hd' in pads else failed.get('hd', -1e9)) > 2.0:
                # (with the fallback pad playing this is the recheck: raw access that appears later is taken up)
                candidate = (hd_finder or _hd_candidate)(None)
                hd_checked = now
                raw = bool(candidate and candidate['raw'] and now - hd_refused.get(candidate['hidraw'], -1e9) > HD_REFUSED)
                waiting = bool(candidate and candidate['event'] and (raw or 'hd' not in pads) and not want(
                    [candidate['event']] + list(candidate.get('others') or ()), [candidate['hidraw']] if raw else []))
                if waiting:                            # (not a failure: looked at again shortly)
                    if 'hd' in pads:
                        hd_checked = now - 2.0 + GATE_WAIT
                    else:
                        reasons['hd'] = "Opening (waiting for the proxy daemon)."
                        failed['hd'] = now - 2.0 + GATE_WAIT
                    candidate = raw = None
                if raw:
                    for pid in [i for i, p in pads.items() if p.path == candidate['event']]:
                        pads.pop(pid).close()          # (its ordinary rumble would play over the raw packets)
                    try:
                        hd = hd_opener(candidate, opener) if hd_opener else _open_hd(candidate, opener, raw_opener)
                        from .seat_shaker_hd import HdMapper
                        ids = node_ids(candidate['event'])       # (this unit's measured floors and limits where it was calibrated)
                        item = _calibration(ids, ids[2]) if ids else None
                        hd_mapper = HdMapper(compensate=True, floors=_cal.hd_floors(item), limits=_cal.hd_limits(item))
                        hd_mapper.shares = _cal.hd_knees(item)
                        hd_mapper.cap = _cal.demand_cap('hd', item) if item else 1.0
                        hd_mapper.law = engine_law(item, split=split_now) if item else None
                        hd_guards = hd_side_guards(hd_mapper.law is not None)
                        law = hd_mapper.law
                        if law is not None:
                            law._order = order_cache
                        synth.order_hook = (lambda cyl, idle, top, car: law.order_for(cyl, idle, top, car, pad=bool(pads), log=logging)) if law is not None else None    # (one order per car for both outputs)
                        if hd_watch is not None:
                            hd_watch.close()
                        fd = motion_opener(candidate['event']) if motion_opener else getattr(hd, 'motion_fd', lambda: None)()
                        hd_watch, hd_scale = HdWatch(item, fd), 1.0
                        hd_event = candidate['event']
                        reasons.pop('hd', None)
                        logging.info("Seat shaker: HD rumble on %s (%s)", candidate['name'], candidate['hidraw'])
                    except OSError as e:               # sysfs said yes, the node said no: its ordinary rumble instead
                        hd_refused[candidate['hidraw']] = now
                        reasons['hd'] = "{} could not be opened ({}).".format(candidate['hidraw'], e)
                        candidate = dict(candidate, raw=False, reason="{} could not be opened ({})".format(candidate['hidraw'], e))
                if hd is not None or 'hd' in pads or waiting:
                    pass
                elif candidate is None:
                    hd_logged = _warn_limited(hd_logged, "no Switch Pro Controller found", now)
                    reasons['hd'] = "No Switch Pro Controller found."
                    failed['hd'] = now
                elif candidate['event'] and candidate['event'] in [p.path for p in pads.values()]:
                    reasons['hd'] = "A ticked controller plays it already."
                    failed['hd'] = now                 # (a chosen pad plays that controller already)
                elif candidate['event']:               # no raw access: the same controller as an ordinary rumble pad
                    try:
                        pads['hd'] = PadOutput(candidate['event'], opener, hold=True, others=candidate.get('others'))
                        pads['hd'].guards = (ss.DutyGuard(), ss.DutyGuard())     # (not an ERM: no weak minimum)
                        reasons.pop('hd', None)
                        hd_logged = _warn_limited(hd_logged, "{}: no HD rumble, {}; playing its ordinary rumble"
                                                  .format(candidate['name'], candidate['reason']), now)
                    except OSError as e:
                        hd_logged = _warn_limited(hd_logged, "cannot open the Switch Pro Controller: {}".format(e), now)
                        reasons['hd'] = "Cannot open the Switch Pro Controller: {}.".format(e)
                        failed['hd'] = now
                else:
                    hd_logged = _warn_limited(hd_logged, "{}: {}".format(candidate['name'], candidate['reason']), now)
                    reasons['hd'] = "{}: {}.".format(candidate['name'], candidate['reason'])
                    failed['hd'] = now
            if hd is not None and not use_hd:               # off or no longer chosen
                if hd_watch is not None:
                    hd_watch.close()
                    hd_watch = None
                hd.close()
                hd, synth.order_hook = None, None           # (the pad's pitch goes back to the true one, by a move, not a step)
            for pid in pad_ids:
                if pid in pads or now - failed.get(pid, -1e9) <= 2.0:
                    continue
                busy = {p.path for p in pads.values()} | ({hd_event} if hd is not None else set())
                path = pick_pad([c for c in pad_candidates() if c[0] not in busy], pid[4:] or None)
                if path is None:
                    reasons[pid] = "Not connected, or another output plays it."
                    failed[pid] = now
                    continue
                if not want([path]):
                    reasons[pid] = "Opening (waiting for the proxy daemon)."
                    failed[pid] = now - 2.0 + GATE_WAIT        # (not a failure: looked at again shortly)
                    continue
                try:
                    pads[pid] = PadOutput(path, opener, hold=bool(pid[4:]))     # (the unnamed first pad is never held)
                    reasons.pop(pid, None)
                    logging.info("Seat shaker: playing on %s", path)
                except OSError as e:
                    logging.warning("Seat shaker: cannot open %s: %s", path, e)
                    reasons[pid] = "Cannot open {}: {}.".format(path, e.strerror or e)
                    failed[pid] = now
            for pid in [i for i in pads if i not in wanted]:        # no longer chosen, or off: let it go
                pads.pop(pid).close()
            cap = max([pad.xmax for pad in pads.values() if pad.xmax] or [1.0])        # (what the synth may ask of the pads: the top of the demand)
            mapper.cap = cap
            if xo_mapper is not None:
                xo_mapper.cap = cap
            slope = rig_slope(pads.values())                 # one line for every actuator: the same amplitude, the same vibration
            sonic_x = sonic_stage.step(system, synth.parts, n, split_now, hd_mapper.law if hd is not None and hd_mapper is not None else None, hd is not None, pads, strengths)
            left = right = side = None                       # the Switch's two sides (left, right: bands: (low Hz, amplitude, high Hz, amplitude) or None); the one the watch and the log read
            asked = (0.0, 0.0)                               # the levels the mapper asked of each side (for the guards)
            back, far = 0.0, 0.0                             # what its watch took off (share of a pad's strong motor); the pads' part at its sensor
            if hd is not None:
                hd_mapper.slope = slope                      # (the rig's line)
                if hd_mapper.law is not None:
                    hd_mapper.law.slope = slope or hd_mapper.law.own_slope
                left, right = hd_mapper.bands(synth.parts, now, hd_route, split_now, strengths.get('hd', 1.0))
                left, right = sonic_stage.sides(left, right)             # (Sonic target's, through the crossfade; every guard below acts on it alike)
                if sonic_x > 0.0:                            # (its amplitudes under this controller's measured limits, as the mapper's own are)
                    left, right = limit_side(left, hd_mapper.limits), limit_side(right, hd_mapper.limits)
                asked = (side_level(left), side_level(right))
                if hd_guards is not None:                    # (held under each guard's ceiling here; what is really sent is accounted below)
                    left, right = (clamp_side(g, x) for g, x in zip(hd_guards, (left, right)))
                side = merge_sides(left, right)
                if hd_mapper.held and not guard_logged.get('hd-limit'):
                    logging.info("Seat shaker: the Switch's amplitude is held at its measured limit where the mix asks for more "
                                 "(said once; the limits are in the calibration's log)")
                    guard_logged['hd-limit'] = 'held'
                if hd_mapper.law is not None and hd_mapper.law.held and not guard_logged.get('hd-band'):
                    logging.info("Seat shaker: the Switch's engine is capped where its band cannot reach the level the engine asks for (said once; "
                                 "the rest of the range plays as asked)")
                    guard_logged['hd-band'] = 'held'
                if hd_scale < 1.0 and side is not None:      # (its response sagged: backed off, the low band's loss to a pad)
                    for pad in pads.values():
                        if pad.transfer and pad.curves[0]:
                            from .seat_shaker_hd import transfer
                            back = side[1] * math.sqrt(1.0 - hd_scale * hd_scale) * transfer(pad.transfer, side[0])
                            break
                    left, right = scale_side(left, hd_scale), scale_side(right, hd_scale)
                    side = merge_sides(left, right)
            shares, sent = {}, {}                            # pad -> what its guards did this pass; -> what was written to it
            for pid, pad in list(pads.items()):
                try:
                    a = ss.route_magnitudes(amplitudes, hd_route if pid == 'hd' else erm_route)   # ('hd': the Switch as a plain pad)
                    scale, on = strengths.get(pid, 1.0), pad_on.setdefault(pid, [False, False])    # (this output's strength, its motors' hysteresis)
                    m = [ss.ErmMapper.magnitude(a[i] * scale, on[i], pad.starts[i], pad.curves[i], slope, pad.feel, pad.knee, pad.xmax) for i in (0, 1)]
                    if pid != 'hd':                      # the weak motor: 0 or 0.75..1.0 (its top quarter); a spin's own drive by its level, whatever the strength but 0
                        m[1] = ss.weak_motor(m[1], weak_drive.setdefault(pid, ss.WeakDrive()).step(synth.cue['spin'], scale))
                    if pid != 'hd':                      # what the pad delivers of the engine it was asked for, for the Switch's share (HdMapper.pad_ratio): from the mapped magnitude, before the kick's overdrive
                        if hd_mapper is not None and a[0] * scale > 0.0:
                            hd_mapper.pad_ratio = ss.delivered_amplitude(m[0], pad.starts[0], pad.curves[0], slope, pad.feel, pad.knee, pad.xmax) / (a[0] * scale)
                        elif hd_mapper is not None:
                            hd_mapper.pad_ratio = 0.0
                    m = sonic_stage.magnitudes(pid, pad, m, scale)          # (Sonic target's, through the crossfade; the kick, the guards and the sharing below act on it alike)
                    m = [k.step(v, now) if k else v for k, v in zip(getattr(pad, 'kicks', None) or (None, None), m)]
                    on[:] = [v > 0.0 for v in m]
                    if pid != 'hd':                      # the limiter's cut gates the pad's ENGINE share of the magnitude sent; its events (spin, slides) play through it
                        m[0] *= 1.0 - (1.0 - synth.parts.get('limit_gate', 1.0)) * synth.pad_engine_share * (1.0 - sonic_x)      # (Sonic target's source cuts its own engine)
                    if back > 0.0 and pad.transfer and pad.curves[0]:
                        m, back = hand_back(m, pad, back, side[0]), 0.0
                    # protection: what a motor's guard holds back goes to the other motor (share_load)
                    curves = (pad.curves[0], ss.weak_curve(pad.curves[1])) if pid != 'hd' else pad.curves     # (the weak motor starts at 0.75 for the sharing)
                    m, info = ss.share_load(m, pad.guards, curves, n / ss.RATE, law=_laws(pad)[0], weak_min=ss.WEAK_MIN if pid != 'hd' else 0.0)
                    if info['engaged']:
                        shares[pid] = (pad, info)
                    pad.set(m[0], m[1], now)
                    sent[pid] = (m[0], m[1])
                    far = math.hypot(far, *(ss.curve_response(c, v) if c else 0.0 for c, v in zip(pad.far, m)))
                except OSError as e:                  # unplugged: the other outputs play on
                    logging.warning("Seat shaker: %s lost: %s", pad.path, e)
                    pad.close()
                    del pads[pid]
                    failed[pid] = now
                    reasons[pid] = "Lost: {}.".format(e.strerror or e)
            for pid, (pad, info) in shares.items():          # and what the pad's motors could not make up, to the Switch
                missing = _missing(pad, info)
                if missing > 0.0 and hd is not None and pad.transfer and pid != 'hd' and hd_scale >= 1.0:
                    from .seat_shaker_hd import take_load
                    # (at the frequency of what the pad plays, never merged into another tone)
                    before, held_before = right, missing
                    right, missing = take_load(right, missing, pad.transfer, ss.content_hz(synth.parts, split_now), hd_mapper.limits)
                    if hd_mapper.law is None:                # (the old chain plays the same on both)
                        left = right
                    if hd_guards is not None:                # (under the guards' ceilings again: what the clamp took off was not delivered, so it is still missing)
                        taken = side_level(right) - side_level(before)
                        left, right = (clamp_side(g, x) for g, x in zip(hd_guards, (left, right)))
                        if taken > 1e-9 and held_before > missing:
                            kept = min(max((side_level(right) - side_level(before)) / taken, 0.0), 1.0)
                            missing = held_before - (held_before - missing) * kept
                    side = merge_sides(left, right)
                short = _shortfall(pad, info, missing)
                pad.shared[0] += 1
                pad.shared[1] += short <= PRESERVED
                pad.shared[2] += short
                guard_logged = _share_log(guard_logged, pid, short)
            for pid in [i for i in guard_logged if i not in shares and guard_logged[i] and i not in ('hd-limit', 'hd-band')]:
                if all(g.ceiling() >= 1.0 for g in pads[pid].guards) if pid in pads else True:
                    guard_logged = _share_log(guard_logged, pid, None)
            if hd is not None:
                try:
                    # (the Switch is never held back to match a pad's slower start: an onset leads on the fast actuator and the pad adds body as it spins up)
                    side = merge_sides(left, right)
                    if hd_guards is not None:                # (the guards count what is really sent: after the backing off, the hold and what a pad's load added)
                        for g, was, x in zip(hd_guards, asked, (left, right)):
                            g.account(max(was, side_level(x)), side_level(x), n / ss.RATE)
                    hd.set(left, right, now)
                    hd_scale = hd_watch.feed(side, n / ss.RATE, far) if hd_watch is not None else 1.0
                except OSError as e:                  # unplugged: the other outputs play on
                    logging.warning("Seat shaker: the Switch Pro Controller is lost: %s", e)
                    if hd_watch is not None:
                        hd_watch.close()
                        hd_watch = None
                    hd.close()
                    hd, failed['hd'], synth.order_hook = None, now, None
                    reasons['hd'] = "Lost: {}.".format(e.strerror or e)
            if trace is not None:
                trace.row(now, dict(synth.parts, sonic=sonic_x), split_now, sent, side if hd is not None else None, hd_scale)
    except (SystemExit, KeyboardInterrupt):
        pass
    finally:
        if trace is not None:
            trace.close()
        if hd_watch is not None:
            hd_watch.close()                            # (the sensor's fuzz put back, while the output still holds the node)
        if hd is not None:
            hd.close(wait=True)                         # (the silence goes out before the process ends)
        for pad in pads.values():
            pad.close()
        if audio is not None:
            _close_audio(audio, renderer)               # (SIGTERM too: the cone is not cut mid-cycle)
        if gate is not None:
            gate.close()                                # (the daemon puts the controllers' lights out)
