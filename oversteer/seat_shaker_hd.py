"""Seat shaker output for the Nintendo Switch Pro Controller's "HD rumble": two linear resonant actuators (left and
right grip), each playing the sum of two sines, a low band (41 to 626 Hz) and a high band (82 to 1253 Hz), each with
its own amplitude. So the engine's firing frequency is played as a frequency, not as a motor's speed.

    Synth.parts --HdMapper.bands()--> ((low Hz, amp, high Hz, amp) left, (...) right) --packet()--> report 0x10

The device (kernel 7.0 drivers/hid/hid-nintendo.c, the driver that stays bound; nothing is unbound, no root):
- The driver's own FF_RUMBLE plays fixed frequencies (JC_RUMBLE_DFLT_LOW_FREQ 160, _HIGH_FREQ 320) and one amplitude
  for both bands (joycon_set_rumble), so frequencies need the raw report: output report 0x10, written to the
  controller's hidraw node. hidraw and the driver send through the same call (hid_hw_output_report: hidraw.c
  hidraw_send_report, hid-nintendo.c __joycon_hid_send); the report is the driver's own struct joycon_rumble_output
  (ten bytes), padded with zeros to 49 as SDL sends it and as the trial on the real controller (2026-12-06) did.
- The driver sends rumble only for an FF effect (joycon_handle_rumble_report: while its queue is not empty or for
  JC_RUMBLE_ZERO_AMP_PKT_CNT = 5 packets after one), and it has enabled vibration at probe (joycon_enable_rumble).
  With no effect playing it sends nothing, so nothing overrides these packets. A subcommand (a player LED written)
  carries the driver's last rumble data, silence: one packet of ours is replaced then, until the next.
- Rate: one packet every PERIOD = 12.5 ms (the process passes every 5 ms while this output is open: 12.5 to 15 ms),
  the cadence of the controller's own input reports (the driver's JC_INPUT_REPORT_MIN/MAX_DELTA, 8 to 17 ms) and what
  the trial on the real controller played cleanly over USB. SDL's driver (SDL_hidapi_switch.c) is more careful, 30 ms
  ("the motors can miss the command in USB mode"), and refreshes a held rumble every 50 ms to keep it running: a missed
  packet is replaced by the next one here, a level is sent again every period while it plays (the refresh), and
  silence is sent three times, then nothing; on closing twice, 30 ms apart.
- The packet number (byte 1) counts 0..15 with every packet (the driver's subcmd_num does the same for its own).
- Silence however the process ends: this output also holds one FF_RUMBLE effect of zero strength playing on the
  controller's event node (endless: replay length 0). When its file closes (exit, crash, kill -9) the kernel stops
  the effect (ff-core.c input_ff_flush -> erase_effect -> ff-memless.c ml_ff_playback: FF_EFFECT_ABORTING), which
  calls the driver with zero and makes it send the neutral packet itself. Without that node the raw path is not used.
- Raw only on USB with the nintendo driver bound and both nodes writable (udev's uaccess, as Steam's rules give); else
  the same controller plays through the generic FF_RUMBLE path (seat_shaker_process.PadOutput) and the window says why.
  Over Bluetooth the driver times every packet against the input reports to avoid disconnections; not done here.

Encoding (dekuNukem's Nintendo_Switch_Reverse_Engineering rumble_data_table.md, the tables the kernel carries): four
bytes a side, left then right. With c = round(32 x log2(f / 10)): the high band's 9 bits are (c - 0x60) x 4 (byte 0, and
bit 0 of byte 1), the low band's 7 bits c - 0x40 (byte 2). An amplitude is a step i of 0..100 (AMPLITUDES, 0 to 1.003):
the high band's is 2 i in byte 1, the low band's 0x40 + i / 2 in byte 3 with the odd step in bit 7 of byte 2.
Neutral (silence) is 00 01 40 40: 320 Hz and 160 Hz at amplitude 0."""
import ctypes
import math
import os
import time

VENDOR, PRODUCT = 0x057E, 0x2009            # the Switch Pro Controller (Joy-Cons are Bluetooth only: not played raw)
BUS_USB = 0x0003
FF_RUMBLE = 0x50
REPORT_RUMBLE = 0x10
PERIOD = 0.0125                              # s between packets (see above)
CLOSE_GAP = 0.030                            # s between the two silences on closing
PACKET_LEN = 49
ZERO_PACKETS = 3                             # silence is sent this many times, then nothing
LOW_HZ = (41.0, 626.0)
HIGH_HZ = (82.0, 1253.0)
NEUTRAL = bytes((0x00, 0x01, 0x40, 0x40))
FLOOR = 0.02                                 # amplitude below which a part is not played
ENGINE_HZ = (41.0, 300.0)                    # the low band's range for the engine; above it the half order is played
RESONANCE = (160.0, 320.0)                   # Hz, low and high band: where the actuators are far stronger (see HdMapper)
CHATTER_RATE = {'lock': 17.0, 'abs': 14.0}   # Hz (the synth's): lock-up and ABS pulse at the part's own rate
TREAD = 0.030                                # m: a road tyre's tread block spacing (25 to 40 mm), the texture the rubber slides over
STRONG_HZ = (RESONANCE[0] / 2 ** 0.5, RESONANCE[0] * 2 ** 0.5)     # the octave around the low resonance (113 to 226 Hz)
BELIEVABLE = 20.0                            # Hz: a texture frequency under this (hardly any sliding speed) is not used
STRONG = 0.3                                 # traction amplitude from which an event takes both bands and mutes the engine
ENGINE_BOOST = 0.0                           # 0..1: the engine also at the high band's resonance, this share of its amplitude

# amplitude x 1000 of each step 0..100 (the kernel's joycon_rumble_amplitudes)
AMPLITUDES = (0, 10, 12, 14, 17, 20, 24, 28, 33, 40, 47, 56, 67, 80, 95, 112, 117, 123, 128, 134, 140, 146, 152, 159, 166,
              173, 181, 189, 198, 206, 215, 225, 230, 235, 240, 245, 251, 256, 262, 268, 273, 279, 286, 292, 298, 305,
              311, 318, 325, 332, 340, 347, 355, 362, 370, 378, 387, 395, 404, 413, 422, 431, 440, 450, 460, 470, 480,
              491, 501, 512, 524, 535, 547, 559, 571, 584, 596, 609, 623, 636, 650, 665, 679, 694, 709, 725, 741, 757,
              773, 790, 808, 825, 843, 862, 881, 900, 920, 940, 960, 981, 1003)


# -- the encoding (pure) --

def freq_code(hz):
    """c = round(32 x log2(hz / 10)): the table's step of a frequency."""
    return int(round(32.0 * math.log2(max(hz, 1.0) / 10.0)))


def code_hz(code):
    return 10.0 * 2.0 ** (code / 32.0)


def encode_high(hz):
    """The high band's 9-bit frequency value (0x004 at 82 Hz to 0x1FC at 1253 Hz); clamped to the band."""
    return (min(max(freq_code(hz), 0x61), 0xDF) - 0x60) * 4


def encode_low(hz):
    """The low band's 7-bit frequency value (0x01 at 41 Hz to 0x7F at 626 Hz); clamped to the band."""
    return min(max(freq_code(hz), 0x41), 0xBF) - 0x40


def amp_step(amplitude):
    """The step 0..100 whose amplitude is nearest (0 below half the smallest, 0.010; 100 from 1.003 up)."""
    a = amplitude * 1000.0
    if not a >= 5.0:
        return 0
    lo, hi = 1, len(AMPLITUDES) - 1
    while lo < hi:
        mid = (lo + hi) // 2
        if AMPLITUDES[mid] < a:
            lo = mid + 1
        else:
            hi = mid
    return lo - 1 if lo > 1 and a - AMPLITUDES[lo - 1] < AMPLITUDES[lo] - a else lo


def encode_side(low_hz, low_amp, high_hz, high_amp):
    """One actuator's four bytes. Both amplitudes 0: the neutral pattern."""
    hi_step, lo_step = amp_step(high_amp), amp_step(low_amp)
    if not hi_step and not lo_step:
        return NEUTRAL
    hf, lf = encode_high(high_hz), encode_low(low_hz)
    return bytes((hf & 0xFF, (hf >> 8) | hi_step * 2, lf | (0x80 if lo_step & 1 else 0), 0x40 + lo_step // 2))


def packet(counter, left=None, right=None):
    """Output report 0x10: the id, the packet number (0..15), the left actuator's bytes, the right's, zeros up to
    PACKET_LEN. A side is (low Hz, low amplitude, high Hz, high amplitude); None: neutral."""
    return (bytes((REPORT_RUMBLE, counter & 0x0F)) + (encode_side(*left) if left else NEUTRAL)
            + (encode_side(*right) if right else NEUTRAL)).ljust(PACKET_LEN, b'\0')


class HdMapper:
    """Synth.parts to the two bands, the same on both actuators (on a seat left and right cannot be told apart).

    The actuators' response: no measured curve was found in the sources read for this (the kernel driver, SDL, the
    protocol notes), so none is assumed. What is known: they are resonant, strongest near RESONANCE (the frequencies
    the kernel driver itself plays, JC_RUMBLE_DFLT_LOW_FREQ 160 and _HIGH_FREQ 320), and on the real controller on a
    seat (2026-12-06) a 100 Hz high-band carrier at 0.85 could not be felt. So what must be felt is played at resonance,
    and only the engine's pitch is played away from it.

    The engine, low band: its firing frequency, held inside ENGINE_HZ (41 Hz at the bottom; above the top the half
    order, an octave down, until it fits), at the engine's amplitude (load, the idle lope and the limiter's cuts are in
    the block's mean) plus the gear change's thump. `boost` (ENGINE_BOOST) adds the high band at its resonance at that
    share of the amplitude, for more force at the cost of a fixed tone over the pitch.
    Traction: pulses, silent between them, on a carrier from the event's physics. Rubber sliding over a texture of
    spacing TREAD at speed v is excited at v / TREAD (the tread-pattern frequency of tyre noise: speed over pitch
    length), with v the ground speed for lock-up and ABS (the texture passing under the braked wheel), the driven
    tyres' slip speed for wheelspin and the sideways sliding speed for a slide (Synth.motion). The carrier is that
    frequency moved by octaves into STRONG_HZ on the low band, and an octave above it on the high band, so both sit
    around the resonances; under BELIEVABLE Hz, or with no speed known, it is the resonance itself.
    Lock-up and ABS switch on and off at the wheel's own lock-and-release rate where the telemetry shows the cycle
    (Synth: 4 to 25 Hz), else at the synth's rate for the part; wheelspin is irregular (each packet on or off at
    random, its strength following the slip); sliding and the road are the same, softer. The strongest of the three
    plays. From STRONG up it takes both bands and the engine is muted so that the event reads; a weaker one plays on
    the high band alone over the engine."""

    def __init__(self, boost=None):
        self.boost = ENGINE_BOOST if boost is None else min(max(float(boost), 0.0), 1.0)
        self._noise = 0x1F123BB5
        self._chatter, self._last = 0.0, None        # the pulse's phase (cycles) and when it was last moved on

    @staticmethod
    def carrier(speed):
        """The low band's carrier (Hz) for rubber sliding at `speed` m/s: speed / TREAD by octaves into STRONG_HZ;
        the resonance where that is not believable."""
        hz = (speed or 0.0) / TREAD
        if not hz >= BELIEVABLE:
            return RESONANCE[0]
        while hz >= STRONG_HZ[1]:
            hz *= 0.5
        while hz < STRONG_HZ[0]:
            hz *= 2.0
        return hz

    def _rand(self):
        x = self._noise
        x ^= (x << 13) & 0xFFFFFFFF
        x ^= x >> 17
        x ^= (x << 5) & 0xFFFFFFFF
        self._noise = x
        return x / 4294967296.0

    @staticmethod
    def engine(parts):
        """The low band (Hz, amplitude); None where the engine is silent."""
        hz, amp = parts.get('hz') or 0.0, (parts.get('engine') or 0.0) + (parts.get('thump') or 0.0)
        if hz < 1.0 or amp < FLOOR:
            return None
        while hz > ENGINE_HZ[1]:
            hz *= 0.5
        return max(hz, ENGINE_HZ[0]), min(amp, 1.0)

    def traction(self, parts, now):
        """(the pulse's amplitude now, the event's strength, the low band's carrier Hz); None where the tyres grip."""
        spin = parts.get('spin') or 0.0
        kind = max(CHATTER_RATE, key=lambda k: parts.get(k) or 0.0)
        chatter = parts.get(kind) or 0.0
        slide = math.hypot(parts.get('slide') or 0.0, parts.get('road') or 0.0)
        strength = min(max(spin, chatter, slide), 1.0)
        dt, self._last = (0.0 if self._last is None else min(max(now - self._last, 0.0), 0.1)), now
        if strength < FLOOR:
            return None
        if chatter >= spin and chatter >= slide:
            self._chatter = (self._chatter + dt * (parts.get('lock_rate') or CHATTER_RATE[kind])) % 1.0
            return (strength if self._chatter < 0.5 else 0.0), strength, self.carrier(parts.get('v_ground'))
        if spin >= slide:
            return (strength if self._rand() < 0.6 else 0.0), strength, self.carrier(parts.get('v_spin'))
        return (0.6 * strength if self._rand() < 0.6 else 0.0), strength, self.carrier(parts.get('v_slide'))

    def bands(self, parts, now=0.0):
        """(left, right), each (low Hz, low amplitude, high Hz, high amplitude), the two the same; None for silence."""
        engine, traction = self.engine(parts), self.traction(parts, now)
        if engine is None and traction is None:
            return None, None
        low_hz, low = engine or (RESONANCE[0], 0.0)
        high_hz, high = RESONANCE[1], low * self.boost
        if traction is not None:
            pulse, strength, carrier = traction
            high_hz, high = 2.0 * carrier, pulse
            if strength >= STRONG:                      # both bands around resonance, nothing between the pulses
                low_hz, low = carrier, pulse
        side = (low_hz, low, high_hz, high)
        return side, side


# -- the device --

SYSFS_HIDRAW = '/sys/class/hidraw'


def _ff_rumble(text):
    """Whether a sysfs capabilities/ff bitmask (words, the highest first) has FF_RUMBLE. Words are one long each."""
    bits = 8 * ctypes.sizeof(ctypes.c_ulong)
    try:
        value = 0
        for word in text.split():
            value = value << bits | int(word, 16)
    except ValueError:
        return False
    return bool(value >> FF_RUMBLE & 1)


def hd_candidates(root=SYSFS_HIDRAW, dev='/dev', access=os.access):
    """Every Switch Pro Controller here, from sysfs (no device node is opened): dicts of name, hidraw (path), event
    (the input node with FF_RUMBLE; None where there is none), raw (whether the raw path can be used) and reason (why
    not, a sentence for the window; '' where raw)."""
    out = []
    try:
        nodes = sorted(n for n in os.listdir(root) if n.startswith('hidraw'))
    except OSError:
        return out
    for node in nodes:
        base = os.path.join(root, node, 'device')
        info = {}
        try:
            with open(os.path.join(base, 'uevent')) as f:
                for line in f:
                    key, _, value = line.strip().partition('=')
                    info[key] = value
            bus, vendor, product = (int(x, 16) for x in info.get('HID_ID', '').split(':'))
        except (OSError, ValueError):
            continue
        if (vendor, product) != (VENDOR, PRODUCT):
            continue
        event, name = None, info.get('HID_NAME') or 'Pro Controller'
        try:
            inputs = sorted(os.listdir(os.path.join(base, 'input')))
        except OSError:
            inputs = []
        for entry in inputs:
            folder = os.path.join(base, 'input', entry)
            try:
                with open(os.path.join(folder, 'capabilities', 'ff')) as f:
                    if not _ff_rumble(f.read()):
                        continue
                events = sorted(n for n in os.listdir(folder) if n.startswith('event'))
                with open(os.path.join(folder, 'name')) as f:
                    name = f.read().strip() or name
            except OSError:
                continue
            if events:
                event = os.path.join(dev, 'input', events[0])
                break
        hidraw = os.path.join(dev, node)
        if info.get('DRIVER') != 'nintendo' or event is None:
            reason = "the kernel's Nintendo driver is not handling it"
        elif bus != BUS_USB:
            reason = "it is connected over Bluetooth, where only the kernel driver can time the packets safely (use the USB cable)"
        elif not access(hidraw, os.W_OK):
            reason = "this system gives no write access to {}".format(hidraw)
        elif not access(event, os.W_OK):
            reason = "this system gives no write access to {}".format(event)
        else:
            reason = ''
        out.append({'name': name, 'hidraw': hidraw, 'event': event, 'raw': not reason, 'reason': reason})
    return out


def pick_hd(candidates, name=None):
    """The candidate named `name` (its name or event node), else the first that can play raw, else the first; None."""
    for c in candidates:
        if name and name in (c['name'], c['event'], c['hidraw']):
            return c
    for c in candidates:
        if c['raw']:
            return c
    return candidates[0] if candidates else None


def status_text(candidate):
    """The window's line under the output for the controller that would play (pick_hd's)."""
    if candidate is None:
        return "No Switch Pro Controller found: nothing plays. Connect one with its USB cable."
    if candidate['raw']:
        return "{}: plays the engine's own frequency (HD rumble).".format(candidate['name'])
    if candidate['event']:
        return ("{}: plays as an ordinary rumble controller, without frequency control, because {}."
                .format(candidate['name'], candidate['reason']))
    return "{}: cannot play, because {}.".format(candidate['name'], candidate['reason'])


class HdOutput:
    """The raw rumble reports to one controller, with the kernel-side guard (see the module's text). set() takes
    HdMapper.bands()' two sides at most every PERIOD; close() leaves the actuators silent."""

    def __init__(self, hidraw, event, opener=None, raw_opener=None, sleep=None):
        self.path = hidraw
        self.counter = 0
        self.sent_at = -1e9
        self.zeros = 0                                 # neutral packets still to send
        self._sleep = sleep
        self.guard, self.guard_id, self.fd = None, -1, None
        try:
            self._arm_guard(event, opener)
            self.fd = (raw_opener or self._open_raw)(hidraw)
        except BaseException:
            self._drop_guard()
            raise

    @staticmethod
    def _open_raw(path):
        return os.open(path, os.O_WRONLY | os.O_NONBLOCK | os.O_CLOEXEC)

    def _arm_guard(self, event, opener):
        """An endless zero FF_RUMBLE effect, playing: whatever ends this process, the kernel stops it and the driver
        sends silence."""
        from evdev import InputDevice, ecodes, ff
        self.guard = (opener or InputDevice)(event)
        effect = ff.Effect(ecodes.FF_RUMBLE, -1, 0, ff.Trigger(0, 0), ff.Replay(0, 0),
                           ff.EffectType(ff_rumble_effect=ff.Rumble(strong_magnitude=0, weak_magnitude=0)))
        self.guard_id = self.guard.upload_effect(effect)
        self.guard.write(ecodes.EV_FF, self.guard_id, 1)

    def _drop_guard(self):
        guard, self.guard = self.guard, None
        if guard is None:
            return
        try:
            if self.guard_id >= 0:
                from evdev import ecodes
                guard.write(ecodes.EV_FF, self.guard_id, 0)       # (the driver sends its neutral packet)
                guard.erase_effect(self.guard_id)
        except OSError:
            pass
        try:
            guard.close()
        except OSError:
            pass
        self.guard_id = -1

    def _write(self, left, right):
        data = packet(self.counter, left, right)
        self.counter = (self.counter + 1) & 0x0F
        if os.write(self.fd, data) != len(data):
            raise OSError("short write to {}".format(self.path))

    def set(self, left, right, now):
        """One packet when PERIOD has passed: the two sides, or silence (ZERO_PACKETS times, then nothing). Returns
        whether it wrote. OSError: the controller is gone."""
        if now - self.sent_at < PERIOD:
            return False
        silent = packet(0, left, right)[2:10] == NEUTRAL + NEUTRAL
        if silent:
            if self.zeros <= 0:
                return False
            self.zeros -= 1
            self._write(None, None)
        else:
            self.zeros = ZERO_PACKETS
            self._write(left, right)
        self.sent_at = now
        return True

    def close(self):
        """Silence (twice, CLOSE_GAP apart: a packet can be missed), then the guard's own, then the nodes closed."""
        try:
            if self.fd is not None:
                self._write(None, None)
                (self._sleep or time.sleep)(CLOSE_GAP)
                self._write(None, None)
        except OSError:
            pass
        finally:
            fd, self.fd = self.fd, None
            self._drop_guard()
            if fd is not None:
                try:
                    os.close(fd)
                except OSError:
                    pass
