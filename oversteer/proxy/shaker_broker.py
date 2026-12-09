"""The daemon's side of the hidden seat-shaker controllers.

A controller strapped to the chair as an actuator is hidden from everything: its event, js, mouse and hidraw nodes
are root-only (manager.hide_rules, a spec of kind 'shaker'), so no game, Steam, SDL or Wine can open it. The seat
shaker runs as the user, so the daemon (root) stands between it and the device, on a unix socket.

The channel, SOCKET (SOCK_SEQPACKET, one JSON object per message; an "id" in a request comes back in its answer):

    {"op": "list"}                               -> {"ok": true, "nodes": ["/dev/hidraw22", "/dev/input/event264", ...]}
    {"op": "open", "node": "/dev/input/event264"} -> {"ok": true} with a descriptor, or {"ok": false, "error": "..."}
    {"op": "open", "node": "/dev/input/event265", "mode": "read"}
                                                 -> {"ok": true, "mode": "read"} with a read-only descriptor
    ("list" also answers "read": the nodes that can be opened so. A daemon from before this request ignores "mode"
    and answers without it, with a write-only descriptor: the client tells by the answer's "mode".)

What "open" gives:
- An event node: the node itself, opened write-only, handed over (SCM_RIGHTS). The shaker uploads and plays its
  FF_RUMBLE effects through it with no relay. Write-only stops read(), not ioctls: the holder can also grab the
  node, write events to it and query the state of that controller's own buttons and axes (EVIOCGKEY and the like).
  That is all an evdev node has, and the controller is the shaker's alone.
- A motion-sensor node, with "mode": "read": the node itself, opened read-only, for the seat shaker's calibration
  (seat_shaker_calrun.py reads the controller's own accelerometer and gyro while its motors play). Only an event
  node of a seat-shaker controller whose input device says INPUT_PROP_ACCELEROMETER in sysfs (hid-playstation's
  "Motion Sensors", hid-nintendo's "(IMU)"), checked again on the opened descriptor: never the pad's buttons and
  sticks, never its touchpad, never another device. Read-only stops write(), not ioctls: the holder can grab that
  node and change its axes' fuzz and flat (EVIOCSABS; the calibration sets the fuzz to 0 while it measures). All
  that node carries is how the chair moves.
- The Switch Pro's raw HID node: never the node. hidraw's ioctls ignore the open mode, so any descriptor to it can
  read and write feature reports (HIDIOCGFEATURE/HIDIOCSFEATURE) and send any output report (on a DualShock 4 that
  is the paired host's address and link key; on the Switch, its flash). The daemon keeps the node and hands over
  one end of a socket pair instead: each datagram written to it is checked to be one HD rumble report
  (hd_packet_ok: report 0x10, 49 bytes, nothing after the two actuators' eight bytes) and written to the node by a
  thread of that relay, the newest one only and never sooner than HD_GAP after the one before (the driver's own
  pacing, below). When the node fails the daemon closes its end, so the shaker's next write fails as a write to an
  unplugged controller would. A connection has one relay per node (a new one replaces it) and the daemon
  MAX_RELAYS in all. When the shaker's end closes (the process ended or was killed) the relay writes silence.
- Any other raw HID node: refused.

What limits it:
- Who: the socket is mode 0600 and owned by the user who installed the service (calibration.UID_FILE); each
  connection's SO_PEERCRED uid is checked against root and that user as well. Another user gets nothing.
- What: only a real HID controller matching a source of an enabled 'shaker' spec, found by the daemon in sysfs
  (hid_base): a HID device on USB, on Bluetooth through the kernel's own driver, or on Bluetooth through BlueZ's
  userspace HID (UserspaceHID=true: bus 0005, directly under /sys/devices/virtual/misc/uhid). Nothing else
  under /sys/devices/virtual is ever a controller here: a uinput device can carry any vendor, product, name and
  uniq, and Steam's rules let a user program create one. /dev/uhid is root's; and were a user able to make a uhid
  device with a shaker's identity, each controller is its own HID directory and a descriptor is only given to a
  node under that directory, so all they would be handed is the device they made themselves.
  The client's "node" is only looked up in the daemon's list; the path opened is the daemon's own, without
  following a link, and after the open the descriptor must be a character device that sysfs (/sys/dev/char/M:m)
  places under that controller's own HID directory, so a node number reused by another device is refused.
- Lights are not the daemon's: its /sys is read-only (ProtectKernelTunables). A udev rule of the same generated
  set (manager.hide_rules) puts each LED of a shaker controller out when it appears and gives its brightness file
  to the installing user; the shaker process writes it (seat_shaker_gate.py).

The Switch Pro's pacing and its hang (2026-12-08). hid-nintendo never sends two output reports closer than 20 ms
over USB (JC_SUBCMD_RATE_LIMITER_USB_MS; rumble at most every JC_RUMBLE_PERIOD_MS = 50 ms), each after an input
report: "sending subcommands and/or rumble data at too high a rate can cause bluetooth controller disconnections".
The relay wrote the shaker's packets as they came, every 12.5 ms, four times that limit, and the controller was
found silent twice: no input report at all, the driver's LED writes and rumble timing out ("timeout waiting for
input report", -110), cured by binding the driver again (its probe repeats the USB handshake and the report mode).
Which of the candidates stopped it is not proven; the relay now keeps the driver's limit, HD_GAP.
- The relay reads the node's input reports while it plays (it alone: none leaves the daemon). A controller in the
  driver's report mode sends one every 15 ms; none for HANG_S is the hang. It is logged with what the relay had
  sent, so the next one says what came before it.
- Recovery (rebind): the daemon writes that one HID device's name to its driver's unbind and bind files
  (/sys/bus/hid/drivers/nintendo, the one part of /sys the unit lets it write). Only a device of a 'shaker' source
  under that driver, only while every node of it is root-only (nodes_hidden: no game can have it open, and the
  nodes that come back are matched by the same rules), only on USB (a raw relay is refused on Bluetooth, where the
  driver's gap is 60 ms), only once the driver has made its input devices (a probe under way is silent too), at
  most once per REBIND_EVERY per controller and REBIND_MAX times in a row (then it waits for a replug). A write
  that fails with no report for HANG_S counts as a hang too. The daemon says at start whether it can write the
  bind file (can_rebind). The relay ends, the shaker opens the
  new nodes as after a replug and writes the lights again; REBIND_CHECK later the new nodes are checked to be
  root-only, and said so in the log either way.

What it is not: a wall against a program of the same user that sets out to speak this protocol. Such a program
could also ptrace the app. The devices are hidden from everything that looks for controllers (/dev/input,
/dev/hidraw, udev, the desktop's libinput), which is what a game, Steam, SDL and Wine do.

The list of controllers is kept (sweep): read from sysfs at start, after a udev event (poke), every SWEEP_EVERY and
when a request names a node that is not in it. A request is answered from the list, without a scan.

No GUI import: this file is part of the daemon's root-owned copy (install.DAEMON_FILES)."""
import json
import logging
import os
import re
import select
import socket
import stat
import struct
import threading
import time

SOCKET = '/run/oversteer/shaker.sock'
MAX_MESSAGE = 4096
MAX_CLIENTS = 8
SEND_TIMEOUT = 0.2              # s a client gets to take an answer before it is dropped
SWEEPS = (0.5, 3.0)             # s after a hot-plug event the devices are looked at again (the LEDs register late)
SWEEP_EVERY = 30.0              # s between looks with no event (no pyudev, a missed event)
HD_ID = (0x057e, 0x2009)        # the Switch Pro Controller: the one raw HID node that is played, through a relay
HD_REPORT, HD_PACKET_LEN = 0x10, 49          # (seat_shaker_hd.REPORT_RUMBLE, PACKET_LEN)
# What "on" is, per layout (the LED's name after the device prefix -> brightness); every other LED of it is 0.
# hid-playstation's light bar ("input12:red", ":green", ":blue", ":global"): the blue it starts with.
# hid-nintendo's player LEDs ("0003:057E:2009.0005:green:player-1" .. ":blue:player-5"): player 1.
LIGHTS_ON = ({'red': 0, 'green': 0, 'blue': 64, 'global': 1}, {'green:player-1': 1})
MAX_RELAYS = 4                  # HD relays alive at once, over all connections
HD_GAP = 0.020                  # s between two packets to the node at least: the driver's own limit over USB (see above)
HD_SILENCE = bytes((HD_REPORT, 0, 0x00, 0x01, 0x40, 0x40, 0x00, 0x01, 0x40, 0x40)) + bytes(HD_PACKET_LEN - 10)
HANG_S = 1.0                    # s without an input report from a controller that is played: it hangs
REBIND_EVERY = 60.0             # s between two rebinds of one controller at least
REBIND_MAX = 3                  # rebinds in a row of one controller; after that it is left until it is plugged in again
REBIND_HEALTHY = 600.0          # s a relay played before its hang for the count to start again
REBIND_PAUSE = 0.2              # s between the unbind and the bind
REBIND_CHECK = 5.0              # s after a rebind the new nodes are checked to be hidden
HD_DRIVER = 'nintendo'          # the one HID driver a device is ever rebound to
_LED_PREFIX = re.compile(r'^(?:input\d+|[0-9A-Fa-f]{4}:[0-9A-Fa-f]{4}:[0-9A-Fa-f]{4}\.[0-9A-Fa-f]+):(.*)$')
# A HID device's directory name: bus (USB 0003, Bluetooth 0005), vendor, product, instance
_HID_DIR = re.compile(r'^(0003|0005):([0-9A-F]{4}):([0-9A-F]{4})\.[0-9A-F]{4,}$')
INPUT_PROP_ACCELEROMETER = 0x06     # (linux/input-event-codes.h) a motion sensor's input device


def _read(path):
    try:
        with open(path) as f:
            return f.read().strip()
    except (OSError, UnicodeDecodeError):
        return ''


def _listdir(path):
    try:
        return sorted(os.listdir(path))
    except OSError:
        return []


def _hex(text):
    try:
        return int(text, 16)
    except (TypeError, ValueError):
        return None


def _under(path, folder):
    return path == folder or path.startswith(folder.rstrip(os.sep) + os.sep)


def is_motion(folder):
    """Whether an input device's sysfs directory (.../input/inputN) is a motion sensor: INPUT_PROP_ACCELEROMETER in
    its 'properties' bitmask (hex words, the highest first; the bit is in the lowest)."""
    words = _read(os.path.join(folder, 'properties')).split()
    value = _hex(words[-1]) if words else None
    return value is not None and bool(value >> INPUT_PROP_ACCELEROMETER & 1)


def hd_packet_ok(data):
    """Whether a datagram is one HD rumble report and nothing else: report 0x10, the packet number, eight bytes of
    actuator data, zeros (seat_shaker_hd.packet). No other report id, so no subcommand ever goes through the relay."""
    return (len(data) == HD_PACKET_LEN and data[0] == HD_REPORT and data[1] <= 0x0F and not any(data[10:]))


class Device:
    """One controller: its HID device's directory (the key: a replugged controller is another one) and what hangs
    from it."""

    def __init__(self, base):
        self.base = base
        self.vendor = self.product = None
        self.names = []
        self.uniqs = set()          # its input devices' 'uniq' (the controller's own address, where the driver sets one)
        self.nodes = {}             # device node path -> 'event' or 'hidraw'
        self.others = set()         # its js and mouse nodes: never opened here, but hidden with the rest (nodes_hidden)
        self.motion = set()         # its event nodes that are motion sensors (is_motion): what may be opened to read
        self.leds = {}              # LED name after the prefix -> (brightness file, max_brightness)

    @property
    def name(self):
        return self.names[0] if self.names else os.path.basename(self.base)

    def matches(self, source):
        """A 'shaker' spec's source: vendor and product, its name pattern against any of the device's names, and
        its uniq where it has one (that controller and no other of the model)."""
        if source.vendor != self.vendor or source.product != self.product:
            return False
        if getattr(source, 'uniq', None) is not None and source.uniq.lower() not in {u.lower() for u in self.uniqs}:
            return False                # (a driver may spell the address in either case, USB against Bluetooth)
        if source.name is None:
            return True
        try:
            return any(re.search(source.name, name) for name in self.names)
        except re.error:
            return False


def hid_base(base, sysroot='/sys'):
    """(vendor, product) where `base` is a real HID controller's directory, else None: named as the kernel names a
    USB or Bluetooth HID device, saying the same in its uevent, and either outside /sys/devices/virtual or a
    Bluetooth one directly under /sys/devices/virtual/misc/uhid (BlueZ's userspace HID; only root opens /dev/uhid).
    Never a uinput device (/sys/devices/virtual/input): any program with access to /dev/uinput can make one, with
    any identity."""
    match = _HID_DIR.match(os.path.basename(base))
    if not match:
        return None
    if not _under(base, os.path.realpath(os.path.join(sysroot, 'devices'))):
        return None
    if _under(base, os.path.realpath(os.path.join(sysroot, 'devices', 'virtual'))):
        uhid = os.path.realpath(os.path.join(sysroot, 'devices', 'virtual', 'misc', 'uhid'))
        if match.group(1) != '0005' or os.path.dirname(base) != uhid:
            return None
    vendor, product = int(match.group(2), 16), int(match.group(3), 16)
    ids = ''
    for line in _read(os.path.join(base, 'uevent')).splitlines():
        if line.startswith('HID_ID='):
            ids = line[7:]
    parts = ids.split(':')
    if len(parts) != 3 or (_hex(parts[0]), _hex(parts[1]), _hex(parts[2])) != (int(match.group(1), 16), vendor, product):
        return None
    return vendor, product


def _device(base, devroot, ids):
    dev = Device(base)
    dev.vendor, dev.product = ids
    for entry in _listdir(os.path.join(base, 'input')):
        folder = os.path.join(base, 'input', entry)
        name = _read(os.path.join(folder, 'name'))
        if name:
            dev.names.append(name)
        uniq = _read(os.path.join(folder, 'uniq'))
        if uniq:
            dev.uniqs.add(uniq)
        for node in _listdir(folder):
            if re.match(r'^event\d+$', node):
                dev.nodes[os.path.join(devroot, 'input', node)] = 'event'
                if is_motion(folder):
                    dev.motion.add(os.path.join(devroot, 'input', node))
            elif re.match(r'^(js|mouse)\d+$', node):
                dev.others.add(os.path.join(devroot, 'input', node))
    for line in _read(os.path.join(base, 'uevent')).splitlines():
        if line.startswith('HID_NAME=') and line[9:]:
            dev.names.append(line[9:])
    for node in _listdir(os.path.join(base, 'hidraw')):
        if re.match(r'^hidraw\d+$', node):
            dev.nodes[os.path.join(devroot, node)] = 'hidraw'
    for entry in _listdir(os.path.join(base, 'leds')):
        match = _LED_PREFIX.match(entry)
        brightness = os.path.join(base, 'leds', entry, 'brightness')
        try:
            maximum = int(_read(os.path.join(base, 'leds', entry, 'max_brightness')))
        except ValueError:
            continue
        if match and maximum > 0 and os.path.exists(brightness):
            dev.leds[match.group(1)] = (brightness, maximum)
    return dev


def scan(sources, sysroot='/sys', devroot='/dev'):
    """Every real HID controller here (hid_base) that a 'shaker' source matches, from sysfs (no device node is
    opened), each under its own HID directory. Found from its hidraw node or from an event node:
    /sys/class/hidraw/hidrawN/device and the directory two above /sys/class/input/eventN's input device."""
    if not sources:
        return []
    bases = set()
    for node in _listdir(os.path.join(sysroot, 'class', 'hidraw')):
        bases.add(os.path.realpath(os.path.join(sysroot, 'class', 'hidraw', node, 'device')))
    for node in _listdir(os.path.join(sysroot, 'class', 'input')):
        if node.startswith('event'):
            # .../<HID device>/input/inputN/eventM
            folder = os.path.dirname(os.path.realpath(os.path.join(sysroot, 'class', 'input', node)))
            if os.path.basename(os.path.dirname(folder)) == 'input':
                bases.add(os.path.dirname(os.path.dirname(folder)))
    found = []
    for base in sorted(bases):
        ids = hid_base(base, sysroot)
        if ids is None:
            continue
        dev = _device(base, devroot, ids)
        if dev.nodes and any(dev.matches(s) for s in sources):
            found.append(dev)
    return found


def device_of(node, sysroot='/sys', devroot='/dev'):
    """The real HID controller a device node (/dev/input/eventN, /dev/hidrawN) belongs to, from sysfs, or None."""
    name = os.path.basename(node)
    if re.match(r'^hidraw\d+$', name):
        base = os.path.realpath(os.path.join(sysroot, 'class', 'hidraw', name, 'device'))
    elif re.match(r'^event\d+$', name):
        base = os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(os.path.join(sysroot, 'class', 'input', name)))))
    else:
        return None
    ids = hid_base(base, sysroot)
    return _device(base, devroot, ids) if ids is not None else None


def lights_values(dev, on):
    """{brightness file: value} for the device's lights on or off; {} where its LEDs are no known layout (left alone)."""
    layout = next((l for l in LIGHTS_ON if all(k in dev.leds for k in l)), None)
    if layout is None:
        return {}
    return {path: (min(layout.get(name, 0), maximum) if on else 0) for name, (path, maximum) in dev.leds.items()}


def _open_checked(node, base, sysroot='/sys', read=False, both=False):
    """A write-only descriptor to the device node, checked after the open to be a character device that sysfs places
    under `base` (the controller's HID directory): the name was looked up a moment ago, and a node's name and number
    can pass to another device in between. `read`: read-only instead, and the descriptor must be an event node of a
    motion sensor (is_motion of the input device sysfs places it under). `both`: to read and write, for the relay's
    own descriptor to the raw node (it is never handed over)."""
    flags = (os.O_RDWR if both else os.O_RDONLY if read else os.O_WRONLY) | os.O_CLOEXEC | os.O_NOFOLLOW | os.O_NOCTTY
    if '/input/' in node or both:
        flags |= os.O_NONBLOCK          # (evdev: as python-evdev opens it; a hidraw write stays synchronous either way)
    fd = os.open(node, flags)
    try:
        info = os.fstat(fd)
        if not stat.S_ISCHR(info.st_mode):
            raise PermissionError("{} is not a device".format(node))
        where = os.path.realpath(os.path.join(sysroot, 'dev', 'char', '{}:{}'.format(os.major(info.st_rdev), os.minor(info.st_rdev))))
        if not _under(where, base) or where == base:
            raise PermissionError("{} is not that controller's node any more".format(node))
        if read and not (re.match(r'^event\d+$', os.path.basename(where)) and is_motion(os.path.dirname(where))):
            raise PermissionError("{} is not a motion sensor".format(node))
    except BaseException:
        os.close(fd)
        raise
    return fd


def nodes_hidden(dev):
    """Whether every device node of the controller (event, js, mouse, hidraw) is root's alone (mode 0600, as the hide
    rules leave them): nothing but the daemon can have one open, and no game sees the controller."""
    try:
        modes = [os.stat(node) for node in list(dev.nodes) + sorted(dev.others)]
    except OSError:
        return False
    return bool(dev.nodes) and all(info.st_uid == 0 and not info.st_mode & 0o077 for info in modes)


def can_rebind(sysroot='/sys'):
    """Whether this process may write the bind file a rebind needs (the unit's ReadWritePaths; the HID drivers'
    folder where hid-nintendo is not loaded yet), and the path looked at."""
    folder = os.path.join(sysroot, 'bus', 'hid', 'drivers')
    path = os.path.join(folder, HD_DRIVER, 'bind')
    if not os.path.exists(path):
        path = folder
    return os.access(path, os.W_OK), path


def rebind(base, sysroot='/sys', sleep=time.sleep):
    """Unbind and bind the HID driver of the one device `base` (a controller's HID directory), as a replug of it
    without the cable. Only a device hid-nintendo is bound to, written by the name sysfs has for it. Raises OSError
    where it cannot (a unit from before this that keeps all of /sys read-only: EROFS)."""
    name = os.path.basename(base)
    folder = os.path.realpath(os.path.join(sysroot, 'bus', 'hid', 'drivers', HD_DRIVER))
    if not _HID_DIR.match(name) or os.path.realpath(os.path.join(base, 'driver')) != folder \
            or os.path.realpath(os.path.join(folder, name)) != base:
        raise PermissionError("{} is not a device of the {} driver".format(name, HD_DRIVER))
    for step in ('unbind', 'bind'):
        fd = os.open(os.path.join(folder, step), os.O_WRONLY | os.O_CLOEXEC | os.O_NOFOLLOW)
        try:
            os.write(fd, name.encode('ascii'))
        finally:
            os.close(fd)
        if step == 'unbind':
            sleep(REBIND_PAUSE)


class HdRelay:
    """The Switch Pro's raw node, kept by the daemon: datagrams from the shaker's end of a socket pair, each checked
    (hd_packet_ok) and written to the node by this thread, the newest one only (a hidraw write is synchronous: one
    that is late is replaced, as the shaker's own writer does) and never sooner than HD_GAP after the one before.
    Ends when the shaker closes its end (silence is written then) or the node fails; closing this end is how the
    shaker learns of the latter. `watch`: the node's input reports are read as well (the descriptor is opened both
    ways), and none for HANG_S ends the relay with `on_hang(relay)` called: the controller hangs."""

    def __init__(self, fd, node, writer=os.write, conn=None, watch=False, on_hang=None, base=None, clock=time.monotonic,
                 reader=os.read):
        self.fd, self.node, self._writer, self.conn = fd, node, writer, conn
        self.watch, self.on_hang, self.base, self._clock, self._reader = watch, on_hang, base, clock, reader
        self.ours, self.theirs = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        self.sent = self.refused = self.late = self.reports = 0
        self.done = self.hung = False
        self._thread = threading.Thread(target=self._run, name='shaker-hd-relay', daemon=True)

    def start(self):
        """Call once the other end has been sent: it is closed here."""
        self.theirs.close()
        self._thread.start()

    def _take(self):
        """The newest datagram waiting (what queued up behind a slow write or the gap: only it matters); b'' once the
        shaker's end is closed, None where nothing waits."""
        data = None
        while True:
            try:
                newer = self.ours.recv(256, socket.MSG_DONTWAIT)
            except (BlockingIOError, InterruptedError):
                return data
            if not newer:
                return b''
            self.late += data is not None
            data = newer

    def _reports(self):
        """Read what the controller sent; whether the node still answers."""
        while True:
            try:
                data = self._reader(self.fd, 256)
            except (BlockingIOError, InterruptedError):
                return True
            if not data:
                return False
            self.reports += 1

    def _run(self):
        clock, closed = self._clock, False
        self.started = heard = clock()
        wrote, pending = -1e9, None

        def dead():
            """A write that failed: with no input report for HANG_S either, the controller hangs (its OUT side first)."""
            self.hung = self.watch and clock() - heard >= HANG_S
        try:
            while True:
                now = clock()
                if self.watch and now - heard >= HANG_S:
                    self.hung = True
                    break
                if pending is not None and now - wrote >= HD_GAP:
                    try:
                        if self._writer(self.fd, pending) != len(pending):
                            raise OSError("short write")
                    except OSError:
                        # (a synchronous write to a controller that stopped answering can itself take seconds)
                        dead()
                        break
                    self.sent, wrote, pending = self.sent + 1, clock(), None
                    continue
                wait = HANG_S - (now - heard) if self.watch else None
                if pending is not None:
                    wait = wrote + HD_GAP - now if wait is None else min(wait, wrote + HD_GAP - now)
                ready, _, _ = select.select([self.ours] + ([self.fd] if self.watch else []), [], [],
                                            None if wait is None else max(wait, 0.0))
                if self.fd in ready:
                    seen = self.reports
                    if not self._reports():
                        break
                    if self.reports != seen:
                        heard = clock()
                if self.ours in ready:
                    data = self._take()
                    if data == b'':
                        closed = True
                        break
                    if data is not None and not hd_packet_ok(data):
                        self.refused += 1
                    elif data is not None:
                        self.late += pending is not None
                        pending = data
        except (OSError, ValueError):
            pass
        finally:
            if closed and self.sent:                    # the shaker went without its silence (killed): the daemon's
                try:
                    for _ in range(2):
                        time.sleep(min(max(wrote + HD_GAP - clock(), 0.0), HD_GAP))      # (the gap, for these too)
                        self._writer(self.fd, HD_SILENCE)
                        wrote = clock()
                except OSError:
                    pass
            # (how it went, for the journal: a relay that wrote nothing, or was sent nothing, is seen here)
            logging.info("seat shaker: the relay to %s ended after %.0f s: %d packets written, %d replaced by a newer one, "
                         "%d refused, %d input reports read%s", self.node, clock() - self.started, self.sent, self.late,
                         self.refused, self.reports, ", the controller hung" if self.hung else "")
            for close in (self.ours.close, lambda: os.close(self.fd)):
                try:
                    close()
                except OSError:
                    pass
            self.done = True                            # (after the closes: whoever sees it done finds the shaker's end already refusing writes; set before them it raced the journal line above)
            if self.hung and self.on_hang is not None:
                try:
                    self.on_hang(self)
                except Exception:
                    logging.exception("seat shaker: recovering %s", self.node)

    def stop(self):
        try:
            self.ours.shutdown(socket.SHUT_RDWR)        # (wakes the thread; it closes the rest)
        except OSError:
            pass
        if self._thread.is_alive() and threading.current_thread() is not self._thread:
            self._thread.join(1.0)


def _peer_uid(conn):
    data = conn.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, struct.calcsize('3i'))
    return struct.unpack('3i', data)[1]


class ShakerBroker:
    """The socket and its thread. `sources`: a callable returning the 'shaker' sources (SourceSpec) in force.
    `uids`: who may connect; `owner`: the uid the socket file is given to (None: root's). The rest are the tests'
    seams: fake sysfs and /dev trees, the opener and the peer's uid."""

    def __init__(self, sources, path=SOCKET, uids=(0,), owner=None, sysroot='/sys', devroot='/dev', on_change=None,
                 opener=_open_checked, peer_uid=_peer_uid, hidden=nodes_hidden, rebinder=rebind, clock=time.monotonic):
        self.sources = sources if callable(sources) else (lambda: sources)
        self.path = path
        self.uids = set(uids)
        self.owner = owner
        self.sysroot, self.devroot = sysroot, devroot
        self.on_change = on_change
        self._opener, self._peer_uid = opener, peer_uid
        self._hidden, self._rebinder, self._clock = hidden, rebinder, clock
        self._rebound = {}              # HID directory -> when it was last rebound
        self._hang_said = {}            # HID directory -> when its hang was last logged
        self._rebinds = {}              # HID directory -> rebinds in a row (a replugged controller is another directory)
        self._said = set()              # what was logged once
        self._recovering = threading.Lock()
        self.rebinds = 0
        self._listener = None
        self._wake_r, self._wake_w = socket.socketpair()
        self._clients = set()
        self._known = []                # the last look (sweep): what requests are answered from
        self._relays = []
        self._sweeps = []               # monotonic times of the looks still to come
        self._lock = threading.Lock()
        self._stop = False
        self._thread = None

    # -- the daemon's calls --

    def start(self):
        try:
            os.unlink(self.path)
        except OSError:
            pass
        listener = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET | socket.SOCK_CLOEXEC)
        old = os.umask(0o177)           # (0600 from the bind on: never open to others, even for a moment)
        try:
            listener.bind(self.path)
        finally:
            os.umask(old)
        os.chmod(self.path, 0o600)
        if self.owner is not None:
            os.chown(self.path, self.owner, -1)
        listener.listen(MAX_CLIENTS)
        listener.setblocking(False)
        self._listener = listener
        self.sweep()
        ok, where = can_rebind(self.sysroot)
        logging.info("seat shaker: a hung Switch Pro %s be rebound (%s is %s)", "can" if ok else "CANNOT", where,
                     "writable" if ok else "not writable: install the proxy service again")
        self._thread = threading.Thread(target=self._run, name='shaker-broker', daemon=True)
        self._thread.start()

    def stop(self):
        self._stop = True
        self._poke()
        if self._thread is not None:
            self._thread.join(2.0)
        for conn in list(self._clients):
            self._drop(conn)
        for relay in self._relays:
            relay.stop()
        self._relays = []
        if self._listener is not None:
            self._listener.close()
            try:
                os.unlink(self.path)
            except OSError:
                pass

    def poke(self):
        """A device came or went (the manager's udev monitor): look again shortly, and once more later."""
        now = time.monotonic()
        with self._lock:
            self._sweeps = [now + delay for delay in SWEEPS]
        self._poke()

    def status(self):
        with self._lock:
            return {'socket': self.path, 'rebind': can_rebind(self.sysroot)[0],
                    'devices': [{'name': dev.name, 'id': '{:04x}:{:04x}'.format(dev.vendor, dev.product),
                                 'nodes': sorted(dev.nodes)}
                                for dev in self._known]}

    # -- inside --

    def _poke(self):
        try:
            self._wake_w.send(b'x', socket.MSG_DONTWAIT)
        except OSError:
            pass

    def sweep(self):
        """Look at what is here and keep it. Returns the devices."""
        devices = scan(self.sources(), self.sysroot, self.devroot)
        with self._lock:
            before = [(dev.base, sorted(dev.nodes)) for dev in self._known]
            self._known = devices
        if before != [(dev.base, sorted(dev.nodes)) for dev in devices] and self.on_change is not None:
            self.on_change()
        return devices

    def _run(self):
        next_sweep = time.monotonic() + SWEEP_EVERY
        while not self._stop:
            now = time.monotonic()
            with self._lock:
                due = [t for t in self._sweeps if t <= now]
                self._sweeps = [t for t in self._sweeps if t > now]
                pending = min(self._sweeps + [next_sweep])
            if due or now >= next_sweep:
                self.sweep()
                next_sweep = now + SWEEP_EVERY
                continue
            try:
                ready, _, _ = select.select([self._listener, self._wake_r] + list(self._clients), [], [],
                                            max(0.0, pending - now))
            except (OSError, ValueError):
                ready = []
            for conn in ready:
                if conn is self._wake_r:
                    try:
                        conn.recv(64, socket.MSG_DONTWAIT)
                    except OSError:
                        pass
                elif conn is self._listener:
                    self._accept()
                elif conn in self._clients:
                    self._serve(conn)

    def _once(self, key, text, *args):
        if key not in self._said:
            self._said.add(key)
            logging.warning(text, *args)

    def recover(self, relay):
        """A played Switch controller that sends nothing (HdRelay, its thread): rebind its driver where that is safe
        (the module's text). Returns whether it was rebound."""
        now = self._clock()
        # (said once per REBIND_EVERY and controller: the shaker opens a controller that stays silent again and again)
        said = now - self._hang_said.get(relay.base, -1e9) < REBIND_EVERY
        self._hang_said[relay.base] = now if not said else self._hang_said[relay.base]
        logging.log(logging.DEBUG if said else logging.WARNING,
                    "seat shaker: %s sent no input report for %.1f s (the relay: %.0f s open, %d packets written, "
                    "%d replaced by a newer one, %d reports read): the controller hangs",
                    relay.node, HANG_S, now - getattr(relay, 'started', now), relay.sent, relay.late, relay.reports)
        with self._recovering:
            dev = device_of(relay.node, self.sysroot, self.devroot)
            if dev is None or dev.base != relay.base or (dev.vendor, dev.product) != HD_ID \
                    or not any(dev.matches(s) for s in self.sources()):
                return False                            # gone, or another device under that name by now
            if not any(kind == 'event' for kind in dev.nodes.values()):
                return False                            # the driver is still setting it up: silent, not hung
            now = self._clock()
            if now - self._rebound.get(dev.base, -1e9) < REBIND_EVERY:
                self._once(('often', dev.base), "seat shaker: %s hangs again within %.0f s of its rebind: left alone",
                           dev.name, REBIND_EVERY)
                return False
            if now - getattr(relay, 'started', now) >= REBIND_HEALTHY and relay.reports:
                self._rebinds.pop(dev.base, None)       # it played for a long while since: not the same trouble
            if self._rebinds.get(dev.base, 0) >= REBIND_MAX:
                self._once(('given up', dev.base), "seat shaker: %s still hangs after %d rebinds: left alone until it is "
                           "unplugged and plugged in again", dev.name, REBIND_MAX)
                return False
            if not self._hidden(dev):
                self._once(('visible', dev.base), "seat shaker: %s is not hidden (a node of it is open to others): "
                           "not rebound, a game could be reading it. Unplug it and plug it in again", dev.name)
                return False
            self._rebound[dev.base] = now
            try:
                self._rebinder(dev.base, self.sysroot)
            except OSError as e:
                self._once(('rebind', e.errno), "seat shaker: %s could not be rebound (%s). The proxy service "
                           "installed is from before this: install it again from the app; until then unplug the "
                           "controller and plug it in again", dev.name, e.strerror or e)
                return False
            self.rebinds += 1
            self._rebinds[dev.base] = self._rebinds.get(dev.base, 0) + 1
            logging.warning("seat shaker: %s rebound to its driver", dev.name)
        self.poke()
        timer = threading.Timer(REBIND_CHECK, self.check_hidden, (dev.base,))
        timer.daemon = True
        timer.start()
        return True

    def check_hidden(self, base):
        """After a rebind: the controller's new nodes must be root-only again. Returns whether they are."""
        dev = next((d for d in self.sweep() if d.base == base), None)
        if dev is None:
            logging.warning("seat shaker: the rebound controller did not come back (%s)", os.path.basename(base))
            return False
        if not self._hidden(dev):
            logging.error("seat shaker: %s came back from its rebind with a node open to others (%s): the hide rules "
                          "did not match it", dev.name, ', '.join(sorted(dev.nodes)))
            return False
        logging.info("seat shaker: %s is back and hidden (%s)", dev.name, ', '.join(sorted(dev.nodes)))
        return True

    def _accept(self):
        try:
            conn, _ = self._listener.accept()
        except OSError:
            return
        try:
            uid = self._peer_uid(conn)
        except OSError:
            uid = None
        if uid not in self.uids or len(self._clients) >= MAX_CLIENTS:
            logging.warning("seat shaker: connection refused (uid %s)", uid)
            conn.close()
            return
        conn.settimeout(SEND_TIMEOUT)
        self._clients.add(conn)

    def _drop(self, conn):
        self._clients.discard(conn)
        try:
            conn.close()
        except OSError:
            pass
        for relay in [r for r in self._relays if r.conn is conn]:      # its relays go with it
            relay.stop()
        self._relays = [r for r in self._relays if not r.done]

    def _serve(self, conn):
        try:
            data = conn.recv(MAX_MESSAGE, socket.MSG_DONTWAIT)
        except (BlockingIOError, InterruptedError):
            return
        except OSError:
            data = b''
        if not data:
            self._drop(conn)
            return
        fd = relay = None
        try:
            request = json.loads(data.decode('utf-8'))
            if not isinstance(request, dict):
                raise ValueError("not an object")
            answer, fd = self._answer(conn, request)
        except (ValueError, UnicodeDecodeError) as e:
            answer = {'ok': False, 'error': "bad request: {}".format(e)}
        if isinstance(fd, HdRelay):
            relay, fd = fd, None
        try:
            payload = json.dumps(answer).encode('utf-8')
            handed = relay.theirs.fileno() if relay is not None else fd
            if handed is not None:
                conn.sendmsg([payload], [(socket.SOL_SOCKET, socket.SCM_RIGHTS, struct.pack('i', handed))])
            else:
                conn.send(payload)
        except OSError:
            self._drop(conn)
        finally:
            if fd is not None:
                os.close(fd)
            if relay is not None:
                relay.start()               # (its thread ends at once where the other end never arrived)

    def _find(self, node):
        """The controller a node belongs to, from the kept list; a node that is not in it gets one fresh look (a
        controller plugged in a moment ago)."""
        if not isinstance(node, str):
            return None
        for fresh in (False, True):
            if fresh:
                self.sweep()
            with self._lock:
                dev = next((dev for dev in self._known if node in dev.nodes), None)
            if dev is not None:
                return dev
        return None

    def _answer(self, conn, request):
        answer, fd = self._do(conn, request)
        if 'id' in request and isinstance(request['id'], (int, str)):
            answer['id'] = request['id']
        return answer, fd

    def _do(self, conn, request):
        op = request.get('op')
        if op == 'list':
            with self._lock:
                return {'ok': True, 'nodes': sorted(n for dev in self._known for n in dev.nodes),
                        'read': sorted(n for dev in self._known for n in dev.motion)}, None
        if op != 'open':
            return {'ok': False, 'error': "unknown request"}, None
        mode = request.get('mode', 'write')
        if mode not in ('write', 'read'):
            return {'ok': False, 'error': "unknown mode"}, None
        dev = self._find(request.get('node'))
        if dev is None:
            return {'ok': False, 'error': "not a seat-shaker device"}, None
        node = request['node']
        if mode == 'read':
            if node not in dev.motion:
                return {'ok': False, 'error': "only a motion sensor is read"}, None
            try:
                fd = self._opener(node, dev.base, self.sysroot, read=True)
            except OSError as e:
                return {'ok': False, 'error': "cannot open: {}".format(e.strerror or e)}, None
            logging.info("seat shaker: %s (motion sensor) handed over to read", node)
            return {'ok': True, 'mode': 'read'}, fd
        raw = dev.nodes[node] == 'hidraw'
        if raw and (dev.vendor, dev.product) != HD_ID:
            return {'ok': False, 'error': "a raw HID node is not handed over"}, None
        if raw and not os.path.basename(dev.base).startswith('0003:'):
            # (over Bluetooth the driver's own gap is 60 ms and a rebind is no replug: the shaker plays FF_RUMBLE there)
            self._once(('bus', dev.base), "seat shaker: %s is not on USB: its HD rumble is not relayed", dev.name)
            return {'ok': False, 'error': "HD rumble is relayed over USB only"}, None
        if raw:
            for old in [r for r in self._relays if r.conn is conn and r.node == node]:
                old.stop()                  # one relay per node and connection: a new one replaces it
            self._relays = [r for r in self._relays if not r.done]
            if len(self._relays) >= MAX_RELAYS:
                return {'ok': False, 'error': "too many relays"}, None
        try:
            fd = self._opener(node, dev.base, self.sysroot, both=True) if raw else self._opener(node, dev.base, self.sysroot)
        except OSError as e:
            return {'ok': False, 'error': "cannot open: {}".format(e.strerror or e)}, None
        if not raw:
            logging.info("seat shaker: %s handed to the shaker process", node)
            return {'ok': True}, fd
        # (the reports are read from a real node; a test's stand-in file has none)
        relay = HdRelay(fd, node, conn=conn, watch=stat.S_ISCHR(os.fstat(fd).st_mode), on_hang=self.recover,
                        base=dev.base, clock=self._clock)
        self._relays.append(relay)
        logging.info("seat shaker: HD rumble relayed to %s", node)
        return {'ok': True, 'relay': True}, relay
