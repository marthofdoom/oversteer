"""The daemon's side of the hidden seat-shaker controllers.

A controller strapped to the chair as an actuator is hidden from everything: its event, js, mouse and hidraw nodes
are root-only (manager.hide_rules, a spec of kind 'shaker'), so no game, Steam, SDL or Wine can open it. The seat
shaker runs as the user, so the daemon (root) stands between it and the device, on a unix socket.

The channel, SOCKET (SOCK_SEQPACKET, one JSON object per message; an "id" in a request comes back in its answer):

    {"op": "list"}                               -> {"ok": true, "nodes": ["/dev/hidraw22", "/dev/input/event264", ...]}
    {"op": "open", "node": "/dev/input/event264"} -> {"ok": true} with a descriptor, or {"ok": false, "error": "..."}
    {"op": "lights", "node": N, "on": true}      -> {"ok": true, "leds": 5}

What "open" gives:
- An event node: the node itself, opened write-only, handed over (SCM_RIGHTS). The shaker uploads and plays its
  FF_RUMBLE effects through it with no relay. Write-only stops read(), not ioctls: the holder can also grab the
  node, write events to it and query the state of that controller's own buttons and axes (EVIOCGKEY and the like).
  That is all an evdev node has, and the controller is the shaker's alone.
- The Switch Pro's raw HID node: never the node. hidraw's ioctls ignore the open mode, so any descriptor to it can
  read and write feature reports (HIDIOCGFEATURE/HIDIOCSFEATURE) and send any output report (on a DualShock 4 that
  is the paired host's address and link key; on the Switch, its flash). The daemon keeps the node and hands over
  one end of a socket pair instead: each datagram written to it is checked to be one HD rumble report
  (hd_packet_ok: report 0x10, 49 bytes, nothing after the two actuators' eight bytes) and written to the node by a
  thread of that relay, the newest one only. About 0.1 ms on top of a 12.5 ms packet period. When the node fails
  the daemon closes its end, so the shaker's next write fails as a write to an unplugged controller would.
- Any other raw HID node: refused.

What limits it:
- Who: the socket is mode 0600 and owned by the user who installed the service (calibration.UID_FILE); each
  connection's SO_PEERCRED uid is checked against root and that user as well. Another user gets nothing.
- What: only a real HID controller (USB, or Bluetooth where the kernel's own driver makes the device) matching a
  source of an enabled 'shaker' spec, found by the daemon in sysfs. Nothing under /sys/devices/virtual is ever a
  controller here: a uinput or uhid device can carry any vendor, product and name, and a user program may create
  one. The client's "node" is only looked up in the daemon's list; the path opened is the daemon's own, without
  following a link, and after the open the descriptor must be a character device that sysfs (/sys/dev/char/M:m)
  places under that controller's own HID directory, so a node number reused by another device is refused.
- Lights are never handed over: the daemon writes the LED class files itself, for a device of that list only,
  and only the known layouts (LIGHTS_ON).

What it is not: a wall against a program of the same user that sets out to speak this protocol. Such a program
could also ptrace the app. The devices are hidden from everything that looks for controllers (/dev/input,
/dev/hidraw, udev, the desktop's libinput), which is what a game, Steam, SDL and Wine do.

Lights: a controller's lights are off unless a connected client asked for them. They are put out when the daemon
first sees the controller (start, hot-plug: the driver lights them at probe), when the client says so, when the
client's connection ends (exit, crash) and when the daemon stops.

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
_LED_PREFIX = re.compile(r'^(?:input\d+|[0-9A-Fa-f]{4}:[0-9A-Fa-f]{4}:[0-9A-Fa-f]{4}\.[0-9A-Fa-f]+):(.*)$')
# A HID device's directory name: bus (USB 0003, Bluetooth 0005), vendor, product, instance
_HID_DIR = re.compile(r'^(0003|0005):([0-9A-F]{4}):([0-9A-F]{4})\.[0-9A-F]{4,}$')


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
        self.leds = {}              # LED name after the prefix -> (brightness file, max_brightness)

    @property
    def name(self):
        return self.names[0] if self.names else os.path.basename(self.base)

    def matches(self, source):
        """A 'shaker' spec's source: vendor and product, its name pattern against any of the device's names, and
        its uniq where it has one (that controller and no other of the model)."""
        if source.vendor != self.vendor or source.product != self.product:
            return False
        if getattr(source, 'uniq', None) is not None and source.uniq not in self.uniqs:
            return False
        if source.name is None:
            return True
        try:
            return any(re.search(source.name, name) for name in self.names)
        except re.error:
            return False


def hid_base(base, sysroot='/sys'):
    """(vendor, product) where `base` is a real HID controller's directory, else None: named as the kernel names a
    USB or Bluetooth HID device, saying the same in its uevent, and not under /sys/devices/virtual (uinput, uhid:
    devices any program with access to those can make, with any identity)."""
    match = _HID_DIR.match(os.path.basename(base))
    if not match or _under(base, os.path.realpath(os.path.join(sysroot, 'devices', 'virtual'))):
        return None
    if not _under(base, os.path.realpath(os.path.join(sysroot, 'devices'))):
        return None
    vendor, product = int(match.group(2), 16), int(match.group(3), 16)
    ids = ''
    for line in _read(os.path.join(base, 'uevent')).splitlines():
        if line.startswith('HID_ID='):
            ids = line[7:]
    parts = ids.split(':')
    if len(parts) != 3 or (_hex(parts[1]), _hex(parts[2])) != (vendor, product):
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


def lights_values(dev, on):
    """{brightness file: value} for the device's lights on or off; {} where its LEDs are no known layout (left alone)."""
    layout = next((l for l in LIGHTS_ON if all(k in dev.leds for k in l)), None)
    if layout is None:
        return {}
    return {path: (min(layout.get(name, 0), maximum) if on else 0) for name, (path, maximum) in dev.leds.items()}


def write_lights(dev, on):
    """The number of LED files written. OSError where one refuses (the controller gone, /sys read-only)."""
    values = lights_values(dev, on)
    for path, value in values.items():
        with open(path, 'w') as f:
            f.write(str(value))
    return len(values)


def _open_checked(node, base, sysroot='/sys'):
    """A write-only descriptor to the device node, checked after the open to be a character device that sysfs places
    under `base` (the controller's HID directory): the name was looked up a moment ago, and a node's name and number
    can pass to another device in between."""
    flags = os.O_WRONLY | os.O_CLOEXEC | os.O_NOFOLLOW | os.O_NOCTTY
    if '/input/' in node:
        flags |= os.O_NONBLOCK          # (evdev: as python-evdev opens it; a hidraw write stays synchronous)
    fd = os.open(node, flags)
    try:
        info = os.fstat(fd)
        if not stat.S_ISCHR(info.st_mode):
            raise PermissionError("{} is not a device".format(node))
        where = os.path.realpath(os.path.join(sysroot, 'dev', 'char', '{}:{}'.format(os.major(info.st_rdev), os.minor(info.st_rdev))))
        if not _under(where, base) or where == base:
            raise PermissionError("{} is not that controller's node any more".format(node))
    except BaseException:
        os.close(fd)
        raise
    return fd


class HdRelay:
    """The Switch Pro's raw node, kept by the daemon: datagrams from the shaker's end of a socket pair, each checked
    (hd_packet_ok) and written to the node by this thread, the newest one only (a hidraw write is synchronous: one
    that is late is replaced, as the shaker's own writer does). Ends when the shaker closes its end or the node fails;
    closing this end is how the shaker learns of the latter."""

    def __init__(self, fd, node, writer=os.write):
        self.fd, self.node, self._writer = fd, node, writer
        self.ours, self.theirs = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        self.sent = self.refused = 0
        self.done = False
        self._thread = threading.Thread(target=self._run, name='shaker-hd-relay', daemon=True)

    def start(self):
        """Call once the other end has been sent: it is closed here."""
        self.theirs.close()
        self._thread.start()

    def _run(self):
        try:
            while True:
                data = self.ours.recv(256)
                if not data:
                    break
                while True:                         # (what queued up behind a slow write: only the newest matters)
                    try:
                        newer = self.ours.recv(256, socket.MSG_DONTWAIT)
                    except (BlockingIOError, InterruptedError):
                        break
                    if not newer:
                        break
                    data = newer
                if not hd_packet_ok(data):
                    self.refused += 1
                    continue
                if self._writer(self.fd, data) != len(data):
                    break
                self.sent += 1
        except OSError:
            pass
        finally:
            self.done = True
            for close in (self.ours.close, lambda: os.close(self.fd)):
                try:
                    close()
                except OSError:
                    pass

    def stop(self):
        try:
            self.ours.shutdown(socket.SHUT_RDWR)        # (wakes the thread; it closes the rest)
        except OSError:
            pass
        if self._thread.is_alive():
            self._thread.join(1.0)


def _peer_uid(conn):
    data = conn.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, struct.calcsize('3i'))
    return struct.unpack('3i', data)[1]


class ShakerBroker:
    """The socket and its thread. `sources`: a callable returning the 'shaker' sources (SourceSpec) in force.
    `uids`: who may connect; `owner`: the uid the socket file is given to (None: root's). The rest are the tests'
    seams: fake sysfs and /dev trees, the opener and the peer's uid."""

    def __init__(self, sources, path=SOCKET, uids=(0,), owner=None, sysroot='/sys', devroot='/dev', on_change=None,
                 opener=_open_checked, peer_uid=_peer_uid):
        self.sources = sources if callable(sources) else (lambda: sources)
        self.path = path
        self.uids = set(uids)
        self.owner = owner
        self.sysroot, self.devroot = sysroot, devroot
        self.on_change = on_change
        self._opener, self._peer_uid = opener, peer_uid
        self._listener = None
        self._wake_r, self._wake_w = socket.socketpair()
        self._clients = {}              # connection -> the device directories it has lit
        self._seen = {}                 # device directory -> whether its lights are on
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
        self._thread = threading.Thread(target=self._run, name='shaker-broker', daemon=True)
        self._thread.start()

    def stop(self):
        self._stop = True
        self._poke()
        if self._thread is not None:
            self._thread.join(2.0)
        for conn in list(self._clients):
            self._drop(conn, lights=False)
        for relay in self._relays:
            relay.stop()
        self._relays = []
        for dev in self.sweep():            # the daemon goes: every light off
            self._lights(dev, False)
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
            return {'socket': self.path,
                    'devices': [{'name': dev.name, 'id': '{:04x}:{:04x}'.format(dev.vendor, dev.product),
                                 'nodes': sorted(dev.nodes), 'lit': bool(self._seen.get(dev.base))}
                                for dev in self._known]}

    # -- inside --

    def _poke(self):
        try:
            self._wake_w.send(b'x', socket.MSG_DONTWAIT)
        except OSError:
            pass

    def sweep(self):
        """Look at what is here: a controller seen for the first time gets its lights put out (nobody plays on it
        yet); one that left is forgotten. Returns the devices."""
        devices = scan(self.sources(), self.sysroot, self.devroot)
        with self._lock:
            before = [(dev.base, sorted(dev.nodes)) for dev in self._known]
            self._known = devices
            gone = [base for base in self._seen if base not in {dev.base for dev in devices}]
            for base in gone:
                del self._seen[base]
            new = [dev for dev in devices if dev.base not in self._seen]
        for dev in new:
            self._lights(dev, False)
        if before != [(dev.base, sorted(dev.nodes)) for dev in devices] and self.on_change is not None:
            self.on_change()
        return devices

    def _lights(self, dev, on):
        try:
            count = write_lights(dev, on)
        except OSError as e:
            logging.warning("seat shaker: the lights of %s: %s", dev.name, e)
            count = 0
        with self._lock:
            changed = self._seen.get(dev.base) != bool(on)
            self._seen[dev.base] = bool(on)
        if changed and self.on_change is not None:
            self.on_change()
        return count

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
        self._clients[conn] = set()

    def _drop(self, conn, lights=True):
        lit = self._clients.pop(conn, set())
        try:
            conn.close()
        except OSError:
            pass
        if not lights:
            return
        others = set().union(*self._clients.values()) if self._clients else set()
        with self._lock:
            known = list(self._known)
        for dev in known:
            if dev.base in lit and dev.base not in others:
                self._lights(dev, False)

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
                return {'ok': True, 'nodes': sorted(n for dev in self._known for n in dev.nodes)}, None
        if op not in ('open', 'lights'):
            return {'ok': False, 'error': "unknown request"}, None
        dev = self._find(request.get('node'))
        if dev is None:
            return {'ok': False, 'error': "not a seat-shaker device"}, None
        if op == 'open':
            node = request['node']
            raw = dev.nodes[node] == 'hidraw'
            if raw and (dev.vendor, dev.product) != HD_ID:
                return {'ok': False, 'error': "a raw HID node is not handed over"}, None
            try:
                fd = self._opener(node, dev.base, self.sysroot)
            except OSError as e:
                return {'ok': False, 'error': "cannot open: {}".format(e.strerror or e)}, None
            if not raw:
                logging.info("seat shaker: %s handed to the shaker process", node)
                return {'ok': True}, fd
            self._relays = [r for r in self._relays if not r.done]
            relay = HdRelay(fd, node)
            self._relays.append(relay)
            logging.info("seat shaker: HD rumble relayed to %s", node)
            return {'ok': True, 'relay': True}, relay
        on = request.get('on') is True
        if on:
            self._clients[conn].add(dev.base)
        else:
            self._clients[conn].discard(dev.base)
            if any(dev.base in lit for lit in self._clients.values()):
                return {'ok': True, 'leds': 0}, None          # (another client still plays on it)
        return {'ok': True, 'leds': self._lights(dev, on)}, None
