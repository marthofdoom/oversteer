"""The daemon's side of the hidden seat-shaker controllers.

A controller strapped to the chair as an actuator is hidden from everything: its event, js, mouse and hidraw nodes
are root-only (manager.hide_rules, a spec of kind 'shaker'), so no game, Steam, SDL or Wine can open it. The seat
shaker runs as the user, so the daemon (root) opens the node for it and hands the open descriptor over a unix
socket (SCM_RIGHTS). Nothing is relayed: the shaker process writes to the device itself, as before.

The channel, SOCKET (SOCK_SEQPACKET, one JSON object per message, every request answered once):

    {"op": "list"}                               -> {"ok": true, "nodes": ["/dev/hidraw22", "/dev/input/event264", ...]}
    {"op": "open", "node": "/dev/hidraw22"}      -> {"ok": true} with the descriptor, or {"ok": false, "error": "..."}
    {"op": "lights", "node": N, "on": true}      -> {"ok": true, "leds": 5}

What limits it:
- Who: the socket is mode 0600 and owned by the user who installed the service (calibration.UID_FILE); each
  connection's SO_PEERCRED uid is checked against root and that user as well. Another user gets nothing.
- What: only the nodes of a device matching a source of an enabled 'shaker' spec, found by the daemon in sysfs.
  The client's "node" is only looked up in that list; the path opened is the daemon's own, without following a
  link, and it must be the character device sysfs says that node is (its major:minor).
- How: write-only (O_WRONLY). A hidraw descriptor can send output reports and read nothing; an evdev descriptor
  can upload and play force-feedback effects, grab the node and write events to it, and read nothing.
- Lights are never handed over: the daemon writes the LED class files itself, for a device of that list only,
  and only the known layouts (LIGHTS_ON).

What it is not: a wall against a program of the same user that sets out to speak this protocol. Such a program
could also ptrace the app. The devices are hidden from everything that looks for controllers (/dev/input,
/dev/hidraw, udev, the desktop's libinput), which is what a game, Steam, SDL and Wine do.

Lights: a controller's lights are off unless a connected client asked for them. They are put out when the daemon
first sees the controller (start, hot-plug: the driver lights them at probe), when the client says so, when the
client's connection ends (exit, crash) and when the daemon stops.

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
# What "on" is, per layout (the LED's name after the device prefix -> brightness); every other LED of it is 0.
# hid-playstation's light bar ("input12:red", ":green", ":blue", ":global"): the blue it starts with.
# hid-nintendo's player LEDs ("0003:057E:2009.0005:green:player-1" .. ":blue:player-5"): player 1.
LIGHTS_ON = ({'red': 0, 'green': 0, 'blue': 64, 'global': 1}, {'green:player-1': 1})
_LED_PREFIX = re.compile(r'^(?:input\d+|[0-9A-Fa-f]{4}:[0-9A-Fa-f]{4}:[0-9A-Fa-f]{4}\.[0-9A-Fa-f]+):(.*)$')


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


class Device:
    """One controller: the directory its input devices, hidraw node and LEDs hang from (the HID device; the USB
    interface for a pad without one), and what was found there."""

    def __init__(self, base):
        self.base = base
        self.vendor = self.product = None
        self.names = []
        self.nodes = {}             # device node path -> its sysfs 'dev' (major:minor)
        self.leds = {}              # LED name after the prefix -> (brightness file, max_brightness)

    @property
    def name(self):
        return self.names[0] if self.names else os.path.basename(self.base)

    def matches(self, source):
        """A 'shaker' spec's source: vendor and product, and its name pattern against any of the device's names."""
        if source.vendor != self.vendor or source.product != self.product:
            return False
        if source.name is None:
            return True
        try:
            return any(re.search(source.name, name) for name in self.names)
        except re.error:
            return False


def _device(base, devroot):
    dev = Device(base)
    info = {}
    for line in _read(os.path.join(base, 'uevent')).splitlines():
        key, _, value = line.partition('=')
        info[key] = value
    ids = info.get('HID_ID', '').split(':')
    if len(ids) == 3:
        dev.vendor, dev.product = _hex(ids[1]), _hex(ids[2])
    for entry in _listdir(os.path.join(base, 'input')):
        folder = os.path.join(base, 'input', entry)
        name = _read(os.path.join(folder, 'name'))
        if name:
            dev.names.append(name)
        if dev.vendor is None:
            dev.vendor, dev.product = _hex(_read(os.path.join(folder, 'id', 'vendor'))), _hex(_read(os.path.join(folder, 'id', 'product')))
        for node in _listdir(folder):
            if re.match(r'^event\d+$', node):
                dev.nodes[os.path.join(devroot, 'input', node)] = _read(os.path.join(folder, node, 'dev'))
    if info.get('HID_NAME'):
        dev.names.append(info['HID_NAME'])
    for node in _listdir(os.path.join(base, 'hidraw')):
        if re.match(r'^hidraw\d+$', node):
            dev.nodes[os.path.join(devroot, node)] = _read(os.path.join(base, 'hidraw', node, 'dev'))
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
    """Every controller here that a 'shaker' source matches, from sysfs (no device node is opened). A controller is
    found from its hidraw node or from an event node: /sys/class/hidraw/hidrawN/device and the directory above
    /sys/class/input/eventN's input device are the same HID device where there is one."""
    if not sources:
        return []
    bases = set()
    for node in _listdir(os.path.join(sysroot, 'class', 'hidraw')):
        bases.add(os.path.realpath(os.path.join(sysroot, 'class', 'hidraw', node, 'device')))
    for node in _listdir(os.path.join(sysroot, 'class', 'input')):
        if node.startswith('event'):
            # .../<base>/input/inputN/eventM
            folder = os.path.dirname(os.path.realpath(os.path.join(sysroot, 'class', 'input', node)))
            if os.path.basename(os.path.dirname(folder)) == 'input':
                bases.add(os.path.dirname(os.path.dirname(folder)))
    found = []
    for base in sorted(bases):
        dev = _device(base, devroot)
        if dev.vendor is not None and dev.nodes and any(dev.matches(s) for s in sources):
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


def _open_checked(node, expected):
    """A write-only descriptor to the device node, checked to be the character device sysfs names (major:minor)."""
    flags = os.O_WRONLY | os.O_CLOEXEC | os.O_NOFOLLOW | os.O_NOCTTY
    if '/input/' in node:
        flags |= os.O_NONBLOCK          # (evdev: as python-evdev opens it; a hidraw write stays synchronous)
    fd = os.open(node, flags)
    try:
        info = os.fstat(fd)
        if not stat.S_ISCHR(info.st_mode) or '{}:{}'.format(os.major(info.st_rdev), os.minor(info.st_rdev)) != expected:
            raise PermissionError("{} is not the device sysfs lists".format(node))
    except BaseException:
        os.close(fd)
        raise
    return fd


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
        self._known = []                # the last scan, for status()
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
        if self.owner is not None:
            os.chown(self.path, self.owner, -1)
        os.chmod(self.path, 0o600)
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
        for dev in scan(self.sources(), self.sysroot, self.devroot):       # the daemon goes: every light off
            self._lights(dev, False)
        if self._listener is not None:
            self._listener.close()
            try:
                os.unlink(self.path)
            except OSError:
                pass

    def poke(self):
        """A device was plugged in (the manager's udev monitor): look again shortly, and once more later."""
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
        for dev in scan(self.sources(), self.sysroot, self.devroot):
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
        fd = None
        try:
            request = json.loads(data.decode('utf-8'))
            if not isinstance(request, dict):
                raise ValueError("not an object")
            answer, fd = self._answer(conn, request)
        except (ValueError, UnicodeDecodeError) as e:
            answer = {'ok': False, 'error': "bad request: {}".format(e)}
        try:
            payload = json.dumps(answer).encode('utf-8')
            if fd is not None:
                conn.sendmsg([payload], [(socket.SOL_SOCKET, socket.SCM_RIGHTS, struct.pack('i', fd))])
            else:
                conn.send(payload)
        except OSError:
            self._drop(conn)
        finally:
            if fd is not None:
                os.close(fd)

    def _find(self, node):
        if not isinstance(node, str):
            return None
        return next((dev for dev in scan(self.sources(), self.sysroot, self.devroot) if node in dev.nodes), None)

    def _answer(self, conn, request):
        op = request.get('op')
        if op == 'list':
            return {'ok': True, 'nodes': sorted(n for dev in self.sweep() for n in dev.nodes)}, None
        if op not in ('open', 'lights'):
            return {'ok': False, 'error': "unknown request"}, None
        dev = self._find(request.get('node'))
        if dev is None:
            return {'ok': False, 'error': "not a seat-shaker device"}, None
        if op == 'open':
            try:
                fd = self._opener(request['node'], dev.nodes[request['node']])
            except OSError as e:
                return {'ok': False, 'error': "cannot open: {}".format(e.strerror or e)}, None
            logging.info("seat shaker: %s handed to the shaker process", request['node'])
            return {'ok': True}, fd
        on = request.get('on') is True
        if on:
            self._clients[conn].add(dev.base)
        else:
            self._clients[conn].discard(dev.base)
            if any(dev.base in lit for lit in self._clients.values()):
                return {'ok': True, 'leds': 0}, None          # (another client still plays on it)
        return {'ok': True, 'leds': self._lights(dev, on)}, None
