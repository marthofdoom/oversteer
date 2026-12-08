"""The shaker process's way to a controller: through the proxy daemon where it hides the controller, directly otherwise.

A ticked controller is hidden from games: its nodes are root-only, and the daemon hands this process a write-only
descriptor to its event nodes and a relay for the Switch Pro's rumble packets (proxy/shaker_broker.py has the channel
and its limits). `Gate` asks the daemon first and opens the node itself where the daemon does not have it:

- no daemon (not installed, a Flatpak without the host service): the direct open, as before; the output's light says
  NOTE_DOWN, since a node this process can open a game can open too;
- a daemon that is there and does not answer in time: the same, with NOTE_SLOW;
- a daemon that does not list the device (the install was not confirmed yet, or waits for a game to exit): the direct
  open and NOTE_PENDING, until the daemon lists it.

The shaker's loop never waits for the daemon. Everything that can block (the connection, a request and its answer,
a LED write) is done by a thread of the gate, one job at a time; the loop only hands jobs over and looks at what
came back:

    want(events, raws)   -> True once every node has an answer (a descriptor, or "open it yourself"); until then
                            the output is not opened and the loop asks again on a later pass
    open_event / open_raw -> take that answer: the daemon's descriptor, else the direct open (a plain open(2))
    note(node)            -> from what the thread last learnt; a stale list is asked for again in the background
    sync_lights(wanted)   -> each change becomes a job
    open_motion(node)     -> a read-only descriptor to a motion-sensor node (the calibration's; it waits: never the loop)

The controllers' lights are this process's own: the hide rules give the LED brightness files of a seat-shaker
controller to the user (and put them out when the controller appears), and the thread writes them, only for a
controller of the installed 'shaker' spec (that unit, by its address: never another pad of the model, never the
unnamed first pad). `close()` puts out what was lit, itself, without waiting for a request the thread is in; the
window does the same for those controllers when the process died without doing it (lights_out)."""
import json
import logging
import os
import queue
import socket
import struct
import threading
import time

from .proxy.shaker_broker import SOCKET, MAX_MESSAGE, device_of, lights_values, scan

STATUS_FILE = '/run/oversteer/proxies.json'
TIMEOUT = 1.0                   # s the gate's thread waits for the daemon's answer (the shaker's loop does not wait)
SILENT_MAX = 3                  # requests in a row without an answer before the connection is given up
RETRY = 2.0                     # s between tries to reach a daemon that did not answer
LIST_TTL = 2.0                  # s the daemon's list of nodes is kept
ANSWER_TTL = 5.0                # s an answer waits to be taken (a descriptor nobody took is closed)
SYSROOT, DEVROOT = '/sys', '/dev'      # (the tests point these at a tree of their own)
MOTION_OLD = ("the proxy service running is older than this version and does not hand out motion sensors: install it "
              "again from the Devices tab (with no game running), then replug the controller")
NOTE_DOWN = "visible to games: proxy daemon not running"
NOTE_SLOW = "visible to games: proxy daemon not answering"
NOTE_PENDING = "visible to games: not hidden yet (confirm the install; it waits while a game runs)"

_served = (0.0, frozenset())


def served_nodes(status_file=None, clock=time.monotonic):
    """The device nodes the running daemon holds for the shaker (its status file), for the window: a hidden controller
    is not writable here and still plays. Empty where no daemon runs. Read at most once a second."""
    global _served
    now = clock()
    if status_file is None and now - _served[0] < 1.0:
        return _served[1]
    nodes = frozenset()
    try:
        from .proxy.manager import ProxyManager
        status = ProxyManager.read_status(status_file or STATUS_FILE) or {}
        for device in (status.get('shaker') or {}).get('devices', []):
            nodes |= frozenset(device.get('nodes', []))
    except Exception:
        pass
    if status_file is None:
        _served = (now, nodes)
    return nodes


def daemon_serving(status_file=None):
    """Whether a daemon with the seat-shaker channel runs (its status says so)."""
    try:
        from .proxy.manager import ProxyManager
        return isinstance((ProxyManager.read_status(status_file or STATUS_FILE) or {}).get('shaker'), dict)
    except Exception:
        return False


def fd_input_device(path, fd):
    """An evdev InputDevice on a descriptor that is already open (the daemon's), instead of opening `path`. The
    descriptor is write-only: effects are uploaded, played and erased and the node grabbed through it; no event is
    read. It is closed here where the device cannot be set up."""
    from evdev import InputDevice, _input
    from evdev.device import DeviceInfo

    class FdInputDevice(InputDevice):
        def __init__(self, path, fd):                 # (InputDevice.__init__ without its open)
            self.path = path
            self.fd = fd
            info = _input.ioctl_devinfo(fd)
            self.info = DeviceInfo(*info[:4])
            self.name, self.phys = info[4], info[5]
            self.uniq = info[6] if len(info) > 6 else ''
            self.version = _input.ioctl_EVIOCGVERSION(fd)
            self._rawcapabilities = _input.ioctl_capabilities(fd)
            self.ff_effects_count = _input.ioctl_EVIOCGEFFECTS(fd)

    try:
        return FdInputDevice(path, fd)
    except BaseException:
        try:
            os.close(fd)
        except OSError:
            pass
        raise


_sources = (-1e9, [])


def shaker_sources(ttl=5.0):
    """The sources of the installed 'shaker' spec (the controllers the hide rules were written for), kept `ttl` s;
    [] where none is installed."""
    global _sources
    now = time.monotonic()
    if now - _sources[0] < ttl:
        return _sources[1]
    found = []
    try:
        from .proxy.equipment import SHAKER_SPEC_ID
        from .proxy.manager import system_dir_readable
        from .proxy.spec import ProxySpec
        spec = ProxySpec.load(os.path.join(system_dir_readable(), SHAKER_SPEC_ID + '.json'))
        found = list(spec.sources.values()) if spec.enabled else []
    except Exception:
        pass
    _sources = (now, found)
    return found


def lights_out(sources=None, sysroot=None, devroot=None):
    """Put out the lights of the seat-shaker controllers that are plugged in (those of the installed spec, each by
    its address: another pad of the model keeps its lights). For the window, when the shaker process ended without
    doing it. Returns the number of LEDs written."""
    count = 0
    for dev in scan(shaker_sources() if sources is None else sources, sysroot or SYSROOT, devroot or DEVROOT):
        for path, value in lights_values(dev, False).items():
            try:
                with open(path, 'w') as f:
                    f.write(str(value))
                count += 1
            except OSError:
                continue
    return count


class Gate:
    """The shaker's side of the channel, and its lights; see the module's text. `path`: the daemon's socket.
    The rest are the tests' seams."""

    def __init__(self, path=None, clock=time.monotonic, direct_event=None, direct_raw=None, wrap=fd_input_device,
                 sysroot=None, devroot=None, sources=None):
        self.path = path
        self.clock = clock
        self._direct_event, self._direct_raw, self._wrap = direct_event, direct_raw, wrap
        self.sysroot, self.devroot = sysroot or SYSROOT, devroot or DEVROOT
        self._lock = threading.Lock()
        self._jobs = queue.Queue()
        self._thread = None
        self._closed = False
        # shared with the thread, under the lock
        self._answers = {}              # node -> (descriptor or None, when): what an open request came back with
        self._asked = set()             # nodes with an open request under way
        self._how = {}                  # node -> 'hidden' (the daemon's descriptor or relay) or 'visible' (opened here)
        self._nodes, self._nodes_at, self._listing = frozenset(), -1e9, False
        self._up, self._slow = False, False
        self._lit = {}                  # node -> the state last asked for
        self._light_logged = False
        self._light_lock = threading.Lock()
        self._sources = sources or shaker_sources
        # the thread's own
        self._sock = None
        self._tried_at = -1e9
        self._seq = 0
        self._silent, self._quiet_until = 0, -1e9

    # -- the shaker's loop: nothing here waits --

    def _post(self, job):
        if self._closed:
            return
        if self._thread is None:
            self._thread = threading.Thread(target=self._run, name='seat-shaker-gate', daemon=True)
            self._thread.start()
        self._jobs.put(job)

    def want(self, events=(), raws=()):
        """Ask for these nodes and say whether every one has its answer. False: not yet, ask again on a later pass."""
        now = self.clock()
        ready = True
        with self._lock:
            for node, (fd, at) in list(self._answers.items()):
                if now - at > ANSWER_TTL:           # nobody took it: closed, and asked for afresh if wanted again
                    del self._answers[node]
                    if fd is not None:
                        os.close(fd)
            missing = [n for n in tuple(events) + tuple(raws) if n not in self._answers]
            new = [n for n in missing if n not in self._asked]
            self._asked.update(new)
            ready = not missing
        for node in new:
            self._post(('open', node))
        return ready

    def fetch(self, events=(), raws=(), timeout=None):
        """`want`, waited for: for a script that opens one output and has nothing else to do meanwhile (never the
        shaker's loop). Returns whether the answers came."""
        end = time.monotonic() + (TIMEOUT + 0.5 if timeout is None else timeout)
        while not self.want(events, raws):
            if time.monotonic() >= end:
                return False
            time.sleep(0.01)
        return True

    def _take(self, node):
        with self._lock:
            fd, _at = self._answers.pop(node, (None, 0.0))
            if fd is None:
                self._how.setdefault(node, 'visible')
            return fd

    def open_event(self, node):
        fd = self._take(node)
        if fd is not None:
            return self._wrap(node, fd)
        if self._direct_event is not None:
            return self._direct_event(node)
        from evdev import InputDevice
        return InputDevice(node)

    def open_raw(self, node):
        """A descriptor to write HD packets to: the daemon's relay to the Switch Pro's hidden raw node (a socket; a
        write to it fails once the controller is gone), else the node itself."""
        fd = self._take(node)
        if fd is not None:
            return fd
        if self._direct_raw is not None:
            return self._direct_raw(node)
        return os.open(node, os.O_WRONLY | os.O_CLOEXEC)

    def open_motion(self, node, timeout=None):
        """A read-only, non-blocking descriptor to a controller's motion-sensor event node, waited for (a script's
        call, never the shaker's loop): the daemon's where it hides the controller, else the node itself. OSError
        where neither gives one; PermissionError with MOTION_OLD where the daemon holds the node and predates the
        request."""
        box, done = {}, threading.Event()
        self._post(('read', node, box, done))
        done.wait(TIMEOUT + 0.5 if timeout is None else timeout)
        with self._lock:
            fd, box['taken'] = box.pop('fd', None), True       # (an answer that comes later is closed by the thread)
        if fd is not None:
            return fd
        if box.get('error'):
            raise PermissionError("{}: {}".format(node, box['error']))
        try:
            return os.open(node, os.O_RDONLY | os.O_NONBLOCK | os.O_CLOEXEC)
        except OSError as e:
            if box.get('old'):
                raise PermissionError("{}: {}".format(node, MOTION_OLD)) from e
            raise

    def connected(self):
        return self._up

    def slow(self):
        """The daemon is connected and did not answer the last request."""
        return self._up and self._slow

    def serves(self, node):
        """Whether the daemon holds this node for the shaker, as last heard; a list older than LIST_TTL is asked for
        again in the background."""
        with self._lock:
            stale = self.clock() - self._nodes_at >= LIST_TTL and not self._listing
            if stale:
                self._listing = True
            known = node in self._nodes
        if stale:
            self._post(('list',))
        return known

    def note(self, node):
        with self._lock:
            how = self._how.get(node)
        if how in (None, 'hidden'):
            return ''
        if self.serves(node):           # hidden since it was opened here (the install went through): no longer visible
            with self._lock:
                self._how[node] = 'hidden'
            return ''
        return NOTE_DOWN if not self._up else NOTE_SLOW if self._slow else NOTE_PENDING

    def sync_lights(self, wanted):
        """`wanted`: {device node of an open output: whether it plays now}. A node that dropped out of it (the output
        closed, the shaker off) is put out. Only a change becomes a job."""
        for node in [n for n in list(self._lit) if n not in wanted]:       # (the gate's thread forgets a node it opens anew)
            if self._lit.pop(node, None):
                self._post(('light', node, False))
        for node, on in wanted.items():
            on = bool(on)
            if self._lit.get(node) != on:
                self._lit[node] = on
                self._post(('light', node, on))

    def flush(self, timeout=2.0):
        """Wait until the thread has done what it was handed (the tests; the shaker's loop never waits)."""
        done = threading.Event()
        if self._thread is None or self._closed:
            return True
        self._jobs.put(('mark', done))
        return done.wait(timeout)

    def close(self, wait=0.5):
        """The process ends: what was lit is put out here and now (the thread may be waiting for the daemon, and no
        light is switched on after this), the connection closed; `wait` s for the thread at most."""
        lit, self._lit = [node for node, on in self._lit.items() if on], {}
        thread, self._closed = self._thread, True
        for node in lit:
            self._do_light(node, False)
        self._jobs.put(None)
        if thread is not None:
            thread.join(wait)
        with self._lock:
            answers, self._answers = self._answers, {}
        for fd, _at in answers.values():
            if fd is not None:
                os.close(fd)

    # -- the gate's thread: everything that can block --

    def _run(self):
        while True:
            job = self._jobs.get()
            if job is None:
                break
            try:
                if job[0] == 'open':
                    self._do_open(job[1])
                elif job[0] == 'list':
                    self._do_list()
                elif job[0] == 'light':
                    self._do_light(job[1], job[2])
                elif job[0] == 'read':
                    try:
                        self._do_read(job[1], job[2])
                    finally:
                        job[3].set()
                elif job[0] == 'mark':
                    job[1].set()
            except Exception:
                logging.exception("Seat shaker: the gate's thread")
        self._disconnect()

    def _do_open(self, node):
        answer, fd = self._call({'op': 'open', 'node': node})
        with self._lock:
            self._asked.discard(node)
            if self._closed:
                if fd is not None:
                    os.close(fd)
                return
            old = self._answers.pop(node, (None, 0.0))[0]
            if old is not None:
                os.close(old)
            self._answers[node] = (fd, self.clock())
            # (a node opened anew may be another device under the old name, or the same one after the daemon rebound
            # its driver, which lights it: its lights are written again whatever was last asked for)
            self._lit.pop(node, None)
            if fd is not None:
                self._how[node] = 'hidden'
            else:
                self._how[node] = 'visible'

    def _do_read(self, node, box):
        """A motion-sensor node, read-only, from the daemon: box['fd'], or box['old'] (a daemon from before the
        request: it answered with a write-only descriptor, closed here), or box['error'] (it refused a node it holds);
        nothing where no daemon has the node (the caller opens it itself)."""
        answer, fd = self._call({'op': 'open', 'node': node, 'mode': 'read'})
        if fd is not None and answer.get('mode') != 'read':
            os.close(fd)
            fd, box['old'] = None, True
        elif fd is None and answer is not None and not answer.get('ok') \
                and answer.get('error') != "not a seat-shaker device":
            box['error'] = str(answer.get('error'))
        with self._lock:
            if fd is not None and (box.get('taken') or self._closed):
                os.close(fd)
            elif fd is not None:
                box['fd'] = fd

    def _do_list(self):
        answer, _fd = self._call({'op': 'list'})
        with self._lock:
            self._nodes = frozenset(answer.get('nodes') or ()) if answer and answer.get('ok') else frozenset()
            self._nodes_at, self._listing = self.clock(), False

    def _do_light(self, node, on):
        """The controller's LEDs, through the LED class files the hide rules gave this user. Without the rules they
        are root's: said once, then left alone."""
        try:
            dev = device_of(node, self.sysroot, self.devroot)
            if dev is None or not any(dev.matches(source) for source in self._sources()):
                return                  # not a seat-shaker controller of the installed set: its lights are its own
            with self._light_lock:
                if on and self._closed:
                    return
                for path, value in lights_values(dev, on).items():
                    with open(path, 'w') as f:
                        f.write(str(value))
        except OSError as e:
            if not self._light_logged:
                self._light_logged = True
                logging.info("Seat shaker: the lights of %s are not written (%s)", node, e.strerror or e)

    def _connect(self):
        now = self.clock()
        if self._sock is not None:
            return True
        if now - self._tried_at < RETRY:
            return False
        self._tried_at = now
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET | socket.SOCK_CLOEXEC)
        sock.settimeout(TIMEOUT)
        try:
            sock.connect(self.path or SOCKET)
        except OSError:
            sock.close()
            return False
        self._sock = sock
        self._silent, self._quiet_until = 0, -1e9
        self._up, self._slow = True, False
        return True

    def _disconnect(self):
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass
        self._sock = None
        self._up, self._slow = False, False
        with self._lock:
            self._nodes = frozenset()

    def _call(self, request):
        """(the daemon's answer, a descriptor or None); (None, None) where there is no daemon or it did not answer in
        TIMEOUT. A late answer is told from the next request's by its id and dropped; after SILENT_MAX requests in a
        row without one the connection is given up. A daemon that did not answer is not asked again for RETRY."""
        if not self._connect() or self.clock() < self._quiet_until:
            return None, None
        self._seq += 1
        deadline = time.monotonic() + TIMEOUT
        try:
            self._sock.settimeout(TIMEOUT)
            self._sock.send(json.dumps(dict(request, id=self._seq)).encode('utf-8'))
            while True:
                self._sock.settimeout(max(0.001, deadline - time.monotonic()))
                answer, fds = self._receive()
                if answer.get('id') == self._seq:
                    break
                for fd in fds:                      # an earlier request's answer, come late
                    os.close(fd)
        except socket.timeout:
            self._silent += 1
            self._slow = True
            self._quiet_until = self.clock() + RETRY
            if self._silent >= SILENT_MAX:
                self._disconnect()
            return None, None
        except (OSError, ValueError, UnicodeDecodeError):
            self._disconnect()
            return None, None
        self._silent, self._slow = 0, False
        for fd in fds[1:]:
            os.close(fd)
        if fds and not answer.get('ok'):
            os.close(fds[0])
            fds = []
        return answer, (fds[0] if fds else None)

    def _receive(self):
        fds = []
        try:
            data, ancillary, _flags, _addr = self._sock.recvmsg(MAX_MESSAGE, socket.CMSG_SPACE(struct.calcsize('i')),
                                                                 socket.MSG_CMSG_CLOEXEC)
            for level, kind, payload in ancillary:
                if level == socket.SOL_SOCKET and kind == socket.SCM_RIGHTS:
                    count = len(payload) // struct.calcsize('i')
                    fds += struct.unpack('{}i'.format(count), payload[:count * struct.calcsize('i')])
            answer = json.loads(data.decode('utf-8')) if data else None
            if not isinstance(answer, dict):
                raise ValueError("no answer")
        except BaseException:
            for fd in fds:
                os.close(fd)
            raise
        return answer, fds
