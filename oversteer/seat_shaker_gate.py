"""The shaker process's way to a controller: through the proxy daemon where it hides the controller, directly otherwise.

A controller ticked by name (and the Switch Pro) is hidden from games: its nodes are root-only, and the daemon hands
this process a write-only descriptor to its event nodes and a relay for the Switch Pro's rumble packets
(proxy/shaker_broker.py has the channel and its limits). `Gate` asks the
daemon first and opens the node itself where the daemon does not have it:

- no daemon (not installed, a Flatpak without the host service): the direct open, as before; the output's light says
  NOTE_DOWN, since a node this process can open a game can open too;
- a daemon that is there and does not answer in time: the same, with NOTE_SLOW; the connection is kept (its lights
  stay as they are) unless it stays silent;
- a daemon that does not list the device (the install was not confirmed yet, or waits for a game to exit): the direct
  open and NOTE_PENDING, until the daemon lists it.

The controllers' lights go through the same connection (`sync_lights`): the daemon writes them, and puts them out when
the connection ends. Requests are rare (an output opened, a light changed, the list every LIST_TTL while something is
visible) and the daemon answers from a list it keeps, so TIMEOUT is only reached by a daemon in trouble; one that
did not answer, or is not there, is asked again every RETRY only, so the shaker's loop is not held up each pass.
The Switch Pro's raw node is not handed over: `open_raw` gets a socket to the daemon's relay, written like the node."""
import json
import os
import select
import socket
import struct
import time

from .proxy.shaker_broker import SOCKET, MAX_MESSAGE

STATUS_FILE = '/run/oversteer/proxies.json'
TIMEOUT = 1.0                   # s a request waits for the daemon's answer
SILENT_MAX = 3                  # requests in a row without an answer before the connection is given up
RETRY = 2.0                     # s between tries to reach a daemon that did not answer
LIST_TTL = 2.0                  # s the daemon's list of nodes is kept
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


class Gate:
    """One connection to the daemon, made when first needed and again after it was lost.

    open_event(node) / open_raw(node): the shaker's openers (PadOutput's and HdOutput's `opener`, `raw_opener`).
    note(node): '' where the node is hidden, else why it is visible to games (the output light's amber reason).
    sync_lights({node: playing}): each open output's light, sent when it changes and again to a new daemon."""

    def __init__(self, path=None, clock=time.monotonic, direct_event=None, direct_raw=None, wrap=fd_input_device):
        self.path = path
        self.clock = clock
        self._direct_event, self._direct_raw, self._wrap = direct_event, direct_raw, wrap
        self._sock = None
        self._tried_at = -1e9
        self._seq = 0
        self._silent, self._quiet_until = 0, -1e9      # requests unanswered in a row; no request before this time
        self._how = {}                  # node -> 'hidden' (the daemon's descriptor or relay) or 'visible' (opened here)
        self._nodes, self._nodes_at = frozenset(), -1e9
        self._lights = {}               # node -> the state the daemon was last told

    # -- the connection --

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
        self._nodes_at = -1e9
        return True

    def _disconnect(self):
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass
        self._sock = None
        self._nodes, self._nodes_at = frozenset(), -1e9
        self._lights = {}               # (the daemon put them out with the connection: told again to the next one)

    def connected(self):
        return self._sock is not None

    def slow(self):
        """The daemon is connected and did not answer the last request."""
        return self._sock is not None and self._silent > 0

    def _call(self, request):
        """(the daemon's answer, a descriptor or None); (None, None) where there is no daemon or it did not answer in
        TIMEOUT. A late answer is told from the next request's by its id and dropped, so the connection (and with it
        the lights) is kept through a slow moment; after SILENT_MAX in a row it is given up."""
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
            self._quiet_until = self.clock() + RETRY
            if self._silent >= SILENT_MAX:
                self._disconnect()
            return None, None
        except (OSError, ValueError, UnicodeDecodeError):
            self._disconnect()
            return None, None
        self._silent = 0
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

    def _check(self):
        """Notice a daemon that went away (restarted by an install): its end of the socket reads as closed."""
        if self._sock is None:
            return
        try:
            if select.select([self._sock], [], [], 0)[0] and not self._sock.recv(MAX_MESSAGE, socket.MSG_DONTWAIT | socket.MSG_PEEK):
                self._disconnect()                  # (a late answer waiting there is not an end: _call drops it by its id)
        except (BlockingIOError, InterruptedError):
            pass
        except (OSError, ValueError):
            self._disconnect()

    # -- the openers --

    def _open(self, node):
        answer, fd = self._call({'op': 'open', 'node': node})
        if fd is not None:
            self._how[node] = 'hidden'
            return fd
        self._how[node] = 'visible'
        return None

    def open_event(self, node):
        fd = self._open(node)
        if fd is not None:
            return self._wrap(node, fd)
        if self._direct_event is not None:
            return self._direct_event(node)
        from evdev import InputDevice
        return InputDevice(node)

    def open_raw(self, node):
        """A descriptor to write HD packets to: the daemon's relay to the Switch Pro's hidden raw node (a socket; a
        write to it fails once the controller is gone), else the node itself."""
        fd = self._open(node)
        if fd is not None:
            return fd
        if self._direct_raw is not None:
            return self._direct_raw(node)
        return os.open(node, os.O_WRONLY | os.O_CLOEXEC)

    def serves(self, node):
        """Whether the daemon holds this node for the shaker now (its list, kept LIST_TTL)."""
        now = self.clock()
        if now - self._nodes_at >= LIST_TTL:
            self._nodes_at = now
            answer, _fd = self._call({'op': 'list'})
            self._nodes = frozenset(answer.get('nodes') or ()) if answer and answer.get('ok') else frozenset()
            self._nodes_at = now
        return node in self._nodes

    def note(self, node):
        how = self._how.get(node)
        if how in (None, 'hidden'):
            return ''
        if self.serves(node):           # hidden since it was opened here (the install went through): no longer visible
            self._how[node] = 'hidden'
            return ''
        return NOTE_DOWN if not self.connected() else NOTE_SLOW if self.slow() else NOTE_PENDING

    # -- the lights --

    def sync_lights(self, wanted):
        """`wanted`: {device node of an open output: whether it plays now}. A node that dropped out of it (the output
        closed, the shaker off) is put out. Sent only on a change; a daemon that is not there is not waited for."""
        self._check()
        for node in [n for n in self._lights if n not in wanted]:
            if self._lights.pop(node) and self._sock is not None:
                self._call({'op': 'lights', 'node': node, 'on': False})     # (a daemon that went has put it out itself)
        for node, on in wanted.items():
            on = bool(on)
            if self._lights.get(node) == on or (not on and node not in self._lights and self._sock is None):
                continue
            answer, _fd = self._call({'op': 'lights', 'node': node, 'on': on})
            if answer is not None:      # (also where it refused: not asked again until something changes)
                self._lights[node] = on

    def close(self):
        """The process ends: the daemon puts every light out when the connection closes."""
        self._disconnect()
        self._lights = {}
