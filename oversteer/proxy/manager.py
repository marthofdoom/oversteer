"""Load proxy specs, run the enabled ones and follow hot-plug.

Spec directories, later ones override earlier ones by spec id:

- built-in: ``oversteer/proxy/profiles/*.json``
- system:   ``/etc/oversteer/proxies/*.json`` (what the daemon runs)
- user:     ``~/.config/oversteer/proxies/*.json`` (edited by the GUI)

The daemon (``oversteer --proxy-daemon``) runs as root so the real devices
can be made root-only (see :func:`hide_rules`) while the virtual devices it
creates get the normal joystick permissions.
"""

import glob
import json
import logging
import os
import re
import subprocess
import tempfile
import threading
import time

from .device import ProxyDevice
from .spec import ProxySpec, SpecError, shaker_held, usable_uniq, KIND_SHAKER

BUILTIN_DIR = os.path.join(os.path.dirname(__file__), 'profiles')
SYSTEM_DIR = '/etc/oversteer/proxies'
STATUS_FILE = '/run/oversteer/proxies.json'
STATUS_HEARTBEAT = 60          # the daemon rewrites its status at least this often (seconds)
STATUS_STALE = 3 * STATUS_HEARTBEAT


def in_flatpak():
    return os.path.exists('/.flatpak-info')


def wine_running(proc='/proc'):
    """True while a Wine/Proton game's wineserver runs. Re-creating input
    devices under a running Wine game crashes Assetto Corsa Rally's RawInput.
    Inside Flatpak /proc only shows the sandbox, so ask the host."""
    if in_flatpak():
        try:
            result = subprocess.run(
                ['flatpak-spawn', '--host', 'pgrep', '-x', 'wineserver|wineserver64'],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=2)
            return result.returncode == 0
        except Exception:
            return False
    try:
        pids = os.listdir(proc)
    except OSError:
        return False
    for pid in pids:
        try:
            with open(os.path.join(proc, pid, 'comm')) as f:
                if f.read().strip() in ('wineserver', 'wineserver64'):
                    return True
        except (OSError, ValueError):
            pass
    return False


def system_dir_readable():
    """Where to read the installed system specs from. Flatpak reserves /etc,
    so inside the sandbox the host's /etc is at /run/host/etc (host-etc)."""
    if in_flatpak():
        return os.path.join('/run/host', SYSTEM_DIR.lstrip('/'))
    return SYSTEM_DIR
# Two files: the uaccess tag must go before 73-seat-late.rules applies the
# ACL, and the mode/group must come after every other rule that grants
# access (Oversteer's own 99-* wheel rules, distro joystick rules).
# The tag file is 72-: after 70-uaccess.rules (ID_INPUT_JOYSTICK -> uaccess), 60-steam-input.rules and the 71-*
# controller rules some distributions ship (game-devices-udev's 71-sony-controllers.rules sorts after
# '71-oversteer' and would tag the pad again), so nothing gives the access back before 73-seat-late.rules.
HIDE_TAG_RULES_FILE = '/etc/udev/rules.d/72-oversteer-proxy-hide.rules'
HIDE_RULES_FILE = '/etc/udev/rules.d/99-zz-oversteer-proxy-hide.rules'
STALE_RULES_FILES = ('/etc/udev/rules.d/71-oversteer-proxy-hide.rules', '/etc/udev/rules.d/90-oversteer-proxy-hide.rules')


def user_dir():
    from xdg.BaseDirectory import save_config_path
    return os.path.join(save_config_path('oversteer'), 'proxies')


def load_specs(dirs):
    """Load specs from the given directories; later directories override
    earlier ones. Returns (specs by id, errors as [(path, message)])."""
    specs = {}
    errors = []
    for index, directory in enumerate(dirs):
        if not directory or not os.path.isdir(directory):
            continue
        for path in sorted(glob.glob(os.path.join(directory, '*.json'))):
            try:
                spec = ProxySpec.load(path, builtin=(directory == BUILTIN_DIR))
            except SpecError as e:
                errors.append((path, str(e)))
                logging.warning("proxy spec %s: %s", path, e)
                continue
            specs[spec.id] = spec
    return specs, errors


def hidden_sources(specs, shaker=()):
    """(vendor, product, label, kind, uniqs) for every hidden source of an enabled spec. A device the seat shaker
    uses (`shaker`, see shaker_held) is skipped as a proxy's source: it is hidden as a source of the 'shaker' spec.
    `uniqs`: for a shaker device, the units to hide (their uniq) where every source of that model names one; None
    hides the whole model (a proxy's source always does)."""
    seen = {}
    for spec in sorted(specs.values(), key=lambda s: (s.kind != KIND_SHAKER, s.id)):      # (a shaker's entry wins)
        if not spec.enabled:
            continue
        for source in spec.sources.values():
            if not source.hide or source.vendor is None or source.product is None:
                continue
            if spec.kind != KIND_SHAKER and shaker and shaker_held(shaker, source.vendor, source.product, source.name):
                continue
            entry = seen.setdefault((source.vendor, source.product),
                                    ['{} ({})'.format(spec.name, source.key), spec.kind, []])
            if spec.kind == KIND_SHAKER and entry[1] == KIND_SHAKER and entry[2] is not None and source.uniq is not None:
                entry[2].append(source.uniq)
            else:
                entry[2] = None
    return [(v, p, label, kind, tuple(uniqs) if uniqs else None) for (v, p), (label, kind, uniqs) in seen.items()]


def shaker_sources(specs):
    """The sources of the enabled 'shaker' specs: the devices the daemon may hand to the shaker process."""
    return [source for spec in sorted(specs.values(), key=lambda s: s.id) if spec.enabled and spec.kind == KIND_SHAKER
            for source in spec.sources.values()]


def hide_rules(specs, assignment='MODE="0600", GROUP="root"', shaker=(), desktop=False, owner=None):
    """udev rules making every hidden source root-only, so games can't open
    the real device and only see the proxy. Returns the rules file text.
    Labels are reduced to printable ASCII: anything else could smuggle a
    rule into a file udev runs as root. `shaker`: seat-shaker outputs to leave out of the proxies' sources (see
    hidden_sources; the installer runs as root without the app's settings, so the app prunes them itself).

    A seat-shaker device ('shaker' spec) is presented to nobody, so it gets more:
    - its mouse nodes too, and the same assignment by its HID name (KERNELS "*:VVVV:PPPP.*"), which also holds over
      Bluetooth, where the device has no USB idVendor/idProduct;
    - with `desktop` (the tag file): LIBINPUT_IGNORE_DEVICE on every one of its event nodes (the pad, its touchpad,
      its motion sensors). The compositor opens input through logind, as root, so the mode does not keep the
      desktop off it: a DualShock 4's touchpad pressed against the chair would hold the pointer's button.
    - Where the source names the unit (uniq), its input nodes are matched by that unit's uniq, so another
      controller of the model keeps its buttons and sticks. Its raw HID node is still matched by model: when udev
      announces a hidraw node the driver has not read the controller's address yet (and a USB serial is empty on a
      DualShock 4, the same on every Switch Pro), so no rule can tell two of them apart at that moment, and a rule
      that sometimes misses would leave the node open to Steam. The uniq is matched in both cases: a driver may
      spell the address differently on USB and on Bluetooth.
    - With `owner` (the tag file; the installing user's uid): each of its LEDs is put out when it appears and its
      brightness file given to that user, so the shaker process, not the daemon, lights it while it plays. That
      unit's only, by its address; the model's where it has none."""
    lines = [
        "# Generated by Oversteer: real devices behind enabled proxies are hidden",
        "# from games; the proxy daemon (root) re-presents them as virtual devices.",
        "# Seat-shaker controllers are hidden from everything; the daemon alone opens them.",
        "",
    ]
    for vendor, product, label, kind, uniqs in hidden_sources(specs, shaker):
        lines.append('# ' + re.sub(r'[^\x20-\x7e]', '?', label)[:120])
        vendor, product = vendor & 0xffff, product & 0xffff
        usb = 'ATTRS{{idVendor}}=="{:04x}", ATTRS{{idProduct}}=="{:04x}"'.format(vendor, product)
        if kind != KIND_SHAKER:
            lines.append('SUBSYSTEM=="input", KERNEL=="event*|js*", {}, {}'.format(usb, assignment))
            lines.append('SUBSYSTEM=="hidraw", {}, {}'.format(usb, assignment))
            continue
        hid = 'KERNELS=="*:{:04X}:{:04X}.*"'.format(vendor, product)
        if uniqs and all(usable_uniq(u) for u in uniqs):
            inputs = ['ATTRS{{id/vendor}}=="{:04x}", ATTRS{{id/product}}=="{:04x}", ATTRS{{uniq}}=="{}"'.format(
                          vendor, product, '|'.join(dict.fromkeys((u.lower(), u.upper()))))
                      for u in uniqs]
        else:
            inputs = [usb, hid]
        for match in inputs:
            lines.append('SUBSYSTEM=="input", KERNEL=="event*|js*|mouse*", {}, {}'.format(match, assignment))
            if desktop:
                lines.append('SUBSYSTEM=="input", KERNEL=="event*", {}, ENV{{LIBINPUT_IGNORE_DEVICE}}="1"'.format(match))
        for match in (usb, hid):
            lines.append('SUBSYSTEM=="hidraw", {}, {}'.format(match, assignment))
        if isinstance(owner, int) and not isinstance(owner, bool) and owner > 0 and uniqs and all(usable_uniq(u) for u in uniqs):
            # That unit's LEDs only. A LED device has no address and udev matches parents, not siblings, so the
            # address is read from the HID device's input devices, from both sides: when a LED appears (the input
            # devices are there: hid-playstation) and when an input device does (the LEDs are there: hid-nintendo).
            leds, pads = '/sys$devpath/brightness', '/sys$devpath/../../leds/*/brightness'
            for u in uniqs:
                both = '|'.join(dict.fromkeys((u.lower(), u.upper())))
                mine = "grep -qixF -e {} /sys$devpath/../../input/input*/uniq".format(u)
                lines.append('SUBSYSTEM=="leds", ACTION=="add", {}, RUN+="/bin/sh -c \'{} && echo 0 > {}\'"'.format(hid, mine, leds))
                lines.append('SUBSYSTEM=="leds", ACTION!="remove", {}, RUN+="/bin/sh -c \'{} && chown {} {}\'"'.format(hid, mine, owner, leds))
                unit = 'SUBSYSTEM=="input", KERNEL=="input*", {}, ATTR{{uniq}}=="{}"'.format(hid, both)
                lines.append('{}, ACTION=="add", RUN+="/bin/sh -c \'for f in {}; do echo 0 > $$f; done\'"'.format(unit, pads))
                lines.append('{}, ACTION!="remove", RUN+="/bin/sh -c \'chown {} {}\'"'.format(unit, owner, pads))
        elif isinstance(owner, int) and not isinstance(owner, bool) and owner > 0:      # no address: the model
            lines.append('SUBSYSTEM=="leds", ACTION=="add", {}, ATTR{{brightness}}="0"'.format(hid))
            lines.append('SUBSYSTEM=="leds", ACTION!="remove", {}, RUN+="/bin/chown {} /sys$devpath/brightness"'.format(hid, owner))
    lines.append("")
    return "\n".join(lines)


class ProxyManager:

    def __init__(self, dirs=None, status_file=None):
        self.dirs = dirs if dirs is not None else [BUILTIN_DIR, system_dir_readable(), user_dir()]
        self.status_file = status_file
        self.specs = {}
        self.errors = []
        self.proxies = {}
        self.observer = None
        self.shaker = None              # the daemon's ShakerBroker (shaker_broker.py); None anywhere else
        self._lock = threading.Lock()
        self._status_lock = threading.Lock()

    def load(self):
        self.specs, self.errors = load_specs(self.dirs)
        return self.specs

    def enabled_specs(self):
        """The enabled specs that make a virtual device (a 'shaker' spec never does)."""
        return [s for s in self.specs.values() if s.enabled and s.kind != KIND_SHAKER]

    def start(self, only=None):
        """Start the enabled proxies (or just the ids in `only`)."""
        if not self.specs:
            self.load()
        if only:
            wanted = [s for s in self.specs.values() if s.id in only and s.kind != KIND_SHAKER]
        else:
            wanted = self.enabled_specs()
        # The wheel must enumerate before its companions (games pick the first
        # device for force feedback): specs whose id others are derived from
        # go first, and each start waits for the previous device to exist.
        wanted.sort(key=lambda s: (any(o.id.startswith(s.id + '-') for o in wanted) is False, s.id))
        for spec in wanted:
            proxy = self.start_proxy(spec)
            deadline = time.monotonic() + 3.0
            while proxy.devnode is None and proxy.is_running() and time.monotonic() < deadline:
                time.sleep(0.05)
        self._start_monitor()
        self.write_status()

    def start_proxy(self, spec):
        with self._lock:
            if spec.id in self.proxies:
                return self.proxies[spec.id]
            proxy = ProxyDevice(spec, on_change=self._on_change)
            self.proxies[spec.id] = proxy
        proxy.start()
        return proxy

    def stop_proxy(self, spec_id):
        with self._lock:
            proxy = self.proxies.pop(spec_id, None)
        if proxy is not None:
            proxy.stop()
        self.write_status()

    def stop(self):
        if self.observer is not None:
            try:
                self.observer.stop()
            except Exception:
                pass
            self.observer = None
        if self.shaker is not None:
            shaker, self.shaker = self.shaker, None
            shaker.stop()                   # (the seat-shaker controllers' lights go out with the daemon)
        with self._lock:
            proxies = list(self.proxies.values())
            self.proxies.clear()
        for proxy in proxies:
            proxy.stop()
        self.write_status()

    def _start_monitor(self):
        try:
            import pyudev
        except ImportError:
            logging.warning("pyudev not available: proxies rescan on a timer only")
            return
        context = pyudev.Context()
        monitor = pyudev.Monitor.from_netlink(context)
        monitor.filter_by('input')

        def on_event(action, device):
            if self.shaker is not None and action in ('add', 'remove'):
                self.shaker.poke()              # its list of seat-shaker controllers; a new one's lights go off
            if action == 'add' and device.device_node and 'event' in (device.get('DEVNAME') or ''):
                with self._lock:
                    proxies = list(self.proxies.values())
                for proxy in proxies:
                    if proxy.missing_sources():
                        proxy.poke()
        self.observer = pyudev.MonitorObserver(monitor, on_event)
        self.observer.daemon = True
        self.observer.start()

    def _on_change(self, proxy):
        self.write_status()

    def status(self):
        with self._lock:
            proxies = list(self.proxies.values())
        return {
            'pid': os.getpid(),
            'time': time.time(),
            'proxies': [p.status() for p in proxies],
            'shaker': self.shaker.status() if self.shaker is not None else None,
            'errors': [{'path': p, 'error': e} for p, e in self.errors],
        }

    def write_status(self):
        if not self.status_file:
            return
        with self._status_lock:
            try:
                directory = os.path.dirname(self.status_file)
                os.makedirs(directory, exist_ok=True)
                fd, tmp = tempfile.mkstemp(prefix='.proxies.', dir=directory)
                with os.fdopen(fd, 'w') as f:
                    json.dump(self.status(), f, indent=1)
                os.chmod(tmp, 0o644)
                os.replace(tmp, self.status_file)
            except OSError as e:
                logging.debug("proxy status file: %s", e)

    @staticmethod
    def read_status(status_file=STATUS_FILE):
        """Status written by a running daemon, or None if there is none or
        the daemon that wrote it is gone."""
        try:
            with open(status_file) as f:
                status = json.load(f)
        except (OSError, ValueError):
            return None
        # Liveness: the daemon's pid on the host (not visible from a Flatpak
        # sandbox, so also a heartbeat the daemon refreshes).
        pid = status.get('pid')
        if pid and not in_flatpak() and not os.path.exists('/proc/{}'.format(pid)):
            return None
        written = status.get('time')
        if written and time.time() - written > STATUS_STALE:
            return None
        return status

    def describe(self):
        with self._lock:
            proxies = list(self.proxies.values())
        if not proxies:
            return "no proxies running"
        return "\n\n".join(p.describe() for p in proxies)
