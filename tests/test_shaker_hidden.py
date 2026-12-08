"""The hidden seat-shaker controllers: the 'shaker' spec and its hide rules, the daemon's channel (peer check, only
shaker devices, write-only descriptors, the rumble relay), the shaker's gate (never waiting, with its fallback and
the lights it writes itself), and what the window says.
Fakes only: a sysfs and /dev tree of the test's own, regular files for device nodes, a socket in tmp_path."""
import fcntl
import json
import os
import socket
import struct
import time
from pathlib import Path
from types import SimpleNamespace

import pytest

from oversteer import seat_shaker_gate as gate_mod
from oversteer import seat_shaker_process as sp
from oversteer.proxy import equipment as eqm
from oversteer.proxy import manager, shaker_broker as sb
from oversteer.proxy.spec import ProxySpec, SpecError, KIND_SHAKER
from tests.test_seat_shaker import FakeDev, _run_child, frame
from oversteer import seat_shaker as ss

DS4_NAME = 'Sony Computer Entertainment Wireless Controller'
DS4_HID, PRO_HID, WHEEL_HID = '0003:054C:05C4.01D1', '0003:057E:2009.01C7', '0003:046D:C24F.0016'


DS4_UNIQ, PRO_UNIQ = 'ac:fd:93:e8:4a:5f', '98:B6:E9:3F:DF:C8'


def shaker_spec(outputs=('hd', 'pad:' + DS4_NAME), pads=None, hd=(0x057e, 0x2009, PRO_UNIQ)):
    return eqm.build_shaker_spec(outputs, {DS4_NAME: (0x054c, 0x05c4, DS4_UNIQ)} if pads is None else pads, hd=hd)


def make_tree(tmp_path):
    """A sysfs with a DualShock 4 (pad, motion sensors, touchpad, light bar), a Switch Pro (pad, IMU, player LEDs) and a
    wheel, and a /dev of regular files."""
    sys, dev = tmp_path / 'sys', tmp_path / 'dev'
    (sys / 'class' / 'hidraw').mkdir(parents=True)
    (sys / 'class' / 'input').mkdir(parents=True)
    (dev / 'input').mkdir(parents=True)

    (sys / 'dev' / 'char').mkdir(parents=True)

    def hid(port, hid_name, vendor, product, name, hidraw, inputs, leds, minor, uniq='', top='usb1'):
        base = sys / 'devices' / top / port / hid_name
        (base / 'hidraw' / hidraw).mkdir(parents=True)
        (base / 'uevent').write_text('DRIVER=x\nHID_ID={}:0000{:04X}:0000{:04X}\nHID_NAME={}\n'.format(hid_name[:4], vendor, product, name))
        (base / 'hidraw' / hidraw / 'dev').write_text('235:{}\n'.format(minor))
        (base / 'hidraw' / hidraw / 'device').symlink_to(base)
        (sys / 'class' / 'hidraw' / hidraw).symlink_to(base / 'hidraw' / hidraw)
        (sys / 'dev' / 'char' / '235:{}'.format(minor)).symlink_to(base / 'hidraw' / hidraw)
        (dev / hidraw).write_text('')
        for index, (input_name, label, event) in enumerate(inputs):
            folder = base / 'input' / input_name
            (folder / 'id').mkdir(parents=True)
            (folder / event).mkdir()
            (folder / 'name').write_text(label + '\n')
            (folder / 'uniq').write_text(uniq + '\n')
            (sys / 'dev' / 'char' / '13:{}'.format(minor * 10 + index)).symlink_to(folder / event)
            (folder / 'id' / 'vendor').write_text('{:04x}\n'.format(vendor))
            (folder / 'id' / 'product').write_text('{:04x}\n'.format(product))
            (folder / event / 'dev').write_text('13:{}\n'.format(minor * 10 + index))
            (sys / 'class' / 'input' / event).symlink_to(folder / event)
            (dev / 'input' / event).write_text('')
        for led, maximum in leds:
            (base / 'leds' / led).mkdir(parents=True)
            (base / 'leds' / led / 'brightness').write_text('{}\n'.format(maximum))       # (lit, as the driver leaves it)
            (base / 'leds' / led / 'max_brightness').write_text('{}\n'.format(maximum))
        return base

    ds4 = hid('1-1.3', DS4_HID, 0x054c, 0x05c4, DS4_NAME, 'hidraw24',
              [('input102', DS4_NAME, 'event265'), ('input103', DS4_NAME + ' Motion Sensors', 'event266'),
               ('input104', DS4_NAME + ' Touchpad', 'event267')],
              [('input102:red', 255), ('input102:green', 255), ('input102:blue', 255), ('input102:global', 1)], 24, DS4_UNIQ)
    pro = hid('1-1.4', PRO_HID, 0x057e, 0x2009, 'Nintendo Co., Ltd. Pro Controller', 'hidraw22',
              [('input72', 'Nintendo Co., Ltd. Pro Controller', 'event264'),
               ('input73', 'Nintendo Co., Ltd. Pro Controller (IMU)', 'event263')],
              [(PRO_HID + ':green:player-{}'.format(i), 1) for i in (1, 2, 3, 4)] + [(PRO_HID + ':blue:player-5', 1)], 22, PRO_UNIQ)
    hid('1-1.1', WHEEL_HID, 0x046d, 0xc24f, 'G29 Wheel', 'hidraw3', [('input5', 'G29 Wheel', 'event25')],
        [(WHEEL_HID + '::RPM1', 1)], 3)
    return SimpleNamespace(sys=str(sys), dev=str(dev), ds4=ds4, pro=pro, hid=hid)


def leds(base):
    def value(path):
        for _ in range(200):                                         # (the daemon may be writing it this instant)
            text = path.read_text().strip()
            if text:
                return int(text)
            time.sleep(0.001)
        raise AssertionError("empty: {}".format(path))
    return {p.name.rsplit(':', 1)[1]: value(p / 'brightness') for p in sorted((base / 'leds').iterdir())}


def fake_open(node, base, sysroot, both=False):
    return os.open(node, os.O_WRONLY | os.O_CLOEXEC | os.O_APPEND)


def hd_packet(counter=0, body=b'\x00\x01\x40\x40' * 2):
    return (bytes((0x10, counter)) + body).ljust(49, b'\0')


@pytest.fixture
def rig(tmp_path):
    tree = make_tree(tmp_path)
    spec = shaker_spec()
    tree.path = str(tmp_path / 'shaker.sock')
    tree.changes = []
    tree.uid = os.getuid()
    tree.broker = sb.ShakerBroker(lambda: list(spec.sources.values()), path=tree.path, uids={0, os.getuid()},
                                  sysroot=tree.sys, devroot=tree.dev, opener=fake_open,
                                  on_change=lambda: tree.changes.append(1), peer_uid=lambda conn: tree.uid)
    tree.broker.start()
    yield tree
    tree.broker.stop()


def call(sock, request, raw=None):
    sock.send(raw if raw is not None else json.dumps(request).encode())
    data, anc, _flags, _addr = sock.recvmsg(4096, socket.CMSG_SPACE(4))
    fds = [struct.unpack('i', payload[:4])[0] for level, kind, payload in anc if kind == socket.SCM_RIGHTS]
    return (json.loads(data) if data else None), (fds[0] if fds else None)


def connect(path):
    sock = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    sock.settimeout(2.0)
    sock.connect(path)
    return sock


def wait_for(check, seconds=2.0):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if check():
            return True
        time.sleep(0.01)
    return check()


# -- the spec and the rules --

def test_shaker_spec_round_trip_and_what_it_refuses():
    spec = shaker_spec()
    assert spec.kind == KIND_SHAKER and spec.enabled and spec.identity is None
    assert {(s.vendor, s.product) for s in spec.sources.values()} == {(0x057e, 0x2009), (0x054c, 0x05c4)}
    again = ProxySpec.from_dict(json.loads(json.dumps(spec.to_dict())))
    assert again.kind == KIND_SHAKER and eqm.shaker_signature(again) == eqm.shaker_signature(spec)
    base = spec.to_dict()
    for extra in ({'identity': {'name': 'x'}}, {'passthrough': 'hd'}, {'mappings': [{'from': 'ABS_X', 'to': 'ABS_X'}]},
                  {'ff': {'source': 'hd'}}, {'capabilities': {'keys': ['BTN_SOUTH']}}):
        with pytest.raises(SpecError):
            ProxySpec.from_dict(dict(base, **extra))                 # never a virtual device
    with pytest.raises(SpecError):
        ProxySpec.from_dict(dict(base, sources={'x': {'match': {'name': 'anything'}}}))      # the rules need vendor:product
    with pytest.raises(SpecError):
        ProxySpec.from_dict(dict(base, kind='other'))


def test_which_outputs_are_hidden_and_absent_pads_are_carried():
    assert eqm.hidden_shaker_outputs(('pad:', 'hd', 'audio', 'pad:Foo')) == ('hd', 'pad:Foo')    # 'pad:' names no controller
    assert eqm.build_shaker_spec(('pad:', 'audio'), {'Foo': (1, 2, None)}) is None
    assert eqm.build_shaker_spec(('pad:G29 Wheel',), {}) is None                 # typed by hand, no rumble pad of that name
    assert eqm.build_shaker_spec(('hd',), {}) is None                            # no Switch Pro here, none known: later
    first = shaker_spec()
    assert {(s.vendor, s.uniq) for s in first.sources.values()} == {(0x054c, DS4_UNIQ), (0x057e, PRO_UNIQ)}
    unplugged = eqm.build_shaker_spec(('hd', 'pad:' + DS4_NAME), {}, previous=first)
    assert eqm.shaker_signature(unplugged) == eqm.shaker_signature(first)        # unplugging them asks for no install
    assert eqm.shaker_signature(None) == frozenset()
    odd = eqm.build_shaker_spec(('pad:Pad é',), {'Pad é': (0x1234, 0x5678, None)})   # a name the rules cannot carry
    assert [(s.vendor, s.product, s.name, s.uniq) for s in odd.sources.values()] == [(0x1234, 0x5678, None, None)]
    with pytest.raises(SpecError):                                   # a uniq goes into a rules file: plain characters only
        ProxySpec.from_dict(dict(first.to_dict(), sources={'x': {'match': {'vendor': '054c', 'product': '05c4',
                                                                          'uniq': 'aa:bb", RUN+="/bin/sh'}}}))
    from oversteer.proxy.spec import usable_uniq
    assert usable_uniq(DS4_UNIQ) and usable_uniq(PRO_UNIQ)
    assert not usable_uniq('000000000001') and not usable_uniq('') and not usable_uniq('00:00:00:00:00:00')


def test_shaker_spec_makes_no_virtual_device():
    spec = shaker_spec()
    m = manager.ProxyManager(dirs=[])
    m.specs = {spec.id: spec}
    assert m.enabled_specs() == []
    assert [s.vendor for s in manager.shaker_sources(m.specs)] == [0x057e, 0x054c]
    spec.enabled = False
    assert manager.shaker_sources(m.specs) == []


def test_hide_rules_cover_every_node_and_the_desktop():
    spec = shaker_spec()
    specs = {spec.id: spec}
    mode = manager.hide_rules(specs).splitlines()
    tag = manager.hide_rules(specs, 'TAG-="uaccess"', desktop=True).splitlines()
    for vendor, product, uniq in (('054c', '05c4', DS4_UNIQ), ('057e', '2009', PRO_UNIQ)):
        usb = 'ATTRS{{idVendor}}=="{}", ATTRS{{idProduct}}=="{}"'.format(vendor, product)
        hid = 'KERNELS=="*:{}:{}.*"'.format(vendor.upper(), product.upper())
        # the input nodes of that unit only: the pad, its touchpad, its motion sensors (they share the uniq)
        # (in both cases: a driver may spell the address differently over Bluetooth)
        unit = 'ATTRS{{id/vendor}}=="{}", ATTRS{{id/product}}=="{}", ATTRS{{uniq}}=="{}|{}"'.format(
            vendor, product, uniq.lower(), uniq.upper())
        assert 'SUBSYSTEM=="input", KERNEL=="event*|js*|mouse*", {}, MODE="0600", GROUP="root"'.format(unit) in mode
        assert 'SUBSYSTEM=="input", KERNEL=="event*|js*|mouse*", {}, TAG-="uaccess"'.format(unit) in tag
        assert 'SUBSYSTEM=="input", KERNEL=="event*", {}, ENV{{LIBINPUT_IGNORE_DEVICE}}="1"'.format(unit) in tag
        for match in (usb, hid):                                     # the raw node by model (by HID name too: Bluetooth)
            assert 'SUBSYSTEM=="hidraw", {}, MODE="0600", GROUP="root"'.format(match) in mode
            assert 'SUBSYSTEM=="hidraw", {}, TAG-="uaccess"'.format(match) in tag
            assert not any(line.startswith('SUBSYSTEM=="input"') and match in line for line in mode + tag)
    assert not any('LIBINPUT' in line for line in mode)
    # the lights: without an owner nobody's (the mode file, an install that does not know the user)
    assert not any('leds' in line for line in mode + tag)
    lit = manager.hide_rules(specs, 'TAG-="uaccess"', desktop=True, owner=1000).splitlines()
    # that unit's LEDs only, told by the address of the HID device's input devices, whichever appears first
    for hid, uniq in (('KERNELS=="*:054C:05C4.*"', DS4_UNIQ), ('KERNELS=="*:057E:2009.*"', PRO_UNIQ)):
        mine = "grep -qixF -e {} /sys$devpath/../../input/input*/uniq".format(uniq)
        assert ('SUBSYSTEM=="leds", ACTION=="add", {}, RUN+="/bin/sh -c \'{} && echo 0 > /sys$devpath/brightness\'"'
                .format(hid, mine)) in lit                           # out when it appears
        assert ('SUBSYSTEM=="leds", ACTION!="remove", {}, RUN+="/bin/sh -c \'{} && chown 1000 /sys$devpath/brightness\'"'
                .format(hid, mine)) in lit
        unit = 'SUBSYSTEM=="input", KERNEL=="input*", {}, ATTR{{uniq}}=="{}|{}"'.format(hid, uniq.lower(), uniq.upper())
        pads = '/sys$devpath/../../leds/*/brightness'
        assert '{}, ACTION=="add", RUN+="/bin/sh -c \'for f in {}; do echo 0 > $$f; done\'"'.format(unit, pads) in lit
        assert '{}, ACTION!="remove", RUN+="/bin/sh -c \'chown 1000 {}\'"'.format(unit, pads) in lit
    assert sum('leds' in line for line in lit) == 8 and not any('ATTR{brightness}' in line for line in lit)
    bare = shaker_spec(pads={DS4_NAME: (0x054c, 0x05c4, None)}, hd=None)          # a unit without an address: the model's
    lit = manager.hide_rules({bare.id: bare}, 'TAG-="uaccess"', owner=1000).splitlines()
    assert 'SUBSYSTEM=="leds", ACTION=="add", KERNELS=="*:054C:05C4.*", ATTR{brightness}="0"' in lit
    assert 'SUBSYSTEM=="leds", ACTION!="remove", KERNELS=="*:054C:05C4.*", RUN+="/bin/chown 1000 /sys$devpath/brightness"' in lit
    for owner in (0, None, True, '1000; rm -rf /', -1):              # never root's, never anything but a uid
        assert 'leds' not in manager.hide_rules(specs, 'TAG-="uaccess"', owner=owner)
    spec.enabled = False
    assert '054c' not in manager.hide_rules(specs)


def test_hide_rules_take_the_whole_model_where_a_unit_has_no_uniq():
    spec = shaker_spec(pads={DS4_NAME: (0x054c, 0x05c4, None)}, hd=(0x057e, 0x2009, None))
    specs = {spec.id: spec}
    mode = manager.hide_rules(specs).splitlines()
    tag = manager.hide_rules(specs, 'TAG-="uaccess"', desktop=True).splitlines()
    for match in ('ATTRS{idVendor}=="054c", ATTRS{idProduct}=="05c4"', 'KERNELS=="*:054C:05C4.*"'):
        assert 'SUBSYSTEM=="input", KERNEL=="event*|js*|mouse*", {}, MODE="0600", GROUP="root"'.format(match) in mode
        assert 'SUBSYSTEM=="hidraw", {}, MODE="0600", GROUP="root"'.format(match) in mode
        assert 'SUBSYSTEM=="input", KERNEL=="event*", {}, ENV{{LIBINPUT_IGNORE_DEVICE}}="1"'.format(match) in tag
    assert not any('uniq' in line for line in mode)
    assert eqm.shaker_hides_model(spec, 0x054c, 0x05c4) == 'all'                 # the Devices tab: "hides every <model>"
    assert eqm.shaker_hides_model(shaker_spec(), 0x054c, 0x05c4) == 'raw'        # units named: the others lose the raw node
    assert eqm.shaker_hides_model(spec, 0x046d, 0xc24f) is None and eqm.shaker_hides_model(None, 1, 2) is None
    # two of a model, one without a uniq: the model as a whole
    a = shaker_spec().to_dict()
    a['sources']['other'] = {'match': {'vendor': '054c', 'product': '05c4', 'name': '^Other$'}}
    mixed = ProxySpec.from_dict(a)
    assert {(v, p): u for v, p, _l, _k, u in manager.hidden_sources({mixed.id: mixed})}[(0x054c, 0x05c4)] is None


def test_a_proxy_source_gets_no_desktop_rule_and_the_shaker_entry_wins():
    from tests.test_combine_shaker import dev, WHEEL, PAD
    combined = eqm.build_combined_spec(dev(**WHEEL), [dev(**PAD)])
    combined = ProxySpec.from_dict(combined.to_dict())
    combined.enabled = True
    text = manager.hide_rules({combined.id: combined}, 'TAG-="uaccess"', desktop=True)
    assert '046d' in text and 'LIBINPUT' not in text and 'mouse*' not in text       # a combined source: the desktop keeps it
    assert 'SUBSYSTEM=="input", KERNEL=="event*|js*", ATTRS{idVendor}=="046d", ATTRS{idProduct}=="c24f", TAG-="uaccess"' in text
    both = {combined.id: combined, 'seat-shaker': shaker_spec(('hd',))}
    text = manager.hide_rules(both, 'TAG-="uaccess"', shaker=('hd',), desktop=True)
    assert text.count('ENV{LIBINPUT_IGNORE_DEVICE}') == 1 and '046d' in text
    kinds = {(v, p): (kind, uniqs) for v, p, _label, kind, uniqs in manager.hidden_sources(both, ('hd',))}
    assert kinds[(0x057e, 0x2009)] == (KIND_SHAKER, (PRO_UNIQ,))     # the app's pruned set: hidden as the shaker's unit
    kinds = {(v, p): (kind, uniqs) for v, p, _label, kind, uniqs in manager.hidden_sources(both)}
    assert kinds[(0x057e, 0x2009)] == (KIND_SHAKER, None)            # a proxy that lists the model too: the whole model


def test_rules_file_order():
    tag, mode = os.path.basename(manager.HIDE_TAG_RULES_FILE), os.path.basename(manager.HIDE_RULES_FILE)
    # after everything that tags a pad for the user (70-uaccess: ID_INPUT_JOYSTICK; 60-steam-input; game-devices-udev's
    # 71-*-controllers), before logind applies the tags; the mode after every other rule
    assert '70-uaccess.rules' < '71-sony-controllers.rules' < '71-xbox-controllers.rules' < tag < '73-seat-late.rules'
    assert mode > '99-steam.rules' and manager.HIDE_TAG_RULES_FILE not in manager.STALE_RULES_FILES
    assert '/etc/udev/rules.d/71-oversteer-proxy-hide.rules' in manager.STALE_RULES_FILES


def test_the_service_may_reach_hidraw_and_writes_only_the_hid_drivers_bind_files_under_sys():
    from oversteer.proxy import install
    unit = install.UNIT_TEMPLATE
    assert 'DeviceAllow=char-hidraw rw' in unit
    # /sys is read-only for the daemon but for the HID drivers' folder (a hung Switch Pro is rebound: sb.rebind); the
    # lights are the shaker process's (a udev rule gives them to it)
    assert 'ProtectKernelTunables=yes' in unit
    assert [line for line in unit.splitlines() if '/sys' in line and not line.startswith('#')] == [
        'ReadWritePaths=-/sys/bus/hid/drivers']
    assert 'CapabilityBoundingSet=CAP_CHOWN CAP_DAC_OVERRIDE\n' in unit
    assert 'proxy/shaker_broker.py' in install.DAEMON_FILES
    import ast
    import inspect
    tree = ast.parse(inspect.getsource(sb))                          # the daemon's copy has no GUI modules: stdlib only
    assert not [n for n in ast.walk(tree) if isinstance(n, ast.ImportFrom)]
    source = inspect.getsource(sb)
    assert "'w')" not in source and 'write_lights' not in source     # it writes no file under /sys but those two:
    assert source.count('os.write(') == 1 and "for step in ('unbind', 'bind'):" in source


# -- what the daemon finds --

def test_scan_finds_only_shaker_devices_with_all_their_nodes(tmp_path):
    tree = make_tree(tmp_path)
    found = {d.name: d for d in sb.scan(list(shaker_spec().sources.values()), tree.sys, tree.dev)}
    assert set(found) == {DS4_NAME, 'Nintendo Co., Ltd. Pro Controller'}
    d = tree.dev
    assert found[DS4_NAME].nodes == {d + '/hidraw24': 'hidraw', d + '/input/event265': 'event', d + '/input/event266': 'event',
                                     d + '/input/event267': 'event'}
    assert found[DS4_NAME].base == str(tree.ds4) and found[DS4_NAME].uniqs == {DS4_UNIQ}
    assert set(found[DS4_NAME].leds) == {'red', 'green', 'blue', 'global'}
    assert set(found['Nintendo Co., Ltd. Pro Controller'].nodes) == {d + '/hidraw22', d + '/input/event264', d + '/input/event263'}
    assert sb.scan([], tree.sys, tree.dev) == []
    other = eqm.build_shaker_spec(('pad:Some Other Pad',), {'Some Other Pad': (0x054c, 0x05c4, None)})
    assert sb.scan(list(other.sources.values()), tree.sys, tree.dev) == []       # same ids, another name: not it
    second = eqm.build_shaker_spec(('pad:' + DS4_NAME,), {DS4_NAME: (0x054c, 0x05c4, 'aa:bb:cc:dd:ee:ff')})
    assert sb.scan(list(second.sources.values()), tree.sys, tree.dev) == []      # the same model, another unit: not it


def test_virtual_devices_are_never_controllers_but_bluetooth_ones_are(tmp_path):
    """A uinput device can carry any vendor, product, name and uniq, and a user program may make one: it is never a
    seat-shaker controller, and it does not drag the other virtual devices in with it. A Bluetooth controller through
    BlueZ's userspace HID is one (a bus 0005 HID directory directly under /sys/devices/virtual/misc/uhid), on its own
    HID directory like any other."""
    tree = make_tree(tmp_path)
    sys = tmp_path / 'sys'
    virtual = sys / 'devices' / 'virtual' / 'input'

    def uinput(index, event, name, vendor, product, uniq=''):
        folder = virtual / 'input{}'.format(index)
        (folder / 'id').mkdir(parents=True)
        (folder / event).mkdir()
        (folder / 'name').write_text(name + '\n')
        (folder / 'uniq').write_text(uniq + '\n')
        (folder / 'id' / 'vendor').write_text('{:04x}\n'.format(vendor))
        (folder / 'id' / 'product').write_text('{:04x}\n'.format(product))
        (folder / event / 'dev').write_text('13:{}\n'.format(index))
        (sys / 'class' / 'input' / event).symlink_to(folder / event)
        (sys / 'dev' / 'char' / '13:{}'.format(index)).symlink_to(folder / event)
        (tmp_path / 'dev' / 'input' / event).write_text('')
    uinput(1, 'event900', 'Nintendo Co., Ltd. Pro Controller', 0x057e, 0x2009, PRO_UNIQ)    # the impostor, sorting first
    uinput(2, 'event262', 'Logitech G29 Driving Force Racing Wheel', 0x046d, 0xc24f)      # the proxy's virtual wheel
    uinput(3, 'event300', 'remapper keyboard', 0x0001, 0x0001)
    # the DualShock over Bluetooth (BlueZ's uhid): the same unit, its address in the other case
    blue = tree.hid('uhid', '0005:054C:05C4.0012', 0x054c, 0x05c4, DS4_NAME, 'hidraw90',
                    [('input950', DS4_NAME, 'event950'), ('input951', DS4_NAME + ' Touchpad', 'event951')],
                    [('input950:red', 255), ('input950:green', 255), ('input950:blue', 255), ('input950:global', 1)],
                    90, DS4_UNIQ.upper(), top='virtual/misc')
    # uhid devices that are not that: a USB-bus one, one a level down, one beside the uhid folder
    usb_bus = tree.hid('uhid', '0003:057E:2009.0001', 0x057e, 0x2009, 'Nintendo Co., Ltd. Pro Controller', 'hidraw92',
                       [('input970', 'Nintendo Co., Ltd. Pro Controller', 'event970')], [], 92, PRO_UNIQ, top='virtual/misc')
    deeper = tree.hid('uhid/0005:0001:0001.0002', '0005:057E:2009.0003', 0x057e, 0x2009, 'Nintendo Co., Ltd. Pro Controller',
                      'hidraw93', [('input980', 'Nintendo Co., Ltd. Pro Controller', 'event980')], [], 93, PRO_UNIQ,
                      top='virtual/misc')
    beside = tree.hid('other', '0005:057E:2009.0004', 0x057e, 0x2009, 'Nintendo Co., Ltd. Pro Controller', 'hidraw94',
                      [('input990', 'Nintendo Co., Ltd. Pro Controller', 'event990')], [], 94, PRO_UNIQ, top='virtual/misc')
    # a HID-named directory whose uevent says otherwise, and an xpad-type pad with no HID device
    liar = tree.hid('1-1.9', '0003:057E:2009.0BAD', 0x1234, 0x5678, 'x', 'hidraw91', [('input960', 'x', 'event960')], [], 91)
    spec = shaker_spec()
    hd_only = [s for s in spec.sources.values() if s.key == 'hd']
    for sources in (list(spec.sources.values()), [SimpleNamespace(vendor=0x057e, product=0x2009, name=None)], hd_only):
        found = sb.scan(sources, tree.sys, tree.dev)
        nodes = {n for d in found for n in d.nodes}
        assert not {tree.dev + '/input/' + e for e in ('event900', 'event262', 'event300', 'event960', 'event970',
                                                       'event980', 'event990')} & nodes
        assert not {tree.dev + '/hidraw' + n for n in ('91', '92', '93', '94')} & nodes
        assert all(d.base in (str(tree.ds4), str(tree.pro), str(blue)) for d in found)       # each its own HID directory
    found = {d.base: d for d in sb.scan(list(spec.sources.values()), tree.sys, tree.dev)}
    assert set(found[str(blue)].nodes) == {tree.dev + n for n in ('/hidraw90', '/input/event950', '/input/event951')}
    assert set(found[str(blue)].leds) == {'red', 'green', 'blue', 'global'}
    assert sb.hid_base(str(blue), tree.sys) == (0x054c, 0x05c4)
    for refused in (usb_bus, deeper, beside, sys / 'devices' / 'virtual' / 'misc' / 'uhid'):
        assert sb.hid_base(str(refused), tree.sys) is None
    assert sb.hid_base(str(sys / 'devices' / 'virtual'), tree.sys) is None
    assert sb.hid_base(str(liar), tree.sys) is None
    assert sb.hid_base(str(tree.pro), tree.sys) == (0x057e, 0x2009)
    broker = sb.ShakerBroker(lambda: list(spec.sources.values()), path=str(tmp_path / 'v.sock'), uids={os.getuid()},
                             sysroot=tree.sys, devroot=tree.dev, opener=fake_open)
    broker.start()
    try:
        sock = connect(broker.path)
        for node in ('event900', 'event262', 'event300', 'event970', 'event980', 'event990'):
            assert call(sock, {'op': 'open', 'node': tree.dev + '/input/' + node}) == (
                {'ok': False, 'error': 'not a seat-shaker device'}, None)
        listed = call(sock, {'op': 'list'})[0]['nodes']
        assert tree.dev + '/input/event900' not in listed and tree.dev + '/input/event950' in listed
        answer, fd = call(sock, {'op': 'open', 'node': tree.dev + '/input/event950'})      # the Bluetooth pad is served
        assert answer == {'ok': True} and fd is not None
        os.close(fd)
        assert call(sock, {'op': 'open', 'node': tree.dev + '/hidraw90'})[0]['ok'] is False       # (a DualShock's raw node: never)
        sock.close()
    finally:
        broker.stop()
    # and the app never asks to hide one: nothing for a virtual pad, nothing for a pad without a HID device
    root = str(sys / 'class' / 'input')
    assert sp.node_ids(tree.dev + '/input/event900', root) is None
    assert sp.node_ids(tree.dev + '/input/event970', root) is None
    assert sp.node_ids(tree.dev + '/input/event950', root) == (0x054c, 0x05c4, DS4_UNIQ.upper())      # over Bluetooth: it can
    assert sp.node_ids(tree.dev + '/input/event265', root) == (0x054c, 0x05c4, DS4_UNIQ)


def test_open_checked_is_write_only_and_wants_that_controllers_character_device(tmp_path):
    info = os.stat('/dev/null')
    where = os.path.realpath('/sys/dev/char/{}:{}'.format(os.major(info.st_rdev), os.minor(info.st_rdev)))
    fd = sb._open_checked('/dev/null', os.path.dirname(where))
    try:
        assert fcntl.fcntl(fd, fcntl.F_GETFL) & os.O_ACCMODE == os.O_WRONLY
        assert fcntl.fcntl(fd, fcntl.F_GETFD) & fcntl.FD_CLOEXEC
    finally:
        os.close(fd)
    before = set(os.listdir('/proc/self/fd'))
    with pytest.raises(PermissionError):                             # the node number now belongs to another device
        sb._open_checked('/dev/null', '/sys/devices/pci0000:00/usb1/1-1/0003:054C:05C4.0001')
    with pytest.raises(PermissionError):
        sb._open_checked('/dev/null', where)                         # (under the controller's directory, not the directory)
    with pytest.raises(PermissionError):
        sb._open_checked('/dev/null', where[:-1])                    # (a name that only starts the same)
    plain = tmp_path / 'hidraw9'
    plain.write_text('')
    with pytest.raises(PermissionError):
        sb._open_checked(str(plain), str(tmp_path))                  # not a character device
    link = tmp_path / 'hidraw8'
    link.symlink_to('/dev/null')
    with pytest.raises(OSError):
        sb._open_checked(str(link), os.path.dirname(where))          # a link is not followed
    assert set(os.listdir('/proc/self/fd')) == before                # every refusal closed what it opened


# -- the channel --

def test_socket_is_the_owners_alone(rig):
    assert os.stat(rig.path).st_mode & 0o777 == 0o600


def test_list_open_and_refusals(rig):
    sock = connect(rig.path)
    answer, fd = call(sock, {'op': 'list', 'id': 7})
    assert answer['ok'] and answer['id'] == 7 and fd is None         # the request's id comes back
    assert set(answer['nodes']) == {rig.dev + n for n in ('/hidraw22', '/hidraw24', '/input/event263', '/input/event264',
                                                          '/input/event265', '/input/event266', '/input/event267')}
    answer, fd = call(sock, {'op': 'open', 'node': rig.dev + '/input/event265'})
    assert answer == {'ok': True} and fd is not None
    os.write(fd, b'effect')
    os.close(fd)
    assert open(rig.dev + '/input/event265', 'rb').read() == b'effect'           # the shaker writes to the pad itself
    for node in (rig.dev + '/hidraw3', rig.dev + '/input/event25', '/etc/passwd', rig.dev + '/input/../hidraw22', None, 7):
        answer, fd = call(sock, {'op': 'open', 'node': node})                    # the wheel, any other path
        assert answer == {'ok': False, 'error': 'not a seat-shaker device'} and fd is None
    assert call(sock, {'op': 'lights', 'node': rig.dev + '/hidraw22', 'on': True})[0] == {'ok': False, 'error': 'unknown request'}
    assert call(sock, {'op': 'read', 'node': rig.dev + '/hidraw22'})[0] == {'ok': False, 'error': 'unknown request'}
    assert call(sock, None, raw=b'not json')[0]['ok'] is False
    assert call(sock, None, raw=b'[1]')[0]['ok'] is False
    assert call(sock, {'op': 'list'})[0]['ok']                       # (and it still answers)
    sock.close()


def test_a_raw_hid_node_is_never_handed_over(rig):
    """hidraw's ioctls ignore the open mode (feature reports: a DualShock's link key): the DualShock's raw node is
    refused, the Switch Pro's is kept by the daemon behind a relay that passes HD rumble packets and nothing else."""
    sock = connect(rig.path)
    assert call(sock, {'op': 'open', 'node': rig.dev + '/hidraw24'}) == (
        {'ok': False, 'error': 'a raw HID node is not handed over'}, None)
    answer, fd = call(sock, {'op': 'open', 'node': rig.dev + '/hidraw22'})
    assert answer == {'ok': True, 'relay': True}
    import stat
    assert stat.S_ISSOCK(os.fstat(fd).st_mode)                       # a socket to the relay, not the device
    good, good2 = hd_packet(1), hd_packet(2, b'\x04\x80\x62\x48' * 2)
    os.write(fd, good)
    assert wait_for(lambda: open(rig.dev + '/hidraw22', 'rb').read() == good)
    relay = rig.broker._relays[0]
    for count, bad in enumerate((b'\x01' + good[1:],               # a subcommand report (LEDs, flash)
                                 b'\x80\x05' + bytes(47),          # a USB command
                                 good[:48], good + b'\0',           # the wrong length
                                 good[:10] + b'\x01' + good[11:],   # something after the actuators' bytes
                                 bytes((0x10, 0x10)) + good[2:]), 1):     # a packet number out of range
        os.write(fd, bad)
        assert wait_for(lambda: relay.refused == count)
    os.write(fd, good2)
    assert wait_for(lambda: relay.sent == 2)
    assert open(rig.dev + '/hidraw22', 'rb').read() == good + good2  # nothing else reached the controller
    assert sb.hd_packet_ok(good) and not sb.hd_packet_ok(b'\x01' + good[1:])
    from oversteer import seat_shaker_hd as hd
    assert sb.hd_packet_ok(hd.packet(15, (160.0, 0.5, 320.0, 0.5), (160.0, 1.0, 320.0, 1.0)))     # what the shaker sends
    assert (sb.HD_REPORT, sb.HD_PACKET_LEN, sb.HD_ID) == (hd.REPORT_RUMBLE, hd.PACKET_LEN, (hd.VENDOR, hd.PRODUCT))
    os.close(fd)                                                     # the shaker closes: the relay ends, the node is closed
    assert wait_for(lambda: relay.done)
    sock.close()


def test_relay_tells_the_shaker_when_the_controller_is_gone_and_keeps_only_the_newest():
    import threading
    written, gate, fail = [], threading.Event(), []

    def writer(fd, data):
        gate.wait(2.0)
        if fail:
            raise OSError(19, 'No such device')
        written.append(data)
        return len(data)
    r, w = os.pipe()
    relay = sb.HdRelay(w, '/dev/hidraw22', writer=writer)
    theirs = os.dup(relay.theirs.fileno())
    relay.start()
    os.write(theirs, hd_packet(0))
    time.sleep(0.05)                                                 # the writer is in the device with packet 0
    for n in range(1, 9):
        os.write(theirs, hd_packet(n))
    gate.set()
    assert wait_for(lambda: len(written) == 2)
    assert [p[1] for p in written] == [0, 8]                         # what queued behind the slow write: the newest only
    fail.append(1)                                                   # unplugged
    os.write(theirs, hd_packet(9))
    assert wait_for(lambda: relay.done)
    with pytest.raises(OSError):
        os.write(theirs, hd_packet(10))                              # as a write to the unplugged node would fail
    os.close(theirs)
    os.close(r)


def test_relay_adds_little_to_a_packet(rig):
    """The relay's cost per packet, measured: the time from the shaker's write to the daemon's write to the node."""
    stamps = []
    relay_writer = lambda fd, data: stamps.append(time.perf_counter()) or len(data)       # noqa: E731
    r, w = os.pipe()
    relay = sb.HdRelay(w, '/dev/hidraw22', writer=relay_writer)
    theirs = os.dup(relay.theirs.fileno())
    relay.start()
    delays = []
    for n in range(100):
        sent = time.perf_counter()
        os.write(theirs, hd_packet(n & 15))
        assert wait_for(lambda: len(stamps) == n + 1, 1.0)
        delays.append(stamps[-1] - sent)
        time.sleep(sb.HD_GAP + 0.002)                                # (a packet per gap, as the shaker sends them)
    os.close(theirs)
    os.close(r)
    delays.sort()
    print("HD relay delay: median {:.0f} us, 95 % {:.0f} us, max {:.0f} us".format(
        delays[50] * 1e6, delays[95] * 1e6, delays[-1] * 1e6))
    assert delays[50] < 0.002                                        # a 20 ms period: a tenth of it


def test_relay_keeps_the_drivers_gap_and_writes_silence_when_the_shaker_is_gone():
    stamps, written = [], []
    relay_writer = lambda fd, data: (stamps.append(time.perf_counter()), written.append(data)) and len(data)   # noqa: E731
    r, w = os.pipe()
    relay = sb.HdRelay(w, '/dev/hidraw22', writer=relay_writer)
    theirs = os.dup(relay.theirs.fileno())
    relay.start()
    body = b'\x00\x01\x60\x60' * 2
    for n in range(40):                                              # every 5 ms, four times the driver's rate
        os.write(theirs, hd_packet(n & 15, body))
        time.sleep(0.005)
    assert wait_for(lambda: relay.sent + relay.late == 40)
    gaps = [b - a for a, b in zip(stamps, stamps[1:])]
    assert min(gaps) >= sb.HD_GAP - 1e-4 and 8 <= relay.sent <= 12   # the newest one each gap, the others replaced
    assert relay.late == 40 - relay.sent
    os.close(theirs)                                                 # the shaker killed mid-play: no silence of its own
    assert wait_for(lambda: relay.done)
    assert written[-2:] == [sb.HD_SILENCE, sb.HD_SILENCE] and sb.hd_packet_ok(sb.HD_SILENCE)
    from oversteer import seat_shaker_hd as hd
    assert sb.HD_SILENCE == hd.packet(0) and sb.HD_GAP == hd.PERIOD  # the shaker sends at the gap the relay keeps
    os.close(r)


def _hung_relay(reports, on_hang, clock=time.monotonic):
    """A watched relay on a socket pair standing in for the node: `reports` writes what the controller sends."""
    node, far = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    node.setblocking(False)
    relay = sb.HdRelay(os.dup(node.fileno()), '/dev/hidraw22', writer=lambda fd, data: len(data), watch=True,
                       on_hang=on_hang, base='base', clock=clock)
    node.close()
    return relay, far


def test_relay_reads_input_reports_and_calls_a_silent_controller_hung(monkeypatch):
    monkeypatch.setattr(sb, 'HANG_S', 0.3)
    hung = []
    relay, far = _hung_relay(None, hung.append)
    theirs = os.dup(relay.theirs.fileno())
    relay.start()
    end = time.monotonic() + 0.8
    while time.monotonic() < end:                                    # a report every 15 ms: alive, well past HANG_S
        far.send(b'\x30' + bytes(48))
        os.write(theirs, hd_packet(0))
        time.sleep(0.015)
    assert not relay.done and not hung and relay.reports > 30 and relay.sent > 20
    assert wait_for(lambda: relay.done, 1.0)                         # then nothing: HANG_S later it is hung
    assert relay.hung and hung == [relay]
    with pytest.raises(OSError):
        os.write(theirs, hd_packet(1))                               # the shaker learns as from an unplugged controller
    os.close(theirs)
    far.close()


def _bind_files(tree, base, driver='nintendo'):
    folder = Path(tree.sys) / 'bus' / 'hid' / 'drivers' / driver
    folder.mkdir(parents=True, exist_ok=True)
    (folder / 'bind').write_text('')
    (folder / 'unbind').write_text('')
    (folder / base.name).symlink_to(base)
    (base / 'driver').symlink_to(folder)
    return folder


def test_rebind_writes_that_one_device_to_its_drivers_unbind_and_bind(tmp_path):
    tree = make_tree(tmp_path)
    folder = _bind_files(tree, tree.pro)
    pauses = []
    sb.rebind(str(tree.pro), tree.sys, sleep=pauses.append)
    assert (folder / 'unbind').read_text() == PRO_HID and (folder / 'bind').read_text() == PRO_HID
    assert pauses == [sb.REBIND_PAUSE]
    other = _bind_files(tree, tree.ds4, 'playstation')               # never another driver's device
    with pytest.raises(PermissionError):
        sb.rebind(str(tree.ds4), tree.sys, sleep=pauses.append)
    assert (other / 'unbind').read_text() == '' and len(pauses) == 1
    (folder / PRO_HID).unlink()                                      # nor one the driver does not list
    with pytest.raises(PermissionError):
        sb.rebind(str(tree.pro), tree.sys, sleep=pauses.append)


def test_a_hung_controller_is_rebound_only_when_hidden_and_not_twice_in_a_row(tmp_path, caplog):
    tree = make_tree(tmp_path)
    spec = shaker_spec()
    now, hidden, rebound = [1000.0], [False], []
    broker = sb.ShakerBroker(lambda: list(spec.sources.values()), path=str(tmp_path / 's.sock'), sysroot=tree.sys,
                             devroot=tree.dev, opener=fake_open, hidden=lambda dev: hidden[0],
                             rebinder=lambda base, sysroot: rebound.append(base), clock=lambda: now[0])
    relay = SimpleNamespace(node=tree.dev + '/hidraw22', base=str(tree.pro), started=990.0, sent=500, late=3, reports=640)
    with caplog.at_level('WARNING'):
        assert not broker.recover(relay) and not rebound             # a node open to others: a game could read it
        assert 'not hidden' in caplog.text and '500 packets written' in caplog.text
        hidden[0] = True
        assert broker.recover(relay) and rebound == [str(tree.pro)] and broker.rebinds == 1
        now[0] += sb.REBIND_EVERY - 1.0
        assert not broker.recover(relay) and len(rebound) == 1       # again at once: left alone
        now[0] += 2.0
        assert broker.recover(relay) and len(rebound) == 2
    # a write that fails with no report for HANG_S is a hang too (the OUT side dies first); with reports it is not
    for third in range(2):
        now[0] += sb.REBIND_EVERY + 1.0
        assert broker.recover(relay) == (third == 0)                 # the third rebind in a row, then no more
    assert len(rebound) == 3 and 'left alone until it is unplugged' in caplog.text
    now[0] += sb.REBIND_EVERY + 1.0
    played = SimpleNamespace(**dict(relay.__dict__, started=now[0] - sb.REBIND_HEALTHY - 1.0))
    assert broker.recover(played) and len(rebound) == 4              # it played a long while since: counted afresh
    broker._rebinds.clear()
    # another device under that node's name by now, or the DualShock: never
    assert not broker.recover(SimpleNamespace(**dict(relay.__dict__, base='/sys/devices/elsewhere')))
    assert not broker.recover(SimpleNamespace(node=tree.dev + '/hidraw24', base=str(tree.ds4), started=0.0, sent=0, late=0, reports=0))
    # a probe under way (no input device yet) is silent too: not hung
    now[0] += 2 * sb.REBIND_EVERY
    import shutil
    shutil.rmtree(tree.pro / 'input')
    assert not broker.recover(relay) and len(rebound) == 4


def test_after_a_rebind_the_new_nodes_are_checked_hidden_and_an_old_unit_is_said(tmp_path, caplog, monkeypatch):
    tree = make_tree(tmp_path)
    spec = shaker_spec()
    hidden = [True]

    def refused(base, sysroot):
        raise OSError(30, 'Read-only file system')
    broker = sb.ShakerBroker(lambda: list(spec.sources.values()), path=str(tmp_path / 's.sock'), sysroot=tree.sys,
                             devroot=tree.dev, opener=fake_open, hidden=lambda dev: hidden[0], rebinder=refused)
    relay = SimpleNamespace(node=tree.dev + '/hidraw22', base=str(tree.pro), started=0.0, sent=1, late=0, reports=0)
    with caplog.at_level('INFO'):
        assert not broker.recover(relay)                             # the unit from before this: /sys read-only
        assert 'install it again' in caplog.text and broker.rebinds == 0
        assert broker.check_hidden(str(tree.pro)) and 'is back and hidden' in caplog.text
        hidden[0] = False
        assert not broker.check_hidden(str(tree.pro)) and 'open to others' in caplog.text
        assert not broker.check_hidden('/sys/devices/gone') and 'did not come back' in caplog.text
    # what "hidden" is: every node root's alone (the tests' files are the user's, so never here)
    dev = next(d for d in sb.scan(list(spec.sources.values()), tree.sys, tree.dev) if d.base == str(tree.pro))
    assert not sb.nodes_hidden(dev)
    # its js and mouse nodes count too (found, never served)
    (tree.pro / 'input' / 'input72' / 'js3').mkdir()
    (tree.pro / 'input' / 'input72' / 'mouse2').mkdir()
    dev = next(d for d in sb.scan(list(spec.sources.values()), tree.sys, tree.dev) if d.base == str(tree.pro))
    assert dev.others == {tree.dev + '/input/js3', tree.dev + '/input/mouse2'} and not set(dev.nodes) & dev.others
    real = os.stat
    seen = []
    monkeypatch.setattr(sb.os, 'stat', lambda path: seen.append(path) or SimpleNamespace(st_uid=0, st_mode=0o020600 if 'js3' not in path else 0o020660))
    assert not sb.nodes_hidden(dev) and tree.dev + '/input/mouse2' in seen      # one js node open to a group: not hidden
    monkeypatch.setattr(sb.os, 'stat', lambda path: SimpleNamespace(st_uid=0, st_mode=0o020600))
    assert sb.nodes_hidden(dev)
    monkeypatch.setattr(sb.os, 'stat', real)
    # the daemon says whether it may write the bind file (the unit's ReadWritePaths), and the status carries it
    assert sb.can_rebind(tree.sys) == (False, tree.sys + '/bus/hid/drivers')      # (no such folder here)
    _bind_files(tree, tree.pro)
    assert sb.can_rebind(tree.sys) == (True, tree.sys + '/bus/hid/drivers/nintendo/bind') and broker.status()['rebind'] is True


def test_a_failed_write_with_no_reports_is_a_hang_and_bluetooth_gets_no_relay(rig, monkeypatch):
    monkeypatch.setattr(sb, 'HANG_S', 0.2)
    hung = []

    def writer(fd, data):
        time.sleep(0.3)                                              # the write itself hangs, then fails
        raise OSError(110, 'Connection timed out')
    node, far = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    node.setblocking(False)
    relay = sb.HdRelay(os.dup(node.fileno()), '/dev/hidraw22', writer=writer, watch=True, on_hang=hung.append, base='base')
    node.close()
    theirs = os.dup(relay.theirs.fileno())
    relay.start()
    os.write(theirs, hd_packet(0))
    assert wait_for(lambda: relay.done) and relay.hung and hung == [relay]
    alive = sb.HdRelay(os.pipe()[1], '/dev/hidraw22', writer=lambda fd, data: 0, watch=False, on_hang=hung.append)
    theirs2 = os.dup(alive.theirs.fileno())
    alive.start()
    os.write(theirs2, hd_packet(0))
    assert wait_for(lambda: alive.done) and not alive.hung and len(hung) == 1      # a short write alone: the node failed
    for fd in (theirs, theirs2):
        os.close(fd)
    far.close()
    # over Bluetooth (bus 0005) the raw node is not relayed: the shaker plays FF_RUMBLE there
    sock = connect(rig.path)
    monkeypatch.setattr(sb.os.path, 'basename', lambda path, real=os.path.basename: real(path).replace('0003:057E', '0005:057E'))
    answer, fd = call(sock, {'op': 'open', 'node': rig.dev + '/hidraw22'})
    assert answer == {'ok': False, 'error': "HD rumble is relayed over USB only"} and fd is None
    sock.close()


def test_requests_are_answered_from_the_kept_list(rig, monkeypatch):
    scans = []
    real = sb.scan
    monkeypatch.setattr(sb, 'scan', lambda *a, **kw: scans.append(1) or real(*a, **kw))
    sock = connect(rig.path)
    for _ in range(20):
        call(sock, {'op': 'list'})
        os.close(call(sock, {'op': 'open', 'node': rig.dev + '/input/event264'})[1])
    assert scans == []                                               # no sysfs walk per request
    call(sock, {'op': 'open', 'node': rig.dev + '/input/event999'})
    assert scans == [1]                                              # a node it does not know: one fresh look
    monkeypatch.setattr(sb, 'SWEEPS', (0.01,))
    rig.broker.poke()                                                # a udev event
    assert wait_for(lambda: len(scans) == 2)
    sock.close()
    assert len(scans) == 2                                           # (a client going is no scan either)


def test_a_node_that_cannot_be_opened_is_an_error_not_a_descriptor(rig):
    rig.broker._opener = sb._open_checked                            # the real check on the fake tree: regular files
    sock = connect(rig.path)
    answer, fd = call(sock, {'op': 'open', 'node': rig.dev + '/hidraw22'})
    assert answer['ok'] is False and answer['error'].startswith('cannot open') and fd is None
    sock.close()


def test_another_user_is_turned_away(rig):
    rig.uid = 4242
    sock = connect(rig.path)
    try:
        sock.send(json.dumps({'op': 'list'}).encode())
        assert sock.recv(4096) == b''                                # closed, nothing answered
    except ConnectionError:
        pass
    sock.close()
    rig.uid = os.getuid()
    sock = connect(rig.path)
    assert call(sock, {'op': 'list'})[0]['ok']
    sock.close()


def test_status_lists_the_devices(rig):
    status = rig.broker.status()
    assert status['socket'] == rig.path
    assert {(d['name'], d['id']) for d in status['devices']} == {
        (DS4_NAME, '054c:05c4'), ('Nintendo Co., Ltd. Pro Controller', '057e:2009')}
    assert rig.dev + '/hidraw24' in next(d for d in status['devices'] if d['id'] == '054c:05c4')['nodes']


def test_relays_are_one_per_node_and_connection_and_few_in_all(rig, monkeypatch):
    monkeypatch.setattr(sb, 'MAX_RELAYS', 2)
    node = rig.dev + '/hidraw22'
    a, b, c = connect(rig.path), connect(rig.path), connect(rig.path)
    answer, first = call(a, {'op': 'open', 'node': node})
    assert answer['ok']
    old = rig.broker._relays[0]
    answer, second = call(a, {'op': 'open', 'node': node})           # asked again: the new one replaces the old
    assert answer['ok'] and old.done and [r.done for r in rig.broker._relays] == [False]
    with pytest.raises(OSError):
        os.write(first, hd_packet(1))
    assert os.write(second, hd_packet(2)) == 49
    answer, third = call(b, {'op': 'open', 'node': node})
    assert answer['ok'] and len(rig.broker._relays) == 2
    assert call(c, {'op': 'open', 'node': node}) == ({'ok': False, 'error': 'too many relays'}, None)
    assert call(c, {'op': 'open', 'node': rig.dev + '/input/event264'})[0] == {'ok': True}       # (descriptors are not relays)
    a.close()                                                        # a connection that ends takes its relay with it
    assert wait_for(lambda: len([r for r in rig.broker._relays if not r.done]) == 1)
    answer, fourth = call(c, {'op': 'open', 'node': node})
    assert answer['ok']
    for fd in (first, second, third, fourth):
        os.close(fd)
    b.close()
    c.close()


# -- the lights: the shaker process's own --

OFF_DS4 = {'red': 0, 'green': 0, 'blue': 0, 'global': 0}
OFF_PRO = {'player-1': 0, 'player-2': 0, 'player-3': 0, 'player-4': 0, 'player-5': 0}


def test_the_daemon_never_touches_a_light(rig):
    lit = leds(rig.ds4)
    assert lit['blue'] == 255                                        # as the driver left it (udev puts it out, not the daemon)
    sock = connect(rig.path)
    answer, fd = call(sock, {'op': 'open', 'node': rig.dev + '/input/event265'})
    os.close(fd)
    sock.close()
    rig.broker.sweep()
    rig.broker.stop()
    assert leds(rig.ds4) == lit and leds(rig.pro)['player-1'] == 1


def test_gate_lights_follow_what_plays_and_go_out_at_the_end(rig):
    g, _ = make_gate(rig)
    pad, raw = rig.dev + '/input/event265', rig.dev + '/hidraw22'
    writes = []
    g._do_light, real = (lambda node, on: writes.append((node, on)) or real(node, on)), g._do_light
    g.sync_lights({pad: False, raw: False})                          # open, nothing plays yet
    assert g.flush() and leds(rig.ds4) == OFF_DS4 and leds(rig.pro) == OFF_PRO
    g.sync_lights({pad: True, raw: True})
    assert g.flush() and leds(rig.ds4) == {'red': 0, 'green': 0, 'blue': 64, 'global': 1}
    assert leds(rig.pro) == dict(OFF_PRO, **{'player-1': 1})
    count = len(writes)
    for _ in range(20):
        g.sync_lights({pad: True, raw: True})
    assert g.flush() and len(writes) == count                        # only a change is written
    # the Switch's driver was bound again (the daemon's rebind lights player 1 and the node comes back under its old
    # name): once the node is opened anew its lights are written again, whatever was last asked for
    for led in (rig.pro / 'leds').iterdir():
        (led / 'brightness').write_text('1\n')
    g.sync_lights({pad: True, raw: True})
    assert g.flush() and leds(rig.pro)['player-2'] == 1              # (nothing changed for the gate: not written)
    assert g.fetch(raws=[raw]) and g.open_raw(raw) is not None
    g.sync_lights({pad: True, raw: True})
    assert g.flush() and leds(rig.pro) == dict(OFF_PRO, **{'player-1': 1})
    g.sync_lights({pad: True})                                       # the Switch's output closed
    assert g.flush() and leds(rig.pro) == OFF_PRO and leds(rig.ds4)['blue'] == 64
    wheel_led = os.path.join(rig.sys, 'devices', 'usb1', '1-1.1', WHEEL_HID, 'leds', WHEEL_HID + '::RPM1', 'brightness')
    g.sync_lights({pad: True, rig.dev + '/input/event25': True, rig.dev + '/input/event9999': True})
    assert g.flush() and open(wheel_led).read().strip() == '1'       # no known layout, or no such device: left alone
    g.close()                                                        # the process ends
    assert leds(rig.ds4) == OFF_DS4


def test_gate_lights_need_no_daemon_and_a_file_that_is_not_ours_is_left(tmp_path, caplog):
    tree = make_tree(tmp_path)
    g = gate_mod.Gate(str(tmp_path / 'none.sock'), sysroot=tree.sys, devroot=tree.dev,
                      sources=lambda: list(shaker_spec().sources.values()))
    g.sync_lights({tree.dev + '/hidraw24': True})
    assert g.flush() and leds(tree.ds4)['blue'] == 64                # the files are the user's: written without the daemon
    if os.getuid() != 0:
        for led in (tree.pro / 'leds').iterdir():                    # without the rule they are root's
            os.chmod(led / 'brightness', 0o444)
        import logging
        with caplog.at_level(logging.INFO):
            for on in (True, False, True):
                g.sync_lights({tree.dev + '/hidraw22': on})
            assert g.flush()
        assert leds(tree.pro)['player-2'] == 1                       # (as they were)
        assert len([r for r in caplog.records if 'lights' in r.getMessage()]) == 1       # said once
    g.close()


def test_lights_are_only_the_installed_shaker_units(tmp_path):
    """A second pad of the model (the one marth plays with) and the unnamed first pad keep their lights: the gate and
    the window write only the controllers of the installed spec, each by its address."""
    tree = make_tree(tmp_path)
    other = tree.hid('1-1.5', '0003:054C:05C4.01E0', 0x054c, 0x05c4, DS4_NAME, 'hidraw30',
                     [('input200', DS4_NAME, 'event300')],
                     [('input200:red', 255), ('input200:green', 255), ('input200:blue', 255), ('input200:global', 1)],
                     30, 'aa:bb:cc:dd:ee:ff')
    lit = leds(other)
    sources = list(shaker_spec().sources.values())
    g = gate_mod.Gate(str(tmp_path / 'none.sock'), sysroot=tree.sys, devroot=tree.dev, sources=lambda: sources)
    g.sync_lights({tree.dev + '/input/event300': True, tree.dev + '/input/event265': True})
    assert g.flush() and leds(other) == lit and leds(tree.ds4)['blue'] == 64
    g.sync_lights({})
    assert g.flush() and leds(other) == lit and leds(tree.ds4) == OFF_DS4
    g.close()
    nothing = gate_mod.Gate(str(tmp_path / 'none.sock'), sysroot=tree.sys, devroot=tree.dev, sources=lambda: [])
    nothing.sync_lights({tree.dev + '/input/event265': True})       # no spec installed: no light is touched
    assert nothing.flush() and leds(tree.ds4) == OFF_DS4
    nothing.close()
    # the window, after a shaker process that was killed
    (tree.ds4 / 'leds' / 'input102:blue' / 'brightness').write_text('64\n')
    assert gate_mod.lights_out(sources, tree.sys, tree.dev) == 9     # the DualShock's four, the Switch's five
    assert leds(tree.ds4) == OFF_DS4 and leds(tree.pro) == OFF_PRO and leds(other) == lit
    assert gate_mod.lights_out([], tree.sys, tree.dev) == 0 and gate_mod.lights_out(sources, str(tmp_path / 'no-sys')) == 0


def test_close_puts_the_lights_out_without_waiting_for_the_daemon(tmp_path, monkeypatch):
    monkeypatch.setattr(gate_mod, 'TIMEOUT', 0.4)
    tree = make_tree(tmp_path)
    path = str(tmp_path / 'mute.sock')
    listener = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    listener.bind(path)
    listener.listen(1)
    g, _ = make_gate(SimpleNamespace(path=path, sys=tree.sys, dev=tree.dev))
    node = tree.dev + '/input/event265'
    g.sync_lights({node: True})
    assert g.flush() and leds(tree.ds4)['blue'] == 64
    g.want([node])                                                   # the thread now waits for a silent daemon
    time.sleep(0.05)
    g.sync_lights({node: True, tree.dev + '/hidraw22': True})       # (queued behind that request)
    started = time.monotonic()
    g.close(wait=0.1)
    assert time.monotonic() - started < 0.3 and leds(tree.ds4) == OFF_DS4 and leds(tree.pro) == OFF_PRO
    time.sleep(0.6)                                                  # the thread got to the queued "on": too late, not written
    assert leds(tree.pro) == OFF_PRO and leds(tree.ds4) == OFF_DS4
    listener.close()


def test_unknown_led_layouts_are_left_alone(tmp_path):
    tree = make_tree(tmp_path)
    wheel = SimpleNamespace(vendor=0x046d, product=0xc24f, name=None)
    dev = sb.scan([wheel], tree.sys, tree.dev)[0]
    assert sb.lights_values(dev, True) == {} and sb.lights_values(dev, False) == {}
    assert sb.device_of(tree.dev + '/input/event25', tree.sys, tree.dev).base == dev.base
    assert sb.device_of(tree.dev + '/hidraw3', tree.sys, tree.dev).base == dev.base
    assert sb.device_of(tree.dev + '/input/event9999', tree.sys, tree.dev) is None
    assert sb.device_of('/etc/passwd', tree.sys, tree.dev) is None


# -- the shaker's gate --

def make_gate(rig, **kw):
    opened = []
    kw.setdefault('wrap', lambda node, fd: SimpleNamespace(path=node, fd=fd))
    kw.setdefault('sysroot', getattr(rig, 'sys', None))
    kw.setdefault('devroot', getattr(rig, 'dev', None))
    kw.setdefault('sources', lambda: list(shaker_spec().sources.values()))         # (the installed spec)
    g = gate_mod.Gate(rig.path, direct_event=lambda node: opened.append(node) or 'direct:' + node,
                      direct_raw=lambda node: opened.append(node) or -1, **kw)
    return g, opened


def ready(g, events=(), raws=()):
    """The shaker's loop: asks on every pass until the gate has the answers."""
    assert wait_for(lambda: g.want(events, raws))


def test_gate_gets_the_daemons_descriptor(rig):
    g, direct = make_gate(rig)
    ready(g, [rig.dev + '/input/event264'], [rig.dev + '/hidraw22'])
    fd = g.open_raw(rig.dev + '/hidraw22')                           # the Switch Pro's raw node: the daemon's relay
    assert fd >= 0 and not direct
    assert fcntl.fcntl(fd, fcntl.F_GETFD) & fcntl.FD_CLOEXEC         # not inherited by anything the shaker starts
    assert os.write(fd, hd_packet(3)) == 49                          # written as HdOutput writes the node
    assert wait_for(lambda: open(rig.dev + '/hidraw22', 'rb').read() == hd_packet(3))
    os.close(fd)
    dev = g.open_event(rig.dev + '/input/event264')
    assert dev.path == rig.dev + '/input/event264' and not direct
    assert fcntl.fcntl(dev.fd, fcntl.F_GETFD) & fcntl.FD_CLOEXEC
    os.close(dev.fd)
    assert g.note(rig.dev + '/hidraw22') == '' and g.note(rig.dev + '/input/event264') == ''
    ready(g, raws=[rig.dev + '/hidraw24'])
    assert g.open_raw(rig.dev + '/hidraw24') == -1 and direct == [rig.dev + '/hidraw24']     # a DualShock's raw node: never
    g.close()


def test_gate_never_makes_the_loop_wait(tmp_path, monkeypatch):
    """A daemon that takes the connection and says nothing: the loop's calls return at once, the output opens once
    the gate's thread gave up on the answer, and the light says why it is visible."""
    monkeypatch.setattr(gate_mod, 'TIMEOUT', 0.3)
    path = str(tmp_path / 'mute.sock')
    listener = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    listener.bind(path)
    listener.listen(1)
    now = [50.0]
    g, direct = make_gate(SimpleNamespace(path=path), clock=lambda: now[0])
    started, answers = time.monotonic(), []
    for _ in range(100):                                             # 100 passes of the shaker's loop
        answers.append(g.want(['/dev/input/event5'], ['/dev/hidraw5']))
        g.sync_lights({'/dev/input/event5': True})
        g.note('/dev/input/event5')
        g.serves('/dev/input/event5')
    assert time.monotonic() - started < 0.1 and not any(answers)     # (the thread is still waiting for the daemon)
    ready(g, ['/dev/input/event5'], ['/dev/hidraw5'])
    assert time.monotonic() - started >= 0.25
    assert g.open_raw('/dev/hidraw5') == -1 and g.open_event('/dev/input/event5') == 'direct:/dev/input/event5'
    assert g.connected() and g.slow()
    assert g.note('/dev/hidraw5') == gate_mod.NOTE_SLOW == "visible to games: proxy daemon not answering"
    monkeypatch.setattr(gate_mod, 'TIMEOUT', 0.02)
    for _ in range(gate_mod.SILENT_MAX - 1):                         # still silent, asked again every RETRY: given up
        now[0] += gate_mod.RETRY + 0.1
        ready(g, ['/dev/input/event5'])
        g.open_event('/dev/input/event5')
    assert wait_for(lambda: not g.connected())
    g.close()
    listener.close()


def test_gate_falls_back_when_no_daemon_runs(tmp_path):
    g, direct = make_gate(SimpleNamespace(path=str(tmp_path / 'none.sock')), sysroot=str(tmp_path), devroot=str(tmp_path))
    ready(g, ['/dev/input/event5'], ['/dev/hidraw5'])
    assert g.open_event('/dev/input/event5') == 'direct:/dev/input/event5'
    assert g.open_raw('/dev/hidraw5') == -1 and direct == ['/dev/input/event5', '/dev/hidraw5']
    assert g.note('/dev/input/event5') == gate_mod.NOTE_DOWN == "visible to games: proxy daemon not running"
    assert g.note('/dev/input/event99') == ''                        # never opened here: nothing to say
    g.sync_lights({'/dev/input/event5': True})                       # no such LED files: nothing raised
    assert g.flush()
    assert sp.output_light(True, True, g.note('/dev/hidraw5')) == (
        'amber', "Playing; visible to games: proxy daemon not running.")
    assert sp.output_light(True, True, '') == ('green', "Playing.")
    g.close()


def test_gate_does_not_hammer_a_missing_daemon(tmp_path):
    now = [100.0]
    g = gate_mod.Gate(str(tmp_path / 'none.sock'), clock=lambda: now[0], direct_event=lambda node: node,
                      sysroot=str(tmp_path), devroot=str(tmp_path))
    tries = []
    real = socket.socket

    def counting(*a, **kw):
        tries.append(1)
        return real(*a, **kw)
    gate_mod.socket.socket, saved = counting, gate_mod.socket.socket
    try:
        for _ in range(50):
            ready(g, ['/dev/input/event5'])
            g.open_event('/dev/input/event5')
            g.note('/dev/input/event5')
        assert g.flush() and len(tries) == 1
        now[0] += gate_mod.RETRY + 0.1
        ready(g, ['/dev/input/event5'])
        assert len(tries) == 2
    finally:
        gate_mod.socket.socket = saved
        g.close()


def test_gate_pending_until_the_daemon_lists_the_device(rig):
    spec = shaker_spec(('hd',))                                      # the DualShock's install has not gone through yet
    rig.broker.sources = lambda: list(spec.sources.values())
    rig.broker.sweep()
    now = [10.0]
    g, direct = make_gate(rig, clock=lambda: now[0])
    node = rig.dev + '/input/event265'
    ready(g, [node])
    assert g.open_event(node) == 'direct:' + node
    assert g.note(node) == gate_mod.NOTE_PENDING and g.flush()
    rig.broker.sources = lambda: list(shaker_spec().sources.values())            # installed: hidden now
    rig.broker.sweep()                                               # (the install restarts the daemon)
    assert g.note(node) == gate_mod.NOTE_PENDING and g.flush()       # (the list is kept LIST_TTL)
    assert g.note(node) == gate_mod.NOTE_PENDING
    now[0] += gate_mod.LIST_TTL + 0.1
    assert wait_for(lambda: g.note(node) == '')                      # asked for again in the background
    g.close()


def test_an_answer_nobody_takes_is_closed(rig):
    now = [10.0]
    g, _ = make_gate(rig, clock=lambda: now[0])
    node = rig.dev + '/hidraw22'
    ready(g, raws=[node])
    relay = rig.broker._relays[0]
    now[0] += gate_mod.ANSWER_TTL + 0.1
    assert g.want(raws=[node]) is False                              # (the output went away meanwhile; wanted again: asked afresh)
    assert wait_for(lambda: relay.done)                              # its descriptor was closed, not kept
    ready(g, raws=[node])
    fresh = [r for r in rig.broker._relays if not r.done]
    g.close()                                                        # the process ends with an answer not taken
    assert wait_for(lambda: all(r.done for r in fresh))


def test_a_late_answer_is_not_taken_for_the_next_requests(tmp_path, monkeypatch):
    monkeypatch.setattr(gate_mod, 'TIMEOUT', 0.05)
    path = str(tmp_path / 'slow.sock')
    listener = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    listener.bind(path)
    listener.listen(1)
    now = [50.0]
    g, direct = make_gate(SimpleNamespace(path=path), clock=lambda: now[0])
    ready(g, ['/dev/input/event5'])
    assert g.open_event('/dev/input/event5') == 'direct:/dev/input/event5'       # no answer in time
    conn, _ = listener.accept()
    first = json.loads(conn.recv(4096))
    r, w = os.pipe()                                                 # the answer to the open comes late, with a descriptor
    conn.sendmsg([json.dumps({'ok': True, 'id': first['id']}).encode()], [(socket.SOL_SOCKET, socket.SCM_RIGHTS, struct.pack('i', w))])
    os.close(w)
    now[0] += gate_mod.RETRY + 0.1
    import threading

    def answer():
        request = json.loads(conn.recv(4096))
        conn.send(json.dumps({'ok': True, 'nodes': ['/dev/x'], 'id': request['id']}).encode())
    t = threading.Thread(target=answer, daemon=True)
    t.start()
    assert wait_for(lambda: g.serves('/dev/x')) and not g.slow()     # the list's own answer, not the stale open's
    t.join(2)
    assert os.read(r, 1) == b''                                      # the late descriptor was closed, not kept
    os.close(r)
    g.close()
    conn.close()
    listener.close()


def test_fd_input_device_uses_the_descriptor_and_closes_it_on_failure(monkeypatch):
    from evdev import _input
    monkeypatch.setattr(_input, 'ioctl_devinfo', lambda fd: (3, 0x54c, 0x5c4, 0x8111, 'Pad', 'usb-x', 'uniq'))
    monkeypatch.setattr(_input, 'ioctl_EVIOCGVERSION', lambda fd: 0x10001)
    monkeypatch.setattr(_input, 'ioctl_capabilities', lambda fd: {})
    monkeypatch.setattr(_input, 'ioctl_EVIOCGEFFECTS', lambda fd: 16)
    r, w = os.pipe()
    dev = gate_mod.fd_input_device('/dev/input/event265', w)
    assert (dev.fd, dev.path, dev.name, dev.info.vendor, dev.ff_effects_count) == (w, '/dev/input/event265', 'Pad', 0x54c, 16)
    dev.close()
    with pytest.raises(OSError):
        os.fstat(w)
    r2, w2 = os.pipe()
    monkeypatch.setattr(_input, 'ioctl_devinfo', lambda fd: (_ for _ in ()).throw(OSError(25, 'not a device')))
    with pytest.raises(OSError):
        gate_mod.fd_input_device('/dev/input/event265', w2)
    with pytest.raises(OSError):
        os.fstat(w2)                                                 # not leaked
    for fd in (r, r2):
        os.close(fd)


def test_served_nodes_come_from_a_live_daemons_status(tmp_path):
    status = tmp_path / 'proxies.json'
    assert gate_mod.served_nodes(str(status)) == frozenset() and not gate_mod.daemon_serving(str(status))
    status.write_text(json.dumps({'pid': os.getpid(), 'time': time.time(), 'proxies': [],
                                  'shaker': {'devices': [{'nodes': ['/dev/hidraw22', '/dev/input/event264']}]}}))
    assert gate_mod.served_nodes(str(status)) == {'/dev/hidraw22', '/dev/input/event264'}
    assert gate_mod.daemon_serving(str(status))
    status.write_text(json.dumps({'pid': os.getpid(), 'time': time.time() - 3600, 'proxies': [], 'shaker': {'devices': []}}))
    assert not gate_mod.daemon_serving(str(status))                  # a stale file is no daemon
    status.write_text(json.dumps({'pid': os.getpid(), 'time': time.time(), 'proxies': []}))
    assert not gate_mod.daemon_serving(str(status))                  # an older daemon, without the channel


# -- the shaker process --

class FakeGate:
    def __init__(self, note='', wait=0):
        self.opened, self.lights, self.closed, self._note = [], [], False, note
        self.asked, self.wait = 0, wait             # (`wait` passes of the loop before the daemon's answer is there)

    def want(self, events=(), raws=()):
        self.asked += 1
        return self.asked > self.wait

    def open_event(self, node):
        assert self.asked > self.wait, "opened before the gate had its answer"
        self.opened.append(node)
        return FakeDev(node, 'pad', ())

    def open_raw(self, node):
        raise AssertionError("no raw output here")

    def note(self, node):
        return self._note

    def sync_lights(self, wanted):
        if not self.lights or self.lights[-1] != wanted:
            self.lights.append(dict(wanted))

    def close(self):
        self.closed = True


def cfg(on=True, outputs=('pad:pad',)):
    return ('cfg', on, None, 100, 100, 'controller', None, outputs)


def test_child_lights_follow_playing_and_the_gate_is_closed_at_the_end(monkeypatch):
    sample = ('s', ss.frame_of(frame(rpm=3000.0, throttle=1.0, max_rpm=7000.0)))
    g = FakeGate()
    monkeypatch.setattr(sp, 'STALE', 0.15)
    _run_child(monkeypatch, [cfg(), sample], 0.4, gate=g)
    assert g.opened == ['/dev/input/event28']                        # opened through the gate, no opener of its own
    assert {'/dev/input/event28': True} in g.lights and g.closed     # the output open, the shaker on, telemetry live
    g = FakeGate()
    _run_child(monkeypatch, [cfg()], 0.4, gate=g)                    # open, but no game sends: never lit
    assert g.lights and all(state == {'/dev/input/event28': False} for state in g.lights if state)
    g = FakeGate()
    _run_child(monkeypatch, [cfg(on=False), sample], 0.3, gate=g)    # the shaker off: nothing open, nothing lit
    assert not g.opened and all(state == {} for state in g.lights)
    g = FakeGate()
    stopped = ('s', ss.frame_of(frame(rpm=0.0, running=False)))
    _run_child(monkeypatch, [cfg(), stopped], 0.3, gate=g)           # the game says it is not running (a menu)
    assert not any(True in state.values() for state in g.lights)


def test_child_asks_the_gate_and_opens_when_the_answer_is_there(monkeypatch):
    answers = []
    g = FakeGate(wait=5)
    _run_child(monkeypatch, [cfg()], 0.5, gate=g, answers=answers)
    assert g.asked > 5 and g.opened == ['/dev/input/event28']        # asked each time it looked, opened once
    states = [a[1]['pad:pad'] for a in answers if a[0] == 'out']
    assert (False, "Opening (waiting for the proxy daemon).") in states and states[-1] == (True, '')


def test_child_plays_a_hidden_pad_through_the_real_gate_and_lights_it(rig, monkeypatch):
    import pickle
    import signal as _signal
    import threading
    node = rig.dev + '/input/event265'
    monkeypatch.setattr(sp, '_prctl', lambda *a: None)
    monkeypatch.setattr(_signal, 'signal', lambda *a: None)
    monkeypatch.setattr(sp, 'pad_candidates', lambda devices=None, root=None: [(node, 'pad')])
    monkeypatch.setattr(sp, 'STALE', 0.15)
    devs, seen = [], []
    g, direct = make_gate(rig, wrap=lambda path, fd: devs.append((FakeDev(path, 'pad', ()), fd)) or devs[-1][0])
    g._do_light, real = (lambda n, on: (real(n, on), seen.append((n, on, leds(rig.ds4)['blue'])))), g._do_light
    parent, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    sample = pickle.dumps(('s', ss.frame_of(frame(rpm=3000.0, throttle=1.0, max_rpm=7000.0))))

    def feed():
        parent.send(pickle.dumps(cfg()))
        end = time.monotonic() + 0.5
        while time.monotonic() < end:
            parent.send(sample)
            time.sleep(0.01)
        parent.close()
    t = threading.Thread(target=feed, daemon=True)
    t.start()
    sp._child_main(child, 0, gate=g)
    t.join(5)
    child.close()
    assert len(devs) == 1 and devs[0][0].path == node and not direct         # the daemon's descriptor, asked for without waiting
    assert devs[0][0].uploads                                        # and played on
    assert (node, True, 64) in seen                                  # lit while it played
    assert leds(rig.ds4) == OFF_DS4                                  # put out when the process ended
    os.close(devs[0][1])


def test_child_lights_go_out_when_telemetry_stops(monkeypatch):
    import pickle
    import signal as _signal
    import threading
    monkeypatch.setattr(sp, '_prctl', lambda *a: None)
    monkeypatch.setattr(_signal, 'signal', lambda *a: None)
    monkeypatch.setattr(sp, 'pad_candidates', lambda devices=None, root=None: [('/dev/input/event28', 'pad')])
    monkeypatch.setattr(sp, 'STALE', 0.1)
    parent, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    sample = pickle.dumps(('s', ss.frame_of(frame(rpm=3000.0, throttle=1.0, max_rpm=7000.0))))
    g = FakeGate()

    def feed():
        parent.send(pickle.dumps(cfg()))
        end = time.monotonic() + 0.25
        while time.monotonic() < end:
            parent.send(sample)
            time.sleep(0.01)
        time.sleep(0.4)                                              # the game is closed: no samples
        parent.close()
    t = threading.Thread(target=feed, daemon=True)
    t.start()
    sp._child_main(child, 0, gate=g)
    t.join(5)
    states = [s['/dev/input/event28'] for s in g.lights if s]
    assert True in states and states[-1] is False                    # lit while it played, out once the samples stopped


def test_child_reports_a_visible_controller_as_a_note_on_the_open_output(monkeypatch):
    answers = []
    g = FakeGate(note=gate_mod.NOTE_DOWN)
    _run_child(monkeypatch, [cfg(outputs=('pad:pad', 'pad:'))], 0.3, gate=g, answers=answers)
    states = [a[1] for a in answers if a[0] == 'out']
    assert states and states[-1]['pad:pad'] == (True, gate_mod.NOTE_DOWN)
    lights = sp.output_scan(('pad:pad',), True, states[-1], pads=[('/dev/input/event28', 'pad')], hds=[])[1]
    assert lights['pad:pad'] == ('amber', "Playing; visible to games: proxy daemon not running.")
    reporter = sp.OutputReporter()
    assert reporter.message(True, ('pad:', 'pad:x'), {'pad:', 'pad:x'}, {}, {'pad:x': 'n'}) == (
        'out', {'pad:': (True, ''), 'pad:x': (True, 'n')})            # the unnamed first pad is visible by design: no note


def test_child_without_a_gate_in_the_tests_is_as_before(monkeypatch):
    answers = []
    _run_child(monkeypatch, [cfg()], 0.2, opener=lambda path: FakeDev(path, 'pad', ()), answers=answers)
    assert [a[1] for a in answers if a[0] == 'out'][-1] == {'pad:pad': (True, '')}


def test_hidden_controller_is_listed_as_playable_and_says_so(tmp_path):
    from tests.test_seat_shaker_hd import _hid
    _hid(tmp_path, 'hidraw3', '0003:0000057E:00002009')
    root = tmp_path
    from oversteer import seat_shaker_hd as hd
    refused = hd.hd_candidates(str(root), '/dev', access=lambda path, mode: False, served=frozenset())[0]
    assert not refused['raw'] and not refused['hidden']
    hidden = hd.hd_candidates(str(root), '/dev', access=lambda path, mode: False, served={refused['hidraw']})[0]
    assert hidden['raw'] and hidden['hidden'] and hidden['reason'] == ''         # root-only here, and it plays: the daemon's
    assert hd.HIDDEN_NOTE in hd.status_text(hidden) and hd.HELD_NOTE not in hd.status_text(hidden)
    options = sp.output_options(('pad:Pad A',), pads=[('/dev/input/event5', 'Pad A'), ('/dev/input/event6', 'Pad B')],
                                hds=[], served={'/dev/input/event5'})
    assert dict((i, note) for i, _label, note in options)['pad:Pad A'] == hd.HIDDEN_NOTE
    assert dict((i, note) for i, _label, note in options)['pad:Pad B'] == hd.PAD_HELD_NOTE


def test_pad_ids_only_of_controllers_that_can_be_hidden(tmp_path):
    tree = make_tree(tmp_path)
    root = os.path.join(tree.sys, 'class', 'input')
    pads = [(tree.dev + '/input/event265', DS4_NAME), (tree.dev + '/input/event264', 'Pro'), ('/dev/input/event6', 'Gone')]
    assert sp.pad_ids(pads, root=root) == {DS4_NAME: (0x054c, 0x05c4, DS4_UNIQ), 'Pro': (0x057e, 0x2009, PRO_UNIQ)}
    (tree.ds4 / 'input' / 'input102' / 'uniq').write_text('\n')      # a unit without an address: the model
    assert sp.pad_ids(pads[:1], root=root) == {DS4_NAME: (0x054c, 0x05c4, None)}


# -- the window --

def test_devices_tab_state():
    from oversteer import gui
    assert gui.shaker_state(True, False, True) == 'hidden'
    assert gui.shaker_state(True, True, False) == 'down'
    assert gui.shaker_state(True, True, True) == 'pending'
    assert gui.shaker_state(False, True, True) == 'held'             # the unnamed first pad: never hidden
    import inspect
    source = inspect.getsource(gui.Gui.refresh_equipment)
    assert '"Used as a seat shaker (hidden from games)"' in source
    assert '"Used as a seat shaker (visible to games: proxy daemon not running)"' in source


def _gui(wanted, installed, calls, service=True):
    from oversteer import gui
    g = SimpleNamespace(_shaker_held=(), _hide_asked=None, _hide_seen=False, model=object(), combine_busy=False,
                        equipment=['pad'], wanted=wanted, installed=installed)
    g._shaker_outputs = lambda: ()
    g._combined_lists = lambda held: False
    g._hide_wanted = lambda: frozenset(g.wanted)
    g._hide_installed = lambda: frozenset(g.installed)
    g._proxy_installed = lambda: service
    g._reinstall = lambda: calls.append('install')
    g.equipment_changed = lambda: calls.append('combined')
    g.prune = lambda: gui.Gui.prune_shaker_holds(g)
    return g


def test_ticking_a_controller_starts_one_install_and_unticking_another(monkeypatch):
    monkeypatch.setattr(manager, 'wine_running', lambda: False)
    calls = []
    g = _gui({'ds4'}, set(), calls)
    g.prune()
    assert calls == ['install']
    g.prune()                                                        # cancelled at the password: not asked again
    assert calls == ['install']
    g.installed = {'ds4'}
    g.prune()
    assert calls == ['install']
    g.wanted = set()                                                 # unticked: given back to games
    g.prune()
    assert calls == ['install', 'install']


def test_hide_install_waits_for_the_game_and_for_the_device_list(monkeypatch):
    state = {'wine': True}
    monkeypatch.setattr(manager, 'wine_running', lambda: state['wine'])
    calls = []
    g = _gui({'ds4'}, set(), calls)
    g.prune()
    assert calls == [] and g._hide_asked is None                     # no prompt, no proxy restart under a game: pending
    state['wine'] = False
    g.equipment = []
    g.prune()
    assert calls == []                                               # (the devices are not listed yet)
    g.equipment = ['pad']
    g.combine_busy = True
    g.prune()
    assert calls == []
    g.combine_busy = False
    g.prune()
    assert calls == ['install']


def test_no_password_prompt_at_start_without_the_service(monkeypatch):
    monkeypatch.setattr(manager, 'wine_running', lambda: False)
    calls = []
    g = _gui({'ds4'}, set(), calls, service=False)
    g.prune()
    assert calls == []                                               # the light says "proxy daemon not running" instead
    g.wanted = {'ds4', 'pro'}                                        # the user ticks an output: now it asks
    g.prune()
    assert calls == ['install']
    calls.clear()
    g = _gui(set(), set(), calls, service=False)                     # nothing ticked at start
    g.prune()
    g.wanted = {'ds4'}
    g.prune()
    assert calls == ['install']                                      # the first tick asks
    calls.clear()
    g = _gui({'ds4'}, set(), calls, service=False)
    g.model = None                                                   # (the settings are not loaded yet: not the first look)
    g.wanted = set()
    g.prune()
    g.model, g.wanted = object(), {'ds4'}
    g.prune()
    assert calls == []


def test_every_install_carries_the_shaker_spec(tmp_path, monkeypatch):
    """set_combine's spec set includes the shaker's controllers (the installer replaces everything it installed)."""
    from oversteer import gui
    import inspect
    source = inspect.getsource(gui.Gui.set_combine)
    assert 'self._wanted_shaker_spec()' in source and 'specs.append(shaker_spec)' in source
    assert source.index('specs.append(shaker_spec)') < source.index('_confirm_wine_running')     # the deferral is kept


def test_daemon_starts_the_channel_for_the_installing_user(tmp_path, monkeypatch):
    from oversteer.proxy import daemon
    uid_file = tmp_path / 'calibration.uid'
    uid_file.write_text('{}\n'.format(os.getuid()))
    tree = make_tree(tmp_path)
    spec = shaker_spec()
    m = manager.ProxyManager(dirs=[], status_file=str(tmp_path / 'proxies.json'))
    m.specs = {spec.id: spec}
    path = str(tmp_path / 'd.sock')
    broker = daemon.start_shaker_broker(m, uid_file=str(uid_file), path=path, sysroot=tree.sys, devroot=tree.dev,
                                        opener=fake_open)
    try:
        assert m.shaker is broker and broker.uids == {0, os.getuid()} and broker.owner == os.getuid()
        assert os.stat(path).st_uid == os.getuid() and os.stat(path).st_mode & 0o777 == 0o600
        m.write_status()
        status = json.load(open(m.status_file))
        assert len(status['shaker']['devices']) == 2
        assert gate_mod.served_nodes(m.status_file) >= {tree.dev + '/hidraw22', tree.dev + '/hidraw24'}
    finally:
        m.stop()
    assert m.shaker is None and not os.path.exists(path)
    assert daemon.start_shaker_broker(m, uid_file=str(uid_file), path=str(tmp_path / 'no' / 'dir' / 's.sock')) is None


# -- the unnamed first pad becomes a named one --

def test_first_pad_is_named_as_the_shaker_picks_it():
    from oversteer.gui import name_first_pad
    pads = [('/dev/input/event5', 'Pad A'), ('/dev/input/event6', 'Pad B')]
    assert name_first_pad(('pad:',), pads) == ('pad:Pad A',)
    assert name_first_pad(('audio', 'pad:', 'hd'), pads) == ('audio', 'pad:Pad A', 'hd')
    assert name_first_pad(('pad:Pad A', 'pad:'), pads) == ('pad:Pad A', 'pad:Pad B')         # the first one no named output takes
    assert name_first_pad(('pad:Pad A', 'pad:'), pads[:1]) == ('pad:Pad A', 'pad:')          # none left: stays as it is
    assert name_first_pad(('pad:',), []) == ('pad:',)                # no pad here: nothing named, nothing hidden
    assert name_first_pad(('hd', 'audio'), pads) == ('hd', 'audio')
    assert eqm.hidden_shaker_outputs(name_first_pad(('pad:',), pads)) == ('pad:Pad A',)      # named: hidden like any other
    assert eqm.hidden_shaker_outputs(name_first_pad(('pad:',), [])) == ()


def _naming_gui(monkeypatch, outputs, on, pads, strengths=None):
    from oversteer import gui, seat_shaker_hd
    state = {'outputs': tuple(outputs), 'strengths': dict(strengths or {})}
    model = SimpleNamespace(get_seat_shaker=lambda: on, get_seat_shaker_outputs=lambda: state['outputs'],
                            get_seat_shaker_output_strengths=lambda: dict(state['strengths']))
    model.set_seat_shaker_outputs = lambda new: state.update(outputs=tuple(new))
    model.set_seat_shaker_output_strengths = lambda new: state['strengths'].update(new)
    monkeypatch.setattr(sp, 'pad_candidates', lambda devices=None, root=None: list(pads))
    monkeypatch.setattr(seat_shaker_hd, 'hd_candidates', lambda *a, **kw: [{'event': '/dev/input/event264'}])
    g = SimpleNamespace(model=model, _naming=False)
    gui.Gui._name_first_pad(g)
    return state


def test_default_pad_output_is_stored_by_name_while_the_shaker_is_on(monkeypatch):
    pads = [('/dev/input/event264', 'Nintendo Co., Ltd. Pro Controller'), ('/dev/input/event265', DS4_NAME)]
    state = _naming_gui(monkeypatch, ('pad:', 'hd'), True, pads, {'pad:': 60})
    assert state['outputs'] == ('pad:' + DS4_NAME, 'hd')             # the DualShock, not the Switch Pro (that is 'hd')
    assert state['strengths']['pad:' + DS4_NAME] == 60               # its strength goes with it
    assert _naming_gui(monkeypatch, ('pad:',), False, pads)['outputs'] == ('pad:',)          # the shaker off: left alone
    assert _naming_gui(monkeypatch, ('pad:',), True, pads[:1])['outputs'] == ('pad:',)       # no pad but the Switch: stays
    assert _naming_gui(monkeypatch, ('pad:' + DS4_NAME,), True, pads)['outputs'] == ('pad:' + DS4_NAME,)
    from oversteer import seat_shaker_hd
    assert "nothing is hidden" in seat_shaker_hd.FIRST_PAD_NOTE      # the outputs' line for a 'pad:' that could not be named
    options = sp.output_options(('pad:',), pads=[], hds=[], served=frozenset())
    assert options[-1] == ('pad:', "The first controller with rumble (none connected)", seat_shaker_hd.FIRST_PAD_NOTE)


def test_devices_tab_says_what_the_rules_do_to_the_model():
    from oversteer import gui
    import inspect
    source = inspect.getsource(gui.Gui.refresh_equipment)
    assert '"Used as a seat shaker (hidden from games; hides every {})"' in source
    assert 'shaker_hides_model(installed_shaker, eq.vendor, eq.product)' in source


def test_fd_input_device_ids_give_the_pad_its_start(monkeypatch):
    from evdev import _input
    from oversteer import seat_shaker_process as sp
    monkeypatch.setattr(_input, 'ioctl_devinfo', lambda fd: (3, 0x54c, 0x9cc, 0x8111, 'Pad', 'usb-x', 'uniq'))
    monkeypatch.setattr(_input, 'ioctl_EVIOCGVERSION', lambda fd: 0x10001)
    monkeypatch.setattr(_input, 'ioctl_capabilities', lambda fd: {})
    monkeypatch.setattr(_input, 'ioctl_EVIOCGEFFECTS', lambda fd: 16)
    monkeypatch.setattr('oversteer.seat_shaker_hd.grab', lambda dev: False)
    r, w = os.pipe()
    out = sp.PadOutput('/dev/input/event265', opener=lambda path: gate_mod.fd_input_device(path, w))
    assert out.ids == (0x54c, 0x9cc) and out.starts == (0.45, 0.20)
    out.dev.close()
    os.close(r)


def test_a_tone_reaches_the_node_through_the_output_and_the_relay_with_its_amplitude():
    """End to end, on the real clock: HdOutput's packets of a tone, through the daemon's relay at its pace and with
    the controller's input reports arriving on the same descriptor, come out at the node with the tone's frequency
    and a nonzero amplitude, then silence. (Not only the silence, and not nothing.)"""
    import threading
    from oversteer import seat_shaker_calrun as run
    from oversteer import seat_shaker_hd as hd
    from tests.test_seat_shaker_hd import FakeGuard
    node, far = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)     # the node: packets out, reports in
    node.setblocking(False)
    relay = sb.HdRelay(os.dup(node.fileno()), '/dev/hidraw9', watch=True)
    theirs = os.dup(relay.theirs.fileno())
    stop = threading.Event()

    def reports():
        while not stop.is_set():
            try:
                far.send(bytes(64))
            except OSError:
                return
            time.sleep(0.008)
    threading.Thread(target=reports, daemon=True).start()
    relay.start()
    out = hd.HdOutput('/dev/hidraw9', '/dev/input/event7', opener=lambda path: FakeGuard(path), raw_opener=lambda path: theirs)
    rig = run.Rig(None, out, {})
    try:
        hz = run.played_hz(160.0, 'low')
        side = (hz, 0.4, hd.RESONANCE[1], 0.0)
        rig.hold(0.4, side=side)
        rig.hold(0.2)
        time.sleep(0.05)
        far.setblocking(False)
        packets = []
        while True:
            try:
                packets.append(far.recv(256))
            except BlockingIOError:
                break
        tone = hd.packet(0, side, side)[2:10]
        silent = hd.NEUTRAL + hd.NEUTRAL
        assert tone != silent and tone[3] > 0x40                      # (the low band's amplitude byte: over its zero)
        played = [p for p in packets if p[2:10] == tone]
        assert len(played) >= 0.4 / sb.HD_GAP * 0.6                   # most of 0.4 s at one packet a gap
        assert all(sb.hd_packet_ok(p) for p in packets) and packets[-1][2:10] == silent
        assert packets.index(played[0]) == 0 and all(p[2:10] in (tone, silent) for p in packets)
        assert relay.sent == len(packets) and relay.refused == 0 and relay.reports > 10 and not relay.hung and not relay.done
    finally:
        stop.set()
        out.close(wait=True)
        relay.stop()
        node.close()
        far.close()
