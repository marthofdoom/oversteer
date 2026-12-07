"""The hidden seat-shaker controllers: the 'shaker' spec and its hide rules, the daemon's channel (peer check, only
shaker devices, write-only descriptors, lights), the shaker's gate with its fallback, and what the window says.
Fakes only: a sysfs and /dev tree of the test's own, regular files for device nodes, a socket in tmp_path."""
import fcntl
import json
import os
import socket
import struct
import time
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


def shaker_spec(outputs=('hd', 'pad:' + DS4_NAME), pads=None):
    return eqm.build_shaker_spec(outputs, {DS4_NAME: (0x054c, 0x05c4)} if pads is None else pads)


def make_tree(tmp_path):
    """A sysfs with a DualShock 4 (pad, motion sensors, touchpad, light bar), a Switch Pro (pad, IMU, player LEDs) and a
    wheel, and a /dev of regular files."""
    sys, dev = tmp_path / 'sys', tmp_path / 'dev'
    (sys / 'class' / 'hidraw').mkdir(parents=True)
    (sys / 'class' / 'input').mkdir(parents=True)
    (dev / 'input').mkdir(parents=True)

    def hid(port, hid_name, vendor, product, name, hidraw, inputs, leds, minor):
        base = sys / 'devices' / 'usb1' / port / hid_name
        (base / 'hidraw' / hidraw).mkdir(parents=True)
        (base / 'uevent').write_text('DRIVER=x\nHID_ID=0003:0000{:04X}:0000{:04X}\nHID_NAME={}\n'.format(vendor, product, name))
        (base / 'hidraw' / hidraw / 'dev').write_text('235:{}\n'.format(minor))
        (base / 'hidraw' / hidraw / 'device').symlink_to(base)
        (sys / 'class' / 'hidraw' / hidraw).symlink_to(base / 'hidraw' / hidraw)
        (dev / hidraw).write_text('')
        for index, (input_name, label, event) in enumerate(inputs):
            folder = base / 'input' / input_name
            (folder / 'id').mkdir(parents=True)
            (folder / event).mkdir()
            (folder / 'name').write_text(label + '\n')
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
              [('input102:red', 255), ('input102:green', 255), ('input102:blue', 255), ('input102:global', 1)], 24)
    pro = hid('1-1.4', PRO_HID, 0x057e, 0x2009, 'Nintendo Co., Ltd. Pro Controller', 'hidraw22',
              [('input72', 'Nintendo Co., Ltd. Pro Controller', 'event264'),
               ('input73', 'Nintendo Co., Ltd. Pro Controller (IMU)', 'event263')],
              [(PRO_HID + ':green:player-{}'.format(i), 1) for i in (1, 2, 3, 4)] + [(PRO_HID + ':blue:player-5', 1)], 22)
    hid('1-1.1', WHEEL_HID, 0x046d, 0xc24f, 'G29 Wheel', 'hidraw3', [('input5', 'G29 Wheel', 'event25')],
        [(WHEEL_HID + '::RPM1', 1)], 3)
    return SimpleNamespace(sys=str(sys), dev=str(dev), ds4=ds4, pro=pro)


def leds(base):
    return {p.name.rsplit(':', 1)[1]: int((p / 'brightness').read_text())
            for p in sorted((base / 'leds').iterdir())}


def fake_open(node, expected):
    return os.open(node, os.O_WRONLY | os.O_CLOEXEC)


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
    assert eqm.hidden_shaker_outputs(('pad:', 'hd', 'audio', 'pad:Foo')) == ('hd', 'pad:Foo')    # the unnamed first pad never
    assert eqm.build_shaker_spec(('pad:', 'audio'), {'Foo': (1, 2)}) is None
    assert eqm.build_shaker_spec(('pad:G29 Wheel',), {}) is None                 # typed by hand, no rumble pad of that name
    first = shaker_spec()
    unplugged = eqm.build_shaker_spec(('hd', 'pad:' + DS4_NAME), {}, previous=first)
    assert eqm.shaker_signature(unplugged) == eqm.shaker_signature(first)        # unplugging it asks for no install
    assert eqm.shaker_signature(None) == frozenset()
    odd = eqm.build_shaker_spec(('pad:Pad é',), {'Pad é': (0x1234, 0x5678)})         # a name the rules cannot carry
    assert [(s.vendor, s.product, s.name) for s in odd.sources.values()] == [(0x1234, 0x5678, None)]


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
    for vendor, product in (('054c', '05c4'), ('057e', '2009')):
        usb = 'ATTRS{{idVendor}}=="{}", ATTRS{{idProduct}}=="{}"'.format(vendor, product)
        hid = 'KERNELS=="*:{}:{}.*"'.format(vendor.upper(), product.upper())
        for match in (usb, hid):                                     # (by HID name too: Bluetooth has no idVendor)
            assert 'SUBSYSTEM=="input", KERNEL=="event*|js*|mouse*", {}, MODE="0600", GROUP="root"'.format(match) in mode
            assert 'SUBSYSTEM=="hidraw", {}, MODE="0600", GROUP="root"'.format(match) in mode
            assert 'SUBSYSTEM=="input", KERNEL=="event*|js*|mouse*", {}, TAG-="uaccess"'.format(match) in tag
            assert 'SUBSYSTEM=="hidraw", {}, TAG-="uaccess"'.format(match) in tag
            assert 'SUBSYSTEM=="input", KERNEL=="event*", {}, ENV{{LIBINPUT_IGNORE_DEVICE}}="1"'.format(match) in tag
    assert not any('LIBINPUT' in line for line in mode)
    spec.enabled = False
    assert '054c' not in manager.hide_rules(specs)


def test_a_proxy_source_gets_no_desktop_rule_and_the_shaker_entry_wins():
    from tests.test_combine_shaker import dev, WHEEL, PAD
    combined = eqm.build_combined_spec(dev(**WHEEL), [dev(**PAD)])
    combined = ProxySpec.from_dict(combined.to_dict())
    combined.enabled = True
    text = manager.hide_rules({combined.id: combined}, 'TAG-="uaccess"', desktop=True)
    assert '046d' in text and 'LIBINPUT' not in text and 'mouse*' not in text       # a combined source: the desktop keeps it
    both = {combined.id: combined, 'seat-shaker': shaker_spec(('hd',))}
    text = manager.hide_rules(both, 'TAG-="uaccess"', shaker=('hd',), desktop=True)
    assert text.count('ENV{LIBINPUT_IGNORE_DEVICE}') == 2 and '046d' in text
    kinds = {(v, p): kind for v, p, _label, kind in manager.hidden_sources(both)}
    assert kinds[(0x057e, 0x2009)] == KIND_SHAKER                    # listed by both: hidden as the shaker's


def test_rules_file_order():
    tag, mode = os.path.basename(manager.HIDE_TAG_RULES_FILE), os.path.basename(manager.HIDE_RULES_FILE)
    # after everything that tags a pad for the user (70-uaccess: ID_INPUT_JOYSTICK; 60-steam-input; game-devices-udev's
    # 71-*-controllers), before logind applies the tags; the mode after every other rule
    assert '70-uaccess.rules' < '71-sony-controllers.rules' < '71-xbox-controllers.rules' < tag < '73-seat-late.rules'
    assert mode > '99-steam.rules' and manager.HIDE_TAG_RULES_FILE not in manager.STALE_RULES_FILES
    assert '/etc/udev/rules.d/71-oversteer-proxy-hide.rules' in manager.STALE_RULES_FILES


def test_the_service_may_reach_hidraw_and_the_leds():
    from oversteer.proxy import install
    assert 'DeviceAllow=char-hidraw rw' in install.UNIT_TEMPLATE
    assert 'ProtectKernelTunables=' not in install.UNIT_TEMPLATE                  # (it makes /sys read-only: no LED writes)
    assert 'proxy/shaker_broker.py' in install.DAEMON_FILES
    import ast
    import inspect
    tree = ast.parse(inspect.getsource(sb))                          # the daemon's copy has no GUI modules: stdlib only
    assert not [n for n in ast.walk(tree) if isinstance(n, ast.ImportFrom)]


# -- what the daemon finds --

def test_scan_finds_only_shaker_devices_with_all_their_nodes(tmp_path):
    tree = make_tree(tmp_path)
    found = {d.name: d for d in sb.scan(list(shaker_spec().sources.values()), tree.sys, tree.dev)}
    assert set(found) == {DS4_NAME, 'Nintendo Co., Ltd. Pro Controller'}
    d = tree.dev
    assert set(found[DS4_NAME].nodes) == {d + '/hidraw24', d + '/input/event265', d + '/input/event266', d + '/input/event267'}
    assert found[DS4_NAME].nodes[d + '/hidraw24'] == '235:24'
    assert set(found[DS4_NAME].leds) == {'red', 'green', 'blue', 'global'}
    assert set(found['Nintendo Co., Ltd. Pro Controller'].nodes) == {d + '/hidraw22', d + '/input/event264', d + '/input/event263'}
    assert sb.scan([], tree.sys, tree.dev) == []
    other = eqm.build_shaker_spec(('pad:Some Other Pad',), {'Some Other Pad': (0x054c, 0x05c4)})
    assert sb.scan(list(other.sources.values()), tree.sys, tree.dev) == []       # same ids, another name: not it


def test_open_checked_is_write_only_and_wants_the_listed_character_device(tmp_path):
    info = os.stat('/dev/null')
    fd = sb._open_checked('/dev/null', '{}:{}'.format(os.major(info.st_rdev), os.minor(info.st_rdev)))
    try:
        assert fcntl.fcntl(fd, fcntl.F_GETFL) & os.O_ACCMODE == os.O_WRONLY
        assert fcntl.fcntl(fd, fcntl.F_GETFD) & fcntl.FD_CLOEXEC
    finally:
        os.close(fd)
    with pytest.raises(PermissionError):
        sb._open_checked('/dev/null', '999:999')                     # not the device sysfs lists
    plain = tmp_path / 'hidraw9'
    plain.write_text('')
    with pytest.raises(PermissionError):
        sb._open_checked(str(plain), '235:9')                        # not a character device
    link = tmp_path / 'hidraw8'
    link.symlink_to('/dev/null')
    with pytest.raises(OSError):
        sb._open_checked(str(link), '1:3')                           # a link is not followed


# -- the channel --

def test_socket_is_the_owners_alone(rig):
    assert os.stat(rig.path).st_mode & 0o777 == 0o600


def test_list_open_and_refusals(rig):
    sock = connect(rig.path)
    answer, fd = call(sock, {'op': 'list'})
    assert answer['ok'] and fd is None
    assert set(answer['nodes']) == {rig.dev + n for n in ('/hidraw22', '/hidraw24', '/input/event263', '/input/event264',
                                                          '/input/event265', '/input/event266', '/input/event267')}
    answer, fd = call(sock, {'op': 'open', 'node': rig.dev + '/hidraw22'})
    assert answer == {'ok': True} and fd is not None
    os.write(fd, b'\x10packet')
    os.close(fd)
    assert open(rig.dev + '/hidraw22', 'rb').read() == b'\x10packet'           # the shaker writes to the device itself
    for node in (rig.dev + '/hidraw3', rig.dev + '/input/event25', '/etc/passwd', rig.dev + '/input/../hidraw22', None, 7):
        answer, fd = call(sock, {'op': 'open', 'node': node})                    # the wheel, any other path
        assert answer == {'ok': False, 'error': 'not a seat-shaker device'} and fd is None
        assert call(sock, {'op': 'lights', 'node': node, 'on': True})[0]['ok'] is False
    assert call(sock, {'op': 'read', 'node': rig.dev + '/hidraw22'})[0] == {'ok': False, 'error': 'unknown request'}
    assert call(sock, None, raw=b'not json')[0]['ok'] is False
    assert call(sock, None, raw=b'[1]')[0]['ok'] is False
    assert call(sock, {'op': 'list'})[0]['ok']                       # (and it still answers)
    sock.close()


def test_a_node_that_cannot_be_opened_is_an_error_not_a_descriptor(rig):
    rig.broker._opener = sb._open_checked                            # the real check on the fake tree: regular files
    sock = connect(rig.path)
    answer, fd = call(sock, {'op': 'open', 'node': rig.dev + '/hidraw22'})
    assert answer['ok'] is False and answer['error'].startswith('cannot open') and fd is None
    sock.close()


def test_another_user_is_turned_away(rig):
    rig.uid = 4242
    sock = connect(rig.path)
    sock.send(json.dumps({'op': 'list'}).encode())
    try:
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
    assert {(d['name'], d['id'], d['lit']) for d in status['devices']} == {
        (DS4_NAME, '054c:05c4', False), ('Nintendo Co., Ltd. Pro Controller', '057e:2009', False)}
    assert rig.dev + '/hidraw24' in next(d for d in status['devices'] if d['id'] == '054c:05c4')['nodes']


# -- the lights --

def test_lights_are_off_until_asked_and_off_again_when_the_client_goes(rig):
    off_ds4 = {'red': 0, 'green': 0, 'blue': 0, 'global': 0}
    off_pro = {'player-1': 0, 'player-2': 0, 'player-3': 0, 'player-4': 0, 'player-5': 0}
    assert leds(rig.ds4) == off_ds4 and leds(rig.pro) == off_pro     # found lit (the driver's), put out at first sight
    sock = connect(rig.path)
    assert call(sock, {'op': 'lights', 'node': rig.dev + '/input/event265', 'on': True})[0] == {'ok': True, 'leds': 4}
    assert leds(rig.ds4) == {'red': 0, 'green': 0, 'blue': 64, 'global': 1} and leds(rig.pro) == off_pro
    assert call(sock, {'op': 'lights', 'node': rig.dev + '/hidraw22', 'on': True})[0] == {'ok': True, 'leds': 5}
    assert leds(rig.pro) == dict(off_pro, **{'player-1': 1})
    assert next(d for d in rig.broker.status()['devices'] if d['id'] == '057e:2009')['lit']
    assert call(sock, {'op': 'lights', 'node': rig.dev + '/hidraw22', 'on': False})[0]['ok']
    assert leds(rig.pro) == off_pro and leds(rig.ds4)['blue'] == 64
    assert call(sock, {'op': 'lights', 'node': rig.dev + '/hidraw22', 'on': 'yes'})[0]['ok']     # only true is on
    assert leds(rig.pro) == off_pro
    sock.close()                                                     # the shaker exits or crashes
    assert wait_for(lambda: leds(rig.ds4) == off_ds4)
    wheel_led = os.path.join(rig.sys, 'devices', 'usb1', '1-1.1', WHEEL_HID, 'leds', WHEEL_HID + '::RPM1', 'brightness')
    assert open(wheel_led).read().strip() == '1'                     # never a device that is not the shaker's


def test_a_light_stays_while_another_client_plays_and_goes_with_the_daemon(rig):
    node = rig.dev + '/hidraw24'
    a, b = connect(rig.path), connect(rig.path)
    call(a, {'op': 'lights', 'node': node, 'on': True})
    call(b, {'op': 'lights', 'node': node, 'on': True})
    assert call(a, {'op': 'lights', 'node': node, 'on': False})[0] == {'ok': True, 'leds': 0}
    assert leds(rig.ds4)['blue'] == 64
    a.close()
    call(b, {'op': 'list'})
    assert leds(rig.ds4)['blue'] == 64
    rig.broker.stop()                                                # the daemon stops with b still connected
    assert leds(rig.ds4)['blue'] == 0 and not os.path.exists(rig.path)
    b.close()


def test_a_replugged_controller_is_put_out_again(rig):
    sock = connect(rig.path)
    call(sock, {'op': 'lights', 'node': rig.dev + '/hidraw24', 'on': True})
    new = rig.ds4.parent / '0003:054C:05C4.01D2'                     # unplugged and back: a new HID device, lit by the driver
    os.rename(rig.ds4, new)
    for name in ('hidraw24',):
        link = os.path.join(rig.sys, 'class', 'hidraw', name)
        os.unlink(link)
        os.symlink(new / 'hidraw' / name, link)
        os.unlink(new / 'hidraw' / name / 'device')
        os.symlink(new, new / 'hidraw' / name / 'device')
    for index, event in ((102, 'event265'), (103, 'event266'), (104, 'event267')):
        link = os.path.join(rig.sys, 'class', 'input', event)
        os.unlink(link)
        os.symlink(new / 'input' / 'input{}'.format(index) / event, link)
    (new / 'leds' / 'input102:blue' / 'brightness').write_text('255\n')
    sb.SWEEPS, saved = (0.01,), sb.SWEEPS
    try:
        rig.broker.poke()                                            # (the manager's udev monitor)
        assert wait_for(lambda: leds(new)['blue'] == 0)
    finally:
        sb.SWEEPS = saved
    sock.close()


def test_unknown_led_layouts_are_left_alone(tmp_path):
    tree = make_tree(tmp_path)
    wheel = SimpleNamespace(vendor=0x046d, product=0xc24f, name=None)
    dev = sb.scan([wheel], tree.sys, tree.dev)[0]
    assert sb.lights_values(dev, True) == {} and sb.lights_values(dev, False) == {} and sb.write_lights(dev, False) == 0


# -- the shaker's gate --

def make_gate(rig, **kw):
    opened = []
    kw.setdefault('wrap', lambda node, fd: SimpleNamespace(path=node, fd=fd))
    g = gate_mod.Gate(rig.path, direct_event=lambda node: opened.append(node) or 'direct:' + node,
                      direct_raw=lambda node: opened.append(node) or -1, **kw)
    return g, opened


def test_gate_gets_the_daemons_descriptor(rig):
    g, direct = make_gate(rig)
    fd = g.open_raw(rig.dev + '/hidraw22')
    assert fd >= 0 and not direct
    assert fcntl.fcntl(fd, fcntl.F_GETFD) & fcntl.FD_CLOEXEC         # not inherited by anything the shaker starts
    os.write(fd, b'hd')
    os.close(fd)
    assert open(rig.dev + '/hidraw22', 'rb').read() == b'hd'
    dev = g.open_event(rig.dev + '/input/event264')
    assert dev.path == rig.dev + '/input/event264' and not direct
    os.close(dev.fd)
    assert g.note(rig.dev + '/hidraw22') == '' and g.note(rig.dev + '/input/event264') == ''
    g.close()


def test_gate_falls_back_when_no_daemon_runs(tmp_path):
    g, direct = make_gate(SimpleNamespace(path=str(tmp_path / 'none.sock')))
    assert g.open_event('/dev/input/event5') == 'direct:/dev/input/event5'
    assert g.open_raw('/dev/hidraw5') == -1 and direct == ['/dev/input/event5', '/dev/hidraw5']
    assert g.note('/dev/input/event5') == gate_mod.NOTE_DOWN == "visible to games: proxy daemon not running"
    assert g.note('/dev/input/event99') == ''                        # never opened here: nothing to say
    g.sync_lights({'/dev/input/event5': True})                       # nobody to tell: nothing raised, nothing kept
    assert g._lights == {}
    assert sp.output_light(True, True, g.note('/dev/hidraw5')) == (
        'amber', "Playing; visible to games: proxy daemon not running.")
    assert sp.output_light(True, True, '') == ('green', "Playing.")


def test_gate_does_not_hammer_a_missing_daemon(tmp_path):
    now = [100.0]
    g = gate_mod.Gate(str(tmp_path / 'none.sock'), clock=lambda: now[0], direct_event=lambda node: node)
    tries = []
    real = socket.socket

    def counting(*a, **kw):
        tries.append(1)
        return real(*a, **kw)
    gate_mod.socket.socket, saved = counting, gate_mod.socket.socket
    try:
        for _ in range(50):
            g.open_event('/dev/input/event5')
            g.sync_lights({'/dev/input/event5': True})
        assert len(tries) == 1
        now[0] += gate_mod.RETRY + 0.1
        g.open_event('/dev/input/event5')
        assert len(tries) == 2
    finally:
        gate_mod.socket.socket = saved


def test_gate_pending_until_the_daemon_lists_the_device(rig):
    spec = shaker_spec(('hd',))                                      # the DualShock's install has not gone through yet
    rig.broker.sources = lambda: list(spec.sources.values())
    now = [10.0]
    g, direct = make_gate(rig, clock=lambda: now[0])
    node = rig.dev + '/input/event265'
    assert g.open_event(node) == 'direct:' + node
    assert g.note(node) == gate_mod.NOTE_PENDING
    rig.broker.sources = lambda: list(shaker_spec().sources.values())            # installed: hidden now
    assert g.note(node) == gate_mod.NOTE_PENDING                     # (the list is kept LIST_TTL)
    now[0] += gate_mod.LIST_TTL + 0.1
    assert g.note(node) == ''
    g.close()


def test_gate_lights_follow_and_are_told_again_to_a_new_daemon(rig):
    now = [10.0]
    g, _ = make_gate(rig, clock=lambda: now[0])
    node = rig.dev + '/hidraw24'
    g.sync_lights({node: False})
    assert leds(rig.ds4)['blue'] == 0
    g.sync_lights({node: True})
    assert leds(rig.ds4)['blue'] == 64
    sent = []
    g._call, real = (lambda request: sent.append(request) or real(request)), g._call
    g.sync_lights({node: True})
    assert sent == []                                                # only a change is sent
    g.sync_lights({})                                                # the output closed, or the shaker is off
    assert sent == [{'op': 'lights', 'node': node, 'on': False}] and leds(rig.ds4)['blue'] == 0
    g.sync_lights({node: True})
    rig.broker.stop()                                                # an install restarts the daemon
    assert leds(rig.ds4)['blue'] == 0
    rig.broker = sb.ShakerBroker(rig.broker.sources, path=rig.path, uids={os.getuid()}, sysroot=rig.sys, devroot=rig.dev,
                                 opener=fake_open)
    rig.broker.start()
    g.sync_lights({node: True})                                      # notices the old one is gone
    now[0] += gate_mod.RETRY + 0.1
    g.sync_lights({node: True})
    assert leds(rig.ds4)['blue'] == 64
    g.close()                                                        # the process ends
    assert wait_for(lambda: leds(rig.ds4)['blue'] == 0)


def test_gate_drops_a_daemon_that_does_not_answer(tmp_path, monkeypatch):
    monkeypatch.setattr(gate_mod, 'TIMEOUT', 0.05)
    path = str(tmp_path / 'mute.sock')
    listener = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    listener.bind(path)
    listener.listen(1)
    g, direct = make_gate(SimpleNamespace(path=path))
    assert g.open_raw('/dev/hidraw5') == -1 and not g.connected()   # timed out: the direct open, the connection dropped
    assert g.note('/dev/hidraw5') == gate_mod.NOTE_DOWN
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
    def __init__(self, note=''):
        self.opened, self.lights, self.closed, self._note = [], [], False, note

    def open_event(self, node):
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


def test_pad_ids_from_sysfs(tmp_path):
    base = tmp_path / 'event5' / 'device' / 'id'
    base.mkdir(parents=True)
    (base / 'vendor').write_text('054c\n')
    (base / 'product').write_text('05c4\n')
    assert sp.pad_ids([('/dev/input/event5', 'Pad A'), ('/dev/input/event6', 'Gone')], root=str(tmp_path)) == {'Pad A': (0x054c, 0x05c4)}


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
