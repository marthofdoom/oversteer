"""The seat-shaker controllers' motion sensors through the daemon's channel: read-only, a motion-sensor node of a
seat-shaker controller and nothing else; the gate's open_motion with a daemon, with one from before the request and
with none. Fakes only, as tests/test_shaker_hidden.py: a sysfs and /dev tree of the test's own, a socket in tmp_path."""
import fcntl
import os

import pytest

from oversteer import seat_shaker_gate as gate_mod
from oversteer.proxy import shaker_broker as sb
from tests.test_shaker_hidden import call, connect, make_tree, shaker_spec

MOTION = {'input103': '40', 'input73': '40', 'input104': '5'}       # (the DualShock's sensors, the Pro's IMU; its touchpad)


def opener(node, base, sysroot, read=False):
    return os.open(node, (os.O_RDONLY if read else os.O_WRONLY | os.O_APPEND) | os.O_CLOEXEC)


@pytest.fixture
def rig(tmp_path):
    tree = make_tree(tmp_path)
    for base in (tree.ds4, tree.pro):
        for folder in (base / 'input').iterdir():
            (folder / 'properties').write_text(MOTION.get(folder.name, '0') + '\n')
    spec = shaker_spec()
    tree.path = str(tmp_path / 'shaker.sock')
    tree.broker = sb.ShakerBroker(lambda: list(spec.sources.values()), path=tree.path, uids={0, os.getuid()},
                                  sysroot=tree.sys, devroot=tree.dev, opener=opener, peer_uid=lambda conn: os.getuid())
    tree.broker.start()
    tree.ds4_imu, tree.pro_imu = tree.dev + '/input/event266', tree.dev + '/input/event263'
    yield tree
    tree.broker.stop()


def test_a_motion_sensor_is_told_by_its_property_bit(tmp_path):
    for text, motion in (('40', True), ('0', False), ('5', False), ('0 40', True), ('40 0', False), ('', False), ('zz', False)):
        (tmp_path / 'properties').write_text(text + '\n')
        assert sb.is_motion(str(tmp_path)) is motion, text
    assert not sb.is_motion(str(tmp_path / 'none'))


def test_scan_marks_the_motion_nodes_and_list_names_them(rig):
    found = {dev.vendor: dev for dev in sb.scan(list(shaker_spec().sources.values()), rig.sys, rig.dev)}
    assert found[0x054c].motion == {rig.ds4_imu} and found[0x057e].motion == {rig.pro_imu}
    assert sb.device_of(rig.ds4_imu, rig.sys, rig.dev).motion == {rig.ds4_imu}
    sock = connect(rig.path)
    answer, fd = call(sock, {'op': 'list'})
    assert answer['read'] == sorted([rig.ds4_imu, rig.pro_imu]) and fd is None
    assert rig.ds4_imu in answer['nodes']                             # (still listed among the nodes, as before)
    sock.close()


def test_a_motion_sensor_is_handed_over_read_only(rig):
    with open(rig.ds4_imu, 'wb') as f:
        f.write(b'samples')
    sock = connect(rig.path)
    answer, fd = call(sock, {'op': 'open', 'node': rig.ds4_imu, 'mode': 'read', 'id': 3})
    assert answer == {'ok': True, 'mode': 'read', 'id': 3}
    assert fcntl.fcntl(fd, fcntl.F_GETFL) & os.O_ACCMODE == os.O_RDONLY
    assert os.read(fd, 16) == b'samples'
    with pytest.raises(OSError):
        os.write(fd, b'x')
    os.close(fd)
    answer, fd = call(sock, {'op': 'open', 'node': rig.pro_imu, 'mode': 'read'})
    assert answer == {'ok': True, 'mode': 'read'} and fd is not None
    os.close(fd)
    sock.close()


def test_nothing_but_a_motion_sensor_is_read(rig):
    sock = connect(rig.path)
    for node in ('/input/event265', '/input/event264', '/input/event267', '/hidraw22', '/hidraw24'):
        # the pads' buttons and sticks, the touchpad, the raw nodes (no relay is made for a read either)
        assert call(sock, {'op': 'open', 'node': rig.dev + node, 'mode': 'read'}) == (
            {'ok': False, 'error': 'only a motion sensor is read'}, None), node
    assert rig.broker._relays == []
    for node in (rig.dev + '/input/event25', rig.dev + '/hidraw3', '/etc/passwd', rig.dev + '/input/../input/event266', None):
        assert call(sock, {'op': 'open', 'node': node, 'mode': 'read'}) == (
            {'ok': False, 'error': 'not a seat-shaker device'}, None)             # the wheel, any other path
    for mode in ('rw', 'readwrite', '', None, 1, ['read']):
        assert call(sock, {'op': 'open', 'node': rig.ds4_imu, 'mode': mode}) == ({'ok': False, 'error': 'unknown mode'}, None)
    sock.close()


def test_a_plain_open_of_the_sensor_node_is_write_only_as_before(rig):
    sock = connect(rig.path)
    answer, fd = call(sock, {'op': 'open', 'node': rig.ds4_imu})
    assert answer == {'ok': True}                                     # (no "mode": what a client tells an old daemon by)
    assert fcntl.fcntl(fd, fcntl.F_GETFL) & os.O_ACCMODE == os.O_WRONLY
    os.close(fd)
    answer, fd = call(sock, {'op': 'open', 'node': rig.ds4_imu, 'mode': 'write'})
    assert answer == {'ok': True} and fcntl.fcntl(fd, fcntl.F_GETFL) & os.O_ACCMODE == os.O_WRONLY
    os.close(fd)
    sock.close()


def test_a_sensor_that_cannot_be_opened_is_an_error(rig):
    def refuse(node, base, sysroot, read=False):
        raise PermissionError(13, 'Permission denied')
    rig.broker._opener = refuse
    sock = connect(rig.path)
    assert call(sock, {'op': 'open', 'node': rig.ds4_imu, 'mode': 'read'}) == (
        {'ok': False, 'error': 'cannot open: Permission denied'}, None)
    sock.close()


def _char_tree(tmp_path, properties):
    """A sysroot that places /dev/null's device number under a controller's input device with these properties."""
    info = os.stat('/dev/null')
    base = tmp_path / 'sys' / 'devices' / 'usb1' / '0003:054C:05C4.0001'
    folder = base / 'input' / 'input7'
    (folder / 'event9').mkdir(parents=True)
    (folder / 'properties').write_text(properties + '\n')
    (tmp_path / 'sys' / 'dev' / 'char').mkdir(parents=True)
    (tmp_path / 'sys' / 'dev' / 'char' / '{}:{}'.format(os.major(info.st_rdev), os.minor(info.st_rdev))).symlink_to(folder / 'event9')
    return str(tmp_path / 'sys'), str(base)


def test_open_checked_reads_only_what_sysfs_calls_a_motion_sensor(tmp_path):
    sysroot, base = _char_tree(tmp_path / 'a', '40')
    fd = sb._open_checked('/dev/null', base, sysroot, read=True)
    try:
        assert fcntl.fcntl(fd, fcntl.F_GETFL) & os.O_ACCMODE == os.O_RDONLY
        assert fcntl.fcntl(fd, fcntl.F_GETFD) & fcntl.FD_CLOEXEC
    finally:
        os.close(fd)
    fd = sb._open_checked('/dev/null', base, sysroot)                 # (without `read`: write-only, whatever the node is)
    assert fcntl.fcntl(fd, fcntl.F_GETFL) & os.O_ACCMODE == os.O_WRONLY
    os.close(fd)
    before = set(os.listdir('/proc/self/fd'))
    sysroot, base = _char_tree(tmp_path / 'b', '0')                   # the pad's own node: its number, not a sensor
    with pytest.raises(PermissionError, match="not a motion sensor"):
        sb._open_checked('/dev/null', base, sysroot, read=True)
    with pytest.raises(PermissionError):                              # a sensor, of another controller
        sb._open_checked('/dev/null', base + 'x', _char_tree(tmp_path / 'c', '40')[0], read=True)
    info = os.stat('/dev/null')                                       # the real sysfs: /dev/null is under no input device
    where = os.path.realpath('/sys/dev/char/{}:{}'.format(os.major(info.st_rdev), os.minor(info.st_rdev)))
    with pytest.raises(PermissionError):
        sb._open_checked('/dev/null', os.path.dirname(where), read=True)
    assert set(os.listdir('/proc/self/fd')) == before


# -- the gate --

def test_gate_opens_a_sensor_through_the_daemon(rig):
    with open(rig.pro_imu, 'wb') as f:
        f.write(b'imu')
    g = gate_mod.Gate(rig.path, sysroot=rig.sys, devroot=rig.dev)
    fd = g.open_motion(rig.pro_imu)
    assert fcntl.fcntl(fd, fcntl.F_GETFL) & os.O_ACCMODE == os.O_RDONLY
    assert fcntl.fcntl(fd, fcntl.F_GETFD) & fcntl.FD_CLOEXEC
    assert os.read(fd, 8) == b'imu'
    os.close(fd)
    with pytest.raises(PermissionError, match="only a motion sensor is read"):
        g.open_motion(rig.dev + '/input/event265')                    # the daemon holds the pad and refuses: no direct open
    g.close()


def test_gate_opens_the_node_itself_without_a_daemon(tmp_path):
    node = tmp_path / 'event5'
    node.write_bytes(b'direct')
    g = gate_mod.Gate(str(tmp_path / 'no.sock'))
    fd = g.open_motion(str(node))
    assert fcntl.fcntl(fd, fcntl.F_GETFL) & os.O_ACCMODE == os.O_RDONLY and os.read(fd, 8) == b'direct'
    os.close(fd)
    with pytest.raises(OSError):
        g.open_motion(str(tmp_path / 'missing'))
    g.close()


def test_gate_opens_a_node_the_daemon_does_not_hold_itself(rig, tmp_path):
    node = tmp_path / 'event77'                                       # (a controller that is not hidden)
    node.write_bytes(b'mine')
    g = gate_mod.Gate(rig.path)
    fd = g.open_motion(str(node))
    assert os.read(fd, 8) == b'mine'
    os.close(fd)
    g.close()


@pytest.mark.skipif(os.getuid() == 0, reason="root opens the node whatever its mode")
def test_gate_tells_a_daemon_from_before_the_request(rig):
    """An older daemon ignores "mode" and hands over a write-only descriptor: closed, never used to read, and where
    the hidden node cannot be opened here the error says to install the service again."""
    plain = rig.broker._do

    def old(conn, request):
        request = dict(request)
        request.pop('mode', None)
        answer, fd = plain(conn, request)
        answer.pop('read', None)
        return answer, fd
    rig.broker._do = old
    rig.broker._opener = lambda node, base, sysroot: os.open(os.devnull, os.O_WRONLY | os.O_CLOEXEC)    # (root's open)
    os.chmod(rig.ds4_imu, 0)                                          # (hidden: root's alone)
    before = set(os.listdir('/proc/self/fd'))
    g = gate_mod.Gate(rig.path)
    with pytest.raises(PermissionError, match="older than this version"):
        g.open_motion(rig.ds4_imu)
    g.close()
    assert set(os.listdir('/proc/self/fd')) <= before                 # the write-only descriptor was closed
