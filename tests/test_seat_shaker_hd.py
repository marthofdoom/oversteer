"""The seat shaker's Switch Pro Controller output (seat_shaker_hd): the rumble encoding against the documented tables,
the mapping from the synth, device detection from a fake sysfs, the raw output and its place in the shaker process.
Fakes only: no device node is opened and nothing is sent to a controller."""
import os
import pickle
import socket
import threading
import time

import pytest
from evdev import ecodes

from oversteer import seat_shaker as ss
from oversteer import seat_shaker_hd as hd
from oversteer import seat_shaker_process as sp
from oversteer.telemetry_formats import Sample

# Rows of dekuNukem's rumble_data_table.md (the kernel's joycon_rumble_frequencies, same layout: the high band's two
# bytes as byte 0 << 8 | byte 1, the low band's byte, Hz) and of its amplitude table (high byte, low 16 bits, x 1000)
FREQ_ROWS = ((0x0000, 0x01, 41), (0x0000, 0x0A, 50), (0x0000, 0x10, 57), (0x0000, 0x20, 80), (0x0400, 0x21, 82),
             (0x2800, 0x2a, 99), (0x4c00, 0x33, 121), (0x7c00, 0x3f, 157), (0x8000, 0x40, 160), (0xa800, 0x4a, 199),
             (0xd000, 0x54, 247), (0xfc00, 0x5f, 313), (0x0001, 0x60, 320), (0x0401, 0x61, 327), (0x3c01, 0x6f, 443),
             (0x7c01, 0x7f, 626), (0x8001, 0x00, 640), (0xc001, 0x00, 905), (0xf801, 0x00, 1226), (0xfc01, 0x00, 1253))
AMP_ROWS = ((0x00, 0x0040, 0), (0x02, 0x8040, 10), (0x04, 0x0041, 12), (0x1e, 0x8047, 112), (0x20, 0x0048, 117),
            (0x3e, 0x804f, 225), (0x40, 0x0050, 230), (0x62, 0x8058, 332), (0x80, 0x0060, 460), (0x9a, 0x8066, 609),
            (0xa0, 0x0068, 650), (0xc6, 0x8071, 981), (0xc8, 0x0072, 1003))


def kernel_encode(freq_low, freq_high, amp):
    """hid-nintendo.c joycon_encode_rumble over the rows above (one amplitude for both bands, as the driver does)."""
    high = next(h for h, _l, f in FREQ_ROWS if f == freq_high)
    low = next(l for _h, l, f in FREQ_ROWS if f == freq_low)
    amp_high, amp_low = next((h, l) for h, l, a in AMP_ROWS if a == amp)
    return bytes(((high >> 8) & 0xFF, (high & 0xFF) + amp_high, low + ((amp_low >> 8) & 0xFF), amp_low & 0xFF))


def test_frequencies_encode_as_the_documented_table():
    for high, low, hz in FREQ_ROWS:
        if hz >= 82:
            value = hd.encode_high(hz)
            assert ((value & 0xFF) << 8 | value >> 8) == high, hz
        if hz <= 626:
            assert hd.encode_low(hz) == low, hz
    assert hd.encode_low(20.0) == 0x01 and hd.encode_low(5000.0) == 0x7F          # clamped to the band
    assert hd.encode_high(20.0) == 0x004 and hd.encode_high(5000.0) == 0x1FC


def test_amplitudes_encode_as_the_documented_table_and_match_the_kernels_bytes():
    assert len(hd.AMPLITUDES) == 101 and list(hd.AMPLITUDES) == sorted(hd.AMPLITUDES)
    for amp_high, amp_low, amp in AMP_ROWS:
        step = hd.amp_step(amp / 1000.0)
        assert step * 2 == amp_high and (0x40 + step // 2) | (0x8000 if step & 1 else 0) == amp_low
        for f_low, f_high in ((160, 320), (41, 82), (626, 1253), (99, 443)):
            assert hd.encode_side(f_low, amp / 1000.0, f_high, amp / 1000.0) == \
                (kernel_encode(f_low, f_high, amp) if amp else hd.NEUTRAL)
    assert hd.amp_step(0.004) == 0 and hd.amp_step(-1.0) == 0 and hd.amp_step(float('nan')) == 0
    assert hd.amp_step(5.0) == 100 and hd.amp_step(0.0108) == 1 and hd.amp_step(0.0112) == 2      # the nearest step


def test_neutral_and_each_bands_own_amplitude():
    assert hd.NEUTRAL == bytes.fromhex('00014040') == kernel_encode(160, 320, 0)
    assert hd.encode_side(160.0, 0.0, 320.0, 0.0) == hd.NEUTRAL
    only_low = hd.encode_side(160.0, 0.46, 320.0, 0.0)
    assert only_low == bytes((0x00, 0x01, 0x40, 0x60))                 # high amplitude bits 0, low 0x60
    only_high = hd.encode_side(160.0, 0.0, 320.0, 0.46)
    assert only_high == bytes((0x00, 0x81, 0x40, 0x40))
    assert hd.encode_side(160.0, 0.47, 320.0, 0.0)[2:] == bytes((0xC0, 0x60))      # an odd step: bit 7 of byte 2


def test_packet_is_the_drivers_rumble_report_with_a_wrapping_counter():
    p = hd.packet(3, (160.0, 0.46, 320.0, 0.46), None)
    assert len(p) == 10 and p[0] == 0x10 and p[1] == 3
    assert p[2:6] == kernel_encode(160, 320, 460) and p[6:] == hd.NEUTRAL       # left first, then right
    assert hd.packet(16)[1] == 0 and hd.packet(31)[1] == 15 and hd.packet(0)[2:] == hd.NEUTRAL * 2


def test_beat_pairs_are_table_frequencies_the_traction_frequency_apart():
    mapper = hd.HdMapper()
    for kind, beat in hd.BEATS.items():
        low, high = mapper.pairs[kind]
        assert abs((high - low) - beat) < 1.5 and 120.0 < low < high < 200.0
        assert hd.code_hz(hd.freq_code(low)) == low and hd.LOW_HZ[0] <= low and high >= hd.HIGH_HZ[0]


def sample(**kw):
    s = Sample(rpm=kw.pop('rpm', 3000.0))
    for k, v in kw.items():
        setattr(s, k, v)
    return s


def parts_of(s, seconds=0.5):
    synth = ss.Synth()
    synth.update(s)
    synth.render(int(seconds * synth.rate))
    return synth.parts


def test_synth_reports_what_the_block_was_made_of():
    parts = parts_of(sample(rpm=6000.0, throttle=1.0, max_rpm=8000.0, cylinders=4))
    assert abs(parts['hz'] - 200.0) < 1.0 and 0.3 < parts['engine'] <= ss.ENGINE_PEAK
    assert parts['spin'] == parts['lock'] == parts['abs'] == 0.0
    spin = parts_of(sample(rpm=6000.0, throttle=1.0, speed=20.0, drivetrain='rwd', slip_kind='normalised',
                           slip_ratio=(0.0, 0.0, 3.0, 3.0)))
    assert spin['spin'] > 0.5
    synth = ss.Synth()
    synth.set_levels(0.5, 0.0)
    synth.update(sample(rpm=6000.0, throttle=1.0, max_rpm=8000.0, speed=20.0, drivetrain='rwd', slip_kind='normalised',
                        slip_ratio=(0.0, 0.0, 3.0, 3.0)))
    synth.render(500)
    assert synth.parts['spin'] == 0.0 and abs(synth.parts['engine'] - 0.5 * parts['engine']) < 0.02    # the levels


def test_engine_plays_its_firing_frequency_and_harmonic_on_both_actuators():
    mapper = hd.HdMapper()
    left, right = mapper.bands(parts_of(sample(rpm=6000.0, throttle=1.0, max_rpm=8000.0, cylinders=4)))
    assert left == right and abs(left[0] - 200.0) < 1.0 and abs(left[2] - 400.0) < 2.0
    assert left[1] > 0.25 and abs(left[3] - 0.4 * left[1]) < 1e-6          # the synth's 1 : 0.4
    idle = mapper.engine({'hz': 30.0, 'engine': 0.2})                      # 900 rpm, 4 cylinders: under the band
    assert idle[0] == 60.0 and idle[2] == 120.0                            # an octave up
    top = mapper.engine({'hz': 900.0, 'engine': 0.2})
    assert top[0] == hd.LOW_HZ[1] and top[2] == 2 * hd.LOW_HZ[1]
    assert mapper.engine({'hz': 2000.0, 'engine': 0.2, 'thump': 5.0})[1] == 1.0     # never over full
    assert mapper.bands({'hz': 0.0, 'engine': 0.0}) == (None, None)
    assert mapper.bands({'hz': 100.0, 'engine': 0.001}) == (None, None)


def test_traction_plays_on_the_right_actuator_as_a_beat_or_as_hopping_noise():
    mapper = hd.HdMapper()
    engine = {'hz': 200.0, 'engine': 0.4}
    left, right = mapper.bands(dict(engine, spin=0.6))
    assert left == mapper.engine(engine)                                   # the engine stays on the left
    assert (right[0], right[2]) == mapper.pairs['spin'] and right[1] == right[3] == 0.3     # peaks at the part's 0.6
    assert (mapper.bands(dict(engine, lock=0.5, spin=0.2))[1][0::2]) == mapper.pairs['lock']    # the larger part
    assert (mapper.bands(dict(engine, abs=0.5))[1][0::2]) == mapper.pairs['abs']
    seen = set()
    for _ in range(20):
        low, a_low, high, a_high = mapper.bands(dict(engine, slide=0.5))[1]
        assert 90.0 <= low <= 200.0 <= high <= 400.0 and abs(a_low - 0.35) < 1e-9 and a_low == a_high
        seen.add(round(low))
    assert len(seen) > 10                                                  # a new frequency with every packet
    assert mapper.bands({'hz': 0.0, 'engine': 0.0, 'spin': 0.6})[0] is None      # traction without an engine
    assert mapper.bands(dict(engine, spin=2.0, slide=2.0))[1][1] <= 0.5


# -- detection --

def _hid(root, node, hid_id, driver='nintendo', inputs=(('input5', 'Nintendo Co., Ltd. Pro Controller', '107030000 0', 'event7'),
                                                         ('input6', 'Nintendo Co., Ltd. Pro Controller (IMU)', '0', 'event6'))):
    base = root / node / 'device'
    base.mkdir(parents=True)
    (base / 'uevent').write_text("DRIVER={}\nHID_ID={}\nHID_NAME=Nintendo Co., Ltd. Pro Controller\n".format(driver, hid_id))
    for name, title, ff, event in inputs:
        (base / 'input' / name / 'capabilities').mkdir(parents=True)
        (base / 'input' / name / 'capabilities' / 'ff').write_text(ff + '\n')
        (base / 'input' / name / 'name').write_text(title + '\n')
        (base / 'input' / name / event).mkdir()


def test_the_pro_controller_is_found_in_sysfs_without_opening_a_node(tmp_path, monkeypatch):
    _hid(tmp_path, 'hidraw3', '0003:0000057E:00002009')
    _hid(tmp_path, 'hidraw4', '0003:0000046D:0000C24F')                    # a wheel: never a candidate
    _hid(tmp_path, 'hidraw5', '0005:0000057E:00002009')                    # a second one on Bluetooth
    _hid(tmp_path, 'hidraw6', '0003:0000057E:00002009', driver='hid-generic', inputs=())
    _hid(tmp_path, 'hidraw7', '0005:0000057E:00002006')                    # a Joy-Con: not played raw, not listed
    monkeypatch.setattr('builtins.open', _no_dev_open(open))
    asked = []

    def access(path, mode):
        asked.append(path)
        return True
    found = hd.hd_candidates(str(tmp_path), '/dev', access)
    assert [c['hidraw'] for c in found] == ['/dev/hidraw3', '/dev/hidraw5', '/dev/hidraw6']
    usb, bt, generic = found
    assert usb == {'name': 'Nintendo Co., Ltd. Pro Controller', 'hidraw': '/dev/hidraw3', 'event': '/dev/input/event7',
                   'raw': True, 'reason': ''}
    assert not bt['raw'] and 'Bluetooth' in bt['reason'] and bt['event'] == '/dev/input/event7'
    assert not generic['raw'] and generic['event'] is None and 'driver' in generic['reason']
    assert set(asked) == {'/dev/hidraw3', '/dev/input/event7'}
    denied = hd.hd_candidates(str(tmp_path), '/dev', lambda path, mode: 'hidraw' not in path)[0]
    assert not denied['raw'] and '/dev/hidraw3' in denied['reason'] and denied['event']
    assert hd.hd_candidates(str(tmp_path / 'none')) == []


def _no_dev_open(real):
    def opener(path, *a, **kw):
        assert not str(path).startswith('/dev/'), path
        return real(path, *a, **kw)
    return opener


def test_choice_and_the_windows_line():
    raw = {'name': 'Pro A', 'hidraw': '/dev/hidraw3', 'event': '/dev/input/event7', 'raw': True, 'reason': ''}
    bt = {'name': 'Pro B', 'hidraw': '/dev/hidraw5', 'event': '/dev/input/event9', 'raw': False, 'reason': 'it is on Bluetooth'}
    dead = {'name': 'Pro C', 'hidraw': '/dev/hidraw6', 'event': None, 'raw': False, 'reason': 'no driver'}
    assert hd.pick_hd([bt, raw]) is raw and hd.pick_hd([bt, raw], 'Pro B') is bt and hd.pick_hd([bt, raw], 'Xbox pad') is raw
    assert hd.pick_hd([bt]) is bt and hd.pick_hd([]) is None
    assert 'HD rumble' in hd.status_text(raw) and 'Pro A' in hd.status_text(raw)
    assert 'ordinary rumble' in hd.status_text(bt) and 'because it is on Bluetooth.' in hd.status_text(bt)
    assert 'cannot play' in hd.status_text(dead) and 'No Switch Pro Controller' in hd.status_text(None)


# -- the output --

class FakeGuard:
    def __init__(self, path, fail=None):
        self.path, self.fail = path, fail
        self.uploads, self.writes, self.erased, self.closed = [], [], [], False

    def upload_effect(self, effect):
        if self.fail:
            raise self.fail
        rumble = effect.u.ff_rumble_effect
        self.uploads.append((effect.type, effect.id, effect.ff_replay.length, rumble.strong_magnitude, rumble.weak_magnitude))
        return 5

    def write(self, etype, code, value):
        self.writes.append((etype, code, value))

    def erase_effect(self, i):
        self.erased.append(i)

    def close(self):
        self.closed = True


def _output(tmp_path, **kw):
    guard = FakeGuard('/dev/input/event7')
    target = tmp_path / 'hidraw'
    target.write_bytes(b'')
    slept = []
    out = hd.HdOutput('/dev/hidraw3', guard.path, opener=lambda path: guard,
                      raw_opener=lambda path: os.open(str(target), os.O_WRONLY | os.O_APPEND), sleep=slept.append, **kw)

    def packets():
        data = target.read_bytes()
        assert len(data) % 10 == 0
        return [data[i:i + 10] for i in range(0, len(data), 10)]
    return out, guard, packets, slept


def test_the_guard_is_an_endless_zero_effect_that_plays_before_any_packet(tmp_path):
    out, guard, packets, _slept = _output(tmp_path)
    assert guard.uploads == [(ecodes.FF_RUMBLE, -1, 0, 0, 0)]              # replay length 0: it never runs out
    assert guard.writes == [(ecodes.EV_FF, 5, 1)] and packets() == []      # opening sends no report of ours
    out.close()


def test_packets_go_out_every_period_with_the_counter_and_silence_three_times(tmp_path):
    out, guard, packets, _slept = _output(tmp_path)
    side = (160.0, 0.46, 320.0, 0.2)
    assert not out.set(None, None, 10.0) and packets() == []               # silent from the start: nothing to send
    assert out.set(side, None, 10.0)
    assert not out.set(side, side, 10.0 + hd.PERIOD / 2)                   # too soon
    step = hd.PERIOD + 1e-6
    assert out.set(side, side, 10.0 + step)                                # the same level again: the refresh
    sent = packets()
    assert sent[0] == hd.packet(0, side, None) and sent[1] == hd.packet(1, side, side)
    t = 10.0 + step
    wrote = []
    for _ in range(6):
        t += step
        wrote.append(out.set(None, (160.0, 0.001, 320.0, 0.0), t))         # under the smallest step: silence too
    assert wrote == [True] * hd.ZERO_PACKETS + [False] * 3
    assert packets()[2:] == [hd.packet(n) for n in (2, 3, 4)]
    for n in range(20):
        t += step
        out.set(side, side, t)
    assert [p[1] for p in packets()[5:]] == [(5 + n) % 16 for n in range(20)]     # 0..15, wrapping
    out.close()


def test_close_sends_silence_twice_then_stops_the_guard_and_closes(tmp_path):
    out, guard, packets, slept = _output(tmp_path)
    out.set((200.0, 0.5, 400.0, 0.2), None, 1.0)
    out.close()
    assert [p[2:] for p in packets()[-2:]] == [hd.NEUTRAL * 2] * 2 and slept == [hd.PERIOD]
    assert guard.writes[-1] == (ecodes.EV_FF, 5, 0) and guard.erased == [5] and guard.closed and out.fd is None
    out.close()                                                             # again: nothing
    assert len(packets()) == 3


def test_a_failed_open_leaves_nothing_behind_and_a_lost_controller_raises(tmp_path):
    guard = FakeGuard('/dev/input/event7')

    def refuse(path):
        raise PermissionError(13, 'no access')
    with pytest.raises(OSError):
        hd.HdOutput('/dev/hidraw3', guard.path, opener=lambda path: guard, raw_opener=refuse)
    assert guard.closed and guard.erased == [5]                             # the guard is not left playing
    broken = FakeGuard('/dev/input/event7', fail=OSError(19, 'gone'))
    opened = []
    with pytest.raises(OSError):
        hd.HdOutput('/dev/hidraw3', broken.path, opener=lambda path: broken, raw_opener=opened.append)
    assert broken.closed and not opened                                     # no guard: the raw node is never opened
    out, guard, packets, _slept = _output(tmp_path)
    os.close(out.fd)                                                        # unplugged
    with pytest.raises(OSError):
        out.set((200.0, 0.5, 400.0, 0.2), None, 1.0)
    out.fd = None
    out.close()
    assert guard.closed


# -- in the shaker process --

class FakeHd:
    def __init__(self, candidate, fail_after=None):
        self.candidate, self.sets, self.closed, self.fail_after = candidate, [], False, fail_after

    def set(self, left, right, now):
        if self.fail_after is not None and len(self.sets) >= self.fail_after:
            raise OSError(19, 'No such device')
        self.sets.append((left, right, now))
        return True

    def close(self):
        self.closed = True


class FakePad:
    def __init__(self, path):
        self.path, self.uploads, self.writes, self.erased, self.closed = path, [], [], [], False

    def upload_effect(self, effect):
        self.uploads.append((effect.u.ff_rumble_effect.strong_magnitude, effect.u.ff_rumble_effect.weak_magnitude))
        return 3

    def write(self, etype, code, value):
        self.writes.append((etype, code, value))

    def erase_effect(self, i):
        self.erased.append(i)

    def close(self):
        self.closed = True


RAW = {'name': 'Pro Controller', 'hidraw': '/dev/hidraw3', 'event': '/dev/input/event7', 'raw': True, 'reason': ''}
NOT_RAW = dict(RAW, raw=False, reason='this system gives no write access to /dev/hidraw3')


def _run_child(monkeypatch, steps, **kw):
    """steps: (seconds, config message, sample message or None), one after the other."""
    import signal as _signal
    monkeypatch.setattr(sp, '_prctl', lambda *a: None)
    monkeypatch.setattr(_signal, 'signal', lambda *a: None)
    monkeypatch.setattr(sp, 'pad_candidates', lambda devices=None, root=None: [('/dev/input/event28', 'other pad')])
    parent, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)

    def feed():
        for seconds, cfg, s in steps:
            parent.send(pickle.dumps(cfg))
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                if s is not None:
                    parent.send(pickle.dumps(s))
                time.sleep(0.01)
        parent.close()
    t = threading.Thread(target=feed)
    t.start()
    sp._child_main(child, 0, **kw)
    t.join()


S = ('s', ss.frame_of(sample(rpm=6000.0, throttle=1.0, max_rpm=8000.0, cylinders=4)))
HD_ON = ('cfg', True, None, 100, 100, 'hd', None)


def test_child_plays_hd_on_the_pro_controller_only_and_closes_at_eof(monkeypatch):
    opened, pads, asked = [], [], []

    def hd_opener(candidate, opener):
        opened.append(FakeHd(candidate))
        return opened[-1]

    def finder(device):
        asked.append(device)
        return RAW
    _run_child(monkeypatch, [(0.5, HD_ON, S)], opener=lambda path: pads.append(path), hd_opener=hd_opener, hd_finder=finder)
    assert len(opened) == 1 and opened[0].candidate is RAW and opened[0].closed and not pads     # no other pad touched
    played = [s for s in opened[0].sets if s[0] is not None]
    assert played and abs(played[-1][0][0] - 200.0) < 2.0 and played[-1][0] == played[-1][1]      # the firing frequency
    opened.clear()
    _run_child(monkeypatch, [(0.2, ('cfg', False, None, 100, 100, 'hd', None), S)], hd_opener=hd_opener, hd_finder=finder)
    _run_child(monkeypatch, [(0.2, ('cfg', True, None, 100, 100, 'controller', None), S)], opener=FakePad,
               hd_opener=hd_opener, hd_finder=finder)
    assert not opened                                                       # off, or another output: never opened


def test_child_goes_silent_when_the_samples_stop(monkeypatch):
    opened = []

    def hd_opener(candidate, opener):
        opened.append(FakeHd(candidate))
        return opened[-1]
    _run_child(monkeypatch, [(0.3, HD_ON, S), (sp.STALE + 0.5, HD_ON, None)], hd_opener=hd_opener, hd_finder=lambda d: RAW)
    assert opened[0].sets[-1][:2] == (None, None)


def test_without_raw_access_the_same_controller_plays_as_an_ordinary_pad(monkeypatch, capfd):
    pads, opened = [], []

    def pad_opener(path):
        pads.append(FakePad(path))
        return pads[-1]
    _run_child(monkeypatch, [(0.5, HD_ON, S)], opener=pad_opener, hd_opener=lambda c, o: opened.append(c),
               hd_finder=lambda device: NOT_RAW)
    assert not opened and [p.path for p in pads] == ['/dev/input/event7']   # its own event node, not the other pad
    assert pads[0].uploads and any(a or b for a, b in pads[0].uploads) and pads[0].closed and pads[0].erased == [3]
    assert capfd.readouterr().err.count('no write access to /dev/hidraw3') == 1


def test_no_controller_plays_nothing_and_a_lost_one_is_reopened(monkeypatch, capfd):
    pads, opened = [], []
    _run_child(monkeypatch, [(0.3, HD_ON, S)], opener=pads.append, hd_opener=lambda c, o: opened.append(c),
               hd_finder=lambda device: None)
    assert not pads and not opened and capfd.readouterr().err.count('no Switch Pro Controller found') == 1

    def hd_opener(candidate, opener):
        opened.append(FakeHd(candidate, fail_after=2 if not opened else None))
        return opened[-1]
    _run_child(monkeypatch, [(2.6, HD_ON, S)], hd_opener=hd_opener, hd_finder=lambda device: RAW)
    assert len(opened) == 2 and opened[0].closed and len(opened[0].sets) == 2     # unplugged: closed, tried again later
    assert opened[1].sets and opened[1].closed


def test_changing_the_output_closes_the_hd_output_and_the_fallback_pad(monkeypatch):
    opened, pads = [], []

    def hd_opener(candidate, opener):
        opened.append(FakeHd(candidate))
        return opened[-1]

    def pad_opener(path):
        pads.append(FakePad(path))
        return pads[-1]
    _run_child(monkeypatch, [(0.3, HD_ON, S), (0.3, ('cfg', True, None, 100, 100, 'controller', None), S)],
               opener=pad_opener, hd_opener=hd_opener, hd_finder=lambda device: RAW)
    assert len(opened) == 1 and opened[0].closed and [p.path for p in pads] == ['/dev/input/event28']
    count = len(opened[0].sets)
    assert count and pads[0].uploads                                         # then the chosen pad plays instead
    pads.clear()
    _run_child(monkeypatch, [(0.3, HD_ON, S), (0.3, ('cfg', True, None, 100, 100, 'controller', None), S)],
               opener=pad_opener, hd_opener=hd_opener, hd_finder=lambda device: NOT_RAW)
    assert [p.path for p in pads] == ['/dev/input/event7', '/dev/input/event28'] and pads[0].closed


# -- settings and the two user interfaces --

def test_set_config_and_the_model_carry_the_hd_output(tmp_path):
    shaker = sp.ShakerProcess()
    shaker.set_config(True, None, 50, 60, 'hd', None)
    assert shaker._cfg == (True, None, 50, 60, 'hd', None)
    shaker.set_config(False, None, 50, 60, 'nonsense', None)
    assert shaker._cfg[4] == 'controller'
    from oversteer.model import Model
    store = str(tmp_path / 'seat_shaker.ini')
    old = Model.shaker_store, Model.shaker_global
    try:
        Model.load_shaker_store(store)
        model = Model.__new__(Model)
        model.data, model.ui = {'seat_shaker': None}, None
        assert model.get_seat_shaker_output() == 'controller' and model.get_seat_shaker() is False     # off by default
        model.set_seat_shaker_output('hd')
        Model.load_shaker_store(store)                                 # a new start, a profile without the key
        other = Model.__new__(Model)
        other.data, other.ui = {'seat_shaker': None}, None
        assert other.get_seat_shaker_output() == 'hd'
        other.data['seat_shaker_output'] = 'audio'                     # a profile that carries it wins
        assert other.get_seat_shaker_output() == 'audio'
    finally:
        Model.shaker_store, Model.shaker_global = old


def test_the_window_shows_the_controllers_line_only_with_the_hd_output(monkeypatch):
    gi = __import__('gi')
    gi.require_version('Gtk', '3.0')
    from gi.repository import Gtk
    from oversteer.gtk_ui import GtkUi
    monkeypatch.setattr(hd, 'hd_candidates', lambda *a, **kw: [NOT_RAW])
    ui = GtkUi.__new__(GtkUi)
    rows = [Gtk.ListBoxRow() for _ in range(4)]
    ui.seat_shaker_device_row, ui.seat_shaker_audio_row, ui.seat_shaker_advice_row, ui.seat_shaker_hd_row = rows
    for row in rows:
        row.add(Gtk.Label(label='x'))
    ui.seat_shaker_hd_status = Gtk.Label()
    GtkUi._show_seat_shaker_output(ui, 'controller')
    assert [r.get_visible() for r in rows] == [True, False, True, False] and ui.seat_shaker_hd_status.get_text() == ''
    GtkUi._show_seat_shaker_output(ui, 'hd')
    assert [r.get_visible() for r in rows] == [False, False, False, True]
    assert 'no write access to /dev/hidraw3' in ui.seat_shaker_hd_status.get_text()
    GtkUi._show_seat_shaker_output(ui, 'audio')
    assert [r.get_visible() for r in rows] == [False, True, False, False]
