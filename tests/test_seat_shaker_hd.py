"""The seat shaker's Switch Pro Controller output (seat_shaker_hd): the rumble encoding against the documented tables,
the mapping from the synth, device detection from a fake sysfs, the raw output and its place in the shaker process.
Fakes only: no device node is opened and nothing is sent to a controller."""
import math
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
from tests.test_seat_shaker import FakeDev, WriteOnlyFd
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


def _feeder(feed):
    """A daemon thread for a test's feed(): a send that fails once the child's end is closed just ends it."""
    def run():
        try:
            feed()
        except OSError:
            pass
    return threading.Thread(target=run, daemon=True)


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
        if amp > 1000 * hd.AMP_CEILING:                # (the table's last step, 1.003, is over the ceiling: never encoded)
            assert step == hd.MAX_STEP == 99
            continue
        assert step * 2 == amp_high and (0x40 + step // 2) | (0x8000 if step & 1 else 0) == amp_low
        for f_low, f_high in ((160, 320), (41, 82), (626, 1253), (99, 443)):
            assert hd.encode_side(f_low, amp / 1000.0, f_high, amp / 1000.0) == \
                (kernel_encode(f_low, f_high, amp) if amp else hd.NEUTRAL)
    assert hd.amp_step(0.004) == 0 and hd.amp_step(-1.0) == 0 and hd.amp_step(float('nan')) == 0
    assert hd.amp_step(5.0) == 99 and hd.amp_step(1.0) == 99 and hd.amp_step(0.0108) == 1 and hd.amp_step(0.0112) == 2      # the nearest step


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
    assert len(p) == hd.PACKET_LEN == 49 and p[0] == 0x10 and p[1] == 3
    assert p[2:6] == kernel_encode(160, 320, 460) and p[6:10] == hd.NEUTRAL     # left first, then right
    assert p[10:] == bytes(39)                                                  # zeros up to the length
    assert hd.packet(16)[1] == 0 and hd.packet(31)[1] == 15 and hd.packet(0)[2:10] == hd.NEUTRAL * 2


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
    assert spin['spin'] > 0.15
    synth = ss.Synth()
    synth.set_levels(0.5, 0.0)
    synth.update(sample(rpm=6000.0, throttle=1.0, max_rpm=8000.0, speed=20.0, drivetrain='rwd', slip_kind='normalised',
                        slip_ratio=(0.0, 0.0, 3.0, 3.0)))
    synth.render(500)
    assert synth.parts['spin'] == 0.0 and abs(synth.parts['engine'] - 0.5 * parts['engine']) < 0.02    # the levels


def test_low_band_is_the_engines_firing_frequency_the_same_on_both_actuators():
    mapper = hd.HdMapper()
    parts = parts_of(sample(rpm=6000.0, throttle=1.0, max_rpm=8000.0, cylinders=4))
    left, right = mapper.bands(parts)
    assert left == right and abs(left[0] - 200.0) < 1.0 and abs(left[1] - parts['engine']) < 1e-9
    assert left[2:] == (320.0, 0.0)
    assert mapper.engine({'hz': 30.0, 'engine': 0.2}) == (41.0, 0.2)       # 900 rpm, 4 cylinders: the band's bottom
    assert mapper.engine({'hz': 400.0, 'engine': 0.2})[0] == 200.0         # over the top: the half order
    assert mapper.engine({'hz': 900.0, 'engine': 0.2})[0] == 225.0         # (twice, a V12 at 9000 rpm)
    assert mapper.engine({'hz': 300.0, 'engine': 0.2})[0] == 300.0
    assert mapper.engine({'hz': 200.0, 'engine': 0.3, 'thump': 0.4}) == (200.0, 0.7)     # the gear change's thump
    assert mapper.engine({'hz': 200.0, 'engine': 0.9, 'thump': 5.0})[1] == 1.0           # never over full
    assert mapper.bands({'hz': 0.0, 'engine': 0.0}) == (None, None)
    assert mapper.bands({'hz': 100.0, 'engine': 0.001}) == (None, None)
    cut = ss.Synth()                                                       # the limiter's cuts reach the amplitude
    cut.update(sample(rpm=7950.0, throttle=1.0, max_rpm=8000.0))
    cut.render(300)
    levels = []
    for _ in range(40):
        cut.render(12)
        levels.append(mapper.bands(cut.parts)[0][1])
    assert min(levels) < 0.35 * max(levels)


def test_traction_pulses_at_resonance_and_a_strong_event_mutes_the_engine():
    mapper = hd.HdMapper()
    engine = {'hz': 200.0, 'engine': 0.4}
    for kind, rate in (('abs', 14.0), ('lock', 17.0)):                     # on and off at the part's own rate
        sides = [mapper.bands(dict(engine, **{kind: 0.5}), n * 0.001)[0] for n in range(1000)]
        assert {(s[0], s[2]) for s in sides} == {hd.RESONANCE}             # both bands at resonance: the engine is muted
        assert {(s[1], s[3]) for s in sides} == {(0.5, 0.5), (0.0, 0.0)}   # full depth: silent between the pulses
        edges = sum(1 for a, b in zip(sides, sides[1:]) if a[3] == 0.0 and b[3] > 0.0)
        assert abs(edges - rate) <= 1
    spin = [mapper.bands(dict(engine, spin=0.6), n * 0.0125) for n in range(200)]
    assert all(left == right for left, right in spin)
    assert {s[0] for s in spin} == {(160.0, 0.5, 320.0, 0.5), (160.0, 0.0, 320.0, 0.0)}      # irregular pulses
    on = [s[0][3] > 0.0 for s in spin]
    assert 0.45 < sum(on) / len(on) < 0.75 and on != sorted(on) and on[:20] != on[20:40]
    slide = {mapper.bands(dict(engine, slide=0.5), 0.0)[0] for _ in range(50)}
    assert slide == {(160.0, 0.3, 320.0, 0.3), (160.0, 0.0, 320.0, 0.0)}   # softer
    weak = {mapper.bands(dict(engine, spin=0.1), 0.0)[0] for _ in range(50)}
    assert weak == {(200.0, 0.4, 320.0, 0.1), (200.0, 0.4, 320.0, 0.0)}    # a weak one: over the engine, high band only
    assert hd.HdMapper().bands(dict(engine, lock=0.5, spin=0.2), 0.0)[0] == (160.0, 0.5, 320.0, 0.5)     # the strongest plays
    alone = hd.HdMapper().bands({'hz': 0.0, 'engine': 0.0, 'abs': 0.5}, 0.0)[0]   # traction without an engine
    assert alone == (160.0, 0.5, 320.0, 0.5)
    assert hd.HdMapper().bands(dict(engine, lock=2.0, slide=2.0), 0.0)[0][3] == 0.5      # (clamped; the two channels share the ceiling)


def test_an_event_this_output_carries_none_of_leaves_the_engine_on_its_bands():
    engine = {'hz': 200.0, 'engine': 0.4}
    alone = hd.HdMapper().bands(engine, 0.0, 'high', 200.0)[0]
    # a strong slide (65 Hz) under a 200 Hz crossover: the pad has it, this output's share is faded to nothing: the engine plays on
    for _ in range(20):
        side = hd.HdMapper().bands(dict(engine, slide=1.0), 0.0, 'high', 200.0)[0]
        assert side == alone and side[1] > 0.0
    # the same strong event as the whole mix (share 1): the pulses take both bands, as before
    full = hd.HdMapper()
    sides = {full.bands(dict(engine, slide=1.0), 0.0)[0] for _ in range(50)}
    assert sides <= {(160.0, 0.5, 320.0, 0.5), (160.0, 0.0, 320.0, 0.0)} and len(sides) == 2


def test_a_rolling_tyres_tread_frequency_is_the_carrier_and_the_fold_has_no_jump():
    mapper = hd.HdMapper()
    assert mapper.carrier(4.5) == 150.0                                    # 4.5 m/s over 30 mm: 150 Hz, in the band
    assert mapper.carrier(20.0) == pytest.approx(20.0 / 0.03 / 4)          # 667 Hz: two octaves down
    assert mapper.carrier(1.5) == pytest.approx(200.0)                     # 50 Hz: two octaves up
    assert mapper.carrier(0.3) is None and mapper.carrier(None) is None and mapper.carrier(0.0) is None
    for speed in (0.7, 3.0, 9.0, 31.0, 80.0):
        assert hd.STRONG_HZ[0] <= mapper.carrier(speed) < hd.STRONG_HZ[1]
    assert mapper.weights(160.0) == pytest.approx((1.0, 1.0))              # at resonance: both bands full
    low, high = mapper.weights(hd.STRONG_HZ[0])
    assert low == pytest.approx(0.0, abs=1e-9) and high == 1.0             # the bottom edge: only its octave, 226 Hz
    low, high = mapper.weights(hd.STRONG_HZ[1] * 0.9999)
    assert low == 1.0 and high < 1e-6                                      # the top edge: only itself, 226 Hz
    engine = {'hz': 200.0, 'engine': 0.4}

    def tones(speed):                                                      # what sounds: {Hz: amplitude}, a strong spin
        for _ in range(50):
            side = mapper.bands(dict(engine, spin=0.6, v_spinning=speed), 0.0)[0]
            if side[1] or side[3]:
                return {round(side[0], 1): side[1], round(side[2], 1): side[3]}
    edge = hd.STRONG_HZ[1] * hd.TREAD                                      # the speed where the carrier folds an octave
    before, after = tones(edge * 0.9999), tones(edge * 1.0001)
    assert before[226.3] == pytest.approx(0.6, abs=1e-3) and after[226.3] == pytest.approx(0.6, abs=1e-3)
    assert before[452.5] < 1e-3 and after[113.1] < 1e-3                    # what leaves and what enters do so at nothing
    assert tones(4.8) == pytest.approx({160.0: 0.5, 320.0: 0.5})                          # (4.8 m/s: 160 Hz, both full)
    locked = hd.HdMapper().bands(dict(engine, lock=0.6, v_braked=0.0), 0.0)[0]
    assert locked == (160.0, 0.5, 320.0, 0.5)                              # a wheel that stands still: the resonance
    turning = hd.HdMapper().bands(dict(engine, abs=0.6, v_braked=4.5), 0.0)[0]
    assert turning[0] == 150.0 and turning[2] == 300.0                     # a braked wheel that still turns: its own
    slides = {hd.HdMapper().bands(dict(engine, slide=0.6, v_spinning=4.5, v_braked=4.5), 0.0)[0][::2]}
    assert slides == {(160.0, 320.0)}                                      # a slide has no one frequency: the resonance
    weak = mapper.bands(dict(engine, spin=0.1, v_spinning=4.5), 0.0)[0]
    assert weak[0] == 200.0 and weak[2] == 320.0                           # a weak one: the high band's resonance
    measured = hd.HdMapper()                                               # the pulse at the measured lock cycle
    sides = [measured.bands(dict(engine, lock=0.5, lock_rate=8.0), n * 0.001)[0] for n in range(1001)]
    assert sum(1 for a, b in zip(sides, sides[1:]) if a[3] == 0.0 and b[3] > 0.0) == 8


def test_synth_reports_the_wheels_surface_speeds_and_the_lock_cycle():
    synth = ss.Synth()
    synth.update(sample(rpm=5000.0, throttle=1.0, speed=20.0, drivetrain='rwd', tyre_slip_ratio=(0.0, 0.0, 0.3, 0.3)))
    synth.render(10)
    assert synth.parts['v_spinning'] == pytest.approx(20.0 + 0.3 * 20.0)   # ground + slip
    assert synth.parts['v_braked'] == 0.0 and synth.parts['lock_rate'] is None
    synth.update(sample(rpm=3000.0, throttle=0.0, brake=1.0, speed=30.0, tyre_slip_ratio=(-0.4, -0.4, 0.0, 0.0)))
    synth.render(10)
    assert synth.parts['v_braked'] == pytest.approx(30.0 * 0.6) and synth.parts['v_spinning'] == 0.0     # ground - slip
    synth.update(sample(rpm=3000.0, throttle=0.0, brake=1.0, speed=30.0, tyre_slip_ratio=(-1.0, -1.0, 0.0, 0.0)))
    synth.render(10)
    assert synth.parts['v_braked'] == 0.0                                  # locked: it does not turn
    synth = ss.Synth()
    for n in range(60):                                                    # a wheel locking and released 10 times a second
        slip = -0.4 if n % 6 < 3 else -0.02
        synth.update(sample(rpm=3000.0, throttle=0.0, brake=1.0, speed=30.0, tyre_slip_ratio=(slip, slip, 0.0, 0.0)))
        synth.render(17 if n % 3 else 16)
    assert synth.parts['lock_rate'] == pytest.approx(10.0, abs=0.3)
    synth.update(sample(rpm=3000.0, throttle=0.0, brake=1.0, speed=30.0, tyre_slip_ratio=(-0.4,) * 4))
    synth.render(400)                                                      # held locked: no cycle any more
    synth.update(sample(rpm=3000.0, throttle=0.0, brake=1.0, speed=30.0, tyre_slip_ratio=(-0.4,) * 4))
    assert synth.motion['lock_rate'] is None
    synth.update(None)
    assert synth.motion == {'ground': 0.0, 'spinning': 0.0, 'braked': 0.0, 'lock_rate': None}


def test_the_engines_resonance_boost_is_an_option_and_off_by_default():
    engine = {'hz': 90.0, 'engine': 0.4}
    assert hd.ENGINE_BOOST == 0.0 and hd.HdMapper().bands(engine)[0] == (90.0, 0.4, 320.0, 0.0)
    assert hd.HdMapper(boost=0.5).bands(engine)[0] == (90.0, 0.4, 320.0, 0.2)       # the pitch stays on the low band
    assert hd.HdMapper(boost=5.0).boost == 1.0
    assert hd.HdMapper(boost=0.5).bands(dict(engine, abs=0.5), 0.0)[0] == (160.0, 0.5, 320.0, 0.5)   # an event wins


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
        asked.append((path, mode))
        return True
    found = hd.hd_candidates(str(tmp_path), '/dev', access)
    assert [c['hidraw'] for c in found] == ['/dev/hidraw3', '/dev/hidraw5', '/dev/hidraw6']
    usb, bt, generic = found
    assert usb == {'name': 'Nintendo Co., Ltd. Pro Controller', 'hidraw': '/dev/hidraw3', 'event': '/dev/input/event7',
                   'raw': True, 'reason': '', 'others': ['/dev/input/event6'], 'hidden': False}      # (the motion sensors' node)
    assert not bt['raw'] and 'Bluetooth' in bt['reason'] and bt['event'] == '/dev/input/event7'
    assert not generic['raw'] and generic['event'] is None and 'driver' in generic['reason']
    assert set(asked) == {('/dev/hidraw3', os.W_OK), ('/dev/input/event7', os.R_OK | os.W_OK)}     # evdev opens read-write
    read_only = hd.hd_candidates(str(tmp_path), '/dev', lambda path, mode: not (mode & os.R_OK and 'event' in path))[0]
    assert not read_only['raw'] and 'read and write access to /dev/input/event7' in read_only['reason']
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

class FakeGuard(WriteOnlyFd):                       # (an O_WRONLY descriptor: its `write` raises EvdevError)
    def __init__(self, path, fail=None, grab_fails=False):
        self.path, self.fail, self.grab_fails = path, fail, grab_fails
        self.uploads, self.erased, self.closed, self.grabs = [], [], False, 0
        self._open_fd()

    def upload_effect(self, effect):
        if self.fail:
            raise self.fail
        rumble = effect.u.ff_rumble_effect
        self.uploads.append((effect.type, effect.id, effect.ff_replay.length, rumble.strong_magnitude, rumble.weak_magnitude))
        return 5

    def erase_effect(self, i):
        self.erased.append(i)

    def grab(self):
        if self.grab_fails:
            raise OSError(16, 'Device or resource busy')
        self.grabs += 1

    def close(self):
        self.closed = True


def _output(tmp_path, **kw):
    devs = {}

    def opener(path):
        devs[path] = FakeGuard(path)
        return devs[path]
    target = tmp_path / 'hidraw'
    target.write_bytes(b'')
    slept = []
    out = hd.HdOutput('/dev/hidraw3', '/dev/input/event7', opener=opener,
                      raw_opener=lambda path: os.open(str(target), os.O_WRONLY | os.O_APPEND), sleep=slept.append, **kw)

    def packets():
        data = target.read_bytes()
        assert len(data) % hd.PACKET_LEN == 0
        return [data[i:i + hd.PACKET_LEN] for i in range(0, len(data), hd.PACKET_LEN)]
    return out, devs['/dev/input/event7'], packets, slept


def test_the_guard_is_an_endless_zero_effect_that_plays_before_any_packet(tmp_path):
    out, guard, packets, _slept = _output(tmp_path)
    assert guard.uploads == [(ecodes.FF_RUMBLE, -1, 0, 0, 0)]              # replay length 0: it never runs out
    assert guard.writes == [(ecodes.EV_FF, 5, 1)] and packets() == []      # opening sends no report of ours
    out.close(wait=True)


def test_packets_go_out_every_period_with_the_counter_and_silence_three_times(tmp_path):
    out, guard, packets, _slept = _output(tmp_path)
    side = (160.0, 0.46, 320.0, 0.2)
    assert not out.set(None, None, 10.0) and out.flush() and packets() == []       # silent from the start: nothing to send
    assert out.set(side, None, 10.0) and out.flush()
    assert not out.set(side, side, 10.0 + hd.PERIOD / 2)                   # too soon
    step = hd.PERIOD + 1e-6
    assert out.set(side, side, 10.0 + step) and out.flush()                # the same level again: the refresh
    sent = packets()
    assert sent[0] == hd.packet(0, side, None) and sent[1] == hd.packet(1, side, side)
    t = 10.0 + step
    wrote = []
    for _ in range(6):
        t += step
        wrote.append(out.set(None, (160.0, 0.001, 320.0, 0.0), t))         # under the smallest step: silence too
        out.flush()
    assert wrote == [True] * hd.ZERO_PACKETS + [False] * 3
    assert packets()[2:] == [hd.packet(n) for n in (2, 3, 4)]
    for n in range(20):
        t += step
        out.set(side, side, t)
        out.flush()
    assert [p[1] for p in packets()[5:]] == [(5 + n) % 16 for n in range(20)]     # 0..15, wrapping
    out.close(wait=True)


def test_close_sends_silence_twice_then_stops_the_guard_and_closes(tmp_path):
    out, guard, packets, slept = _output(tmp_path)
    out.set((200.0, 0.5, 400.0, 0.2), None, 1.0)
    out.flush()
    out.close(wait=True)
    assert [p[2:10] for p in packets()[-2:]] == [hd.NEUTRAL * 2] * 2 and slept == [hd.CLOSE_GAP]
    assert guard.writes[-1] == (ecodes.EV_FF, 5, 0) and guard.erased == [5] and guard.closed and out.fd is None
    out.close(wait=True)                                                    # again: nothing
    assert len(packets()) == 3


class SlowDevice:
    """A hidraw node whose write takes its time (as a real one does: one endpoint interval, 5 s when it hangs)."""

    def __init__(self):
        self.gate, self.started, self.sent = threading.Event(), threading.Event(), []

    def __call__(self, fd, data):
        self.started.set()
        assert self.gate.wait(10)
        self.sent.append(bytes(data))
        return len(data)


def test_a_slow_write_never_holds_up_the_caller_and_only_the_newest_packet_waits(tmp_path):
    slow = SlowDevice()
    out, guard, packets, _slept = _output(tmp_path, writer=slow)
    step = hd.PERIOD + 1e-6
    began = time.monotonic()
    assert out.set((100.0, 0.3, 320.0, 0.0), None, 1.0) and slow.started.wait(2)     # the writer is in the device now
    for n in range(2, 6):
        assert out.set((100.0 + n, 0.3, 320.0, 0.0), None, 1.0 + n * step)           # handed over, never waited for
    assert time.monotonic() - began < 1.0 and not slow.sent
    slow.gate.set()
    assert out.flush()
    assert slow.sent == [hd.packet(0, (100.0, 0.3, 320.0, 0.0), None), hd.packet(1, (105.0, 0.3, 320.0, 0.0), None)]
    out.close(wait=True)                                                    # (the stale ones between were dropped)
    assert [p[2:10] for p in slow.sent[-2:]] == [hd.NEUTRAL * 2] * 2 and guard.closed


def test_a_hung_controller_does_not_hold_up_close_and_the_driver_is_asked_for_silence(tmp_path, monkeypatch):
    slow = SlowDevice()
    out, guard, packets, _slept = _output(tmp_path, writer=slow)
    monkeypatch.setattr(hd.HdOutput, 'JOIN', 0.2)
    out.set((100.0, 0.3, 320.0, 0.0), None, 1.0)
    assert slow.started.wait(2)
    began = time.monotonic()
    out.close()                                                             # in the loop: returns at once
    assert time.monotonic() - began < 0.1 and not guard.closed
    out.close(wait=True)                                                    # on the way out: the writer is still stuck
    assert time.monotonic() - began < 1.0
    assert guard.writes[-1] == (ecodes.EV_FF, 5, 0) and guard.erased == [5] and guard.closed      # the kernel's silence
    slow.gate.set()                                                         # the device answers after all
    out._thread.join(2)
    assert not out._thread.is_alive() and out.fd is None and guard.erased == [5]


def test_a_failed_open_leaves_nothing_behind_and_a_lost_controller_raises(tmp_path):
    guard = FakeGuard('/dev/input/event7')

    def refuse(path):
        raise PermissionError(13, 'no access')
    with pytest.raises(OSError):
        hd.HdOutput('/dev/hidraw3', guard.path, opener=lambda path: guard, raw_opener=refuse)
    assert guard.closed and guard.erased == [5] and not guard.grabs         # the guard is not left playing
    broken = FakeGuard('/dev/input/event7', fail=OSError(19, 'gone'))
    opened = []
    with pytest.raises(OSError):
        hd.HdOutput('/dev/hidraw3', broken.path, opener=lambda path: broken, raw_opener=opened.append)
    assert broken.closed and not opened                                     # no guard: the raw node is never opened

    def gone(fd, data):
        raise OSError(19, 'No such device')
    out, guard, packets, _slept = _output(tmp_path, writer=gone)            # unplugged
    assert out.set((200.0, 0.5, 400.0, 0.2), None, 1.0)                     # handed over: the writer finds out
    out._thread.join(2)
    with pytest.raises(OSError):
        out.set((200.0, 0.5, 400.0, 0.2), None, 2.0)
    out.close(wait=True)
    assert guard.closed and out.fd is None


def test_the_controllers_input_nodes_are_held_while_it_is_open(tmp_path):
    devs = {}

    def opener(path):
        devs[path] = FakeGuard(path, grab_fails=path.endswith('event9'))
        return devs[path]
    target = tmp_path / 'hidraw'
    target.write_bytes(b'')
    out = hd.HdOutput('/dev/hidraw3', '/dev/input/event7', opener=opener, raw_opener=lambda path: os.open(str(target), os.O_WRONLY),
                      sleep=lambda s: None, others=('/dev/input/event6', '/dev/input/event9'))
    assert devs['/dev/input/event7'].grabs == 1 and devs['/dev/input/event6'].grabs == 1
    assert out.grabbed == ['/dev/input/event7', '/dev/input/event6']       # (another program holds event9: it plays on)
    assert not devs['/dev/input/event6'].uploads                            # the motion node is only held
    out.close(wait=True)
    assert all(d.closed for d in devs.values())                             # closing releases them
    dev = FakeGuard('/dev/input/event28')
    pad = sp.PadOutput(dev.path, opener=lambda path: dev, hold=True)
    assert pad.grabbed and dev.grabs == 1
    pad.close()
    assert dev.closed
    assert sp.PadOutput('/x', opener=lambda path: FakeGuard(path, grab_fails=True), hold=True).grabbed is False
    plain = FakeGuard('/dev/input/event28')
    assert sp.PadOutput(plain.path, opener=lambda path: plain).grabbed is False and plain.grabs == 0     # not asked: not held
    assert hd.grab(object()) is False                                       # (a device without grab: not held, no error)


# -- in the shaker process --

class FakeHd:
    def __init__(self, candidate, fail_after=None):
        self.candidate, self.sets, self.closed, self.fail_after = candidate, [], False, fail_after

    def set(self, left, right, now):
        if self.fail_after is not None and len(self.sets) >= self.fail_after:
            raise OSError(19, 'No such device')
        self.sets.append((left, right, now))
        return True

    def close(self, wait=False):
        self.closed = True


class FakePad(WriteOnlyFd):
    def __init__(self, path):
        self.path, self.uploads, self.erased, self.closed = path, [], [], False
        self._open_fd()

    def upload_effect(self, effect):
        self.uploads.append((effect.u.ff_rumble_effect.strong_magnitude, effect.u.ff_rumble_effect.weak_magnitude))
        return 3

    def erase_effect(self, i):
        self.erased.append(i)

    def close(self):
        self.closed = True


RAW = {'name': 'Pro Controller', 'hidraw': '/dev/hidraw3', 'event': '/dev/input/event7', 'raw': True, 'reason': ''}
RAW['others'] = []
NOT_RAW = dict(RAW, raw=False, reason='this system gives no write access to /dev/hidraw3')


def _run_child(monkeypatch, steps, **kw):
    """steps: (seconds, config message, sample message or None), one after the other."""
    import signal as _signal
    monkeypatch.setattr(sp, '_prctl', lambda *a: None)
    monkeypatch.setattr(_signal, 'signal', lambda *a: None)
    found = kw.pop('found', [('/dev/input/event28', 'other pad')])
    monkeypatch.setattr(sp, 'pad_candidates', lambda devices=None, root=None: found)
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
    t = _feeder(feed)
    t.start()
    try:
        sp._child_main(child, 0, **kw)
    finally:
        child.close()                               # (a feed still sending ends instead of waiting)
        t.join(5)


S = ('s', ss.frame_of(sample(rpm=6000.0, throttle=1.0, max_rpm=8000.0, cylinders=4)))
S_PAD = ('s', ss.frame_of(sample(rpm=1500.0, throttle=1.0, max_rpm=8000.0, cylinders=4)))     # (50 Hz: a pad alone plays it on its strong motor; the 200 Hz one is weak-motor content, not played under 0.75)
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


class _Rows:
    """A Trace stand-in: what each pass wrote to the pads."""
    def __init__(self):
        self.sent = []

    def row(self, now, parts, split, pads, side, scale):
        self.sent += list(pads.values())

    def close(self):
        pass


def test_the_pads_weak_motor_is_never_between_0_and_0_75_and_the_spin_reaches_it(monkeypatch):
    """The real loop, a spin on a pad beside the Switch controller and on a pad alone: after kicks, guards and sharing, the weak motor is 0
    or 0.75..1.0, and the spin's own drive reaches it; the strong motor plays the event."""
    spin = ('s', ss.frame_of(sample(rpm=1500.0, throttle=1.0, max_rpm=8000.0, cylinders=4, speed=20.0, drivetrain='rwd',
                                    slip_kind='normalised', slip_ratio=(0.0, 0.0, 3.0, 3.0), game='acr')))
    for outputs in (('hd', 'pad:other pad'), ('pad:other pad',)):
        rows = _Rows()
        cfg = ('cfg', True, None, 100, 100, 'controller', None, outputs)
        _run_child(monkeypatch, [(1.2, cfg, spin)], opener=FakePad, hd_opener=lambda c, o: FakeHd(c), hd_finder=lambda d: RAW, trace=rows)
        weak = [w for strong, w in rows.sent]
        assert weak and all(w == 0.0 or w >= 0.75 for w in weak) and max(weak) >= 0.75      # (own reaches it)
        assert max(strong for strong, w in rows.sent) > 0.4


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
    _run_child(monkeypatch, [(0.3, HD_ON, S), (0.3, ('cfg', True, None, 100, 100, 'controller', None), S_PAD)],
               opener=pad_opener, hd_opener=hd_opener, hd_finder=lambda device: RAW)
    assert len(opened) == 1 and opened[0].closed and [p.path for p in pads] == ['/dev/input/event28']
    count = len(opened[0].sets)
    assert count and pads[0].uploads                                         # then the chosen pad plays instead
    pads.clear()
    _run_child(monkeypatch, [(0.3, HD_ON, S), (0.3, ('cfg', True, None, 100, 100, 'controller', None), S_PAD)],
               opener=pad_opener, hd_opener=hd_opener, hd_finder=lambda device: NOT_RAW)
    assert [p.path for p in pads] == ['/dev/input/event7', '/dev/input/event28'] and pads[0].closed


# -- settings and the two user interfaces --

def test_set_config_and_the_model_carry_the_hd_output(tmp_path):
    shaker = sp.ShakerProcess()
    shaker.set_config(True, None, 50, 60, 'hd', None)
    assert shaker._cfg == (True, None, 50, 60, 'hd', None, ('hd',))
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
    rows = [Gtk.ListBoxRow() for _ in range(3)]
    ui.seat_shaker_audio_row, ui.seat_shaker_advice_row, ui.seat_shaker_hd_row = rows
    for row in rows:
        row.add(Gtk.Label(label='x'))
    ui.seat_shaker_hd_status = Gtk.Label()
    GtkUi._show_seat_shaker_outputs(ui, ('pad:Pad',))
    assert [r.get_visible() for r in rows] == [False, True, False] and ui.seat_shaker_hd_status.get_text() == ''
    GtkUi._show_seat_shaker_outputs(ui, ('hd', 'pad:Pad'))
    assert [r.get_visible() for r in rows] == [False, True, True]
    assert 'no write access to /dev/hidraw3' in ui.seat_shaker_hd_status.get_text()
    GtkUi._show_seat_shaker_outputs(ui, ('audio', 'hd'))
    assert [r.get_visible() for r in rows] == [True, False, True]
    GtkUi._show_seat_shaker_outputs(ui, ())
    assert [r.get_visible() for r in rows] == [False, False, False]


# -- more than one output at once --

def test_every_chosen_output_plays_and_each_is_lost_on_its_own(monkeypatch):
    """The Switch controller's HD rumble and two pads at once; one pad unplugged: the others play on."""
    opened, pads = [], []

    def hd_opener(candidate, opener):
        opened.append(FakeHd(candidate))
        return opened[-1]

    class Unplugged(FakePad):
        def upload_effect(self, effect):
            if len(self.uploads) >= 2:
                raise OSError(19, 'No such device')
            return super().upload_effect(effect)

    def pad_opener(path):
        pads.append((Unplugged if path == '/dev/input/event30' and not any(p.path == path for p in pads) else FakePad)(path))
        return pads[-1]
    found = [('/dev/input/event28', 'GuliKit'), ('/dev/input/event30', 'Other pad'), ('/dev/input/event7', 'Pro Controller')]
    cfg = ('cfg', True, None, 100, 100, 'controller', None, ('hd', 'pad:GuliKit', 'pad:Other pad'))
    import signal as _signal
    monkeypatch.setattr(sp, '_prctl', lambda *a: None)
    monkeypatch.setattr(_signal, 'signal', lambda *a: None)
    monkeypatch.setattr(sp, 'pad_candidates', lambda devices=None, root=None: found)
    parent, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    vary = [('s', ss.frame_of(sample(rpm=rpm, throttle=1.0, max_rpm=8000.0, cylinders=4))) for rpm in (2000.0, 7000.0)]

    def feed():
        parent.send(pickle.dumps(cfg))
        end = time.monotonic() + 2.8
        while time.monotonic() < end:
            parent.send(pickle.dumps(vary[int(time.monotonic() * 4) % 2]))     # a changing level: the pads keep being written
            time.sleep(0.01)
        parent.close()
    t = _feeder(feed)
    t.start()
    try:
        sp._child_main(child, 0, opener=pad_opener, hd_opener=hd_opener, hd_finder=lambda device: RAW)
    finally:
        child.close()                               # (a feed still sending ends instead of waiting)
        t.join(5)
    assert len(opened) == 1 and opened[0].closed and len(opened[0].sets) > 40           # HD played all the way
    paths = [p.path for p in pads]
    assert paths.count('/dev/input/event28') == 1 and '/dev/input/event7' not in paths  # never the HD controller's node
    gulikit = next(p for p in pads if p.path == '/dev/input/event28')
    assert len(gulikit.uploads) > 10 and gulikit.closed
    lost = [p for p in pads if p.path == '/dev/input/event30']
    assert len(lost) == 2 and lost[0].closed and len(lost[0].uploads) == 2 and lost[1].uploads   # reopened after 2 s


def test_two_pads_never_share_a_node_and_an_unticked_one_is_closed(monkeypatch):
    pads = []

    def pad_opener(path):
        pads.append(FakePad(path))
        return pads[-1]
    both = ('cfg', True, None, 100, 100, 'controller', None, ('pad:', 'pad:other pad'))
    one = ('cfg', True, None, 100, 100, 'controller', None, ('pad:',))
    none = ('cfg', True, None, 100, 100, 'controller', None, ())
    _run_child(monkeypatch, [(0.3, both, S_PAD), (0.3, one, S_PAD), (0.3, none, S_PAD)], opener=pad_opener)
    assert [p.path for p in pads] == ['/dev/input/event28']                 # the first pad is the named one: opened once
    assert pads[0].closed and pads[0].writes[-1] == (ecodes.EV_FF, 3, 0)    # nothing ticked: stopped and let go


def test_output_ids_options_and_the_older_single_choice(monkeypatch):
    assert sp.legacy_outputs('controller', None) == ('pad:',) and sp.legacy_outputs('controller', 'Pad') == ('pad:Pad',)
    assert sp.legacy_outputs('audio', 'Pad') == ('audio',) and sp.legacy_outputs('hd', None) == ('hd',)
    assert sp.clean_outputs(['hd', 'pad:A', 'hd', 'speakers', 3, 'audio']) == ('hd', 'pad:A', 'audio')
    pads = [('/dev/input/event28', 'GuliKit'), ('/dev/input/event7', 'Nintendo Co., Ltd. Pro Controller')]
    options = sp.output_options(('pad:Gone', 'pad:'), pads=pads, hds=[RAW])
    assert [o[0] for o in options] == ['audio', 'hd', 'pad:GuliKit', 'pad:Gone', 'pad:']     # the Pro Controller once, as HD
    assert 'HD rumble' in options[1][2] and options[3][1] == 'Gone (not connected)'
    assert [o[0] for o in sp.output_options((), pads=pads[:1], hds=[])] == ['audio', 'pad:GuliKit']
    assert 'No Switch Pro Controller' in sp.output_options(('hd',), pads=[], hds=[])[1][2]


def test_the_output_set_is_saved_and_older_settings_still_load(tmp_path):
    from oversteer.model import Model
    store = str(tmp_path / 'seat_shaker.ini')
    old = Model.shaker_store, Model.shaker_global
    try:
        with open(store, 'w') as f:                                    # written by the version before the set
            f.write("[DEFAULT]\nseat_shaker = 1\nseat_shaker_device = GuliKit\nseat_shaker_output = controller\n")
        Model.load_shaker_store(store)
        model = Model.__new__(Model)
        model.data, model.ui = {'seat_shaker': None}, None
        assert model.get_seat_shaker_outputs() == ('pad:GuliKit',) and model.get_seat_shaker() is True
        model.data = {'seat_shaker_output': 'audio', 'seat_shaker_device': None}       # an older profile's keys win
        assert model.get_seat_shaker_outputs() == ('audio',)
        model.data = {'seat_shaker': None}
        model.set_seat_shaker_outputs(['hd', 'pad:GuliKit', 'pad:100% pad, "B"', 'nonsense'])
        assert model.get_seat_shaker_outputs() == ('hd', 'pad:GuliKit', 'pad:100% pad, "B"')
        assert model.get_seat_shaker_output() == 'hd' and model.get_seat_shaker_device() == 'GuliKit'     # the older keys follow
        Model.load_shaker_store(store)                                 # a new start, a profile without the keys
        other = Model.__new__(Model)
        other.data, other.ui = {'seat_shaker': None}, None
        assert other.get_seat_shaker_outputs() == ('hd', 'pad:GuliKit', 'pad:100% pad, "B"')
        other.set_seat_shaker_outputs([])
        assert other.get_seat_shaker_outputs() == ()                   # nothing ticked is a choice too
        other.set_seat_shaker_output('audio')                          # the older setter still works
        assert other.get_seat_shaker_outputs() == ('audio',)
        assert 'seat_shaker_outputs' in Model.SHAKER_KEYS
    finally:
        Model.shaker_store, Model.shaker_global = old


def test_the_window_lists_one_checkbox_per_output_and_ticking_sets_the_set(monkeypatch):
    gi = __import__('gi')
    gi.require_version('Gtk', '3.0')
    from gi.repository import Gtk
    from oversteer.gtk_ui import GtkUi
    monkeypatch.setattr(sp, 'output_options', lambda chosen=(), pads=None, hds=None: [
        ('audio', 'Sound output', ''), ('hd', 'Switch HD rumble', 'Pro: plays'), ('pad:GuliKit', 'GuliKit', '')])
    sets = []

    class Model:
        def set_seat_shaker_outputs(self, outputs):
            sets.append(tuple(outputs))
    ui = GtkUi.__new__(GtkUi)
    ui.controller = type('C', (), {'model': Model()})()
    ui.seat_shaker_outputs_box = Gtk.Box()
    ui.seat_shaker_audio_row, ui.seat_shaker_advice_row = Gtk.ListBoxRow(), Gtk.ListBoxRow()
    GtkUi._fill_seat_shaker_outputs(ui, ('hd',))
    checks = dict(ui._seat_shaker_checks)
    assert list(checks) == ['audio', 'hd', 'pad:GuliKit'] and [c.get_active() for c in checks.values()] == [False, True, False]
    assert checks['hd'].get_tooltip_text() == 'Pro: plays' and not sets            # filling is not a choice
    checks['pad:GuliKit'].set_active(True)
    assert sets == [('hd', 'pad:GuliKit')] and GtkUi._seat_shaker_chosen(ui) == ('hd', 'pad:GuliKit')
    GtkUi._fill_seat_shaker_outputs(ui, ('hd', 'pad:GuliKit'))
    assert dict(ui._seat_shaker_checks)['hd'] is checks['hd']                      # unchanged: not rebuilt
    GtkUi._fill_seat_shaker_outputs(ui, ('audio',))
    assert GtkUi._seat_shaker_chosen(ui) == ('audio',) and len(sets) == 1


def test_a_raw_node_that_refuses_falls_back_at_once_and_raw_access_that_appears_is_taken_up(monkeypatch):
    pads, opened, state = [], [], {'raw': False, 'refuse': True}

    def pad_opener(path):
        pads.append(FakePad(path))
        return pads[-1]

    def hd_opener(candidate, opener):
        if state['refuse']:
            raise PermissionError(13, 'Permission denied')
        opened.append(FakeHd(candidate))
        return opened[-1]
    monkeypatch.setattr(sp, 'HD_REFUSED', 0.0)
    began = time.monotonic()

    def finder(device):
        if time.monotonic() - began > 1.0:                                  # udev gives access a second later
            state['raw'], state['refuse'] = True, False
        return RAW if state['raw'] or state['refuse'] else NOT_RAW
    _run_child(monkeypatch, [(3.6, HD_ON, S)], opener=pad_opener, hd_opener=hd_opener, hd_finder=finder)
    assert pads and pads[0].path == '/dev/input/event7' and pads[0].uploads      # refused: its ordinary rumble, at once
    assert len(opened) == 1 and opened[0].sets and opened[0].closed         # then the raw output, on the retry
    assert all(p.closed for p in pads)                                      # and the fallback pad let go


def test_the_older_device_setter_keeps_the_other_chosen_outputs(tmp_path):
    from oversteer.model import Model
    old = Model.shaker_store, Model.shaker_global
    try:
        Model.load_shaker_store(str(tmp_path / 'seat_shaker.ini'))
        model = Model.__new__(Model)
        model.data, model.ui = {'seat_shaker': None}, None
        model.set_seat_shaker_outputs(['hd', 'pad:A', 'pad:B', 'audio'])
        model.set_seat_shaker_device('C')                                   # names the first pad; the set stays
        assert model.get_seat_shaker_outputs() == ('hd', 'pad:C', 'pad:B', 'audio')
        model.set_seat_shaker_device('B')                                   # (one already chosen: once)
        assert model.get_seat_shaker_outputs() == ('hd', 'pad:B', 'audio')
        model.set_seat_shaker_outputs(['audio'])
        model.set_seat_shaker_device('D')                                   # no pad chosen: none added
        assert model.get_seat_shaker_outputs() == ('audio',)
    finally:
        Model.shaker_store, Model.shaker_global = old


def test_the_default_pad_is_never_grabbed_and_only_named_pads_and_the_pro_are(monkeypatch):
    opened = {}

    def pad_opener(path):
        opened[path] = FakeGuard(path)
        return opened[path]
    found = [('/dev/input/event28', 'Driving pad'), ('/dev/input/event30', 'GuliKit')]
    default = ('cfg', True, None, 100, 100, 'controller', None)                      # the older default: 'pad:'
    _run_child(monkeypatch, [(0.3, default, S_PAD)], opener=pad_opener, found=found)
    assert list(opened) == ['/dev/input/event28'] and opened['/dev/input/event28'].uploads
    assert opened['/dev/input/event28'].grabs == 0                                   # plays unnamed (the app names it: gui.name_first_pad)
    opened.clear()
    both = ('cfg', True, None, 100, 100, 'controller', None, ('pad:', 'pad:GuliKit', 'hd'))
    fallback = dict(NOT_RAW, others=['/dev/input/event6'])
    _run_child(monkeypatch, [(0.3, both, S_PAD)], opener=pad_opener, hd_finder=lambda device: fallback, found=found)
    assert opened['/dev/input/event28'].grabs == 0 and opened['/dev/input/event30'].grabs == 1     # only the named one
    assert opened['/dev/input/event7'].grabs == 1 and opened['/dev/input/event6'].grabs == 1       # the Pro and its motion node
    assert not opened['/dev/input/event6'].uploads and all(d.closed for d in opened.values())
    options = sp.output_options(('pad:',), pads=found, hds=[])
    assert options[-1][0] == 'pad:' and 'Driving pad' in options[-1][1] and 'nothing is hidden' in options[-1][2]
    assert 'raw HID node' in options[1][2]                                           # a named pad: what the hold covers


def test_feel_maps_silence_to_silence_and_onset_to_the_floor_monotonically():
    table = ((40.0, 0.3), (80.0, 0.4), (160.0, 0.6), (320.0, 0.5))
    for hz in (30.0, 40.0, 100.0, 160.0, 250.0, 320.0, 500.0):
        assert hd.feel(hz, 0.0, table) == 0.0 and hd.feel(hz, -1.0, table) == 0.0
        assert hd.feel(hz, 1.0, table) == pytest.approx(1.0) and hd.feel(hz, 2.0, table) == pytest.approx(1.0)
        floor = hd.feel_floor(hz, table)
        assert hd.feel(hz, 0.01, table) == pytest.approx(floor, abs=0.01) and hd.feel(hz, 0.01, table) > floor
        values = [hd.feel(hz, a / 20.0, table) for a in range(0, 21)]
        assert all(b > a for a, b in zip(values[1:], values[2:])) and min(values[1:]) >= floor
    assert hd.feel_floor(160.0, table) == 0.6 and hd.feel_floor(10.0, table) == 0.3 and hd.feel_floor(900.0, table) == 0.5
    assert 0.4 < hd.feel_floor(113.0, table) < 0.6                              # (between points: interpolated)
    assert all(a == 0.5 for t in hd.FEEL_FLOOR.values() for _f, a in t)          # the conservative default, not measured


def test_nothing_below_the_devices_quantum_is_lifted_to_the_floor():
    assert hd.amp_step(0.004) == 0 and hd.feel(160.0, 0.004) == 0.0 and hd.feel(160.0, 0.0049, band='high') == 0.0
    assert hd.feel(160.0, 0.01) > 0.5
    m = hd.HdMapper(boost=0.01, compensate=True)                                  # the engine at the high band: 0.3 x 0.01
    side = m.bands({'hz': 100.0, 'engine': 0.3, 'thump': 0.0}, 0.0)[0]
    assert side[1] > 0.5 and side[3] == 0.0
    plain = hd.HdMapper(boost=0.01).bands({'hz': 100.0, 'engine': 0.3, 'thump': 0.0}, 0.0)[0]
    assert plain == (100.0, 0.3, 320.0, pytest.approx(0.003))                      # (not compensated unless asked)
    assert hd.packet(0, side, side)[2:10] != hd.NEUTRAL * 2                       # (what is played is what set() checks for silence)


def test_the_event_is_felt_once_before_the_octave_shares_so_the_fold_still_enters_at_zero():
    def tones(v):
        m = hd.HdMapper(compensate=True)
        m._rand = lambda: 0.0                                                      # (the pulse is on)
        side = m.bands({'hz': 0.0, 'engine': 0.0, 'thump': 0.0, 'spin': 0.6, 'v_spinning': v}, 1.0)[0]
        return [(side[0], side[1]), (side[2], side[3])]
    fold = hd.STRONG_HZ[1] * hd.TREAD                                              # the carrier speed where it folds
    before, after = tones(fold - 0.002), tones(fold + 0.002)
    for tone in before + after:
        if tone[0] < 114.5 or tone[0] > 450.0:                                     # the tone entering or leaving
            assert tone[1] < 0.01
    def at_226(ts):
        return sum(a for f, a in ts if 200.0 < f < 250.0)
    assert abs(at_226(before) - at_226(after)) < 0.02 and at_226(before) > 0.7      # the one that changes band: full, continuous
    for v in [fold * (0.8 + 0.4 * i / 200.0) for i in range(201)]:                  # a sweep: no tone steps by more than a share
        lo, hi = tones(v), tones(v + 0.0005)
        for (f1, a1), (f2, a2) in zip(lo, hi):
            if abs(f1 / f2 - 1) < 0.01:
                assert abs(a1 - a2) < 0.05


# -- routing by frequency between an ERM pad and the Switch controller --

def test_route_outputs_splits_only_where_an_erm_pad_and_the_switch_controller_are_both_open():
    assert sp.route_outputs(True, True) == ('low', 'high')          # {ERM, HD} (and {ERM, HD, audio}: audio always plays the full mix)
    assert sp.route_outputs(True, False) == ('full', 'full')        # {ERM} and two ERM pads
    assert sp.route_outputs(False, True) == ('full', 'full')        # {HD}
    assert sp.route_outputs(False, False) == ('full', 'full')
    assert ss.route_magnitudes((0.6, 0.4)) == (0.6, 0.4) and ss.route_magnitudes((0.6, 0.4), 'low') == (0.6, 0.0)
    assert ss.route_magnitudes((0.6, 0.4), 'high') == (0.0, 0.4)
    low, high = ss.lr_weights(ss.SPLIT_HZ)
    assert low == pytest.approx(0.5) and high == pytest.approx(0.5)
    assert ss.lr_weights(10.0)[0] > 0.99 and ss.lr_weights(320.0)[1] > 0.99


def test_in_the_pair_the_clunk_goes_to_the_strong_motor_and_not_to_the_switch_controller_but_traction_reaches_it():
    m = hd.HdMapper()
    clunk = {'hz': 40.0, 'engine': 0.0, 'thump': 0.6}
    assert m.bands(clunk, 0.0)[0] is not None                         # alone, the Switch controller plays it
    side = m.bands(clunk, 0.0, 'high')[0]
    assert side is None or side[1] == side[3] == 0.0                    # in the pair it does not (silence: zero amplitudes)
    erm = ss.ErmMapper()
    wave = [0.6 * math.sin(2 * math.pi * ss.CLUNK_HZ * i / ss.RATE) for i in range(400)]
    magnitudes = erm.magnitudes(*erm.feed(wave))
    routed = ss.route_magnitudes(magnitudes, 'low')
    assert routed[0] > 0.0 and routed[1] == 0.0                       # the heavy motor has it
    texture = {'hz': 0.0, 'engine': 0.0, 'thump': 0.0, 'spin': 0.6, 'v_spinning': 20.0}
    played = {m.bands(texture, t / 100.0, 'high')[0] for t in range(40)} - {None}
    assert any(side[1] > 0 or side[3] > 0 for side in played)         # the texture pulses reach it
    for t in range(10):                                                # (byte-identical to the full mix where alone)
        a, b = hd.HdMapper(), hd.HdMapper()
        assert a.bands(texture, t / 50.0) == b.bands(texture, t / 50.0, 'full')


def test_the_engines_firing_frequency_goes_to_the_controller_that_reproduces_it():
    low = {'hz': 40.0, 'engine': 0.6, 'thump': 0.0}
    high = {'hz': 200.0, 'engine': 0.6, 'thump': 0.0}
    assert hd.HdMapper.engine(low, 'high') is None or hd.HdMapper.engine(low, 'high')[1] < 0.1       # 41 Hz: the pad's
    assert hd.HdMapper.engine(high, 'high')[1] > 0.55                                                 # 200 Hz: the Switch's
    assert hd.HdMapper.engine(low) == (41.0, 0.6) and hd.HdMapper.engine(high) == (200.0, 0.6)       # alone: unchanged


def test_the_child_plays_the_pair_by_frequency_and_a_pad_alone_the_full_mix(monkeypatch):
    def run(outputs, message=S):
        pads, opened = [], []

        def opener(path):
            pads.append(FakeDev(path, 'pad', (ecodes.FF_RUMBLE,)))
            return pads[-1]

        def hd_opener(candidate, o):
            opened.append(FakeHd(candidate))
            return opened[-1]
        _run_child(monkeypatch, [(0.6, ('cfg', True, None, 100, 100, 'controller', None, outputs), message)], opener=opener,
                   hd_opener=hd_opener, hd_finder=lambda d: RAW)
        return pads, opened
    pads, opened = run(('pad:', 'hd'))
    uploads = [u for p in pads for u in p.uploads if u[1] or u[2]]
    assert all(u[2] == 0 for u in uploads)                  # the weak (fast) motor is the Switch's content
    assert any(s[0] is not None for o in opened for s in o.sets)         # and the Switch controller plays the 200 Hz engine
    pads, opened = run(('pad:',))
    assert all(u[2] == 0 or u[2] >= 0.74 * 65535 for p in pads for u in p.uploads)    # alone, the 200 Hz engine on the weak motor plays only where it maps to 0.75 or more
    pads, opened = run(('pad:',), S_PAD)
    assert any(u[1] > 0 for p in pads for u in p.uploads)                # and its 50 Hz one on the strong motor


# -- the crossover setting --

def test_the_crossover_setting_defaults_clamps_and_round_trips(tmp_path):
    from oversteer.model import Model
    store = str(tmp_path / 'seat_shaker.ini')
    old = Model.shaker_store, Model.shaker_global
    try:
        Model.load_shaker_store(store)
        model = Model.__new__(Model)
        model.data, model.ui = {'seat_shaker': None}, None
        assert model.get_seat_shaker_crossover() == 80 and 'seat_shaker_crossover' in Model.SHAKER_KEYS
        model.set_seat_shaker_crossover(120)
        assert model.get_seat_shaker_crossover() == 120
        model.set_seat_shaker_crossover(5)
        assert model.get_seat_shaker_crossover() == 40
        model.set_seat_shaker_crossover(9999)
        assert model.get_seat_shaker_crossover() == 200
        model.set_seat_shaker_crossover(150)
        Model.load_shaker_store(store)                                   # a new start: the app-wide copy
        other = Model.__new__(Model)
        other.data, other.ui = {'seat_shaker': None}, None
        assert other.get_seat_shaker_crossover() == 150
    finally:
        Model.shaker_store, Model.shaker_global = old
    assert sp.clean_crossover(10) == 40.0 and sp.clean_crossover(500) == 200.0 and sp.clean_crossover('x') == ss.SPLIT_HZ


def test_content_an_octave_either_side_of_the_crossover_lands_on_the_right_device_at_lr4_levels():
    for split in (80.0, 120.0):
        low, high = ss.lr_weights(split, split)
        assert low == pytest.approx(0.5) and high == pytest.approx(0.5)          # -6 dB each at the crossover
        assert low + high == pytest.approx(1.0)
        below_low, below_high = ss.lr_weights(split / 2, split)
        above_low, above_high = ss.lr_weights(split * 2, split)
        assert below_low == pytest.approx(16 / 17) and below_high == pytest.approx(1 / 17)     # an octave down: the pad's
        assert above_high == pytest.approx(16 / 17) and above_low == pytest.approx(1 / 17)     # an octave up: the Switch's
    # the engine's firing frequency on the Switch controller follows the setting
    parts = {'hz': 100.0, 'engine': 0.6, 'thump': 0.0}
    at80 = hd.HdMapper.engine(parts, 'high', 80.0)[1]
    at150 = hd.HdMapper.engine(parts, 'high', 150.0)[1]
    assert at80 == pytest.approx(0.6 * ss.lr_weights(100.0, 80.0)[1]) and at150 < at80 / 3
    # the clunk (32 Hz) stays off the Switch controller at the default and above (at 40 Hz it is the pad's by a share)
    assert all(hd.HdMapper.engine({'hz': 41.0, 'engine': 0.0, 'thump': 0.6}, 'high', xo) is None for xo in (80.0, 200.0))
    assert hd.HdMapper.engine({'hz': 41.0, 'engine': 0.0, 'thump': 0.6}, 'high', 40.0)[1] < 0.3


def test_changing_the_crossover_takes_effect_live_in_the_running_shaker_process(monkeypatch):
    def run(messages):
        pads = []

        def opener(path):
            pads.append(FakeDev(path, 'pad', (ecodes.FF_RUMBLE,)))
            return pads[-1]
        cfg = ('cfg', True, None, 100, 100, 'controller', None, ('pad:', 'hd'))
        _run_child(monkeypatch, [(0.1, cfg, None)] + [(1.2, m, S) for m in messages], opener=opener,
                   hd_opener=lambda c, o: FakeHd(c), hd_finder=lambda d: RAW)
        return [u[1] for p in pads for u in p.uploads]
    high_xo = run([('xo', 200.0)])                     # the 200 Hz engine is at -6 dB: the pad's strong motor plays some
    assert high_xo and max(high_xo) > 0.0
    live = run([('xo', 200.0), ('xo', 40.0)])           # the same process, the crossover moved down: it fades from the pad
    assert max(live) > 0.0 and live[-1] < max(live)
    proc = sp.ShakerProcess()
    proc.set_crossover(5)
    assert proc._crossover == 40.0


# -- each output's own strength --

def test_output_strengths_round_trip_clamp_and_ignore_audio(tmp_path):
    from oversteer.model import Model
    store = str(tmp_path / 'seat_shaker.ini')
    old = Model.shaker_store, Model.shaker_global
    try:
        Model.load_shaker_store(store)
        model = Model.__new__(Model)
        model.data, model.ui = {'seat_shaker': None}, None
        assert model.get_seat_shaker_output_strengths() == {}                        # every output 100 % until set
        model.set_seat_shaker_output_strengths({'hd': 60, 'pad:': 250, 'audio': 10, 'pad:DualShock 4': -5})
        assert model.get_seat_shaker_output_strengths() == {'hd': 60, 'pad:': 100, 'pad:DualShock 4': 0}
        model.set_seat_shaker_output_strengths({'hd': 30})                            # merged
        Model.load_shaker_store(store)
        other = Model.__new__(Model)
        other.data, other.ui = {'seat_shaker': None}, None
        assert other.get_seat_shaker_output_strengths()['hd'] == 30 and other.get_seat_shaker_output_strengths()['pad:'] == 100
    finally:
        Model.shaker_store, Model.shaker_global = old
    assert sp.clean_strengths({'hd': 50, 'audio': 50, 'x': 1, 'pad:': 'a'}) == {'hd': 0.5}


def test_strength_scales_the_requested_amplitude_before_the_floor_and_zero_is_silent():
    parts = {'hz': 200.0, 'engine': 0.8, 'thump': 0.0}
    for compensate in (False, True):
        m = hd.HdMapper(compensate=compensate)
        full = m.bands(parts, 0.0)[0][1]
        half = m.bands(parts, 0.0, scale=0.5)[0][1]
        off = m.bands(parts, 0.0, scale=0.0)[0]
        assert off[1] == 0.0 and off[3] == 0.0                                    # 0 %: silent (zero amplitudes: set() sends neutral)
        assert half < full
        assert half == pytest.approx(hd.feel(200.0, 0.4) if compensate else 0.4)
    low = hd.HdMapper(compensate=True).bands(parts, 0.0, scale=0.05)[0][1]           # a small strength is still lifted to the floor
    assert low >= hd.feel_floor(200.0)
    texture = {'hz': 0.0, 'engine': 0.0, 'thump': 0.0, 'spin': 0.6, 'v_spinning': 20.0}
    m = hd.HdMapper(compensate=True)
    m._rand = lambda: 0.0
    side = m.bands(texture, 1.0, scale=0.0)[0]
    assert side[1] == 0.0 and side[3] == 0.0


def test_the_child_applies_each_outputs_strength_live_to_its_own_device(monkeypatch):
    def run(strengths):
        pads, opened = [], []

        def opener(path):
            pads.append(FakeDev(path, 'pad', (ecodes.FF_RUMBLE,)))
            return pads[-1]

        def hd_opener(candidate, o):
            opened.append(FakeHd(candidate))
            return opened[-1]
        cfg = ('cfg', True, None, 100, 100, 'controller', None, ('pad:', 'hd'))
        _run_child(monkeypatch, [(0.1, cfg, None), (0.5, ('xo', 200.0), None), (0.5, ('str', strengths), S)], opener=opener,
                   hd_opener=hd_opener, hd_finder=lambda d: RAW)
        return [u[1] for p in pads for u in p.uploads if u[1] or u[2]], [s[0][1] for o in opened for s in o.sets if s[0] is not None]
    pad_full, hd_full = run({})
    pad_off, hd_half = run({'pad:': 0.0, 'hd': 0.5})
    assert pad_full and max(pad_full) > 0.0 and not pad_off                          # the pad at 0 %: nothing
    assert hd_full and hd_half and max(hd_half) < max(hd_full)                       # the Switch controller at 50 %: weaker, still played
    proc = sp.ShakerProcess()
    proc.set_strengths({'hd': 40, 'audio': 90})
    assert proc._strengths == {'hd': 0.4}


# -- review fixes: percent only, a live crossover that keeps the filters, traction and the engine routed by frequency --

def test_strengths_are_percent_only_and_the_crossover_and_strengths_are_sent_only_on_a_change():
    assert sp.clean_strengths({'hd': 1}) == {'hd': 0.01} and sp.clean_strengths({'hd': 100}) == {'hd': 1.0}
    from oversteer.model import Model
    model = Model.__new__(Model)
    model.data, model.ui = {'seat_shaker_strengths': '{"hd": 1}'}, None
    assert model.get_seat_shaker_output_strengths() == {'hd': 1}
    proc = sp.ShakerProcess()
    sent = []
    proc._send = sent.append
    proc.set_crossover(80.0)
    proc.set_strengths({})
    assert sent == []                                    # nothing changed: nothing sent
    proc.set_crossover(120.0)
    proc.set_crossover(120.0)
    proc.set_strengths({'hd': 1})
    proc.set_strengths({'hd': 1})
    assert sent == [('xo', 120.0), ('str', {'hd': 0.01})]


def test_moving_the_crossover_keeps_the_filters_running():
    erm = ss.ErmMapper(split=80.0)
    wave = [0.5 * math.sin(2 * math.pi * 50.0 * i / ss.RATE) for i in range(2000)]
    steady = ss.ErmMapper(split=80.0)
    for block in (wave[:1000],):
        erm.feed(block)
        steady.feed(block)
    z = [(f.z1, f.z2) for f in erm.low + erm.high]
    erm.set_split(80.0)
    assert [(f.z1, f.z2) for f in erm.low + erm.high] == z and erm.p == steady.p           # state kept
    assert erm.feed(wave[1000:1200]) == steady.feed(wave[1000:1200])                       # an unchanged value changes nothing
    erm.set_split(120.0)
    after = erm.feed(wave[1200:1400])
    assert after[0] > 0.2                                                                     # no dropout: the strong motor plays on


def test_the_engine_is_weighted_at_its_physical_frequency_and_the_surge_at_its_own():
    idle = {'hz': 27.0, 'engine': 0.5, 'thump': 0.0}                                          # 27 Hz is played at 41
    amp = hd.HdMapper.engine(idle, 'high')
    assert amp is None or amp[1] == pytest.approx(0.5 * ss.lr_weights(27.0)[1])              # (not the 41 Hz share, 5 x more)
    assert hd.HdMapper.engine(idle)[0] == 41.0
    surge = {'hz': 200.0, 'engine': 0.0, 'thump': 0.5, 'surge': 0.5, 'surge_hz': 4.5}
    assert hd.HdMapper.engine(surge, 'high') is None                                          # 4.5 Hz: nothing above the crossover
    mixed = {'hz': 200.0, 'engine': 0.3, 'thump': 0.4, 'surge': 0.2, 'surge_hz': 4.5}
    want = 0.3 * ss.lr_weights(200.0)[1] + 0.2 * ss.lr_weights(4.5)[1] + 0.2 * ss.lr_weights(ss.CLUNK_HZ)[1]
    assert hd.HdMapper.engine(mixed, 'high')[1] == pytest.approx(want)


def _tone_level(parts, route, split, scale=1.0):
    m = hd.HdMapper(compensate=True)
    m._rand = lambda: 0.0
    side = m.bands(dict(parts), 1.0, route, split, scale)[0]
    return side[1] + side[3] if side else 0.0


def _expected_hd(level, share):
    """The Switch controller's strong event at `level` requested and this high share: its own feel() on the linear
    share, faded only where it is the minor device (both bands at the resonances)."""
    x = level * share
    low, high = hd.feel(160.0, x), hd.feel(320.0, x, band='high')
    return min(low + high, 1.0) * (ss.minor_fade(share) if share < 0.5 else 1.0)       # (the two channels together stay under AMP_CEILING: scaled, not cut)


def test_each_traction_part_has_one_frequency_and_the_two_devices_split_it_linearly():
    spin = {'hz': 0.0, 'engine': 0.0, 'thump': 0.0, 'spin': 0.6}                              # no carrier: the synth's 38 Hz
    for split in (40.0, 80.0, 200.0):
        h = ss.lr_weights(38.0, split)[1]
        assert _tone_level(spin, 'high', split) == pytest.approx(_expected_hd(0.6, h), rel=1e-6)
        assert ss.lr_weights(ss.traction_frequency(spin, 'spin'), split)[0] == pytest.approx(1.0 - h)
    for v in (8.0, 20.0, 40.0):                                                                # a rolling tyre: ONE frequency, the tread's
        rolling = dict(spin, v_spinning=v)
        for split in (40.0, 80.0, 200.0):
            f = ss.traction_frequency(rolling, 'spin')
            assert f == pytest.approx(v / ss.TREAD)
            high = ss.lr_weights(f, split)[1]
            assert high + ss.lr_weights(f, split)[0] == pytest.approx(1.0)                    # linear shares add up to one part
    lock = {'hz': 0.0, 'engine': 0.0, 'thump': 0.0, 'lock': 0.6}
    assert ss.traction_frequency(lock, 'lock') == 17.0 and ss.traction_frequency(dict(lock, v_braked=10.0), 'lock') == pytest.approx(10 / ss.TREAD)


def test_the_minor_device_fades_the_dominant_one_never_does_and_no_event_is_lost():
    assert ss.minor_fade(0.1) == 0.0 and ss.minor_fade(0.05) == 0.0 and ss.minor_fade(0.3) == 1.0 and ss.minor_fade(0.5) == 1.0
    assert 0.0 < ss.minor_fade(0.2) < 1.0
    spin = {'hz': 0.0, 'engine': 0.0, 'thump': 0.0, 'spin': 0.05}                           # a small event, at the crossover
    at_xo = 38.0                                                                              # (the synth's 38 Hz part)
    hd_level = _tone_level(spin, 'high', at_xo)
    pad_share = ss.lr_weights(ss.traction_frequency(spin, 'spin'), at_xo)[0]
    assert hd_level > 0.0 or ss.ErmMapper.magnitude(0.05 * pad_share) > 0.0                   # felt on at least one device
    assert hd_level == pytest.approx(hd.feel(320.0, 0.05 * 0.5, band='high'), rel=1e-6) and hd_level > 0.5    # (a weak event: the high band; shares 0.5: neither fades)


def test_sweeping_a_part_across_the_crossover_gives_no_step_on_either_device():
    split = 80.0
    last_hd, last_pad = None, None
    for i in range(0, 241):
        f = 20.0 + i * 1.0                                                                     # 20 .. 260 Hz, 1 Hz steps
        parts = {'hz': 0.0, 'engine': 0.0, 'thump': 0.0, 'spin': 1.0, 'v_spinning': f * ss.TREAD}
        hd_level = _tone_level(parts, 'high', split)
        pad_level = ss.ErmMapper.magnitude(ss.part_gains(parts, split)['spin'][0])
        if last_hd is not None:
            assert abs(hd_level - last_hd) < 0.12
            onset = min(pad_level, last_pad) == 0.0 and max(pad_level, last_pad) <= ss.ERM_START + 0.07     # the pad's own ERM_FLOOR/ERM_START onset
            assert abs(pad_level - last_pad) < 0.12 or onset
        last_hd, last_pad = hd_level, pad_level


def test_a_big_crossover_jump_glides_without_overshooting_the_strong_motor():
    wave = [0.5 * math.sin(2 * math.pi * 60.0 * i / ss.RATE) for i in range(10)]
    def run(jump):
        erm = ss.ErmMapper(split=200.0)
        for _ in range(100):
            strong, weak = erm.feed(wave * 10)
        steady = strong
        peak = 0.0
        for _ in range(200):
            if jump:
                erm.set_split(ss.glide_split(erm.split, 40.0, 0.01))
            strong, weak = erm.feed(wave)
            peak = max(peak, strong)
        return steady, peak, erm.split
    steady, peak, split = run(True)
    assert split == pytest.approx(40.0) or split < 41.0
    end_level = ss.ErmMapper(split=40.0)
    for _ in range(100):
        final = end_level.feed(wave * 10)[0]
    assert peak <= max(steady, final) + 0.02                                                  # no overshoot of either steady level


def _pair_levels(parts, split=80.0, n=400):
    """(strong, weak) of a pad pair played as the pad routing does: every part through its own gains."""
    mapper = ss.ErmMapper(split=split)
    synth = ss.Synth()
    gains = ss.part_gains(parts, split)
    amps = (0.0, 0.0)
    for _ in range(n // 10):
        waves = {p: [parts.get(p if p in ss.TRACTION_PARTS else 'amp_' + p, 0.0) * math.sin(2 * math.pi * f * i / ss.RATE)
                     for i in range(10)] for p, f in {**ss.TRACTION_HZ, 'engine': parts.get('hz') or 30.0, 'clunk': ss.CLUNK_HZ,
                                                      'surge': 4.5}.items() if p in ss.PARTS}
        rows = range(10)
        amps = mapper.feed_split(*[[sum(gains[p][side] * waves[p][i] for p in group) for i in rows]
                                   for group, side in ((ss.ENGINE_PARTS, 0), (ss.ENGINE_PARTS, 1), (ss.TRACTION_PARTS, 0), (ss.TRACTION_PARTS, 1))])
    return amps


def test_a_pad_routed_high_gets_each_traction_parts_high_share_and_the_shares_sum_to_one():
    spin = {'hz': 0.0, 'spin': 0.8, 'v_spinning': 15.0}                         # a 500 Hz tread: far above the crossover
    gains = ss.part_gains(spin)
    assert gains['spin'][0] + ss.lr_weights(500.0)[1] == pytest.approx(gains['spin'][0] + gains['spin'][1], abs=1e-2)
    low, high = ss.lr_weights(ss.traction_frequency(spin, 'spin'))
    assert gains['spin'][0] == 0.0 and gains['spin'][1] == pytest.approx(high)    # the low device is faded out, the high has it
    strong, weak = _pair_levels(spin)
    assert weak > 0.5 and strong < 0.05                                           # felt on the high device
    for f in (60.0, 80.0, 100.0, 300.0):                                          # (shares of one part add up to one)
        l, h = ss.lr_weights(f)
        assert l + h == pytest.approx(1.0)


def test_each_part_is_faded_by_its_own_share_not_the_mixs():
    mix = {'hz': 30.0, 'spin': 0.85, 'v_spinning': 15.0, 'engine': 0.15}         # a quiet 30 Hz engine under a loud 500 Hz spin
    gains = ss.part_gains(mix)
    assert gains['engine'][0] == 1.0                                              # the pad's engine: dominant at 30 Hz, never faded
    assert gains['spin'][0] == 0.0 and gains['spin'][1] > 0.9                     # spin follows its own share
    assert gains['engine'][1] == 0.0                                              # and the engine is not the high device's
    strong, weak = _pair_levels(dict(mix, amp_engine=0.15))
    alone = _pair_levels({'hz': 30.0, 'engine': 0.15, 'amp_engine': 0.15})[0]
    assert strong == pytest.approx(alone, rel=0.05) and strong > 0.05             # the engine is felt on the pad whatever the spin does
    assert weak > 0.5                                                             # and the spin on the other device
    hd_side = hd.HdMapper(compensate=True).bands({'hz': 30.0, 'engine': 0.15, 'thump': 0.0}, 0.0, 'high')[0]
    assert hd_side is None                                                        # (the Switch controller: not its content)


def test_a_single_output_with_compensation_is_unchanged_by_the_per_component_split():
    """What 097f761 played: the engine's amplitude min(engine + thump, 1) x strength through feel() once."""
    cases = [(40.0, 0.3, 0.2, 0.0), (120.0, 0.05, 0.05, 0.0), (200.0, 0.8, 0.0, 0.0), (90.0, 0.3, 0.4, 0.2), (300.0, 0.02, 0.0, 0.0)]
    for scale in (1.0, 0.5):
        for hz, engine, thump, surge in cases:
            parts = {'hz': hz, 'engine': engine, 'thump': thump, 'surge': surge, 'surge_hz': 4.5}
            side = hd.HdMapper(compensate=True).bands(parts, 0.0, 'full', 80.0, scale)[0]
            played = max(hz, 41.0)
            while played > hd.ENGINE_HZ[1]:
                played *= 0.5
            want = hd.feel(played, min(engine + thump, 1.0) * scale)
            assert side[1] == pytest.approx(want, abs=1e-12), (hz, engine, thump, scale)
    mixed = {'hz': 100.0, 'engine': 0.3, 'thump': 0.0, 'spin': 0.6}
    m = hd.HdMapper(compensate=True)
    m._rand = lambda: 0.0
    low, high = hd.feel(160.0, 0.6), hd.feel(320.0, 0.6, band='high')
    assert m.bands(mixed, 1.0)[0][1] == pytest.approx(low / max(low + high, 1.0))          # a traction event over the engine: as before (the two channels under the ceiling)


def test_single_output_matches_the_one_level_formula_on_random_mixes():
    import random
    rng = random.Random(7)
    for _ in range(300):
        hz = rng.choice([27.0, 40.0, 90.0, 120.0, 200.0, 350.0, 900.0])
        parts = {'hz': hz, 'engine': rng.random() * rng.choice([0.01, 0.2, 1.0]), 'thump': rng.random() * rng.choice([0.0, 0.05, 0.5]),
                 'surge': rng.random() * 0.05, 'surge_hz': 4.5}
        parts['surge'] = min(parts['surge'], parts['thump'])
        scale = rng.choice([1.0, 0.5])
        boost = rng.choice([0.0, 0.5])
        side = hd.HdMapper(boost=boost, compensate=True).bands(parts, 0.0, 'full', 80.0, scale)[0]
        x = min(parts['engine'] + parts['thump'], 1.0) * scale
        played = hz
        while played > hd.ENGINE_HZ[1]:
            played *= 0.5
        if side is None:
            assert parts['engine'] + parts['thump'] < hd.FLOOR
            continue
        assert side[0] == max(played, 41.0)
        low, high = hd.feel(side[0], x), hd.feel(320.0, x * boost, band='high')
        squeeze = max(low + high, 1.0)                                                                     # (the two channels together stay under AMP_CEILING)
        assert side[1] == pytest.approx(low / squeeze, abs=1e-12) and side[3] == pytest.approx(high / squeeze, abs=1e-12)


def test_a_faded_minor_component_never_dims_the_dominant_one_and_does_not_dip_across_the_split():
    base = {'hz': 200.0, 'engine': 0.1, 'thump': 0.0}
    alone = hd.HdMapper(compensate=True).bands(base, 0.0, 'high', 80.0)[0][1]
    with_clunk = hd.HdMapper(compensate=True).bands(dict(base, thump=0.7), 0.0, 'high', 80.0)[0][1]
    assert with_clunk >= alone - 1e-12                                                # (the clunk is at a 0.025 share, faded to 0)
    mix = {'hz': 200.0, 'engine': 0.05, 'thump': 0.3}
    for split in (100.0, 50.0, 40.0):                                                   # the clunk's share passing 0.1 .. 0.3
        without = hd.HdMapper(compensate=True).bands(dict(mix, thump=0.0), 0.0, 'high', split)
        withit = hd.HdMapper(compensate=True).bands(mix, 0.0, 'high', split)[0]
        assert withit[1] >= (without[0][1] if without[0] else 0.0) - 1e-9
    sweep = [hd.HdMapper(compensate=True).bands(dict(mix, thump=0.3), 0.0, 'high', float(sp))[0] for sp in range(30, 120, 2)]
    ys = [side[1] if side else 0.0 for side in sweep]
    assert all(abs(b - a) < 0.1 for a, b in zip(ys, ys[1:]))                           # (no dip as the share crosses 0.1 .. 0.3)


def test_a_shared_engine_part_plays_while_its_summed_levels_encode():
    parts = {'hz': 60.0, 'engine': 0.05, 'thump': 0.0}
    last = None
    for i in range(0, 200):
        split = 60.0 + i * 0.05
        side = hd.HdMapper(compensate=True).bands(parts, 0.0, 'high', split)[0]
        level = side[1] if side else 0.0
        share = ss.lr_weights(60.0, split)[1]
        if 0.05 * share >= 0.005:                                         # the sum encodes: it plays, whatever FLOOR x share says
            assert level > 0.0, split
        if last is not None and share >= 0.3:
            assert abs(level - last) < 0.1                               # no step to silence on the way
        last = level


def test_the_guard_plays_and_stops_through_a_write_only_descriptor(tmp_path):
    import fcntl
    out, guard, packets, _slept = _output(tmp_path)
    assert fcntl.fcntl(guard.fd, fcntl.F_GETFL) & os.O_ACCMODE == os.O_WRONLY
    with pytest.raises(Exception, match='no write access'):
        guard.write(ecodes.EV_FF, 5, 1)                                    # (python-evdev's refusal)
    out.close(wait=True)
    assert guard.writes == [(ecodes.EV_FF, 5, 1), (ecodes.EV_FF, 5, 0)] and guard.erased == [5]


def test_silence_is_sent_once_more_after_a_gap_and_a_new_tone_cancels_it(tmp_path):
    out, _guard, packets, _slept = _output(tmp_path)
    side = (160.0, 0.46, 320.0, 0.2)
    step = hd.PERIOD + 1e-6
    t = 10.0
    assert out.set(side, side, t) and out.flush()
    wrote = []
    for _ in range(hd.ZERO_PACKETS + 2):
        t += step
        wrote.append(out.set(None, None, t))
        out.flush()
    assert wrote == [True] * hd.ZERO_PACKETS + [False] * 2
    assert not out.set(None, None, t + hd.TAIL_GAP / 2)                      # not yet
    assert out.set(None, None, t + hd.TAIL_GAP + 0.001) and out.flush()      # the tail: one more silence
    assert not out.set(None, None, t + 2 * hd.TAIL_GAP) and not out.set(None, None, t + 5.0)       # and then nothing
    silent = [p for p in packets() if p[2:10] == hd.NEUTRAL + hd.NEUTRAL]
    assert len(silent) == hd.ZERO_PACKETS + 1
    # a tone in between starts the count again
    out.set(side, side, t + 6.0)
    out.set(None, None, t + 6.0 + step)
    out.flush()
    assert out.tail_at is None and out.zeros == hd.ZERO_PACKETS - 1          # (the tail comes after the last of the three)
    out.set(side, side, t + 6.0 + 2 * step)
    assert out.tail_at is None and out.zeros == hd.ZERO_PACKETS
    out.close(wait=True)


def test_take_load_never_takes_the_two_channels_over_the_ceiling():
    ratios = [[100.0, 0.5], [200.0, 0.5]]
    side, left = hd.take_load((160.0, 0.3, 320.0, 0.6), 2.0, ratios, 160.0)
    assert side[1] + side[3] <= hd.AMP_CEILING + 1e-9 and left > 0.0                      # (the room is what the ceiling leaves over the high channel)
    side, left = hd.take_load((160.0, 0.3, 320.0, 0.0), 2.0, ratios, 160.0)
    assert side[1] + side[3] <= hd.AMP_CEILING + 1e-9
