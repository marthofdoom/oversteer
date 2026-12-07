"""The seat shaker: the synth's physics (seat_shaker), the pad mapping, device choice and the process boundary
(seat_shaker_process) with fakes only: no device is opened for real and no virtual device is made."""
import math
import os
import pickle
import socket
import time

import pytest
from evdev import ecodes

from oversteer import seat_shaker as ss
from oversteer import seat_shaker_process as sp
from oversteer.telemetry_formats import Sample


def frame(**kw):
    s = Sample(rpm=kw.pop('rpm', 3000.0))
    for k, v in kw.items():
        setattr(s, k, v)
    return s


def run(synth, s, seconds, mapper=None):
    synth.update(s)
    out = synth.render(int(seconds * synth.rate))
    return out


def rms(x):
    return math.sqrt(sum(v * v for v in x) / len(x)) if x else 0.0


def dominant(x, rate, lo=5, hi=300):
    best, bf = 0.0, 0
    for f in range(lo, hi):
        c = sum(v * math.cos(2 * math.pi * f * i / rate) for i, v in enumerate(x))
        d = sum(v * math.sin(2 * math.pi * f * i / rate) for i, v in enumerate(x))
        m = c * c + d * d
        if m > best:
            best, bf = m, f
    return bf


def test_firing_frequency_is_rpm_over_60_times_cylinders_over_2():
    synth = ss.Synth()
    s = frame(rpm=3000.0, throttle=0.5, max_rpm=7000.0, cylinders=6)
    synth.update(s)
    assert synth.engine_hz == pytest.approx(150.0)
    s = frame(rpm=3000.0, throttle=0.5, max_rpm=7000.0)         # no cylinders: 4
    synth.update(s)
    assert synth.engine_hz == pytest.approx(100.0)
    wave = run(synth, s, 1.0)[500:]
    assert dominant(wave, synth.rate) == 100


def test_engine_amplitude_grows_with_load_and_stops_when_off():
    a = ss.Synth()
    low = rms(run(a, frame(rpm=3000.0, throttle=0.05, max_rpm=7000.0), 1.0)[500:])
    b = ss.Synth()
    high = rms(run(b, frame(rpm=3000.0, throttle=1.0, max_rpm=7000.0), 1.0)[500:])
    assert high > 2.0 * low > 0
    assert rms(run(a, frame(rpm=2.0), 0.5)[300:]) == pytest.approx(0.0, abs=1e-3)      # engine off (ACR's standstill rpm)
    assert rms(run(a, None, 0.5)[300:]) < 1e-3                                      # nothing arriving


def test_levels_scale_each_group():
    s = frame(rpm=3000.0, throttle=1.0, max_rpm=7000.0)
    full, half, none = ss.Synth(), ss.Synth(), ss.Synth()
    half.set_levels(0.5, 1.0)
    none.set_levels(0.0, 1.0)
    f, h, n = (rms(run(x, s, 1.0)[500:]) for x in (full, half, none))
    assert h == pytest.approx(0.5 * f, rel=0.02)
    assert n == 0.0


def test_gear_change_thump_decays():
    synth = ss.Synth()
    s = frame(rpm=3000.0, throttle=0.0, gear=2, max_rpm=7000.0)
    run(synth, s, 0.5)
    quiet = rms(run(synth, s, 0.3))
    s.gear = 3
    thump = rms(run(synth, s, 0.1))
    later = rms(run(synth, s, 0.5)[300:])
    assert thump > 2.0 * quiet and later < 0.5 * thump


def test_rev_limiter_gates_the_engine_at_the_cut_cadence():
    synth = ss.Synth()
    s = frame(rpm=7000.0, throttle=1.0, max_rpm=7000.0)
    wave = run(synth, s, 1.0)[200:]
    env = [rms(wave[i:i + 40]) for i in range(0, len(wave) - 40, 20)]
    assert max(env) > 3.0 * min(env)
    s.throttle = 0.0                                             # off the throttle: no cut
    wave = run(synth, s, 1.0)[200:]
    env = [rms(wave[i:i + 40]) for i in range(0, len(wave) - 40, 20)]
    assert max(env) < 2.0 * min(env)


def test_idle_lope_modulates_only_near_idle():
    synth = ss.Synth()
    wave = run(synth, frame(rpm=850.0, throttle=0.0, idle_rpm=850.0, max_rpm=7000.0), 2.0)[200:]
    env = [rms(wave[i:i + 100]) for i in range(0, len(wave) - 100, 50)]
    assert max(env) / min(env) > 1.15
    synth = ss.Synth()
    wave = run(synth, frame(rpm=4000.0, throttle=0.0, idle_rpm=850.0, max_rpm=7000.0), 2.0)[500:]
    env = [rms(wave[i:i + 100]) for i in range(0, len(wave) - 100, 50)]
    assert max(env) / min(env) < 1.25


def test_wheelspin_and_lockup_from_each_games_channels():
    # RBR: wheels_speed against speed
    synth = ss.Synth()
    synth.update(frame(rpm=6000.0, throttle=1.0, speed=5.0, wheels_speed=15.0, drivetrain=None))
    assert synth.target['spin'] > 0.3
    synth.update(frame(rpm=6000.0, throttle=1.0, speed=30.0, wheels_speed=30.5))
    assert synth.target['spin'] == 0.0
    synth.update(frame(rpm=3000.0, throttle=0.0, brake=1.0, speed=30.0, wheels_speed=10.0))
    assert synth.target['lock'] > 0.3
    # Forza: normalised ratio, 1 = the peak, per wheel; a front-wheel-drive car's rear wheels are not driven
    s = frame(rpm=6000.0, throttle=1.0, speed=10.0, drivetrain='fwd', slip_kind='normalised',
              slip_ratio=(0.2, 0.2, 3.0, 3.0), slip_angle=(0.1,) * 4)
    synth.update(s)
    assert synth.target['spin'] == 0.0
    s.drivetrain = 'rwd'
    synth.update(s)
    assert synth.target['spin'] > 0.3
    # ACR: the radius is learnt from free rolling, none is guessed before
    s = frame(rpm=3000.0, throttle=0.0, brake=0.0, speed=30.0, wheel_rot=(30 / 0.27,) * 4)
    synth = ss.Synth()
    synth.update(frame(rpm=3000.0, throttle=1.0, speed=5.0, wheel_rot=(60.0,) * 4))
    assert synth.target['spin'] == 0.0
    for _ in range(300):
        synth.update(s)
    synth.update(frame(rpm=6000.0, throttle=1.0, speed=5.0, wheel_rot=(40.0,) * 4))
    assert synth.target['spin'] > 0.3
    # ABS flag and sliding (slip angle past the peak, at speed; quiet in the grip)
    synth.update(frame(rpm=3000.0, brake=1.0, speed=30.0, abs_active=True))
    assert synth.target['abs'] > 0
    synth.update(frame(rpm=3000.0, speed=30.0, tyre_slip_angle=(0.02, 0.03, 0.02, 0.02)))
    assert synth.target['slide'] == 0.0
    synth.update(frame(rpm=3000.0, speed=30.0, tyre_slip_angle=(0.3, 0.3, 0.1, 0.1)))
    assert synth.target['slide'] > 0.2
    synth.update(frame(rpm=3000.0, speed=0.5, tyre_slip_angle=(0.3, 0.3, 0.1, 0.1)))
    assert synth.target['slide'] == 0.0


def test_a_channel_a_game_lacks_is_skipped():
    synth = ss.Synth()
    synth.update(Sample(rpm=3000.0))                  # nothing but rpm
    assert synth.target['spin'] == synth.target['lock'] == synth.target['slide'] == 0.0
    assert len(synth.render(10)) == 10


def test_frame_round_trips_a_sample():
    s = frame(rpm=1234.0, gear=3, wheel_rot=(1.0, 2.0, 3.0, 4.0))
    f = ss.Frame(pickle.loads(pickle.dumps(ss.frame_of(s))))
    assert f.rpm == 1234.0 and f.gear == 3 and f.wheel_rot == (1.0, 2.0, 3.0, 4.0) and f.torque is None


def _bands(hz, amp=0.5):
    mapper = ss.ErmMapper()
    return mapper.feed([amp * math.sin(2 * math.pi * hz * i / ss.RATE) for i in range(2000)])


def test_band_split_is_complementary_at_80_hz():
    strong, weak = _bands(17.0)
    assert strong == pytest.approx(0.5, abs=0.06) and weak < 0.02
    strong, weak = _bands(40.0)
    assert strong > 0.45 and weak < 0.08                       # (the old split sent 50 % of 30 Hz to the weak motor)
    strong, weak = _bands(80.0)
    assert strong == pytest.approx(weak, rel=0.15) and strong == pytest.approx(0.25, abs=0.03)   # -6 dB each
    strong, weak = _bands(160.0)
    assert weak > 0.45 and strong < 0.08
    strong, weak = _bands(30.0)
    assert strong > 0.48 and weak < 0.03


def test_erm_hysteresis_keeps_a_motor_from_chattering():
    mapper = ss.ErmMapper()
    just_over, just_under = ss.ERM_FLOOR * 1.02, ss.ERM_FLOOR * 0.9
    assert mapper.magnitudes(just_over, 0.0)[0] > 0
    assert mapper.magnitudes(just_under, 0.0)[0] > 0           # on: stays on down to 70 % of the floor
    assert mapper.magnitudes(ss.ERM_FLOOR * 0.6, 0.0)[0] == 0
    assert mapper.magnitudes(just_under, 0.0)[0] == 0          # off: needs the floor to start again


def test_erm_threshold_lifts_small_values_and_cuts_noise():
    m = ss.ErmMapper.magnitude
    assert m(0.0) == 0.0 and m(ss.ERM_FLOOR * 0.9) == 0.0
    assert m(ss.ERM_FLOOR * 1.01) >= ss.ERM_START - 1.0 / ss.ErmMapper.STEPS
    assert m(1.0) == 1.0 and m(0.5) > m(0.2)


class FakeDev:
    def __init__(self, path, name, ff):
        self.path, self.name, self._ff = path, name, ff
        self.uploads, self.writes, self.erased, self.closed = [], [], [], False

    def capabilities(self):
        return {ecodes.EV_FF: list(self._ff)}

    def upload_effect(self, effect):
        self.uploads.append((effect.id, effect.u.ff_rumble_effect.strong_magnitude, effect.u.ff_rumble_effect.weak_magnitude))
        return 3

    def write(self, etype, code, value):
        self.writes.append((etype, code, value))

    def erase_effect(self, i):
        self.erased.append(i)

    def close(self):
        self.closed = True


def _sysfs(tmp_path, nodes):
    for node, name, ff in nodes:
        base = tmp_path / node / 'device'
        (base / 'capabilities').mkdir(parents=True)
        (base / 'name').write_text(name + '\n')
        (base / 'capabilities' / 'ff').write_text(ff + '\n')
    return str(tmp_path)


def test_pad_candidates_come_from_sysfs_without_opening_a_device(tmp_path, monkeypatch):
    import evdev
    monkeypatch.setattr(evdev, 'InputDevice', lambda *a: pytest.fail("a device was opened"))
    def word(codes):                      # sysfs: words of 64 bits, the highest first
        value = sum(1 << c for c in codes)
        return ' '.join('%x' % (value >> (64 * i) & (1 << 64) - 1) for i in range(value.bit_length() // 64, -1, -1))
    root = _sysfs(tmp_path, [
        ('event28', 'Microsoft X-Box 360 pad', word([ecodes.FF_RUMBLE, ecodes.FF_PERIODIC])),
        ('event5', 'Logitech G29', word([ecodes.FF_RUMBLE, ecodes.FF_CONSTANT, ecodes.FF_SPRING])),
        ('event2', 'Mouse', '0')])
    assert sp.pad_candidates(root=root) == [('/dev/input/event28', 'Microsoft X-Box 360 pad')]
    assert sp._ff_codes('107030000 0') >= {ecodes.FF_RUMBLE}


def test_pad_choice_skips_wheels_and_honours_a_name():
    wheel = FakeDev('/dev/input/event5', 'Logitech G29', (ecodes.FF_CONSTANT, ecodes.FF_SPRING, ecodes.FF_RUMBLE))
    pad = FakeDev('/dev/input/event28', 'Microsoft X-Box 360 pad', (ecodes.FF_RUMBLE, ecodes.FF_PERIODIC))
    pad2 = FakeDev('/dev/input/event30', 'Other pad', (ecodes.FF_RUMBLE,))
    mouse = FakeDev('/dev/input/event2', 'Mouse', ())
    found = sp.pad_candidates([wheel, pad, pad2, mouse])
    assert [p for p, _ in found] == ['/dev/input/event28', '/dev/input/event30']
    assert sp.pick_pad(found) == '/dev/input/event28'
    assert sp.pick_pad(found, 'Other pad') == '/dev/input/event30'
    assert sp.pick_pad(found, 'Gone pad') is None
    assert sp.pick_pad([]) is None


def test_pad_output_writes_only_on_change_and_stops_cleanly():
    dev = FakeDev('/dev/input/event28', 'pad', (ecodes.FF_RUMBLE,))
    out = sp.PadOutput(dev.path, opener=lambda path: dev)
    assert out.set(0.5, 0.25, now=100.0)
    assert not out.set(0.5, 0.25, now=100.5)                       # unchanged: nothing sent
    assert out.set(0.6, 0.25, now=100.6)
    assert (ecodes.EV_FF, 3, 1) in dev.writes
    assert dev.uploads[0][1:] == (round(0.5 * 0xFFFF), round(0.25 * 0xFFFF))
    assert dev.uploads[1][0] == 3                                   # the same effect updated in place
    assert out.set(0.6, 0.25, now=100.6 + sp.KEEPALIVE + 1)         # about to run out: sent again
    out.close()
    assert dev.erased == [3] and dev.closed and dev.writes[-1] == (ecodes.EV_FF, 3, 0)


def test_child_loop_plays_samples_and_stops_at_eof(monkeypatch):
    dev = FakeDev('/dev/input/event28', 'pad', (ecodes.FF_RUMBLE,))
    monkeypatch.setattr(sp, 'pad_candidates', lambda devices=None, root=None: [(dev.path, dev.name)])
    monkeypatch.setattr(sp, '_prctl', lambda *a: None)
    parent, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    s = frame(rpm=900.0, throttle=0.0, idle_rpm=900.0, max_rpm=7000.0)

    def feed():
        parent.send(pickle.dumps(('cfg', True, None, 100, 100)))
        end = time.monotonic() + 0.4
        while time.monotonic() < end:
            parent.send(pickle.dumps(('s', ss.frame_of(s))))
            time.sleep(0.01)
        parent.close()
    import threading
    t = threading.Thread(target=feed)
    t.start()
    import signal as _signal
    monkeypatch.setattr(_signal, 'signal', lambda *a: None)
    sp._child_main(child, 0, opener=lambda path: dev)
    t.join()
    assert dev.uploads and any(w > 0 or s_ > 0 for _id, s_, w in dev.uploads)
    assert dev.erased == [3] and dev.closed


def test_offer_never_blocks_and_is_silent_when_off():
    shaker = sp.ShakerProcess()
    t0 = time.monotonic()
    for _ in range(1000):
        shaker.offer(0.0, frame(rpm=3000.0))                          # off, no child: returns at once
    assert time.monotonic() - t0 < 0.5
    a, b = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    a.setblocking(False)
    shaker._sock = a
    shaker._cfg = (True, None, 100, 100)
    t0 = time.monotonic()
    for _ in range(20000):                                            # nobody reads: the buffer fills, offers are dropped
        shaker.offer(0.0, frame(rpm=3000.0))
    assert time.monotonic() - t0 < 5.0
    assert shaker.dropped > 0
    a.close()
    b.close()


def test_a_real_child_starts_with_the_pad_off_and_ends_with_the_gui_side():
    # enabled False: the child never looks for a pad (no device is touched); only its lifecycle is checked
    shaker = sp.ShakerProcess()
    shaker._spawn()
    proc = shaker._proc
    time.sleep(0.5)
    assert proc.poll() is None
    shaker._cfg = (True, None, 100, 100)
    shaker.offer(0.0, frame(rpm=3000.0))                              # it takes the sample without a pad (cfg still off there)
    shaker._cfg = (False, None, 100, 100)
    shaker.stop()
    assert proc.poll() is not None and proc.returncode in (0, -15)


def test_acr_wheelspin_follows_the_games_own_slip_ratio_not_the_radius_guess():
    synth = ss.Synth()
    # the game says the rears slip 0.3 raw (2 peaks): spin, whatever the wheel speeds say
    s = frame(rpm=6000.0, throttle=1.0, speed=20.0, wheel_rot=(60.0,) * 4, tyre_slip_ratio=(0.0, 0.0, 0.3, 0.3))
    synth.update(s)
    assert synth.traction['spin'] == pytest.approx(2.0)
    s.tyre_slip_ratio = (0.0, 0.0, 0.02, 0.02)                 # grip: nothing, though wheel_rot x 0.33 is far over the speed
    synth.update(s)
    assert synth.target['spin'] == 0.0
    s.throttle, s.brake, s.tyre_slip_ratio = 0.0, 1.0, (-0.4, -0.4, -0.1, -0.1)
    synth.update(s)
    assert synth.target['lock'] > 0.3


def test_forza_slip_sign_spin_positive_lock_negative():
    synth = ss.Synth()
    s = frame(rpm=6000.0, throttle=1.0, speed=8.0, slip_kind='normalised', slip_ratio=(0.1, 0.1, 6.0, 6.0))
    synth.update(s)
    assert synth.target['spin'] > 0.5 and synth.target['lock'] == 0.0
    s.throttle, s.brake, s.speed, s.slip_ratio = 0.0, 1.0, 30.0, (-2.0, -2.0, -1.5, -1.5)
    synth.update(s)
    assert synth.target['lock'] > 0.3 and synth.target['spin'] == 0.0


def test_rbr_lock_needs_the_brake_and_a_straight_line():
    synth = ss.Synth()
    s = frame(rpm=3000.0, throttle=0.0, brake=1.0, speed=30.0, wheels_speed=10.0, yaw_rate=0.05)
    synth.update(s)
    assert synth.target['lock'] > 0.3
    s.yaw_rate = 0.8                                           # a gravel slide: the body is turning
    synth.update(s)
    assert synth.target['lock'] == 0.0
    s.yaw_rate, s.brake = 0.0, 0.0                             # no brake: the wheels are slower for another reason
    synth.update(s)
    assert synth.target['lock'] == 0.0


def test_rbr_limiter_is_learnt_from_repeated_cuts_not_each_new_top():
    synth = ss.Synth()
    gear = 3

    def climb(top):
        for r in range(4000, int(top), 50):
            synth.update(frame(rpm=float(r), throttle=1.0, gear=gear, car='rbr/1'))
            synth.render(5)
        synth.update(frame(rpm=top * 0.96, throttle=1.0, gear=gear, car='rbr/1'))
        synth.render(5)
    for top in (6000.0, 6500.0, 7000.0):                       # each a new highest rpm: no limiter
        climb(top)
        assert not synth.limiter
    for _ in range(3):                                         # the same rpm cut three times
        climb(8000.0)
    synth.update(frame(rpm=7990.0, throttle=1.0, gear=gear, car='rbr/1'))
    assert synth.limiter
    synth.update(frame(rpm=5000.0, throttle=1.0, gear=gear, car='rbr/1'))
    assert not synth.limiter


def test_a_new_car_forgets_what_the_last_one_taught():
    synth = ss.Synth()
    synth.update(frame(rpm=9000.0, throttle=0.5, car='a'))
    synth._torque_max = 400.0
    assert synth._rpm_max == 9000.0
    synth.update(frame(rpm=2000.0, throttle=0.5, car='b'))
    assert synth._rpm_max == 2000.0 and synth._torque_max == 0.0 and synth._limit is None


def test_shaker_settings_need_no_wheel_and_survive_a_restart(tmp_path):
    from oversteer.model import Model
    store = str(tmp_path / 'seat_shaker.ini')
    old = Model.shaker_store, Model.shaker_global
    try:
        Model.load_shaker_store(store)
        model = Model.__new__(Model)
        model.data, model.ui = {}, None                        # no wheel, no profile
        model.set_seat_shaker(True)
        model.set_seat_shaker_engine(40)
        model.set_seat_shaker_device('Pad')
        Model.load_shaker_store(store)                         # a new start
        other = Model.__new__(Model)
        other.data, other.ui = {'seat_shaker': None}, None     # a profile that does not carry the keys
        assert other.get_seat_shaker() is True and other.get_seat_shaker_engine() == 40
        assert other.get_seat_shaker_traction() == 100 and other.get_seat_shaker_device() == 'Pad'
        other.data['seat_shaker'] = False                      # a profile that does: it wins
        assert other.get_seat_shaker() is False
    finally:
        Model.shaker_store, Model.shaker_global = old


def test_a_profile_load_and_a_start_with_no_wheel_apply_the_shaker(tmp_path):
    from unittest import mock
    from oversteer.gui import Gui
    (tmp_path / 'p.ini').write_text('[DEFAULT]\nseat_shaker = 1\n')
    gui = mock.MagicMock()
    gui.app.profile_path = str(tmp_path)
    Gui.load_profile(gui, 'p')
    gui.apply_seat_shaker.assert_called()
    gui = mock.MagicMock()
    gui.calibration = None
    gui.device_manager.get_device.return_value = None
    gui.device = None
    Gui.change_device(gui, 'none')
    gui.apply_seat_shaker.assert_called()


def test_toggling_the_switch_clears_a_failed_state():
    shaker = sp.ShakerProcess()
    shaker._failures, shaker.status = 9, 'failed'
    shaker.set_config(True)
    assert shaker._failures == 0 and shaker.status == 'on'
