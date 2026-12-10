"""Settings a calibration determines are shown as Auto (round 2): the 1:1 point row, soft clip, friction, damping, gear guard."""
import types

import pytest

from oversteer import wheel_ids as wid
from oversteer import wheel_torque
from oversteer.gui import Gui
from oversteer.model import Model

# The G29's stored curve (2026-11-05): the slope falls from about 1.0 to 0.85 to 0.60 between 0.8 and 1.0
KNOTS = [0.0, 0.06, 0.10, 0.25, 0.40, 0.60, 0.80, 0.90, 1.0]
CURVE = [0.0, 0.0006, 0.0444, 0.2453, 0.5504, 0.6696, 0.8546, 0.9396, 1.0]
RESULT = {'knots': KNOTS, 'curve': CURVE}


def _gui(tmp_path, mapping='real', override=0, result=None, use=True):
    model = types.SimpleNamespace(get_countersteer_mapping=lambda: mapping, get_countersteer_limit=lambda: override)
    entry = {'result': result, 'use': use} if result is not None else None
    gui = types.SimpleNamespace(model=model, device=types.SimpleNamespace(usb_id=wid.LG_G29),
                                _wheel_peak_path=lambda: str(tmp_path / 'peak.json'), _wheel_entry=lambda: entry)
    return gui


def test_the_one_to_one_row_shows_the_computed_point_in_real_mode(tmp_path):
    limit = wheel_torque.limit_from_result(dict(RESULT, correction=True))
    mapping, text = Gui.countersteer_one_to_one(_gui(tmp_path, result=RESULT))
    share = wheel_torque.REAL_KNEE * limit
    assert mapping == 'real'
    assert text == "Auto: {:.0f} % ({:.2f} Nm), from the wheel calibration".format(100 * share, share * 3.08)


def test_the_one_to_one_row_follows_an_override_and_the_default(tmp_path):
    _m, text = Gui.countersteer_one_to_one(_gui(tmp_path, override=80, result=RESULT))
    assert text == "66 % (2.02 Nm), from your usable limit override"
    _m, text = Gui.countersteer_one_to_one(_gui(tmp_path))
    assert text.startswith("Auto: 75 % (2.32 Nm)") and "not calibrated" in text


def test_the_knee_slider_modes_have_no_computed_text(tmp_path):
    assert Gui.countersteer_one_to_one(_gui(tmp_path, mapping='knee')) == ('knee', '')


def test_a_model_with_no_profile_loaded_maps_real(tmp_path):
    model = Model.__new__(Model)
    model.data = {}
    assert model.get_countersteer_mapping() == 'real'


# --- soft clip and friction compensation: Auto from the stored result ---

from oversteer import wheel_calibration as wcal
from oversteer import wheel_calib as wc

G29 = {'knots': KNOTS, 'curve': CURVE, 'friction': 0.0644, 'breakaway': 0.137, 'deadband': 2600,
       'breakaway_by_angle': [[0, 1, 0.137], [10, -1, 0.116], [20, 1, 0.14], [30, -1, 0.12]]}


def test_the_auto_soft_clip_is_the_knee_of_the_saturating_curve_in_the_domain_the_driver_clips_in():
    command = wheel_torque.soft_clip_from_result(G29, linearised=False)
    linear = wheel_torque.soft_clip_from_result(G29)
    at = wheel_torque._saturation(G29)[2]
    assert command == round(at * 100) and 85 <= command <= 95          # the correction off: the command itself
    # the driver clips the request before the LUT: with the correction on the knee is the torque the curve has at `at`, as limit_from_result reads it
    assert linear == round(100 * wheel_torque._interp(at, KNOTS, CURVE) / CURVE[-1]) and linear != command
    assert wheel_torque.limit_from_result(G29) == pytest.approx(wheel_torque.usable_limit(linear / 100.0), abs=0.006)     # same domain (the limit is also clamped)
    flat = {'knots': [0.0, 0.2, 0.4, 0.6, 0.8, 1.0], 'curve': [0.0, 0.2, 0.4, 0.6, 0.8, 1.0]}
    assert wheel_torque.soft_clip_from_result(flat) == 0            # no saturation: off
    assert wheel_torque.soft_clip_from_result({}) == 0 and wheel_torque.soft_clip_from_result(None) == 0


def test_entries_store_auto_as_none_and_an_old_entry_with_the_old_defaults_reads_auto():
    entry = wcal.new_entry(G29, {'soft_clip': 0, 'friction_comp': 0})          # stored before Auto: the old defaults
    assert entry['soft_clip'] is None and entry['friction_comp'] is None and entry['auto_schema'] == wcal.AUTO_SCHEMA
    hand = wcal.new_entry(G29, {'soft_clip': 80, 'friction_comp': 20, 'auto_schema': 1})
    assert hand['soft_clip'] == 80 and hand['friction_comp'] == 20
    zero = wcal.new_entry(G29, {'soft_clip': 0, 'friction_comp': 0, 'auto_schema': 1})        # a 0 the user set after Auto stays
    assert zero['soft_clip'] == 0 and zero['friction_comp'] == 0
    assert wcal.effective_soft_clip({'result': G29, 'soft_clip': 0})[1] is True
    assert wcal.effective_soft_clip({'result': G29, 'soft_clip': 0, 'auto_schema': 1}) == (0, False)
    assert wcal.effective_friction_percent({'friction_comp': 0}) == (wcal.AUTO_FRICTION_PERCENT, True)
    assert wcal.effective_friction_percent({'friction_comp': 20, 'auto_schema': 1}) == (20, False)


def test_the_correction_writes_the_auto_soft_clip():
    lut, db = wc.build_lut(KNOTS, __import__('numpy').asarray(CURVE), 0.08)
    result = dict(G29, lut=lut, deadband=db)
    values = wcal.correction_values({'version': wcal.ENTRY_VERSION, 'result': result, 'use': True})
    assert values['ffb_soft_clip'] == str(wheel_torque.soft_clip_from_result(result, True))
    off = wcal.correction_values({'version': wcal.ENTRY_VERSION, 'result': result, 'use': False})
    assert off['ffb_soft_clip'] == str(wheel_torque.soft_clip_from_result(result, False))      # the correction off: the command domain
    manual = wcal.correction_values({'version': wcal.ENTRY_VERSION, 'result': result, 'use': True, 'soft_clip': 70, 'auto_schema': 1})
    assert manual['ffb_soft_clip'] == '70'


def test_auto_friction_is_half_the_live_friction_within_80_percent_of_the_lowest_breakaway_and_it_is_applied():
    import numpy as np
    lut, db = wc.build_lut(KNOTS, np.asarray(CURVE), 0.08)
    result = dict(G29, lut=lut, deadband=db)
    entry = {'result': result, 'version': wcal.ENTRY_VERSION, 'use': True}
    assert wcal.lowest_breakaway(result) == pytest.approx(0.12) and wcal.lowest_breakaway({'breakaway': 0.137}) == 0.137
    assert wcal.effective_friction_percent(entry) == (50, True)
    applied = wcal.correction_values(entry)['ffb_lut']
    assert applied == ' '.join(map(str, wcal.compensated_lut(result, 50))) != ' '.join(map(str, lut))     # Auto changes the LUT written
    live = wcal.correction_values(entry, 0.02)['ffb_lut']
    assert live != applied                                                     # the live figure replaces the stored one
    assert wcal.auto_friction_amount(entry) == pytest.approx(0.5 * 0.0644)
    assert wcal.auto_friction_amount(entry, 0.02) == pytest.approx(0.01)
    assert wcal.auto_friction_amount(entry, 0.9) == pytest.approx(0.8 * wcal._stick_share(result))   # held to 0.8 of the torque at the lowest breakaway
    assert wcal.auto_friction_amount({}) is None
    assert wcal.compensated_lut(result, 50, 0.9) == wcal.compensated_lut(result, 50, 1.0) != wcal.compensated_lut(result, 50, 0.02) != list(lut)
    assert wcal.correction_values(dict(entry, friction_comp=0, auto_schema=1))['ffb_lut'] == ' '.join(map(str, lut))     # a hand-set 0: nothing lifted


def test_the_live_friction_reapplies_in_auto():
    gui = types.SimpleNamespace(live_friction=None, _live_applied=0.05, calibration=None, _wheel_held=lambda: None, LIVE_FRICTION_STEP=0.15,
                                _wheel_entry=lambda: {'result': G29, 'friction_comp': None})
    calls = []
    gui.apply_wheel_correction = lambda: calls.append(1)
    Gui._note_live_friction(gui, 0.08)
    assert calls == [1] and gui.live_friction == 0.08


def test_changing_the_correction_or_dither_keeps_a_legacy_auto_soft_clip_and_friction(tmp_path):
    path = tmp_path / 'store.json'
    entry = {'version': wcal.ENTRY_VERSION, 'result': G29, 'use': True, 'dither': False, 'soft_clip': 0, 'friction_comp': 0}      # stored before Auto
    wcal.save_store(str(path), {'k': entry})
    gui = types.SimpleNamespace(device=object(), _wheel_store=lambda: str(path), apply_wheel_correction=lambda: None,
                                refresh_wheel_correction=lambda: None)
    import oversteer.gui as gui_mod
    orig = gui_mod.wcal.wheel_key
    gui_mod.wcal.wheel_key = lambda device: 'k'
    try:
        Gui._change_wheel_entry(gui, use=False)
    finally:
        gui_mod.wcal.wheel_key = orig
    stored = wcal.load_store(str(path))['k']
    assert stored['soft_clip'] is None and stored['friction_comp'] is None and stored['auto_schema'] == wcal.AUTO_SCHEMA and stored['use'] is False
    assert wcal.effective_soft_clip(stored)[1] and wcal.effective_friction_percent(stored)[1]


# --- column damping: Auto from the wheel's measured own damping ---

from oversteer import ffb_dynamics
from oversteer import ffb_engine as fe


G29_DAMPING = {'damping': 0.000925}          # FS per deg/s: 0.163 Nm s/rad at the rim on the 3.08 Nm wheel


def test_the_own_damping_in_nm_s_per_rad_and_the_added_share():
    assert ffb_dynamics.own_damping_nms_rad(G29_DAMPING, 3.08) == pytest.approx(0.1632, abs=1e-3)
    assert ffb_dynamics.own_damping_nms_rad({}, 3.08) is None
    # the G29's own damping already equals a real column's at rho 1: nothing to add; at rho 0.8 (0.109 Nm s/rad wanted) neither
    assert ffb_dynamics.auto_column_pct(G29_DAMPING, 1.0, 3.08) == pytest.approx(4.0, abs=1.0)
    assert ffb_dynamics.auto_column_pct(G29_DAMPING, 0.8, 3.08) == 0.0
    # a lighter wheel (half the damping) gets the rest: 0.17 - 0.082 at rho 1
    half = {'damping': 0.0004625}
    assert ffb_dynamics.auto_column_pct(half, 1.0, 3.08) == pytest.approx(100 * (0.17 - 0.0816) / 0.17, abs=0.5)
    assert ffb_dynamics.auto_column_pct(None, 1.0, default=15) == 15


def test_the_engine_plays_the_auto_column_damping_and_a_number_overrides_it():
    engine = fe.FfbEngine()
    engine.set_wheel_result(dict(G29_DAMPING, damping=0.0004625))
    engine.set_column_damping(None)
    engine._requests(0.0)
    rho = engine.model.rho()
    want = ffb_dynamics.auto_column_pct(dict(G29_DAMPING, damping=0.0004625), rho, engine.model.wheel_peak)
    assert engine.model.damping_pct == pytest.approx(want) and engine.hand_force()['damping_auto'] is True
    engine.set_column_damping(30)
    engine._requests(0.0)
    assert engine.model.damping_pct == 30 and engine.hand_force()['damping_auto'] is False
    engine.set_column_damping(None)
    engine.set_wheel_result(None)
    engine._requests(0.0)
    assert engine.model.damping_pct == fe.OVERALL_COLUMN_DAMPING          # not calibrated: the old default


def _load(tmp_path, text):
    from tests.fake_wheel import FakeDevice
    from oversteer.model import Model
    profile = tmp_path / 'p.ini'
    profile.write_text(text)
    model = Model(FakeDevice(ext_force_support=True))
    model.load(str(profile), force=True)
    return model


def test_the_column_damping_migrates_to_auto_only_from_the_old_default(tmp_path):
    model = _load(tmp_path, '[DEFAULT]\ncountersteer_ffb = 1\ncountersteer_schema = 2\ncountersteer_column_added = 15\n')
    assert model.get_countersteer_column_auto() is True and model.data['countersteer_schema'] == 3
    model = _load(tmp_path, '[DEFAULT]\ncountersteer_ffb = 1\ncountersteer_schema = 2\ncountersteer_column_added = 40\n')
    assert model.get_countersteer_column_auto() is False and model.get_countersteer_column_added() == 40
    model = _load(tmp_path, '[DEFAULT]\ncountersteer_ffb = 1\n')             # no schema marker, no value: both migrations
    assert model.get_countersteer_column_auto() is True and model.get_countersteer_mapping() == 'real'
    model = _load(tmp_path, '[DEFAULT]\ncountersteer_ffb = 1\ncountersteer_schema = 3\ncountersteer_column_added = 15\ncountersteer_column_auto = 0\n')
    assert model.get_countersteer_column_auto() is False                    # chosen by hand after the migration: stays


# --- the backlash sweep ---

from oversteer import ffb_gear
from oversteer.wheel_calibration import Calibration
from tests.wheel_sim import SimWheel


def test_the_guard_values_follow_the_measured_backlash():
    assert ffb_gear.from_backlash(8.0) == (10, 0.04)                         # the defaults' crossing
    assert ffb_gear.from_backlash(0.5)[1] == ffb_gear.BAND_RANGE[0] and ffb_gear.from_backlash(40)[1] == ffb_gear.BAND_RANGE[1]
    assert ffb_gear.GEAR_FLIP_RANGE[0] <= ffb_gear.from_backlash(1.0)[0] <= ffb_gear.GEAR_FLIP_RANGE[1]
    assert ffb_gear.text(61) == ffb_gear.text(61, False, 10, 0.04)
    assert ffb_gear.text(61, False, 10, 0.08) != ffb_gear.text(61)


def test_backlash_fields_say_gear_only_for_a_late_reversal_and_never_belt_for_a_table_gear_wheel():
    same = [0.012, 0.0121, 0.0119, 0.012, 0.0122, 0.0118]
    late = [s + 0.008 for s in same]
    out = wcal.backlash_fields(same, late)
    assert out['pathway'] == 'gear' and out['backlash']['delay_ms'] == pytest.approx(8.0, abs=0.1)
    assert (out['gear_flip'], out['gear_band']) == (10, 0.04)
    even = [s + 0.0005 for s in same]
    assert wcal.backlash_fields(same, even, 'gear')['pathway'] == 'gear'                # a G29 never reads as a belt...
    assert 'gear_flip' not in wcal.backlash_fields(same, even, 'gear')                  # ...and keeps the default band and flip
    assert wcal.backlash_fields(same, even)['pathway'] == 'belt'                        # an unknown wheel: strong evidence (under 1 ms, 6 pairs)
    assert 'pathway' not in wcal.backlash_fields(same[:4], even[:4])                    # too few pairs for that
    assert 'pathway' not in wcal.backlash_fields(same, [s + 0.0015 for s in same])      # 1.5 ms: no proof either way
    noisy = wcal.backlash_fields([0.010, 0.016, 0.011, 0.018, 0.012, 0.015], [0.014, 0.020, 0.015, 0.022, 0.016, 0.019])
    assert 'pathway' not in noisy
    assert wcal.backlash_fields([0.01], [0.02]) == {}


@pytest.fixture(scope='module')
def lashed():
    sim = SimWheel(lash_s=0.008)
    cal = Calibration(sim)
    return sim, cal, cal.run()


@pytest.fixture(scope='module')
def free():
    sim = SimWheel()
    cal = Calibration(sim)
    return sim, cal, cal.run()


def test_a_sim_wheel_with_backlash_is_a_gear_drive_with_guard_values(lashed):
    sim, cal, result = lashed
    assert result['pathway'] == 'gear' and result['backlash']['delay_ms'] > 3.0
    assert 3 <= result['gear_flip'] <= 30 and 0.02 <= result['gear_band'] <= 0.12
    assert sim.impure_ticks == 0 and sim.max_abs_theta < cal.lock - Calibration.HARD_MARGIN_DEG
    assert all(b - a <= Calibration.PULSE_MAX_S + 0.0045 for a, b in sim.high_runs)      # the sweep plays nothing above the run's own limits


def test_a_sim_wheel_without_backlash_gets_no_guard_values(free):
    _sim, _cal, result = free
    assert 'gear_flip' not in result and 'gear_band' not in result and abs(result['backlash']['delay_ms']) < 2.0
    assert result['pathway'] in ('belt', 'gear')                          # belt only on strong evidence, else the fit's pathway stands


def test_a_g29_with_slow_jittery_reports_is_never_a_belt():
    from oversteer import wheel_ids as wid
    for lash in (0.0, 0.008):
        sim = SimWheel(lash_s=lash, report=0.002, read_batch=0.004, read_delay=0.003, tick=0.003)       # 2 ms reports, batched, a coarse and uneven tick
        cal = Calibration(sim, usb_id=wid.LG_G29)
        result = cal.run()
        assert result['pathway'] == 'gear', result.get('backlash')


def test_the_sweep_does_not_change_the_latency_the_pushes_measure(free, lashed):
    assert lashed[2]['latency_ms'] == pytest.approx(free[2]['latency_ms'], abs=1.5)


def test_a_hand_in_the_sweep_stops_the_run():
    from oversteer.wheel_calibration import Aborted
    sim = SimWheel(lash_s=0.008)
    cal = Calibration(sim)
    phase = {}
    original = cal._enter
    def enter(name):
        original(name)
        if name == 'backlash' and 'at' not in phase:
            phase['at'] = True
            sim.grab(0.4)
    cal._enter = enter
    with pytest.raises(Aborted):
        cal.run()
    assert sim.last('ext_force') == '0'


def _engine_with(result, flip):
    engine = fe.FfbEngine()
    engine.set_wheel_result(result)
    engine.set_gear_guard(True, 61, 'gear', flip)
    engine._requests(0.0)
    return engine


def test_the_engine_plays_the_calibrations_flip_and_band_in_auto_and_the_profiles_flip_otherwise():
    result = {'pathway': 'gear', 'gear_flip': 14, 'gear_band': 0.06}
    assert _engine_with(result, None).gear_values() == (14, 0.06)
    assert _engine_with(result, 7).gear_values() == (7, 0.06)              # a manual flip keeps the measured band
    assert _engine_with(None, None).gear_values() == (ffb_gear.OVERALL_GEAR_FLIP, ffb_gear.BAND)
    assert _engine_with({'gear_flip': 99, 'gear_band': 9}, None).gear_values() == (30, ffb_gear.BAND_RANGE[1])


def test_the_flip_migrates_to_auto_only_from_the_old_defaults(tmp_path):
    for flip, auto in ((10, True), (15, True), (12, False)):
        model = _load(tmp_path, '[DEFAULT]\ncountersteer_ffb = 1\ncountersteer_schema = 2\ncountersteer_gear_flip = %d\n' % flip)
        assert model.get_countersteer_gear_flip_auto() is auto
        if not auto:
            assert model.get_countersteer_gear_flip() == 12


# --- the car's steering wheel per class ---

def test_the_car_wheel_in_auto_follows_the_power_class_and_a_number_wins(tmp_path):
    from oversteer import ffb_carprops
    engine = fe.FfbEngine()
    try:
        for spec, mm in (('rally', 350.0), ('street', 370.0), ('off', 370.0)):
            ffb_carprops.set_power_class(spec)
            engine.set_car_wheel_mm(None)
            engine._requests(0.0)
            assert engine.model.car_wheel_mm == engine.rbr_rack.car_wheel_mm == mm
            assert engine.forza_rack.car_wheel_mm == fe.FORZA_CAR_WHEEL_MM
        engine.set_car_wheel_mm(333)
        engine._requests(0.0)
        assert engine.model.car_wheel_mm == engine.forza_rack.car_wheel_mm == 333
    finally:
        ffb_carprops.set_power_class(ffb_carprops.DEFAULT_POWER_CLASS)
    assert wheel_torque.car_wheel_for_class('rally') == 350.0 and wheel_torque.car_wheel_for_class('street') == wheel_torque.ROAD_WHEEL_MM


def test_the_car_wheel_migrates_to_auto_only_from_the_old_default(tmp_path):
    assert _load(tmp_path, '[DEFAULT]\ncountersteer_ffb = 1\ncountersteer_schema = 2\ncountersteer_car_wheel_mm = 350\n').get_countersteer_car_wheel_auto()
    hand = _load(tmp_path, '[DEFAULT]\ncountersteer_ffb = 1\ncountersteer_schema = 2\ncountersteer_car_wheel_mm = 330\n')
    assert not hand.get_countersteer_car_wheel_auto() and hand.get_countersteer_car_wheel_mm() == 330


# --- match the car's rotation ---

from oversteer import range_match


def test_the_estimate_is_twice_the_lock_times_the_assumed_ratio_and_clamps():
    assert range_match.estimate_deg(0.7, 13.0) == pytest.approx(2 * 40.107 * 13, rel=1e-3)
    assert range_match.estimate_deg(None, 13.0) is None and range_match.estimate_deg(0.0, 13) is None
    assert range_match.clamp(2000, 900) == 900 and range_match.clamp(50, 900) == range_match.RANGE_MIN and range_match.clamp(540.4, 900) == 540


def test_the_range_may_change_only_stopped_and_near_the_centre():
    assert range_match.may_apply(0.0, 32768, 900) and range_match.may_apply(0.5, 32768 + 500, 900)       # 500/32768 x 450 = 6.9 deg
    assert not range_match.may_apply(1.0, 32768, 900) and not range_match.may_apply(8.0, 32768, 900)
    assert not range_match.may_apply(0.0, 32768 + 800, 900)                                              # 11 degrees
    assert not range_match.may_apply(None, 32768, 900) and not range_match.may_apply(0.0, None, 900)


def test_the_engine_estimates_the_rotation_for_acr_and_forza_only_once_a_lock_is_known():
    engine = fe.FfbEngine()
    assert engine.rotation_estimate() is None
    engine._verdict = engine._verdict._replace(game='acr')
    engine.model.lock, engine.model.lock_known = 0.55, False
    assert engine.rotation_estimate() is None                          # (not known)
    engine.model.lock_known = True
    from oversteer import ffb_carprops
    assert engine.rotation_estimate() == pytest.approx(range_match.estimate_deg(0.55, ffb_carprops.STEER_RATIO))
    assert engine.hand_force()['rotation_deg'] == engine.rotation_estimate()
    engine._verdict = engine._verdict._replace(game='forza-fh')
    engine.forza_rack.lock, engine.forza_rack.lock_known = 0.7, True
    assert engine.rotation_estimate() == pytest.approx(range_match.estimate_deg(0.7, engine.forza_rack.ratio))
    engine._verdict = engine._verdict._replace(game='rbr')
    assert engine.rotation_estimate() is None


def _range_gui(estimate, current=900, on=True, game='acr', speed=0.0, axis=32768, car='c1'):
    writes = []
    device = types.SimpleNamespace(get_max_range=lambda: 900, get_range=lambda: writes[-1] if writes else current,
                                   set_range=lambda v: writes.append(v) or True)
    state = {'car': car, 'speed': speed, 'on': on}
    gui = types.SimpleNamespace(device=device, model=types.SimpleNamespace(get_range_match_estimated=lambda: state['on'], get_range=lambda: 900),
                                ffb_engine=types.SimpleNamespace(hand_force=lambda: {'game': game, 'rotation_deg': estimate, 'car': state['car']}),
                                telemetry=types.SimpleNamespace(live=types.SimpleNamespace(speed=state['speed'])),
                                last_wheel_axis_value=axis, _range_est=None, _range_car=None)
    gui.state = state
    return gui, writes


def test_the_estimated_range_is_written_once_per_car_stopped_and_centred_and_comes_back_when_off():
    for kwargs in ({'on': False}, {'game': 'rbr'}, {'estimate': None}):                    # nothing to do
        g, w = _range_gui(**{'estimate': 700, **kwargs})
        Gui.update_range_match(g)
        assert w == []
    for kwargs in ({'speed': 5.0}, {'axis': 32768 + 2000}):                                # moving, or the wheel turned: deferred
        g, w = _range_gui(700, **kwargs)
        Gui.update_range_match(g)
        assert w == [] and g._range_car is None
    g, w = _range_gui(700)
    Gui.update_range_match(g)
    assert w == [700] and g._range_car == 'c1'
    Gui.update_range_match(g)
    assert w == [700]                                                                      # once per car, never a stream of writes
    g.state['car'] = 'c2'
    g.telemetry.live.speed = 3.0                                                           # a new car, but driving: waits
    Gui.update_range_match(g)
    assert w == [700]
    g.telemetry.live.speed = 0.0
    Gui.update_range_match(g)
    assert w == [700] and g._range_car == 'c2'                                             # (the same estimate: already there)
    g.state['on'] = False
    Gui.update_range_match(g)
    assert w == [700, 900] and g._range_est is None                                        # the profile's range is back
    Gui.update_range_match(g)
    assert w == [700, 900]


def test_the_migration_survives_a_save_and_reload(tmp_path):
    from tests.fake_wheel import FakeDevice
    from oversteer.model import Model
    old = tmp_path / 'old.ini'
    old.write_text('[DEFAULT]\ncountersteer_ffb = 1\ncountersteer_column_added = 15\ncountersteer_gear_flip = 12\ncountersteer_car_wheel_mm = 350\n')
    model = Model(FakeDevice(ext_force_support=True))
    model.load(str(old), force=True)
    model.set_countersteer_column_auto(False)                              # the user picks a hand value after the migration
    saved = tmp_path / 'saved.ini'
    model.save(str(saved))
    again = Model(FakeDevice(ext_force_support=True))
    again.load(str(saved), force=True)
    assert again.data['countersteer_schema'] == 3
    assert again.get_countersteer_column_auto() is False and again.get_countersteer_column_added() == 15       # stays: not migrated twice
    assert again.get_countersteer_gear_flip_auto() is False and again.get_countersteer_gear_flip() == 12
    assert again.get_countersteer_car_wheel_auto() is True
