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


def test_the_auto_soft_clip_is_the_knee_of_the_saturating_curve():
    assert wheel_torque.soft_clip_from_result(G29) == 87 or wheel_torque.soft_clip_from_result(G29) in range(85, 96)
    flat = {'knots': [0.0, 0.2, 0.4, 0.6, 0.8, 1.0], 'curve': [0.0, 0.2, 0.4, 0.6, 0.8, 1.0]}
    assert wheel_torque.soft_clip_from_result(flat) == 0            # no saturation: off
    assert wheel_torque.soft_clip_from_result({}) == 0 and wheel_torque.soft_clip_from_result(None) == 0


def test_the_soft_clip_knee_is_where_the_usable_limit_reads_its_knee():
    at = wheel_torque._saturation(G29)[2]
    assert wheel_torque.soft_clip_from_result(G29) == round(at * 100)
    assert 0.85 < at < 1.0 and wheel_torque.limit_from_result(G29) == pytest.approx(
        wheel_torque.usable_limit(wheel_torque._interp(at, KNOTS, CURVE)))


def test_entries_store_auto_as_none_and_an_old_entry_with_the_old_defaults_reads_auto():
    entry = wcal.new_entry(G29, {'soft_clip': 0, 'friction_comp': 0})          # stored before Auto: the old defaults
    assert entry['soft_clip'] is None and entry['friction_comp'] is None and entry['auto_schema'] == wcal.AUTO_SCHEMA
    hand = wcal.new_entry(G29, {'soft_clip': 80, 'friction_comp': 20, 'auto_schema': 1})
    assert hand['soft_clip'] == 80 and hand['friction_comp'] == 20
    zero = wcal.new_entry(G29, {'soft_clip': 0, 'friction_comp': 0, 'auto_schema': 1})        # a 0 the user set after Auto stays
    assert zero['soft_clip'] == 0 and zero['friction_comp'] == 0
    assert wcal.effective_soft_clip({'result': G29, 'soft_clip': 0})[1] is True
    assert wcal.effective_soft_clip({'result': G29, 'soft_clip': 0, 'auto_schema': 1}) == (0, False)
    assert wcal.effective_friction_percent({'friction_comp': 0}) == (50, True)
    assert wcal.effective_friction_percent({'friction_comp': 20, 'auto_schema': 1}) == (20, False)


def test_the_correction_writes_the_auto_soft_clip():
    lut, db = wc.build_lut(KNOTS, __import__('numpy').asarray(CURVE), 0.08)
    result = dict(G29, lut=lut, deadband=db)
    values = wcal.correction_values({'version': wcal.ENTRY_VERSION, 'result': result, 'use': True})
    assert values['ffb_soft_clip'] == str(wheel_torque.soft_clip_from_result(result))
    manual = wcal.correction_values({'version': wcal.ENTRY_VERSION, 'result': result, 'use': True, 'soft_clip': 70, 'auto_schema': 1})
    assert manual['ffb_soft_clip'] == '70'


def test_auto_friction_is_half_the_live_friction_within_80_percent_of_the_lowest_breakaway():
    import numpy as np
    lut, db = wc.build_lut(KNOTS, np.asarray(CURVE), 0.08)
    result = dict(G29, lut=lut, deadband=db)
    assert wcal.lowest_breakaway(result) == pytest.approx(0.12) and wcal.lowest_breakaway({'breakaway': 0.137}) == 0.137
    plain = list(lut)
    auto = wcal.compensated_lut(result, wcal.AUTO_FRICTION_PERCENT)
    live = wcal.compensated_lut(result, wcal.AUTO_FRICTION_PERCENT, 0.02)           # the live figure replaces the stored one
    assert auto != plain and live != auto and live[1] < auto[1]
    # the bound: past it more friction changes nothing (held to 0.8 of the torque at the lowest breakaway)
    assert wcal.compensated_lut(result, 50, 0.9) == wcal.compensated_lut(result, 50, 1.0) != wcal.compensated_lut(result, 50, 0.02)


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
