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
