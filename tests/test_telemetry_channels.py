import importlib.util
import os

from oversteer.telemetry_formats import Sample

_spec = importlib.util.spec_from_file_location(
    'telemetry_channels', os.path.join(os.path.dirname(__file__), '..', 'scripts', 'telemetry-channels.py'))
tcm = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(tcm)


def _s(game, **kw):
    s = Sample(1000.0, game=game)
    for k, v in kw.items():
        setattr(s, k, v)
    return s


def test_aggregation():
    st = tcm.Stats(['rpm', 'susp', 'torque', 'power', 'gear'])
    st.feed(_s('a', susp=(1, 2, 3, 4), torque=5.0, gear=2))
    st.feed(_s('a', susp=(1, 2, 3, 5), torque=5.0))
    st.feed(_s('b'))
    assert st.pct('a', 'susp') == 100 and st.pct('b', 'susp') == 0
    assert st.shape('a', 'susp') == 'tuple[4]' and st.shape('a', 'torque') == 'number'
    assert st.varies('a', 'susp') == 'yes' and st.varies('a', 'torque') == 'constant'
    assert st.pct('a', 'gear') == 50 and st.varies('b', 'susp') == '-'
    assert st.unfilled() == ['power']
    text = tcm.render(st, {'a': ['x']}, 10, '2026-01-01')
    assert '| susp | 100 | 0 |' in text and '`power`' in text
