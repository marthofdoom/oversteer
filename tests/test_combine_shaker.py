"""A seat-shaker output is never combined; as a proxy's source it is never hidden (tests/test_shaker_hidden.py: it is
hidden as a source of the 'shaker' spec instead). Fakes only: no udev, no uinput."""
from types import SimpleNamespace

from evdev import ecodes

from oversteer.proxy import equipment as eqm
from oversteer.proxy.manager import hide_rules
from oversteer.proxy.spec import ProxySpec, shaker_held

WHEEL = dict(name='G29 Wheel', vendor=0x046d, product=0xc24f, kind=eqm.KIND_WHEEL, ff=True, usb_id='046d:c24f',
             keys=[ecodes.BTN_TRIGGER], abs=[ecodes.ABS_X, ecodes.ABS_Y, ecodes.ABS_Z, ecodes.ABS_RZ])
PAD = dict(name='Nintendo Switch Pro Controller', vendor=0x057e, product=0x2009, kind=eqm.KIND_GAMEPAD, ff=True,
           usb_id='057e:2009', keys=[ecodes.BTN_SOUTH, ecodes.BTN_EAST], abs=[ecodes.ABS_X, ecodes.ABS_Y])


def dev(**kw):
    d = SimpleNamespace(version=0x111, bustype=3, phys='usb-x/input0', usb=True, readable=True, keyboard=False, buttons=[], axes=[], hats=[], rest_high=set(), sys_path='/x/' + kw['name'], node='/dev/input/x')
    d.__dict__.update(kw)
    d.buttons = [c for c in d.keys if c >= ecodes.BTN_MISC]
    d.axes = [c for c in d.abs if c < ecodes.ABS_HAT0X]
    return d


def test_shaker_held_matching():
    assert shaker_held(('hd',), 0x057e, 0x2009, 'x')
    assert not shaker_held(('hd',), 0x046d, 0xc24f, 'x')
    assert shaker_held(('pad:Foo Pad',), 1, 2, '^Foo\\ Pad$')
    assert shaker_held(('pad:Foo Pad',), 1, 2, 'Foo Pad')
    assert not shaker_held(('pad:Foo Pad',), 1, 2, 'Other')
    assert not shaker_held(('pad:',), 1, 2, 'Other')
    assert shaker_held(('pad:Pad [v2',), 1, 2, 'Pad [v2')      # a name is not a pattern
    assert shaker_held(('pad:Pad [v2',), 1, 2, '^Pad\\ \\[v2$')
    assert not shaker_held(('audio',), 0x057e, 0x2009, 'x')


def test_build_skips_shaker_device():
    wheel, pad = dev(**WHEEL), dev(**PAD)
    spec = eqm.build_combined_spec(wheel, [pad], shaker=('hd',))
    assert set(spec.sources) == {'wheel'}
    spec = eqm.build_combined_spec(wheel, [pad], shaker=('pad:Nintendo Switch Pro Controller',))
    assert set(spec.sources) == {'wheel'}


def test_stored_spec_is_pruned_and_hide_rules_skip_it():
    wheel, pad = dev(**WHEEL), dev(**PAD)
    spec = eqm.build_combined_spec(wheel, [pad])
    assert any(s.vendor == 0x057e for s in spec.sources.values())
    specs = {spec.id: ProxySpec.from_dict(spec.to_dict())}
    specs[spec.id].enabled = True
    assert '057e' in hide_rules(specs)
    assert '057e' not in hide_rules(specs, shaker=('hd',))
    assert '046d' in hide_rules(specs, shaker=('hd',))
    pruned = eqm.drop_shaker_sources(specs[spec.id], ('hd',))
    assert all(s.vendor != 0x057e for s in pruned.sources.values())
    assert all(m.source in pruned.sources for m in pruned.mappings)
    assert 'wheel' in pruned.sources


def test_resolved_outputs():
    from oversteer.gui import resolve_shaker_outputs
    pads = [('/dev/input/event5', 'Pad A'), ('/dev/input/event6', 'Pad B')]
    assert resolve_shaker_outputs(False, ('pad:', 'hd'), pads) == ()
    assert resolve_shaker_outputs(True, ('pad:',), pads) == ('pad:Pad A',)        # the first only; a wheel is no candidate
    assert resolve_shaker_outputs(True, ('pad:Pad A', 'pad:'), pads) == ('pad:Pad A', 'pad:Pad B')
    assert resolve_shaker_outputs(True, ('pad:',), []) == ()
    assert resolve_shaker_outputs(True, ('audio', 'hd'), pads) == ('hd',)
    # default config + G29: nothing held, the wheel stays combinable
    held = resolve_shaker_outputs(True, ('pad:',), pads)
    assert not shaker_held(held, 0x046d, 0xc24f, 'G29 Wheel')


def test_non_candidate_named_pad_is_not_held():
    from oversteer.gui import resolve_shaker_outputs
    pads = [('/dev/input/event5', 'Pad A')]
    assert resolve_shaker_outputs(True, ('pad:G29 Wheel',), pads) == ()          # typed by hand: a wheel is no candidate
    assert resolve_shaker_outputs(True, ('pad:G29 Wheel', 'pad:'), pads) == ('pad:Pad A',)


def _gui(held_now, listed, running, calls):
    """A Gui stand-in for prune_shaker_holds: the real method on fakes."""
    from oversteer import gui
    g = SimpleNamespace(_shaker_held=(), held_now=held_now, _hide_asked=None, _hide_seen=False, model=object(),
                        combine_busy=False, equipment=['x'])
    g._shaker_outputs = lambda: g.held_now
    g._combined_lists = lambda held: listed
    g._hide_wanted = g._hide_installed = lambda: frozenset()         # (nothing to hide here: test_shaker_hidden.py)
    g._proxy_installed = lambda: True
    g.equipment_changed = lambda: calls.append('reinstall')
    g.prune = lambda: gui.Gui.prune_shaker_holds(g)
    return g


def test_prune_through_model_setters(tmp_path, monkeypatch):
    from unittest import mock
    from oversteer.model import Model
    from oversteer.proxy import manager
    monkeypatch.setattr(manager, 'wine_running', lambda: False)
    saved = Model.shaker_store, Model.shaker_global
    try:
        Model.load_shaker_store(str(tmp_path / 'seat_shaker.ini'))
        calls = []
        g = _gui(('hd',), True, False, calls)
        ui = mock.MagicMock()
        ui.controller.apply_seat_shaker = g.prune
        model = Model(ui=ui)
        model.set_seat_shaker_outputs(('hd',))
        assert calls == ['reinstall'] and g._shaker_held == ('hd',)
        model.set_seat_shaker_outputs(('hd',))                     # unchanged: nothing again
        assert calls == ['reinstall']
    finally:
        Model.shaker_store, Model.shaker_global = saved


def test_prune_deferred_while_a_game_runs(monkeypatch):
    from oversteer.proxy import manager
    state = {'running': True}
    monkeypatch.setattr(manager, 'wine_running', lambda: state['running'])
    calls = []
    g = _gui(('hd',), True, True, calls)
    g.prune()
    assert calls == [] and g._shaker_held == ()                    # no dialog, no restart, still pending
    state['running'] = False
    g.prune()                                                      # the game has exited (refresh_equipment calls this)
    assert calls == ['reinstall'] and g._shaker_held == ('hd',)
