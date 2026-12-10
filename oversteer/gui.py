import configparser
import csv
import json
from datetime import datetime
from evdev import ecodes, InputEvent
import glob
import locale as Locale
from locale import gettext as _
import logging
import threading
import os
import re
import secrets
import shutil
import signal
import subprocess
import sys
from threading import Thread
import time
from xdg.BaseDirectory import save_config_path
import gi
gi.require_version('Gtk', '3.0')
from gi.repository import GLib
from .gtk_ui import GtkUi
from . import beamng_mod, diagnostics, hotkeys, range_match, rbr_fingerprint
from . import wheel_calibration as wcal
from . import wheel_torque
from .model import Model, pick_plug_profile, read_apply_on_plug
from .test import Test
from .combined_chart import CombinedChart
from .handbrake_display import HandbrakeDisplay
from . import handbrake_calibration as hbcal
from .linear_chart import LinearChart
from .performance_chart import PerformanceChart

def resolve_shaker_outputs(on, outputs, pads):
    """The seat-shaker outputs that hold a device, by name: none while the shaker is off; a bare 'pad:' becomes the
    first rumble pad (pad_candidates, never a wheel) the named ones don't take, as the shaker picks it."""
    if not on:
        return ()
    here = {name for _path, name in pads}
    named = {o[4:] for o in outputs if o.startswith('pad:') and o[4:] in here}
    out = []
    for o in outputs:
        if o.startswith('pad:') and o != 'pad:' and o[4:] not in here:
            continue                # only a rumble pad that is here can be held, never a wheel typed in by name
        if o == 'pad:':
            free = [name for _path, name in pads if name not in named]
            o = 'pad:' + free[0] if free else None
        if o and o != 'audio' and o not in out:
            out.append(o)
    return tuple(out)


def name_first_pad(outputs, pads):
    """The outputs with the unnamed 'pad:' turned into the pad it stands for, by name: the first rumble pad
    (`pads`: [(node, name)], pad_candidates without the Switch Pro) that no named output takes, as the shaker picks
    it. Named, it is the shaker's alone and hidden from games like any other. Unchanged where no such pad is here."""
    outputs = tuple(outputs)
    if 'pad:' not in outputs:
        return outputs
    named = {o[4:] for o in outputs if o.startswith('pad:') and o[4:]}
    free = [name for _path, name in pads if name not in named]
    out = []
    for o in outputs:
        if o == 'pad:' and free:
            o = 'pad:' + free[0]
        if o not in out:
            out.append(o)
    return tuple(out)


def shaker_state(hidden_output, readable, daemon):
    """A seat-shaker device's line in the Devices tab: 'held' (it plays for an unnamed 'pad:' that could not be named
    yet: kept out of the combined device, not hidden), 'hidden' (root-only: the proxy daemon alone opens it), 'down'
    (it should be hidden, but no daemon runs) or 'pending' (the daemon runs; the hide rules are not installed yet)."""
    if not hidden_output:
        return 'held'
    if not readable:
        return 'hidden'
    return 'pending' if daemon else 'down'


class Gui:

    button_labels = [
        _("Press toggle button/s"),
        _("Press button to set 270°"),
        _("Press button to set 360°"),
        _("Press button to set 540°"),
        _("Press button to set 900°"),
        _("Press button for +10°"),
        _("Press button for -10°"),
        _("Press button for +90°"),
        _("Press button for -90°"),
    ]

    CAPTURE_STATUS_EVERY = 5.0      # seconds between re-reading the capture folder's size while the tab is shown

    languages = [
        ('', _('System default')),
        ('en_US', _('English')),
        ('gl_ES', _('Galician')),
        ('ru_RU', _('Russian')),
        ('es_ES', _('Spanish')),
        ('ca_ES', _('Valencian')),
        ('fi_FI', _('Finnish')),
        ('tr_TR', _('Turkish')),
        ('de_DE', _('German')),
        ('pl_PL', _('Polish')),
        ('hu_HU', _('Hungarian')),
    ]

    def __init__(self, application, model, argv):
        self.app = application
        self.locale = ''
        self.check_permissions = True
        self.model = model
        self.device_manager = self.app.device_manager
        self.device = None
        self.ffb_pending = {}       # FFB meter consumer -> highest level not yet handed over
        self.grab_input = False
        self.test = None
        self.calibration = None             # the wheel calibration running now (wheel_calibration.Calibration)
        self.live_friction = None           # the driver's re-identified wheel friction (share of full scale), if seen
        self._live_applied = None           # ... the one the correction was last written with
        self.calibration_thread = None
        self._wheel_retry = None            # a GLib timer waiting for the wheel to be free (wheel_owner)
        self._test_wheel = None     # the wheel the test holds with wheel_owner
        self.linear_chart = None
        self.performance_chart = None
        self.combined_chart = None
        self.button_setup_step = False
        self.equipment = []
        self.telemetry = None
        self.telemetry_generation = 0
        # Countersteer FFB: its own process (ffb_process: its own GIL), fed by the listener, writing the wheel's
        # ext_force (ffb_engine); this is its stand-in, with the engine's interface
        from .ffb_process import EngineProcess
        self.ffb_engine = EngineProcess()
        self.ffb_engine.start()
        # The seat shaker (a controller's rumble motors under the seat): a process of its own, off until switched on
        from .seat_shaker_process import ShakerProcess
        self.seat_shaker = ShakerProcess()
        self.seat_shaker.start()
        # Pedals as pressed fractions for the rev lights' launch mode; the
        # input thread writes, the telemetry thread reads (plain floats).
        # shift_press: (monotonic time, 'gear'/'sequential'/'paddle') of the
        # last press that could change gear, for how each change was made.
        self.launch_inputs = {'clutch': None, 'throttle': None, 'handbrake': None, 'shift_press': None}
        self.shift_buttons = {}           # evdev key code -> 'gear', 'sequential' or 'paddle'
        self.telemetry_status = lambda: None
        self._range_est = None                  # the estimated range last written (update_range_match), None: none
        self._range_car = None                  # ...for this car
        self._rbr_range = None                  # the range the RBR car last set (apply_rbr_auto_range)
        self._rbr_key = self._rbr_name = None   # ... and that car: a profile load writes the profile's range back over it
        from .shift_learner import ShiftLearner
        self.shift_learner = ShiftLearner(threaded=True)
        self.shift_learner.rbr_cars.library.writable = True     # the app keeps the RBR cars it meets (rbr_fingerprint)
        self.telemetry_car_selected = None      # a saved car picked in the Telemetry tab; None = the live one
        self.telemetry_car_live = None
        self.telemetry_tab_shown = 0            # counts the times the tab was opened: history is re-read then
        self._methods_cache = None
        self._history_stamp = None              # what the tab's history sections were last read for
        self._history = None                    # and what they showed (telemetry_view.gather())
        self.telemetry_web = None               # the web page's server, when on
        self.web_controls = None                # web_controls.Bridge: the page's Controls and FFB tabs
        self.web_generation = 0
        self.web_token = ''                     # pairs a browser to change settings (config.ini web_token)
        self.telemetry_recorder = None          # telemetry_capture.Recorder, while recording
        self._capture_shown_at = 0.0
        self.ffb_tuning_on = False              # "Record for FFB tuning": an app preference, taken up by each new recorder
        self.ffb_stop_reason = None             # 'time' or 'size' once it ended by itself, until it is switched on again
        # App preferences (config.ini): learn with the rev lights off (D4),
        # the web page and recording, all off by default
        from .telemetry_view import read_preferences
        for name, value in read_preferences({}).items():
            setattr(self, name, value)
        self._forward_targets = []
        self._forward_gen = 0                   # the newest Forward-to lookup; older answers are dropped
        self._forward_stop = threading.Event()
        self._forward_resolved = None           # the text the live targets were resolved from
        self.handbrake_axis = None
        self.handbrake_display = None
        self.handbrake_invert = None
        self.pedal_axes = {}
        self.pedals_defaulted = set()     # device ids whose pedals we already straightened
        self.combine_busy = False
        self._shaker_held = ()
        self._hide_asked = None           # the set of shaker devices to hide that an install was last started for
        self._naming = False              # _name_first_pad is writing the outputs
        self._hide_seen = False           # prune_shaker_holds has looked once with the settings loaded
        self._shaker_added = False        # that install hides a controller that was not hidden before
        self.combine_timer = None
        self.button_config = [-1] * 9
        self.button_config[0] = [-1]
        self.pressed_button_count = 0
        self.hotkey_capture = None
        self.hotkey_repeater = hotkeys.Repeater(self._hotkey_repeat_step, GLib.timeout_add, GLib.source_remove)
        self.hat_held = {}                      # hat axis code -> direction held (input thread)
        self.keyboard_hotkeys = None
        self.keyboard_release_seen = False      # the portal has sent a Deactivated
        self.keyboard_needs_bind = False
        self.keyboard_session_failed = False
        self.global_hotkeys = {}
        self.last_profile = ''                  # reopened at start (preferences)
        self.recent_profiles = []               # profile names, most recently selected first (preferences)

        # Ctrl+C, a logout or a kill: quit through on_quit, so a running wheel calibration puts the wheel back
        for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            GLib.unix_signal_add(GLib.PRIORITY_HIGH, signum, self._quit_on_signal, signum)

        self.config_path = save_config_path('oversteer')
        self.model.load_shaker_store(os.path.join(self.config_path, 'seat_shaker.ini'))     # (the seat shaker needs no wheel or profile)

        self.load_preferences()

        if not os.path.isdir(self.app.profile_path):
            os.makedirs(self.app.profile_path, 0o700)

        self.ui = GtkUi(self, argv)
        self.ui.set_app_version(self.app.version)
        self.ui.set_app_icon(os.path.join(self.app.icondir, 'io.github.berarma.Oversteer.svg'))
        self.ui.set_languages(self.languages)

        self.ui.set_language(self.locale)
        self.ui.set_check_permissions(self.check_permissions)

        self.models = {}

        self.ui.start()

        self.model.set_ui(self.ui)

        self.start_keyboard_hotkeys()

        self.populate_window()

        if self.app.args.profile is not None:
            self.ui.set_profile(self.app.args.profile)
        elif self.last_profile and not self._settings_from_command_line():
            # Cars and runs are learnt per profile: starting on none shows
            # an empty Telemetry tab and files the next drive apart
            if os.path.exists(os.path.join(self.app.profile_path, self.last_profile + '.ini')):
                self.ui.set_profile(self.last_profile)

        start_manually = self.app.args.start_manually
        if start_manually is None:
            start_manually = self.model.get_start_app_manually()

        if not model.device:
            self.ui.info_dialog("No device available.")
            start_manually = True

        if self.app.args.command:
            if start_manually:
                self.ui.enable_start_app()
            else:
                self.start_app()

        Thread(target=self.input_thread, daemon = True).start()
        GLib.timeout_add(1000, self.refresh_telemetry_view)
        if not self.web_token:
            self.web_token = secrets.token_urlsafe(12)
            self.save_preferences()
        self.ui.set_telemetry_preferences(self._telemetry_preferences())
        self.refresh_diagnostics_status()
        self.apply_telemetry_capture()
        if self.device is None and self.telemetry_learn:
            self.apply_rev_leds()               # learning needs no wheel
        self.apply_telemetry_web()

        self.ui.main()

    def start_app(self):
        self.ui.disable_start_app()
        Thread(target=self.run_command).start() 

    def _quit_on_signal(self, signum):
        logging.info("signal %s: quitting", signum)
        try:
            self.on_quit()
        finally:
            self.ui.quit()
        return False

    def install_udev_files(self):
        while True:
            affirmative = self.ui.confirmation_dialog(_("You don't have the " +
                "required permissions to change your wheel settings.") + "\n\n" + _("You can " +
                "fix it yourself by copying the files in {} to the {} directory " +
                "and rebooting.").format(self.app.udev_path, self.app.target_dir) + "\n\n" +
                _("Do you want us to make this change for you?"))
            if affirmative:
                copy_cmd = 'cp -f ' + self.app.udev_path + '* ' + self.app.target_dir + ' && '
                return_code = subprocess.call([
                    'pkexec',
                    '/bin/sh',
                    '-c',
                    copy_cmd +
                    'udevadm control --reload-rules && udevadm trigger && udevadm settle',
                ])
                if return_code == 0:
                    self.ui.info_dialog(_("Permissions rules installed."),
                            _("In some cases, a system restart might be needed."))
                    break
                answer = self.ui.confirmation_dialog(_("Error installing " +
                    "permissions rules. Please, try again and make sure you " +
                    "use the right password for the administrator user."))
                if not answer:
                    break
            else:
                break

    # --- Devices tab: equipment list and the combined virtual wheel ---

    COMBINED_ID = 'combined-wheel'

    def _combined_spec_path(self):
        from .proxy.manager import user_dir
        return os.path.join(user_dir(), self.COMBINED_ID + '.json')

    def _load_combined_spec(self):
        from .proxy.spec import ProxySpec, SpecError
        path = self._combined_spec_path()
        if not os.path.exists(path):
            return None
        try:
            spec = ProxySpec.load(path)
        except SpecError as e:
            logging.warning("combined spec: %s", e)
            return None
        from .proxy.equipment import drop_shaker_sources
        return drop_shaker_sources(spec, self._shaker_outputs())

    def refresh_equipment(self):
        from .proxy.equipment import list_equipment, shaker_held, COMBINE_DEFAULT, KIND_WHEEL, KIND_GAMEPAD
        from .proxy.manager import ProxyManager
        from .proxy.equipment import hidden_shaker_outputs, shaker_hides_model
        self._name_first_pad()
        shaker = self._shaker_outputs()
        installed_shaker = self._installed_shaker_spec()
        hidden_outputs = hidden_shaker_outputs(shaker)
        spec = self._load_combined_spec()
        wanted = None
        if spec is not None:
            wanted = {(src.vendor, src.product) for src in spec.sources.values()}
            import glob
            from .proxy.spec import ProxySpec, SpecError
            for extra in glob.glob(os.path.join(os.path.dirname(self._combined_spec_path()), self.COMBINED_ID + '-*.json')):
                try:
                    wanted |= {(src.vendor, src.product) for src in ProxySpec.load(extra).sources.values()}
                except SpecError:
                    pass
        status = ProxyManager.read_status() or {}
        running = next((p for p in status.get('proxies', []) if p['id'] == self.COMBINED_ID), None)
        attached = set()
        for p in status.get('proxies', []):
            if p['id'] == self.COMBINED_ID or p['id'].startswith(self.COMBINED_ID + '-'):
                attached |= {node for node in p.get('sources', {}).values() if node}
        rows = []
        # Keep the user's ticks when the same devices are still there; a
        # periodic refresh must not undo what they were about to combine.
        previous = self.ui.get_equipment_includes()
        self.equipment = list_equipment()
        wheel_seen = False
        for eq in self.equipment:
            held = shaker_held(shaker, eq.vendor, eq.product, eq.name)
            if held:
                include = False
            elif eq.sys_path in previous:
                include = previous[eq.sys_path]
            elif wanted is not None:
                # a pad that can rumble is only ever combined by an explicit tick, never carried over
                include = (eq.vendor, eq.product) in wanted and not (eq.kind == KIND_GAMEPAD and eq.ff)
            else:
                include = eq.kind in COMBINE_DEFAULT and (eq.kind != KIND_WHEEL or not wheel_seen)
            if eq.kind == KIND_WHEEL and include:
                wheel_seen = True
            if held:
                state = {'held': _("Used as a seat shaker"),
                         'hidden': _("Used as a seat shaker (hidden from games)"),
                         'down': _("Used as a seat shaker (visible to games: proxy daemon not running)"),
                         'pending': _("Used as a seat shaker (visible to games: not hidden yet)"),
                         }[shaker_state(shaker_held(hidden_outputs, eq.vendor, eq.product, eq.name), eq.readable,
                                        isinstance(status.get('shaker'), dict))]
                # the rules name a model: say what that does to another controller of it
                scope = shaker_hides_model(installed_shaker, eq.vendor, eq.product) if not eq.readable else None
                if scope == 'all':
                    state = _("Used as a seat shaker (hidden from games; hides every {})").format(eq.name)
                elif scope == 'raw':
                    state = _("Used as a seat shaker (hidden from games; every other {} keeps its buttons "
                              "but loses its raw HID node)").format(eq.name)
            elif eq.node in attached:
                state = _("in combined device")
            elif not eq.readable:
                state = _("hidden from games")
            else:
                state = _("visible to games")
            rows.append((include, eq.kind, eq.name, eq.usb_id, state, eq.sys_path))
        self.ui.set_equipment(rows, {eq.sys_path for eq in self.equipment if shaker_held(shaker, eq.vendor, eq.product, eq.name)})
        from .proxy.manager import system_dir_readable
        installed = None
        try:
            from .proxy.spec import ProxySpec
            installed = ProxySpec.load(os.path.join(system_dir_readable(), self.COMBINED_ID + '.json'))
        except Exception:
            pass
        enabled = bool(installed is not None and installed.enabled)
        if running:
            text = _("Combined device {}: {}").format(running.get('devnode') or '', running.get('state'))
        elif enabled:
            text = _("Installed, but oversteer-proxy.service is not running — the combined device does not exist. "
                     "Start it here, or check why it stopped: journalctl -u oversteer-proxy")
        else:
            text = _("Off")
        self.ui.set_combine_start_visible(enabled and not running)
        if installed is not None:
            spec = installed
        from .proxy.equipment import GENERIC_IDENTITY
        generic = spec is not None and spec.identity.vendor == int(GENERIC_IDENTITY['vendor'], 16)
        self.ui.set_combine(enabled, text, generic=generic)
        self.prune_shaker_holds()       # (last: an install it starts is built from the list and the ticks above)

    def refresh_combine_status(self):
        """Periodic refresh so the Devices tab reflects the service without
        a manual Refresh."""
        if self.combine_busy:
            return True
        try:
            self.refresh_equipment()
            self.update_handbrake()
            self.check_active_device()
        except Exception as e:
            logging.debug("combine status: %s", e)
        return True

    def check_active_device(self):
        """The wheel's stored correction belongs to the device that is active (its own or the combined
        device's): when the proxy comes or goes, the other entry's correction is put on."""
        if self.calibration is not None or self.device is None or not self._wheel_supported():
            return
        if wcal.wheel_key(self.device) == getattr(self, 'correction_key', None):
            return
        held = self._wheel_held()
        if held is not None:
            return              # a holder (a game's force being played, the test, a demo) keeps the forces as they are: looked at again next tick
        had_key = getattr(self, 'correction_key', None) is not None
        self.apply_wheel_correction()
        if had_key and self._wheel_entry() is None:
            # no entry for this device: identity and 0, not the other device's correction
            try:
                wcal.apply_correction(self.device.write_attr, {})
            except Exception as e:
                logging.warning("wheel correction: %s", e)
        self.refresh_wheel_correction()

    def _confirm_wine_running(self):
        """True when it is fine to re-create the combined device: no Wine
        game runs, or the user accepted the risk."""
        from .proxy.manager import wine_running
        if not wine_running():
            return True
        return self.ui.confirmation_dialog(_("A game is running under Wine or Proton. "
                "Applying this restarts the combined device, which can crash some "
                "games (Assetto Corsa Rally). Apply anyway?"))

    def start_proxy_service(self):
        """Start oversteer-proxy.service through pkexec, off the GTK thread."""
        from .proxy import install
        if self.combine_busy:
            return
        if not self._confirm_wine_running():
            return
        self.combine_busy = True
        self.ui.set_combine_busy(True, _("Starting…"))

        def work():
            try:
                code = install.start_service()
            except Exception:
                logging.exception("proxy start")
                code = -1
            self.ui.safe_call(done, code)

        def done(code):
            self.combine_busy = False
            self.ui.set_combine_busy(False)
            if code not in (0, 126, 127):     # 126/127: pkexec cancelled or missing
                self.ui.error_dialog(_("Could not start oversteer-proxy.service."),
                        _("Check its log: journalctl -u oversteer-proxy"))
            GLib.timeout_add(1000, self.refresh_combine_status_once)

        Thread(target=work, daemon=True).start()

    def refresh_combine_status_once(self):
        self.refresh_combine_status()
        return False

    def prune_shaker_holds(self):
        """Bring the installed proxy set in line with the seat shaker's outputs, through the privileged install:
        - a device the shaker now uses leaves the combined device (equipment_changed);
        - a controller ticked by name, or the Switch Pro, is hidden from games as a source of the 'shaker' spec, and
          one no longer ticked is given back (_reinstall).
        Never while a Wine game runs: the install asks for the password and restarts the proxy; it waits (nothing
        is noted as done) and refresh_equipment tries again once the game has exited. An install that was started
        is not started again for the same set (cancelled at the password: the output's light says it is visible)."""
        held = self._shaker_outputs()
        wanted = self._hide_wanted()
        prune = held != self._shaker_held and bool(held) and self._combined_lists(held)
        hide = wanted != self._hide_asked and wanted != self._hide_installed()
        first = not self._hide_seen
        if self.model is not None:
            self._hide_seen = True
        if hide and first and not self._proxy_installed():
            # the first look, at start, with no proxy service on this system: no password prompt out of nowhere;
            # ticking an output asks for it
            self._hide_asked, hide = wanted, False
        if not prune and not hide:
            self._shaker_held = held
            return
        from .proxy.manager import wine_running
        if wine_running() or self.combine_busy or not self.equipment:      # (not listed yet: the next refresh)
            return
        self._shaker_held = held
        if hide:
            self._hide_asked = wanted
            self._reinstall()
        else:
            self.equipment_changed()

    def _wanted_shaker_spec(self):
        """The 'shaker' spec for the outputs ticked now (None: nothing to hide)."""
        from .proxy.equipment import build_shaker_spec
        from .seat_shaker_process import pad_ids, node_ids
        from .seat_shaker_hd import hd_candidates, pick_hd
        model = self.model
        if model is None:
            return None
        outputs = model.get_seat_shaker_outputs()
        switch = pick_hd(hd_candidates()) if 'hd' in outputs else None
        hd = node_ids(switch['event']) if switch and switch['event'] else None
        return build_shaker_spec(outputs, pad_ids(), self._installed_shaker_spec(), hd)

    def _name_first_pad(self):
        """The unnamed 'pad:' (the default, and what an older single choice reads as) becomes the pad it plays on,
        by name, while the shaker is on and such a pad is here: it is then the shaker's alone and hidden from games
        like any other ticked controller. Its strength goes with it. With no pad here it stays 'pad:', hidden
        nowhere; its line in the outputs says so."""
        from .seat_shaker_process import pad_candidates
        from .seat_shaker_hd import hd_candidates
        model = self.model
        if model is None or self._naming or not model.get_seat_shaker():
            return
        outputs = tuple(model.get_seat_shaker_outputs())
        if 'pad:' not in outputs:
            return
        try:
            taken = {c['event'] for c in hd_candidates()}
            named = name_first_pad(outputs, [c for c in pad_candidates() if c[0] not in taken])
        except Exception:
            logging.exception("seat shaker: naming the first pad")
            return
        if named == outputs:
            return
        self._naming = True
        try:
            new = next(o for o in named if o not in outputs)
            strengths = model.get_seat_shaker_output_strengths()
            if 'pad:' in strengths and new not in strengths:
                model.set_seat_shaker_output_strengths({new: strengths['pad:']})
            logging.info("Seat shaker: the first controller with rumble is %s; kept by name from now on", new[4:])
            model.set_seat_shaker_outputs(named)
        finally:
            self._naming = False

    def _installed_shaker_spec(self):
        from .proxy.equipment import SHAKER_SPEC_ID
        from .proxy.manager import system_dir_readable
        from .proxy.spec import ProxySpec
        try:
            return ProxySpec.load(os.path.join(system_dir_readable(), SHAKER_SPEC_ID + '.json'))
        except Exception:
            return None

    def _hide_wanted(self):
        from .proxy.equipment import shaker_signature
        return shaker_signature(self._wanted_shaker_spec())

    def _hide_installed(self):
        from .proxy.equipment import shaker_signature
        return shaker_signature(self._installed_shaker_spec())

    def _proxy_installed(self):
        from .proxy.manager import system_dir_readable
        return os.path.exists(os.path.join(system_dir_readable(), '.installed'))

    def _reinstall(self):
        """Install what is chosen now: the combined device as it is (on or off) and the seat shaker's controllers."""
        spec = self._load_combined_spec()
        self.set_combine(bool(spec is not None and spec.enabled))

    def _combined_lists(self, held):
        """Whether the saved combined spec still has a source of a device in `held`."""
        from .proxy.spec import ProxySpec, SpecError, shaker_held
        path = self._combined_spec_path()
        try:
            spec = ProxySpec.load(path) if os.path.exists(path) else None
        except SpecError:
            return False
        return spec is not None and any(shaker_held(held, s.vendor, s.product, s.name) for s in spec.sources.values())

    def equipment_changed(self):
        spec = self._load_combined_spec()
        if spec is not None and spec.enabled:
            self.set_combine(True)

    def set_combine(self, state):
        """Build the combined-device spec from the ticked equipment and
        install (or disable) it through pkexec. The privileged step runs
        off the GTK thread; the user's spec is only saved once it succeeded."""
        from .proxy.equipment import build_combined_spec, carry_calibration, KIND_WHEEL
        from .proxy import install
        from .proxy.manager import user_dir
        from .proxy.spec import ProxySpec, SpecError
        import glob
        import tempfile
        if self.combine_busy:
            return
        included = set(self.ui.get_included_equipment())
        from .proxy.equipment import shaker_held
        shaker = self._shaker_outputs()
        selected = [eq for eq in self.equipment if eq.sys_path in included
                    and not shaker_held(shaker, eq.vendor, eq.product, eq.name)]
        path = self._combined_spec_path()
        if state:
            wheel = next((eq for eq in selected if eq.kind == KIND_WHEEL), None)
            if wheel is None:
                self.ui.error_dialog(_("Tick a wheel to build the combined device around."))
                self.refresh_equipment()
                return
            others = [eq for eq in selected if eq is not wheel]
            try:
                identity = 'generic' if self.ui.get_combine_generic() else 'wheel'
                specs = [build_combined_spec(wheel, others, spec_id=self.COMBINED_ID, identity=identity, shaker=shaker)]
                previous = [s for s in [self._load_combined_spec()] if s is not None]
                specs = carry_calibration(specs, previous)
            except Exception as e:
                self.ui.error_dialog(_("Could not build the combined device."), str(e))
                self.refresh_equipment()
                return
        else:
            specs = []
            for old in [path] + glob.glob(os.path.join(user_dir(), self.COMBINED_ID + '-*.json')):
                if os.path.exists(old):
                    try:
                        spec = ProxySpec.load(old)
                        spec.enabled = False
                        specs.append(spec)
                    except SpecError:
                        pass
        # The seat shaker's controllers ride along on every install: the installer replaces the whole set.
        from .proxy.equipment import shaker_signature
        shaker_spec = self._wanted_shaker_spec()
        if shaker_spec is not None:
            specs.append(shaker_spec)
        self._hide_asked = shaker_signature(shaker_spec)
        self._shaker_added = bool(self._hide_asked - self._hide_installed())
        if not self._confirm_wine_running():
            self.refresh_equipment()
            return
        # Candidate directory: what the installer sees; copied to the user
        # config only when the install went through. It lives under the
        # config dir, not /tmp: inside Flatpak /tmp is private to the sandbox
        # and the installer runs on the host.
        os.makedirs(user_dir(), 0o700, exist_ok=True)
        candidate = tempfile.mkdtemp(prefix='.candidate-', dir=user_dir())
        for spec in specs:
            spec.save(os.path.join(candidate, spec.id + '.json'))
        self.combine_busy = True
        self.ui.set_combine_busy(True)

        def work():
            try:
                code = install.install(spec_dirs=[candidate])
            except Exception as e:
                logging.exception("proxy install")
                code = -1
            self.ui.safe_call(self._combine_done, code, candidate, specs)

        Thread(target=work, daemon=True).start()

    def _combine_done(self, code, candidate, specs):
        from .proxy.manager import user_dir
        import glob
        import shutil
        self.combine_busy = False
        self.ui.set_combine_busy(False)
        if code == 0:
            os.makedirs(user_dir(), 0o700, exist_ok=True)
            from .proxy.equipment import SHAKER_SPEC_ID
            for old in [self._combined_spec_path(), os.path.join(user_dir(), SHAKER_SPEC_ID + '.json')] \
                    + glob.glob(os.path.join(user_dir(), self.COMBINED_ID + '-*.json')):
                if os.path.exists(old):
                    os.remove(old)
            for spec in specs:
                spec.save(os.path.join(user_dir(), spec.id + '.json'))
            if self._shaker_added:
                self.ui.info_dialog(_("The seat-shaker controllers are now hidden from games."),
                        _("Unplug them and plug them back in once: Steam and the desktop keep a controller they "
                          "had already opened until then. After that only Countersteer sees them."))
        elif code == 4:
            self.ui.error_dialog(_("The proxy service needs python3-evdev and python3-pyudev installed for the system Python."))
        elif code not in (126, 127):     # 126/127: the user cancelled pkexec, or it is missing
            self.ui.error_dialog(_("Installing the combined device failed."),
                    _("The administrator password is needed to hide the real devices from games and run the proxy service."))
        shutil.rmtree(candidate, ignore_errors=True)
        self.refresh_equipment()
        self.update_handbrake()

    def populate_devices(self):
        logging.debug("populate_devices")
        if self.device_manager.is_changed():
            device_list = []
            for device in self.device_manager.get_devices():
                if device.is_ready():
                    device_list.append((device.get_id(), device.name))
            self.ui.set_devices(device_list)
        plugged = self.device_manager.take_plugged()
        current = self.device is not None and self.device.get_id() in plugged
        if current:
            self.recover_wheel()        # first: the plug profile (the user's later choice) then wins
        for device_id in dict.fromkeys(plugged):        # each once, the last one stays selected
            self.apply_plug_profile(device_id)
        # the driver starts a wheel it binds with no shaping: a replugged wheel gets its correction back, and
        # the FFB engine the wheel's new sysfs directory (the old one went with the unplug)
        if current:
            if self.device.is_ready():
                self.ffb_engine.usb_id = getattr(self.device, 'usb_id', None)
                self.apply_wheel_peak()
                self.ffb_engine.set_device(self.device.dev_path)
                self.ffb_engine.set_position_source(self._position_source(self.device))
            self.apply_wheel_correction()

    # Today (before the "apply on plug" flag) a hot-plugged wheel only got
    # selected in the device list; a profile was applied to it only if its
    # model still remembered one, and then not written to the device again.
    def apply_plug_profile(self, device_id):
        """A wheel was just plugged in: apply the profile marked "apply when
        the wheel is plugged in" to it (the most recently selected of those
        marked, see pick_plug_profile); none marked: leave it alone."""
        flagged = []
        for profile_file in glob.iglob(os.path.join(self.app.profile_path, "*.ini")):
            if read_apply_on_plug(profile_file):
                flagged.append(os.path.splitext(os.path.basename(profile_file))[0])
        name = pick_plug_profile(flagged, self.recent_profiles)
        if name is None:
            return
        logging.debug("wheel %s plugged in: applying profile %s", device_id, name)
        self.ui.select_device(device_id)
        if self.device is None or self.device.get_id() != device_id:
            return
        if self.ui.profile_combobox.get_active_id() != name:
            self.ui.set_profile(name)       # loads it through the profile handler
        else:
            # already this profile's: write the model's values (unsaved edits too) to the new device
            self.model.flush_device()
            if self._rbr_key is not None:
                self.apply_rbr_auto_range(self._rbr_key, self._rbr_name)
            self.update_pedals()
            self.apply_rev_leds()

    def populate_profiles(self):
        profiles = []
        for profile_file in glob.iglob(os.path.join(self.app.profile_path, "*.ini")):
            profile_name = os.path.splitext(os.path.basename(profile_file))[0]
            profiles.append(profile_name)
        self.ui.set_profiles(profiles)

    def populate_window(self):
        try:
            self.refresh_equipment()
        except Exception as e:
            logging.warning("equipment: %s", e)
        if self.combine_timer is None:
            self.combine_timer = GLib.timeout_add_seconds(5, self.refresh_combine_status)
        self.populate_devices()
        self.populate_profiles()
        m = self.model
        self.ui.set_seat_shaker(m.get_seat_shaker(), m.get_seat_shaker_device(), m.get_seat_shaker_engine(), m.get_seat_shaker_traction(),
                                m.get_seat_shaker_output(), m.get_seat_shaker_audio_device(), m.get_seat_shaker_outputs(),
                                m.get_seat_shaker_channels(), m.get_seat_shaker_crossover())
        self.apply_seat_shaker()

    def change_device(self, device_id):
        if self.calibration is not None:
            if self.device is not None and self.device.get_id() == device_id and self.device.is_ready():
                return          # the device list was refreshed: the run keeps the wheel as it has it
            self.cancel_calibration()
        self.cancel_hotkey_capture()
        self.hotkey_repeater.stop()
        if self.telemetry is not None:
            self.telemetry.stop()
            self.telemetry = None
        self.device = self.device_manager.get_device(device_id)
        ready = self.device is not None and self.device.is_ready()
        # The old wheel's game force is restored by the engine before it takes the new one
        self.ffb_engine.usb_id = getattr(self.device, 'usb_id', None)
        self.apply_wheel_peak()
        self.ffb_engine.set_device(self.device.dev_path if ready else None)
        self.ffb_engine.set_position_source(self._position_source(self.device) if ready else None)
        self.ffb_pending = {}
        self.ui.safe_call(self.ui.reset_ffb_meter)

        if self.device is None or not self.device.is_ready():
            self.handbrake_axis = None
            self.handbrake_display = None
            self.pedal_axes = {}
            self.ui.set_handbrake_visible(False)
            self.refresh_wheel_correction()
            self.apply_seat_shaker()        # (no wheel: the seat shaker goes on all the same)
            return

        self.recover_wheel()                # an earlier run that died: put the wheel back before it is read
        if not self.device.check_permissions() and self.check_permissions:
            if self.app.udev_path:
                self.install_udev_files()
            else:
                self.ui.info_dialog(_("You don't have the required permissions to change your wheel settings."))

        if not self.models:
            self.model.set_device(self.device)
            self.models[self.device.get_id()] = self.model
        if self.device.get_id() in self.models:
            self.model = self.models[self.device.get_id()]
        else:
            self.model = Model(self.device, self.ui)
            self.models[self.device.get_id()] = self.model
        # The pedal response attributes may only now be readable
        self.model.refresh_pedal_responses()

        self.ui.set_max_range(self.device.get_max_range())
        self.ui.set_modes(self.model.get_mode_list())
        self.update_handbrake()
        self.update_driver_status()
        self.ui.set_launch_options(self.launch_options())
        self.update_learner_directory()
        self.apply_rev_leds()

        if self.model.get_profile():
            self.ui.set_profile(self.model.get_profile())
        else:
            # No profile for this wheel: leave its pedals reading the way
            # games expect (0 released). Once per device per session, so a
            # deliberate change isn't undone by the next rescan; a profile
            # that says otherwise always wins, which is how someone keeps
            # the raw direction.
            device_id = self.device.get_id()
            if device_id not in self.pedals_defaulted and not getattr(self.app, 'invert_pedals_from_cli', False):
                self.pedals_defaulted.add(device_id)
                suggested = self.device.suggested_invert_pedals()
                if suggested is not None and suggested != self.model.get_invert_pedals():
                    logging.debug("pedals rest at the far end; inverting (mask %s)", suggested)
                    self.model.set_invert_pedals(suggested)
            self.model.flush_device()
            self.model.flush_ui()
        self.update_pedals()
        self.apply_wheel_correction()
        self.refresh_wheel_correction()
        self.apply_countersteer_ffb()

    def apply_countersteer_ffb(self):
        """The "Countersteer FFB" switch to the engine; the listener started
        or stopped where only the switch needs it."""
        from .telemetry import NoLeds
        wanted = self._countersteer_wanted()
        self.apply_countersteer_texture()
        self.ffb_engine.set_enabled(wanted)
        telemetry = self.telemetry
        if wanted and telemetry is None:
            self.apply_rev_leds()
        elif not wanted and telemetry is not None and isinstance(telemetry.leds, NoLeds) \
                and not self.telemetry_learn and not self._forward_targets and not self._shaker_wanted():
            self.apply_rev_leds()           # it ran for the switch alone
        self.apply_seat_shaker()

    def apply_countersteer_texture(self):
        """The texture's level and parts (FFB tab, under the Countersteer switch) to the engine."""
        level, parts = self.model.get_countersteer_texture()
        # The engine's vibration stays out of v1: nothing the owner could feel at any level but an ugly buzz at 600 %
        self.ffb_engine.set_texture(level, dict(parts, engine=False))
        self.apply_countersteer_strength()
        self.apply_countersteer_mapping()
        self.apply_countersteer_forza_model()
        self.apply_countersteer_forza_spring()
        self.apply_countersteer_rbr_spring()
        self.apply_countersteer_rbr_source()
        self.apply_countersteer_knee()
        self.apply_countersteer_limit()
        self.apply_countersteer_rbr_cut()
        self.apply_countersteer_caster_floor()
        self.apply_countersteer_engine_feel()
        self.apply_countersteer_column_added()
        self.apply_countersteer_rim_mm()
        self.apply_countersteer_car_wheel_mm()
        self.apply_countersteer_power_class()
        self.apply_countersteer_drive_pull()
        self.apply_countersteer_kick()
        self.apply_countersteer_gear_guard()
        self.apply_countersteer_linearity()
        self.apply_countersteer_lightness()
        self.apply_countersteer_dynamics()

    def apply_countersteer_strength(self):
        """The overall steering strength (FFB tab, under the Countersteer switch) to the engine."""
        self.ffb_engine.set_strength(self.model.get_countersteer_strength())

    def apply_countersteer_mapping(self):
        """The steering mapping (FFB tab, under the Countersteer switch) to the engine."""
        self.ffb_engine.set_mapping(self.model.get_countersteer_mapping())

    def apply_countersteer_forza_model(self):
        """Forza Horizon's force: ours through the chain or the lightened game force (profile INI only) to the engine."""
        self.ffb_engine.set_forza_model(self.model.get_countersteer_forza_model())

    def apply_countersteer_forza_spring(self):
        """Forza Horizon's aligning spring on or off (profile INI only) to the engine."""
        self.ffb_engine.set_forza_spring(self.model.get_countersteer_forza_spring())

    def apply_countersteer_rbr_spring(self):
        """RBR's aligning spring on or off (profile INI only) to the engine."""
        self.ffb_engine.set_rbr_spring(self.model.get_countersteer_rbr_spring())

    def apply_countersteer_rbr_source(self):
        """RBR's force, derived from the physics or NGP's (profile INI only) to the engine."""
        self.ffb_engine.set_rbr_source(self.model.get_countersteer_rbr_source())

    def apply_countersteer_limit(self):
        """What the 1:1 mapping matches (hands or wheel) and the wheel's usable limit override (0: from the stored calibration) to the engine."""
        self.ffb_engine.set_match(self.model.get_countersteer_match())
        self.ffb_engine.set_usable_limit(self.model.get_countersteer_limit() / 100.0)

    def apply_countersteer_knee(self):
        """The "1:1 up to" share of the wheel's peak (FFB tab, under the Countersteer switch) to the engine."""
        self.ffb_engine.set_knee(self.model.get_countersteer_knee())

    def apply_countersteer_rbr_cut(self):
        """The "RBR force cut" corner (FFB tab, under the Countersteer switch) to the engine."""
        self.ffb_engine.set_rbr_cut(self.model.get_countersteer_rbr_cut())

    def apply_countersteer_caster_floor(self):
        """The "Caster in slides" share (FFB tab, under the Countersteer switch) to the engine."""
        self.ffb_engine.set_caster_floor(self.model.get_countersteer_caster_floor())

    def apply_countersteer_engine_feel(self):
        """The "Engine feel" share (FFB tab, under the Countersteer switch) to the engine."""
        self.ffb_engine.set_engine_feel(self.model.get_countersteer_engine_feel())

    def apply_countersteer_column_added(self):
        """The column damping share (FFB tab, under the Countersteer switch) to the engine."""
        self.ffb_engine.set_column_damping(None if self.model.get_countersteer_column_auto() else self.model.get_countersteer_column_added())

    def apply_countersteer_rim_mm(self):
        """The wheel's rim diameter (FFB tab; 0: the table's) to the engine."""
        self.ffb_engine.set_rim_mm(self.model.get_countersteer_rim_mm_setting())

    def _wheel_peak_path(self):
        return os.path.join(self.config_path, wcal.PEAK_STORE_NAME)

    def apply_wheel_peak(self):
        """The selected wheel's stored peak torque (per wheel, not per profile; none: the table's) to the engine and
        into the FFB tab's box, without storing it."""
        usb_id = getattr(self.device, 'usb_id', None)
        stored = wcal.stored_peak(self._wheel_peak_path(), usb_id)
        self.ffb_engine.set_wheel_peak(stored)
        self.ui.safe_call(self.ui.set_wheel_peak, stored or wheel_torque.peak_nm(usb_id) or wheel_torque.DEFAULT_PEAK_NM)

    def set_wheel_peak(self, nm):
        """The FFB tab's peak torque box changed: store it for the selected wheel and apply it."""
        usb_id = getattr(self.device, 'usb_id', None)
        if not usb_id:
            return
        try:
            nm = wcal.store_peak(self._wheel_peak_path(), usb_id, nm)
        except OSError:
            logging.exception("Could not store the wheel's peak torque")
            return
        self.ffb_engine.set_wheel_peak(None if nm == (wheel_torque.peak_nm(usb_id) or wheel_torque.DEFAULT_PEAK_NM) else nm)

    def apply_countersteer_power_class(self):
        """The assist class (profile INI only: rally / street / off) to the engine."""
        self.ffb_engine.set_power_class(self.model.get_countersteer_power_class())
        self.ui.safe_call(self.ui.set_countersteer_power_class, self.model.get_countersteer_power_class())

    def apply_countersteer_car_wheel_mm(self):
        """The car's steering wheel diameter (FFB tab) to the engine."""
        self.ffb_engine.set_car_wheel_mm(None if self.model.get_countersteer_car_wheel_auto() else self.model.get_countersteer_car_wheel_mm())

    def apply_countersteer_drive_pull(self):
        """Drive pull's switch and level (FFB tab, under the Countersteer switch) to the engine."""
        self.ffb_engine.set_drive_pull(self.model.get_countersteer_drive_pull(), self.model.get_countersteer_drive_pull_level())

    def apply_countersteer_kick(self):
        """Kickback's switch and level (FFB tab, under the Countersteer switch) to the engine."""
        self.ffb_engine.set_kick(self.model.get_countersteer_kick(), self.model.get_countersteer_kick_level())

    def _shaker_outputs(self):
        """The outputs that keep a device out of the combined device: while the switch is on every pad output (a
        bare 'pad:' resolved to the pad it would pick); on or off, the ones hidden from games (a pad ticked by
        name, the Switch Pro: equipment.hidden_shaker_outputs)."""
        from .seat_shaker_process import pad_candidates
        from .proxy.equipment import hidden_shaker_outputs
        model = self.model
        if model is None:
            return ()
        outputs = model.get_seat_shaker_outputs()
        pads = pad_candidates() if any(o.startswith('pad:') for o in outputs) else []
        held = resolve_shaker_outputs(bool(model.get_seat_shaker()), outputs, pads)
        return held + tuple(o for o in resolve_shaker_outputs(True, hidden_shaker_outputs(outputs), pads) if o not in held)

    def _shaker_wanted(self):
        return bool(self.model is not None and self.model.get_seat_shaker())

    # -- the seat shaker's calibration (seat_shaker_calrun, a process of its own: it plays the controllers itself) --

    _shaker_cal = None              # {'stage': 'stopping' or 'running', 'proc', 'since'} while one runs
    SHAKER_CAL_CODE = ("import sys, pickle, base64; sys.path[:] = pickle.loads(base64.b64decode(sys.argv[1])); "
                       "from oversteer.seat_shaker_calrun import main; sys.exit(main(sys.argv[2:]))")
    SHAKER_CAL_LINES = ('PASS', 'FAIL', 'Check', '  ->', 'This pass', '[', 'Done playing', 'Strong motor', 'Weak motor', 'Gear-change', 'Crossover', 'Switch amplitude limits', 'Stopped', 'Wear watch', 'Note', 'No ', 'Neither', 'The seat')

    def calibrate_seat_shaker(self):
        """Start the calibration: the shaker's process is stopped first (seat_shaker_calibration_poll goes on from
        there). False where one runs already."""
        if self._shaker_cal is not None:
            return False
        self._shaker_cal = {'stage': 'stopping', 'proc': None, 'since': time.monotonic()}
        self.apply_seat_shaker()
        return True

    def seat_shaker_calibration_poll(self):
        """The window's timer while a calibration runs: None while it does, else (exit code, the run's findings as
        text) once, after which the shaker plays again with what was found."""
        import base64
        import pickle
        import subprocess
        state = self._shaker_cal
        if state is None:
            return 0, ''
        if state['stage'] == 'stopping':
            if self.seat_shaker._proc is not None and time.monotonic() - state['since'] < 5.0:
                return None
            outputs = self.model.get_seat_shaker_outputs() if self.model is not None else ()
            pad = next((o[4:] for o in outputs if o.startswith('pad:') and o[4:]), None)
            args = (['--pad', pad] if pad else []) + ([] if 'hd' in outputs else ['--no-hd']) \
                + ([] if any(o.startswith('pad:') for o in outputs) else ['--no-pad']) \
                + ['--check-first']                     # (the short check runs first; a calibration only if it passed)
            try:
                state['proc'] = subprocess.Popen([sys.executable, '-c', self.SHAKER_CAL_CODE,
                                                  base64.b64encode(pickle.dumps(list(sys.path))).decode()] + args,
                                                 stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            except OSError as e:
                self._shaker_cal = None
                self.apply_seat_shaker()
                return 1, str(e)
            state['stage'] = 'running'
            return None
        code = state['proc'].poll()
        if code is None:
            return None
        self._shaker_cal = None
        text = ''
        try:
            from .seat_shaker_calrun import LOG
            with open(LOG) as f:
                text = ''.join(line for line in f if line.startswith(self.SHAKER_CAL_LINES))
        except OSError:
            pass
        self.apply_seat_shaker()                        # (takes up what was found, and starts the shaker again)
        return code, text.strip()

    def apply_shaker_calibration(self):
        """Set once what a finished calibration found (seat_shaker_cal.take_pending: the window's or the script's):
        each calibrated output's strength (the crossover is the calibration's while the user has not set one). They stay the user's to change."""
        from . import seat_shaker_cal as cal
        from .seat_shaker_hd import hd_candidates, pick_hd
        from .seat_shaker_process import node_ids, pad_ids
        model = self.model
        if model is None or not isinstance(cal.load().get('pending'), dict):
            return
        pending = cal.take_pending()
        if not pending:
            return
        logging.info("seat shaker: calibration of %s taken up: %s", pending.get('date'), pending)
        keys = {}
        try:
            for name, ids in pad_ids().items():
                keys[cal.key_of(*ids)] = 'pad:' + name
            candidate = pick_hd(hd_candidates())
            ids = node_ids(candidate['event']) if candidate and candidate['event'] else None
            if ids:
                keys[cal.key_of(*ids)] = 'hd'
        except Exception:
            logging.exception("seat shaker: naming the calibrated outputs")
        strengths = {keys[k]: v for k, v in (pending.get('strengths') or {}).items()
                     if k in keys and keys[k] in model.get_seat_shaker_outputs()}
        # (the first calibration whose response curve levels the actuators: a strength an older one set is taken back)
        strengths.update({keys[k]: 100 for k in pending.get('reset') or () if k in keys and keys[k] in model.get_seat_shaker_outputs()})
        if strengths:
            model.set_seat_shaker_output_strengths(strengths)
        # (the crossover is not written to the settings: the calibrated one is in effect while the user has not set one,
        # model.get_seat_shaker_crossover; one the user set stays theirs)
        source, value = model.seat_shaker_crossover_source()
        logging.info("seat shaker: crossover in effect %s Hz, from %s (calibration found %s Hz)", value, source, pending.get('crossover'))

    def seat_shaker_test(self, channel):
        """The Test button: a test signal on one audio channel (0 left, 1 right) through the shaker process: (True, "") or
        (False, reason): the shaker is off, the sound output is not chosen or not open (a key of TEST_REASONS)."""
        return self.seat_shaker.test_channel(channel)

    def seat_shaker_scan(self, chosen=None, keeper=None):
        """(options, lights) from one sysfs scan: the outputs to list and {output id: (colour, tooltip)}, each light
        green (open), amber (detected but not open) or grey (not connected), from sysfs and the process's reports;
        nothing is opened. ([], {}) on an error."""
        from .seat_shaker_process import output_scan
        try:
            model = self.model
            chosen = tuple(model.get_seat_shaker_outputs()) if chosen is None else tuple(chosen)
            return output_scan(chosen, bool(model.get_seat_shaker()), self.seat_shaker.output_states(),
                               keeper=keeper, now=time.monotonic())
        except Exception:
            logging.exception("seat shaker: reading the output lights")
            return [], {}

    def seat_shaker_lights(self, chosen=None):
        """{output id: (colour, tooltip)} (seat_shaker_scan's lights)."""
        return self.seat_shaker_scan(chosen)[1]

    def apply_seat_shaker(self):
        """The seat shaker's switch, pad and levels (FFB tab) to its process; the listener started or stopped where
        only the shaker needs it."""
        from .telemetry import NoLeds
        model = self.model
        self._name_first_pad()
        try:
            self.apply_shaker_calibration()
        except Exception:
            logging.exception("seat shaker: taking up the calibration")
        wanted = self._shaker_wanted()
        # (while a calibration runs the process is stopped: the run plays the controllers itself)
        self.seat_shaker.set_config(wanted and self._shaker_cal is None, model.get_seat_shaker_device(), model.get_seat_shaker_engine(),
                                    model.get_seat_shaker_traction(), model.get_seat_shaker_output(),
                                    model.get_seat_shaker_audio_device(), model.get_seat_shaker_outputs())
        self.seat_shaker.set_channels(*model.get_seat_shaker_channels())
        self.seat_shaker.set_crossover(model.get_seat_shaker_crossover())
        self.seat_shaker.set_system(model.get_seat_shaker_system())
        self.seat_shaker.set_strengths(model.get_seat_shaker_output_strengths())
        self.prune_shaker_holds()
        telemetry = self.telemetry
        if wanted and telemetry is None:
            self.apply_rev_leds()
        elif not wanted and telemetry is not None and isinstance(telemetry.leds, NoLeds) and not self.telemetry_learn \
                and not self._forward_targets and not self._countersteer_wanted():
            self.apply_rev_leds()           # it ran for the shaker alone

    def apply_countersteer_gear_guard(self):
        """Gear guard's switch, level and flip point (FFB tab, under the Countersteer switch) and the wheel's drive type to the engine."""
        self.ffb_engine.set_gear_guard(self.model.get_countersteer_gear_guard(), self.model.get_countersteer_gear_guard_level(),
                                       self.model.get_countersteer_wheel_drive(),
                                       None if self.model.get_countersteer_gear_flip_auto() else self.model.get_countersteer_gear_flip())

    def countersteer_delay(self):
        """The estimated delay (ffb_delay) next to the sliders that move it: {'gear': {ms, over, mark}, 'rbr_cut': {ms, over}}.
        The gear guard's is for the game playing or, between games, the last one seen; the RBR cut's for RBR, the only game
        it acts on. `mark`: the gear guard level where the estimate is at the soft limit, None if there's none."""
        from . import ffb_delay
        model, status = self.model, self.ffb_engine.status
        game = getattr(status, 'game', None)
        if game:
            self._delay_game = game
        game = getattr(self, '_delay_game', None) or 'acr'
        stored = self._wheel_entry() if self.device is not None else None
        result = (stored or {}).get('result') or {}
        wheel = {'drive': model.get_countersteer_wheel_drive(), 'fit_latency_ms': result.get('fit_latency_ms')}
        settings = {'gear_guard': model.get_countersteer_gear_guard(), 'gear_level': model.get_countersteer_gear_guard_level(),
                    'gear_flip': self.auto_gear_flip() if model.get_countersteer_gear_flip_auto() else model.get_countersteer_gear_flip(),
                    'friction_removal': bool(model.data.get('countersteer_friction_removal')),
                    'rbr_cut_hz': model.get_countersteer_rbr_cut(), 'fh_rate': getattr(status, 'rate', None) or None}
        gear = ffb_delay.estimated_total_ms(game, settings, wheel)
        cut = ffb_delay.estimated_total_ms('rbr', settings, wheel)
        return {'gear': {'ms': gear, 'over': ffb_delay.over_soft(gear), 'text': ffb_delay.text(gear),
                         'mark': ffb_delay.soft_level(game, settings, wheel)},
                'rbr_cut': {'ms': cut, 'over': ffb_delay.over_soft(cut), 'text': ffb_delay.text(cut)}}

    def apply_countersteer_linearity(self):
        """Richard Burns Rally's linearity (FFB tab, under the Countersteer switch) to the engine."""
        self.ffb_engine.set_linearity(self.model.get_countersteer_linearity())

    def apply_countersteer_dynamics(self):
        """The driver's virtual steering dynamics switches (column feel, local aligning spring, friction removal) to the engine."""
        self.ffb_engine.set_dynamics(*self.model.get_countersteer_dynamics())

    def apply_countersteer_fast_spin_relief(self):
        """Fast-spin relief (FFB tab) to the engine."""
        self.ffb_engine.set_fast_spin_relief(self.model.get_countersteer_fast_spin_relief())

    def apply_countersteer_lightness(self):
        """Forza Horizon's understeer lightness (FFB tab, under the Countersteer switch) to the engine."""
        self.ffb_engine.set_lightness(self.model.get_countersteer_lightness())

    def _countersteer_wanted(self):
        return self.device is not None and self.model.get_device() is self.device \
            and self.model.get_countersteer_ffb()

    def countersteer_view(self):
        """(light, text) for the FFB tab's Countersteer FFB row."""
        from .ffb_engine import status_text
        return status_text(self.ffb_engine.status, listening=self.telemetry is not None)

    def sensitivity_warning(self):
        """The warning for a steering sensitivity other than 50 while force feedback is in use (the switch on, or
        Countersteer FFB on), '' otherwise; logged once per change. The setting is left as the user made it."""
        from .ffb_dynamics import sensitivity_warning
        model = self.model
        if model is None:
            return ''
        data = model.data
        in_use = bool(data.get('ffb_enabled')) or bool(data.get('countersteer_ffb'))
        text = sensitivity_warning(data.get('sensitivity'), data.get('range')) if in_use else None
        key = (data.get('sensitivity'), data.get('range')) if text else None
        if key != getattr(self, '_sens_warned', None):
            self._sens_warned = key
            if text:
                logging.warning("Steering sensitivity %s: %s", data.get('sensitivity'), text)
        return _(text) if text else ''

    def countersteer_info(self):
        """(car text, wheel text) for the FFB tab's read-only lines: the learnt caster trail and scrub of the
        current car, and the driver's ffb_thermal when it has one; '' for what is not there."""
        props = self.ffb_engine.car_properties()
        car = ''
        if props is not None:
            car = _("Learnt for this car: caster trail %.0f mm, scrub radius %.0f mm") % (props[1] * 1000.0, props[2] * 1000.0)
        wheel = ''
        thermal = self.device.get_ffb_thermal() if self.device is not None else None
        if thermal is not None:
            mean, derating, gain = thermal
            wheel = (_("Wheel motor heat: {} % — easing the force to {} %").format(mean, gain) if derating
                     else _("Wheel motor heat: {} %").format(mean))
        # The driver's virtual steering dynamics (newer drivers): whether it sees a hand on the rim and the wheel's
        # friction as it re-identifies it
        extra = []
        hands = self.device.get_ffb_hands() if self.device is not None else None
        if hands is not None:
            extra.append(_("hands on") if hands[1] else _("hands off"))
        live = self.device.get_ffb_dyn_live() if self.device is not None else None
        if live is not None:
            if live[2] > 0.0:
                self._note_live_friction(live[0] / 1e4)
            extra.append(_("wheel friction {:.1f} %").format(live[0] / 100.0))
        note = getattr(self.ffb_engine, 'align_note', None)
        if note:
            extra.append(note)
        if extra:
            wheel = '; '.join(filter(None, [wheel] + extra))
        return car, wheel

    def countersteer_details(self):
        """The Countersteer FFB tab's read-only lines, {key: text} ('' for what is not known): the calibration,
        what is learnt for the current car (ratio, caster trail, scrub, impedance scale, power steering) and the
        wheel (motor heat, derating, hands, live friction, the aligning spring's note: all from countersteer_info())."""
        engine = self.ffb_engine
        car = ''
        props = engine.car_properties()
        if props is not None:
            model = getattr(engine, 'model', None)
            parts = []
            if model is not None:
                parts.append(_("steering ratio %.1f") % model.ratio)
            parts += [_("caster trail %.0f mm") % (props[1] * 1000.0), _("scrub radius %.0f mm") % (props[2] * 1000.0)]
            if model is not None:
                try:
                    parts.append(_("impedance scale %.2f") % model.impedance())
                except Exception:
                    pass
                from . import ffb_carprops
                if ffb_carprops.power_settings()[0] == 'off' or self.model.get_countersteer_power_class().split()[0] == 'off':
                    parts.append(_("power steering: off in the INI"))
                else:
                    parts.append(_("power steering: detected") if model.assist > 0.5 else _("power steering: absent"))
            car = ", ".join(parts)
        wheel = self.countersteer_info()[1]
        return {'calibration': self.wheel_calibration_text(), 'car': car, 'wheel': wheel,
                'sensitivity': self.sensitivity_warning()}

    def countersteer_one_to_one(self):
        """(mapping, text) for the FFB tab's "1:1 up to" row. In the 'real' mapping the text is the computed 1:1 point: REAL_KNEE of the
        usable limit, the user's override (usable limit setting) or else the one read off the stored calibration's torque curve, as a share
        of the wheel's peak and in Nm; worked out here from the same inputs the engine has, so it needs no drive."""
        mapping = self.model.get_countersteer_mapping()
        if mapping != 'real':
            return mapping, ''
        usb_id = getattr(self.device, 'usb_id', None)
        peak = wcal.stored_peak(self._wheel_peak_path(), usb_id) or wheel_torque.peak_nm(usb_id) or wheel_torque.DEFAULT_PEAK_NM
        override = self.model.get_countersteer_limit()
        entry = self._wheel_entry() if self.device is not None else None
        result = entry.get('result') if isinstance(entry, dict) else None
        if override:
            limit, src = wheel_torque.usable_limit(override / 100.0), _("from your usable limit override")
        else:
            auto = wheel_torque.limit_from_result(dict(result, correction=bool(entry.get('use')))) if isinstance(result, dict) else None
            limit, src = (auto, _("from the wheel calibration")) if auto is not None else (None, _("default: not calibrated"))
        limit = wheel_torque.usable_limit(limit)
        share = wheel_torque.REAL_KNEE * limit
        text = _("{auto}{share:.0f} % ({nm:.2f} Nm), {src}").format(
            auto='' if override else _("Auto: "), share=100.0 * share, nm=share * peak, src=src)
        return mapping, text

    def auto_gear_flip(self):
        """The Auto gear flip point, % (the stored calibration's measured backlash, else the default)."""
        from . import ffb_gear
        result = (self._wheel_entry() or {}).get('result') if self.device is not None else None
        value = result.get('gear_flip') if isinstance(result, dict) else None
        lo, hi = ffb_gear.GEAR_FLIP_RANGE
        return min(max(value, lo), hi) if isinstance(value, (int, float)) and not isinstance(value, bool) else ffb_gear.OVERALL_GEAR_FLIP

    def auto_damping_pct(self):
        """The Auto column damping the engine plays, % (None until it reports or when it is not Auto)."""
        values = getattr(self.ffb_engine, 'hand_force', lambda: None)()
        return values.get('damping_pct') if values and values.get('damping_auto') else None

    def countersteer_hand_force(self):
        """The FFB tab's hand-force line: the rim and car wheel the mapping uses now, each with its source, and the
        scale between them ('' before the engine reports). The game doesn't send the car's wheel size: never "detected"."""
        values = getattr(self.ffb_engine, 'hand_force', lambda: None)()
        if not values:
            return ''
        rim_src = {'profile': _("profile"), 'table': _("wheel table")}.get(values['rim_src'], _("default"))
        if values['car_src'] == 'profile':
            car_src = _("profile")
        elif values['car_src'] == 'class':
            car_src = _("Forza road car") if values.get('game') == 'forza-fh' else _("car class")
        else:
            car_src = _("Forza default") if values.get('game') == 'forza-fh' else _("default")
        text = _("Hand force: rim {rim:.0f} mm ({rim_src}), car wheel {car:.0f} mm ({car_src}), x {rho:.2f}").format(
            rim=values['rim_mm'], rim_src=rim_src, car=values['car_wheel_mm'], car_src=car_src, rho=values['rho'])
        if values.get('mapping') == 'real':
            src = {'override': _("set by you"), 'calibration': _("from the calibration")}.get(values.get('limit_src'), _("default"))
            text += "\n" + _("Usable limit {limit:.0f} % of the peak ({src}): 1:1 up to {knee:.2f} Nm, eased into the limit above").format(
                limit=100.0 * values['limit'], src=src, knee=values['knee_nm'])
            if values.get('one_to_one') is not None:
                text += "\n" + _("Played exactly 1:1: {share:.0f} % of the last drive").format(share=100.0 * values['one_to_one'])
        return text

    def _position_source(self, device):
        """For the engine: a callable giving the wheel's ABS_X (0..65535) now, None when it can't be read (see
        ffb_dynamics.position_source)."""
        from .ffb_dynamics import position_source
        return position_source(device)

    LIVE_FRICTION_STEP = 0.15           # the live friction must move this share from the one applied to be applied again

    def _note_live_friction(self, share):
        """The driver's re-identified friction (share of full scale, from enough samples): used by the friction
        compensation at the next correction written, and written again now when it moved and the wheel is free."""
        if not 0.0 < share <= 1.0:
            return
        self.live_friction = share
        applied = getattr(self, '_live_applied', None)
        if applied is not None and abs(share - applied) <= self.LIVE_FRICTION_STEP * applied:
            return
        entry = self._wheel_entry()
        if entry is not None and wcal.effective_friction_percent(entry)[0] and self._wheel_held() is None and self.calibration is None:
            self.apply_wheel_correction()

    def wheel_calibration_text(self):
        """The FFB tab's calibration line ("Calibrated 2026-10-30: dead zone ..."), for the web page too."""
        from .wheel_calibration import summary
        if self.calibration is not None:
            return _("Calibrating...")
        if not self._wheel_supported():
            return _("Not available with this driver")
        result = (self._wheel_entry() or {}).get('result') or {}
        if result:
            text = _("Calibrated {}: {}").format(str(result.get('date', ''))[:10], summary(result))
            candidate = (self._wheel_entry() or {}).get('candidate')
            if isinstance(candidate, dict):
                text += " " + _("A newer measurement ({}) was inconsistent with this one and is not applied: "
                                "recalibrate.").format(str(candidate.get('date', ''))[:10])
            return text
        return _("Not calibrated")

    def launch_options(self):
        """The Steam launch options that run a game with the shared-memory
        telemetry bridge: the host path of oversteer-run."""
        from .proxy.manager import in_flatpak
        candidates = []
        if in_flatpak():
            # app-path is the versioned deployment; 'current/active' is the
            # stable alias of the same files, so the string survives updates.
            app_files = None
            try:
                with open('/.flatpak-info') as f:
                    for line in f:
                        if line.startswith('app-path='):
                            app_files = line.split('=', 1)[1].strip()
            except OSError:
                pass
            if app_files:
                app_files = re.sub(r'/[^/]+/[^/]+/[0-9a-f]{16,}/files$', '/current/active/files', app_files)
                candidates.append(os.path.join(app_files, 'bin', 'oversteer-run'))
        else:
            candidates.append(os.path.join(os.path.dirname(os.path.abspath(sys.argv[0])), 'oversteer-run'))
            source_root = os.environ.get('MESON_SOURCE_ROOT')
            if source_root:
                candidates.append(os.path.join(source_root, 'data', 'telemetry', 'oversteer-run'))
            candidates.append(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'data', 'telemetry', 'oversteer-run'))
            candidates.append(shutil.which('oversteer-run') or '')
        for path in candidates:
            if path and (in_flatpak() or os.path.exists(path)):
                path = os.path.normpath(path)
                return '"{}" %command%'.format(path) if ' ' in path else '{} %command%'.format(path)
        return _("oversteer-run was not found: install Oversteer, or run it with scripts/run-dev.sh")

    def apply_rev_leds(self):
        """Start or stop the telemetry listener to match the model."""
        from .telemetry import Telemetry, NoLeds, AUTO, DEFAULT_PORT, LEGACY_PORT
        from .telemetry_view import listening_status, receiving_status, legacy_hint
        if self.telemetry is not None:
            self.telemetry.stop()
            self.telemetry = None
        self.telemetry_generation += 1
        leds = None
        if self.device is not None and self.model.get_rev_leds():
            leds = self.device.rev_leds()
            if leds.available():
                self.model.set_ffb_leds(False)        # the meter and the rev lights can't share the LEDs
                self.ui.set_ffb_leds(False)
            else:
                self.ui.set_rev_leds_status(_("no LEDs"))
                leds = None
        if leds is None:
            if not self.telemetry_learn and not self._forward_targets and not self._countersteer_wanted() \
                    and self.model.get_seat_shaker() is not True:
                if self.device is None or not self.model.get_rev_leds():
                    self.ui.set_rev_leds_status('')
                self.refresh_capture_status()
                return
            # "Learn from game telemetry": the listener runs for the learner alone
            leds = NoLeds()
            if self.shift_learner.db is None:
                self.update_learner_directory()
        self.telemetry_generation += 1
        generation = self.telemetry_generation

        shown = {'source': None, 'limiter': 0.0}

        def show():
            telemetry = self.telemetry
            if telemetry is None or generation != self.telemetry_generation:
                return
            locked = telemetry.locked
            if shown['source'] and telemetry.auto and locked is not None:
                text = receiving_status(locked[2], locked[0])
                if locked[0] == LEGACY_PORT:
                    text += '  ·  ' + legacy_hint()
            elif shown['source']:
                text = _("telemetry from {}").format(shown['source'])
            elif telemetry.auto:
                text = listening_status(telemetry.listening, telemetry.busy)
                if telemetry.legacy_heard:
                    text += '  ·  ' + legacy_hint()
            elif telemetry.elsewhere:
                text = _("telemetry arrives on UDP {0}, not {1}: choose Auto or set the port here to {0}, or set "
                         "the game to {1}").format(telemetry.other_port, telemetry.port)
            elif telemetry.elsewhere is False and telemetry.port == DEFAULT_PORT:
                text = _("waiting for telemetry on UDP {} (games set up for 5300 need the new port)").format(
                    telemetry.port)
            else:
                text = _("waiting for telemetry on UDP {}").format(telemetry.port)
            if shown['source'] and self.model.get_rev_leds_launch() and \
                    (self.model.get_rev_leds_learnt() or self.model.get_rev_leds_shift_unit() != 'rpm'):
                text += '  ·  ' + (_("limiter {} rpm (from the launch)").format(int(round(shown['limiter'])))
                                   if shown['limiter'] else _("launch to learn the limiter"))
            self.ui.set_rev_leds_status(text)

        def status(source):
            shown['source'] = source
            if not source:
                shown['limiter'] = 0.0          # the listener forgets it when telemetry stops
            self.ui.safe_call(show)

        def limiter(rpm):
            shown['limiter'] = rpm
            self.ui.safe_call(show)
        port = AUTO if self.model.get_rev_leds_port_auto() else (self.model.get_rev_leds_port() or DEFAULT_PORT)
        def rbr_car(key, name, provisional):
            self.ui.safe_call(self.apply_rbr_auto_range, key, name)
        self.telemetry = Telemetry(leds, port, on_status=status, on_rbr_car=rbr_car,
                                   inputs=lambda: self.launch_inputs, on_limiter=limiter,
                                   learner=self.shift_learner, use_learnt=self.model.get_rev_leds_learnt(),
                                   **self._shift_kwargs())
        self.telemetry.recorder = self.telemetry_recorder
        self.telemetry.ffb = self.ffb_engine
        self.telemetry.shaker = self.seat_shaker
        if self.telemetry_recorder is not None and not self.telemetry.auto:
            self.telemetry_recorder.port = self.telemetry.port   # Auto: each packet brings its port
        self.telemetry_status = show
        if self.telemetry.start():
            self.telemetry.forwarder.set_targets(self._forward_targets)
            if self.telemetry.auto:
                self.ui.set_rev_leds_status(listening_status(self.telemetry.listening, self.telemetry.busy))
            else:
                self.ui.set_rev_leds_status(_("waiting for telemetry on UDP {}").format(self.telemetry.port))
        elif self.telemetry.auto:
            self.ui.set_rev_leds_status(listening_status([], self.telemetry.busy))
            self.telemetry = None
        elif self.telemetry.port == LEGACY_PORT:
            # Forza Horizon 6 binds its own socket in 5200-5300
            self.ui.set_rev_leds_status(_("port {} in use (Forza Horizon 6 may hold it): use {}").format(
                LEGACY_PORT, DEFAULT_PORT))
            self.telemetry = None
        else:
            self.ui.set_rev_leds_status(_("port {} in use").format(self.telemetry.port))
            self.telemetry = None
        self.refresh_capture_status()

    PEDAL_BOX = {ecodes.ABS_Y: 'clutch', ecodes.ABS_Z: 'accelerator', ecodes.ABS_RZ: 'brakes'}

    def update_pedals(self, mask=None):
        """Re-read which end of each pedal axis means 'released'. `mask` is
        the invert_pedals value about to be written, so events arriving
        while the driver catches up are read the new way."""
        self.pedal_axes = self.device.pedal_axes(mask) if self.device is not None else {}
        if self.pedal_axes and self.model is not None and self.model.get_device() is self.device:
            # The input device may have opened only now (proxy restarting,
            # ACL not yet applied): pick up responses the model couldn't
            # resolve and write the ones a profile set that never got out.
            self.model.refresh_pedal_responses()
        # Which bit each box flips depends on the wheel: the pedal shown as
        # the clutch is not always the axis the driver calls the clutch.
        self.ui.set_pedal_bits({name: (self.pedal_axes[code][2] if code in self.pedal_axes else None)
                                for code, name in self.PEDAL_BOX.items()})
        # The driver re-emits the axes when the setting changes and the
        # value takes a moment to come back through a proxy; redraw once it
        # has, so the bars are right without touching anything.
        GLib.timeout_add(250, self.redraw_inputs)

    def redraw_inputs(self):
        """Draw the pedal and handbrake bars from where the axes are now."""
        if self.device is None:
            return False
        setters = {ecodes.ABS_Z: self.ui.set_accelerator_input,
                   ecodes.ABS_RZ: self.ui.set_brakes_input,
                   ecodes.ABS_Y: self.ui.set_clutch_input}
        for code, value in self.device.pedal_values().items():
            axis = self.pedal_axes.get(code)
            if axis is not None and code in setters:
                setters[code](self._axis_fraction(axis, value))
        hb = self.handbrake_display
        if hb is not None:
            value = self.device.axis_value(hb.code)
            if value is not None:
                self.ui.set_handbrake_input(hb.update(value))
        return False

    LAUNCH_PEDAL = {ecodes.ABS_Y: 'clutch', ecodes.ABS_Z: 'throttle'}

    @staticmethod
    def _pressed_fraction(axis, value):
        """How far a pedal is pressed, 0 released to 1 floored, whichever
        way its axis runs."""
        released, pressed = axis[0], axis[1]
        if pressed == released:
            return 0.0
        return min(1.0, max(0.0, (value - released) / (pressed - released)))

    @staticmethod
    def _axis_fraction(axis, value):
        """Where a reading sits in its axis, 0 at the bottom to 1 at the
        top. The bars show the axis as the game receives it, not the
        pedal's position: that is what makes a pedal reading backwards
        visible instead of hiding it behind a flipped display."""
        low, high = min(axis[0], axis[1]), max(axis[0], axis[1])
        span = high - low
        if span == 0:
            return 0.0
        return min(1.0, max(0.0, (value - low) / span))

    def _proxied_handbrake(self):
        """(proxy id, source key, from code, inverted) for the handbrake a
        proxy folds into this wheel, or None when there is no proxy: only
        then can Oversteer change the direction games see.

        The spec says what to do with the axis; 'auto' is resolved by the
        daemon at attach and reported in its status, so an older daemon
        just means the box starts unticked until it is set explicitly."""
        if self.device is None:
            return None
        try:
            from .proxy.manager import ProxyManager
            status = ProxyManager.read_status() or {}
        except Exception:
            return None
        proxy = next((p for p in status.get('proxies', [])
                      if self.device.dev_name in p.get('sources', {}).values()), None)
        if proxy is None or not any(k.startswith('handbrake') for k in proxy.get('sources', {})):
            return None
        spec = self._load_combined_spec()
        if spec is None:
            return None
        for mapping in spec.mappings:
            if not str(mapping.source).startswith('handbrake') or mapping.to_type != ecodes.EV_ABS:
                continue
            if mapping.invert in (True, False):
                inverted = bool(mapping.invert)
            else:
                reported = (proxy.get('inverted_axes') or {}).get(
                    '{}:{}'.format(mapping.source, mapping.from_code))
                inverted = bool(reported)
            return (proxy['id'], mapping.source, mapping.from_code, inverted)
        return None

    def update_handbrake(self):
        """Show the handbrake column when the selected device has one.
        Re-checked as proxies come and go: the axis lives on the virtual
        device a proxy presents, which appears, changes and disappears
        while Oversteer runs."""
        self.update_shift_buttons()
        axis = self.device.handbrake_axis() if self.device is not None else None
        proxied = self._proxied_handbrake()
        if proxied is not None:
            self._resend_handbrake_calibration(proxied)
        state = proxied[3] if proxied is not None else None
        if axis == self.handbrake_axis and state == self.handbrake_invert:
            return
        if axis != self.handbrake_axis:
            # A new node or axis (proxy restart, other device): what was
            # learnt about the old one's travel does not carry over
            self.handbrake_display = HandbrakeDisplay.for_axis(axis)
        self.handbrake_axis = axis
        if axis is None:
            self.launch_inputs['handbrake'] = None     # none fitted: clutch and throttle make the launch
        self.handbrake_invert = state
        self.ui.set_handbrake_visible(axis is not None)
        self.ui.set_handbrake_invert(state)

    def update_shift_buttons(self):
        """Which key codes of the wheel Oversteer reads are shifter gears,
        the sequential plate or paddles: from the combined device's spec,
        re-read as proxies come and go."""
        from .proxy.equipment import shift_button_kinds
        from . import wheel_ids as wid
        spec = self._load_combined_spec()
        wheel = spec.sources.get('wheel') if spec is not None else None
        if wheel is not None:
            logitech = wheel.vendor == int(wid.VENDOR_LOGITECH, 16)
        else:
            logitech = self.device is not None and self.device.vendor_id == wid.VENDOR_LOGITECH
        self.shift_buttons = shift_button_kinds(spec, logitech)

    def set_handbrake_invert(self, state):
        """Override the direction the proxy gives the handbrake. The spec
        lives in /etc, so this reinstalls the combined device through
        pkexec, off the GTK thread like the Devices tab does."""
        from .proxy import install
        from .proxy.manager import user_dir
        import tempfile
        proxied = self._proxied_handbrake()
        spec = self._load_combined_spec()
        if proxied is None or spec is None or self.combine_busy:
            self.ui.set_handbrake_invert(self.handbrake_invert)
            return
        changed = False
        for mapping in spec.mappings:
            if mapping.source == proxied[1] and mapping.from_code == proxied[2]:
                mapping.invert = bool(state)
                changed = True
        if not changed:
            self.ui.set_handbrake_invert(self.handbrake_invert)
            return
        if not self._confirm_wine_running():
            self.ui.set_handbrake_invert(self.handbrake_invert)
            return
        os.makedirs(user_dir(), 0o700, exist_ok=True)
        candidate = tempfile.mkdtemp(prefix='.candidate-', dir=user_dir())
        spec.save(os.path.join(candidate, spec.id + '.json'))
        self.combine_busy = True
        self.ui.set_combine_busy(True, _("Applying…"))

        def work():
            try:
                code = install.install(spec_dirs=[candidate])
            except Exception:
                logging.exception("handbrake invert")
                code = -1
            self.ui.safe_call(self._combine_done, code, candidate, [spec])

        Thread(target=work, daemon=True).start()

    CALIBRATE_SECONDS = 5.0
    CALIBRATE_SETTLE = 0.6          # the proxy notices a changed calibration file within a quarter second

    def _handbrake_source_range(self, proxied):
        """((min, max) or None, reason or None): the range the handbrake
        source declares, from the proxy's status, or read from its device
        node when an older daemon does not publish it. The reason says
        which lookup failed."""
        from .proxy.manager import ProxyManager
        status = ProxyManager.read_status() or {}
        proxy = next((p for p in status.get('proxies', []) if p['id'] == proxied[0]), None)
        if proxy is None:
            return None, _("the proxy service does not report the combined device")
        axes = proxy.get('source_axes') or {}
        found = axes.get('{}:{}'.format(proxied[1], proxied[2]))
        if found:
            return tuple(found), None
        path = (proxy.get('sources') or {}).get(proxied[1])
        try:
            from evdev import InputDevice
            info = InputDevice(path).absinfo(proxied[2])
            return (info.min, info.max), None
        except Exception as e:
            logging.debug("handbrake source range: %s", e)
            return None, _("the proxy status has no range for it and its device node could not be read ({})").format(e)

    def _handbrake_status(self, proxied):
        from .proxy.manager import ProxyManager
        status = ProxyManager.read_status() or {}
        return next((p for p in status.get('proxies', []) if p['id'] == proxied[0]), None)

    def _handbrake_calibration_check(self, runtime_only):
        """(refusal or None, context). The window's button is also usable
        without the run-time channel (it reinstalls); the web page is not."""
        from .proxy.manager import wine_running
        proxied = self._proxied_handbrake()
        spec = self._load_combined_spec()
        axis = self.handbrake_axis
        if proxied is None or spec is None or axis is None or self.device is None:
            return _("The handbrake is not on the combined device."), None
        if self.combine_busy:
            return _("The combined device is being changed."), None
        if getattr(self, 'hb_cal', None) is not None:
            return _("The handbrake is being calibrated."), None
        if wine_running():
            return _("A game is running under Wine or Proton. Close it first."), None
        proxy = self._handbrake_status(proxied)
        # a daemon that predates the run-time channel is running: it needs the one-time update first
        needs_update = proxy is not None and not proxy.get('runtime_calibration')
        if needs_update and runtime_only:
            return _("The combined device needs a one-time update from the window (Calibrate under the handbrake bar) before the handbrake can be calibrated here."), None
        mapping = next((m for m in spec.mappings if m.source == proxied[1]
                        and m.from_code == proxied[2]), None)
        source_range = None
        if not needs_update:           # the updated daemon publishes it; an old one hides the node from us
            source_range, why = self._handbrake_source_range(proxied)
            if source_range is None:
                return _("Could not read the handbrake's range: {}. Restart the combined device once and try again.").format(why), None
        if mapping is None:
            return _("The handbrake's mapping is not in the combined device."), None
        live = proxy is not None and bool(proxy.get('runtime_calibration'))
        if runtime_only and not live:
            return _("The proxy service is not running."), None
        return None, {'proxied': proxied, 'spec': spec, 'axis': axis, 'range': source_range,
                      'mapping': mapping, 'live': live, 'needs_update': needs_update}

    def handbrake_calibration_state(self):
        """For the web page: whether the handbrake can be calibrated, the
        live axis and the last result."""
        if self.handbrake_axis is None:
            return None
        cal = getattr(self, 'hb_cal', None)
        out = {'ready': False, 'running': cal is not None, 'live': 0.0,
               'message': getattr(self, 'hb_cal_message', None), 'reason': None}
        if cal is not None:
            out['live'] = cal['live']
            out['ready'] = False
            return out
        reason, ctx = self._handbrake_calibration_check(True)
        out['ready'] = ctx is not None
        out['reason'] = reason
        hb = self.handbrake_display
        out['live'] = hb.shown if hb is not None else 0.0
        return out

    def handbrake_calibration_begin(self, gtk=False):
        """Start sampling the virtual axis. Returns a refusal text or None.
        The window ends it by itself after CALIBRATE_SECONDS; the web page
        says when with handbrake_calibration_finish."""
        reason, ctx = self._handbrake_calibration_check(not gtk)
        if reason:
            return reason
        code, out_min, out_max = ctx['axis']
        # the proxy passes the axis through raw while the travel is measured, then takes the new one
        if ctx['live']:
            try:
                self._push_handbrake_calibration(ctx['proxied'][0], ctx['spec'], calibrating=ctx['mapping'])
            except OSError as e:
                return _("Could not reach the proxy: {}").format(e.strerror or e)
        cal = dict(ctx, samples=[], start=time.monotonic() + self.CALIBRATE_SETTLE, live=0.0, gtk=gtk, raw=ctx['live'])
        self.hb_cal = cal
        self.hb_cal_message = None

        def tick():
            if getattr(self, 'hb_cal', None) is not cal:
                return False
            value = self.device.axis_value(code)
            if value is not None and time.monotonic() >= cal['start']:
                cal['samples'].append((time.monotonic() - cal['start'], value))
                cal['live'] = min(1.0, max(0.0, (value - out_min) / float(out_max - out_min)))
            # the web page can wait for Done; nobody who walked away leaves it sampling
            if time.monotonic() - cal['start'] > (self.CALIBRATE_SECONDS if gtk else 60.0):
                cal['expired'] = True
                if gtk:
                    return False
                self.hb_cal = None
                self.hb_cal_message = _("Handbrake calibration timed out.")
                self._restore_handbrake(cal)
                return False
            return True
        cal['timer'] = GLib.timeout_add(20, tick)
        return None

    def handbrake_calibration_cancel(self):
        cal = getattr(self, 'hb_cal', None)
        if cal is not None:
            if not cal.get('expired'):
                GLib.source_remove(cal['timer'])
            self.hb_cal = None
            self._restore_handbrake(cal)
        self.hb_cal_message = None
        return None

    def _restore_handbrake(self, cal):
        """Back to the calibration the spec holds (or none)."""
        if cal.get('raw'):
            try:
                self._push_handbrake_calibration(cal['proxied'][0], cal['spec'])
            except OSError as e:
                logging.warning("handbrake calibration restore: %s", e)

    def handbrake_calibration_finish(self, wait_for_install=False):
        """Learn from the samples and apply. Returns an error text or None;
        the result is in hb_cal_message."""
        cal = getattr(self, 'hb_cal', None)
        if cal is None:
            return _("The handbrake is not being calibrated.")
        if not cal.get('expired'):
            GLib.source_remove(cal['timer'])
        self.hb_cal = None
        code, out_min, out_max = cal['axis']
        proxied, mapping, spec = cal['proxied'], cal['mapping'], cal['spec']
        src_min, src_max = cal['range']
        duration = time.monotonic() - cal['start'] if not cal['gtk'] else self.CALIBRATE_SECONDS
        # raw: the axis was the sensor's own range, whatever the spec held
        current = (mapping.low, mapping.high, mapping.dead) if mapping.low is not None and not cal['raw'] else None
        try:
            if duration < 2.0:
                raise hbcal.CalibrationError(_("Pull the handbrake first, then press Done."))
            low, high = hbcal.learn(cal['samples'], duration, proxied[3],
                    src_min, src_max, out_min, out_max, current)
        except hbcal.CalibrationError as e:
            self._restore_handbrake(cal)
            return str(e)
        span = float(src_max - src_min)
        rest, full = (high, low) if proxied[3] else (low, high)
        text = _("Rest {rest:.1f} %, full pull {full:.1f} % of the sensor's range.").format(
                rest=100 * (rest - src_min) / span, full=100 * (full - src_min) / span)
        if not cal['live']:
            if not self.ui.confirmation_dialog(text + "\n" + _("Apply? This reinstalls the combined device "
                    "and asks for the administrator password.")):
                return None
            mapping.low, mapping.high = float(low), float(high)
            self.hb_cal_message = text
            self._install_spec(spec, "handbrake calibration")
            return None
        mapping.low, mapping.high = float(low), float(high)
        try:
            self._push_handbrake_calibration(proxied[0], spec)
            spec.save(self._combined_spec_path())      # kept: re-sent when the service restarts, installed with the next reinstall
        except OSError as e:
            logging.warning("handbrake calibration: %s", e)
            return _("Could not hand the calibration to the proxy: {}").format(e.strerror or e)
        # what the bar learnt about the old travel does not apply any more
        self.handbrake_display = HandbrakeDisplay.for_axis(cal['axis'])
        self.hb_cal_message = text
        return None

    def _push_handbrake_calibration(self, proxy_id, spec, calibrating=None):
        """Send every calibrated mapping of the combined spec to the running
        proxy (proxy.calibration); `calibrating` is the mapping to have
        passed through raw instead."""
        from .proxy import calibration
        entries = {'{}:{}'.format(m.source, m.from_code): {'low': m.low, 'high': m.high, 'dead': m.dead}
                   for m in spec.mappings if m.low is not None}
        if calibrating is not None:
            entries['{}:{}'.format(calibrating.source, calibrating.from_code)] = {'calibrating': True}
        calibration.write(proxy_id, entries)

    def _resend_handbrake_calibration(self, proxied):
        """Whenever the running proxy's status lacks (or differs from) the
        stored calibration, send it: a restarted service has forgotten the
        run-time one. Status file read only; called from the combine tick."""
        if getattr(self, 'hb_cal', None) is not None or self.combine_busy:
            return              # a calibration in progress owns the file
        spec = self._load_combined_spec()
        if spec is None or not any(m.low is not None for m in spec.mappings):
            return
        from .proxy import calibration
        from .proxy.manager import ProxyManager
        status = ProxyManager.read_status() or {}
        proxy = next((p for p in status.get('proxies', []) if p['id'] == proxied[0]), None)
        if proxy is None or not proxy.get('runtime_calibration'):
            return
        wanted = {'{}:{}'.format(m.source, m.from_code): {'low': m.low, 'high': m.high, 'dead': m.dead}
                  for m in spec.mappings if m.low is not None}
        if not calibration.stale(proxy.get('calibration'), wanted):
            return
        try:
            self._push_handbrake_calibration(proxied[0], spec)
        except OSError as e:
            logging.debug("handbrake calibration resend: %s", e)

    def calibrate_handbrake(self):
        """The Calibrate button: guide the user through five seconds of
        sampling, then apply (at run time when the service supports it)."""
        reason, ctx = self._handbrake_calibration_check(False)
        if reason:
            self.ui.error_dialog(_("Cannot calibrate the handbrake."), reason)
            return
        if ctx['needs_update']:
            self._update_for_handbrake_calibration(ctx['spec'])
            return
        if not self.ui.confirmation_dialog(_("Release the handbrake. When you press OK, "
                "pull it fully and release it again within five seconds.")):
            return
        reason = self.handbrake_calibration_begin(gtk=True)
        if reason:
            self.ui.error_dialog(_("Cannot calibrate the handbrake."), reason)
            return
        notice = self.ui.handbrake_progress_dialog(_("Release, pull fully, release…"),
                _("Sampling for five seconds."))

        def finish():
            notice.destroy()
            error = self.handbrake_calibration_finish()
            if error:
                self.ui.error_dialog(_("Handbrake calibration failed."), error)
            elif self.hb_cal_message:
                self.ui.info_dialog(_("Handbrake calibrated."), self.hb_cal_message)
            return False
        GLib.timeout_add(int((self.CALIBRATE_SECONDS + self.CALIBRATE_SETTLE) * 1000) + 100, finish)

    UPDATE_WAIT = 20.0              # seconds for the restarted daemon to publish its status

    def _update_for_handbrake_calibration(self, spec):
        """The running daemon predates run-time calibration: reinstall the
        combined device once (pkexec), wait for the new daemon's status,
        then carry on with the calibration."""
        from .proxy import install
        from .proxy.manager import ProxyManager, user_dir
        import tempfile
        if not self.ui.confirmation_dialog(_("The combined device needs a one-time update to calibrate the handbrake "
                "(password prompt, restarts it once; no game may be running).")):
            return
        os.makedirs(user_dir(), 0o700, exist_ok=True)
        candidate = tempfile.mkdtemp(prefix='.candidate-', dir=user_dir())
        spec.save(os.path.join(candidate, spec.id + '.json'))
        self.combine_busy = True
        self.ui.set_combine_busy(True, _("Updating…"))
        proxy_id = self._proxied_handbrake()[0]

        def work():
            ready = False
            try:
                code = install.install(spec_dirs=[candidate])
            except Exception:
                logging.exception("handbrake calibration update")
                code = -1
            if code == 0:
                deadline = time.monotonic() + self.UPDATE_WAIT
                while time.monotonic() < deadline and not ready:
                    status = ProxyManager.read_status() or {}
                    proxy = next((p for p in status.get('proxies', []) if p['id'] == proxy_id), None)
                    ready = bool(proxy and proxy.get('runtime_calibration') and proxy.get('source_axes'))
                    if not ready:
                        time.sleep(0.25)
            self.ui.safe_call(self._handbrake_update_done, code, candidate, spec, ready)

        Thread(target=work, daemon=True).start()

    def _handbrake_update_done(self, code, candidate, spec, ready):
        self._combine_done(code, candidate, [spec])
        if code != 0:
            return
        if not ready:
            self.ui.error_dialog(_("Cannot calibrate the handbrake."),
                    _("The updated combined device did not report its status in time. Try Calibrate again in a moment."))
            return
        self.calibrate_handbrake()

    def _install_spec(self, spec, what):
        """Write `spec` as a candidate and reinstall through pkexec."""
        from .proxy import install
        from .proxy.manager import user_dir
        import tempfile
        os.makedirs(user_dir(), 0o700, exist_ok=True)
        candidate = tempfile.mkdtemp(prefix='.candidate-', dir=user_dir())
        spec.save(os.path.join(candidate, spec.id + '.json'))
        self.combine_busy = True
        self.ui.set_combine_busy(True, _("Applying…"))

        def work():
            try:
                code = install.install(spec_dirs=[candidate])
            except Exception:
                logging.exception(what)
                code = -1
            self.ui.safe_call(self._combine_done, code, candidate, [spec])

        Thread(target=work, daemon=True).start()

    def update_learner_directory(self):
        """Cars are learnt per Oversteer profile: a rally profile and a
        circuit one each keep their own."""
        profile = self.model.get_profile()
        name = os.path.splitext(os.path.basename(profile))[0] if profile else '_no_profile'
        if self.shift_learner.db is None:
            from xdg.BaseDirectory import save_data_path
            try:
                self.shift_learner.open(os.path.join(save_data_path('oversteer'), 'telemetry.db'))
            except Exception as e:
                logging.warning("telemetry database: %s", e)
        if name != self.shift_learner.profile:
            self.shift_learner.set_profile(name)
            self.ui.safe_call(self.refresh_telemetry_cars)

    def on_quit(self):
        self._forward_stop.set()
        self.ffb_engine.stop()              # the game's force feedback back before anything else
        if getattr(self, '_wheel_retry', None) is not None:
            GLib.source_remove(self._wheel_retry)
            self._wheel_retry = None
        self.seat_shaker.stop()
        self.cancel_calibration(wait=1.5)       # its finally puts the wheel back (force 0, game force on)
        if self.test is not None:
            try:
                self.test.stop()    # a running test leaves the wheel at 900 / 100 / 0
            except Exception:
                logging.exception("restoring the wheel at quit")
            self._release_test_wheel()
        if self.telemetry_web is not None:
            self.telemetry_web.stop()
            self.telemetry_web = None
        if self.telemetry_recorder is not None:
            if self.telemetry is not None:
                self.telemetry.recorder = None
            self.telemetry_recorder.close()
            self.telemetry_recorder = None
        self.shift_learner.save()

    # -- learning without rev lights, the web page and recording (app preferences) --

    def _telemetry_preferences(self):
        from .telemetry_view import PREFERENCES
        return {name: getattr(self, name) for name, _key, _default in PREFERENCES}

    def set_telemetry_learn(self, state):
        if bool(state) != self.telemetry_learn:
            self.telemetry_learn = bool(state)
            self.save_preferences()
            self.apply_rev_leds()

    def _forward_held(self):
        """The ports the listener holds (what a forward target on this computer must not use)."""
        from .telemetry import held_ports
        telemetry = self.telemetry
        if telemetry is not None:
            return held_ports(telemetry.auto, telemetry.port)
        if self.model.get_rev_leds_port_auto():
            return held_ports(True, None)
        return held_ports(False, self.model.get_rev_leds_port() or 5310)

    def _resolve_forward(self):
        """The saved "Forward to" text, resolved off the GUI thread (a failed lookup is retried every 60 s)."""
        from .telemetry import forward_items
        items, error = forward_items(self.telemetry_forward)
        if error:
            logging.warning("telemetry: forwarding is off, the saved \"Forward to\" is invalid: %s", error)
            items = []
        self._forward_start(self.telemetry_forward, items, save=False, retry=True)

    def _forward_start(self, text, items, save, retry=False):
        """Look the targets up: an IP-only list at once, host names in a daemon thread. A newer call
        (the generation) discards the answer of an older, slower lookup."""
        from .telemetry import resolve_forward, is_ip_literal
        self._forward_gen += 1
        generation = self._forward_gen
        listening = self._forward_held()
        if not items:
            self._forward_done(generation, text, [], None, save)
        elif all(is_ip_literal(host) for host, _port in items):
            targets, error = resolve_forward(items, listening)
            self._forward_done(generation, text, targets, error, save)
        else:
            def work():
                shown = False
                while True:
                    targets, error = resolve_forward(items, listening)
                    if not error or not retry or generation != self._forward_gen:
                        break
                    logging.warning("telemetry: forwarding: %s (trying again in 60 s)", error)
                    if not shown:                 # the box shows why, once the window exists
                        shown = True
                        GLib.idle_add(self._forward_done, generation, text, [], error, save)
                    self._forward_stop.wait(60.0)
                    if generation != self._forward_gen or self._forward_stop.is_set():
                        return
                GLib.idle_add(self._forward_done, generation, text, targets, error, save)   # GUI thread only
            threading.Thread(target=work, name='forward-resolve', daemon=True).start()
        return None

    def _forward_done(self, generation, text, targets, error, save):
        """The lookup's answer, on the GUI thread; ignored when a newer entry has superseded it."""
        if generation != self._forward_gen:
            return False
        ui = getattr(self, 'ui', None)
        if error:
            if ui is not None:
                ui.show_forward_error(error)
            return False
        if ui is not None:
            ui.show_forward_error(None)
        was = bool(self._forward_targets)
        self.telemetry_forward = self._forward_resolved = text
        self._forward_targets = targets
        if save:
            self.save_preferences()
        if ui is None:
            return False
        if bool(targets) != was:
            self.apply_rev_leds()           # forwarding alone runs the listener
        elif self.telemetry is not None:
            self.telemetry.forwarder.set_targets(targets)
        return False

    def set_telemetry_forward(self, text):
        """The "Forward to" text of the Telemetry tab. Returns the syntax error, or None; the
        lookup and the loop check then go on in the background and show their error on the box
        (show_forward_error). An invalid text is not kept."""
        from .telemetry import forward_items
        text = (text or '').strip()
        if text == self._forward_resolved:
            self._forward_gen += 1                # the live targets stand: a lookup of another text still in flight is dropped
            ui = getattr(self, 'ui', None)
            if ui is not None:
                ui.show_forward_error(None)
            return None
        items, error = forward_items(text)
        if error:
            return error
        self._forward_start(text, items, save=True)
        return None

    def set_telemetry_web(self, on=None, port=None, bind=None):
        changed = False
        for name, value in (('telemetry_web_on', on), ('telemetry_web_port', port), ('telemetry_web_bind', bind)):
            if value is not None and getattr(self, name) != value:
                setattr(self, name, value)
                changed = True
        if changed:
            self.save_preferences()
            self.apply_telemetry_web()

    def set_telemetry_web_control(self, on):
        """Allow (or stop allowing) wheel settings to be changed from the web page."""
        if bool(on) == self.telemetry_web_control:
            return
        self.telemetry_web_control = bool(on)
        if on and not self.web_token:
            self.web_token = secrets.token_urlsafe(12)
        self.save_preferences()
        self.refresh_web_status()

    def new_web_token(self):
        """A new pairing code: browsers paired with the old one are unpaired."""
        self.web_token = secrets.token_urlsafe(12)
        self.save_preferences()
        self.refresh_web_status()

    def refresh_web_controls(self, generation):
        """Timer while the web page is served: what only the device can say, for its Controls and FFB tabs."""
        if generation != self.web_generation or self.telemetry_web is None or self.web_controls is None:
            return False
        self.web_controls.refresh()
        return True

    def apply_telemetry_web(self):
        """Start or stop the web page to match the preferences."""
        from .telemetry_web import TelemetryWeb, find_page, live_dict
        from .web_controls import Bridge
        self.web_generation += 1                 # ends the last server's refresh timer
        if self.telemetry_web is not None:
            self.telemetry_web.stop()
            self.telemetry_web = None
        error = None
        if self.telemetry_web_on:
            if self.shift_learner.db is None:
                self.update_learner_directory()
            log = self.shift_learner.log
            if self.web_controls is None:
                self.web_controls = Bridge(self, GLib.idle_add)
            web = TelemetryWeb(port=self.telemetry_web_port, bind=self.telemetry_web_bind,
                               live=lambda: live_dict(self.telemetry),
                               reader_path=log.path if log is not None else None,
                               profile=lambda: self.shift_learner.profile, status=self._web_status,
                               learner=self.shift_learner, page=find_page(self.app.datadir),
                               version=self.app.version, control=self.web_controls)
            if web.start():
                self.telemetry_web = web
                self.web_controls.refresh()
                GLib.timeout_add_seconds(2, self.refresh_web_controls, self.web_generation)
            else:
                error = web.error
        self.refresh_web_status(error)

    def set_diagnostics_debug(self, on):
        if bool(on) != self.diagnostics_debug:
            self.diagnostics_debug = bool(on)
            self.save_preferences()
            diagnostics.set_debug(self.diagnostics_debug)

    def refresh_diagnostics_status(self):
        folder = diagnostics.log_dir()
        try:
            logs = sum(os.path.getsize(p) for p in diagnostics.log_files(folder))
        except OSError:
            logs = 0
        bundle = diagnostics.bundle_size(self.capture_folder(), logs=diagnostics.log_files(folder))
        self.ui.set_diagnostics_status(_("{}\nLogs: {}. A bundle holds up to about {}.").format(
            folder, diagnostics.human_size(logs), diagnostics.human_size(bundle)))

    def open_log_folder(self):
        folder = diagnostics.log_dir()
        os.makedirs(folder, exist_ok=True)
        self.ui.open_folder(folder)

    def save_diagnostics_bundle(self):
        path = self.ui.file_chooser(_('Save the diagnostics bundle'), 'save', diagnostics.default_bundle_name())
        if not path:
            return
        try:
            count = diagnostics.make_bundle(path, self.app.version, self.capture_folder(),
                                            os.path.join(self.config_path, 'config.ini'))
        except OSError as e:
            self.ui.error_dialog(_("Can't write the bundle"), str(e))
            return
        self.ui.info_dialog(_("Diagnostics bundle saved"), _("{} files in {}.").format(count, path))

    def install_beamng_mod(self):
        """The Telemetry tab's "Install the Countersteer mod for BeamNG": into every BeamNG user folder found; where
        none can be reached (a sandbox, a game not started yet) the zip can be saved to put there by hand."""
        ui = self.ui
        ui.set_beamng_install_busy(True)

        def work():
            try:
                report = beamng_mod.install()
            except Exception:
                logging.exception("beamng mod install")
                report = {'results': [], 'version': None, 'error': _("The install failed; the log has the details.")}
            GLib.idle_add(self._beamng_install_done, report)
        threading.Thread(target=work, name='beamng-install', daemon=True).start()

    def _beamng_install_done(self, report):
        self.ui.set_beamng_install_busy(False)
        text = beamng_mod.summary(report)
        if report['error']:
            logging.info("beamng mod: %s", text)
            if report['version'] is None:
                self.ui.error_dialog(_("Can't install the BeamNG mod"), text)
                return False
            self.ui.info_dialog(_("The BeamNG mod was not installed"), text)
            path = self.ui.file_chooser(_('Save the BeamNG mod'), 'save', beamng_mod.ZIP_NAME)
            if path:
                try:
                    with open(path, 'wb') as f:
                        f.write(beamng_mod.build_zip(beamng_mod.find_source()))
                except OSError as e:
                    self.ui.error_dialog(_("Can't write the mod"), str(e))
            return False
        logging.info("beamng mod: %s", text.replace('\n', '; '))
        failed = any(r[2] == beamng_mod.FAILED for r in report['results'])
        (self.ui.error_dialog if failed else self.ui.info_dialog)(_("Countersteer mod for BeamNG"), text)
        return False

    def capture_folder(self):
        from xdg.BaseDirectory import save_data_path
        return os.path.join(save_data_path('oversteer'), 'captures')

    def set_telemetry_capture(self, on=None, cap=None):
        changed = False
        for name, value in (('telemetry_capture_on', on), ('telemetry_capture_cap', cap)):
            if value is not None and getattr(self, name) != value:
                setattr(self, name, value)
                changed = True
        if changed:
            self.save_preferences()
            self.apply_telemetry_capture()

    def set_ffb_tuning(self, on):
        if bool(on) != self.ffb_tuning_on:
            logging.info("telemetry capture: FFB tuning recording %s", "on" if on else "off")
        self.ffb_tuning_on = bool(on)
        self.save_preferences()
        if on:
            self.ffb_stop_reason = None
        if self.telemetry_recorder is not None:
            self.telemetry_recorder.set_ffb_tuning(self.ffb_tuning_on)
        self.refresh_capture_status()

    def apply_telemetry_capture(self):
        """Start or stop recording raw telemetry to match the preferences.
        The recorder outlives the listener (a change of port or wheel
        restarts that), so a stretch of driving stays one file."""
        from .telemetry_capture import Recorder, wheel_from_device
        recorder = self.telemetry_recorder
        if recorder is not None and (not self.telemetry_capture_on or recorder.error):
            if self.telemetry is not None:
                self.telemetry.recorder = None
            recorder.close()
            recorder = self.telemetry_recorder = None
        if self.telemetry_capture_on and recorder is None:
            self.ffb_stop_reason = None
            recorder = self.telemetry_recorder = Recorder(
                self.capture_folder(), port=self.telemetry.port if self.telemetry is not None else None,
                version=self.app.version, wheel=lambda: wheel_from_device(self.device),
                ffb_limits=(60.0 * getattr(self, 'ffb_tuning_max_minutes', 60), 1e6 * getattr(self, 'ffb_tuning_max_mb', 600)))
            if self.ffb_tuning_on:                  # the saved wish: a new recorder resumes the full rate
                recorder.set_ffb_tuning(True)
                logging.info("telemetry capture: FFB tuning recording on (saved)")
        if recorder is not None:
            recorder.cap = self.telemetry_capture_cap << 30
        if self.telemetry is not None:
            self.telemetry.recorder = recorder
        if recorder is None:
            self.ffb_stop_reason = None             # the wish stays for the next recorder
        self.refresh_capture_status()

    def refresh_capture_status(self):
        from .telemetry_capture import capture_summary, tuning_captures
        from .telemetry_view import capture_status
        if getattr(self, 'ui', None) is None:
            return
        self._capture_shown_at = time.monotonic()
        recorder = self.telemetry_recorder
        folder = self.capture_folder()
        if recorder is not None and recorder.ffb_stopped and self.ffb_tuning_on:
            self.ffb_tuning_on, self.ffb_stop_reason = False, recorder.ffb_stopped     # ended by itself: the switch follows
            self.save_preferences()
        self.ui.set_ffb_tuning_switch(self.ffb_tuning_on and recorder is not None, recorder is not None)
        self.ui.set_telemetry_capture_status(capture_status(
            self.telemetry_capture_on, self.telemetry is not None, folder, capture_summary(folder),
            self.telemetry_capture_cap, recorder.error if recorder is not None else None,
            recorder.dropped if recorder is not None else 0, self.ffb_stop_reason or self.ffb_tuning_on, tuning_captures(folder)))
        self.refresh_diagnostics_status()

    def _web_status(self):
        """Web threads: what the page's status line says. Never the
        address telemetry comes from."""
        telemetry = self.telemetry
        sample = telemetry.live if telemetry is not None else None
        return {'udp_port': telemetry.udp_port if telemetry is not None else None,
                'udp_ports': list(telemetry.listening) if telemetry is not None else [],
                'receiving': sample is not None,
                'game': sample.game if sample is not None else None, 'session': self.shift_learner.session}

    def refresh_web_status(self, error=None):
        from .telemetry_view import web_status
        from .telemetry_web import urls
        web = self.telemetry_web
        addresses = urls(self.telemetry_web_bind, web.port) if web is not None else []
        self.ui.set_telemetry_web_status(web_status(web is not None, error, addresses,
                                                    web is not None and web.remote_seen, self.telemetry_web_bind,
                                                    self.telemetry_web_port, self.telemetry_web_control))
        offer = addresses and self.telemetry_web_control and self.web_token
        self.ui.set_web_pairing(addresses[0] + '?pair=' + self.web_token if offer else None, self.web_token,
                                [a + '?pair=' + self.web_token for a in addresses[1:]] if offer else ())

    # -- Telemetry tab --

    def refresh_telemetry_cars(self):
        cars = dict(self.shift_learner.known_cars())
        snapshot = self.shift_learner.snapshot()
        if snapshot is not None:
            cars[snapshot['key']] = snapshot['name']
        active = self.telemetry_car_selected or (snapshot['key'] if snapshot else None)
        if active is None and cars:
            active = sorted(cars.items(), key=lambda kv: kv[1].lower())[0][0]
        self.ui.set_telemetry_cars(sorted(cars.items(), key=lambda kv: kv[1].lower()), active)
        return False

    def select_telemetry_car(self, key):
        live = self.shift_learner.car.key if self.shift_learner.car else None
        self.telemetry_car_selected = None if key == live else key
        self.refresh_telemetry_view()

    def rename_telemetry_car(self, key, name):
        self.shift_learner.rename(key, name)
        self.refresh_telemetry_cars()

    def forget_telemetry_car(self, key):
        self.shift_learner.forget(key)
        self._methods_cache = None
        self._history_stamp = None
        if self.telemetry_car_selected == key:
            self.telemetry_car_selected = None
        self.refresh_telemetry_cars()
        self.refresh_telemetry_view()

    def refresh_telemetry_view(self):
        """Once a second: the live line, and the shown car's learning."""
        from .telemetry_view import live_status, ports_text
        self.update_range_match()
        telemetry = self.telemetry
        sample = telemetry.live if telemetry is not None else None
        shown_port = None
        if telemetry is not None:
            shown_port = telemetry.port if not telemetry.auto else ports_text(telemetry.listening)
        live = live_status(shown_port, sample,
                           elsewhere=telemetry.other_port if telemetry is not None and telemetry.elsewhere else None,
                           learnt=telemetry.using_learnt if telemetry is not None else None)
        key = self.shift_learner.car.key if self.shift_learner.car else None
        if key != self.telemetry_car_live:
            self.telemetry_car_live = key
            self.refresh_telemetry_cars()
        # The car picked, else the one being driven, else the one the picker
        # shows by default: with nothing driven the tab must still show the
        # profile's car, not an empty page under a filled-in picker
        shown = self.telemetry_car_selected
        if shown is None and key is None:
            shown = self.ui.telemetry_car.get_active_id()
        if shown is not None:
            snapshot = self.shift_learner.load_snapshot(shown)
        else:
            snapshot = self.shift_learner.snapshot()
        if snapshot is not None:
            snapshot = dict(snapshot, methods=self._method_shifts(snapshot['key']))
        from .telemetry_web import live_dict
        self.ui.set_telemetry_view(live, snapshot, live_dict(telemetry))
        self._refresh_history(snapshot['key'] if snapshot is not None else None)
        if self.telemetry_web is not None and not self.telemetry_web.remote_seen:
            self.refresh_web_status()                 # until the page is opened from another device
        if self.telemetry_recorder is not None and self.ui.telemetry_tab_visible() and \
                time.monotonic() - self._capture_shown_at >= self.CAPTURE_STATUS_EVERY:
            self.refresh_capture_status()             # the folder grows while you drive
        return True

    def _refresh_history(self, key, force=False):
        """The tab's history sections (context, coaching, tuning, recent
        sessions): read again only when the car or the session changes or
        the tab is shown. Tips count as seen once they are on screen."""
        from . import coach
        from .telemetry_view import gather
        learner = self.shift_learner
        stamp = (key, learner.profile, learner.history_changed, self.telemetry_tab_shown)
        if not force and stamp == self._history_stamp:
            return
        self._history_stamp = stamp
        reader = learner._reader()
        if reader is None:
            return
        try:
            history = gather(reader, learner.profile, key)
        except Exception:
            logging.exception("telemetry history")
            return
        self._history = history
        self.ui.set_telemetry_history(history)
        self.ui.set_run_source(learner._reader, learner.profile, history['car_id'])
        if history['tips'] and self.ui.telemetry_tab_visible() and learner.log is not None:
            profile, car, tips = learner.profile, history['car_id'], history['tips']
            learner.log.post(lambda: coach.seen(learner.log.store, profile, car, tips))

    def label_last_session(self, label):
        """The label dialog's answer, on every run of the shown car's last
        session: what calibration learns from."""
        learner = self.shift_learner
        session = self._history['last_session'] if self._history else None
        if session is None or learner.log is None:
            return 0
        count = learner.log.call(learner.log.store.label_session, session['id'], label.get('discipline'),
                                 label.get('surface'), label.get('wet'), label.get('shifter'), label.get('note'))
        self._history_stamp = None                  # read again: the labels are part of it now
        # The raw captures of that session keep the label too, and are
        # kept when the folder is pruned: they are what calibration needs
        folder = self.capture_folder()
        if count and os.path.isdir(folder):
            from .telemetry_capture import label_captures
            about = {'profile': learner.profile, 'car': self.telemetry_car_selected or
                     (learner.car.key if learner.car else None), 'stage': session.get('stage') or session.get('track')}
            try:
                label_captures(folder, session['started'], session['ended'] or time.time(), label, about)
            except OSError as e:
                logging.warning("capture labels: %s", e)
            self.refresh_capture_status()
        return count or 0

    def _method_shifts(self, key):
        """The car's changes up per way of changing, from the database:
        queried again only when the car or the session changes or the tab
        is shown, never just because a second went by."""
        stamp = (key, self.shift_learner.profile, self.shift_learner.history_changed, self.telemetry_tab_shown)
        if self._methods_cache is None or self._methods_cache[0] != stamp:
            self._methods_cache = (stamp, self.shift_learner.method_shifts(key))
        return self._methods_cache[1]

    def telemetry_tab_selected(self):
        self.telemetry_tab_shown += 1
        if getattr(self, 'ui', None) is not None:          # not while the window is being built
            self.refresh_telemetry_view()
            self.refresh_capture_status()

    def _shift_kwargs(self):
        shift = self.model.get_rev_leds_shift()
        unit = self.model.get_rev_leds_shift_unit()
        if self.model.get_rev_leds_learnt():
            # Auto: gears not learnt yet at 95 % of the limiter (what the
            # choice says: the stored point is hidden, and an RPM figure
            # means nothing for another car)
            return {'shift': 0.95, 'launch': self.model.get_rev_leds_launch()}
        if unit == 'rpm':
            return {'shift_rpm': shift or 7000}
        return {'shift': (shift or 95) / 100.0, 'launch': self.model.get_rev_leds_launch()}

    def update_rev_leds_shift(self):
        """Push a changed shift point to the running listener without
        restarting it (a restart would blink the LEDs and forget the
        learnt max RPM)."""
        if self.telemetry is None:
            return
        self.telemetry.set_shift(**self._shift_kwargs())
        self.telemetry.use_learnt = self.model.get_rev_leds_learnt()
        self.telemetry_status()

    def change_rev_leds_shift_unit(self, unit):
        """Switch the shift point between % of max RPM and an RPM figure,
        converting the value when the game has told us the max RPM."""
        if unit == 'auto':
            self.model.set_rev_leds_shift_unit('auto')
            return
        value = None
        max_rpm = self.telemetry.reference_max() if self.telemetry is not None else 0.0
        current = self.model.get_rev_leds_shift()
        if max_rpm and current:
            if unit == 'rpm' and self.model.get_rev_leds_shift_unit() != 'rpm':
                value = int(round(current / 100.0 * max_rpm / 50.0) * 50)
            elif unit != 'rpm' and self.model.get_rev_leds_shift_unit() == 'rpm':
                value = int(round(current * 100.0 / max_rpm))
        self.model.set_rev_leds_shift_unit(unit, value)

    def test_rev_leds(self):
        if self.device is None:
            return
        leds = self.device.rev_leds()
        if not leds.available():
            self.ui.info_dialog(_("This wheel has no rev LEDs, or they are not accessible."))
            return
        was_meter = self.model.get_ffb_leds()
        if was_meter:
            self.device.set_ffb_leds(0)

        def run():
            leds.test()
            if was_meter:
                self.device.set_ffb_leds(1)
        Thread(target=run, daemon=True).start()

    def try_effect(self, kind):
        if self.device is None:
            return
        if not self.model.get_ffb_enabled():
            self.ui.info_dialog(_("Force feedback is switched off for this device."))
            return

        from . import wheel_owner
        path = getattr(self.device, 'dev_path', None)
        if not wheel_owner.hold_for_demo(path, wheel_owner.DEMO_SECONDS):
            self.ui.info_dialog(_(wheel_owner.demo_refusal(path) or "The wheel is in use"))
            return

        def failed(error):
            self.ui.safe_call(self.ui.info_dialog, _("Could not play the effect."), str(error))
        if not self.device.play_demo(kind, on_error=failed):
            self.ui.info_dialog(_("This device has no force feedback."))

    def reset_ffb_defaults(self):
        m = self.model
        for setter, value in ((m.set_ffb_enabled, True), (m.set_ff_gain, 100), (m.set_app_gain, True),
                              (m.set_spring_level, 30), (m.set_damper_level, 30), (m.set_friction_level, 30),
                              (m.set_rumble_level, 50), (m.set_inertia_mode, False),
                              (m.set_autocenter, 0), (m.set_autocenter_persistent, False)):
            try:
                setter(value)
            except Exception as e:
                logging.debug("reset: %s", e)
        m.flush_ui()

    def update_driver_status(self):
        if self.device is None:
            self.ui.set_driver_status('')
            return
        name, version, new_lg4ff = self.device.driver_info()
        if name is None:
            text = ''
        elif new_lg4ff:
            text = _("Driver: new-lg4ff {}").format(version or '')
        elif name == 'logitech':
            text = _("Driver: in-kernel hid-logitech — install the new-lg4ff fork for sensitivity, rumble, friction and the other Logitech features")
        else:
            text = _("Driver: {} {}").format(name, version or '')
        proxied = self.device._proxied_node()
        if proxied:
            text += _("  ·  combined device active ({})").format(proxied)
        self.ui.set_driver_status('<small>{}</small>'.format(GLib.markup_escape_text(text)))

    def persist_apply_on_plug(self, state):
        """Write just the plug flag to the selected profile's file right away (other unsaved
        edits stay unsaved), because a plug reads the flag from the files."""
        profile_file = self.model.get_profile()
        if not profile_file or not os.path.exists(profile_file) or read_apply_on_plug(profile_file) == bool(state):
            return
        config = configparser.ConfigParser()
        config.read(profile_file)
        config['DEFAULT']['apply_on_plug'] = '1' if state else '0'
        with open(profile_file, 'w') as configfile:
            config.write(configfile)

    def load_profile(self, profile_name, force=False):
        if profile_name is None or profile_name == '':
            return

        profile_file = os.path.join(self.app.profile_path, profile_name + '.ini')
        if not os.path.exists(profile_file):
            self.ui.info_dialog(_("Error opening profile"), _("The selected profile can't be loaded."))
            return

        self.model.load(profile_file, force)
        self.model.flush_device()
        self.model.flush_ui()
        if self._rbr_key is not None:
            self.apply_rbr_auto_range(self._rbr_key, self._rbr_name)      # (the car's range outlives a profile load: field, a whole drive at 900)
        self.update_pedals()
        self.update_learner_directory()
        self.apply_countersteer_texture()
        self.ffb_engine.set_enabled(self._countersteer_wanted())
        self.apply_rev_leds()
        self.apply_seat_shaker()            # (the profile's switch, pad and levels: flush_ui finds them set already)
        self._remember_profile(profile_name)

    # Settings given on the command line: a start with any of them keeps
    # to them rather than reopening the last profile over them
    COMMAND_LINE_SETTINGS = ('mode', 'range', 'sensitivity', 'combine_pedals', 'invert_pedals', 'ffb_enabled',
                             'inertia_mode', 'autocenter', 'ff_gain', 'autocenter_persistent', 'app_gain',
                             'spring_level', 'damper_level', 'friction_level', 'rumble_level', 'ffb_leds',
                             'center_wheel')

    def _settings_from_command_line(self):
        return any(getattr(self.app.args, name, None) is not None for name in self.COMMAND_LINE_SETTINGS)

    def _remember_profile(self, name):
        recent = [name] + [n for n in self.recent_profiles if n != name] if name else self.recent_profiles
        if name != self.last_profile or recent[:20] != self.recent_profiles:
            self.last_profile = name
            self.recent_profiles = recent[:20]
            self.save_preferences()

    def save_profile(self, profile_name, check_exists = False):
        if self.device is None:
            return

        if profile_name is None or profile_name == '':
            return

        profile_file = os.path.join(self.app.profile_path, profile_name + '.ini')
        if check_exists:
            if os.path.exists(profile_file):
                if not self.ui.confirmation_dialog(_("This profile already exists. Are you sure?")):
                    raise Exception()
        self.model.save(profile_file)

    def rename_profile(self, current_name, new_name):
        current_file = os.path.join(self.app.profile_path, current_name + '.ini')
        new_file = os.path.join(self.app.profile_path, new_name + '.ini')
        os.rename(current_file, new_file)
        recent = [new_name if n == current_name else n for n in self.recent_profiles]
        self.recent_profiles = list(dict.fromkeys(recent))
        if self.last_profile == current_name:
            self._remember_profile(new_name)
        self.save_preferences()

    def delete_profile(self, profile_name):
        if profile_name != '' and profile_name is not None:
            profile_file = os.path.join(self.app.profile_path, profile_name + '.ini')
            if self.ui.confirmation_dialog(_("This profile will be deleted, are you sure?")):
                os.remove(profile_file)
                if profile_name in self.recent_profiles:
                    self.recent_profiles.remove(profile_name)
                    self.save_preferences()
                if self.last_profile == profile_name:
                    self._remember_profile('')
            else:
                raise Exception()

    def import_profile(self, path):
        if not path.endswith('.ini'):
            raise Exception(_('Invalid extension.'))
        profile_name = os.path.splitext(os.path.basename(path))[0]
        profile_file = os.path.join(self.app.profile_path, profile_name + '.ini')
        if os.path.exists(profile_file):
            raise Exception(_('A profile with that name already exists.'))
        shutil.copyfile(path, profile_file)
        return profile_name

    def export_profile(self, profile_name, path):
        profile_file = os.path.join(self.app.profile_path, profile_name + '.ini')
        if os.path.exists(path):
            if not self.ui.confirmation_dialog(_('File already exists, overwrite?')):
                raise Exception()
        shutil.copyfile(profile_file, path)

    def load_preferences(self):
        config = configparser.ConfigParser(interpolation=None)    # a profile name may hold a %
        config_file = os.path.join(self.config_path, 'config.ini')
        config.read(config_file)
        self.check_permissions = True
        if 'DEFAULT' in config:
            if 'locale' in config['DEFAULT'] and config['DEFAULT']['locale'] != '':
                self.locale = config['DEFAULT']['locale']
                Locale.setlocale(Locale.LC_ALL, (self.locale, 'UTF-8'))
            if 'check_permissions' in config['DEFAULT']:
                self.check_permissions = config['DEFAULT']['check_permissions'] == '1'
            self.last_profile = config['DEFAULT'].get('last_profile', '')
            try:
                recent = json.loads(config['DEFAULT'].get('recent_profiles', '[]'))
                self.recent_profiles = list(dict.fromkeys(n for n in recent if isinstance(n, str)))[:20] \
                    if isinstance(recent, list) else []
            except ValueError:
                self.recent_profiles = []
            from .telemetry_view import read_preferences
            for name, value in read_preferences(config['DEFAULT']).items():
                setattr(self, name, value)
            self._resolve_forward()
            self.web_token = config['DEFAULT'].get('web_token', '')
            if 'hotkeys' in config['DEFAULT']:
                self.global_hotkeys = {a: i for a, i in hotkeys.parse(config['DEFAULT']['hotkeys']).items()
                                       if a in hotkeys.GLOBAL_ACTIONS}
            if 'button_config' in config['DEFAULT'] and config['DEFAULT']['button_config'] != '':
                if 'button_toggle' not in config['DEFAULT']:
                    self.button_config = list(map(int, config['DEFAULT']['button_config'].split(',')))
                    self.button_config[0] = [self.button_config[0]]
                    self.save_preferences()
                else:
                    self.button_config[0] = list(map(int, config['DEFAULT']['button_toggle'].split(',')))
                    self.button_config[1:] = list(map(int, config['DEFAULT']['button_config'].split(',')))

    def set_locale(self, locale):
        if locale is None:
            locale = ''
        if locale != '':
            try:
                Locale.setlocale(Locale.LC_ALL, (locale, 'UTF-8'))
                self.locale = locale
            except Locale.Error:
                self.ui.info_dialog(_("Failed to change language"),
                _("Make sure locale '{}.UTF8' is generated on your system.").format(str(locale)))
                self.ui.set_language(self.locale)
        self.save_preferences()

    def set_check_permissions(self, check_permissions):
        self.check_permissions = check_permissions
        self.save_preferences()

    def save_preferences(self):
        config = configparser.ConfigParser(interpolation=None)    # a profile name may hold a %
        config['DEFAULT'] = {
            'locale': self.locale,
            'check_permissions': '1' if self.check_permissions else '0',
            'button_toggle': ','.join(map(str, self.button_config[0])),
            'button_config': ','.join(map(str, self.button_config[1:])),
            'hotkeys': hotkeys.serialize(self.global_hotkeys),
            'last_profile': self.last_profile,
            'recent_profiles': json.dumps(self.recent_profiles),
            'web_token': self.web_token,
        }
        from .telemetry_view import write_preferences
        config['DEFAULT'].update(write_preferences(self._telemetry_preferences()))
        config_file = os.path.join(self.config_path, 'config.ini')
        with open(config_file, 'w') as file:
            config.write(file)

    def stop_button_setup(self):
        self.button_setup_step = False
        self.pressed_button_count = 0
        self.ui.safe_call(self.ui.reset_define_buttons_text)

    def start_stop_button_setup(self):
        if self.button_setup_step is not False:
            self.stop_button_setup()
        else:
            self.button_setup_step = 0
            self.button_config = [-1] * 9
            self.pressed_button_count = 0
            self.ui.set_define_buttons_text(self.button_labels[self.button_setup_step])

    def on_close_preferences(self):
        self.stop_button_setup()

    def on_button_press(self, button, value):
        if self.button_setup_step is not False:
            if self.button_setup_step == 0:
                if button < 100:
                    if value == 1:
                        self.pressed_button_count += 1
                        if self.button_config[0] == -1:
                            self.button_config[0] = []
                        self.button_config[0].append(button)
                    else:
                        self.pressed_button_count -= 1
                        if self.pressed_button_count == 0:
                            self.button_setup_step += 1
                            self.ui.safe_call(self.ui.set_define_buttons_text, self.button_labels[self.button_setup_step])
                return
            if value == 1:
                self.button_config[self.button_setup_step] = button
                self.button_setup_step += 1
                if self.button_setup_step >= len(self.button_config):
                    self.stop_button_setup()
                    self.save_preferences()
                else:
                    self.ui.safe_call(self.ui.set_define_buttons_text, self.button_labels[self.button_setup_step])
            return

        if self.model.get_use_buttons():
            if self.grab_input and self.pressed_button_count == 0 and value == 1:
                if button == self.button_config[1]:
                    self.ui.safe_call(self.ui.set_range, 270)
                if button == self.button_config[2]:
                    self.ui.safe_call(self.ui.set_range, 360)
                if button == self.button_config[3]:
                    self.ui.safe_call(self.ui.set_range, 540)
                if button == self.button_config[4]:
                    self.ui.safe_call(self.ui.set_range, 900)
                if button == self.button_config[5]:
                    self.ui.safe_call(self.add_range, 10)
                if button == self.button_config[6]:
                    self.ui.safe_call(self.add_range, -10)
                if button == self.button_config[7]:
                    self.ui.safe_call(self.add_range, 90)
                if button == self.button_config[8]:
                    self.ui.safe_call(self.add_range, -90)
            if button in self.button_config[0]:
                if value == 1:
                    self.pressed_button_count += 1
                    if self.pressed_button_count == len(self.button_config[0]):
                        device = self.device.get_input_device()
                        if self.grab_input:
                            device.ungrab()
                            self.grab_input = False
                            self.ui.safe_call(self.ui.update_overlay, False)
                        else:
                            device.grab()
                            self.grab_input = True
                            self.ui.safe_call(self.ui.update_overlay, True)
                else:
                    self.pressed_button_count -= 1

    # -- hotkeys --

    APP_ID = 'io.github.berarma.Oversteer'

    def start_keyboard_hotkeys(self, bind=False):
        """Open a portal session and pick up the keys the desktop has for
        our actions. Plasma keeps them per app and delivers them to any
        session of ours, so there a startup only lists them: it opens its
        shortcut settings on every declaration, which belongs to a click on
        "Set keyboard keys…". GNOME keeps them per session, so there every
        start declares them (silently, once the desktop knows them all)."""
        from .global_shortcuts import GlobalShortcuts
        if self.keyboard_hotkeys is not None:
            if (self.hotkey_repeater.holder or '').startswith('key:'):
                self.hotkey_repeater.stop()
            self.keyboard_hotkeys.close()
        self.keyboard_session_failed = False
        self.keyboard_hotkeys = GlobalShortcuts(self.APP_ID, self.on_keyboard_hotkey,
                                                self.on_keyboard_hotkeys_bound, self.on_keyboard_hotkeys_failed,
                                                self.on_keyboard_hotkey_released)
        if not self.keyboard_hotkeys.start():
            self.keyboard_hotkeys = None
            self.ui.set_keyboard_triggers(None)
            return
        if bind:
            self.bind_keyboard_hotkeys()
        else:
            self.keyboard_hotkeys.list(self.on_keyboard_hotkeys_listed)

    @staticmethod
    def _desktop_keeps_shortcuts():
        return 'KDE' in os.environ.get('XDG_CURRENT_DESKTOP', '').upper()

    def on_keyboard_hotkeys_listed(self, triggers):
        # Never declared, or declared by a version with fewer actions
        missing = any(a.id not in triggers for a in hotkeys.ACTIONS)
        if missing and not self._desktop_keeps_shortcuts():
            self.bind_keyboard_hotkeys()
        else:
            self.keyboard_needs_bind = missing

    def bind_keyboard_hotkeys(self):
        """Declare every action: all of them, the desktop forgets any left out."""
        self.keyboard_needs_bind = False
        self.keyboard_hotkeys.bind([(a.id, a.description()) for a in hotkeys.ACTIONS])

    def on_keyboard_hotkeys_bound(self, triggers):
        self.ui.set_keyboard_triggers(triggers)

    def on_keyboard_hotkeys_failed(self, method):
        if method is None:
            self.keyboard_hotkeys = None
            self.ui.set_keyboard_triggers(None)
            self.ui.set_hotkeys_status(_("Keyboard keys need the desktop's shortcut portal, which isn't running"))
            return
        # Declined (a dialog dismissed) or failed: the button retries on a
        # new session
        self.keyboard_session_failed = True
        self.ui.set_keyboard_triggers({})
        self.ui.set_hotkeys_status(_("Keyboard keys aren't set up with the desktop; \"Set keyboard keys…\" tries again"))

    def configure_keyboard_hotkeys(self):
        """Show where the keys are assigned: declare them first if the
        desktop doesn't have them all, then the portal's own editor when
        it has one, otherwise the desktop's shortcut settings."""
        if self.keyboard_hotkeys is None:
            self.open_shortcut_settings()
        elif self.keyboard_session_failed:
            self.start_keyboard_hotkeys(bind=True)
        elif self.keyboard_needs_bind or self.keyboard_hotkeys.session is None:
            self.bind_keyboard_hotkeys()
        else:
            self.keyboard_hotkeys.configure(self.open_shortcut_settings)

    def open_shortcut_settings(self):
        from .proxy.manager import in_flatpak
        desktop = os.environ.get('XDG_CURRENT_DESKTOP', '').upper()
        if 'KDE' in desktop:
            cmd = ['systemsettings', 'kcm_keys']
        elif 'GNOME' in desktop:
            cmd = ['gnome-control-center', 'keyboard']
        else:
            cmd = None
        if cmd is not None:
            if in_flatpak():
                cmd = ['flatpak-spawn', '--host'] + cmd
            try:
                proc = subprocess.Popen(cmd)
                Thread(target=proc.wait, daemon=True).start()
                return
            except OSError as e:
                logging.debug("shortcut settings: %s", e)
        self.ui.info_dialog(_("Keyboard keys"),
                            _("Assign keys to Oversteer's actions in your desktop's keyboard shortcut settings."))

    def on_keyboard_hotkey(self, action_id):
        if not self._hotkeys_suppressed():
            if self.run_hotkey(action_id) and self.keyboard_release_seen:
                # A portal that never sends Deactivated would leave the
                # repeat running to the limit: only repeat once one has.
                self.hotkey_repeater.press('key:' + action_id, action_id)

    def on_keyboard_hotkey_released(self, action_id):
        self.keyboard_release_seen = True
        self.hotkey_repeater.release('key:' + action_id)

    def _hotkey_repeat_step(self, action_id):
        """One repeat of a held hotkey; False ends the repeating."""
        if self.hotkey_capture is not None or self.device is None or self._hotkeys_suppressed():
            return False
        holder = self.hotkey_repeater.holder or ''
        if holder.startswith('wheel:btn:') and not self._wheel_key_down(int(holder[len('wheel:btn:'):])):
            return False
        return bool(self.run_hotkey(action_id))

    def _wheel_key_down(self, code):
        """Whether the wheel still holds the key, so a release that was lost
        (the input device dropped while held) can't leave a repeat running.
        True when the device can't say."""
        input_device = getattr(self.device, 'input_device', None)
        active_keys = getattr(input_device, 'active_keys', None)
        if active_keys is None:
            return True
        try:
            normalize = self.device.normalize_event
            return code in {normalize(InputEvent(0, 0, ecodes.EV_KEY, c, 1)).code for c in active_keys()}
        except OSError:
            return False

    def _post_hotkey(self, callback, *args):
        """Run a wheel press or release on the main thread at normal priority:
        GLib's default idle priority would queue a release behind the axis
        updates posted every few milliseconds."""
        GLib.idle_add(callback, *args, priority=GLib.PRIORITY_DEFAULT)

    def _wheel_input_lost(self):
        """Events were dropped or the input device was reopened (input
        thread): a release may be among them, so nothing counts as held."""
        self.hat_held.clear()
        # at the priority of the presses, so it stays in order with them
        GLib.idle_add(self._stop_wheel_repeat, priority=GLib.PRIORITY_DEFAULT)

    def _stop_wheel_repeat(self):
        """Main thread: end a repeat the wheel started; a keyboard
        repeat has its own release."""
        if (self.hotkey_repeater.holder or '').startswith('wheel:'):
            self.hotkey_repeater.stop()
        return False

    def _hotkeys_suppressed(self):
        """Presses that belong to something else: the Preferences button
        setup, or a test that is waiting for a press or measuring. Read on
        the input thread, before on_button_press can change it."""
        if self.button_setup_step is not False:
            return True
        test = self.test
        return bool(test and (test.is_awaiting_action() or test.is_collecting_data()))

    def hotkey_bindings(self):
        """All bindings: the profile's, plus the app-wide ones."""
        bindings = {a: i for a, i in hotkeys.parse(self.model.get_hotkeys()).items()
                    if a not in hotkeys.GLOBAL_ACTIONS}
        bindings.update(self.global_hotkeys)
        return bindings

    def _store_hotkeys(self, bindings):
        global_hotkeys = {a: i for a, i in bindings.items() if a in hotkeys.GLOBAL_ACTIONS}
        if global_hotkeys != self.global_hotkeys:
            self.global_hotkeys = global_hotkeys
            self.save_preferences()
        self.model.set_hotkeys(hotkeys.serialize({a: i for a, i in bindings.items()
                                                  if a not in hotkeys.GLOBAL_ACTIONS}))
        self.ui.set_hotkeys(self.model.get_hotkeys())

    def start_hotkey_capture(self, action_id):
        self.hotkey_repeater.stop()
        self.hotkey_capture = None if self.hotkey_capture == action_id else action_id
        self.ui.set_hotkey_capture(self.hotkey_capture)

    def cancel_hotkey_capture(self):
        if self.hotkey_capture is not None:
            self.hotkey_capture = None
            self.ui.set_hotkey_capture(None)

    def clear_hotkey(self, action_id):
        bindings = self.hotkey_bindings()
        if bindings.pop(action_id, None) is not None:
            self._store_hotkeys(bindings)

    def on_wheel_hotkey_release(self, wheel_input):
        """A wheel button came up (main thread)."""
        self.hotkey_repeater.release('wheel:' + wheel_input)

    def on_wheel_hotkey(self, wheel_input, suppressed=False):
        """A wheel button went down (main thread)."""
        if self.hotkey_capture is not None:
            action_id, self.hotkey_capture = self.hotkey_capture, None
            bindings = self.hotkey_bindings()
            # One action per button: a button pressing two things is a trap
            taken = [a for a, i in bindings.items() if i == wheel_input and a != action_id]
            for other in taken:
                del bindings[other]
            bindings[action_id] = wheel_input
            self._store_hotkeys(bindings)
            self.ui.set_hotkey_capture(None)
            text = _("{} set to {}").format(hotkeys.BY_ID[action_id].label, hotkeys.input_name(wheel_input))
            if taken:
                text += ' ' + _("(taken from {})").format(', '.join(hotkeys.BY_ID[a].label for a in taken))
            if self._use_buttons_input(wheel_input):
                text += ' ' + _("— also one of the Preferences wheel buttons")
            if action_id not in hotkeys.GLOBAL_ACTIONS and not self.ui.profile_combobox.get_active_id():
                text += ' ' + _("— save a profile to keep it")
            self.ui.set_hotkeys_status(text)
            return
        if suppressed:
            return
        for action_id, bound in self.hotkey_bindings().items():
            if bound == wheel_input:
                if self.run_hotkey(action_id):
                    self.hotkey_repeater.press('wheel:' + wheel_input, action_id)
                return

    def _use_buttons_input(self, wheel_input):
        """True when the upstream Preferences button setup uses this input."""
        if not self.model.get_use_buttons():
            return False
        numbers = set(self.button_config[0]) | set(self.button_config[1:])
        kind, _sep, rest = wheel_input.partition(':')
        if kind == 'btn':
            number = hotkeys.button_number(int(rest))
            return number is not None and number in numbers
        code, direction = map(int, rest.split(':'))
        hat = {(ecodes.ABS_HAT0X, -1): 100, (ecodes.ABS_HAT0X, 1): 101,
               (ecodes.ABS_HAT0Y, -1): 102, (ecodes.ABS_HAT0Y, 1): 103}.get((code, direction))
        return hat in numbers

    def run_hotkey(self, action_id):
        """Move the action's control as if by hand (main thread); the
        control's own handler writes the model and the driver. Returns True
        when a step moved the control (so holding the button may repeat it),
        False at its limit, None for anything that does not repeat."""
        action = hotkeys.BY_ID.get(action_id)
        if action is None or self.device is None:
            return
        widget = getattr(self.ui, action.widget)
        if not widget.get_sensitive():
            self.ui.set_hotkeys_status(_("{}: not available now").format(action.label))
            return
        if action.kind == 'toggle':
            widget.set_active(not widget.get_active())
            state = widget.get_active()
            self.hotkey_feedback(state=state)
            self.ui.set_hotkeys_status('{}: {}'.format(action.label, _("on") if state else _("off")))
            return
        if action.kind == 'profile':
            name = self.ui.cycle_profile(action.delta)
            self.ui.set_hotkeys_status('{}: {}'.format(action.label, name or _("no saved profiles")))
            return
        if action.kind == 'range':
            before = self.model.get_range()
            self.add_range(action.delta)
            value = self.model.get_range()
            self.hotkey_feedback(fraction=(value - 40) / max(1, self.device.get_max_range() - 40))
            self.ui.set_hotkeys_status('{}: {}°'.format(action.label, value))
            return value != before
        adjustment = widget.get_adjustment()
        delta = action.delta
        if action.kind == 'shift':
            unit = self.model.get_rev_leds_shift_unit()
            delta *= hotkeys.SHIFT_STEP[unit]
        before = widget.get_value()
        widget.set_value(before + delta)       # the adjustment clamps it
        value = widget.get_value()
        low, high = adjustment.get_lower(), adjustment.get_upper() - adjustment.get_page_size()
        fraction = (value - low) / (high - low) if high > low else 1.0
        if action.kind == 'shift':
            max_rpm = self.telemetry.reference_max() if self.telemetry is not None else 0.0
            if unit == 'rpm':
                if max_rpm:
                    fraction = value / max_rpm
                shown = '{} rpm'.format(int(value))
            else:
                shown = '{} %'.format(int(value)) + (' ({} rpm)'.format(int(round(value / 100.0 * max_rpm))) if max_rpm else '')
        else:
            shown = str(int(value))
        self.hotkey_feedback(fraction=fraction)
        self.ui.set_hotkeys_status('{}: {}'.format(action.label, shown))
        return value != before

    def _hat_hotkey(self, event):
        """A hat axis event as hotkey press and release (input thread)."""
        held = self.hat_held.pop(event.code, 0)
        if held and held != event.value:
            self._post_hotkey(self.on_wheel_hotkey_release, hotkeys.hat_input(event.code, held))
        if event.value:
            self.hat_held[event.code] = event.value
            self._post_hotkey(self.on_wheel_hotkey, hotkeys.hat_input(event.code, event.value),
                              self._hotkeys_suppressed())

    def hotkey_feedback(self, fraction=None, state=None):
        """Show the new level on the rev LEDs for a moment, over the rev
        lights if they are running. Not while the driver's FFB meter has
        the LEDs."""
        if self.device is None or (self.telemetry is None and self.model.get_ffb_leds()):
            return
        leds = self.device.rev_leds()
        if not leds.available():
            return
        if state is not None:
            leds.show_state(state)
        else:
            leds.show_level(fraction)

    def apply_rbr_auto_range(self, key, name=None):
        """Richard Burns Rally maps the wheel's whole range to the car's full lock: once the car is told (provisional or
        confirmed), the wheel's range goes to twice the car's steering-wheel lock (rbr_fingerprint.steering_range; the
        median where a fingerprint's candidates differ). Written to the device only: the profile's range stays and is
        back with the next profile load or flush. The car's range is kept through the menus and until the next car
        (a restore at each stage load would write the range twice a stage). Profile INI `rbr_auto_range` = 0 turns it off."""
        if self.device is None or not self.model.get_rbr_auto_range():
            return False
        wrange, agree = rbr_fingerprint.steering_range(key)
        if wrange is None:
            return False
        wrange = max(40, min(wrange, self.device.get_max_range()))
        self._rbr_key, self._rbr_name = key, name
        if wrange == self._rbr_range and self.device.get_range() == wrange:
            return False
        if not agree:
            logging.info("RBR %s: the candidates' steering locks differ, the median is used", name or key)
        logging.info("RBR %s: wheel range %d\u00b0 (car's steering lock)", name or key, wrange)
        self._rbr_range = wrange
        return self.device.set_range(wrange)

    def range_match_text(self):
        """The FFB tab's line for the range options: what the car's rotation is taken to be and how sure ('' when nothing applies)."""
        values = getattr(self.ffb_engine, 'hand_force', lambda: None)() or {}
        key = self._rbr_key
        if key is not None and values.get('game') in (None, '', 'rbr'):
            wrange, _agree = rbr_fingerprint.steering_range(key)
            if wrange is not None:
                return _("{car}: {deg} degrees lock to lock (exact, from the car's table)").format(car=self._rbr_name or key, deg=wrange)
        deg = values.get('rotation_deg')
        if deg:
            return _("about {deg:.0f} degrees lock to lock (estimated: learnt road-wheel lock x an assumed steering ratio)").format(deg=deg)
        return ''

    def update_range_match(self):
        """Once a second (and when the switch moves): "Match the car's rotation" for ACR or Forza Horizon writes the estimated range (range_match.
        estimate_deg) once per car, only while the car is stationary and the wheel within 10 degrees of the centre (a write resets the driver's
        dynamics for 100 ms: never while driving; until then it waits). Switched off, the profile's range comes back."""
        if self.device is None:
            return
        if not self.model.get_range_match_estimated():
            if self._range_est is not None:
                logging.info("Match the car: off, the profile's range is back")
                self._range_est = self._range_car = None
                if self.model.get_range():
                    try:
                        self.device.set_range(self.model.get_range())
                    except OSError as e:
                        logging.warning("Match the car: the profile's range could not be written back: %s", e)
            return
        values = getattr(self.ffb_engine, 'hand_force', lambda: None)()
        if not values or values.get('game') not in ('forza-fh', 'acr', 'acc', 'ac'):
            return
        deg = values.get('rotation_deg')
        car = values.get('car')
        if not deg or car is None or car == self._range_car:
            return
        live = self.telemetry.live if self.telemetry is not None else None
        if not range_match.may_apply(getattr(live, 'speed', None), getattr(self, 'last_wheel_axis_value', None), self.device.get_range()):
            return
        target = range_match.clamp(deg, self.device.get_max_range())
        self._range_car, self._range_est = car, target
        if self.device.get_range() != target:
            logging.info("Match the car: wheel range %s -> %d degrees (estimated)", self.device.get_range(), target)
            try:
                self.device.set_range(target)
            except OSError as e:                        # (an error here would end the 1 s timer that calls this)
                logging.warning("Match the car: the range could not be written: %s", e)

    def add_range(self, delta):
        max_range = self.device.get_max_range()
        wrange = self.model.get_range()
        wrange = wrange + delta
        if wrange < 40:
            wrange = 40
        if wrange > max_range:
            wrange = max_range
        self.ui.set_range(wrange)

    def ffb_consumer_start(self, consumer):
        """A meter timer starts: forget what accumulated while it was off."""
        self.ffb_pending[consumer] = 0

    def read_ffbmeter(self, consumer='overlay'):
        """The highest force level since this consumer last asked. One read
        (which resets the driver's peak) serves every running consumer: the
        level is folded into each one's pending maximum."""
        if not self.device:
            return None
        try:
            level = self.device.get_peak_ffb_level()
            if level is None:
                return None
            level = int(level)
            if level > 0:
                self.device.set_peak_ffb_level(0)
        except (OSError, ValueError):
            return None
        self.ffb_pending.setdefault(consumer, 0)
        for key in self.ffb_pending:
            self.ffb_pending[key] = max(self.ffb_pending[key], level)
        level = self.ffb_pending[consumer]
        self.ffb_pending[consumer] = 0
        return level

    def read_ffb_tick_ms(self):
        return self.device.get_ffb_tick_ms() if self.device else 2

    def read_ffb_clips(self):
        """The driver's clip counter, None if the wheel or driver has none."""
        if not self.device:
            return None
        return self.device.get_ffb_clip_count()

    def process_events(self, events):
        for event in events:
            if event.type == ecodes.EV_SYN and event.code == ecodes.SYN_DROPPED:
                self._wheel_input_lost()
            if event.type == ecodes.EV_ABS:
                if event.code == ecodes.ABS_X:
                    self.last_wheel_axis_value = event.value
                    if self.test and self.test.is_collecting_data():
                        self.test.append_data(event.timestamp(), event.value)
                    else:
                        self.ui.safe_call(self.ui.set_steering_input, event.value)
                elif event.code in (ecodes.ABS_Z, ecodes.ABS_RZ, ecodes.ABS_Y):
                    axis = self.pedal_axes.get(event.code)
                    if axis is not None:
                        setter = {ecodes.ABS_Z: self.ui.set_accelerator_input,
                                  ecodes.ABS_RZ: self.ui.set_brakes_input,
                                  ecodes.ABS_Y: self.ui.set_clutch_input}[event.code]
                        self.ui.safe_call(setter, self._axis_fraction(axis, event.value))
                        name = self.LAUNCH_PEDAL.get(event.code)
                        if name is not None:
                            self.launch_inputs[name] = self._pressed_fraction(axis, event.value)
                elif (hb := self.handbrake_display) is not None and event.code == hb.code:
                    # As the game receives it: pulled is high once the
                    # Invert box is right, which the game needs too
                    pulled = hb.update(event.value)
                    self.launch_inputs['handbrake'] = pulled
                    self.ui.safe_call(self.ui.set_handbrake_input, pulled)
                elif event.code == ecodes.ABS_HAT0X:
                    self.ui.safe_call(self.ui.set_hatx_input, event.value)
                    self._hat_hotkey(event)
                    if event.value == -1:
                        self.on_button_press(100, 1)
                    elif event.value == 1:
                        self.on_button_press(101, 1)
                elif event.code == ecodes.ABS_HAT0Y:
                    self.ui.safe_call(self.ui.set_haty_input, event.value)
                    self._hat_hotkey(event)
                    if event.value == -1:
                        self.on_button_press(102, 1)
                    elif event.value == 1:
                        self.on_button_press(103, 1)
            if event.type == ecodes.EV_KEY:
                if event.value == 0:
                    self._post_hotkey(self.on_wheel_hotkey_release, hotkeys.key_input(event.code))
                if event.value == 1:
                    self._post_hotkey(self.on_wheel_hotkey, hotkeys.key_input(event.code), self._hotkeys_suppressed())
                    kind = self.shift_buttons.get(event.code)
                    if kind is not None:
                        self.launch_inputs['shift_press'] = (time.monotonic(), kind)
                if event.value:
                    delay = 0
                    if self.test and self.test.is_awaiting_action():
                        self.test.trigger_action()
                else:
                    delay = 100

                button = None

                if event.code >= 288 and event.code <= 303:
                    button = event.code - 288
                if event.code >= 304 and event.code <= 316:
                    button = event.code - 304
                if event.code >= 704 and event.code <= 715:
                    button = event.code - 688

                if button is not None:
                    self.ui.safe_call(self.ui.set_btn_input, button, event.value, delay)
                    self.on_button_press(button, event.value)

    def input_thread(self):
        while 1:
            if self.device is not None and self.device.is_ready():
                try:
                    device = self.device
                    drops = getattr(device, 'input_drops', 0)
                    events = device.read_events(0.5)
                    if events is not None:
                        self.process_events(events)
                    if getattr(device, 'input_drops', 0) != drops:
                        self._wheel_input_lost()
                except OSError as e:
                    logging.debug(e)
                    time.sleep(1)
                except Exception:
                    # Reading input must not stop because one event upset
                    # something: the whole window goes still if it does.
                    logging.exception("input")
                    time.sleep(1)
            else:
                time.sleep(1)
            self.ui.safe_call(self.populate_devices)

    def run_command(self):
        proc = subprocess.Popen(self.app.args.command, shell=True)
        returncode = proc.wait()
        if returncode != 0:
            self.ui.safe_call(self.ui.error_dialog, _('Command error'),
                _("The supplied command failed:\n{}").format(self.app.args.command[0]))
        else:
            self.ui.safe_call(self.ui.quit)

    # --- wheel calibration and correction (wheel_calibration.py, ClickUp 1dfcuabc4pj) ---

    def _wheel_store(self):
        return os.path.join(self.config_path, wcal.STORE_NAME)

    def _wheel_entry(self, device=None):
        """The stored entry of a wheel, None if there is none or it is not the shape this version writes."""
        device = device or self.device
        if device is None:
            return None
        try:
            store = wcal.load_store(self._wheel_store())
            base = wcal.base_key(device)
            # The motor's response is the wheel's, whichever way it is read: direct mode uses the combined run's correction and back
            entry = store.get(wcal.wheel_key(device)) or store.get(base + '+combined') or store.get(base)
        except Exception as e:
            logging.warning("wheel calibration store: %s", e)
            return None
        if not isinstance(entry, dict) or not isinstance(entry.get('result'), dict):
            return None
        return entry

    def _wheel_pending(self):
        return os.path.join(self.config_path, wcal.PENDING_NAME)

    def _wheel_held(self):
        """Who holds the selected wheel (wheel_owner), or None."""
        from . import wheel_owner
        path = getattr(self.device, 'dev_path', None)
        return wheel_owner.current(path) if path else None

    def _defer_wheel_writes(self):
        """The wheel is held: a crash record waits for any holder (it writes ext_force, game_ffb_level, gain
        and range), the correction (ffb_lut, ffb_deadband, ffb_dither, ffb_soft_clip) too: a playing force must not
        step. Retried every second until free."""
        if getattr(self, '_wheel_retry', None) is None:
            self._wheel_retry = GLib.timeout_add(1000, self._retry_wheel_writes)

    def _retry_wheel_writes(self):
        if self._wheel_held() is not None or self.calibration is not None:
            return True             # recover_wheel waits for any holder
        self._wheel_retry = None
        self.recover_wheel()
        self.apply_wheel_correction()
        return False

    def recover_wheel(self):
        """A calibration that never put the wheel back (the process was killed): do it now."""
        if self.calibration is not None or not self._wheel_supported():
            return
        held = self._wheel_held()
        if held is not None and held[1]:
            self._defer_wheel_writes()
            return
        try:
            wcal.recover_pending(self._wheel_pending(), wcal.instance_key(self.device), wcal.DeviceIO(self.device),
                                 wheel=self.device.dev_path)
        except Exception as e:
            logging.warning("wheel calibration crash record: %s", e)
        if held is not None and os.path.exists(self._wheel_pending()):    # shared: cap, gain, range are back, the rest waits
            self._defer_wheel_writes()

    def _wheel_supported(self):
        try:
            return self.device is not None and self.device.is_ready() and self.device.has_wheel_correction()
        except Exception:
            return False

    def refresh_wheel_correction(self):
        supported = self._wheel_supported()
        self.ui.set_wheel_calibration(supported, self._wheel_entry() if supported else None,
                                      self.calibration is not None)

    def apply_wheel_correction(self):
        """Write the selected wheel's stored correction (on device change and at start); nothing if it was never
        calibrated, the driver lacks the attributes or a calibration is running."""
        stored = self._wheel_entry() if self.device is not None else None
        result = stored.get('result') if stored else None
        if isinstance(result, dict):
            result = dict(result, correction=bool(stored.get('use')))             # (the usable limit is read in the linearised domain only with it on)
        self.ffb_engine.set_wheel_result(result)   # its ffb_dyn_wheel at the next start
        if self.calibration is not None or not self._wheel_supported():
            return
        self.correction_key = wcal.wheel_key(self.device)
        entry = stored
        if entry is not None:
            held = self._wheel_held()
            # Any holder (Countersteer FFB playing, the test, a demo) keeps the forces as they were until it lets
            # go: a changed lookup table or dead band under a playing force would step it.
            if held is not None:
                self._defer_wheel_writes()
                return
            live = getattr(self, 'live_friction', None)
            try:
                self._live_applied = live
                wcal.apply_correction(self.device.write_attr, entry, live)
            except Exception as e:
                logging.warning("wheel correction: %s", e)
            try:
                if self.device.checked_device_file('ffb_dyn_wheel'):           # newer drivers only
                    wcal.apply_dyn_wheel(self.device.write_attr, entry)       # the virtual steering dynamics' wheel
            except Exception as e:
                logging.warning("wheel dynamics: %s", e)

    def _change_wheel_entry(self, **changes):
        if self.device is None:
            return
        path = self._wheel_store()
        store = wcal.load_store(path)
        key = wcal.wheel_key(self.device)
        entry = store.get(key)
        if entry is None or all(entry.get(k) == v for k, v in changes.items()):
            return
        for name, high in (('soft_clip', 100), ('friction_comp', wcal.FRICTION_COMP_MAX_PERCENT)):
            if name not in changes and wcal.manual_setting(entry, name, high) is None:
                entry[name] = None                # (a legacy 0 read as Auto stays Auto: the stamp below would make it a hand-set 0)
        entry.update(changes, auto_schema=wcal.AUTO_SCHEMA)       # (a 0 set from now on is the user's, not the old default read as Auto)
        store[key] = entry
        try:
            wcal.save_store(path, store)
        except OSError as e:
            logging.warning("wheel calibration store: %s", e)
        self.apply_wheel_correction()
        self.refresh_wheel_correction()

    def set_use_wheel_correction(self, state):
        self._change_wheel_entry(use=bool(state))

    def set_wheel_dither(self, state):
        self._change_wheel_entry(dither=bool(state), dither_chosen=True)

    def set_wheel_soft_clip(self, value):
        """The soft clip knee in %; None: Auto, from the stored torque curve."""
        self._change_wheel_entry(soft_clip=None if value is None else max(0, min(100, int(value))))

    def set_wheel_friction_comp(self, value):
        """The friction compensation in %; None: Auto (half the live friction, bounded)."""
        self._change_wheel_entry(friction_comp=None if value is None else max(0, min(wcal.FRICTION_COMP_MAX_PERCENT, int(value))))

    def start_calibration(self):
        if self.calibration is not None or not self._wheel_supported():
            return
        if self.test is not None and (self.test.is_awaiting_action() or self.test.is_collecting_data()):
            self.ui.info_dialog(_("A wheel test is running."), _("Let it finish first."))
            return
        if self.grab_input:
            # the overlay holds the wheel's input: the calibration would not see the wheel move
            self.ui.info_dialog(_("The wheel's input is grabbed by the overlay."),
                                _("Release it with the toggle buttons first."))
            return
        if not self.ui.confirmation_dialog(
                _("Hands off the wheel: it will turn by itself.") + "\n\n" +
                _("For a few minutes the wheel turns left and right on its own, at times with full force, to "
                  "measure how it responds. Let go of it completely and keep hands, cables and anything else "
                  "clear of the rim. The game's force feedback is switched off meanwhile and everything is put "
                  "back afterwards. Cancel stops it at any time.")):
            return
        device = self.device

        def progress(fraction, text):
            self.ui.safe_call(self.ui.set_calibration_progress, fraction, text)

        cal = wcal.Calibration(wcal.DeviceIO(device), progress, pending_path=self._wheel_pending(),
                               pending_key=wcal.instance_key(device), usb_id=getattr(device, 'usb_id', None),
                               record_dir=os.path.join(self.config_path, 'calibration-runs'))
        cal.store_key = wcal.wheel_key(device)          # the active device when it started: where it is kept
        self.calibration = cal
        self.refresh_wheel_correction()
        self.ui.show_calibration_dialog(cal.cancel)
        self.calibration_thread = Thread(target=self._calibration_worker, args=(cal, device),
                                         name='wheel-calibration', daemon=True)
        self.calibration_thread.start()

    def _calibration_worker(self, cal, device):
        result = error = None
        try:
            result = cal.run()
        except wcal.Aborted as e:
            logging.info("wheel calibration stopped (%s): %s", e.reason, e)
            error = e
        except Exception as e:
            logging.exception("wheel calibration")
            error = e
        self.ui.safe_call(self._calibration_finished, cal, device, result, error)

    def _calibration_finished(self, cal, device, result, error):
        if self.calibration is cal:
            self.calibration = None
            self.calibration_thread = None
        self.ui.close_calibration_dialog()
        if result is not None:
            path = self._wheel_store()
            store = wcal.load_store(path)
            key = getattr(cal, 'store_key', None) or wcal.wheel_key(device)
            old = store.get(key)
            why = wcal.inconsistency(result, (old.get('result') if isinstance(old, dict) else None))
            if why and wcal.valid_entry(old):
                # The new measurement is kept beside the entry, not applied: the previous correction stays
                result['inconsistent'] = why
                old['candidate'] = result
                store[key] = old
                logging.warning("wheel calibration: inconsistent with the previous calibration (%s); "
                                "the previous correction stays applied", why)
            else:
                store[key] = wcal.new_entry(result, old)
            try:
                wcal.save_store(path, store)
            except OSError as e:
                logging.warning("wheel calibration store: %s", e)
            self.apply_wheel_correction()
            self.refresh_wheel_correction()
            if why and wcal.valid_entry(old):
                text = _("This measurement is inconsistent with the previous calibration ({}). The previous "
                         "correction stays applied. Let the wheel cool down and recalibrate?").format(why)
                self.ui.info_dialog(_("Wheel calibrated, but inconsistent."), wcal.summary(result) + "\n\n" + text)
            else:
                self.ui.info_dialog(_("Wheel calibrated."), wcal.summary(result))
        else:
            self.apply_wheel_correction()       # the run put back what was there: the correction goes on again
            self.refresh_wheel_correction()
            if not (isinstance(error, wcal.Aborted) and error.reason == 'cancelled'):
                self.ui.error_dialog(_("The wheel calibration did not finish."), str(error))
        return False

    def cancel_calibration(self, wait=0.0):
        cal, thread = self.calibration, self.calibration_thread
        if cal is None:
            return
        cal.cancel()
        if wait and thread is not None:
            thread.join(wait)

    TEST_OWNER = 'wheel-test'

    def start_test(self):
        # (a running calibration holds the wheel exclusively too: the test is refused below)
        # The test needs the wheel's own forces: Countersteer FFB lets go first (wheel_owner)
        from . import wheel_owner
        path = self.device.dev_path if self.device is not None else None
        if path is not None and not wheel_owner.acquire(path, self.TEST_OWNER, exclusive=True):
            held = wheel_owner.current(path)
            self.ui.info_dialog(_("The wheel is in use by {}: try again in a moment.").format(
                held[0] if held else _("another part of Oversteer")))
            return
        self._test_wheel = path
        try:
            self._start_test()
        except Exception:
            self._release_test_wheel()
            raise

    def _start_test(self):
        def test_callback(name = 'end', message = ''):
            if name == 'end':
                self.ui.safe_call(self.end_test)
            elif name == 'running':
                self.ui.safe_call(self.ui.show_test_running, self.test_run, 1)
            elif name == 'error':
                self.ui.safe_call(self.abort_test, message)
        self.test = Test(self.device, test_callback, {'range': self.model.get_range(),
                'ff_gain': self.model.get_ff_gain(), 'autocenter': self.model.get_autocenter()})
        self.test_run = 0
        self.ui.switch_test_panel(self.test_run)

    def _release_test_wheel(self):
        from . import wheel_owner
        path, self._test_wheel = getattr(self, '_test_wheel', None), None
        if path is not None:
            wheel_owner.release(path, self.TEST_OWNER)

    def abort_test(self, message = ''):
        """A test that could not run or finish: say why and go back to the idle Test tab."""
        self._release_test_wheel()
        self.test = None
        self.test_run = None
        self.ui.error_dialog(_('The wheel test could not be completed.'), message)
        self.ui.switch_test_panel(None)

    def end_test(self):
        if self.test_run in (1, 2) and not self.test.has_output_data():
            self.abort_test(_('No wheel movement could be registered.'))
            return
        if self.test_run == 0:
            self.minimum_level = self.test.get_minimum_level()
        elif self.test_run == 1:
            self.linear_chart = LinearChart(self.test.get_input_values(), self.test.get_output_values(),
                    self.device.get_max_range())
            self.linear_chart.set_minimum_level(self.minimum_level)
        elif self.test_run == 2:
            self._release_test_wheel()          # the last run is over, whatever it found
            self.performance_chart = PerformanceChart(self.test.get_input_values(), self.test.get_output_values(),
                    self.device.get_max_range())
            if self.performance_chart.get_latency() is None:
                self.ui.error_dialog(_('Steering wheel not responding.'), _('No wheel movement could be registered.'))
                self.ui.switch_test_panel(None)
                return
            self.combined_chart = CombinedChart(self.linear_chart, self.performance_chart)
            self.test = None
            self.test_run = None
            self.show_test_results()
            return
        self.next_test()

    def run_test(self):
        self.ui.show_test_running(self.test_run)
        self.test.run(self.test_run)

    def prev_test(self):
        self.test_run -= 1
        if self.test_run == -1:
            self.test_run = None
            self._release_test_wheel()          # backed out of the test
        self.ui.switch_test_panel(self.test_run)
        if self.test_run is None and self.combined_chart is not None:
            self.show_test_results()

    def next_test(self):
        self.test_run += 1
        self.ui.switch_test_panel(self.test_run)
        if self.test_run > 2:
            return

    def show_test_results(self):
        self.ui.test_latency.set_text(format(1000 * self.performance_chart.get_latency(), '.0f'))
        self.ui.test_max_velocity.set_text(format(self.performance_chart.get_max_velocity(), '.0f'))
        self.ui.test_max_accel.set_text(format(self.performance_chart.get_max_accel(), '.0f'))
        self.ui.test_max_decel.set_text(format(self.performance_chart.get_max_decel(), '.0f'))
        self.ui.test_time_to_max_accel.set_text(format(1000 * self.performance_chart.get_time_to_max_accel(), '.0f'))
        self.ui.test_time_to_max_decel.set_text(format(1000 * self.performance_chart.get_time_to_max_decel(), '.0f'))
        self.ui.test_mean_accel.set_text(format(self.performance_chart.get_mean_accel(), '.0f'))
        self.ui.test_mean_decel.set_text(format(self.performance_chart.get_mean_decel(), '.0f'))
        self.ui.test_residual_decel.set_text(format(self.performance_chart.get_residual_decel(), '.0f'))
        self.ui.test_estimated_snr.set_text(format(self.performance_chart.get_estimated_snr(), '.0f'))
        self.ui.test_minimum_level.set_text(format(self.linear_chart.get_minimum_level_percent(), '.1f'))
        self.ui.on_test_ready()

    def import_test_values(self):
        filename = self.ui.file_chooser(_('CSV file to import'), 'open', file_type='csv')
        if filename is None:
            return

        with open(filename) as csv_file:
            lin_input_values = []
            lin_output_values = []
            perf_input_values = []
            perf_output_values = []
            data_block = 0
            csv_reader = csv.reader(csv_file, delimiter=',')
            for row in csv_reader:
                if row[0].startswith('#'):
                    continue
                if row[0] == 'minimum_level':
                    self.minimum_level = row[1]
                elif row[0] == 'linear_data':
                    data_block = 0
                elif row[0] == 'performance_data':
                    data_block = 1
                elif data_block == 0:
                    lin_input_values.append((float(row[0]), float(row[1])))
                    lin_output_values.append((float(row[2]), float(row[3])))
                elif data_block == 1:
                    perf_input_values.append((float(row[0]), float(row[1])))
                    perf_output_values.append((float(row[2]), float(row[3])))

        self.linear_chart = LinearChart(lin_input_values, lin_output_values, self.device.get_max_range())
        self.linear_chart.set_minimum_level(self.minimum_level)
        self.performance_chart = PerformanceChart(perf_input_values, perf_output_values, self.device.get_max_range())
        self.combined_chart = CombinedChart(self.linear_chart, self.performance_chart)

        self.show_test_results()

        self.ui.info_dialog(_("Test data imported."),
            _("New test data imported from CSV file."))

    def export_test_values(self):
        if self.combined_chart is None:
            return

        default_filename = 'report-' + datetime.now().strftime('%Y%m%d%H%M%S') + '.csv'
        filename = self.ui.file_chooser(_('CSV file to export'), 'save', default_filename, 'csv')
        if filename is None:
            return

        with open(filename, mode='w') as csv_file:
            csv_writer = csv.writer(csv_file, delimiter=',', quotechar='"', quoting=csv.QUOTE_MINIMAL)
            csv_writer.writerow(['minimum_level', self.minimum_level])
            csv_writer.writerow(['linear_data'])
            for v1, v2 in zip(self.linear_chart.get_input_values(), self.linear_chart.get_output_values()):
                csv_writer.writerow([format(v1[0], '.5f'), format(v1[1], '.5f'), format(v2[0], '.5f'), format(v2[1], '.5f')])
            csv_writer.writerow(['performance_data'])
            for v1, v2 in zip(self.performance_chart.get_input_values(), self.performance_chart.get_pos_values()):
                csv_writer.writerow([format(v1[0], '.5f'), format(v1[1], '.5f'), format(v2[0], '.5f'), format(v2[1], '.5f')])

        self.ui.info_dialog(_("Test data exported."),
            _("Current test data has been exported to a CSV file."))

    def open_test_chart(self):
        if self.combined_chart is None:
            return

        canvas = self.combined_chart.get_canvas()
        toolbar = self.combined_chart.get_navigation_toolbar(canvas)
        self.ui.show_test_chart(canvas, toolbar)
