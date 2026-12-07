import argparse
from locale import gettext as _
import logging
import os
import subprocess
from .device_manager import DeviceManager
from .model import Model
from . import beamng_mod, buildinfo, car_data, diagnostics, stage_tables
import sys
from xdg.BaseDirectory import save_config_path

class Application:

    def __init__(self, version, pkgdatadir, icondir):
        self.version = version
        self.datadir = pkgdatadir
        stage_tables.DATADIR = pkgdatadir
        car_data.DATADIR = pkgdatadir
        beamng_mod.DATADIR = pkgdatadir
        self.icondir = icondir
        self.udev_path = self.datadir + '/udev/'
        self.target_dir = '/etc/udev/rules.d/'
        self.profile_path = os.path.join(save_config_path('oversteer'), 'profiles')
        self.device_manager = None

        if not os.path.isdir(self.udev_path):
            self.udev_path = None

    def run(self, argv):
        parser = argparse.ArgumentParser(prog=argv[0], description=_("Oversteer - Steering Wheel Manager"))
        parser.add_argument('command', nargs='*', help=_("Run as command's companion"))
        parser.add_argument('--device', help=_("Device path"))
        parser.add_argument('--list', action='store_true', help=_("list connected devices"))
        parser.add_argument('--mode', help=_("set the compatibility mode"))
        parser.add_argument('--range', type=int, help=_("set the rotation range [40-900]"))
        parser.add_argument('--sensitivity', type=int, help=_("set the steering sensitivity [0-100, 50 = linear]"))
        parser.add_argument('--combine-pedals', type=int, dest='combine_pedals', help=_("combine pedals [0-2]"))
        parser.add_argument('--invert-pedals', type=int, dest='invert_pedals',
                help=_("invert pedals, bit mask: 1 clutch, 2 accelerator, 4 brakes, 7 all"))
        parser.add_argument('--ffb', dest='ffb_enabled', action='store_true', default=None, help=_("enable force feedback"))
        parser.add_argument('--no-ffb', dest='ffb_enabled', action='store_false', default=None, help=_("disable force feedback"))
        parser.add_argument('--inertia-mode', dest='inertia_mode', action='store_true', default=None,
                help=_("render inertia effects from wheel acceleration"))
        parser.add_argument('--no-inertia-mode', dest='inertia_mode', action='store_false', default=None,
                help=_("play inertia effects as a damper (like Windows)"))
        parser.add_argument('--autocenter', type=int, help=_("set the autocenter strength [0-100]"))
        parser.add_argument('--ff-gain', type=int, help=_("set the FF gain [0-150, above 100 clips]"))
        parser.add_argument('--autocenter-persistent', dest='autocenter_persistent', action='store_true', default=None,
                help=_("keep the centering spring on in games"))
        parser.add_argument('--no-autocenter-persistent', dest='autocenter_persistent', action='store_false', default=None,
                help=_("let games turn the centering spring off"))
        parser.add_argument('--app-gain', dest='app_gain', action='store_true', default=None,
                help=_("let games adjust the FF gain"))
        parser.add_argument('--no-app-gain', dest='app_gain', action='store_false', default=None,
                help=_("ignore FF gain changes from games"))
        parser.add_argument('--spring-level', type=int, help=_("set the spring level [0-100]"))
        parser.add_argument('--damper-level', type=int, help=_("set the damper level [0-100]"))
        parser.add_argument('--friction-level', type=int, help=_("set the friction level [0-100]"))
        parser.add_argument('--rumble-level', type=int, help=_("set the rumble vibration level [0-100]"))
        parser.add_argument('--ffb-leds', action='store_true', default=None, help=_("enable FFBmeter leds"))
        parser.add_argument('--no-ffb-leds', dest='ffb_leds', action='store_false', default=None, help=_("disable FFBmeter leds"))
        parser.add_argument('--center-wheel', action='store_true', default=None, help=_("center wheel"))
        parser.add_argument('--no-center-wheel', dest='center_wheel', action='store_false', default=None, help=_("don't center wheel"))
        parser.add_argument('--start-manually', action='store_true', default=None, help=_("run command manually"))
        parser.add_argument('--no-start-manually', dest='start_manually', action='store_false', default=None,
                help=_("don't run command manually"))
        parser.add_argument('-p', '--profile', help=_("load settings from a profile"))
        parser.add_argument('-g', '--gui', action='store_true', help=_("start the GUI"))
        parser.add_argument('--debug', action='store_true', help=_("enable debug output"))
        parser.add_argument('--diagnostics-bundle', metavar='PATH',
                help=_("write a zip of the logs, the latest captures and the versions to PATH, for a bug report"))
        parser.add_argument('--retime-from-captures', action='store_true',
                help=_("re-time the stored runs from the captures with the current finish rules, then exit "
                       "(close Oversteer first; the database is backed up)"))
        parser.add_argument('--retime-dry-run', action='store_true',
                help=_("with --retime-from-captures: only say what would change"))
        parser.add_argument('--proxy-list', action='store_true', help=_("list proxy devices and their state"))
        parser.add_argument('--proxy-run', metavar='ID', action='append',
                help=_("run a proxy in the foreground (for testing; repeatable)"))
        parser.add_argument('--proxy-daemon', action='store_true',
                help=_("run all enabled proxies until stopped (used by oversteer-proxy.service)"))
        parser.add_argument('--proxy-install', action='store_true',
                help=_("install the proxy service, hide rules and enabled proxies (asks for the administrator password)"))
        parser.add_argument('--proxy-remove', action='store_true', help=_("remove the proxy service and hide rules"))
        parser.add_argument('--version', action='store_true', help=_("show version"))

        args = parser.parse_args(argv[1:])
        argc = len(sys.argv[1:])

        if args.version:
            print("Oversteer v" + self.version)
            exit(0)

        if args.debug:
            argc -= 1

        proxy_command = args.proxy_list or args.proxy_run or args.proxy_daemon or args.proxy_install \
            or args.proxy_remove
        # The proxy service runs as root: no log file in a user's folder from it
        # The Settings preference makes the log file DEBUG; only --debug does the same for stderr
        file_debug = diagnostics.read_debug_preference(os.path.join(save_config_path('oversteer'), 'config.ini'))
        diagnostics.setup(debug=args.debug, file_debug=file_debug, to_file=not proxy_command)
        diagnostics.install_excepthooks()
        logging.info("Oversteer %s (build %s) starting: %s", self.version, buildinfo.BUILD, ' '.join(argv[1:]))

        if args.diagnostics_bundle:
            exit(self.write_diagnostics_bundle(args.diagnostics_bundle))

        if args.retime_dry_run:
            args.retime_from_captures = True            # a dry run alone means a dry-run re-timing
        if args.retime_from_captures:
            from . import data_repair
            exit(data_repair.run_retime(os.path.join(diagnostics.data_home(), 'oversteer', 'telemetry.db'),
                                        dry_run=args.retime_dry_run))

        if proxy_command:
            exit(self.run_proxy_command(args, argv))

        self.device_manager = DeviceManager()
        self.device_manager.start()

        if args.list:
            argc -= 1
            devices = self.device_manager.get_devices()
            print(_("Devices found:"))
            for device in devices:
                print("  {}: {}".format(device.dev_name, device.name))
            exit(0)

        if args.profile is not None:
            profile_file = os.path.join(self.profile_path, args.profile + '.ini')
            if not os.path.exists(profile_file):
                print(_("This profile doesn't exist."))
                exit(-1)

        if args.device is not None:
            argc -= 1

        start_gui = args.gui or argc == 0

        device = None
        if args.device is not None:
            if os.path.exists(args.device):
                device = self.device_manager.get_device(os.path.realpath(args.device))
        else:
            device = self.device_manager.first_device()

        if not start_gui and device and not device.check_permissions():
            if self.udev_path:
                print(_("You don't have the required permissions to change your wheel settings.") + " " +
                        _("You can fix it yourself by copying the files in {} to the {} directory and rebooting.")
                        .format(self.udev_path, self.target_dir))
            else:
                print(_("You don't have the required permissions to change your wheel settings."))
            exit(-1)

        if not device:
            print(_("No device available."))

        model = Model(device)

        if args.profile is not None:
            profile_file = os.path.join(self.profile_path, args.profile + '.ini')
            model.load(profile_file)
        if args.mode is not None:
            model.set_mode(args.mode)
        if args.range is not None:
            model.set_range(args.range)
        if args.sensitivity is not None:
            model.set_sensitivity(args.sensitivity)
        if args.combine_pedals is not None:
            model.set_combine_pedals(args.combine_pedals)
        if args.invert_pedals is not None:
            # an explicit setting is not overridden by the GUI's default
            self.invert_pedals_from_cli = True
            model.set_invert_pedals(args.invert_pedals)
        if args.ffb_enabled is not None:
            model.set_ffb_enabled(args.ffb_enabled)
        if args.autocenter is not None:
            model.set_autocenter(args.autocenter)
        if args.ff_gain is not None:
            model.set_ff_gain(args.ff_gain)
        if args.autocenter_persistent is not None:
            model.set_autocenter_persistent(args.autocenter_persistent)
        if args.app_gain is not None:
            model.set_app_gain(args.app_gain)
        if args.inertia_mode is not None:
            model.set_inertia_mode(args.inertia_mode)
        if args.spring_level is not None:
            model.set_spring_level(args.spring_level)
        if args.damper_level is not None:
            model.set_damper_level(args.damper_level)
        if args.friction_level is not None:
            model.set_friction_level(args.friction_level)
        if args.rumble_level is not None:
            model.set_rumble_level(args.rumble_level)
        if args.ffb_leds is not None:
            model.set_ffb_leds(1 if args.ffb_leds else 0)
        if args.center_wheel is not None:
            model.set_center_wheel(1 if args.center_wheel else 0)

        if start_gui:
            self.args = args
            from oversteer.gui import Gui
            Gui(self, model, argv)
            return

        if device and device.has_pedal_response():
            # The input device may not have opened when the model was made
            model.refresh_pedal_responses()
        model.flush_device()
        if args.command:
            subprocess.Popen(args.command, shell=True)

    def write_diagnostics_bundle(self, path):
        folder = os.path.join(diagnostics.data_home(), 'oversteer', 'captures')
        config_file = os.path.join(save_config_path('oversteer'), 'config.ini')
        try:
            count = diagnostics.make_bundle(path, self.version, folder, config_file)
        except OSError as e:
            print(_("Can't write {}: {}").format(path, e))
            return 1
        print(_("Diagnostics bundle written to {} ({} files, no database).").format(path, count))
        return 0

    def run_proxy_command(self, args, argv):
        import signal
        import time
        from oversteer.proxy.manager import ProxyManager, STATUS_FILE, BUILTIN_DIR, SYSTEM_DIR, user_dir

        if args.proxy_install:
            from oversteer.proxy import install
            return install.install()
        if args.proxy_remove:
            from oversteer.proxy import install
            return install.remove()

        if args.proxy_list:
            manager = ProxyManager()
            manager.load()
            running = {p['id']: p for p in (ProxyManager.read_status() or {}).get('proxies', [])}
            for spec in manager.specs.values():
                state = running.get(spec.id, {}).get('state', 'not running')
                where = 'built-in' if spec.builtin else spec.path
                print("{:<28} {:<9} {:<12} {}".format(spec.id, 'enabled' if spec.enabled else 'disabled', state, spec.name))
                print("    {}".format(where))
                for key, src in spec.sources.items():
                    node = running.get(spec.id, {}).get('sources', {}).get(key)
                    print("    source {:<10} {:04x}:{:04x} {}".format(key, src.vendor or 0, src.product or 0, node or ''))
            for path, err in manager.errors:
                print("error in {}: {}".format(path, err))
            return 0

        if args.proxy_daemon:
            manager = ProxyManager(dirs=[BUILTIN_DIR, SYSTEM_DIR], status_file=STATUS_FILE)
            manager.load()
            from oversteer.proxy.daemon import start_shaker_broker
            start_shaker_broker(manager)            # the hidden seat-shaker controllers' channel, as the service has it
            manager.start()
        else:
            manager = ProxyManager()
            manager.load()
            missing = [i for i in args.proxy_run if i not in manager.specs]
            if missing:
                print(_("Unknown proxy: {}").format(', '.join(missing)))
                return 1
            manager.start(only=args.proxy_run)

        stop = {'now': False}

        def handler(signum, frame):
            stop['now'] = True
        signal.signal(signal.SIGTERM, handler)
        signal.signal(signal.SIGINT, handler)
        last = None
        while not stop['now']:
            time.sleep(0.5)
            if not args.proxy_daemon:
                desc = manager.describe()
                if desc != last:
                    print(desc, flush=True)
                    last = desc
        manager.stop()
        return 0

