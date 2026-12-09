app_id = 'io.github.berarma.Oversteer'

desktop_conf = configuration_data()
desktop_conf.set('bindir', join_paths(prefix, get_option('bindir')))

tmp_desktop_file = configure_file(
  input: app_id + '.desktop.in',
  output: app_id + '.desktop.tmp',
  configuration: desktop_conf
)

desktop_file = i18n.merge_file(
  input: tmp_desktop_file,
  output: app_id + '.desktop',
  type: 'desktop',
  po_dir: '../po',
  install: true,
  install_dir: join_paths(get_option('datadir'), 'applications')
)

appstream_file = i18n.merge_file(
  input: app_id + '.appdata.xml.in',
  output: app_id + '.appdata.xml',
  po_dir: '../po',
  install: true,
  install_dir: join_paths(get_option('datadir'), 'metainfo')
)

icondir = join_paths(get_option('datadir'), 'icons/hicolor/scalable/apps')
install_data(app_id + '.svg',
  install_dir: icondir
)

install_subdir('udev',
  install_dir: udev_rules_dir,
  strip_directory: true
)

# Shared-memory telemetry bridge (runs inside the game's Proton prefix) and
# the Steam launcher that starts it alongside the game.
install_data('telemetry/oversteer-run',
  install_dir: get_option('bindir'),
  install_mode: 'rwxr-xr-x'
)
install_data('telemetry/oversteer-shm-bridge.exe', 'telemetry/oversteer-shm-bridge.c',
  install_dir: join_paths(get_option('libdir'), 'oversteer')
)
# EA SPORTS WRC: Oversteer's packet structure, for the game's telemetry/udp
# folder (the Telemetry tab copies the same text)
install_data('telemetry/eawrc/oversteer.json',
  install_dir: join_paths(get_option('datadir'), 'oversteer', 'telemetry', 'eawrc')
)
# Countersteer's BeamNG.drive mod (sources of mods/countersteer_ffb.zip): oversteer/beamng_mod.py
install_subdir('beamng',
  install_dir: join_paths(get_option('datadir'), 'oversteer')
)
# The stage tables of the rally games that name no stage (DiRT Rally 2.0,
# WRC Generations, Assetto Corsa Rally): oversteer/stage_tables.py
install_subdir('telemetry/stages',
  install_dir: join_paths(get_option('datadir'), 'oversteer', 'telemetry')
)
# The shipped car data (Assetto Corsa Rally: torque curves, gearing and
# limiters from the game's files): oversteer/car_data.py
install_subdir('telemetry/cars',
  install_dir: join_paths(get_option('datadir'), 'oversteer', 'telemetry')
)
# How each coaching aspect is derived and what each game gives: oversteer/coaching_matrix.py
install_subdir('telemetry/coaching', install_dir: join_paths(get_option('datadir'), 'oversteer', 'telemetry'))
# The phyphox experiment the seat-shaker calibration reads on the user's phone (acceleration and microphone): docs/seat-shaker.md
install_data('phyphox/countersteer-seat-shaker.phyphox',
  install_dir: join_paths(get_option('datadir'), 'oversteer', 'phyphox')
)
# The read-only telemetry web page (served by oversteer/telemetry_web.py
# when the Telemetry tab turns it on)
install_data('telemetry/web/index.html',
  install_dir: join_paths(get_option('datadir'), 'oversteer', 'telemetry', 'web')
)

# ---- Tests ----

appstream_util = find_program('appstream-util', required: false)
if appstream_util.found()
  test('Validate appstream file', appstream_util,
    args: ['validate-relax', appstream_file]
  )
endif

desktop_utils = find_program('desktop-file-validate', required: false)
if desktop_utils.found()
  test('Validate desktop file', desktop_utils,
    args: [desktop_file]
  )
endif
