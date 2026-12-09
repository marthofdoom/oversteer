# A mouse as a third vibration sensor (developer note)

A dev tool to learn more about what the seat does, not part of the app: nothing in the GUI, the proxy daemon or
the installed files knows about it.

**Why.** The controllers' motion sensors sample at about 250 Hz (DualShock 4) and 230 Hz (Switch Pro) and filter
before that: over about 100 Hz their levels are relative only (`seat_shaker_cal.TRUST_HZ`). A wired full-speed mouse
with a 1 ms interval reports its counts 1000 times a second, so nothing folds under 500 Hz. Held against the seat
it gives the high band a displacement in real units.

**What it can and cannot see.** A mouse measures displacement in counts: at 800 counts per inch one count is 31.75
um. Vibration displacement falls with the square of the frequency: 100 mg RMS is 7 um RMS at 60 Hz and 1 um at
160 Hz. Under about a count of travel the mouse sends little or nothing, so whether it sees a step depends on its
resolution and on the mount. The tool states the floor it uses (the mouse's displacement at rest, never under a
count / sqrt 12) and applies the same rule as for the motion sensors: a reading counts from SNR 10
(`seat_shaker_cal.SNR_MIN`), under it it is "not measurable at this level". The tool never changes the mouse's
resolution (it only asks for it); setting it higher is the vendor software's or the mouse's own button.

**Setup, once, as root** (the mouse's nodes are not readable by a user):

    sudo scripts/dev-sensor-mouse.sh 1532:006b
    sudo scripts/dev-sensor-mouse.sh --remove

One password for this and a proxy reinstall (the script is root already, so it runs the proxy's own install,
`python3 -m oversteer.proxy.install install --specs <dir>`, from this checkout, after the rule):

    sudo scripts/dev-sensor-mouse.sh 1532:006b --with-proxy [--specs DIR]

`DIR` defaults to the app's `~/.var/app/io.github.berarma.Oversteer/config/oversteer/proxies` of the user who ran sudo.

It installs `/etc/udev/rules.d/90-oversteer-dev-sensor-mouse.rules`: a read-only ACL for the user who ran it on
two nodes of exactly that vendor:product, the event node and the raw HID node of its mouse interface (USB HID boot
protocol 02; an input device udev calls a keyboard is never matched), and re-triggers udev for that device only.
The mouse stays the desktop's. The raw node is for the one resolution query below; a raw HID node's requests do
not depend on how it is opened, so this is access to that mouse's settings: dev machines only. No proxy reinstall
is involved.

**Use.** Add `--mouse VID:PID` to the calibration script; `--list --mouse VID:PID` says which nodes it would read:

    scripts/seat-shaker-calibrate.py --check --mouse 1532:006b
    scripts/seat-shaker-calibrate.py --replay CAPTURE --mouse 1532:006b
    scripts/seat-shaker-calibrate.py --check --interact --mouse 1532:006b [--mouse-cpi 1800]

The node is opened read-only and never grabbed (`seat_shaker_calrun.MouseReader`); each report's counts are timed
by the kernel's event time on CLOCK_MONOTONIC, the commands' clock. Per step the log has counts per second, the
displacement RMS in um, and, at the frequency played (an LRA tone) or resolved by the motion sensors (a motor's
speed), the sine fitted to the counts and its acceleration a = (2 pi f)^2 d in mg (`seat_shaker_cal.mouse_figures`).
`--replay` adds counts per second and displacement per second of the drive; `--replay` and `--interact` write the
raw reports (`mouse_t`, `mouse_x`, `mouse_y`, and `mouse_cpi` in the meta) into their npz. A step that only the
mouse measures counts for the check's "one measurable step" like any sensor's.

**Counts per inch**, in this order: `--mouse-cpi N`; else asked of the mouse; else 800, said as an assumption.
- Asked: a Razer mouse answers openrazer's documented protocol over feature report 0, 90 bytes: command class 0x04,
  id 0x85 "get DPI", transaction id per model (`RAZER_DPI`: the Abyssus Essential 1532:006b takes 0xFF, from
  openrazer's `razer_attr_read_dpi`). `razer_report` refuses any command id without the protocol's "get" bit, so
  nothing is ever set. Checked against openrazer's source (class 0x04, id 0x85, size 7, `NOSTORE`, transaction 0xFF for the Abyssus Essential); not tried on the hardware yet.
- Cross-checked: at an ERM step whose motor turns under 100 Hz (where a motion sensor's level is absolute) both see
  one sine. The sensor's acceleration a is a displacement a / (2 pi f)^2; the mouse's fitted sine is so many counts;
  the ratio is um per count (`seat_shaker_cal.mouse_cross`). The check and the replay's ladder print it per step and
  sensor and the median against the figure in use ("agree within a third" or not). It assumes the mouse and the
  sensor ride the same motion, which a mount may not give: a disagreement is a finding about the mount first.

**The sensors' attenuation against frequency** (what the mouse is for). At each tone step where the mouse's fitted
sine and a motion sensor's are both measurable (SNR 10), the log has the sensor's sine over the mouse's
acceleration (`seat_shaker_cal.attenuation`: 1.0 = the sensor reads it as it is) and, at the end of `--check` and
the `--replay` ladder, the table per sensor against frequency (`attenuation_curve`, a median where a frequency was
measured more than once). Over about 100 Hz that table is what could ship as a per-IMU-model correction; it
assumes the mouse and the sensor ride the same motion, which only a fixed mount gives.
