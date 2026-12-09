#!/bin/sh
# Read-only: the USB output a device is SENT, with times, from usbmon's text interface. For seeing the bytes that
# go to a controller at "off" while seat-shaker-calibrate.py --off-ab runs. Needs root (debugfs). Nothing is written
# to any device.
#
#   sudo scripts/usbmon-capture.sh 054c:05c4 60 /tmp/ds4-usbmon.txt
#
# A DualShock 4's rumble on USB: interrupt OUT (lines "Io"), report 05; data byte 4 is the weak motor, byte 5 the
# strong one (the line's data words: "05ff0000 WWSS...."). Columns: time in microseconds, S submit / C complete,
# type:bus:device:endpoint.
set -eu
ID="${1:?vendor:product, e.g. 054c:05c4}"; SECS="${2:-60}"; OUT="${3:-/tmp/usbmon-$$.txt}"
LINE=$(lsusb -d "$ID" | head -n 1)
[ -n "$LINE" ] || { echo "no USB device $ID"; exit 1; }
BUS=$(echo "$LINE" | sed -n 's/^Bus \([0-9]*\) Device \([0-9]*\).*/\1/p' | sed 's/^0*//')
DEV=$(echo "$LINE" | sed -n 's/^Bus \([0-9]*\) Device \([0-9]*\).*/\2/p')
modprobe usbmon
mountpoint -q /sys/kernel/debug || mount -t debugfs none /sys/kernel/debug
echo "bus $BUS device $DEV for $SECS s -> $OUT"
# (submissions of output transfers to that device only: interrupt OUT and control OUT)
timeout "$SECS" cat "/sys/kernel/debug/usb/usbmon/${BUS}u" | grep -E " S (Io|Co):${BUS}:${DEV}:" > "$OUT" || true
[ -n "${SUDO_UID:-}" ] && chown "$SUDO_UID" "$OUT" || true
wc -l "$OUT"
