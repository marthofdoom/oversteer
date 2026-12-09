#!/bin/sh
# Developer aid, not part of the app: lets the logged-in user READ one wired mouse that is held against the seat as a
# third vibration sensor for scripts/seat-shaker-calibrate.py --mouse (docs/dev/sensor-mouse.md). Run once as root:
#
#   sudo scripts/dev-sensor-mouse.sh 1532:006b                    # install the rule and apply it to the mouse now
#   sudo scripts/dev-sensor-mouse.sh --remove                     # take the rule and the access away again
#   sudo scripts/dev-sensor-mouse.sh 1532:006b --with-proxy [--specs DIR]
#                                                                 # the same, then the proxy service installed again
#                                                                 # from this checkout: one password for both
#                                                                 # (DIR defaults to the Flatpak app's proxies folder)
#
# What it installs: /etc/udev/rules.d/90-oversteer-dev-sensor-mouse.rules, which gives that user (the one who ran
# sudo or pkexec) a read-only ACL on two nodes of exactly that vendor:product: the event node and the raw HID node
# of its MOUSE interface (USB HID boot protocol 02). A keyboard interface of the same device (protocol 01, or an
# input device udev calls a keyboard) is never matched. The mouse stays the desktop's: nothing is hidden or grabbed.
# The raw node is for one query, the resolution the mouse is set to (a Razer "get DPI"); a raw HID node's requests
# do not depend on how it is opened, so read access to it is access to that mouse's settings. Dev machines only.
# Only that device is re-triggered. The proxy daemon is not touched and needs no reinstall for this.
set -eu
RULE=/etc/udev/rules.d/90-oversteer-dev-sensor-mouse.rules
ID=""; REMOVE=0; PROXY=0; SPECS=""; WANT_SPECS=0
for arg in "$@"; do
    if [ "$WANT_SPECS" = 1 ]; then SPECS="$arg"; WANT_SPECS=0; continue; fi
    case "$arg" in
        --remove) REMOVE=1 ;;
        --with-proxy) PROXY=1 ;;
        --specs) WANT_SPECS=1 ;;
        [0-9a-fA-F][0-9a-fA-F][0-9a-fA-F][0-9a-fA-F]:[0-9a-fA-F][0-9a-fA-F][0-9a-fA-F][0-9a-fA-F])
            ID=$(echo "$arg" | tr 'A-F' 'a-f') ;;
        *) echo "usage: $0 <vendor:product> [--with-proxy [--specs DIR]] | --remove"; exit 2 ;;
    esac
done
[ "$WANT_SPECS" = 0 ] || { echo "--specs needs a folder"; exit 2; }
[ "$(id -u)" = 0 ] || { echo "run as root: sudo $0 $*"; exit 1; }
WHO="${SUDO_UID:-${PKEXEC_UID:-}}"
SETFACL=$(command -v setfacl) || { echo "setfacl is not installed (the acl package)"; exit 1; }

nodes() {       # the device nodes of the mouse interfaces of vendor:product $1, from sysfs (nothing is opened)
    for dev in /sys/bus/usb/devices/*; do
        [ "$(cat "$dev/idVendor" 2>/dev/null):$(cat "$dev/idProduct" 2>/dev/null)" = "$1" ] || continue
        for face in "$dev":*; do
            [ "$(cat "$face/bInterfaceClass" 2>/dev/null)$(cat "$face/bInterfaceSubClass" 2>/dev/null)$(cat "$face/bInterfaceProtocol" 2>/dev/null)" = "030102" ] || continue
            find "$face/" -maxdepth 6 \( -name 'event[0-9]*' -o -name 'hidraw[0-9]*' \) 2>/dev/null | while read -r entry; do
                case "$(basename "$entry")" in
                    event*) echo "/dev/input/$(basename "$entry")" ;;
                    hidraw[0-9]*) [ -e "$entry/dev" ] && echo "/dev/$(basename "$entry")" ;;
                esac
            done
        done
    done | sort -u
}

retrigger() {   # udev looks again at that one device's input and hidraw nodes
    for dev in /sys/bus/usb/devices/*; do
        [ "$(cat "$dev/idVendor" 2>/dev/null):$(cat "$dev/idProduct" 2>/dev/null)" = "$1" ] || continue
        udevadm trigger --action=change --subsystem-match=input --subsystem-match=hidraw --parent-match="$dev"
    done
    udevadm settle --timeout=5 || true
}

if [ "$REMOVE" = 1 ]; then
    if [ -f "$RULE" ]; then
        OLD=$(sed -n 's/^# mouse: \(.*\)$/\1/p' "$RULE"); OLDWHO=$(sed -n 's/^# user: \(.*\)$/\1/p' "$RULE")
        rm -f "$RULE"
        udevadm control --reload
        if [ -n "$OLD" ] && [ -n "$OLDWHO" ]; then
            for node in $(nodes "$OLD"); do "$SETFACL" -x "u:$OLDWHO" "$node" 2>/dev/null || true; done
        fi
        echo "removed $RULE and the access it gave"
    else
        echo "nothing to remove ($RULE is not there)"
    fi
    exit 0
fi
[ -n "$ID" ] || { echo "usage: $0 <vendor:product> [--with-proxy [--specs DIR]] | --remove"; exit 2; }
[ -n "$WHO" ] || { echo "run it through sudo or pkexec: the access goes to the user who did"; exit 1; }
VID=${ID%:*}; PID=${ID#*:}
# The interface is matched first (class and protocol sit on the USB interface, vendor and product on the device
# above it, and one rule's ATTRS all have to match on the same parent), then the device, then what udev's own
# input_id said of the event node.
cat > "$RULE" <<RULES
# Countersteer developer aid (scripts/dev-sensor-mouse.sh): read access for one user to one mouse's event and raw
# HID node, for seat-shaker-calibrate.py --mouse. Not installed by the app. Remove: dev-sensor-mouse.sh --remove
# mouse: $ID
# user: $WHO
ACTION=="remove", GOTO="oversteer_dev_mouse_end"
SUBSYSTEM!="input|hidraw", GOTO="oversteer_dev_mouse_end"
SUBSYSTEMS=="usb", ATTRS{bInterfaceClass}=="03", ATTRS{bInterfaceSubClass}=="01", ATTRS{bInterfaceProtocol}=="02", ENV{.OVERSTEER_DEV_MOUSE}="1"
ENV{.OVERSTEER_DEV_MOUSE}!="1", GOTO="oversteer_dev_mouse_end"
SUBSYSTEM=="input", KERNEL=="event*", ATTRS{idVendor}=="$VID", ATTRS{idProduct}=="$PID", ENV{ID_INPUT_MOUSE}=="1", ENV{ID_INPUT_KEYBOARD}!="1", RUN+="$SETFACL -m u:$WHO:r \$devnode"
SUBSYSTEM=="hidraw", KERNEL=="hidraw*", ATTRS{idVendor}=="$VID", ATTRS{idProduct}=="$PID", RUN+="$SETFACL -m u:$WHO:r \$devnode"
LABEL="oversteer_dev_mouse_end"
RULES
chmod 644 "$RULE"
udevadm control --reload
retrigger "$ID"
FOUND=$(nodes "$ID")
if [ -z "$FOUND" ]; then
    echo "installed $RULE; no mouse $ID is plugged in now (it applies when one is)"
else
    echo "installed $RULE for uid $WHO:"
    for node in $FOUND; do echo "  $node  $(getfacl -cp "$node" 2>/dev/null | grep "^user:$WHO:" || echo '(no ACL yet: replug the mouse)')"; done
fi
if [ "$PROXY" = 1 ]; then
    # The proxy service installed again from this checkout (oversteer/proxy/install.py, as the app's own install runs
    # it, already root here): the same password prompt covers both.
    REPO=$(cd "$(dirname "$0")/.." && pwd)
    if [ -z "$SPECS" ]; then
        HOME_OF=$(getent passwd "$WHO" | cut -d: -f6)
        SPECS="$HOME_OF/.var/app/io.github.berarma.Oversteer/config/oversteer/proxies"
    fi
    [ -d "$SPECS" ] || { echo "no specs folder $SPECS (--specs DIR)"; exit 1; }
    echo "installing the proxy service from $REPO with the specs in $SPECS"
    PYTHONPATH="$REPO" python3 -m oversteer.proxy.install install --specs "$SPECS"
fi
