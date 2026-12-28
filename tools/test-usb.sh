#!/bin/bash
# Runs the USB round-trip test. In VSCode: Terminal > Run Task > Test USB link.
#
# Linux only lets root open this kind of USB device by default. The first time, this asks
# for your password (in a window) to install a rule that lets you open the card.

cd "$(dirname "$0")/.." || exit 1
RULE=/etc/udev/rules.d/70-motion-card.rules

card() {
    local d
    for d in /sys/class/hidraw/hidraw*; do
        grep -qi 'HID_ID=0003:00000483:0000575A' "$d/device/uevent" 2>/dev/null && echo "/dev/$(basename "$d")" && return
    done
}

dev=$(card)
if [ -n "$dev" ] && [ ! -w "$dev" ]; then
    echo "Asking for your password once, to allow access to the card ($RULE)"
    pkexec sh -c "echo 'SUBSYSTEM==\"hidraw\", ATTRS{idVendor}==\"0483\", ATTRS{idProduct}==\"575a\", TAG+=\"uaccess\"' > $RULE &&
        udevadm control --reload && udevadm trigger --subsystem-match=hidraw && udevadm settle"
    sleep 1
    [ -w "$dev" ] || { echo "Still no access. Unplug the card, plug it back in, and run this again."; exit 1; }
fi
exec python3 pythons/usb_roundtrip.py "$@"
