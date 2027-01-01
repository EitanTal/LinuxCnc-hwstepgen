#!/bin/bash
# Takes claude-mill off this Pi again:   bash uninstall.sh
# The configuration folder is only renamed, because your work offsets are in it.
set -e
R=$TEST_ROOT
SUDO=sudo; [ -n "$R" ] && SUDO=
if pgrep -x 'milltask|rtapi_app|linuxcncsvr' >/dev/null; then echo "LinuxCNC is running. Close it first."; exit 1; fi
modules=$R/usr/lib/linuxcnc/modules
[ -z "$R" ] && modules=$(dirname "$(dpkg -L linuxcnc-uspace | grep '/motmod\.so$' | head -1)")
read -rp "Take claude-mill and the motion card driver off this Pi? Type y and Enter: " answer
[ "$answer" = y ] || { echo "Nothing was changed."; exit 1; }
$SUDO rm -f "$modules/motioncard.so" "$R/etc/udev/rules.d/99-motioncard.rules"
[ -z "$R" ] && sudo udevadm control --reload
rm -f "$HOME/Desktop/claude-mill.desktop" "$HOME/Desktop/claude-mill-update.desktop" "$HOME/Desktop/claude-mill-usb-test.desktop"
[ -L "$HOME/Desktop/Dropbox" ] && rm -f "$HOME/Desktop/Dropbox"
c=$HOME/linuxcnc/configs/claude-mill
if [ -e "$c" ]; then
    mv "$c" "$c.removed-$(date +%Y-%m-%d-%H%M%S)"
    echo "The configuration is still in $c.removed-..."
fi
echo "Removed."
