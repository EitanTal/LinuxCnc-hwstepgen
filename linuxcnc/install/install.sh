#!/bin/bash
# Installs claude-mill on the machine's Pi: the motion card driver, the mill's configuration,
# the access rule for the card, and the desktop icons. Run it as yourself, without sudo:
#
#     bash install.sh
#
# It changes no system packages and none of your other LinuxCNC configurations.
# TEST_ROOT is only for trying it out on another computer.

set -e
here=$(cd "$(dirname "$0")" && pwd)
R=$TEST_ROOT
SUDO=sudo; [ -n "$R" ] && SUDO=
CONFIGS=$HOME/linuxcnc/configs
DROPBOX=$HOME/linuxcnc/nc_files/dropbox
RULE=$R/etc/udev/rules.d/99-motioncard.rules
stop() { echo; echo "STOPPED: $*"; echo "Nothing was changed."; exit 1; }

[ "$(id -u)" != 0 ] || stop "run it without sudo. It asks for sudo itself where it needs it"
echo "claude-mill, $(cat "$here/files/version.txt")"
echo

# ---------- checks, nothing gets changed ----------
[ "$(dpkg --print-architecture)" = armhf ] || stop "this is not a 32-bit Raspberry Pi system (armhf)"
if [ -z "$R" ]; then
    version=$(dpkg-query -W -f='${db:Status-Status} ${Version}' linuxcnc-uspace 2>/dev/null || true)
    case "$version" in
        "installed 1:2.8.4"*|"installed 2.8.4"*) ;;
        *) stop "the driver is made for LinuxCNC 2.8.4 (linuxcnc-uspace), and this is: ${version:-not installed}" ;;
    esac
    modules=$(dirname "$(dpkg -L linuxcnc-uspace | grep '/motmod\.so$' | head -1)")
else
    modules=$R/usr/lib/linuxcnc/modules
fi
[ -f "$modules/motmod.so" ] || stop "can't find LinuxCNC's driver folder"
[ -f "$modules/hal_pi_gpio.so" ] || stop "hal_pi_gpio is missing. It switches the power relays"
if pgrep -x 'milltask|rtapi_app|linuxcncsvr' >/dev/null; then stop "LinuxCNC is running. Close it first"; fi
(cd "$here/files" && md5sum --quiet -c md5sums.txt) || stop "a file is damaged or missing. Refresh Dropbox and try again"

echo "This will put:"
echo "  the driver         in $modules/motioncard.so"
echo "  the configuration  in $CONFIGS/claude-mill"
echo "  the access rule    in $RULE"
echo "  icons              on the desktop: 'Claude Mill', 'Claude Mill update' and 'Dropbox'"
[ -e "$CONFIGS/claude-mill" ] && echo "The claude-mill that's there now is kept, with today's date in its name."
echo
read -rp "Go ahead? Type y and Enter: " answer
[ "$answer" = y ] || stop "you didn't type y"

# ---------- install ----------
$SUDO install -m 644 "$here/files/motioncard.so" "$modules/motioncard.so"

$SUDO install -m 644 "$here/files/99-motioncard.rules" "$RULE"
if [ -z "$R" ]; then
    sudo udevadm control --reload
    sudo udevadm trigger --action=change --subsystem-match=hidraw
    sudo udevadm trigger --action=change --subsystem-match=usb --attr-match=idVendor=0483
    udevadm settle -t 5 || true
fi

mkdir -p "$CONFIGS"
old=
if [ -e "$CONFIGS/claude-mill" ]; then
    old=$CONFIGS/claude-mill.old-$(date +%Y-%m-%d-%H%M%S)
    mv "$CONFIGS/claude-mill" "$old"
fi
cp -r "$here/files/claude-mill" "$CONFIGS/claude-mill"
cp "$here/files/usb-delay-test.py" "$here/files/version.txt" "$here/files/update.sh" "$CONFIGS/claude-mill/"
# the work offsets and the tool table belong to the machine, not to the installer
[ -n "$old" ] && for f in linuxcnc.var tool.tbl; do [ -f "$old/$f" ] && cp -p "$old/$f" "$CONFIGS/claude-mill/"; done

mkdir -p "$HOME/Desktop"
cat > "$HOME/Desktop/claude-mill.desktop" <<END
[Desktop Entry]
Version=1.0
Type=Application
Name=Claude Mill
Comment=LinuxCNC with the USB motion card
Exec=linuxcnc $CONFIGS/claude-mill/claude-mill.ini
Icon=linuxcncicon
Terminal=false
END
cat > "$HOME/Desktop/claude-mill-update.desktop" <<END
[Desktop Entry]
Version=1.0
Type=Application
Name=Claude Mill update
Comment=Downloads the newest version from Dropbox and installs it
Exec=bash $CONFIGS/claude-mill/update.sh
Icon=system-software-update
Terminal=true
END
chmod +x "$HOME/Desktop/claude-mill.desktop" "$HOME/Desktop/claude-mill-update.desktop"
# a link to the folder, unless something else has that name already
if [ -d "$DROPBOX" ] && { [ -L "$HOME/Desktop/Dropbox" ] || [ ! -e "$HOME/Desktop/Dropbox" ]; }; then
    ln -sfn "$DROPBOX" "$HOME/Desktop/Dropbox"
fi
rm -f "$HOME/Desktop/claude-mill-usb-test.desktop"      # earlier versions put it there

echo
echo "Installed."
[ -n "$old" ] && echo "The previous one is in $old. Work offsets and tool table were taken over. Changes you made to other files weren't."
if [ -z "$R" ] && ! id -nG | grep -qw plugdev; then echo "NOTE: $USER is not in the group plugdev, so LinuxCNC can't open the card yet. Tell Claude."; fi
echo "Next: double-click 'Claude Mill'."
