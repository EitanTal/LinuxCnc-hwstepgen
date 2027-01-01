#!/bin/bash
# The 'Claude Mill update' icon: gets the newest package from Dropbox and starts its installer.
# It only downloads the package's own folder. Your other files in Dropbox stay as they are here.
# In one function, because the installer moves this file away while it runs.
update() {
    package=$HOME/linuxcnc/nc_files/dropbox/claude-mill-install
    echo "Installed now: $(cat "$HOME/linuxcnc/configs/claude-mill/version.txt" 2>/dev/null || echo nothing)"
    echo "Downloading from Dropbox..."
    if rclone sync "dropbox:/Apps/Gcode sender/claude-mill-install" "$package"; then
        echo
        bash "$package/install.sh"
    else
        echo
        echo "STOPPED: the download didn't work. Is the internet on? Nothing was installed."
    fi
    echo
    read -rp "Press Enter to close this window. "
    exit
}
update
