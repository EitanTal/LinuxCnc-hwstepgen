#!/bin/bash
# Installs OpenOCD (flash/debug through the ST-LINK) into ~/opt/openocd, then checks
# that the ST-LINK can see the chip. Needs no sudo and never flashes anything.
# Safe to run as often as you like. The output is also saved to Debug/setup.log.

VER=0.12.0-7
SHA=94b3790983beaf8ed57e646c0620dd66d705fddae03d290823a6ed3b439468d6
FILE=xpack-openocd-$VER-linux-x64.tar.gz
URL=https://github.com/xpack-dev-tools/openocd-xpack/releases/download/v$VER/$FILE
DEST=$HOME/opt/openocd
REPO=$(cd "$(dirname "$0")/.." && pwd)

install_openocd() {
    if [ -x "$DEST/bin/openocd" ]; then echo "OpenOCD: already installed"; return 0; fi
    if [ -e "$DEST" ]; then echo "PROBLEM: $DEST exists but isn't OpenOCD. Not touching it."; return 1; fi
    local tmp; tmp=$(mktemp -d) || return 1
    echo "OpenOCD: downloading..."
    if command -v curl >/dev/null; then curl -fsSL -o "$tmp/$FILE" "$URL"
    else wget -q -O "$tmp/$FILE" "$URL"; fi
    if ! echo "$SHA  $tmp/$FILE" | sha256sum -c --status; then
        echo "PROBLEM: the download failed or is damaged"; rm -rf "$tmp"; return 1
    fi
    mkdir -p "$HOME/opt" && tar xf "$tmp/$FILE" -C "$tmp" && mv "$tmp/xpack-openocd-$VER" "$DEST"
    local ok=$?
    rm -rf "$tmp"
    [ $ok = 0 ] && echo "OpenOCD: installed in $DEST" || echo "PROBLEM: could not install into $DEST"
    return $ok
}

check_chip() {
    echo
    echo "ST-LINK on USB: $(lsusb | grep -i 'st-\?link\|0483:37' || echo 'not found')"
    local out
    out=$(timeout 20 "$DEST/bin/openocd" -f interface/stlink.cfg -f target/stm32u5x.cfg \
          -c "init; targets; exit" 2>&1)
    echo "$out"
    echo
    if   grep -q 'Cortex-M33' <<<"$out" && ! grep -q '^Error' <<<"$out"; then echo "RESULT: OK, the ST-LINK sees the chip"
    elif grep -q 'open failed' <<<"$out"; then echo "RESULT: no ST-LINK. Is it plugged in? If it is, unplug and replug it."
    else echo "RESULT: the ST-LINK is there, but it can't talk to the chip. Is the card powered and wired?"; fi
}

{
    date
    grep PRETTY_NAME /etc/os-release
    echo "Compiler: $(arm-none-eabi-gcc --version 2>&1 | head -1)"
    echo "Debugger: $(gdb-multiarch --version 2>&1 | head -1)"
    echo "VSCode: $(readlink -f "$(command -v code)" 2>/dev/null || echo 'no code command')"
    echo "VSCode flatpak: $(flatpak list --app 2>/dev/null | grep -i 'code\|codium' || echo none)"
    install_openocd && check_chip
} 2>&1 | { mkdir -p "$REPO/Debug"; tee "$REPO/Debug/setup.log"; }
