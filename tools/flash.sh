#!/bin/bash
# Builds the firmware and writes it to the card through the ST-LINK.
# In VSCode: Terminal > Run Task > Flash firmware.
# (F5 does this too, and starts the debugger.)

cd "$(dirname "$0")/.." || exit 1
OPENOCD=$HOME/opt/openocd/bin/openocd

[ -x "$OPENOCD" ] || { echo "FLASH FAILED: OpenOCD is missing, run tools/setup.sh first"; exit 1; }

openocd_run() {
    "$OPENOCD" -c "log_output Debug/openocd.log" -f interface/stlink.cfg -c "transport select swd" \
        -f target/stm32u5x.cfg "$@"
}

fail() {
    echo; echo "--- end of Debug/openocd.log ---"
    tail -15 Debug/openocd.log 2>/dev/null
    echo; echo "FLASH FAILED: $1"; exit 1
}

mkdir -p Debug
bash tools/build.sh || exit 1

echo; echo "Writing to the chip..."
openocd_run -c "program Debug/firmware.elf verify reset exit" >/dev/null 2>&1 || fail "the write or the check after it failed"
grep -q 'Verified OK' Debug/openocd.log || fail "the chip's contents could not be confirmed"
echo "FLASH OK: written, checked, and running"
