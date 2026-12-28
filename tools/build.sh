#!/bin/bash
# Builds the firmware into Debug/firmware.elf. In VSCode: Ctrl+Shift+B.
# Always rebuilds everything; it only takes a few seconds.

cd "$(dirname "$0")/.." || exit 1
CC=arm-none-eabi-gcc
OBJ=Debug/obj
ELF=Debug/firmware.elf

CPU="-mcpu=cortex-m33 -mthumb -mfpu=fpv5-sp-d16 -mfloat-abi=hard"
export CC OBJ
export FLAGS="$CPU --specs=nano.specs -std=gnu11 -Og -g3 -Wall -Wno-multichar
  -ffunction-sections -fdata-sections
  -DDEBUG -DUSE_HAL_DRIVER -DSTM32U575xx
  -ICore/Inc -IDrivers/USB
  -IDrivers/STM32U5xx_HAL_Driver/Inc -IDrivers/STM32U5xx_HAL_Driver/Inc/Legacy
  -IDrivers/CMSIS/Device/ST/STM32U5xx/Include -IDrivers/CMSIS/Include"

command -v $CC >/dev/null || { echo "BUILD FAILED: $CC is not installed"; exit 1; }
rm -rf $OBJ $ELF
mkdir -p $OBJ

compile() {
    local out ok
    out=$($CC $FLAGS -c "$1" -o "$OBJ/$(basename "${1%.*}").o" 2>&1); ok=$?
    [ -n "$out" ] && printf '%s\n' "$out"
    return $ok
}
export -f compile

# Every .c file in these folders is part of the firmware. New files are picked up by themselves.
printf '%s\0' Core/Src/*.c Drivers/USB/*.c Drivers/STM32U5xx_HAL_Driver/Src/*.c Core/Startup/*.s |
    xargs -0 -P "$(nproc)" -I{} bash -c 'compile "$1"' _ {} || { echo; echo "BUILD FAILED"; exit 1; }

$CC $CPU $OBJ/*.o -o $ELF -T STM32U575RITX_FLASH.ld --specs=nano.specs --specs=nosys.specs \
    -Wl,--gc-sections -Wl,-Map=Debug/firmware.map -static -Wl,--start-group -lc -lm -Wl,--end-group ||
    { rm -f $ELF; echo; echo "BUILD FAILED"; exit 1; }

echo
arm-none-eabi-size $ELF
echo "BUILD OK: $ELF"
