# LinuxCNC side

The LinuxCNC driver for the motion card, and later the mill's configuration.
The rest of this repo is the card's firmware.

- `motioncard.c`: the driver. How to connect it in HAL is at the top of the file
- `build.sh`: builds `build/motioncard.so` and the simulated card
- `test.sh`: tests the driver with the simulated card. `test.sh real` uses the real one
- `test/sim/`: the simulated card. It runs the card's real `motion.c` and `stepgen.c`
- `config/`: the mill's INI, HAL, panel and macros. Not written yet

`test.sh real` switches the card's step, direction and output pins: no motors and no control box.

The USB frame format is in `../protocol/`, shared with the firmware. Each computer needs a udev
rule to open the card, `/etc/udev/rules.d/99-motioncard.rules`:

    SUBSYSTEM=="hidraw", ATTRS{idVendor}=="0483", ATTRS{idProduct}=="575a", MODE="0660", GROUP="plugdev"
