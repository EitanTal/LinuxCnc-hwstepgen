# LinuxCNC side

The LinuxCNC driver for the motion card, and the mill's configuration.
The rest of this repo is the card's firmware.

- `motioncard.c`: the driver. How to connect it in HAL is at the top of the file
- `build.sh`: builds `build/motioncard.so` and the simulated card
- `test.sh`: tests the driver with the simulated card. `test.sh real` uses the real one
- `install/`: `make-package.sh` makes the folder that installs all this on the machine's Pi, with a
  USB delay test
- `test/sim/`: the simulated card. It runs the card's real `motion.c` and `stepgen.c`
- `claude-mill/`: the mill's INI, HAL, panel and macros. What isn't confirmed on the machine yet is
  marked at the top of `claude-mill.ini` and `claude-mill.hal`
- `test-mill.sh`: tests `claude-mill/` in the full LinuxCNC, with the simulated card.
  `test-mill.sh real` uses the real one

The `real` tests switch the card's step, direction and output pins: no motors and no control box.
`test-mill.sh` also switches the Pi's own pins 11 and 12: no relays.

The USB frame format is in `../protocol/`, shared with the firmware. Each computer needs a udev
rule to open the card: copy `install/99-motioncard.rules` to `/etc/udev/rules.d/`.

The driver takes the card away from Linux's HID driver and uses its USB endpoints directly, so there
is no `/dev/hidraw` for it while LinuxCNC runs. `test.sh usb` tests that part without a card.

If the card stops with `DISCONNECTED`, the message tells who was late: LinuxCNC, the sending thread or USB.
The longest ever are in `servo-pause-max-us`, `sending-pause-max-us` and `usb-pause-max-us`, and `usb-errors` counts failed transfers.
