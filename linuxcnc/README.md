# LinuxCNC side

The LinuxCNC driver for the motion card, and the mill's configuration.
The rest of this repo is the card's firmware.

Planned contents (nothing here is written yet):

- `motioncard.c`: the driver
- `config/`: the mill's INI, HAL, panel and macros
- `test/`: a pretend card, and the tests that use it

The USB frame format is in `../protocol/`, shared with the firmware.
