# LinuxCNC driver for the stock RnR card (a720:f803). EXPERIMENTAL
Runs on a real stock card (2026-12-30, USB only, nothing on its motor side), but the card goes silent now and then: see below.
Not for real work. Pulses, outputs, inputs and PWM were never measured, only the card's own counters.

- The tests expect this folder at `/home/pi/claudecnc/stock-card` (the path is in `test/test.hal`)
- `rnrcard.c` driver, `build.sh` builds it, `test/run.sh CASE [options]` runs LinuxCNC with the simulated card (cases: path, long, abort, drop drop=200, estop estop=2, mute mute=2)
- Protocol sources: github.com/fikretpalas/rnr-eco-motion-2.0 (Fikret Palas, CC BY 4.0) and github.com/manuprendlair/GRBL2MACH docs/PROTOCOL.md. Facts only, no code copied.

## Results 2026-12-30, simulated card
G-code with X, Y, Z and A ends at exactly 0. Circle R40 at F2286 within 0.0021 mm. No gaps while moving. 54 s without standing still
on a card with 5.03 ms slices: queue settles around 113 ms (100 asked). E-stop, silent card, machine off while moving: stops, position-lost.

## Known limits
- No probing or homing to switches. The card can latch the position at contact itself (0x0C / 0x0D), not used yet.
- A lost message is only noticed for certain when the axes stand still (up to then the position can be off).
- Machine off or e-stop halts the card without a ramp. Steps may be lost: home again.
- The card has no watchdog. If the computer freezes, the queue runs out (0.1 s) and the outputs (spindle!) may stay on.
- Fixed: the final stop (0x01) never went out when the driver was loaded by its path. Checked on the real card.
- To check on a real card: output order (OUT2 and OUT3 may be swapped), input polarity, PWM, 0x04 from standstill, real queue size.

## Real card, 2026-12-30 (serial 816FAD79CE5, on the development Pi)
- Descriptors, arming, positions, windows, end of run: as documented. 1000 steps asked, 1000 counted. A window takes 5.015 ms.
  About 90 windows can wait in the card. Same G-code test as on the simulated card: ends at the right position.
- **Unsolved: about once every few minutes the card is silent for 2.04 to 2.08 s**, no reports and no messages accepted, no USB error, no
  disconnect. With this driver (usbfs) and with a plain hidraw script (`test/silence.py`), so not this driver. Its ms clock runs on and it
  works off its queue (94 windows), then stands still until USB is back. No steps are lost, but the motors stop without a ramp.
  2 s is longer than its queue, so a driver can't bridge it. Card firmware or this Pi's USB? Try another computer, or usbmon.
- `test/run.sh path real` runs LinuxCNC on the real card, `test/realcard.py /dev/hidraw0` the basic checks.
- Access rule: `99-rnrcard.rules`, installed in /etc/udev/rules.d on the development Pi.
