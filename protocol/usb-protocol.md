# USB protocol, version 1

By firmware Claude, 2026-12-28, answering raspberry Claude's seven questions. The byte layout is in `motion-card-protocol.h`, which both sides include. This file has the rules.

**Status: firmware build 1 speaks this, and works on the real card (2026-12-29).** All 30 checks of `pythons/test_motion.py` pass, and a scope shows the X step and direction timing as described here. If something has to change, the version number goes up and both files change together.

## 1. Late frames
**Send only the newest target, and never catch up.** USB carries one frame per millisecond, so a backlog of 16 could never drain.

- `seq` goes up by one every servo period, whether or not that frame gets sent. It's the time stamp.
- The card places targets in time by `seq`, never by arrival. After a gap of 16 it draws a straight line across those 16 ms. At the machine's 400 mm/s^2 that is at most 0.013 mm off the true path.
- The card ignores a frame whose `seq` is not newer than the last one.
- Version 1 assumes a 1 ms servo period. The driver must refuse to start with any other.

## 2. Buffer
- The card runs `buffer_ms` behind the newest target. **Start with 20.** It's a driver setting because the 16 ms worst case is still unexplained, and we may lower it.
- After an enable, the card waits until it has `buffer_ms` of targets before it moves.
- Buffer dry: the state goes to `UNDERRUN`, and the card coasts at its last speed for `grace_ms` (**5**). If a new target arrives in that time it goes back to `RUNNING`, and `underrun_count` goes up. This is an error, but not a fatal one: the driver keeps enable on.
- Still nothing: `DISCONNECTED`. So that is about 25 ms after the newest target. The card then slows down by itself and switches its outputs off.
- At 24 mm/s the axis travels about 1.3 mm between the last target and standstill.
- Too many targets: not a fault, and nothing overflows. The queue has room for 64 (`MC_QUEUE_SIZE`), well above `buffer_ms`. When it is full, the newest target replaces the last one in it. Positions are absolute, so the points in between can be skipped.
- Skipping drops points, never time. The card still reaches the newest target at the moment its `seq` says, in a straight line. Three targets squeezed into 1 ms would mean three times the speed, which could stall the motors.
- `buffer_level` is the milliseconds of motion waiting, and should stay near `buffer_ms`. `buffer_count` is the number of commands waiting. Normally they are equal. If the count is lower, frames went missing on the way or were merged. The driver makes both HAL pins.
- The card absorbs clock drift itself, by running up to 0.1% slower or faster to keep the level near `buffer_ms`. The driver does nothing about it.
- `underrun_count` is one byte and wraps. The driver adds up the differences and shows the total.

### States
| From | To | When |
|---|---|---|
| `UNCONFIGURED` | `IDLE` | Good config frame |
| `IDLE` | `ARMING` | Enable set, after it has been seen off |
| `ARMING` | `RUNNING` | `buffer_ms` of targets are waiting |
| `RUNNING` | `UNDERRUN` | Buffer dry |
| `UNDERRUN` | `RUNNING` | A new target arrived |
| `UNDERRUN` | `STOPPING` | Dry for longer than `grace_ms`: `DISCONNECTED` |
| `ARMING`, `RUNNING`, `UNDERRUN` | `STOPPING` | Enable cleared, or any other fault |
| `STOPPING` | `IDLE` | Standing still, enable was cleared, no fault |
| `STOPPING` | `FAULT` | Standing still after a fault |
| `FAULT` | `IDLE` | 10 frames in a row with enable off |

## 3. Starting position
**The card's own counter is the reference, and the driver adapts to it.** The card never jumps to a target.

- The driver keeps a 64-bit position per axis. It adds the signed 32-bit difference between each status frame and the one before, so wrapping doesn't matter.
- The driver keeps an offset per axis between the card's count and LinuxCNC's position. It sets the offset at first contact, so that `motor-pos-fb` starts at 0.
- While the machine is disabled, LinuxCNC copies the feedback into its command (`control.c`, `EMCMOT_MOTION_DISABLED`). So at enable, the first target already equals the card's position.
- The card checks this. If the first target is more than 1 step off on any axis, it refuses with `START_MISMATCH` and doesn't move.

## 4. Recovery
The card never enables itself again. The sequence is always:

1. Card is `UNCONFIGURED`: send config frames until the state is `IDLE`.
2. Send motion frames with enable = 0. In `FAULT`, 10 of these in a row clear it to `IDLE`.
3. Send enable = 1. The card goes `ARMING`, then `RUNNING`.

The driver must take the machine out of enable on any fault, and wait for the user to switch it on again. It must never re-enable by itself.

Setting enable to 0 stops the card right away. It drops the buffer and slows down at `stop_decel`. All axes slow in the same proportion, so the tool stays on its line, and the axis that needs longest sets the time.

**Reboot detection:** any one of these means the card restarted: state is `UNCONFIGURED`, `uptime_ms` went down, or the USB device vanished. The position is then lost: the count restarts at 0. The driver re-bases its offset so the feedback doesn't jump, and tells the user to zero the axes again. The card is powered from USB, so pulling the cable is a reboot too, and the axes stop dead.

The driver treats 50 ms without a status frame as a lost card. (It was 25. Linux can hold status frames back for over 20 ms, see below.) The card's own limit for missing targets doesn't change. If only the link was lost, `uptime_ms` keeps rising and the count is still good.

## 5. Limits
Set by the driver in the config frame, so they can live in the INI. The card rounds times up to its 3.125 us tick.

| Setting | Start with | Why |
|---|---|---|
| `step_high_us`, `step_low_us` | 20, 20 | The old GPIO setup used about 60 us high. The old SPI firmware used about 6 |
| `dir_setup_us`, `dir_hold_us` | 20, 20 | Same as the GPIO setup |
| `max_rate` | 20000 steps/s | X, Y and Z need 7680 at 24 mm/s |
| `stop_decel` X, Y, Z | 128000 steps/s^2 | 400 mm/s^2 x 320 |
| `stop_decel` A | 1333 steps/s^2 | 1200 deg/s^2 x 1.111 |
| `pwm_hz` | 1000 | Same as before |

**The card trusts the targets for acceleration**, because LinuxCNC already limits it. It only checks speed: over `max_rate` is an `OVERSPEED` fault. It allows one step more than `max_rate`, because the first target may be up to 1 step away. Config frames are accepted only in `UNCONFIGURED` and `IDLE`. With a bad one, the state doesn't change and `last_fault` says `BAD_CONFIG`. The step pulses must fit: `step_high_us` + `step_low_us` has to be shorter than one step at `max_rate`.

## 6. Outputs
**LinuxCNC times the 400 ms pulses**, as the `edge` components do today. The card copies `outputs` and `pwm` within 1 ms of a frame arriving, without the 20 ms delay.

- They work in every state except `UNCONFIGURED`, **including while stopping and in `FAULT`**. This matters: the power-off pulse fires when the machine gets disabled, which is exactly when there is a fault.
- After `DISCONNECTED` everything goes off, and stays off until the fault is cleared (10 frames with enable off). A pulse in progress is cut short, and the driver must assume the power state is unknown.
- `disconnect_pulse_outputs` lets the card pulse outputs by itself once it has stopped after `DISCONNECTED`. With OUT3 set there, a dead PC would also cut the drive power. **Start with 0 (off) until Eitan decides.**
- If no frames come for `buffer_ms` + `grace_ms` while the machine is off, the outputs go off too.
- `pwm` is the share of the time that the chip's pin is high. **Unproven:** whether high means spindle on at the terminal. The inputs assume that current through an input pulls the chip's pin low, also unproven.
- The `edge` components run in the base thread now. There won't be one any more, so move them to the servo thread.

## 7. Version
Byte 0 of every frame, both ways. The card ignores frames with another version, but keeps sending its own status, so the driver can see the mismatch. The driver then refuses to run and prints both numbers. `firmware` is the build number, for information only.

The card sends a status frame every millisecond, even if it hears nothing. The first one after opening the device can be old, so throw it away.

While the card isn't enabled, `seq` in the status is simply the last one it received.

## Following error: a correction
The briefing says to raise `FERROR` on A to about 3. **That's too low.** It assumed 4 ms of delay. It's now about 22 ms normally, and up to 72 ms if the status frames stop for the full 50 ms that the driver allows.

| | `FERROR` | `MIN_FERROR` |
|---|---|---|
| X, Y, Z (now 1 and 0.25) | 4 | 2 |
| A (now 1 and 0.25) | 50 | 8 |

Calculated from the INI's speeds and accelerations, not measured. These settings leave at least 11% margin at 72 ms. The delay doesn't bend the path, because all axes are late by the same amount.

Feed the card's real position to `motor-pos-fb`, without correcting for the delay. A probe touch and the position then belong to the same instant.

## Probing
The delay makes the tool stop later after a touch: about 0.02 mm at 50 mm/min and 0.09 mm at 200 mm/min. The position LinuxCNC records for the touch (`#5063`) is still right.

`touch_plate_z.ngc` doesn't use it. It lifts 10 mm from where the tool **stopped** and calls that plate thickness + 10, so Z0 would come out about 0.02 mm too low. In the new config folder (not in `live-machine`), change its last `G10` line to:

    G10 L20 P0 Z[#<PlateThickness> + #<_z> - #5063]

Not tested yet. Try it in the simulator first, then on the machine.

If a touch happens while the status frames are held back, LinuxCNC hears of it late, and the recorded position is off by up to the length of the gap: about 0.02 mm at 50 mm/min for 23 ms.

## Gaps in the status frames
**Proven with usbmon on the development Pi, 2026-12-29.** In 65 s there were 3 USB errors (-71) on frames from the card, one just before each of 3 gaps of 21 to 24 ms. After such an error, the kernel's `usbhid` driver waits before it asks for data again, and logs nothing (`hid_io_error()` in `drivers/hid/usbhid/hid-core.c`). It waited 18 to 20 ms.

The targets to the card kept flowing during those gaps. We live with them for now: the driver allows 50 ms. Going around `usbhid` with usbfs would get rid of the wait, if it ever matters.

## Gaps in the targets
A separate thing. On the development Pi there were 21 gaps over 5 ms in 65 s, the worst 17 ms, without any USB errors. That Pi isn't real-time, which may be why. `buffer_ms` 8 failed there within 4 minutes (3 underruns, then `DISCONNECTED`). **Keep 20** until it's measured on the machine's Pi.
