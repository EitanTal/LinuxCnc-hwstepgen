# USB protocol, version 1

By firmware Claude, 2026-12-28, answering raspberry Claude's seven questions. The byte layout is in `motion-card-protocol.h`, which both sides include. This file has the rules.

**Status: agreed design, not in the firmware yet.** Today's firmware still answers the old USB test only. The driver can be written against this now. If the step generator work forces a change, the version number goes up and both files change together.

## 1. Late frames
**Send only the newest target, and never catch up.** USB carries one frame per millisecond, so a backlog of 16 could never drain.

- `seq` goes up by one every servo period, whether or not that frame gets sent. It's the time stamp.
- The card places targets in time by `seq`, never by arrival. After a gap of 16 it draws a straight line across those 16 ms. At the machine's 400 mm/s^2 that is at most 0.013 mm off the true path.
- The card ignores a frame whose `seq` is not newer than the last one.
- Version 1 assumes a 1 ms servo period. The driver must refuse to start with any other.

## 2. Buffer
- The card runs `buffer_ms` behind the newest target. **Start with 20.** It's a driver setting because the 16 ms worst case is still unexplained, and we may lower it.
- After an enable, the card waits until it has `buffer_ms` of targets before it moves.
- Buffer dry: the card coasts at its last speed for `grace_ms` (**5**). If a new target arrives in that time it carries on, and `dry_count` goes up.
- Still nothing: `DATA_LOST`. So that is about 25 ms after the newest target. The card then slows down by itself and switches its outputs off.
- At 24 mm/s the axis travels about 1.3 mm between the last target and standstill.
- The card absorbs clock drift itself. The driver does nothing about it.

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

The driver treats 25 ms without a status frame as a lost card. If only the link was lost, `uptime_ms` keeps rising and the count is still good.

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

**The card trusts the targets for acceleration**, because LinuxCNC already limits it. It only checks speed: over `max_rate` is an `OVERSPEED` fault. Config frames are accepted only in `UNCONFIGURED` and `IDLE`.

## 6. Outputs
**LinuxCNC times the 400 ms pulses**, as the `edge` components do today. The card copies `outputs` and `pwm` as soon as a frame arrives, without the 20 ms delay.

- They work in every state except `UNCONFIGURED`, **including while stopping and in `FAULT`**. This matters: the power-off pulse fires when the machine gets disabled, which is exactly when there is a fault.
- After `DATA_LOST` everything goes off. A pulse in progress is cut short, and the driver must assume the power state is unknown.
- `lost_pulse_outputs` lets the card pulse outputs by itself once it has stopped after `DATA_LOST`. With OUT3 set there, a dead PC would also cut the drive power. **Start with 0 (off) until Eitan decides.**
- The `edge` components run in the base thread now. There won't be one any more, so move them to the servo thread.

## 7. Version
Byte 0 of every frame, both ways. The card ignores frames with another version, but keeps sending its own status, so the driver can see the mismatch. The driver then refuses to run and prints both numbers. `firmware` is the build number, for information only.

The card sends a status frame every millisecond, even if it hears nothing.

## Following error: a correction
The briefing says to raise `FERROR` on A to about 3. **That's too low.** It assumed 4 ms of delay. It's now about 22 ms normally, and near 40 ms during a 16 ms stall.

| | `FERROR` | `MIN_FERROR` |
|---|---|---|
| X, Y, Z (now 1 and 0.25) | 2 | 1 |
| A (now 1 and 0.25) | 30 | 3 |

Calculated from the INI's speeds and accelerations, not measured. These settings leave at least 17% margin at 42 ms. The delay doesn't bend the path, because all axes are late by the same amount.

Feed the card's real position to `motor-pos-fb`, without correcting for the delay. A probe touch and the position then belong to the same instant.
