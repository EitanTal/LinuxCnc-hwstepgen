/*
 * motion-card-protocol.h : USB frame format, version 1
 *
 * Shared by the card firmware and the LinuxCNC driver. This file is the only
 * definition of the format. The rules behind it are in usb-protocol.md.
 *
 * USB HID, 0483:575a. One 32-byte report per millisecond in each direction.
 * All values are little-endian. With hidraw, write one 0 byte first (33 bytes).
 * Unused bits are sent as 0.
 */
#ifndef MOTION_CARD_PROTOCOL_H
#define MOTION_CARD_PROTOCOL_H

#include <stdint.h>
#include <stddef.h>

#define MC_VERSION      1
#define MC_FRAME_SIZE   32
#define MC_AXES         4           /* X, Y, Z, A */
#define MC_STEP_ONE     65536       /* one motor step, in position units */

/* ---------- PC to card ---------- */

#define MC_TYPE_MOTION  1
#define MC_TYPE_CONFIG  2

#define MC_CTRL_ENABLE  0x01        /* 1 = follow the targets, 0 = stop now */

typedef struct {
    uint8_t  version;               /*  0  MC_VERSION */
    uint8_t  type;                  /*  1  MC_TYPE_MOTION */
    uint16_t seq;                   /*  2  +1 every servo period, wraps. This is the time stamp */
    int32_t  target[MC_AXES];       /*  4  absolute position, 1/65536 step, wraps */
    uint8_t  control;               /* 20  MC_CTRL_... */
    uint8_t  outputs;               /* 21  bit 0 = OUT1 ... bit 3 = OUT4 */
    uint16_t pwm;                   /* 22  spindle duty, 0 = off, 65535 = fully on */
    uint8_t  reserved[8];           /* 24 */
} mc_motion_t;

typedef struct {
    uint8_t  version;               /*  0  MC_VERSION */
    uint8_t  type;                  /*  1  MC_TYPE_CONFIG */
    uint16_t seq;                   /*  2  same counter as the motion frames */
    uint32_t stop_decel[MC_AXES];   /*  4  steps/s^2, for stops the card makes by itself. Not 0 */
    uint8_t  buffer_ms;             /* 20  how far the card runs behind, 2 to 50 */
    uint8_t  grace_ms;              /* 21  how long it coasts when the buffer is dry, 0 to 10 */
    uint8_t  lost_pulse_outputs;    /* 22  outputs to pulse after the data is lost, 0 = none */
    uint8_t  lost_pulse_10ms;       /* 23  length of that pulse, in units of 10 ms */
    uint8_t  step_high_us;          /* 24  shortest step pulse */
    uint8_t  step_low_us;           /* 25  shortest gap between step pulses */
    uint8_t  dir_setup_us;          /* 26  direction change to next step */
    uint8_t  dir_hold_us;           /* 27  end of step pulse to direction change */
    uint16_t max_rate;              /* 28  steps/s, any axis. Faster than this is a fault */
    uint16_t pwm_hz;                /* 30  spindle PWM frequency */
} mc_config_t;

/* ---------- card to PC ---------- */

#define MC_STATE_UNCONFIGURED   0   /* just booted, needs a config frame */
#define MC_STATE_IDLE           1   /* standing still, ready to be enabled */
#define MC_STATE_ARMING         2   /* enabled, filling the buffer, not moving yet */
#define MC_STATE_RUNNING        3   /* following the targets */
#define MC_STATE_STOPPING       4   /* slowing down by itself */
#define MC_STATE_FAULT          5   /* standing still, see last_fault */

#define MC_FAULT_NONE           0
#define MC_FAULT_DATA_LOST      1   /* buffer dry for longer than grace_ms */
#define MC_FAULT_OVERSPEED      2   /* targets asked for more than max_rate */
#define MC_FAULT_START_MISMATCH 3   /* first target was over 1 step from the real position */
#define MC_FAULT_BAD_CONFIG     4   /* a config value was out of range */
#define MC_FAULT_INTERNAL       5

typedef struct {
    uint8_t  version;               /*  0  the card's MC_VERSION */
    uint8_t  state;                 /*  1  MC_STATE_... */
    uint16_t seq;                   /*  2  last target reached */
    int32_t  position[MC_AXES];     /*  4  real position, 1/65536 step, wraps */
    uint8_t  inputs;                /* 20  bit 0 = IN1 ... bit 3 = IN4. 1 = current flowing */
    uint8_t  outputs;               /* 21  what the outputs are really doing */
    uint8_t  buffer_level;          /* 22  milliseconds of targets waiting */
    uint8_t  last_fault;            /* 23  MC_FAULT_..., kept until the next good enable */
    uint32_t uptime_ms;             /* 24  since boot. Goes down only if the card rebooted */
    uint16_t dry_count;             /* 28  times the buffer ran dry but recovered, wraps */
    uint16_t firmware;              /* 30  firmware build number */
} mc_status_t;

/* inputs and position are sampled at the same instant */

_Static_assert(sizeof(mc_motion_t) == MC_FRAME_SIZE, "motion frame size");
_Static_assert(sizeof(mc_config_t) == MC_FRAME_SIZE, "config frame size");
_Static_assert(sizeof(mc_status_t) == MC_FRAME_SIZE, "status frame size");
_Static_assert(offsetof(mc_motion_t, control) == 20, "motion layout");
_Static_assert(offsetof(mc_config_t, buffer_ms) == 20, "config layout");
_Static_assert(offsetof(mc_config_t, max_rate) == 28, "config layout");
_Static_assert(offsetof(mc_status_t, inputs) == 20, "status layout");
_Static_assert(offsetof(mc_status_t, uptime_ms) == 24, "status layout");

#endif
