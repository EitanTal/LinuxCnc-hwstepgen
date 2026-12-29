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

enum {
    MC_VERSION    = 1,
    MC_FRAME_SIZE = 32,
    MC_AXES       = 4,              /* X, Y, Z, A */
    MC_QUEUE_SIZE = 64,             /* commands the card has room for */
    MC_STEP_ONE   = 65536           /* one motor step, in position units */
};

/* ---------- PC to card ---------- */

/*
 * The PC sends two kinds of frame, both 32 bytes. frame_type says which one
 * this is. Receive into the union mc_pc_frame_t further down: look at
 * header.frame_type, then use .motion or .config.
 */
enum {
    MC_FRAME_MOTION = 1,            /* mc_motion_t: targets and outputs, every 1 ms */
    MC_FRAME_CONFIG = 2             /* mc_config_t: settings, before the machine is enabled */
};

/*
 * Flags for the control byte. Each one is a single bit, set or not set, so
 * there is no value for "off": leave the flag out. Test with
 * (control & MC_CTRL_ENABLE). The other 7 bits are unused.
 */
enum {
    MC_CTRL_ENABLE = 1 << 0         /* LinuxCNC's "machine is on": follow the targets. */
                                    /* Not set: drop the buffered targets, slow down and */
                                    /* stop. Position and outputs keep working. */
};

typedef struct {
    uint8_t  version;               /*  0  MC_VERSION */
    uint8_t  frame_type;            /*  1  MC_FRAME_MOTION */
    uint16_t seq;                   /*  2  +1 every servo period, wraps. This is the time stamp */
    int32_t  target[MC_AXES];       /*  4  absolute position, 1/65536 step, wraps */
    uint8_t  control;               /* 20  on/off flags, MC_CTRL_... */
    uint8_t  outputs;               /* 21  bit 0 = OUT1 ... bit 3 = OUT4 */
    uint16_t pwm;                   /* 22  spindle duty, 0 = off, 65535 = fully on */
    uint8_t  reserved[8];           /* 24 */
} mc_motion_t;

typedef struct {
    uint8_t  version;               /*  0  MC_VERSION */
    uint8_t  frame_type;            /*  1  MC_FRAME_CONFIG */
    uint16_t seq;                   /*  2  same counter as the motion frames */
    uint32_t stop_decel[MC_AXES];   /*  4  steps/s^2, for every stop the card makes. Not 0 */
    uint8_t  buffer_ms;             /* 20  how far the card runs behind, 2 to 50 */
    uint8_t  grace_ms;              /* 21  how long it coasts when the buffer is dry, 0 to 10 */
    uint8_t  disconnect_pulse_outputs; /* 22  outputs to pulse after DISCONNECTED, 0 = none */
    uint8_t  disconnect_pulse_10ms; /* 23  length of that pulse, in units of 10 ms */
    uint8_t  step_high_us;          /* 24  shortest step pulse */
    uint8_t  step_low_us;           /* 25  shortest gap between step pulses */
    uint8_t  dir_setup_us;          /* 26  direction change to next step */
    uint8_t  dir_hold_us;           /* 27  end of step pulse to direction change */
    uint16_t max_rate;              /* 28  steps/s, any axis. Faster than this is a fault */
    uint16_t pwm_hz;                /* 30  spindle PWM frequency */
} mc_config_t;

typedef struct {                    /* the start of every PC to card frame */
    uint8_t  version;               /*  0 */
    uint8_t  frame_type;            /*  1  MC_FRAME_... */
    uint16_t seq;                   /*  2 */
} mc_header_t;

typedef union {
    uint8_t     raw[MC_FRAME_SIZE]; /* what USB sends and receives */
    mc_header_t header;             /* always valid */
    mc_motion_t motion;             /* if header.frame_type is MC_FRAME_MOTION */
    mc_config_t config;             /* if header.frame_type is MC_FRAME_CONFIG */
} mc_pc_frame_t;

/* ---------- card to PC ---------- */

enum {
    MC_STATE_UNCONFIGURED = 0,      /* just booted, needs a config frame */
    MC_STATE_IDLE         = 1,      /* standing still, ready to be enabled */
    MC_STATE_ARMING       = 2,      /* enabled, filling the buffer, not moving yet */
    MC_STATE_RUNNING      = 3,      /* following the targets */
    MC_STATE_UNDERRUN     = 4,      /* buffer dry, coasting for up to grace_ms. Not fatal */
    MC_STATE_STOPPING     = 5,      /* slowing down: enable cleared, or a fault */
    MC_STATE_FAULT        = 6       /* standing still, see last_fault */
};

enum {
    MC_FAULT_NONE           = 0,
    MC_FAULT_DISCONNECTED   = 1,    /* LinuxCNC went quiet: buffer dry for longer than grace_ms */
    MC_FAULT_OVERSPEED      = 2,    /* targets asked for more than max_rate */
    MC_FAULT_START_MISMATCH = 3,    /* first target was over 1 step from the real position */
    MC_FAULT_BAD_CONFIG     = 4,    /* a config value was out of range */
    MC_FAULT_INTERNAL       = 5
};

typedef struct {
    uint8_t  version;               /*  0  the card's MC_VERSION */
    uint8_t  state;                 /*  1  MC_STATE_... */
    uint16_t seq;                   /*  2  last target reached */
    int32_t  position[MC_AXES];     /*  4  real position, 1/65536 step, wraps */
    uint8_t  inputs;                /* 20  bit 0 = IN1 ... bit 3 = IN4. 1 = current flowing */
    uint8_t  outputs;               /* 21  what the outputs are really doing */
    uint8_t  buffer_level;          /* 22  milliseconds of targets waiting, 255 = that or more */
    uint8_t  last_fault;            /* 23  MC_FAULT_..., kept until the next good enable */
    uint32_t uptime_ms;             /* 24  since boot. Goes down only if the card rebooted */
    uint8_t  underrun_count;        /* 28  times the buffer ran dry but recovered, wraps */
    uint8_t  buffer_count;          /* 29  commands waiting, for debugging. Normally equal to buffer_level */
    uint16_t firmware;              /* 30  firmware build number */
} mc_status_t;

typedef union {
    uint8_t     raw[MC_FRAME_SIZE]; /* what USB sends and receives */
    mc_status_t status;             /* the card sends only this one kind */
} mc_card_frame_t;

/* inputs and position are sampled at the same instant */

_Static_assert(sizeof(mc_motion_t) == MC_FRAME_SIZE, "motion frame size");
_Static_assert(sizeof(mc_config_t) == MC_FRAME_SIZE, "config frame size");
_Static_assert(sizeof(mc_status_t) == MC_FRAME_SIZE, "status frame size");
_Static_assert(sizeof(mc_pc_frame_t) == MC_FRAME_SIZE, "PC frame union size");
_Static_assert(sizeof(mc_card_frame_t) == MC_FRAME_SIZE, "card frame union size");
_Static_assert(offsetof(mc_motion_t, frame_type) == offsetof(mc_header_t, frame_type), "header matches motion");
_Static_assert(offsetof(mc_config_t, frame_type) == offsetof(mc_header_t, frame_type), "header matches config");
_Static_assert(offsetof(mc_motion_t, seq) == offsetof(mc_header_t, seq), "header matches motion");
_Static_assert(offsetof(mc_config_t, seq) == offsetof(mc_header_t, seq), "header matches config");
_Static_assert(offsetof(mc_motion_t, control) == 20, "motion layout");
_Static_assert(offsetof(mc_config_t, buffer_ms) == 20, "config layout");
_Static_assert(offsetof(mc_config_t, max_rate) == 28, "config layout");
_Static_assert(offsetof(mc_status_t, inputs) == 20, "status layout");
_Static_assert(offsetof(mc_status_t, uptime_ms) == 24, "status layout");
_Static_assert(offsetof(mc_status_t, firmware) == 30, "status layout");

#endif
