#pragma once

#include <stdint.h>
#include "../../protocol/motion-card-protocol.h"

/*
 * Motion control: takes the PC's frames, keeps the queue of targets, runs the state machine
 * and tells stepgen.c how fast to go. The rules are in protocol/usb-protocol.md.
 */

#define FIRMWARE_BUILD 1

void motion_init(void);                                /* once, before the ticks start */
void motion_frame_received(const uint8_t *raw);        /* USB interrupt: 32 bytes from the PC */
void motion_plan(void);                                /* PendSV: once per slot, about every 1ms */

/* Copies the newest status frame. Returns a number that changes with every new one */
uint32_t motion_get_status(mc_card_frame_t *out);
