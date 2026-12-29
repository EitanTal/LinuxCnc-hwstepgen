#pragma once

#include <stdint.h>
#include "../../protocol/motion-card-protocol.h"

/*
 * Step generator: turns a speed per axis into step and direction pulses.
 *
 * Time is cut into slots of about 1ms (320 ticks). During a slot every axis runs at a constant
 * speed. motion.c decides the speeds, always one slot ahead.
 *
 * Positions have 32 bits of whole steps and 32 bits of fraction. The fraction is never thrown
 * away, so nothing adds up over time.
 */

#define TICKS_PER_SLOT 320

typedef struct
{
    int32_t  speed[MC_AXES];    /* steps per tick, times 2^32 */
    uint32_t ticks;             /* length of the slot */
    uint16_t seq;               /* the target we have reached when the slot ends */
} stepgen_slot_t;

/* Taken at the instant one slot ends and the next one starts */
typedef struct
{
    int32_t  position[MC_AXES]; /* in 1/65536 step */
    uint8_t  inputs;
    uint8_t  busy;              /* some pulses still have to come out */
    uint16_t seq;               /* target reached */
    uint8_t  late;              /* the slot took longer than it should: ticks were lost */
} stepgen_snapshot_t;

typedef struct
{
    uint32_t step_high, step_low, dir_setup, dir_hold; /* ticks */
} stepgen_timing_t;

extern stepgen_timing_t   stepgen_timing;       /* only change this while standing still */
extern stepgen_snapshot_t stepgen_snapshot;     /* valid while motion_plan() runs */
extern volatile uint32_t  stepgen_worst_cycles; /* longest stepgen_tick() so far. Must stay below 500 */
extern volatile uint32_t  stepgen_late_plans;   /* slots that started without a plan. Must stay 0 */

void stepgen_tick(void);                            /* TIM7 interrupt */
void stepgen_set_next_slot(const stepgen_slot_t *slot); /* from motion_plan(), once per slot */
