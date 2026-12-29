/* This runs 320000 times per second, so it's optimized even in the debug build.
   Must come before the includes, or the small functions in board.h don't get inlined. */
#pragma GCC optimize("O2")

#include "stepgen.h"
#include "board.h"

typedef struct
{
    int64_t  position;  /* where the axis should be: whole steps in the high half, fraction in the low */
    int32_t  speed;     /* added to position every tick */
    int32_t  steps;     /* pulses really made, up minus down */
    uint32_t high;      /* ticks until the step pulse ends. 0 = no pulse right now */
    uint32_t low;       /* ticks until the next pulse may start */
    uint32_t setup;     /* ticks until the direction pin has settled */
    uint32_t hold;      /* ticks until the direction pin may change */
    uint32_t negative;  /* what the direction pin says now */
} axis_t;

static axis_t axis[MC_AXES];

static stepgen_slot_t next_slot;
static volatile uint32_t next_slot_ready = 0;
static uint32_t ticks_left = 0;
static uint32_t slot_ticks = 0;     /* length of the running slot */
static uint32_t slot_started = 0;   /* CPU cycles */
static uint16_t slot_seq = 0;

stepgen_timing_t   stepgen_timing = {7, 7, 7, 7};
stepgen_snapshot_t stepgen_snapshot;
volatile uint32_t  stepgen_worst_cycles = 0;
volatile uint32_t  stepgen_late_plans = 0;

/* The nearest whole step */
static inline int32_t wanted_steps(const axis_t *a)
{
    return (int32_t)((a->position + 0x80000000LL) >> 32);
}

static inline void start_next_slot(void)
{
    uint32_t busy = 0;

    for (int i = 0; i < MC_AXES; i++)
    {
        axis_t *a = &axis[i];
        int32_t missing = wanted_steps(a) - a->steps;
        uint32_t position = (uint32_t)(a->position >> 16);

        /* One step on its way out is normal. If it's more, tell the truth about it */
        if (missing > 1 || missing < -1) position -= (uint32_t)missing << 16;
        stepgen_snapshot.position[i] = (int32_t)position;
        busy |= (uint32_t)missing | a->high;
    }
    stepgen_snapshot.inputs = board_inputs();
    stepgen_snapshot.busy   = busy != 0;
    stepgen_snapshot.seq    = slot_seq;

    uint32_t now = board_cycles();
    stepgen_snapshot.late = slot_ticks && now - slot_started > slot_ticks * CYCLES_PER_TICK + CYCLES_PER_TICK / 2;
    slot_started = now;

    if (next_slot_ready)
    {
        for (int i = 0; i < MC_AXES; i++) axis[i].speed = next_slot.speed[i];
        slot_ticks = next_slot.ticks;
        slot_seq   = next_slot.seq;
        next_slot_ready = 0;
    }
    else
    {
        /* Should never happen: motion_plan() has a whole millisecond. Keep going as we were */
        slot_ticks = TICKS_PER_SLOT;
        stepgen_late_plans++;
    }
    ticks_left = slot_ticks;
    board_request_plan();
}

void stepgen_set_next_slot(const stepgen_slot_t *slot)
{
    next_slot = *slot;
    __asm volatile("" ::: "memory"); /* the slot must be complete before it's marked ready */
    next_slot_ready = 1;
}

/*
 *              step_high   step_low
 *             |<------->|<-------->|
 *              _________            _________
 *  STEP  _____/         \__________/         \________________________
 *                                            |<------>|<------->|
 *                                             dir_hold  dir_setup, then the next step
 *  DIR   _____________________________________________/~~~~~~~~~~~~~~~
 */
void stepgen_tick(void)
{
    uint32_t started = board_cycles();

    if (ticks_left == 0) start_next_slot();
    ticks_left--;

    for (int i = 0; i < MC_AXES; i++)
    {
        axis_t *a = &axis[i];

        a->position += a->speed;

        if (a->high)
        {
            if (--a->high == 0)
            {
                board_step_pin(i, 0);
                a->low  = stepgen_timing.step_low;
                a->hold = stepgen_timing.dir_hold;
            }
            continue;
        }
        if (a->low)   a->low--;
        if (a->hold)  a->hold--;
        if (a->setup) a->setup--;

        int32_t missing = wanted_steps(a) - a->steps;
        if (missing == 0) continue;

        uint32_t negative = missing < 0;
        if (negative != a->negative)
        {
            if (a->hold == 0)
            {
                board_dir_pin(i, negative);
                a->negative = negative;
                a->setup = stepgen_timing.dir_setup;
            }
        }
        else if (a->low == 0 && a->setup == 0)
        {
            board_step_pin(i, 1);
            a->high = stepgen_timing.step_high;
            a->steps += negative ? -1 : 1;
        }
    }

    uint32_t cycles = board_cycles() - started;
    if (cycles > stepgen_worst_cycles) stepgen_worst_cycles = cycles;
}
