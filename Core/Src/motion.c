#include "motion.h"
#include "stepgen.h"
#include "board.h"
#include <string.h>

/* ------------------------------------------------------------------------------------------
 * Frames from the PC. Written by the USB interrupt, read by motion_plan(), which is more
 * urgent and can interrupt it at any point. The counters only ever go up.
 * ------------------------------------------------------------------------------------------ */

typedef struct
{
    int32_t  target[MC_AXES];
    uint16_t seq;
} command_t;

static command_t queue[MC_QUEUE_SIZE];
static volatile uint32_t queue_in = 0;      /* commands put in. Only the USB interrupt changes it */
static volatile uint32_t queue_out = 0;     /* commands taken out. Only motion_plan() changes it */
static volatile uint16_t queue_last_seq = 0;/* newest seq in the queue */

static volatile uint32_t frames = 0;        /* good frames of any kind */
static volatile uint32_t frames_on = 0;     /* motion frames with the enable flag */
static volatile uint32_t frames_off = 0;    /* motion frames without it */
static volatile uint16_t frame_seq = 0;     /* seq of the last motion frame */
static volatile uint8_t  frame_outputs = 0;
static volatile uint16_t frame_pwm = 0;

static mc_config_t       new_config;
static volatile uint32_t new_config_ready = 0;

#define COMPLETE() __asm volatile("" ::: "memory") /* everything above is written before what's below */

static void queue_command(const mc_motion_t *m)
{
    uint32_t in = queue_in;
    int full = in - queue_out >= MC_QUEUE_SIZE;
    if (full) in--; /* the newest target replaces the last one. Positions are absolute, so that's fine */

    command_t *c = &queue[in % MC_QUEUE_SIZE];
    memcpy(c->target, m->target, sizeof(c->target));
    c->seq = m->seq;
    COMPLETE();
    queue_last_seq = m->seq;
    queue_in = in + 1;
}

void motion_frame_received(const uint8_t *raw)
{
    static int was_enabled = 0;
    mc_pc_frame_t f;

    memcpy(f.raw, raw, sizeof(f.raw));
    if (f.header.version != MC_VERSION) return;

    if (f.header.frame_type == MC_FRAME_CONFIG)
    {
        new_config_ready = 0;
        COMPLETE();
        new_config = f.config;
        COMPLETE();
        new_config_ready = 1;
        frames++;
    }
    else if (f.header.frame_type == MC_FRAME_MOTION)
    {
        int enable = (f.motion.control & MC_CTRL_ENABLE) != 0;

        frame_seq     = f.motion.seq;
        frame_outputs = f.motion.outputs;
        frame_pwm     = f.motion.pwm;
        if (enable)
        {
            /* Ignore anything that isn't newer than what we have */
            if (!was_enabled || (int16_t)(f.motion.seq - queue_last_seq) > 0) queue_command(&f.motion);
            frames_on++;
        }
        else
        {
            frames_off++;
        }
        was_enabled = enable;
        frames++;
    }
}

/* ------------------------------------------------------------------------------------------
 * State. Everything from here on belongs to motion_plan().
 * ------------------------------------------------------------------------------------------ */

static mc_config_t config;
static uint8_t  state = MC_STATE_UNCONFIGURED;
static uint8_t  last_fault = MC_FAULT_NONE;
static uint8_t  underrun_count = 0;

static int64_t  position[MC_AXES];  /* where stepgen will be when the running slot ends, times 2^32 */
static int32_t  speed[MC_AXES];     /* speed in the running slot, steps per tick times 2^32 */
static uint16_t play_seq;           /* the target we reach when the running slot ends */

static uint32_t off_mark;           /* frames_off when we were last enabled or configured */
static uint32_t on_mark;            /* FAULT: frames_on when we started counting */
static uint32_t silent_ms;          /* since the last good frame */
static uint32_t dry_ms;             /* how long we've been coasting */
static uint8_t  stop_fault;         /* why we are stopping, MC_FAULT_NONE if we were switched off */
static uint8_t  outputs_locked;     /* after DISCONNECTED, until the fault is cleared */
static uint32_t pulse_ms;           /* what is left of the disconnect pulse */

static int32_t  stop_speed[MC_AXES];
static uint32_t stop_ms, stop_done; /* length of the stop, and how far into it we are */

static float    level_average;      /* buffer level, smoothed over about 1 second */
static float    trim_ticks;         /* clock correction that didn't fit in whole ticks yet */

/* seq numbers wrap around, so compare them by their difference */
static int seq_after(uint16_t a, uint16_t b) { return (int16_t)(a - b) > 0; }

static uint32_t queue_count(void) { return queue_in - queue_out; }
static void     queue_clear(void) { queue_out = queue_in; }

static uint32_t us_to_ticks(uint32_t us) { return (us * (TICK_HZ / 10000) + 99) / 100; } /* rounds up */

static int config_is_good(const mc_config_t *c)
{
    for (int i = 0; i < MC_AXES; i++) if (c->stop_decel[i] == 0) return 0;
    if (c->buffer_ms < 2 || c->buffer_ms > 50 || c->grace_ms > 10) return 0;
    if (c->disconnect_pulse_outputs > 0xF) return 0;
    if (c->step_high_us == 0 || c->step_low_us == 0) return 0;
    if (c->max_rate < 100 || c->pwm_hz < 10 || c->pwm_hz > 50000) return 0;
    /* the pulses must fit at top speed */
    return (us_to_ticks(c->step_high_us) + us_to_ticks(c->step_low_us)) * c->max_rate <= TICK_HZ;
}

static void check_for_config(void)
{
    if (!new_config_ready) return;

    if (state == MC_STATE_UNCONFIGURED || state == MC_STATE_IDLE)
    {
        if (config_is_good(&new_config))
        {
            config = new_config;
            stepgen_timing.step_high = us_to_ticks(config.step_high_us);
            stepgen_timing.step_low  = us_to_ticks(config.step_low_us);
            stepgen_timing.dir_setup = us_to_ticks(config.dir_setup_us);
            stepgen_timing.dir_hold  = us_to_ticks(config.dir_hold_us);
            board_set_pwm_hz(config.pwm_hz);
            if (last_fault == MC_FAULT_BAD_CONFIG) last_fault = MC_FAULT_NONE;
            off_mark = frames_off;
            state = MC_STATE_IDLE;
        }
        else
        {
            last_fault = MC_FAULT_BAD_CONFIG;
        }
    }
    new_config_ready = 0;
}

/* ---------- stopping ---------- */

static void begin_stop(uint8_t fault)
{
    /* All axes slow down in the same proportion, so the tool stays on its line.
       The axis that needs longest decides how long it takes. */
    float longest = 0;
    for (int i = 0; i < MC_AXES; i++)
    {
        float steps_per_s = (float)speed[i] * ((float)TICK_HZ / 4294967296.0f);
        if (steps_per_s < 0) steps_per_s = -steps_per_s;
        float ms = steps_per_s * 1000.0f / (float)config.stop_decel[i];
        if (ms > longest) longest = ms;
        stop_speed[i] = speed[i];
    }
    stop_ms = (uint32_t)longest;
    if ((float)stop_ms < longest) stop_ms++;
    stop_done  = 0;
    stop_fault = fault;
    if (fault != MC_FAULT_NONE) last_fault = fault;
    if (fault == MC_FAULT_DISCONNECTED) outputs_locked = 1;
    queue_clear();
    state = MC_STATE_STOPPING;
}

static void plan_stopping(stepgen_slot_t *slot)
{
    queue_clear();
    if (stop_done < stop_ms)
    {
        float part = ((float)(stop_ms - stop_done) - 0.5f) / (float)stop_ms;
        for (int i = 0; i < MC_AXES; i++) slot->speed[i] = (int32_t)((float)stop_speed[i] * part);
        stop_done++;
        return;
    }
    /* Speed is 0 now. One more slot to see that the last pulses are out */
    if (stop_done++ < stop_ms + 1 || stepgen_snapshot.busy) return;

    if (stop_fault == MC_FAULT_NONE)
    {
        state = MC_STATE_IDLE;
        return;
    }
    state    = MC_STATE_FAULT;
    on_mark  = frames_on;
    off_mark = frames_off;
    if (stop_fault == MC_FAULT_DISCONNECTED && config.disconnect_pulse_outputs)
        pulse_ms = config.disconnect_pulse_10ms * 10u;
}

static void plan_fault(void)
{
    queue_clear();
    if (frames_on != on_mark)
    {
        /* Still enabled: start counting again */
        on_mark  = frames_on;
        off_mark = frames_off;
    }
    else if (frames_off - off_mark >= 10)
    {
        outputs_locked = 0;
        state = MC_STATE_IDLE;
    }
}

/* ---------- starting ---------- */

static void plan_idle(void)
{
    if (frames_off == off_mark)
    {
        /* Enable has to be seen off before it counts */
        queue_clear();
        return;
    }
    if (queue_count() == 0) return;

    const command_t *c = &queue[queue_out % MC_QUEUE_SIZE];
    int32_t furthest = 0;
    for (int i = 0; i < MC_AXES; i++)
    {
        int32_t d = (int32_t)((uint32_t)c->target[i] - (uint32_t)(position[i] >> 16));
        speed[i] = 0;
        if (d < 0) d = -(d + 1); /* can't overflow */
        if (d > furthest) furthest = d;
    }
    play_seq = c->seq;
    off_mark = frames_off;
    queue_out++;
    if (furthest > MC_STEP_ONE) begin_stop(MC_FAULT_START_MISMATCH);
    else state = MC_STATE_ARMING;
}

/* ---------- running ---------- */

/* How many ms of targets are waiting, counted from the start of the running slot */
static uint32_t buffer_level(void)
{
    uint16_t from = state == MC_STATE_ARMING ? play_seq : play_seq - 1;
    uint16_t last = queue_last_seq;
    return seq_after(last, from) ? (uint16_t)(last - from) : 0;
}

/* The PC's clock and ours are never quite the same. Make the slots up to 0.1% longer or shorter,
   so that the buffer stays near the level we want. */
static uint32_t trimmed_slot_length(void)
{
    level_average += ((float)buffer_level() - level_average) * 0.001f;

    float correction = (level_average - (float)config.buffer_ms) * 0.0002f;
    if (correction >  0.001f) correction =  0.001f;
    if (correction < -0.001f) correction = -0.001f;

    trim_ticks += correction * TICKS_PER_SLOT;
    if (trim_ticks >= 1.0f)  { trim_ticks -= 1.0f; return TICKS_PER_SLOT - 1; }
    if (trim_ticks <= -1.0f) { trim_ticks += 1.0f; return TICKS_PER_SLOT + 1; }
    return TICKS_PER_SLOT;
}

static void plan_running(stepgen_slot_t *slot)
{
    slot->ticks = trimmed_slot_length();

    /* Throw away targets that are already in the past */
    while (queue_count() && !seq_after(queue[queue_out % MC_QUEUE_SIZE].seq, play_seq)) queue_out++;

    if (queue_count() == 0)
    {
        if (state == MC_STATE_RUNNING) dry_ms = 0;
        state = MC_STATE_UNDERRUN;
        if (dry_ms++ >= config.grace_ms)
        {
            begin_stop(MC_FAULT_DISCONNECTED);
            plan_stopping(slot);
            return;
        }
        for (int i = 0; i < MC_AXES; i++) slot->speed[i] = speed[i]; /* coast */
        play_seq++;
        return;
    }
    if (state == MC_STATE_UNDERRUN)
    {
        state = MC_STATE_RUNNING;
        underrun_count++;
    }

    /* Straight line to the next target, however many ms away it is. If frames went missing,
       the gap is simply longer. The next slot works it out again from where we are then. */
    const command_t *c = &queue[queue_out % MC_QUEUE_SIZE];
    int32_t gap_ms = (uint16_t)(c->seq - play_seq);
    int32_t ticks  = (int32_t)slot->ticks + (gap_ms - 1) * TICKS_PER_SLOT;
    int64_t limit  = (int64_t)gap_ms * config.max_rate * MC_STEP_ONE / 1000 + MC_STEP_ONE;

    for (int i = 0; i < MC_AXES; i++)
    {
        int32_t distance = (int32_t)((uint32_t)c->target[i] - (uint32_t)(position[i] >> 16));
        if (distance > limit || distance < -limit)
        {
            begin_stop(MC_FAULT_OVERSPEED);
            plan_stopping(slot);
            return;
        }
        slot->speed[i] = (int32_t)((int64_t)distance * 65536 / ticks);
    }
    play_seq++;
}

static void plan_arming(stepgen_slot_t *slot)
{
    if (silent_ms > (uint32_t)config.buffer_ms + config.grace_ms)
    {
        begin_stop(MC_FAULT_DISCONNECTED);
        return;
    }
    if (buffer_level() + 1u < config.buffer_ms) return; /* +1: one more comes in before we move */

    last_fault    = MC_FAULT_NONE;
    level_average = config.buffer_ms;
    trim_ticks    = 0;
    state         = MC_STATE_RUNNING;
    plan_running(slot);
}

/* ---------- outputs ---------- */

static void update_outputs(void)
{
    int allowed = state != MC_STATE_UNCONFIGURED && !outputs_locked &&
                  silent_ms <= (uint32_t)config.buffer_ms + config.grace_ms;
    uint8_t bits = allowed ? frame_outputs : 0;

    if (pulse_ms)
    {
        pulse_ms--;
        bits |= config.disconnect_pulse_outputs;
    }
    board_set_outputs(bits);
    board_set_pwm(allowed ? frame_pwm : 0);
}

/* ---------- status ---------- */

static mc_card_frame_t status[2];
static volatile uint32_t status_number = 0; /* the newest one is status[status_number % 2] */

static void publish_status(uint32_t level, uint32_t count)
{
    uint32_t n = status_number + 1;
    mc_status_t *s = &status[n % 2].status;
    int enabled = state == MC_STATE_ARMING || state == MC_STATE_RUNNING || state == MC_STATE_UNDERRUN;

    s->version  = MC_VERSION;
    s->state    = state;
    s->seq      = enabled ? stepgen_snapshot.seq : frame_seq;
    memcpy(s->position, stepgen_snapshot.position, sizeof(s->position));
    s->inputs   = stepgen_snapshot.inputs;
    s->outputs  = board_read_outputs();
    s->buffer_level   = enabled ? (level > 255 ? 255 : level) : 0;
    s->last_fault     = last_fault;
    s->uptime_ms      = board_uptime_ms();
    s->underrun_count = underrun_count;
    s->buffer_count   = enabled ? count : 0;
    s->firmware       = FIRMWARE_BUILD;
    COMPLETE();
    status_number = n;
}

uint32_t motion_get_status(mc_card_frame_t *out)
{
    uint32_t n;
    do
    {
        n = status_number;
        COMPLETE();
        *out = status[n % 2];
        COMPLETE();
    } while (n != status_number); /* a new one came in while we were copying */
    return n;
}

/* ---------- once per slot ---------- */

void motion_plan(void)
{
    static uint32_t last_frames = 0;
    uint32_t f = frames;
    if (f != last_frames) silent_ms = 0;
    else if (silent_ms < 100000) silent_ms++;
    last_frames = f;

    /* The same instant as the snapshot, so look before we change anything */
    uint32_t level = buffer_level();
    uint32_t count = queue_count();

    stepgen_slot_t slot = {.ticks = TICKS_PER_SLOT};

    check_for_config();
    if (state == MC_STATE_ARMING || state == MC_STATE_RUNNING || state == MC_STATE_UNDERRUN)
    {
        if (stepgen_snapshot.late) begin_stop(MC_FAULT_INTERNAL);
        else if (frames_off != off_mark) begin_stop(MC_FAULT_NONE);
    }
    switch (state)
    {
        case MC_STATE_IDLE:     plan_idle();          break;
        case MC_STATE_ARMING:   plan_arming(&slot);   break;
        case MC_STATE_RUNNING:
        case MC_STATE_UNDERRUN: plan_running(&slot);  break;
        case MC_STATE_STOPPING: plan_stopping(&slot); break;
        case MC_STATE_FAULT:    plan_fault();         break;
    }
    slot.seq = play_seq;
    stepgen_set_next_slot(&slot);

    for (int i = 0; i < MC_AXES; i++)
    {
        speed[i]     = slot.speed[i];
        position[i] += (int64_t)slot.speed[i] * slot.ticks;
    }
    update_outputs();
    publish_status(level, count);
}

void motion_init(void)
{
    stepgen_slot_t slot = {.ticks = TICKS_PER_SLOT};
    stepgen_set_next_slot(&slot);
}
