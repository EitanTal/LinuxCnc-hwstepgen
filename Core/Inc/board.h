#pragma once

/*
 * The few places where the step generator touches the hardware.
 * The rest of stepgen.c and motion.c is plain C, so it can also run on a PC for testing.
 */

#include "main.h"

#define TICK_HZ        320000   /* TIM7: 160MHz / 500 */
#define CYCLES_PER_TICK 500

static inline void board_step_pin(int axis, int high)
{
    static GPIO_TypeDef *const port[] = {XP_GPIO_Port, YP_GPIO_Port, ZP_GPIO_Port, AP_GPIO_Port};
    static const uint32_t      pin[]  = {XP_Pin, YP_Pin, ZP_Pin, AP_Pin};
    port[axis]->BSRR = high ? pin[axis] : pin[axis] << 16;
}

/* Direction pin: low = positive, high = negative. Same as the old firmware */
static inline void board_dir_pin(int axis, int negative)
{
    static GPIO_TypeDef *const port[] = {XD_GPIO_Port, YD_GPIO_Port, ZD_GPIO_Port, AD_GPIO_Port};
    static const uint32_t      pin[]  = {XD_Pin, YD_Pin, ZD_Pin, AD_Pin};
    port[axis]->BSRR = negative ? pin[axis] : pin[axis] << 16;
}

/* IN1..IN4 are PB12..PB15. The isolators pull the pin low when current flows, so invert */
static inline uint8_t board_inputs(void)
{
    return (~IN1_GPIO_Port->IDR >> 12) & 0xF;
}

/* OUT1..OUT4 are PC6..PC9 */
static inline void board_set_outputs(uint8_t bits)
{
    OUT1_GPIO_Port->BSRR = ((bits & 0xFu) << 6) | ((~bits & 0xFu) << (6 + 16));
}

static inline uint8_t board_read_outputs(void)
{
    return (OUT1_GPIO_Port->IDR >> 6) & 0xF;
}

static inline uint32_t board_cycles(void)
{
    return DWT->CYCCNT;
}

/* Makes motion_plan() run as soon as the step timer interrupt is done (PendSV) */
static inline void board_request_plan(void)
{
    SCB->ICSR = SCB_ICSR_PENDSVSET_Msk;
}

void board_init(void);                 /* interrupt priorities and spindle PWM */
void board_start_ticks(void);          /* from here on, stepgen_tick() runs TICK_HZ times per second */
void board_set_pwm_hz(uint32_t hz);
void board_set_pwm(uint16_t duty);     /* 0 = pin always low, 65535 = pin always high */
uint32_t board_uptime_ms(void);
