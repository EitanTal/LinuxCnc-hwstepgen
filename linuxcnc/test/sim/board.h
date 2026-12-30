#pragma once
/* Takes the place of Core/Inc/board.h, so that the card's real motion.c and stepgen.c run on this computer */
#include <stdint.h>

#define TICK_HZ         320000
#define CYCLES_PER_TICK 500

void     board_step_pin(int axis, int high);
void     board_dir_pin(int axis, int negative);
uint8_t  board_inputs(void);
void     board_set_outputs(uint8_t bits);
uint8_t  board_read_outputs(void);
uint32_t board_cycles(void);
void     board_request_plan(void);
void     board_set_pwm_hz(uint32_t hz);
void     board_set_pwm(uint16_t duty);
uint32_t board_uptime_ms(void);
