#include "board.h"

extern TIM_HandleTypeDef htim7;

/*
 * Interrupts, most urgent first:
 *   0  TIM7     stepgen_tick()     every 3.125us, makes the pulses
 *   3  PendSV   motion_plan()      every 1ms, decides where to go next
 *   6  USB      frames from the PC
 *  15  SysTick  HAL_GetTick()
 */
void board_init(void)
{
    HAL_NVIC_SetPriority(TIM7_IRQn, 0, 0);
    HAL_NVIC_SetPriority(PendSV_IRQn, 3, 0);
    HAL_NVIC_SetPriority(OTG_FS_IRQn, 6, 0);

    /* Pausing in the debugger also pauses the step timer */
    __HAL_DBGMCU_FREEZE_TIM7();

    /* Spindle PWM on PA8, from TIM1 channel 1. (CubeMX set the pin up for LPTIM2.) */
    __HAL_RCC_TIM1_CLK_ENABLE();
    TIM1->CR1   = TIM_CR1_ARPE;
    TIM1->CCMR1 = (6u << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE; /* PWM mode 1: high while CNT < CCR1 */
    TIM1->CCR1  = 0;
    TIM1->CCER  = TIM_CCER_CC1E;
    TIM1->BDTR  = TIM_BDTR_MOE;
    board_set_pwm_hz(1000);
    TIM1->CR1  |= TIM_CR1_CEN;

    GPIO_InitTypeDef pin = {0};
    pin.Pin       = SPINDLE_PWM_Pin;
    pin.Mode      = GPIO_MODE_AF_PP;
    pin.Pull      = GPIO_NOPULL;
    pin.Speed     = GPIO_SPEED_FREQ_LOW;
    pin.Alternate = GPIO_AF1_TIM1;
    HAL_GPIO_Init(SPINDLE_PWM_GPIO_Port, &pin);
}

void board_start_ticks(void)
{
    HAL_TIM_Base_Start_IT(&htim7);
}

void board_set_pwm_hz(uint32_t hz)
{
    uint32_t counts = SystemCoreClock / hz;
    uint32_t prescaler = counts / 65535 + 1;

    TIM1->PSC  = prescaler - 1;
    TIM1->ARR  = counts / prescaler - 1;
    TIM1->CCR1 = 0;
    TIM1->EGR  = TIM_EGR_UG; /* use the new values now */
}

void board_set_pwm(uint16_t duty)
{
    TIM1->CCR1 = (duty * (TIM1->ARR + 1)) / 65535;
}

uint32_t board_uptime_ms(void)
{
    return HAL_GetTick();
}
