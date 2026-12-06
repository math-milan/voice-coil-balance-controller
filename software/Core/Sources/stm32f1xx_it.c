#include "stm32f1xx_hal.h"
#include "hardware/pwm.h"
#include "controllers/tmp_controller.h"

void SysTick_Handler(void)
{
    HAL_IncTick();
}

void TIM4_IRQHandler(void)
{
    HAL_TIM_IRQHandler(&htim4);
}

void I2C1_EV_IRQHandler(void)
{
    TMP_CONTROLLER_I2C_EV_IRQHandler();
}

void I2C1_ER_IRQHandler(void)
{
    TMP_CONTROLLER_I2C_ER_IRQHandler();
}
