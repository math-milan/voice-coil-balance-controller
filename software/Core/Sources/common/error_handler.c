/*
 * error_handler.c
 *
 *  Created on: Nov 14, 2026
 *      Author: gustj
 */

#include "common/error_handler.h"

#include "stm32f1xx_hal.h"
#include "hardware/pwm.h"

/* Definiert in pwm.c. */
extern TIM_HandleTypeDef htim1;

/* Letzter aufgetretener Fehler; bleibt fuer den Debugger auslesbar. */
static volatile error_code_t last_error = ERROR_NONE;

void Error_Handler(error_code_t error)
{
    last_error = (error == ERROR_NONE) ? ERROR_UNKNOWN : error;
    if (last_error == ERROR_TMP102_INIT || last_error == ERROR_TMP102_COMMUNICATION)
    {
        return;   /* TMP102-Fehler: Sensor nicht initialisiert. */
    }
    if (htim1.Instance == TIM1)
    {
        Set_HalfBridge1_Duty(0);
        Set_HalfBridge2_Duty(0);
    }

    __disable_irq();
    for (;;)
    {
    }
}

error_code_t Error_GetLast(void)
{
    return last_error;
}

bool Error_IsActive(void)
{
    return (last_error != ERROR_NONE);
}
