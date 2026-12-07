#ifndef ERROR_HANDLER_H
#define ERROR_HANDLER_H

#include <stdint.h>
#include <stdbool.h>

typedef enum
{
    ERROR_NONE = 0,

    // Hardware errors
    ERROR_ADC_INIT,
    ERROR_ADC_START,
    ERROR_PWM_INIT,
    ERROR_I2C_INIT,
    ERROR_ENCODER_INIT,

    // Sensor errors
    ERROR_TMP102_INIT,
    ERROR_TMP102_COMMUNICATION,
    ERROR_ANGLE_SENSOR_INIT,

    // Controller errors
    ERROR_CONTROLLER_INIT,

    // Communication errors
    ERROR_UART_INIT,
    ERROR_UART_COMMUNICATION,

    ERROR_UNKNOWN,
    ERROR_INIT_TIME_OUT

} error_code_t;

void Error_Handler(error_code_t error);

error_code_t Error_GetLast(void);
bool Error_IsActive(void);

#endif