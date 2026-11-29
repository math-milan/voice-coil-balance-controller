#ifndef MOTOR_CONTROLLER_APPLICATION_H_
#define MOTOR_CONTROLLER_APPLICATION_H_

#include <stdbool.h>
#include <stdint.h>

#include "controllers/can_controller.h"
#include "controllers/current_controller.h"
#include "controllers/sensor_controller.h"
#include "controllers/supervisor_controller.h"
#include "application/ui/display_controller.h"

typedef enum
{
    MOTOR_APPLICATION_STEP_START = 0,
    MOTOR_APPLICATION_STEP_CENTER_CHOICE,
    MOTOR_APPLICATION_STEP_CENTERING,
    MOTOR_APPLICATION_STEP_STATUS
} motor_application_step_t;

typedef struct
{
    sensor_controller_t sensor;
    supervisor_controller_t supervisor;
    current_controller_t current;
    can_controller_t can;
    display_controller_t display;

    /* Anwendungsschritt passend zum aktuellen Display-Ablauf. */
    motor_application_step_t step;
    bool initialized;
    volatile bool encoder_button_level_high;
    bool encoder_button_initialized;
    HAL_StatusTypeDef display_status;
} motor_controller_application_t;

/*
 * Call after HAL_Init(), system-clock setup, and I2C1 initialization.
 * Initializes the application controllers and peripherals, then starts PWM
 * with the current controller disabled. OLED startup errors are reported in
 * display_status and do not prevent the motor application from starting.
 * The menu encoder uses TIM3 (PB4/PB5); its active-low push-button is PB1.
 */
Can_Status_t MOTOR_CONTROLLER_APPLICATION_INIT(
    motor_controller_application_t *inst,
    I2C_HandleTypeDef *hi2c);

/* Call continuously from the foreground loop. The current loop runs from ADC ISR. */
void MOTOR_CONTROLLER_APPLICATION_UPDATE(motor_controller_application_t *inst);

#endif /* MOTOR_CONTROLLER_APPLICATION_H_ */
