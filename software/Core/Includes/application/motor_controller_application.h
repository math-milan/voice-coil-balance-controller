#ifndef MOTOR_CONTROLLER_APPLICATION_H_
#define MOTOR_CONTROLLER_APPLICATION_H_

#include <stdbool.h>
#include <stdint.h>

#include "controllers/current_controller.h"
#include "controllers/motion_controller.h"
#include "controllers/sensor_controller.h"
#include "controllers/supervisor_controller.h"

enum motor_controller_state {
    UNINITIATED,
    STANDBY,
    ERROR_CTR,
    CONTROLLER_ON
};

typedef struct
{
    sensor_controller_t sensor;
    supervisor_controller_t supervisor;
    current_controller_t current;
    motion_controller_t motion;

    bool initialized;

    

    uint32_t last_motion_sample_tick;
    int32_t current_ramp_setpoint_mA;
} motor_controller_application_t;

/*
 * Call after HAL_Init(), system-clock setup, and I2C1 initialization.
 * Initializes the sensors and cascaded motion/current controllers, then
 * starts PWM with the current controller disabled. CAN and display are not
 * initialized or polled by this test application.
 */
bool MOTOR_CONTROLLER_APPLICATION_INIT(
    motor_controller_application_t *inst,
    I2C_HandleTypeDef *hi2c);

/* Call continuously from the foreground loop. The current loop runs from ADC ISR. */
void MOTOR_CONTROLLER_APPLICATION_UPDATE(motor_controller_application_t *inst);

#endif /* MOTOR_CONTROLLER_APPLICATION_H_ */
