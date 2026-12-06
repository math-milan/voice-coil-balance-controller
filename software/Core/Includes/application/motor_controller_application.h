#ifndef MOTOR_CONTROLLER_APPLICATION_H_
#define MOTOR_CONTROLLER_APPLICATION_H_

#include <stdbool.h>
#include <stdint.h>

#include "controllers/current_controller.h"
#include "controllers/motion_controller.h"
#include "controllers/sensor_controller.h"
#include "controllers/supervisor_controller.h"
#include "controllers/task_scheduler.h"

typedef enum {
    CTR_UNINITIATED = 0,
    CTR_INITIATED,
    CTR_READY,
    CTR_RUN,
    CTR_ERROR
} motor_controller_state_t;

typedef struct
{
    sensor_controller_t sensor;
    supervisor_controller_t supervisor;
    current_controller_t current;
    motion_controller_t motion;
    task_scheduler_t scheduler;

    motor_controller_state_t state;
    bool initialized;
    uint32_t startup_tick;
    uint32_t scheduled_motion_sequence;
    uint32_t foreground_loop_max_ticks;
    uint32_t foreground_loop_overruns;

} motor_controller_application_t;

/*
 * Call after HAL_Init(), system-clock setup, and I2C1 initialization.
 * Initializes the sensors and cascaded motion/current controllers, then
 * starts PWM with the current controller disabled until sensor startup and
 * current calibration are complete. CAN and display are not initialized or polled.
 */
bool MOTOR_CONTROLLER_APPLICATION_INIT(
    motor_controller_application_t *inst,
    I2C_HandleTypeDef *hi2c);

/* Call continuously from the foreground loop; current control runs from TIM4. */
void MOTOR_CONTROLLER_APPLICATION_UPDATE(motor_controller_application_t *inst);

#endif /* MOTOR_CONTROLLER_APPLICATION_H_ */
