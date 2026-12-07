#ifndef DC_MOTOR_CONTROLLER_APPLICATION_H_
#define DC_MOTOR_CONTROLLER_APPLICATION_H_

/*
 * VORLAGE: Applikation fuer einen gewoehnlichen buerstenbehafteten DC-Motor
 * auf derselben Hardware (H-Bruecke HalfBridge1/2, Strommessung, Encoder1).
 * Aufbau analog zu voice_coil_controller_application:
 *   Stromregler (TIM4-ISR)  <-  Drehzahlregler (Motion-Task, TODO)
 * Auswahl zur Compile-Zeit in main.c (APP_DC_MOTOR_CONTROLLER).
 */

#include <stdbool.h>
#include <stdint.h>

#include "controllers/current_controller.h"
#include "controllers/sensor_controller.h"
#include "controllers/supervisor_controller.h"
#include "controllers/task_scheduler.h"

typedef enum {
    DC_CTR_UNINITIATED = 0,
    DC_CTR_INITIATED,
    DC_CTR_READY,
    DC_CTR_RUN,
    DC_CTR_ERROR
} dc_motor_controller_state_t;

typedef struct
{
    sensor_controller_t sensor;
    supervisor_controller_t supervisor;
    current_controller_t current;
    task_scheduler_t scheduler;

    /* TODO: eigenen Drehzahl-/Positionsregler fuer den DC-Motor einbinden
     * (z.B. controllers/speed_controller.h). Bis dahin nur Sollwerte. */
    int32_t speed_setpoint;      /* TODO: Einheit festlegen (z.B. rpm oder counts/s) */
    int32_t current_setpoint_mA;

    dc_motor_controller_state_t state;
    bool initialized;
    uint32_t startup_tick;
    uint32_t scheduled_motion_sequence;
    uint32_t foreground_loop_max_ticks;
    uint32_t foreground_loop_overruns;

} dc_motor_controller_application_t;

/*
 * Call after HAL_Init(), system-clock setup, and I2C1 initialization.
 * Initializes sensors and current controller, then starts PWM with the
 * current controller disabled until sensor startup and calibration are done.
 */
bool DC_MOTOR_CONTROLLER_APPLICATION_INIT(
    dc_motor_controller_application_t *inst,
    I2C_HandleTypeDef *hi2c);

/* Call continuously from the foreground loop; current control runs from TIM4. */
void DC_MOTOR_CONTROLLER_APPLICATION_UPDATE(dc_motor_controller_application_t *inst);

/* Sollwert fuer den (noch zu implementierenden) Drehzahlregler. */
void DC_MOTOR_CONTROLLER_APPLICATION_SET_SPEED(dc_motor_controller_application_t *inst,
                                               int32_t speed_setpoint);

#endif /* DC_MOTOR_CONTROLLER_APPLICATION_H_ */
