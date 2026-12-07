#ifndef VOICE_COIL_CONTROLLER_APPLICATION_H_
#define VOICE_COIL_CONTROLLER_APPLICATION_H_

#include <stdbool.h>
#include <stdint.h>

#include "controllers/config_manager.h"
#include "controllers/current_controller.h"
#include "controllers/motion_controller.h"
#include "controllers/sensor_controller.h"
#include "controllers/supervisor_controller.h"
#include "controllers/task_scheduler.h"

typedef enum {
    CTR_UNINITIATED = 0,
    CTR_INITIATED,
    CTR_READY,
    CTR_LIFTOFF,    /* Startmodus: Strom rampen, bis die Wippe vom Anschlag abhebt */
    CTR_RUN,
    CTR_ERROR
} voice_coil_controller_state_t;

typedef struct
{
    sensor_controller_t sensor;
    supervisor_controller_t supervisor;
    current_controller_t current;
    motion_controller_t motion;
    task_scheduler_t scheduler;
    config_manager_t config;      /* Laufzeitparameter (EEPROM U602) */

    voice_coil_controller_state_t state;
    bool initialized;
    uint32_t startup_tick;
    uint32_t standstill_since_tick;  /* Beginn der aktuellen Ruhephase */
    bool standstill;                 /* Wippe aktuell im Ruheband */
    bool zero_calibration_started;   /* Strom-Nullpunktmessung laeuft/fertig */
    uint32_t scheduled_motion_sequence;
    /* Startmodus (CTR_LIFTOFF) */
    int32_t liftoff_rest_angle_mdeg;     /* Rohwinkel beim Start der Stromrampe */
    int32_t liftoff_current_centi_mA;    /* gerampter Strom in 0.01 mA */
    uint32_t foreground_loop_max_ticks;
    uint32_t foreground_loop_overruns;

} voice_coil_controller_application_t;

/*
 * Call after HAL_Init(), system-clock setup, and I2C1 initialization.
 * Initializes the sensors and cascaded motion/current controllers, then
 * starts PWM with the current controller disabled until sensor startup and
 * current calibration are complete. CAN and display are not initialized or polled.
 */
bool VOICE_COIL_CONTROLLER_APPLICATION_INIT(
    voice_coil_controller_application_t *inst,
    I2C_HandleTypeDef *hi2c);

/* Call continuously from the foreground loop; current control runs from TIM4. */
void VOICE_COIL_CONTROLLER_APPLICATION_UPDATE(voice_coil_controller_application_t *inst);

#endif /* VOICE_COIL_CONTROLLER_APPLICATION_H_ */
