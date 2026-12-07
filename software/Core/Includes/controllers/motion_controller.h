#ifndef MOTION_CONTROLLER_H_
#define MOTION_CONTROLLER_H_

#include <stdbool.h>
#include <stdint.h>

#include "common/pi_controller.h"
#include "controllers/sensor_controller.h"

typedef struct
{
    pi_ctrl_t position_pi;
    pi_ctrl_t speed_pi;

    int32_t position_setpoint_mdeg;        /* aktiver (gerampter) Sollwert */
    int32_t position_target_mdeg;          /* Zielwert der Rampe */
    int32_t speed_setpoint_mdps;
    int32_t current_setpoint_mA;
    volatile int32_t position_error_mdeg;
    volatile int32_t position_output_mdps;
    volatile int32_t speed_error_mdps;
    volatile int32_t speed_output_mA;
    bool position_setpoint_configured;
    bool position_ramp_initialized;        /* Rampe startet am Istwinkel */
} motion_controller_t;

bool MOTION_CONTROLLER_INIT(motion_controller_t *inst);

/* RUNTIME-CONFIGURATION: Positions-Sollwert setzen.
 * Der Sollwert wird nicht gesprungen, sondern ab dem aktuellen Istwinkel mit
 * MOTION_POSITION_RAMP_RATE_MDPS auf den Zielwert gerampt.
 * Position is relative to the encoder origin and measured in millidegrees. */
void MOTION_CONTROLLER_SET_POSITION_SETPOINT(motion_controller_t *inst,
                                              int32_t position_mdeg);

/* Call once for each fresh encoder sample (nominally every 10 ms). */
bool MOTION_CONTROLLER_UPDATE(motion_controller_t *inst,
                              const sensor_data_t *sensors);

#endif /* MOTION_CONTROLLER_H_ */
