#include "controllers/motion_controller.h"

#include <stddef.h>

/*
 * Konservative Inbetriebnahmewerte fuer eine 10-ms-Positionsschleife.
 * Position PI: mdeg -> mdps; speed PI: mdps -> mA.
 * Erst nach ruhigem Einschwingen langsam erhoehen.
 */
// #define POSITION_PI_KP_Q16        4192
// #define POSITION_PI_KI_Q16        0

// #define SPEED_PI_KP_Q16           1147
// #define SPEED_PI_KI_Q16           600
#define POSITION_PI_KP_Q16  205887
#define POSITION_PI_KI_Q16  0
#define SPEED_PI_KP_Q16     14374
#define SPEED_PI_KI_Q16     452

#define SPEED_SETPOINT_LIMIT_MDPS 15000
#define CURRENT_SETPOINT_LIMIT_MA 150
#define POSITION_DEADBAND_MDEG    1000

bool MOTION_CONTROLLER_INIT(motion_controller_t *inst)
{
    if (inst == NULL)
    {
        return false;
    }

    inst->position_setpoint_mdeg = 0;
    inst->speed_setpoint_mdps = 0;
    inst->current_setpoint_mA = 0;
    inst->position_error_mdeg = 0;
    inst->position_output_mdps = 0;
    inst->speed_error_mdps = 0;
    inst->speed_output_mA = 0;
    inst->position_setpoint_configured = false;

    return (pi_init(&inst->position_pi, POSITION_PI_KP_Q16, POSITION_PI_KI_Q16, -SPEED_SETPOINT_LIMIT_MDPS, SPEED_SETPOINT_LIMIT_MDPS) == PI_OK) &&
           (pi_init(&inst->speed_pi, SPEED_PI_KP_Q16, SPEED_PI_KI_Q16, -CURRENT_SETPOINT_LIMIT_MA, CURRENT_SETPOINT_LIMIT_MA) == PI_OK);
}

void MOTION_CONTROLLER_SET_POSITION_SETPOINT(motion_controller_t *inst,
                                              int32_t position_mdeg)
{
    if (inst != NULL)
    {
        inst->position_setpoint_mdeg = position_mdeg;
        inst->position_setpoint_configured = true;
        pi_reset(&inst->position_pi, 0);
    }
}

bool MOTION_CONTROLLER_UPDATE(motion_controller_t *inst, const sensor_data_t *sensors)
{
    if ((inst == NULL) || (sensors == NULL) || !sensors->encoder1_valid)
    {
        return false;
    }

    if (!inst->position_setpoint_configured)
    {
        /* Hold the position at startup unless the application sets a target. */
        inst->position_setpoint_mdeg = sensors->encoder1_position_mdeg;
        inst->position_setpoint_configured = true;
    }
    const int32_t position_error_mdeg =
        inst->position_setpoint_mdeg - sensors->angle_mdeg;
    inst->position_error_mdeg = position_error_mdeg;
    inst->speed_setpoint_mdps =
        (position_error_mdeg > POSITION_DEADBAND_MDEG ||
         position_error_mdeg < -POSITION_DEADBAND_MDEG)
            ? pi_update(&inst->position_pi, inst->position_setpoint_mdeg,
                        sensors->angle_mdeg)
            : 0;
    inst->position_output_mdps = inst->speed_setpoint_mdps;
    inst->speed_error_mdps =
        inst->speed_setpoint_mdps - sensors->angle_velocity_mdps;
    inst->current_setpoint_mA =
        pi_update(&inst->speed_pi, inst->speed_setpoint_mdps,
                  sensors->angle_velocity_mdps);
    inst->speed_output_mA = inst->current_setpoint_mA;

    return true;
}
