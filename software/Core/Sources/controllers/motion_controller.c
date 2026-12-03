#include "controllers/motion_controller.h"

#include <stddef.h>

/*
 * Initial commissioning values for a 10 ms outer-loop period.
 * Position PI: mdeg -> mdps; speed PI: mdps -> mA.
 * Tune these values on the real mechanism before increasing the limits.
 */
#define POSITION_PI_KP_Q16       131       /* 0.002 rpm/mdeg */
#define POSITION_PI_KI_Q16       1         /* Ki * 10 ms */
#define SPEED_PI_KP_Q16          655360    /* 10 mA/rpm */
#define SPEED_PI_KI_Q16          65536     /* Ki * 10 ms */
#define SPEED_SETPOINT_LIMIT_MDPS 20
#define CURRENT_SETPOINT_LIMIT_MA 500

bool MOTION_CONTROLLER_INIT(motion_controller_t *inst)
{
    if (inst == NULL)
    {
        return false;
    }

    inst->position_setpoint_mdeg = 0;
    inst->speed_setpoint_mdps = 0;
    inst->current_setpoint_mA = 0;
    inst->position_setpoint_configured = false;

    return (pi_init(&inst->position_pi,
                    POSITION_PI_KP_Q16,
                    POSITION_PI_KI_Q16,
                    -SPEED_SETPOINT_LIMIT_MDPS,
                    SPEED_SETPOINT_LIMIT_MDPS) == PI_OK) &&
           (pi_init(&inst->speed_pi,
                    SPEED_PI_KP_Q16,
                    SPEED_PI_KI_Q16,
                    -CURRENT_SETPOINT_LIMIT_MA,
                    CURRENT_SETPOINT_LIMIT_MA) == PI_OK);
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

bool MOTION_CONTROLLER_UPDATE(motion_controller_t *inst,
                              const sensor_data_t *sensors)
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

    inst->speed_setpoint_mdps = pi_update(&inst->position_pi, inst->position_setpoint_mdeg, sensors->encoder1_position_mdeg);
    inst->current_setpoint_mA = pi_update(&inst->speed_pi, inst->speed_setpoint_mdps, sensors->angle_velocity_mdps);

    return true;
}
