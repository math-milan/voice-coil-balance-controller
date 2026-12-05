#include "application/motor_controller_application.h"

#include <stddef.h>

#include "common/error_handler.h"
#include "hardware/adc_acquisition.h"
#include "hardware/pwm.h"
#include "hardware/serial_telemetry.h"

#define MOTION_INITIAL_POSITION_SETPOINT_MDEG 0
#define CURRENT_RAMP_STEP_MA 20
#define CURRENT_TEST_SETPOINT_MA 350

bool MOTOR_CONTROLLER_APPLICATION_INIT(motor_controller_application_t *inst, I2C_HandleTypeDef *hi2c)
{
    if ((inst == NULL) || (hi2c == NULL) ||
        (hi2c->Instance != I2C1) || (hi2c->State != HAL_I2C_STATE_READY))
    {
        return false;
    }

    inst->initialized = false;

    MX_TIM1_Init();
    Set_HalfBridge1_Duty(0U);
    Set_HalfBridge2_Duty(0U);
    ADC_Acquisition_Init();
    ADC_Acquisition_Start();
    Motor_PWM_Start();

    SUPERVISOR_CONTROLLER_INIT(&inst->supervisor);
    SENSOR_CONTROLLER_INIT(&inst->sensor, hi2c);

    CURRENT_CONTROLLER_INIT(&inst->current);
    CURRENT_CONTROLLER_BIND_SENSOR(&inst->current, &inst->sensor);
    CURRENT_CONTROLLER_BIND_SUPERVISOR(&inst->current, &inst->supervisor);

    if (!MOTION_CONTROLLER_INIT(&inst->motion))
    {
        Error_Handler(ERROR_CONTROLLER_INIT);
        return false;
    }
    MOTION_CONTROLLER_SET_POSITION_SETPOINT(&inst->motion, MOTION_INITIAL_POSITION_SETPOINT_MDEG);

    SERIAL_TELEMETRY_INIT();

    inst->last_motion_sample_tick = inst->sensor.last_motion_tick;
    inst->current_ramp_setpoint_mA = 0;
    inst->initialized = true;

    CURRENT_CONTROLLER_SET_CURRENT_INT_32(&inst->current, 0);

    return true;
}

void MOTOR_CONTROLLER_APPLICATION_UPDATE(motor_controller_application_t *inst)
{
    sensor_data_t sensors;

    if ((inst == NULL) || !inst->initialized)
    {
        return;
    }

    SENSOR_CONTROLLER_UPDATE(&inst->sensor);

    sensors = SENSOR_CONTROLLER_GET_DATA(&inst->sensor);
    SERIAL_TELEMETRY_UPDATE(&sensors);

    if (SUPERVISOR_CONTROLLER_UPDATE(&inst->supervisor, &sensors))
    {
        CURRENT_CONTROLLER_ENABLE(&inst->current, false);
    }
    else if (inst->sensor.last_motion_tick != inst->last_motion_sample_tick)
    {
        inst->last_motion_sample_tick = inst->sensor.last_motion_tick;

        if (inst->current_ramp_setpoint_mA < CURRENT_TEST_SETPOINT_MA)
        {
            inst->current_ramp_setpoint_mA += CURRENT_RAMP_STEP_MA;
            if (inst->current_ramp_setpoint_mA > CURRENT_TEST_SETPOINT_MA)
            {
                inst->current_ramp_setpoint_mA = CURRENT_TEST_SETPOINT_MA;
            }
        }
        CURRENT_CONTROLLER_SET_CURRENT_INT_32(&inst->current, inst->current_ramp_setpoint_mA);
        // if (MOTION_CONTROLLER_UPDATE(&inst->motion, &sensors))
        // {
        //     CURRENT_CONTROLLER_SET_CURRENT_INT_32(&inst->current, inst->motion.current_setpoint_mA);
        // }
    }
}


