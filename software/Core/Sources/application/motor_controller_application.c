#include "application/motor_controller_application.h"

#include <stddef.h>

#include "common/error_handler.h"
#include "hardware/adc_acquisition.h"
#include "hardware/pwm.h"
#include "hardware/serial_telemetry.h"

#define MOTION_INITIAL_POSITION_SETPOINT_MDEG 0
#define SENSOR_STARTUP_TIMEOUT_MS 1000U

static void motor_controller_update_uninitiated(motor_controller_application_t *inst);
static void motor_controller_update_initiated(motor_controller_application_t *inst);
static void motor_controller_update_ready(motor_controller_application_t *inst);
static void motor_controller_update_run(motor_controller_application_t *inst);
static void motor_controller_update_error(motor_controller_application_t *inst);
static void motor_controller_disable(motor_controller_application_t *inst);
static bool motor_controller_sensors_ready(const sensor_data_t *sensors);

typedef void (*state_maschine_update_t)(motor_controller_application_t *);

static state_maschine_update_t state_maschine_update_func[5] = {
    &motor_controller_update_uninitiated,
    &motor_controller_update_initiated,
    &motor_controller_update_ready,
    &motor_controller_update_run,
    &motor_controller_update_error
};

static void motor_controller_disable(motor_controller_application_t *inst)
{
    CURRENT_CONTROLLER_SET_CURRENT_INT_32(&inst->current, 0);
    CURRENT_CONTROLLER_ENABLE(&inst->current, false);
    Set_HalfBridge1_Duty(0U);
    Set_HalfBridge2_Duty(0U);
}

static bool motor_controller_sensors_ready(const sensor_data_t *sensors)
{
    return sensors->angle_valid &&
           sensors->encoder1_valid &&
           sensors->current_valid &&
           sensors->vbus_valid;
}

static void motor_controller_update_uninitiated(motor_controller_application_t *inst)
{
    // motor_controller_disable(inst);
    // inst->state = CTR_INITIATED;
}

static void motor_controller_update_initiated(motor_controller_application_t *inst)
{
    const sensor_data_t sensors = SENSOR_CONTROLLER_GET_DATA(&inst->sensor);

    if (SUPERVISOR_CONTROLLER_IS_TRIPPED(&inst->supervisor))
    {
        motor_controller_disable(inst);
        inst->state = CTR_ERROR;
        return;
    }

    if (CURRENT_CONTROLLER_IS_ZERO_CALIBRATION_COMPLETE(&inst->current) &&
        motor_controller_sensors_ready(&sensors))
    {
        inst->state = CTR_READY;
        return;
    }

    if ((HAL_GetTick() - inst->startup_tick) >= SENSOR_STARTUP_TIMEOUT_MS)
    {
        motor_controller_disable(inst);
        inst->state = CTR_ERROR;
        Error_Handler(ERROR_UNKNOWN);
    }
}

static void motor_controller_update_ready(motor_controller_application_t *inst)
{
    // inst->state = CTR_RUN;
}

static void motor_controller_update_run(motor_controller_application_t *inst)
{
    const sensor_data_t sensors = SENSOR_CONTROLLER_GET_DATA(&inst->sensor);

    if (SUPERVISOR_CONTROLLER_IS_TRIPPED(&inst->supervisor) ||
        !motor_controller_sensors_ready(&sensors))
    {
        motor_controller_disable(inst);
        inst->state = CTR_ERROR;
        return;
    }

    if (inst->sensor.last_motion_tick == inst->last_motion_sample_tick)
    {
        return;
    }

    inst->last_motion_sample_tick = inst->sensor.last_motion_tick;
    if (!MOTION_CONTROLLER_UPDATE(&inst->motion, &sensors))
    {
        motor_controller_disable(inst);
        inst->state = CTR_ERROR;
        return;
    }

    CURRENT_CONTROLLER_SET_CURRENT_INT_32(&inst->current, inst->motion.current_setpoint_mA);
    CURRENT_CONTROLLER_ENABLE(&inst->current, true);
}

static void motor_controller_update_error(motor_controller_application_t *inst)
{
    motor_controller_disable(inst);
}

bool MOTOR_CONTROLLER_APPLICATION_INIT(motor_controller_application_t *inst, I2C_HandleTypeDef *hi2c)
{
    if ((inst == NULL) || (hi2c == NULL) ||
        (hi2c->Instance != I2C1) || (hi2c->State != HAL_I2C_STATE_READY))
    {
        return false;
    }

    inst->state = CTR_INITIATED;
    inst->initialized = false;
    inst->startup_tick = HAL_GetTick();
    inst->last_motion_sample_tick = 0U;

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
    inst->startup_tick = HAL_GetTick();
    inst->initialized = true;

    CURRENT_CONTROLLER_SET_CURRENT_INT_32(&inst->current, 0);
    CURRENT_CONTROLLER_CALIBRATE_ZERO(&inst->current);

    return true;
}

void MOTOR_CONTROLLER_APPLICATION_UPDATE(motor_controller_application_t *inst)
{
    if ((inst == NULL) || !inst->initialized)
    {
        return;
    }

    SENSOR_CONTROLLER_UPDATE(&inst->sensor);

    SERIAL_TELEMETRY_UPDATE(&inst->sensor.data, &inst->motion, &inst->current);

    if (SUPERVISOR_CONTROLLER_UPDATE(&inst->supervisor, &inst->sensor.data))
    {
        motor_controller_disable(inst);
        inst->state = CTR_ERROR;
    }

    if ((unsigned int)inst->state >= (sizeof(state_maschine_update_func) / sizeof(state_maschine_update_func[0])))
    {
        motor_controller_disable(inst);
        inst->state = CTR_ERROR;
        return;
    }

    state_maschine_update_func[(unsigned int)inst->state](inst);
}


