#include "application/motor_controller_application.h"

#include <stddef.h>

#include "hardware/adc_acquisition.h"
#include "hardware/gpio_irq.h"
#include "hardware/pwm.h"

static void motor_controller_application_calibrate_center(
    motor_controller_application_t *inst,
    sensor_data_t *view_sensors)
{
    if (view_sensors->angle_valid)
    {
        MOTOR_SENSORS_SET_ANGLE_ZERO(&inst->sensor.motor);
        inst->sensor.motor.angle.velocity_mdps = 0;
        inst->sensor.data.angle_mdeg = 0;
        inst->sensor.data.angle_velocity_mdps = 0;
        view_sensors->angle_mdeg = 0;
        view_sensors->angle_velocity_mdps = 0;
    }

    if (view_sensors->encoder1_valid)
    {
        MOTOR_SENSORS_SET_ENCODER_ZERO(&inst->sensor.motor);
        inst->sensor.data.encoder1_position_mdeg = 0;
        view_sensors->encoder1_position_mdeg = 0;
    }
}

static void motor_controller_application_follow_display(
    motor_controller_application_t *inst,
    sensor_data_t *view_sensors)
{
    switch (inst->display.screen)
    {
        case DISPLAY_SCREEN_START:
            inst->step = MOTOR_APPLICATION_STEP_START;
            break;

        case DISPLAY_SCREEN_CENTER_QUESTION:
            inst->step = MOTOR_APPLICATION_STEP_CENTER_CHOICE;
            break;

        case DISPLAY_SCREEN_CENTER_PROMPT:
            inst->step = MOTOR_APPLICATION_STEP_CENTERING;
            break;

        case DISPLAY_SCREEN_STATUS:
            inst->step = MOTOR_APPLICATION_STEP_STATUS;
            if (DISPLAY_CONTROLLER_TAKE_CALIBRATION_REQUEST(&inst->display))
            {
                motor_controller_application_calibrate_center(inst,
                                                              view_sensors);
            }
            break;

        default:
            break;
    }
}

Can_Status_t MOTOR_CONTROLLER_APPLICATION_INIT(
    motor_controller_application_t *inst,
    I2C_HandleTypeDef *hi2c)
{
    Can_Status_t status;

    if ((inst == NULL) || (hi2c == NULL) ||
        (hi2c->Instance != I2C1) || (hi2c->State != HAL_I2C_STATE_READY))
    {
        return CAN_ERR_PARAM;
    }

    inst->initialized = false;
    inst->step = MOTOR_APPLICATION_STEP_START;
    inst->display_status = HAL_ERROR;

    MX_TIM1_Init();
    Set_HalfBridge1_Duty(0U);
    Set_HalfBridge2_Duty(0U);
    ADC_Acquisition_Init();

    SUPERVISOR_CONTROLLER_INIT(&inst->supervisor);
    SENSOR_CONTROLLER_INIT(&inst->sensor, hi2c);
    inst->encoder_button_initialized =
        GpioIrq_Init(GPIOB, GPIO_PIN_1, GPIO_PULLUP, 2U,
                     &inst->encoder_button_level_high);

    CURRENT_CONTROLLER_INIT(&inst->current);
    CURRENT_CONTROLLER_BIND_SENSOR(&inst->current, &inst->sensor);
    CURRENT_CONTROLLER_BIND_SUPERVISOR(&inst->current, &inst->supervisor);

    /* CAN is currently transmit-only and sends telemetry. */
    status = CAN_CONTROLLER_INIT(&inst->can, NULL);
    if (status != CAN_OK)
    {
        return status;
    }

    inst->display_status =
        DISPLAY_CONTROLLER_INIT(&inst->display, hi2c);
    inst->initialized = true;
    Motor_PWM_Start();

    CURRENT_CONTROLLER_ENABLE(&inst->current, true);

    return CAN_OK;
}

void MOTOR_CONTROLLER_APPLICATION_UPDATE(motor_controller_application_t *inst)
{
    display_view_model_t display_view;

    if ((inst == NULL) || !inst->initialized)
    {
        return;
    }

    SENSOR_CONTROLLER_UPDATE(&inst->sensor);

    display_view.sensors = SENSOR_CONTROLLER_GET_DATA(&inst->sensor);
    // if (SUPERVISOR_CONTROLLER_UPDATE(&inst->supervisor, &display_view.sensors))
    // {
    //     CURRENT_CONTROLLER_ENABLE(&inst->current, false);
    // }

    CAN_CONTROLLER_UPDATE(&inst->can, &inst->sensor);
    CAN_CONTROLLER_SET_LOOP_STATE(&inst->can, CAN_LOOP_CURRENT,
                                  inst->current.last_output,
                                  inst->current.last_error);

    DISPLAY_CONTROLLER_HANDLE_INPUT(
        &inst->display,
        display_view.sensors.menu_steps,
        display_view.sensors.menu_encoder_valid,
        display_view.sensors.menu_index_count,
        inst->encoder_button_initialized ?
            inst->encoder_button_level_high : true,
        HAL_GetTick());
    motor_controller_application_follow_display(inst, &display_view.sensors);

    DISPLAY_CONTROLLER_UPDATE(&inst->display, &display_view, HAL_GetTick());
    inst->display_status =
        DISPLAY_CONTROLLER_GET_STATUS(&inst->display);
}


