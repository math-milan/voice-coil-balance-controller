#include "application/motor_controller_application.h"

#include <stddef.h>

#include "common/error_handler.h"
#include "hardware/adc_acquisition.h"
#include "hardware/led.h"
#include "hardware/pwm.h"
#include "hardware/serial_telemetry.h"

#define MOTION_INITIAL_POSITION_SETPOINT_MDEG 46000
#define SENSOR_STARTUP_TIMEOUT_MS 1000U
#define SCHEDULER_CLOCK_HZ 72000000U
#define MOTION_RESPONSE_DEADLINE_TICKS (SCHEDULER_CLOCK_HZ / SENSOR_CONTROLLER_MOTION_SAMPLE_RATE_HZ)
#define MOTION_WCET_BUDGET_TICKS (SCHEDULER_CLOCK_HZ / 2000U)
#define TELEMETRY_SERVICE_PERIOD_TICKS (SCHEDULER_CLOCK_HZ / 1000U)
#define FOREGROUND_LOOP_BUDGET_TICKS (SCHEDULER_CLOCK_HZ / 500U)
#define STATUS_LED_BLINK_HALF_PERIOD_MS 250U

enum
{
    MOTOR_TASK_SUPERVISOR = 0U,
    MOTOR_TASK_MOTION,
    MOTOR_TASK_TELEMETRY
};

static void motor_controller_update_uninitiated(motor_controller_application_t *inst);
static void motor_controller_update_initiated(motor_controller_application_t *inst);
static void motor_controller_update_ready(motor_controller_application_t *inst);
static void motor_controller_update_run(motor_controller_application_t *inst);
static void motor_controller_update_error(motor_controller_application_t *inst);
static void motor_controller_disable(motor_controller_application_t *inst);
static bool motor_controller_sensors_ready(const sensor_data_t *sensors);
static uint32_t scheduler_clock(void *context);
static void motor_supervisor_task(void *context, uint32_t sequence, uint32_t missed);
static void motor_motion_task(void *context, uint32_t sequence, uint32_t missed);
static void motor_telemetry_task(void *context, uint32_t sequence, uint32_t missed);
static void motor_record_loop_time(motor_controller_application_t *inst,
                                   uint32_t loop_start);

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
    return sensors->angle_valid && sensors->encoder1_valid && sensors->current_valid && sensors->vbus_valid &&
           sensors->mosfet_temperature_valid;
}

static uint32_t scheduler_clock(void *context)
{
    (void)context;
    return DWT->CYCCNT;
}

static void motor_supervisor_task(void *context, uint32_t sequence, uint32_t missed)
{
    motor_controller_application_t *inst = (motor_controller_application_t *)context;
    const sensor_data_t sensors = SENSOR_CONTROLLER_GET_DATA(&inst->sensor);
    const uint32_t sample_age = DWT->CYCCNT - sensors.adc_sample_timestamp;

    (void)sequence;
    if (SUPERVISOR_CONTROLLER_UPDATE(&inst->supervisor, ((missed == 0U) && (sample_age < (2U * MOTION_RESPONSE_DEADLINE_TICKS))) ? &sensors : NULL))
    {
        motor_controller_disable(inst);
        inst->state = CTR_ERROR;
    }
}

static void motor_motion_task(void *context, uint32_t sequence, uint32_t missed)
{
    motor_controller_application_t *inst = (motor_controller_application_t *)context;
    const sensor_data_t sensors = SENSOR_CONTROLLER_GET_DATA(&inst->sensor);

    if (missed != 0U)
    {
        motor_controller_disable(inst);
        inst->state = CTR_ERROR;
        return;
    }
    if ((inst->state != CTR_RUN) ||
        (sensors.motion_sample_sequence != sequence) ||
        !motor_controller_sensors_ready(&sensors))
    {
        return;
    }

    if (SUPERVISOR_CONTROLLER_IS_TRIPPED(&inst->supervisor) ||
        !MOTION_CONTROLLER_UPDATE(&inst->motion, &sensors))
    {
        motor_controller_disable(inst);
        inst->state = CTR_ERROR;
        return;
    }

    CURRENT_CONTROLLER_SET_CURRENT_INT_32(&inst->current, inst->motion.current_setpoint_mA);
    CURRENT_CONTROLLER_ENABLE(&inst->current, true);
}

static void motor_telemetry_task(void *context, uint32_t sequence, uint32_t missed)
{
    motor_controller_application_t *inst = (motor_controller_application_t *)context;

    (void)sequence;
    (void)missed;
    SERIAL_TELEMETRY_UPDATE(&inst->sensor.data, &inst->motion, &inst->current,
                            &inst->supervisor);
}

static void motor_record_loop_time(motor_controller_application_t *inst, uint32_t loop_start)
{
    const uint32_t elapsed = DWT->CYCCNT - loop_start;

    if (elapsed > inst->foreground_loop_max_ticks)
    {
        inst->foreground_loop_max_ticks = elapsed;
    }
    if (elapsed > FOREGROUND_LOOP_BUDGET_TICKS)
    {
        inst->foreground_loop_overruns++;
        motor_controller_disable(inst);
        inst->state = CTR_ERROR;
    }
}

static void motor_controller_update_uninitiated(motor_controller_application_t *inst)
{
    // motor_controller_disable(inst);
    // inst->state = CTR_INITIATED;
}

static void motor_controller_update_initiated(motor_controller_application_t *inst)
{
    const sensor_data_t sensors = SENSOR_CONTROLLER_GET_DATA(&inst->sensor);

    if (CURRENT_CONTROLLER_IS_ZERO_CALIBRATION_COMPLETE(&inst->current) && motor_controller_sensors_ready(&sensors) && inst->sensor.data.angle_velocity_mdps == 0)
    {
        SUPERVISOR_CONTROLLER_RESET(&inst->supervisor, &inst->sensor.data);

        inst->state = CTR_READY;
        return;
    }

    if ((HAL_GetTick() - inst->startup_tick) >= SENSOR_STARTUP_TIMEOUT_MS)
    {
        motor_controller_disable(inst);
        inst->state = CTR_ERROR;
        Error_Handler(ERROR_INIT_TIME_OUT);
    }
}

static void motor_controller_update_ready(motor_controller_application_t *inst)
{
    inst->state = CTR_RUN;
}

static void motor_controller_update_run(motor_controller_application_t *inst)
{
    const sensor_data_t sensors = SENSOR_CONTROLLER_GET_DATA(&inst->sensor);

    if (SUPERVISOR_CONTROLLER_IS_TRIPPED(&inst->supervisor) || !motor_controller_sensors_ready(&sensors))
    {
        motor_controller_disable(inst);
        inst->state = CTR_ERROR;
    }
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
    inst->foreground_loop_max_ticks = 0U;
    inst->foreground_loop_overruns = 0U;

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    TASK_SCHEDULER_INIT(&inst->scheduler, scheduler_clock, NULL);

    MX_TIM1_Init();
    Set_HalfBridge1_Duty(0U);
    Set_HalfBridge2_Duty(0U);
    ADC_Acquisition_Init();

    SUPERVISOR_CONTROLLER_INIT(&inst->supervisor);
    if (!SENSOR_CONTROLLER_INIT(&inst->sensor, hi2c))
    {
        return false;
    }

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

    CURRENT_CONTROLLER_SET_CURRENT_INT_32(&inst->current, 0);
    CURRENT_CONTROLLER_CALIBRATE_ZERO(&inst->current);

    {
        const task_scheduler_task_config_t supervisor_task = {
            .run = motor_supervisor_task,
            .context = inst,
            .trigger = TASK_SCHEDULER_PERIODIC,
            .execution_context = TASK_SCHEDULER_CONTEXT_FOREGROUND,
            .priority = TASK_SCHEDULER_PRIORITY_CRITICAL,
            .input_rate_hz = 0U,
            .period_ticks = MOTION_RESPONSE_DEADLINE_TICKS,
            .response_deadline_ticks = MOTION_RESPONSE_DEADLINE_TICKS,
            .wcet_budget_ticks = MOTION_WCET_BUDGET_TICKS,
            .initial_sequence = 0U,
        };
        const task_scheduler_task_config_t motion_task = {
            .run = motor_motion_task,
            .context = inst,
            .trigger = TASK_SCHEDULER_EVENT,
            .execution_context = TASK_SCHEDULER_CONTEXT_FOREGROUND,
            .priority = TASK_SCHEDULER_PRIORITY_CONTROL,
            .input_rate_hz = SENSOR_CONTROLLER_MOTION_SAMPLE_RATE_HZ,
            .period_ticks = 0U,
            .response_deadline_ticks = MOTION_RESPONSE_DEADLINE_TICKS,
            .wcet_budget_ticks = MOTION_WCET_BUDGET_TICKS,
            .initial_sequence = inst->sensor.data.motion_sample_sequence,
        };
        const task_scheduler_task_config_t telemetry_task = {
            .run = motor_telemetry_task,
            .context = inst,
            .trigger = TASK_SCHEDULER_PERIODIC,
            .execution_context = TASK_SCHEDULER_CONTEXT_FOREGROUND,
            .priority = TASK_SCHEDULER_PRIORITY_BACKGROUND,
            .input_rate_hz = 0U,
            .period_ticks = TELEMETRY_SERVICE_PERIOD_TICKS,
            .response_deadline_ticks = 3U * TELEMETRY_SERVICE_PERIOD_TICKS,
            .wcet_budget_ticks = MOTION_WCET_BUDGET_TICKS,
            .initial_sequence = 0U,
        };

        if ((TASK_SCHEDULER_REGISTER(&inst->scheduler, &supervisor_task, DWT->CYCCNT) != TASK_SCHEDULER_OK) ||
            (TASK_SCHEDULER_REGISTER(&inst->scheduler, &motion_task, DWT->CYCCNT) != TASK_SCHEDULER_OK) ||
            (TASK_SCHEDULER_REGISTER(&inst->scheduler, &telemetry_task, DWT->CYCCNT) != TASK_SCHEDULER_OK))
        {
            Error_Handler(ERROR_CONTROLLER_INIT);
            return false;
        }
    }

    ADC_Acquisition_Start();
    Motor_PWM_Start();

    inst->scheduled_motion_sequence = inst->sensor.data.motion_sample_sequence;
    inst->startup_tick = HAL_GetTick();
    inst->initialized = true;

    return true;
}

/* Status-LED: blinkt im Zustand CTR_ERROR, sonst aus.
 * (Dauerlicht signalisiert Error_Handler-Endlosschleife.) */
static void motor_update_status_led(const motor_controller_application_t *inst)
{
    if (inst->state == CTR_ERROR)
    {
        if (((HAL_GetTick() / STATUS_LED_BLINK_HALF_PERIOD_MS) & 1U) != 0U)
        {
            LED_On();
        }
        else
        {
            LED_Off();
        }
    }
    else
    {
        LED_Off();
    }
}

void MOTOR_CONTROLLER_APPLICATION_UPDATE(motor_controller_application_t *inst)
{
    uint32_t loop_start;

    if ((inst == NULL) || !inst->initialized)
    {
        return;
    }

    motor_update_status_led(inst);

    loop_start = DWT->CYCCNT;
    SENSOR_CONTROLLER_UPDATE(&inst->sensor);

    if (inst->sensor.data.motion_sample_sequence != inst->scheduled_motion_sequence)
    {
        inst->scheduled_motion_sequence = inst->sensor.data.motion_sample_sequence;
        (void)TASK_SCHEDULER_NOTIFY_EVENT_ISR(&inst->scheduler, MOTOR_TASK_MOTION,
                                             inst->scheduled_motion_sequence,
                                             inst->sensor.data.adc_sample_timestamp);
    }
    (void)TASK_SCHEDULER_RUN_ONE(&inst->scheduler, DWT->CYCCNT);

    if ((inst->scheduler.tasks[MOTOR_TASK_SUPERVISOR].missed_deadlines != 0U) ||
        (inst->scheduler.tasks[MOTOR_TASK_SUPERVISOR].wcet_overruns != 0U) ||
        (inst->scheduler.tasks[MOTOR_TASK_MOTION].missed_deadlines != 0U) ||
        (inst->scheduler.tasks[MOTOR_TASK_MOTION].wcet_overruns != 0U))
    {
        motor_controller_disable(inst);
        inst->state = CTR_ERROR;
    }

    if (TASK_SCHEDULER_HAS_READY(&inst->scheduler, DWT->CYCCNT,
                                 TASK_SCHEDULER_PRIORITY_CONTROL))
    {
        motor_record_loop_time(inst, loop_start);
        return;
    }

    if ((unsigned int)inst->state >= (sizeof(state_maschine_update_func) / sizeof(state_maschine_update_func[0])))
    {
        motor_controller_disable(inst);
        inst->state = CTR_ERROR;
        motor_record_loop_time(inst, loop_start);
        return;
    }

    state_maschine_update_func[(unsigned int)inst->state](inst);
    SENSOR_CONTROLLER_UPDATE_SLOW(&inst->sensor);
    motor_record_loop_time(inst, loop_start);
}


