/*
 * VORLAGE DC-Motor-Controller.
 * Abgeleitet aus voice_coil_controller_application.c. Struktur (Zustandsautomat,
 * Task-Scheduler, Supervisor, Stromregler-Kaskade) ist uebernommen; alle
 * tauchspulenspezifischen Teile (Wippen-Positionsregler, Winkelsensor) sind
 * entfernt und durch TODO-Platzhalter ersetzt.
 */
#include "application/dc_motor_controller_application.h"

#include <stddef.h>

#include "common/error_handler.h"
#include "hardware/adc_acquisition.h"
#include "hardware/motion_irq.h"
#include "controllers/motion_timing_config.h"
#include "hardware/led.h"
#include "hardware/pwm.h"
#include "comm/comm.h"
#include "controllers/comm_config_service.h"

#define DC_INITIAL_SPEED_SETPOINT 0 /* TODO: Einheit/Startwert */
#define SENSOR_STARTUP_TIMEOUT_MS 1000U
#define SCHEDULER_CLOCK_HZ MOTION_CPU_CLOCK_HZ
/* Die Vorlage regelt (noch) im Vordergrund auf dem Monitorpfad (100 Hz);
 * der 1-kHz-Regelpfad laeuft im Motion-Interrupt nur mit (Blockbildung). */
#define DC_CONTROL_PERIOD_TICKS MONITOR_PERIOD_TICKS
#define DC_WCET_BUDGET_TICKS (SCHEDULER_CLOCK_HZ / 2000U)
#define TELEMETRY_SERVICE_PERIOD_TICKS (SCHEDULER_CLOCK_HZ / 1000U)
#define FOREGROUND_LOOP_BUDGET_TICKS (SCHEDULER_CLOCK_HZ / 500U)
#define STATUS_LED_BLINK_HALF_PERIOD_MS 250U

enum
{
    DC_TASK_SUPERVISOR = 0U,
    DC_TASK_MOTION,
    DC_TASK_TELEMETRY
};

static void dc_motor_update_uninitiated(dc_motor_controller_application_t *inst);
static void dc_motor_update_initiated(dc_motor_controller_application_t *inst);
static void dc_motor_update_ready(dc_motor_controller_application_t *inst);
static void dc_motor_update_run(dc_motor_controller_application_t *inst);
static void dc_motor_update_error(dc_motor_controller_application_t *inst);
static void dc_motor_disable(dc_motor_controller_application_t *inst);
static bool dc_motor_sensors_ready(const sensor_data_t *sensors);
static uint32_t scheduler_clock(void *context);
static void dc_supervisor_task(void *context, uint32_t sequence, uint32_t missed);
static void dc_motion_task(void *context, uint32_t sequence, uint32_t missed);
static void dc_telemetry_task(void *context, uint32_t sequence, uint32_t missed);
static void dc_record_loop_time(dc_motor_controller_application_t *inst,
                                   uint32_t loop_start);

typedef void (*state_maschine_update_t)(dc_motor_controller_application_t *);

static state_maschine_update_t state_maschine_update_func[5] = {
    &dc_motor_update_uninitiated,
    &dc_motor_update_initiated,
    &dc_motor_update_ready,
    &dc_motor_update_run,
    &dc_motor_update_error
};

static void dc_motor_disable(dc_motor_controller_application_t *inst)
{
    CURRENT_CONTROLLER_SET_CURRENT_INT_32(&inst->current, 0);
    CURRENT_CONTROLLER_ENABLE(&inst->current, false);
    Set_HalfBridge1_Duty(0U);
    Set_HalfBridge2_Duty(0U);
}

static bool dc_motor_sensors_ready(const sensor_data_t *sensors)
{
    /* DC-Motor: Winkelsensor der Wippe nicht noetig. TODO: pruefen */
    return sensors->encoder1_valid && sensors->current_valid && sensors->vbus_valid &&
           sensors->mosfet_temperature_valid;
}

static uint32_t scheduler_clock(void *context)
{
    (void)context;
    return DWT->CYCCNT;
}

static void dc_supervisor_task(void *context, uint32_t sequence, uint32_t missed)
{
    dc_motor_controller_application_t *inst = (dc_motor_controller_application_t *)context;
    const sensor_data_t sensors = SENSOR_CONTROLLER_GET_DATA(&inst->sensor);
    const uint32_t sample_age = DWT->CYCCNT - sensors.monitor_sample_timestamp;

    (void)sequence;
    SUPERVISOR_CONTROLLER_SET_MOTION_STALLED(&inst->supervisor,
                                             (DWT->CYCCNT - sensors.adc_sample_timestamp) > MOTION_STALL_TIMEOUT_TICKS);
    if (SUPERVISOR_CONTROLLER_UPDATE(&inst->supervisor, ((missed == 0U) && (sample_age < (2U * DC_CONTROL_PERIOD_TICKS))) ? &sensors : NULL))
    {
        dc_motor_disable(inst);
        inst->state = DC_CTR_ERROR;
    }
}

static void dc_motion_task(void *context, uint32_t sequence, uint32_t missed)
{
    dc_motor_controller_application_t *inst = (dc_motor_controller_application_t *)context;
    const sensor_data_t sensors = SENSOR_CONTROLLER_GET_DATA(&inst->sensor);

    if (missed != 0U)
    {
        dc_motor_disable(inst);
        inst->state = DC_CTR_ERROR;
        return;
    }
    if ((inst->state != DC_CTR_RUN) ||
        (sensors.monitor_sample_sequence != sequence) ||
        !dc_motor_sensors_ready(&sensors))
    {
        return;
    }

    if (SUPERVISOR_CONTROLLER_IS_TRIPPED(&inst->supervisor) ||
        false /* TODO: Drehzahlregler-Update, true bei Fehler */)
    {
        dc_motor_disable(inst);
        inst->state = DC_CTR_ERROR;
        return;
    }

    /* TODO: Drehzahlregler: speed_setpoint + Encoder-Geschwindigkeit -> Stromsollwert.
     * Platzhalter: Stromsollwert bleibt 0 mA. */
    inst->current_setpoint_mA = 0;
    CURRENT_CONTROLLER_SET_CURRENT_INT_32(&inst->current, inst->current_setpoint_mA);
    CURRENT_CONTROLLER_ENABLE(&inst->current, true);
}

/* Motion-Interrupt: nur Blockbildung des Regelpfads und des Monitorpfads. */
static void dc_motion_irq(void *context)
{
    dc_motor_controller_application_t *inst = (dc_motor_controller_application_t *)context;

    (void)SENSOR_CONTROLLER_MOTION_UPDATE(&inst->sensor);
}

static void dc_telemetry_task(void *context, uint32_t sequence, uint32_t missed)
{
    dc_motor_controller_application_t *inst = (dc_motor_controller_application_t *)context;

    (void)sequence;
    (void)missed;
    /* Ohne Positions-/Drehzahlkaskade: motion == NULL, die Spalten sind 0.
     * TODO: DC-spezifische Telemetriespalten (Drehzahlregler). */
    COMM_TELEMETRY_UPDATE(&inst->sensor.data, NULL, &inst->current, &inst->supervisor,
                          inst->scheduler.tasks[DC_TASK_MOTION].max_execution_ticks);
    COMM_CONFIG_SERVICE_PROCESS(NULL);   /* TODO: Config-Manager anbinden */
}

static void dc_record_loop_time(dc_motor_controller_application_t *inst, uint32_t loop_start)
{
    const uint32_t elapsed = DWT->CYCCNT - loop_start;

    if (elapsed > inst->foreground_loop_max_ticks)
    {
        inst->foreground_loop_max_ticks = elapsed;
    }
    if (elapsed > FOREGROUND_LOOP_BUDGET_TICKS)
    {
        /* Nur Warnung (wie voice_coil_controller_application.c). */
        inst->foreground_loop_overruns++;
    }
}

static void dc_motor_update_uninitiated(dc_motor_controller_application_t *inst)
{
    // dc_motor_disable(inst);
    // inst->state = DC_CTR_INITIATED;
}

static void dc_motor_update_initiated(dc_motor_controller_application_t *inst)
{
    const sensor_data_t sensors = SENSOR_CONTROLLER_GET_DATA(&inst->sensor);

    if (CURRENT_CONTROLLER_IS_ZERO_CALIBRATION_COMPLETE(&inst->current) && dc_motor_sensors_ready(&sensors))  /* TODO: Stillstand ueber Encoder pruefen */
    {
        SUPERVISOR_CONTROLLER_RESET(&inst->supervisor, &inst->sensor.data);

        inst->state = DC_CTR_READY;
        return;
    }

    if ((HAL_GetTick() - inst->startup_tick) >= SENSOR_STARTUP_TIMEOUT_MS)
    {
        dc_motor_disable(inst);
        inst->state = DC_CTR_ERROR;
        Error_Handler(ERROR_INIT_TIME_OUT);
    }
}

static void dc_motor_update_ready(dc_motor_controller_application_t *inst)
{
    inst->state = DC_CTR_RUN;
}

static void dc_motor_update_run(dc_motor_controller_application_t *inst)
{
    const sensor_data_t sensors = SENSOR_CONTROLLER_GET_DATA(&inst->sensor);

    if (SUPERVISOR_CONTROLLER_IS_TRIPPED(&inst->supervisor) || !dc_motor_sensors_ready(&sensors))
    {
        dc_motor_disable(inst);
        inst->state = DC_CTR_ERROR;
    }
}

static void dc_motor_update_error(dc_motor_controller_application_t *inst)
{
    dc_motor_disable(inst);
}

bool DC_MOTOR_CONTROLLER_APPLICATION_INIT(dc_motor_controller_application_t *inst, I2C_HandleTypeDef *hi2c)
{
    if ((inst == NULL) || (hi2c == NULL) ||
        (hi2c->Instance != I2C1) || (hi2c->State != HAL_I2C_STATE_READY))
    {
        return false;
    }

    inst->state = DC_CTR_INITIATED;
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

    /* TODO: Drehzahlregler initialisieren. */
    inst->speed_setpoint = DC_INITIAL_SPEED_SETPOINT;
    inst->current_setpoint_mA = 0;

    if (!COMM_INIT())
    {
        Error_Handler(ERROR_UART_INIT);
        return false;
    }

    CURRENT_CONTROLLER_SET_CURRENT_INT_32(&inst->current, 0);
    CURRENT_CONTROLLER_CALIBRATE_ZERO(&inst->current);

    {
        const task_scheduler_task_config_t supervisor_task = {
            .run = dc_supervisor_task,
            .context = inst,
            .trigger = TASK_SCHEDULER_PERIODIC,
            .execution_context = TASK_SCHEDULER_CONTEXT_FOREGROUND,
            .priority = TASK_SCHEDULER_PRIORITY_CRITICAL,
            .input_rate_hz = 0U,
            .period_ticks = DC_CONTROL_PERIOD_TICKS,
            .response_deadline_ticks = DC_CONTROL_PERIOD_TICKS,
            .wcet_budget_ticks = DC_WCET_BUDGET_TICKS,
            .initial_sequence = 0U,
        };
        const task_scheduler_task_config_t motion_task = {
            .run = dc_motion_task,
            .context = inst,
            .trigger = TASK_SCHEDULER_EVENT,
            .execution_context = TASK_SCHEDULER_CONTEXT_FOREGROUND,
            .priority = TASK_SCHEDULER_PRIORITY_CONTROL,
            .input_rate_hz = SENSOR_CONTROLLER_MONITOR_SAMPLE_RATE_HZ,
            .period_ticks = 0U,
            .response_deadline_ticks = DC_CONTROL_PERIOD_TICKS,
            .wcet_budget_ticks = DC_WCET_BUDGET_TICKS,
            .initial_sequence = inst->sensor.data.monitor_sample_sequence,
        };
        const task_scheduler_task_config_t telemetry_task = {
            .run = dc_telemetry_task,
            .context = inst,
            .trigger = TASK_SCHEDULER_PERIODIC,
            .execution_context = TASK_SCHEDULER_CONTEXT_FOREGROUND,
            .priority = TASK_SCHEDULER_PRIORITY_BACKGROUND,
            .input_rate_hz = 0U,
            .period_ticks = TELEMETRY_SERVICE_PERIOD_TICKS,
            .response_deadline_ticks = 3U * TELEMETRY_SERVICE_PERIOD_TICKS,
            .wcet_budget_ticks = DC_WCET_BUDGET_TICKS,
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

    MOTION_IRQ_INIT(dc_motion_irq, inst);
    ADC_Acquisition_Start();
    Motor_PWM_Start();

    inst->scheduled_motion_sequence = inst->sensor.data.monitor_sample_sequence;
    inst->startup_tick = HAL_GetTick();
    inst->initialized = true;

    return true;
}

/* Status-LED: blinkt im Zustand DC_CTR_ERROR, sonst aus.
 * (Dauerlicht signalisiert Error_Handler-Endlosschleife.) */
static void dc_update_status_led(const dc_motor_controller_application_t *inst)
{
    if (inst->state == DC_CTR_ERROR)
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

void DC_MOTOR_CONTROLLER_APPLICATION_UPDATE(dc_motor_controller_application_t *inst)
{
    uint32_t loop_start;

    if ((inst == NULL) || !inst->initialized)
    {
        return;
    }

    dc_update_status_led(inst);

    loop_start = DWT->CYCCNT;
    SENSOR_CONTROLLER_UPDATE(&inst->sensor);

    if (inst->sensor.data.monitor_sample_sequence != inst->scheduled_motion_sequence)
    {
        inst->scheduled_motion_sequence = inst->sensor.data.monitor_sample_sequence;
        (void)TASK_SCHEDULER_NOTIFY_EVENT_ISR(&inst->scheduler, DC_TASK_MOTION,
                                             inst->scheduled_motion_sequence,
                                             inst->sensor.data.monitor_sample_timestamp);
    }
    (void)TASK_SCHEDULER_RUN_ONE(&inst->scheduler, DWT->CYCCNT);

    if ((inst->scheduler.tasks[DC_TASK_SUPERVISOR].missed_deadlines != 0U) ||
        (inst->scheduler.tasks[DC_TASK_SUPERVISOR].wcet_overruns != 0U) ||
        (inst->scheduler.tasks[DC_TASK_MOTION].missed_deadlines != 0U) ||
        (inst->scheduler.tasks[DC_TASK_MOTION].wcet_overruns != 0U))
    {
        dc_motor_disable(inst);
        inst->state = DC_CTR_ERROR;
    }

    if (TASK_SCHEDULER_HAS_READY(&inst->scheduler, DWT->CYCCNT,
                                 TASK_SCHEDULER_PRIORITY_CONTROL))
    {
        dc_record_loop_time(inst, loop_start);
        return;
    }

    if ((unsigned int)inst->state >= (sizeof(state_maschine_update_func) / sizeof(state_maschine_update_func[0])))
    {
        dc_motor_disable(inst);
        inst->state = DC_CTR_ERROR;
        dc_record_loop_time(inst, loop_start);
        return;
    }

    state_maschine_update_func[(unsigned int)inst->state](inst);
    SENSOR_CONTROLLER_UPDATE_SLOW(&inst->sensor);
    dc_record_loop_time(inst, loop_start);
}



void DC_MOTOR_CONTROLLER_APPLICATION_SET_SPEED(dc_motor_controller_application_t *inst,
                                               int32_t speed_setpoint)
{
    if (inst == NULL)
    {
        return;
    }
    /* TODO: Begrenzung / Rampe */
    inst->speed_setpoint = speed_setpoint;
}
