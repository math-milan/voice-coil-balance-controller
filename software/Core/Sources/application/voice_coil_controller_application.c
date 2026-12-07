#include "application/voice_coil_controller_application.h"

#include <stddef.h>

#include "common/error_handler.h"
#include "hardware/adc_acquisition.h"
#include "hardware/led.h"
#include "hardware/pwm.h"
#include "comm/comm.h"
#include "controllers/comm_config_service.h"

#define MOTION_INITIAL_POSITION_SETPOINT_MDEG 46000
#define SENSOR_STARTUP_TIMEOUT_MS 3000U
#define SCHEDULER_CLOCK_HZ 72000000U
#define MOTION_RESPONSE_DEADLINE_TICKS (SCHEDULER_CLOCK_HZ / SENSOR_CONTROLLER_MOTION_SAMPLE_RATE_HZ)
#define MOTION_WCET_BUDGET_TICKS (SCHEDULER_CLOCK_HZ / 2000U)
#define TELEMETRY_SERVICE_PERIOD_TICKS (SCHEDULER_CLOCK_HZ / 1000U)
#define FOREGROUND_LOOP_BUDGET_TICKS (SCHEDULER_CLOCK_HZ / 500U)
#define STATUS_LED_BLINK_HALF_PERIOD_MS 250U

/*
 * Startmodus (CTR_LIFTOFF): Die Wippe liegt am unteren Anschlag und haftet.
 * Der Strom wird gesteuert gerampt, bis sie sich bewegt; dann uebernimmt der
 * Motion-Controller stetig mit genau diesem Strom (Integrator vorbelegt) und
 * der Haltestrom-Kennlinie. Ohne diesen Schritt lud sich der Integrator am
 * Anschlag auf und die Wippe schoss nach dem Losreissen nach oben.
 */
#define LIFTOFF_START_CURRENT_MA           0
#define LIFTOFF_RAMP_CENTI_MA_PER_SAMPLE   20      /* 0.2 mA je 10 ms = 20 mA/s */
#define LIFTOFF_MAX_CURRENT_MA             150     /* kein Abheben bis hier -> Fehler */
#define LIFTOFF_DETECT_ANGLE_MDEG          150     /* Rohwinkel ueber Ruhewinkel */
#define LIFTOFF_DETECT_VELOCITY_MDPS       1000    /* oder Bewegung nach oben */

enum
{
    MOTOR_TASK_SUPERVISOR = 0U,
    MOTOR_TASK_MOTION,
    MOTOR_TASK_TELEMETRY
};

static void motor_controller_update_uninitiated(voice_coil_controller_application_t *inst);
static void motor_controller_update_initiated(voice_coil_controller_application_t *inst);
static void motor_controller_update_ready(voice_coil_controller_application_t *inst);
static void motor_controller_update_liftoff(voice_coil_controller_application_t *inst);
static void motor_controller_update_run(voice_coil_controller_application_t *inst);
static void motor_controller_update_error(voice_coil_controller_application_t *inst);
static void motor_controller_disable(voice_coil_controller_application_t *inst);
static bool motor_controller_sensors_ready(const sensor_data_t *sensors);
/* Stillstand fuer die Strom-Nullpunktmessung: Eine bewegte Tauchspule
 * induziert Strom und verfaelscht den Offset. Das Band toleriert das
 * Rauschen des Winkelgebers (Sin/Cos ca. +-1 deg/s); erst wenn die Wippe
 * STARTUP_STANDSTILL_HOLD_MS ununterbrochen im Band liegt, wird gemessen. */
#define STARTUP_STANDSTILL_MAX_VELOCITY_MDPS  2000
#define STARTUP_STANDSTILL_HOLD_MS            300U

static bool motor_controller_at_standstill(const sensor_data_t *sensors)
{
    return (sensors->angle_velocity_mdps > -STARTUP_STANDSTILL_MAX_VELOCITY_MDPS) &&
           (sensors->angle_velocity_mdps <  STARTUP_STANDSTILL_MAX_VELOCITY_MDPS);
}

static uint32_t scheduler_clock(void *context);
static void motor_supervisor_task(void *context, uint32_t sequence, uint32_t missed);
static void motor_motion_task(void *context, uint32_t sequence, uint32_t missed);
static void motor_telemetry_task(void *context, uint32_t sequence, uint32_t missed);
static void motor_record_loop_time(voice_coil_controller_application_t *inst,
                                   uint32_t loop_start);

typedef void (*state_maschine_update_t)(voice_coil_controller_application_t *);

static state_maschine_update_t state_maschine_update_func[6] = {
    &motor_controller_update_uninitiated,
    &motor_controller_update_initiated,
    &motor_controller_update_ready,
    &motor_controller_update_liftoff,
    &motor_controller_update_run,
    &motor_controller_update_error
};

static void motor_controller_disable(voice_coil_controller_application_t *inst)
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
    voice_coil_controller_application_t *inst = (voice_coil_controller_application_t *)context;
    const sensor_data_t sensors = SENSOR_CONTROLLER_GET_DATA(&inst->sensor);
    const uint32_t sample_age = DWT->CYCCNT - sensors.adc_sample_timestamp;

    (void)sequence;
    if (SUPERVISOR_CONTROLLER_UPDATE(&inst->supervisor, ((missed == 0U) && (sample_age < (2U * MOTION_RESPONSE_DEADLINE_TICKS))) ? &sensors : NULL))
    {
        motor_controller_disable(inst);
        /* Waehrend der Initialisierung (Sensoren liefern noch keine gueltigen
         * Werte, z.B. erste TMP102-Messung) bleibt der Trip nur gelatcht; der
         * Antrieb ist aus. SUPERVISOR_CONTROLLER_RESET beim Uebergang nach
         * CTR_READY loescht ihn erst, wenn keine Ereignisse mehr aktiv sind. */
        if (inst->state != CTR_INITIATED)
        {
            inst->state = CTR_ERROR;
        }
    }
}

static void motor_motion_task(void *context, uint32_t sequence, uint32_t missed)
{
    voice_coil_controller_application_t *inst = (voice_coil_controller_application_t *)context;
    const sensor_data_t sensors = SENSOR_CONTROLLER_GET_DATA(&inst->sensor);

    if (missed != 0U)
    {
        motor_controller_disable(inst);
        inst->state = CTR_ERROR;
        return;
    }
    if (((inst->state != CTR_RUN) && (inst->state != CTR_LIFTOFF)) ||
        (sensors.motion_sample_sequence != sequence) ||
        !motor_controller_sensors_ready(&sensors))
    {
        return;
    }

    if (inst->state == CTR_LIFTOFF)
    {
        const int32_t raw_angle = SENSOR_CONTROLLER_GET_RAW_ANGLE_MDEG(&inst->sensor);
        const int32_t current_mA = inst->liftoff_current_centi_mA / 100;

        if (SUPERVISOR_CONTROLLER_IS_TRIPPED(&inst->supervisor))
        {
            motor_controller_disable(inst);
            inst->state = CTR_ERROR;
            return;
        }
        if (((raw_angle - inst->liftoff_rest_angle_mdeg) > LIFTOFF_DETECT_ANGLE_MDEG) ||
            (sensors.angle_velocity_mdps > LIFTOFF_DETECT_VELOCITY_MDPS))
        {
            /* Abgehoben: stetige Uebergabe an den Motion-Controller. */
            MOTION_CONTROLLER_START_FROM_CURRENT(&inst->motion, sensors.angle_mdeg, current_mA);
            inst->state = CTR_RUN;
            /* weiter unten im selben Takt regeln */
        }
        else
        {
            inst->liftoff_current_centi_mA += LIFTOFF_RAMP_CENTI_MA_PER_SAMPLE;
            if ((inst->liftoff_current_centi_mA / 100) > LIFTOFF_MAX_CURRENT_MA)
            {
                motor_controller_disable(inst);
                inst->state = CTR_ERROR;
                return;
            }
            /* Supervisor-Sollwert = Ruhewinkel: liegt er ausserhalb [MIN, MAX],
             * gilt das als gewollter Anlauf vom Anschlag (keine LIMIT_STALL-
             * Ueberwachung). Ueberstrom-, Spannungs- und Temperaturpruefung
             * bleiben aktiv; die Stromgrenze oben begrenzt das Andruecken. */
            SUPERVISOR_CONTROLLER_SET_POSITION_SETPOINT(&inst->supervisor, sensors.angle_mdeg);
            CURRENT_CONTROLLER_SET_CURRENT_INT_32(&inst->current, inst->liftoff_current_centi_mA / 100);
            CURRENT_CONTROLLER_ENABLE(&inst->current, true);
            return;
        }
    }

    if (SUPERVISOR_CONTROLLER_IS_TRIPPED(&inst->supervisor) ||
        !MOTION_CONTROLLER_UPDATE(&inst->motion, &sensors))
    {
        motor_controller_disable(inst);
        inst->state = CTR_ERROR;
        return;
    }

    SUPERVISOR_CONTROLLER_SET_POSITION_SETPOINT(&inst->supervisor,
                                                inst->motion.position_setpoint_mdeg);
    CURRENT_CONTROLLER_SET_CURRENT_INT_32(&inst->current, inst->motion.current_setpoint_mA);
    CURRENT_CONTROLLER_ENABLE(&inst->current, true);
}

static void motor_telemetry_task(void *context, uint32_t sequence, uint32_t missed)
{
    voice_coil_controller_application_t *inst = (voice_coil_controller_application_t *)context;

    (void)sequence;
    (void)missed;
    COMM_TELEMETRY_UPDATE(&inst->sensor.data, &inst->motion, &inst->current,
                          &inst->supervisor);
    COMM_CONFIG_SERVICE_PROCESS(&inst->config);
}

static void motor_record_loop_time(voice_coil_controller_application_t *inst, uint32_t loop_start)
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

static void motor_controller_update_uninitiated(voice_coil_controller_application_t *inst)
{
    // motor_controller_disable(inst);
    // inst->state = CTR_INITIATED;
}

static void motor_controller_update_initiated(voice_coil_controller_application_t *inst)
{
    const sensor_data_t sensors = SENSOR_CONTROLLER_GET_DATA(&inst->sensor);

    /* Motorfreigabe nur mit gueltiger oder explizit akzeptierter Konfiguration
     * (EEPROM-Fehler werden nicht verborgen). */
    if (!CONFIG_MANAGER_MOTOR_RELEASE_ALLOWED(&inst->config))
    {
        motor_controller_disable(inst);
        inst->state = CTR_ERROR;
        return;
    }

    {
        const uint32_t now = HAL_GetTick();
        const bool still = motor_controller_sensors_ready(&sensors) &&
                           motor_controller_at_standstill(&sensors);

        if (!still)
        {
            /* Bewegung: Ruhephase neu beginnen, laufende Messung verwerfen. */
            inst->standstill = false;
            inst->zero_calibration_started = false;
        }
        else if (!inst->standstill)
        {
            inst->standstill = true;
            inst->standstill_since_tick = now;
        }
        else if (!inst->zero_calibration_started &&
                 ((now - inst->standstill_since_tick) >= STARTUP_STANDSTILL_HOLD_MS))
        {
            CURRENT_CONTROLLER_CALIBRATE_ZERO(&inst->current);
            inst->zero_calibration_started = true;
        }
        else if (inst->zero_calibration_started &&
                 CURRENT_CONTROLLER_IS_ZERO_CALIBRATION_COMPLETE(&inst->current) &&
                 SUPERVISOR_CONTROLLER_RESET(&inst->supervisor, &inst->sensor.data))
        {
            /* Gesamte Messung lag im Ruheband (sonst waere sie verworfen). */
            inst->state = CTR_READY;
            return;
        }
    }

    if ((HAL_GetTick() - inst->startup_tick) >= SENSOR_STARTUP_TIMEOUT_MS)
    {
        motor_controller_disable(inst);
        inst->state = CTR_ERROR;
        Error_Handler(ERROR_INIT_TIME_OUT);
    }
}

static void motor_controller_update_ready(voice_coil_controller_application_t *inst)
{
    /* Startmodus vorbereiten; die Stromrampe laeuft im Motion-Takt. */
    inst->liftoff_rest_angle_mdeg = SENSOR_CONTROLLER_GET_RAW_ANGLE_MDEG(&inst->sensor);
    inst->liftoff_current_centi_mA = LIFTOFF_START_CURRENT_MA * 100;
    inst->state = CTR_LIFTOFF;
}

static void motor_controller_update_liftoff(voice_coil_controller_application_t *inst)
{
    const sensor_data_t sensors = SENSOR_CONTROLLER_GET_DATA(&inst->sensor);

    if (SUPERVISOR_CONTROLLER_IS_TRIPPED(&inst->supervisor) || !motor_controller_sensors_ready(&sensors))
    {
        motor_controller_disable(inst);
        inst->state = CTR_ERROR;
    }
}

static void motor_controller_update_run(voice_coil_controller_application_t *inst)
{
    const sensor_data_t sensors = SENSOR_CONTROLLER_GET_DATA(&inst->sensor);

    if (SUPERVISOR_CONTROLLER_IS_TRIPPED(&inst->supervisor) || !motor_controller_sensors_ready(&sensors))
    {
        motor_controller_disable(inst);
        inst->state = CTR_ERROR;
    }
}

static void motor_controller_update_error(voice_coil_controller_application_t *inst)
{
    motor_controller_disable(inst);
}

bool VOICE_COIL_CONTROLLER_APPLICATION_INIT(voice_coil_controller_application_t *inst, I2C_HandleTypeDef *hi2c)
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

    /* Laufzeitparameter laden, bevor andere I2C-Nutzer (TMP102) starten.
     * Ein Ladefehler bricht die Initialisierung nicht ab: Defaults bleiben
     * aktiv, die Motorfreigabe wird im Zustand CTR_INITIATED gesperrt. */
    if (CONFIG_MANAGER_INIT(&inst->config, hi2c) != CONFIG_OK)
    {
        return false;
    }
    (void)CONFIG_MANAGER_LOAD(&inst->config);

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

    {
        const calibration_id_t angle_cal =
            (inst->sensor.motor.angle.type == ANGLE_SENSOR_SINCOS) ? CAL_TYPE_SINCOS
                                                                   : CAL_TYPE_ANGLE;
        (void)CONFIG_MANAGER_BIND_CALIBRATION(&inst->config, angle_cal, &inst->sensor.motor.angle.cal[0]);
        (void)CONFIG_MANAGER_BIND_CALIBRATION(&inst->config, angle_cal, &inst->sensor.motor.angle.cal[1]);
        (void)CONFIG_MANAGER_BIND_CALIBRATION(&inst->config, CAL_TYPE_PT1000, &inst->sensor.pt1000.cal);
        (void)CONFIG_MANAGER_BIND_CALIBRATION(&inst->config, CAL_TYPE_VBUS, &inst->sensor.vbus.cal);
        (void)CONFIG_MANAGER_BIND_CALIBRATION(&inst->config, CAL_TYPE_CURRENT, &inst->current.cal);
        CONFIG_MANAGER_BIND_CONTROLLERS(&inst->config, &inst->current.pi,
                                        &inst->motion.position_pi, &inst->motion.speed_pi);
        CONFIG_MANAGER_BIND_SUPERVISOR(&inst->config, &inst->supervisor);

        /* Antrieb ist noch aus; Fehler fuehren zu Defaults + gesperrter Freigabe. */
        (void)CONFIG_MANAGER_APPLY(&inst->config);
    }

    if (!COMM_INIT())
    {
        Error_Handler(ERROR_UART_INIT);
        return false;
    }

    CURRENT_CONTROLLER_SET_CURRENT_INT_32(&inst->current, 0);
    /* Strom-Nullpunkt wird erst im Zustand CTR_INITIATED bei Stillstand
     * gemessen (motor_controller_update_initiated). */
    inst->standstill = false;
    inst->standstill_since_tick = 0U;
    inst->zero_calibration_started = false;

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
static void motor_update_status_led(const voice_coil_controller_application_t *inst)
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

void VOICE_COIL_CONTROLLER_APPLICATION_UPDATE(voice_coil_controller_application_t *inst)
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


