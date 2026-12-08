#include "application/voice_coil_controller_application.h"

#include <stddef.h>

#include "common/error_handler.h"
#include "hardware/adc_acquisition.h"
#include "hardware/motion_irq.h"
#include "hardware/led.h"
#include "hardware/pwm.h"
#include "comm/comm.h"
#include "controllers/comm_config_service.h"
#include "controllers/motion_timing_config.h"

#define SENSOR_STARTUP_TIMEOUT_MS 3000U
#define SCHEDULER_CLOCK_HZ MOTION_CPU_CLOCK_HZ
/* Supervisor bleibt periodisch im Monitortakt (100 Hz), damit die
 * Bestaetigungszaehler (SUPERVISOR_*_CONFIRM_SAMPLES) ihre Bedeutung behalten. */
#define SUPERVISOR_PERIOD_TICKS MONITOR_PERIOD_TICKS
#define SUPERVISOR_WCET_BUDGET_TICKS (SCHEDULER_CLOCK_HZ / 2000U)
#define TELEMETRY_SERVICE_PERIOD_TICKS (SCHEDULER_CLOCK_HZ / 1000U)
#define TELEMETRY_WCET_BUDGET_TICKS (SCHEDULER_CLOCK_HZ / 2000U)
/* Vordergrund-Schleife: regelt nicht mehr (Motion im Interrupt). Ein
 * Ueberschreiten wird nur gezaehlt (foreground_loop_overruns), nicht
 * abgeschaltet (docs/arbeitspaket-bandbreite-5x-code.md C2/C6). */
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
#define LIFTOFF_RAMP_MA_PER_S              20      /* Stromrampe, unabhaengig vom Takt */
#define LIFTOFF_RAMP_CENTI_MA_PER_SAMPLE   ((LIFTOFF_RAMP_MA_PER_S * 100) / (int32_t)MOTION_FS_HZ)
#define LIFTOFF_MAX_CURRENT_MA             150     /* kein Abheben bis hier -> Fehler */
#define LIFTOFF_DETECT_ANGLE_MDEG          150     /* Rohwinkel ueber Ruhewinkel */
#define LIFTOFF_DETECT_VELOCITY_MDPS       1000    /* oder Bewegung nach oben (Monitorpfad) */

#if ((LIFTOFF_RAMP_MA_PER_S * 100) % MOTION_FS_HZ) != 0
#error "LIFTOFF_RAMP_MA_PER_S * 100 must be a multiple of MOTION_FS_HZ (0.01 mA steps)"
#endif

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
static void motor_motion_irq(void *context);
static void motor_enter_error(voice_coil_controller_application_t *inst);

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

/* Fehler: zuerst den Zustand setzen, dann abschalten. Der Motion-Interrupt
 * kann den Vordergrund jederzeit unterbrechen und gibt den Strom nur in
 * LIFTOFF/RUN frei. */
static void motor_enter_error(voice_coil_controller_application_t *inst)
{
    inst->state = CTR_ERROR;
    __asm__ volatile ("" ::: "memory");
    motor_controller_disable(inst);
}

static bool motor_controller_sensors_ready(const sensor_data_t *sensors)
{
    return sensors->angle_valid && sensors->angle_raw_valid && sensors->encoder1_valid &&
           sensors->current_valid && sensors->vbus_valid && sensors->mosfet_temperature_valid;
}

static uint32_t scheduler_clock(void *context)
{
    (void)context;
    return DWT->CYCCNT;
}

static void motor_supervisor_task(void *context, uint32_t sequence, uint32_t missed)
{
    voice_coil_controller_application_t *inst = (voice_coil_controller_application_t *)context;
    /* Erst den Schnappschuss, dann die Uhr lesen: ein Motion-Interrupt
     * dazwischen macht die Zeitstempel nur juenger, nie "zukuenftig". */
    const sensor_data_t sensors = SENSOR_CONTROLLER_GET_DATA(&inst->sensor);
    const uint32_t now = DWT->CYCCNT;
    const uint32_t monitor_age = now - sensors.monitor_sample_timestamp;
    const uint32_t motion_age = now - sensors.adc_sample_timestamp;
    const bool motion_stalled = motion_age > MOTION_STALL_TIMEOUT_TICKS;

    (void)sequence;
    if (motion_stalled)
    {
        inst->motion_stall_count++;
    }
    SUPERVISOR_CONTROLLER_SET_MOTION_STALLED(&inst->supervisor, motion_stalled);
    if (SUPERVISOR_CONTROLLER_UPDATE(&inst->supervisor,
                                     ((missed == 0U) && (monitor_age < (2U * MONITOR_PERIOD_TICKS))) ? &sensors : NULL))
    {
        /* Waehrend der Initialisierung (Sensoren liefern noch keine gueltigen
         * Werte, z.B. erste TMP102-Messung) bleibt der Trip nur gelatcht; der
         * Antrieb ist aus. SUPERVISOR_CONTROLLER_RESET beim Uebergang nach
         * CTR_READY loescht ihn erst, wenn keine Ereignisse mehr aktiv sind. */
        if (inst->state != CTR_INITIATED)
        {
            inst->state = CTR_ERROR;
        }
        motor_controller_disable(inst);
    }
}

/* Motion-Takt (MOTION_FS_HZ) im Motion-Interrupt: Startmodus und Regelung.
 * Setzt den Zustand nur LIFTOFF -> RUN oder -> ERROR. */
static void motor_motion_task(void *context, uint32_t sequence, uint32_t missed)
{
    voice_coil_controller_application_t *inst = (voice_coil_controller_application_t *)context;
    const sensor_data_t *sensors = &inst->sensor.data;
    const voice_coil_controller_state_t state = inst->state;

    (void)sequence;
    if ((state != CTR_RUN) && (state != CTR_LIFTOFF))
    {
        return;
    }
    if ((missed != 0U) || !motor_controller_sensors_ready(sensors) ||
        SUPERVISOR_CONTROLLER_IS_TRIPPED(&inst->supervisor))
    {
        motor_enter_error(inst);
        return;
    }

    if (state == CTR_LIFTOFF)
    {
        const int32_t raw_angle = sensors->angle_raw_mdeg;
        const int32_t current_mA = inst->liftoff_current_centi_mA / 100;

        if (((raw_angle - inst->liftoff_rest_angle_mdeg) > LIFTOFF_DETECT_ANGLE_MDEG) ||
            (sensors->angle_velocity_mdps > LIFTOFF_DETECT_VELOCITY_MDPS))
        {
            /* Abgehoben: stetige Uebergabe an den Motion-Controller. */
            MOTION_CONTROLLER_START_FROM_CURRENT(&inst->motion, raw_angle, current_mA);
            inst->state = CTR_RUN;
            /* weiter unten im selben Takt regeln */
        }
        else
        {
            inst->liftoff_current_centi_mA += LIFTOFF_RAMP_CENTI_MA_PER_SAMPLE;
            if ((inst->liftoff_current_centi_mA / 100) > LIFTOFF_MAX_CURRENT_MA)
            {
                motor_enter_error(inst);
                return;
            }
            /* Supervisor-Sollwert = Ruhewinkel: liegt er ausserhalb [MIN, MAX],
             * gilt das als gewollter Anlauf vom Anschlag (keine LIMIT_STALL-
             * Ueberwachung). Ueberstrom-, Spannungs- und Temperaturpruefung
             * bleiben aktiv; die Stromgrenze oben begrenzt das Andruecken. */
            SUPERVISOR_CONTROLLER_SET_POSITION_SETPOINT(&inst->supervisor, sensors->angle_mdeg);
            CURRENT_CONTROLLER_SET_CURRENT_INT_32(&inst->current, inst->liftoff_current_centi_mA / 100);
            CURRENT_CONTROLLER_ENABLE(&inst->current, true);
            return;
        }
    }

    if (!MOTION_CONTROLLER_UPDATE(&inst->motion, sensors))
    {
        motor_enter_error(inst);
        return;
    }

    SUPERVISOR_CONTROLLER_SET_POSITION_SETPOINT(&inst->supervisor,
                                                inst->motion.diag.position_setpoint_mdeg);
    CURRENT_CONTROLLER_SET_CURRENT_INT_32(&inst->current, inst->motion.current_setpoint_mA);
    CURRENT_CONTROLLER_ENABLE(&inst->current, true);
}

/* Motion-Interrupt (motion_irq.c, MOTION_IRQ_PRIORITY): von der ADC-ISR nach
 * jedem fertigen Block (ADC_SAMPLES_PER_MOTION Samples) angestossen. */
static void motor_motion_irq(void *context)
{
    voice_coil_controller_application_t *inst = (voice_coil_controller_application_t *)context;

    if (!SENSOR_CONTROLLER_MOTION_UPDATE(&inst->sensor))
    {
        return;
    }
    (void)TASK_SCHEDULER_NOTIFY_EVENT_ISR(&inst->scheduler, MOTOR_TASK_MOTION,
                                         inst->sensor.data.motion_sample_sequence,
                                         inst->sensor.data.adc_sample_timestamp);
    (void)TASK_SCHEDULER_DISPATCH_ISR(&inst->scheduler, MOTOR_TASK_MOTION, DWT->CYCCNT);
}

static void motor_telemetry_task(void *context, uint32_t sequence, uint32_t missed)
{
    voice_coil_controller_application_t *inst = (voice_coil_controller_application_t *)context;

    (void)sequence;
    (void)missed;
    COMM_TELEMETRY_UPDATE(&inst->sensor.data, &inst->motion, &inst->current,
                          &inst->supervisor,
                          inst->scheduler.tasks[MOTOR_TASK_MOTION].max_execution_ticks);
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
        /* Nur Warnung: die Regelung laeuft im Motion-Interrupt weiter. */
        inst->foreground_loop_overruns++;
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
        motor_enter_error(inst);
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
        motor_enter_error(inst);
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
        motor_enter_error(inst);
    }
}

static void motor_controller_update_run(voice_coil_controller_application_t *inst)
{
    const sensor_data_t sensors = SENSOR_CONTROLLER_GET_DATA(&inst->sensor);

    if (SUPERVISOR_CONTROLLER_IS_TRIPPED(&inst->supervisor) || !motor_controller_sensors_ready(&sensors))
    {
        motor_enter_error(inst);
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
    inst->motion_stall_count = 0U;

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
    /* Positionssollwert = Nullpunkt aus dem EEPROM (runtime_config_t.
     * zero_angle_mdeg); gesetzt von CONFIG_MANAGER_APPLY ueber die Bindung
     * CONFIG_MANAGER_BIND_ZERO_SETPOINT unten. */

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
                                        &inst->motion.stiffness_gain, &inst->motion.damping_gain);
        CONFIG_MANAGER_BIND_SUPERVISOR(&inst->config, &inst->supervisor);
        CONFIG_MANAGER_BIND_ZERO_SETPOINT(&inst->config, &inst->motion);

        /* Antrieb ist noch aus; Fehler fuehren zu Defaults + gesperrter Freigabe. */
        (void)CONFIG_MANAGER_APPLY(&inst->config);
    }
    ZERO_POINT_SETUP_INIT(&inst->zero_setup, &inst->config);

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
            .period_ticks = SUPERVISOR_PERIOD_TICKS,
            .response_deadline_ticks = SUPERVISOR_PERIOD_TICKS,
            .wcet_budget_ticks = SUPERVISOR_WCET_BUDGET_TICKS,
            .initial_sequence = 0U,
        };
        const task_scheduler_task_config_t motion_task = {
            .run = motor_motion_task,
            .context = inst,
            .trigger = TASK_SCHEDULER_EVENT,
            .execution_context = TASK_SCHEDULER_CONTEXT_ISR,
            .priority = TASK_SCHEDULER_PRIORITY_CONTROL,
            .input_rate_hz = SENSOR_CONTROLLER_MOTION_SAMPLE_RATE_HZ,
            .period_ticks = 0U,
            .response_deadline_ticks = MOTION_PERIOD_TICKS,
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
            .wcet_budget_ticks = TELEMETRY_WCET_BUDGET_TICKS,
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

    /* Motion-Interrupt vor dem ADC-Start registrieren: der erste fertige
     * Block stoesst ihn bereits an. */
    MOTION_IRQ_INIT(motor_motion_irq, inst);
    ADC_Acquisition_Start();
    Motor_PWM_Start();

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
    SENSOR_CONTROLLER_SET_ZERO_ANGLE(&inst->sensor, CONFIG_GET_ZERO_ANGLE(&inst->config));
    SENSOR_CONTROLLER_UPDATE(&inst->sensor);

    (void)TASK_SCHEDULER_RUN_ONE(&inst->scheduler, DWT->CYCCNT);

    if ((inst->scheduler.tasks[MOTOR_TASK_SUPERVISOR].missed_deadlines != 0U) ||
        (inst->scheduler.tasks[MOTOR_TASK_SUPERVISOR].wcet_overruns != 0U) ||
        (inst->scheduler.tasks[MOTOR_TASK_MOTION].missed_deadlines != 0U) ||
        (inst->scheduler.tasks[MOTOR_TASK_MOTION].wcet_overruns != 0U))
    {
        /* Motion im Interrupt: Deadline (MOTION_PERIOD_TICKS ab Blockende) und
         * WCET (MOTION_WCET_BUDGET_US) sind echte Echtzeitfehler. */
        motor_enter_error(inst);
    }

    if (TASK_SCHEDULER_HAS_READY(&inst->scheduler, DWT->CYCCNT,
                                 TASK_SCHEDULER_PRIORITY_CONTROL))
    {
        motor_record_loop_time(inst, loop_start);
        return;
    }

    if ((unsigned int)inst->state >= (sizeof(state_maschine_update_func) / sizeof(state_maschine_update_func[0])))
    {
        motor_enter_error(inst);
        motor_record_loop_time(inst, loop_start);
        return;
    }

    state_maschine_update_func[(unsigned int)inst->state](inst);
    SENSOR_CONTROLLER_UPDATE_SLOW(&inst->sensor);
    motor_record_loop_time(inst, loop_start);
}


