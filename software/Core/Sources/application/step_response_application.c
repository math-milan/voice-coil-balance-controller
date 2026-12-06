/*
 * step_response_application.c
 *
 * Mess-Applikation fuer Sprungantworten, siehe step_response_application.h.
 *
 * Der Versuch steht zur Compile-Zeit in step_response_config.h und startet
 * nach dem Anlauf selbststaendig ("#AUTO ..." kuendigt ihn an).
 *
 * Zusaetzlich Kommandos ueber USART3 (eine Zeile, Felder durch Leerzeichen, Gross-/
 * Kleinschreibung egal): HELP, STATUS, STEP, ABORT, RESET, STREAM ON|OFF.
 * Antworten beginnen mit "#OK" bzw. "#ERR"; Messdaten stehen zwischen
 * "#STEP_BEGIN" und "#STEP_END".
 */

#include "application/step_response_application.h"
#include "application/step_response_config.h"

#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "common/error_handler.h"
#include "controllers/supervisor_config.h"
#include "hardware/adc_acquisition.h"
#include "hardware/pwm.h"
#include "hardware/serial_telemetry.h"

#define SENSOR_STARTUP_TIMEOUT_MS 1000U
#define SCHEDULER_CLOCK_HZ 72000000U
#define SUPERVISOR_RESPONSE_DEADLINE_TICKS (SCHEDULER_CLOCK_HZ / SENSOR_CONTROLLER_MOTION_SAMPLE_RATE_HZ)
#define SUPERVISOR_WCET_BUDGET_TICKS (SCHEDULER_CLOCK_HZ / 2000U)
#define TELEMETRY_SERVICE_PERIOD_TICKS (SCHEDULER_CLOCK_HZ / 1000U)
#define FOREGROUND_LOOP_BUDGET_TICKS (SCHEDULER_CLOCK_HZ / 500U)

enum
{
    STEP_TASK_SUPERVISOR = 0U,
    STEP_TASK_TELEMETRY
};

#define COMMAND_LINE_CAPACITY 96U
#define COMMAND_MAX_TOKENS    8U
#define REPLY_CAPACITY        128U

static void bridge_off(step_response_application_t *inst)
{
    CURRENT_CONTROLLER_SET_OPEN_LOOP(&inst->current, false, 0);
    CURRENT_CONTROLLER_SET_CURRENT_INT_32(&inst->current, 0);
    CURRENT_CONTROLLER_ENABLE(&inst->current, false);
    Set_HalfBridge1_Duty(0U);
    Set_HalfBridge2_Duty(0U);
}

static bool sensors_ready(const sensor_data_t *sensors)
{
    return sensors->angle_valid && sensors->encoder1_valid && sensors->current_valid && sensors->vbus_valid &&
           sensors->mosfet_temperature_valid;
}

static uint32_t scheduler_clock(void *context)
{
    (void)context;
    return DWT->CYCCNT;
}

/* Naechste automatische Messung in delay_ms einplanen. */
static void auto_schedule(step_response_application_t *inst, uint32_t delay_ms)
{
    inst->auto_due_tick = HAL_GetTick() + delay_ms;
    inst->auto_pending = true;
}

static void auto_after_measurement(step_response_application_t *inst);

static void step_telemetry_task(void *context, uint32_t sequence, uint32_t missed)
{
    step_response_application_t *inst = (step_response_application_t *)context;

    (void)sequence;
    (void)missed;
    if (STEP_RESPONSE_IS_DUMPING(&inst->step))
    {
        SERIAL_TELEMETRY_SERVICE();
        if (!STEP_RESPONSE_DUMP_UPDATE(&inst->step))
        {
            SERIAL_TELEMETRY_SET_STREAMING(inst->stream_after_step);
            inst->state = SUPERVISOR_CONTROLLER_IS_TRIPPED(&inst->supervisor)
                              ? SR_APP_ERROR
                              : SR_APP_IDLE;
            if (inst->state == SR_APP_IDLE)
            {
                auto_after_measurement(inst);
            }
        }
    }
    else
    {
        SERIAL_TELEMETRY_UPDATE(&inst->sensor.data, &inst->motion_unused,
                                &inst->current, &inst->supervisor);
    }
}

static void step_supervisor_task(void *context, uint32_t sequence, uint32_t missed)
{
    step_response_application_t *inst = (step_response_application_t *)context;
    const sensor_data_t sensors = SENSOR_CONTROLLER_GET_DATA(&inst->sensor);
    const uint32_t sample_age = DWT->CYCCNT - sensors.adc_sample_timestamp;

    (void)sequence;
    (void)SUPERVISOR_CONTROLLER_UPDATE(
        &inst->supervisor,
        ((missed == 0U) &&
         (sample_age < (2U * SUPERVISOR_RESPONSE_DEADLINE_TICKS))) ? &sensors : NULL);
}

static void step_record_loop_time(step_response_application_t *inst,
                                  uint32_t loop_start)
{
    const uint32_t elapsed = DWT->CYCCNT - loop_start;

    if (elapsed > inst->foreground_loop_max_ticks)
    {
        inst->foreground_loop_max_ticks = elapsed;
    }
    if (elapsed > FOREGROUND_LOOP_BUDGET_TICKS)
    {
        inst->foreground_loop_overruns++;
        bridge_off(inst);
        inst->state = SR_APP_ERROR;
    }
}

static void reply(const char *text)
{
    SERIAL_TELEMETRY_WRITE_STRING(text);
}

static void reply_formatted(char *text, size_t capacity, int length)
{
    if ((length > 0) && ((size_t)length < capacity))
    {
        reply(text);
    }
}

static const char *state_name(step_response_application_state_t state)
{
    switch (state)
    {
        case SR_APP_INITIATED: return "INITIATED";
        case SR_APP_IDLE:      return "IDLE";
        case SR_APP_MEASURING: return "MEASURING";
        case SR_APP_DUMPING:   return "DUMPING";
        case SR_APP_ERROR:     return "ERROR";
        default:               return "?";
    }
}

/* Anlauf-Diagnose: welche Voraussetzung fuer IDLE fehlt (1 = ok). */
static void report_startup(step_response_application_t *inst, const sensor_data_t *sensors)
{
    char text[REPLY_CAPACITY];

    reply_formatted(text, sizeof(text),
                    snprintf(text, sizeof(text),
                             "#ERR startup t=%lu cal=%u angle=%u enc1=%u cur=%u vbus=%u tmp=%u tmp_err=%lu\r\n",
                             (unsigned long)(HAL_GetTick() - inst->startup_tick),
                             (unsigned int)CURRENT_CONTROLLER_IS_ZERO_CALIBRATION_COMPLETE(&inst->current),
                             (unsigned int)sensors->angle_valid,
                             (unsigned int)sensors->encoder1_valid,
                             (unsigned int)sensors->current_valid,
                             (unsigned int)sensors->vbus_valid,
                             (unsigned int)sensors->mosfet_temperature_valid,
                             (unsigned long)inst->sensor.tmp.error_count));
}

/* Startet eine Messung aus IDLE (Kommando oder automatisch). Fehler werden
 * als "#ERR ..." gemeldet; true, wenn die Messung laeuft. */
static bool start_measurement(step_response_application_t *inst,
                              const step_response_config_t *cfg)
{
    char text[REPLY_CAPACITY];
    const char *error;
    const sensor_data_t sensors = SENSOR_CONTROLLER_GET_DATA(&inst->sensor);

    error = STEP_RESPONSE_VALIDATE(cfg);
    if (error != NULL)
    {
        reply_formatted(text, sizeof(text), snprintf(text, sizeof(text), "#ERR %s\r\n", error));
        return false;
    }

    if (SUPERVISOR_CONTROLLER_IS_TRIPPED(&inst->supervisor) || !sensors_ready(&sensors))
    {
        reply("#ERR supervisor tripped or sensors not ready\r\n");
        return false;
    }

    /* Telemetrie pausieren: UART frei fuer die Datenausgabe. */
    inst->stream_after_step = SERIAL_TELEMETRY_IS_STREAMING();
    SERIAL_TELEMETRY_SET_STREAMING(false);

    if (!STEP_RESPONSE_START(&inst->step, cfg, &sensors))
    {
        bridge_off(inst);
        SERIAL_TELEMETRY_SET_STREAMING(inst->stream_after_step);
        reply("#ERR could not enable current controller\r\n");
        return false;
    }

    inst->state = SR_APP_MEASURING;
    reply_formatted(text, sizeof(text),
                    snprintf(text, sizeof(text),
                             "#OK STEP %s base=%ld step=%ld decim=%lu pre=%lu samples=%lu settle_ms=%lu\r\n",
                             STEP_RESPONSE_TYPE_NAME(cfg->type), (long)cfg->base, (long)cfg->step,
                             (unsigned long)cfg->decimation, (unsigned long)cfg->pretrigger,
                             (unsigned long)cfg->samples, (unsigned long)cfg->settle_ms));
    return true;
}

#ifdef STEP_AUTO_STEP_LIST
static const int32_t auto_step_list[] = STEP_AUTO_STEP_LIST;
#define AUTO_STEP_COUNT ((uint32_t)(sizeof(auto_step_list) / sizeof(auto_step_list[0])))
/* Pause zwischen den Messungen einer Reihe, auch bei STEP_AUTO_REPEAT_MS = 0. */
#define AUTO_LIST_PAUSE_MS ((STEP_AUTO_REPEAT_MS > 0U) ? STEP_AUTO_REPEAT_MS : 3000U)
#else
#define AUTO_STEP_COUNT 1U
#endif

/* Sprunghoehe der naechsten Messung (index = bereits gestartete Messungen). */
static int32_t auto_step_value(uint32_t index)
{
#ifdef STEP_AUTO_STEP_LIST
    return auto_step_list[index % AUTO_STEP_COUNT];
#else
    (void)index;
    return STEP_AUTO_STEP;
#endif
}

/* Nach dem Ende der Datenausgabe: naechste Messung einplanen, falls vorgesehen. */
static void auto_after_measurement(step_response_application_t *inst)
{
#ifdef STEP_AUTO_STEP_LIST
    if (STEP_AUTO_LIST_LOOP || (inst->auto_runs < AUTO_STEP_COUNT))
    {
        auto_schedule(inst, AUTO_LIST_PAUSE_MS);
    }
    else
    {
        reply("#AUTO done (step list complete, reset for a new series)\r\n");
    }
#else
    if (STEP_AUTO_REPEAT_MS > 0U)
    {
        auto_schedule(inst, STEP_AUTO_REPEAT_MS);
    }
#endif
}

/* Versuch aus step_response_config.h starten, wenn er faellig ist. */
static void update_auto(step_response_application_t *inst)
{
    step_response_config_t cfg = {
        .type = STEP_AUTO_TYPE,
        .base = STEP_AUTO_BASE,
        .step = STEP_AUTO_STEP,
        .decimation = STEP_AUTO_DECIMATION,
        .pretrigger = STEP_AUTO_PRETRIGGER,
        .samples = STEP_AUTO_SAMPLES,
        .settle_ms = STEP_AUTO_SETTLE_MS,
    };
    char text[REPLY_CAPACITY];

    if (!inst->auto_pending || ((int32_t)(HAL_GetTick() - inst->auto_due_tick) < 0))
    {
        return;
    }

    inst->auto_pending = false;
    cfg.step = auto_step_value(inst->auto_runs);
    reply_formatted(text, sizeof(text),
                    snprintf(text, sizeof(text), "#AUTO run=%lu of %lu step=%ld\r\n",
                             (unsigned long)(inst->auto_runs + 1U),
                             (unsigned long)AUTO_STEP_COUNT,
                             (long)cfg.step));

    if (start_measurement(inst, &cfg))
    {
        inst->auto_runs++;
        return;
    }

    /* Ungueltige Konfiguration: diesen Eintrag ueberspringen. Sensoren/
     * Supervisor nicht bereit: denselben Eintrag spaeter erneut versuchen. */
    if (STEP_RESPONSE_VALIDATE(&cfg) != NULL)
    {
        inst->auto_runs++;
        auto_after_measurement(inst);
    }
    else
    {
        auto_schedule(inst, 1000U);
    }
}

/* ------------------------------------------------------------------ */
/* Zustaende                                                           */
/* ------------------------------------------------------------------ */

static void update_initiated(step_response_application_t *inst)
{
    const sensor_data_t sensors = SENSOR_CONTROLLER_GET_DATA(&inst->sensor);

    if (CURRENT_CONTROLLER_IS_ZERO_CALIBRATION_COMPLETE(&inst->current) && sensors_ready(&sensors))
    {
        SUPERVISOR_CONTROLLER_RESET(&inst->supervisor, &inst->sensor.data);
        inst->state = SR_APP_IDLE;
        reply("#OK READY (step response application, auto step from step_response_config.h)\r\n");
        auto_schedule(inst, STEP_AUTO_START_DELAY_MS);
        return;
    }

    /* Kein Error_Handler mehr: der wuerde die Interrupts sperren und die
     * Schnittstelle stumm schalten. Stattdessen Bruecke aus, in INITIATED
     * bleiben und periodisch melden, welche Voraussetzung fehlt. Sobald alles
     * da ist, geht es oben regulaer nach IDLE. */
    bridge_off(inst);
    if (((HAL_GetTick() - inst->startup_tick) >= SENSOR_STARTUP_TIMEOUT_MS) &&
        ((HAL_GetTick() - inst->startup_report_tick) >= SENSOR_STARTUP_TIMEOUT_MS))
    {
        inst->startup_report_tick = HAL_GetTick();
        report_startup(inst, &sensors);
    }
}

static void update_idle(step_response_application_t *inst)
{
    bridge_off(inst);

    if (SUPERVISOR_CONTROLLER_IS_TRIPPED(&inst->supervisor))
    {
        inst->state = SR_APP_ERROR;
        return;
    }

    update_auto(inst);
}

static void update_measuring(step_response_application_t *inst)
{
    const sensor_data_t sensors = SENSOR_CONTROLLER_GET_DATA(&inst->sensor);

    if (STEP_RESPONSE_IS_ACTIVE(&inst->step))
    {
        if (SUPERVISOR_CONTROLLER_IS_TRIPPED(&inst->supervisor))
        {
            STEP_RESPONSE_ABORT(&inst->step, STEP_ABORT_SUPERVISOR);
        }
        else if (!sensors_ready(&sensors))
        {
            STEP_RESPONSE_ABORT(&inst->step, STEP_ABORT_SENSOR);
        }
        else
        {
            return;
        }
    }

    if (!STEP_RESPONSE_IS_FINISHED(&inst->step))
    {
        return;
    }

    /* Messung beendet: Bruecke aus, Daten ausgeben, danach IDLE. */
    bridge_off(inst);
    if (!STEP_RESPONSE_DUMP(&inst->step, &inst->sensor, &sensors))
    {
        inst->state = SR_APP_ERROR;
        return;
    }
    inst->state = SR_APP_DUMPING;
}

static void update_error(step_response_application_t *inst)
{
    bridge_off(inst);
}

/* ------------------------------------------------------------------ */
/* Kommandos                                                           */
/* ------------------------------------------------------------------ */

static bool parse_i32(const char *text, int32_t *value)
{
    char *end = NULL;
    long v;

    if ((text == NULL) || (*text == '\0'))
    {
        return false;
    }

    v = strtol(text, &end, 0);
    if ((end == NULL) || (*end != '\0'))
    {
        return false;
    }

    *value = (int32_t)v;
    return true;
}

static bool parse_u32(const char *text, uint32_t *value)
{
    int32_t v;

    if (!parse_i32(text, &v) || (v < 0))
    {
        return false;
    }

    *value = (uint32_t)v;
    return true;
}

static void command_help(void)
{
    reply("#HELP commands:\r\n"
          "#  STATUS\r\n"
          "#  STEP VOLT <base_duty> <step_duty> [decim=1] [pre=100] [samples=1500] [settle_ms=100]\r\n"
          "#  STEP CUR  <base_mA> <step_mA>     [decim=1] [pre=100] [samples=1500] [settle_ms=100]\r\n"
          "#  STEP MECH <base_mA> <step_mA>     [decim=20] [pre=100] [samples=1500] [settle_ms=1000]\r\n"
          "#  ABORT                      stop measurement, recorded data is still sent\r\n"
          "#  RESET                      clear supervisor trip (ERROR -> IDLE)\r\n"
          "#  STREAM ON|OFF              cyclic CSV telemetry\r\n");
}

static void command_status(step_response_application_t *inst)
{
    char text[REPLY_CAPACITY];
    const sensor_data_t sensors = SENSOR_CONTROLLER_GET_DATA(&inst->sensor);

    reply_formatted(text, sizeof(text),
                    snprintf(text, sizeof(text),
                             "#OK STATUS state=%s tripped=%u events=0x%lx angle_mdeg=%ld current_mA=%ld vbus_mV=%ld\r\n",
                             state_name(inst->state),
                             (unsigned int)SUPERVISOR_CONTROLLER_IS_TRIPPED(&inst->supervisor),
                             (unsigned long)SUPERVISOR_CONTROLLER_GET_LATCHED_EVENTS(&inst->supervisor),
                             (long)sensors.angle_mdeg,
                             (long)sensors.current_mA,
                             (long)sensors.vbus_mV));
}

static void command_step(step_response_application_t *inst, char **argv, uint32_t argc)
{
    step_response_config_t cfg;

    if (inst->state != SR_APP_IDLE)
    {
        reply("#ERR STEP only in IDLE\r\n");
        return;
    }

    if (argc < 4U)
    {
        reply("#ERR STEP <VOLT|CUR|MECH> <base> <step> [decim] [pre] [samples] [settle_ms]\r\n");
        return;
    }

    if (strcmp(argv[1], "VOLT") == 0)
    {
        cfg.type = STEP_TYPE_VOLTAGE;
        cfg.decimation = 1U;
        cfg.settle_ms = 100U;
    }
    else if (strcmp(argv[1], "CUR") == 0)
    {
        cfg.type = STEP_TYPE_CURRENT;
        cfg.decimation = 1U;
        cfg.settle_ms = 100U;
    }
    else if (strcmp(argv[1], "MECH") == 0)
    {
        cfg.type = STEP_TYPE_MECHANICAL;
        cfg.decimation = 20U;
        cfg.settle_ms = 1000U;
    }
    else
    {
        reply("#ERR unknown step type\r\n");
        return;
    }
    cfg.pretrigger = 100U;
    cfg.samples = STEP_RESPONSE_MAX_SAMPLES;

    if (!parse_i32(argv[2], &cfg.base) || !parse_i32(argv[3], &cfg.step) ||
        ((argc > 4U) && !parse_u32(argv[4], &cfg.decimation)) ||
        ((argc > 5U) && !parse_u32(argv[5], &cfg.pretrigger)) ||
        ((argc > 6U) && !parse_u32(argv[6], &cfg.samples)) ||
        ((argc > 7U) && !parse_u32(argv[7], &cfg.settle_ms)))
    {
        reply("#ERR invalid number\r\n");
        return;
    }

    (void)start_measurement(inst, &cfg);
}

static void execute_command(step_response_application_t *inst, char *line)
{
    char *argv[COMMAND_MAX_TOKENS];
    uint32_t argc = 0U;
    char *p = line;

    /* In Grossbuchstaben wandeln und an Leerzeichen trennen. */
    while ((*p != '\0') && (argc < COMMAND_MAX_TOKENS))
    {
        while ((*p == ' ') || (*p == '\t'))
        {
            *p++ = '\0';
        }
        if (*p == '\0')
        {
            break;
        }
        argv[argc++] = p;
        while ((*p != '\0') && (*p != ' ') && (*p != '\t'))
        {
            if ((*p >= 'a') && (*p <= 'z'))
            {
                *p = (char)(*p - ('a' - 'A'));
            }
            p++;
        }
    }

    if (argc == 0U)
    {
        return;
    }

    if (strcmp(argv[0], "HELP") == 0)
    {
        command_help();
    }
    else if (strcmp(argv[0], "STATUS") == 0)
    {
        command_status(inst);
    }
    else if (strcmp(argv[0], "STEP") == 0)
    {
        command_step(inst, argv, argc);
    }
    else if (strcmp(argv[0], "ABORT") == 0)
    {
        if (inst->state == SR_APP_MEASURING)
        {
            STEP_RESPONSE_ABORT(&inst->step, STEP_ABORT_USER);
            reply("#OK ABORT\r\n");
        }
        else
        {
            reply("#ERR no measurement running\r\n");
        }
    }
    else if (strcmp(argv[0], "RESET") == 0)
    {
        if ((inst->state == SR_APP_ERROR) && CURRENT_CONTROLLER_RESET_SUPERVISOR(&inst->current))
        {
            bridge_off(inst);
            inst->supervisor_missed_ack = inst->scheduler.tasks[STEP_TASK_SUPERVISOR].missed_deadlines;
            inst->supervisor_wcet_ack = inst->scheduler.tasks[STEP_TASK_SUPERVISOR].wcet_overruns;
            inst->state = SR_APP_IDLE;
            reply("#OK RESET\r\n");
        }
        else
        {
            reply("#ERR RESET only in ERROR with sensors back in range\r\n");
        }
    }
    else if ((strcmp(argv[0], "STREAM") == 0) && (argc >= 2U))
    {
        const bool on = (strcmp(argv[1], "ON") == 0);

        if (inst->state == SR_APP_MEASURING)
        {
            inst->stream_after_step = on;
        }
        else
        {
            SERIAL_TELEMETRY_SET_STREAMING(on);
        }
        reply(on ? "#OK STREAM ON\r\n" : "#OK STREAM OFF\r\n");
    }
    else
    {
        reply("#ERR unknown command (HELP)\r\n");
    }
}

static void process_commands(step_response_application_t *inst)
{
    char line[COMMAND_LINE_CAPACITY];

    while (SERIAL_TELEMETRY_READ_LINE(line, sizeof(line)))
    {
        /* Waehrend des Anlaufs keine Kommandos annehmen. */
        if (inst->state == SR_APP_INITIATED)
        {
            const sensor_data_t sensors = SENSOR_CONTROLLER_GET_DATA(&inst->sensor);
            report_startup(inst, &sensors);
            continue;
        }
        execute_command(inst, line);
    }
}

/* ------------------------------------------------------------------ */
/* Oeffentliche Schnittstelle                                          */
/* ------------------------------------------------------------------ */

bool STEP_RESPONSE_APPLICATION_INIT(step_response_application_t *inst, I2C_HandleTypeDef *hi2c)
{
    if ((inst == NULL) || (hi2c == NULL) ||
        (hi2c->Instance != I2C1) || (hi2c->State != HAL_I2C_STATE_READY))
    {
        return false;
    }

    inst->state = SR_APP_INITIATED;
    inst->initialized = false;
    inst->foreground_loop_max_ticks = 0U;
    inst->foreground_loop_overruns = 0U;
    inst->supervisor_missed_ack = 0U;
    inst->supervisor_wcet_ack = 0U;
    inst->stream_after_step = true;
    memset(&inst->motion_unused, 0, sizeof(inst->motion_unused));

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
    STEP_RESPONSE_INIT(&inst->step, &inst->current);

    SERIAL_TELEMETRY_INIT();

    inst->startup_tick = HAL_GetTick();
    inst->startup_report_tick = inst->startup_tick;
    inst->auto_pending = false;
    inst->auto_due_tick = 0U;
    inst->auto_runs = 0U;
    CURRENT_CONTROLLER_SET_CURRENT_INT_32(&inst->current, 0);
    CURRENT_CONTROLLER_CALIBRATE_ZERO(&inst->current);

    {
        const task_scheduler_task_config_t supervisor_task = {
            .run = step_supervisor_task,
            .context = inst,
            .trigger = TASK_SCHEDULER_PERIODIC,
            .execution_context = TASK_SCHEDULER_CONTEXT_FOREGROUND,
            .priority = TASK_SCHEDULER_PRIORITY_CRITICAL,
            .input_rate_hz = 0U,
            .period_ticks = SUPERVISOR_RESPONSE_DEADLINE_TICKS,
            .response_deadline_ticks = SUPERVISOR_RESPONSE_DEADLINE_TICKS,
            .wcet_budget_ticks = SUPERVISOR_WCET_BUDGET_TICKS,
            .initial_sequence = 0U,
        };
        const task_scheduler_task_config_t telemetry_task = {
            .run = step_telemetry_task,
            .context = inst,
            .trigger = TASK_SCHEDULER_PERIODIC,
            .execution_context = TASK_SCHEDULER_CONTEXT_FOREGROUND,
            .priority = TASK_SCHEDULER_PRIORITY_BACKGROUND,
            .input_rate_hz = 0U,
            .period_ticks = TELEMETRY_SERVICE_PERIOD_TICKS,
            .response_deadline_ticks = 3U * TELEMETRY_SERVICE_PERIOD_TICKS,
            .wcet_budget_ticks = SUPERVISOR_WCET_BUDGET_TICKS,
            .initial_sequence = 0U,
        };

        if ((TASK_SCHEDULER_REGISTER(&inst->scheduler, &supervisor_task, DWT->CYCCNT) != TASK_SCHEDULER_OK) ||
            (TASK_SCHEDULER_REGISTER(&inst->scheduler, &telemetry_task, DWT->CYCCNT) != TASK_SCHEDULER_OK))
        {
            Error_Handler(ERROR_CONTROLLER_INIT);
            return false;
        }
    }

    ADC_Acquisition_Start();
    Motor_PWM_Start();
    inst->initialized = true;

    return true;
}

void STEP_RESPONSE_APPLICATION_UPDATE(step_response_application_t *inst)
{
    uint32_t loop_start;

    if ((inst == NULL) || !inst->initialized)
    {
        return;
    }

    loop_start = DWT->CYCCNT;
    SENSOR_CONTROLLER_UPDATE(&inst->sensor);
    (void)TASK_SCHEDULER_RUN_ONE(&inst->scheduler, DWT->CYCCNT);
    if ((inst->scheduler.tasks[STEP_TASK_SUPERVISOR].missed_deadlines != inst->supervisor_missed_ack) ||
        (inst->scheduler.tasks[STEP_TASK_SUPERVISOR].wcet_overruns != inst->supervisor_wcet_ack))
    {
        bridge_off(inst);
        inst->state = SR_APP_ERROR;
    }
    if (TASK_SCHEDULER_HAS_READY(&inst->scheduler, DWT->CYCCNT,
                                 TASK_SCHEDULER_PRIORITY_CRITICAL))
    {
        step_record_loop_time(inst, loop_start);
        return;
    }
    SENSOR_CONTROLLER_UPDATE_SLOW(&inst->sensor);
    if (inst->state != SR_APP_DUMPING)
    {
        process_commands(inst);
    }

    switch (inst->state)
    {
        case SR_APP_INITIATED: update_initiated(inst); break;
        case SR_APP_IDLE:      update_idle(inst);      break;
        case SR_APP_MEASURING: update_measuring(inst); break;
        case SR_APP_DUMPING:   break;
        case SR_APP_ERROR:     update_error(inst);     break;
        default:
            bridge_off(inst);
            inst->state = SR_APP_ERROR;
            break;
    }
    step_record_loop_time(inst, loop_start);
}
