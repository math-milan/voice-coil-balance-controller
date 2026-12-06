/*
 * step_response_application.c
 *
 * Mess-Applikation fuer Sprungantworten, siehe step_response_application.h.
 *
 * Kommandos ueber USART3 (eine Zeile, Felder durch Leerzeichen, Gross-/
 * Kleinschreibung egal): HELP, STATUS, STEP, ABORT, RESET, STREAM ON|OFF.
 * Antworten beginnen mit "#OK" bzw. "#ERR"; Messdaten stehen zwischen
 * "#STEP_BEGIN" und "#STEP_END".
 */

#include "application/step_response_application.h"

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

/* Winkelgrenzen waehrend einer Messung (Abbruch ausserhalb). */
#define STEP_ANGLE_MIN_MDEG SUPERVISOR_MIN_ANGLE_MDEG
#define STEP_ANGLE_MAX_MDEG SUPERVISOR_MAX_ANGLE_MDEG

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
    return sensors->angle_valid && sensors->encoder1_valid && sensors->current_valid && sensors->vbus_valid;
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
        case SR_APP_ERROR:     return "ERROR";
        default:               return "?";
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
        reply("#OK READY (step response application, HELP for commands)\r\n");
        return;
    }

    if ((HAL_GetTick() - inst->startup_tick) >= SENSOR_STARTUP_TIMEOUT_MS)
    {
        bridge_off(inst);
        inst->state = SR_APP_ERROR;
        Error_Handler(ERROR_UNKNOWN);
    }
}

static void update_idle(step_response_application_t *inst)
{
    bridge_off(inst);

    if (SUPERVISOR_CONTROLLER_IS_TRIPPED(&inst->supervisor))
    {
        inst->state = SR_APP_ERROR;
    }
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
        else if ((sensors.angle_mdeg < STEP_ANGLE_MIN_MDEG) || (sensors.angle_mdeg > STEP_ANGLE_MAX_MDEG))
        {
            STEP_RESPONSE_ABORT(&inst->step, STEP_ABORT_ANGLE);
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
    STEP_RESPONSE_DUMP(&inst->step, &inst->sensor, &sensors);
    SERIAL_TELEMETRY_SET_STREAMING(inst->stream_after_step);

    inst->state = SUPERVISOR_CONTROLLER_IS_TRIPPED(&inst->supervisor) ? SR_APP_ERROR : SR_APP_IDLE;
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
    const char *error;
    char text[REPLY_CAPACITY];
    const sensor_data_t sensors = SENSOR_CONTROLLER_GET_DATA(&inst->sensor);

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

    error = STEP_RESPONSE_VALIDATE(&cfg);
    if (error != NULL)
    {
        reply_formatted(text, sizeof(text), snprintf(text, sizeof(text), "#ERR %s\r\n", error));
        return;
    }

    if (SUPERVISOR_CONTROLLER_IS_TRIPPED(&inst->supervisor) || !sensors_ready(&sensors))
    {
        reply("#ERR supervisor tripped or sensors not ready\r\n");
        return;
    }

    /* Telemetrie pausieren: UART frei fuer die Datenausgabe. */
    inst->stream_after_step = SERIAL_TELEMETRY_IS_STREAMING();
    SERIAL_TELEMETRY_SET_STREAMING(false);

    if (!STEP_RESPONSE_START(&inst->step, &cfg, &sensors))
    {
        bridge_off(inst);
        SERIAL_TELEMETRY_SET_STREAMING(inst->stream_after_step);
        reply("#ERR could not enable current controller\r\n");
        return;
    }

    inst->state = SR_APP_MEASURING;
    reply_formatted(text, sizeof(text),
                    snprintf(text, sizeof(text),
                             "#OK STEP %s base=%ld step=%ld decim=%lu pre=%lu samples=%lu settle_ms=%lu\r\n",
                             STEP_RESPONSE_TYPE_NAME(cfg.type), (long)cfg.base, (long)cfg.step,
                             (unsigned long)cfg.decimation, (unsigned long)cfg.pretrigger,
                             (unsigned long)cfg.samples, (unsigned long)cfg.settle_ms));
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
            reply("#ERR starting up\r\n");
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
    inst->stream_after_step = true;
    memset(&inst->motion_unused, 0, sizeof(inst->motion_unused));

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
    STEP_RESPONSE_INIT(&inst->step, &inst->current);

    SERIAL_TELEMETRY_INIT();

    inst->startup_tick = HAL_GetTick();
    inst->initialized = true;

    CURRENT_CONTROLLER_SET_CURRENT_INT_32(&inst->current, 0);
    CURRENT_CONTROLLER_CALIBRATE_ZERO(&inst->current);

    return true;
}

void STEP_RESPONSE_APPLICATION_UPDATE(step_response_application_t *inst)
{
    if ((inst == NULL) || !inst->initialized)
    {
        return;
    }

    SENSOR_CONTROLLER_UPDATE(&inst->sensor);
    SERIAL_TELEMETRY_UPDATE(&inst->sensor.data, &inst->motion_unused, &inst->current);
    process_commands(inst);

    switch (inst->state)
    {
        case SR_APP_INITIATED: update_initiated(inst); break;
        case SR_APP_IDLE:      update_idle(inst);      break;
        case SR_APP_MEASURING: update_measuring(inst); break;
        case SR_APP_ERROR:     update_error(inst);     break;
        default:
            bridge_off(inst);
            inst->state = SR_APP_ERROR;
            break;
    }
}
