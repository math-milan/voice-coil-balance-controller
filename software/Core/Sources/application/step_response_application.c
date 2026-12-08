/*
 * step_response_application.c
 *
 * Mess-Applikation fuer Sprungantworten, siehe step_response_application.h.
 *
 * Der Versuch steht zur Compile-Zeit in step_response_config.h und startet
 * nach dem Anlauf selbststaendig ("#AUTO ..." kuendigt ihn an).
 *
 * Zusaetzlich Kommandos ueber USART3 (eine Zeile, Felder durch Leerzeichen, Gross-/
 * Kleinschreibung egal): HELP, STATUS, STEP, SYSID, MECHOP, ABORT, RESET, STREAM ON|OFF.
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
#include "hardware/motion_irq.h"
#include "controllers/motion_timing_config.h"
#include "hardware/pwm.h"
#include "comm/comm.h"
#include "controllers/comm_config_service.h"

#define SENSOR_STARTUP_TIMEOUT_MS 1000U
#define SCHEDULER_CLOCK_HZ MOTION_CPU_CLOCK_HZ
/* Supervisor periodisch im Monitortakt (100 Hz). */
#define SUPERVISOR_PERIOD_TICKS MONITOR_PERIOD_TICKS
#define SUPERVISOR_WCET_BUDGET_TICKS (SCHEDULER_CLOCK_HZ / 2000U)
#define TELEMETRY_SERVICE_PERIOD_TICKS (SCHEDULER_CLOCK_HZ / 1000U)
/* Vordergrund regelt nicht mehr (Motion im Interrupt): Ueberschreiten nur
 * zaehlen (foreground_loop_overruns). Die SYSID-/Sprung-Ausgabe darf laenger
 * dauern, ohne die Messung zu stoeren. */
#define FOREGROUND_LOOP_BUDGET_TICKS (SCHEDULER_CLOCK_HZ / 500U)

enum
{
    STEP_TASK_SUPERVISOR = 0U,
    STEP_TASK_MOTION,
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
    return sensors->angle_valid && sensors->angle_raw_valid && sensors->encoder1_valid &&
           sensors->current_valid && sensors->vbus_valid && sensors->mosfet_temperature_valid;
}

/* Fehler im Vordergrund: erst den Zustand setzen (der Motion-Interrupt regelt
 * nur in MEASURING), dann die Bruecke abschalten. */
static void enter_error(step_response_application_t *inst)
{
    inst->state = SR_APP_ERROR;
    __asm__ volatile ("" ::: "memory");
    bridge_off(inst);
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
    if (STEP_RESPONSE_IS_DUMPING(&inst->step) || SYSID_IS_DUMPING(&inst->sysid))
    {
        bool more;

        COMM_SERVICE();
        more = inst->sysid_mode ? SYSID_DUMP_UPDATE(&inst->sysid)
                                : STEP_RESPONSE_DUMP_UPDATE(&inst->step);
        if (!more)
        {
            COMM_SET_STREAMING(inst->stream_after_step);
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
        COMM_TELEMETRY_UPDATE(&inst->sensor.data, &inst->motion, &inst->current,
                          &inst->supervisor,
                          inst->scheduler.tasks[STEP_TASK_MOTION].max_execution_ticks);
    }
}

static void step_supervisor_task(void *context, uint32_t sequence, uint32_t missed)
{
    step_response_application_t *inst = (step_response_application_t *)context;
    /* Erst den Schnappschuss, dann die Uhr (siehe voice_coil_controller_application.c). */
    const sensor_data_t sensors = SENSOR_CONTROLLER_GET_DATA(&inst->sensor);
    const uint32_t now = DWT->CYCCNT;
    const uint32_t monitor_age = now - sensors.monitor_sample_timestamp;
    const uint32_t motion_age = now - sensors.adc_sample_timestamp;

    (void)sequence;
    SUPERVISOR_CONTROLLER_SET_MOTION_STALLED(&inst->supervisor, motion_age > MOTION_STALL_TIMEOUT_TICKS);
    (void)SUPERVISOR_CONTROLLER_UPDATE(
        &inst->supervisor,
        ((missed == 0U) &&
         (monitor_age < (2U * MONITOR_PERIOD_TICKS))) ? &sensors : NULL);
}

static int32_t abs_i32(int32_t v)
{
    return (v < 0) ? -v : v;
}

/* MECH_OP, Haltephase (Motion-Interrupt): Motion-Controller haelt den
 * Arbeitspunkt; nach MECH_OP_HOLD_MS in Ruhe startet der 10-kHz-Sprung mit dem
 * aktuellen Stromsollwert als Grundwert (Lageregelung aus, Strom eingefroren). */
static void mech_op_motion(step_response_application_t *inst, uint32_t missed)
{
    const sensor_data_t *sensors = &inst->sensor.data;

    if (!inst->mech_op_holding)
    {
        return;     /* Sprung laeuft im Stromregler-Takt (step_response.c) */
    }
    if ((missed != 0U) || !MOTION_CONTROLLER_UPDATE(&inst->motion, sensors))
    {
        inst->mech_op_holding = false;
        inst->mech_op_failed = true;
        return;
    }

    SUPERVISOR_CONTROLLER_SET_POSITION_SETPOINT(&inst->supervisor,
                                                inst->motion.diag.position_setpoint_mdeg);
    CURRENT_CONTROLLER_SET_CURRENT_INT_32(&inst->current, inst->motion.current_setpoint_mA);
    CURRENT_CONTROLLER_ENABLE(&inst->current, true);

    if ((inst->motion.diag.position_setpoint_mdeg != inst->motion.position_target_mdeg) ||
        (abs_i32(sensors->angle_mdeg - inst->mech_op_setpoint_mdeg) > MECH_OP_SETTLED_BAND_MDEG))
    {
        inst->mech_op_hold_left = (MECH_OP_HOLD_MS * MOTION_FS_HZ) / 1000U;
        return;
    }
    if (inst->mech_op_hold_left > 0U)
    {
        inst->mech_op_hold_left--;
        return;
    }

    {
        const step_response_config_t cfg = {
            .type = STEP_TYPE_MECHANICAL,
            .base = inst->motion.current_setpoint_mA,
            .step = inst->mech_op_step_mA,
            .decimation = MECH_OP_DECIMATION,
            .pretrigger = MECH_OP_PRETRIGGER,
            .samples = MECH_OP_SAMPLES,
            .settle_ms = 0U,
            .op_setpoint_mdeg = inst->mech_op_setpoint_mdeg,
        };

        inst->mech_op_holding = false;
        if (!STEP_RESPONSE_START(&inst->step, &cfg, sensors))
        {
            inst->mech_op_failed = true;
        }
    }
}

/* Motion-Takt (MOTION_FS_HZ, Motion-Interrupt): MECH_OP-Haltephase oder
 * SYSID (Motion-Controller je Takt, Anregung addieren). Laeuft nur in
 * MEASURING; die Startfunktionen setzen den Zustand zuletzt. */
static void step_motion_task(void *context, uint32_t sequence, uint32_t missed)
{
    step_response_application_t *inst = (step_response_application_t *)context;
    const sensor_data_t *sensors = &inst->sensor.data;
    int32_t command_mA;

    (void)sequence;
    if (inst->state != SR_APP_MEASURING)
    {
        return;
    }
    if (inst->mech_op_mode)
    {
        mech_op_motion(inst, missed);
        return;
    }
    if (!inst->sysid_mode || !SYSID_IS_ACTIVE(&inst->sysid))
    {
        return;
    }
    if ((missed != 0U) || !MOTION_CONTROLLER_UPDATE(&inst->motion, sensors))
    {
        SYSID_ABORT(&inst->sysid, SYSID_ABORT_SENSOR);
        return;
    }

    command_mA = SYSID_UPDATE(&inst->sysid, sensors, inst->motion.current_setpoint_mA,
                              inst->motion.diag.position_setpoint_mdeg ==
                                  inst->motion.position_target_mdeg);
    if (!SYSID_IS_ACTIVE(&inst->sysid))
    {
        return;     /* fertig oder abgebrochen: update_measuring schaltet ab */
    }

    SUPERVISOR_CONTROLLER_SET_POSITION_SETPOINT(&inst->supervisor,
                                                inst->motion.diag.position_setpoint_mdeg);
    CURRENT_CONTROLLER_SET_CURRENT_INT_32(&inst->current, command_mA);
}

/* Motion-Interrupt (motion_irq.c): nach jedem fertigen ADC-Block. */
static void step_motion_irq(void *context)
{
    step_response_application_t *inst = (step_response_application_t *)context;

    if (!SENSOR_CONTROLLER_MOTION_UPDATE(&inst->sensor))
    {
        return;
    }
    (void)TASK_SCHEDULER_NOTIFY_EVENT_ISR(&inst->scheduler, STEP_TASK_MOTION,
                                         inst->sensor.data.motion_sample_sequence,
                                         inst->sensor.data.adc_sample_timestamp);
    (void)TASK_SCHEDULER_DISPATCH_ISR(&inst->scheduler, STEP_TASK_MOTION, DWT->CYCCNT);
    CURRENT_CONTROLLER_ENABLE(&inst->current, true);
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
        /* Nur Warnung: Motion und Stromregler laufen im Interrupt. */
        inst->foreground_loop_overruns++;
    }
}

static void reply(const char *text)
{
    COMM_WRITE_STRING(text);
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
    inst->stream_after_step = COMM_IS_STREAMING();
    COMM_SET_STREAMING(false);

    if (!STEP_RESPONSE_START(&inst->step, cfg, &sensors))
    {
        bridge_off(inst);
        COMM_SET_STREAMING(inst->stream_after_step);
        reply("#ERR could not enable current controller\r\n");
        return false;
    }

    inst->sysid_mode = false;
    inst->mech_op_mode = false;
    inst->state = SR_APP_MEASURING;
    reply_formatted(text, sizeof(text),
                    snprintf(text, sizeof(text),
                             "#OK STEP %s base=%ld step=%ld decim=%lu pre=%lu samples=%lu settle_ms=%lu\r\n",
                             STEP_RESPONSE_TYPE_NAME(cfg->type), (long)cfg->base, (long)cfg->step,
                             (unsigned long)cfg->decimation, (unsigned long)cfg->pretrigger,
                             (unsigned long)cfg->samples, (unsigned long)cfg->settle_ms));
    return true;
}

/* Startet MECH_OP aus IDLE: Arbeitspunkt anfahren und halten, der Sprung
 * folgt im Motion-Task (mech_op_motion). Fehler als "#ERR ...". */
static bool start_mech_op(step_response_application_t *inst, int32_t setpoint_mdeg, int32_t step_mA)
{
    char text[REPLY_CAPACITY];
    const sensor_data_t sensors = SENSOR_CONTROLLER_GET_DATA(&inst->sensor);

    if ((step_mA == 0) || (abs_i32(step_mA) > MECH_OP_MAX_STEP_MA) ||
        !SUPERVISOR_CONTROLLER_IS_INSIDE_BAND(&inst->supervisor, setpoint_mdeg))
    {
        reply("#ERR MECH_OP step must be 1..MECH_OP_MAX_STEP_MA, setpoint inside supervisor band\r\n");
        return false;
    }
    if (SUPERVISOR_CONTROLLER_IS_TRIPPED(&inst->supervisor) || !sensors_ready(&sensors))
    {
        reply("#ERR supervisor tripped or sensors not ready\r\n");
        return false;
    }
    if (!MOTION_CONTROLLER_INIT(&inst->motion))
    {
        reply("#ERR could not start MECH_OP\r\n");
        return false;
    }
    MOTION_CONTROLLER_SET_POSITION_SETPOINT(&inst->motion, setpoint_mdeg);
    CURRENT_CONTROLLER_SET_OPEN_LOOP(&inst->current, false, 0);
    CURRENT_CONTROLLER_SET_CURRENT_INT_32(&inst->current, 0);

    inst->mech_op_setpoint_mdeg = setpoint_mdeg;
    inst->mech_op_step_mA = step_mA;
    inst->mech_op_hold_left = (MECH_OP_HOLD_MS * MOTION_FS_HZ) / 1000U;
    inst->mech_op_failed = false;
    inst->mech_op_holding = true;
    inst->mech_op_mode = true;
    inst->sysid_mode = false;

    inst->stream_after_step = COMM_IS_STREAMING();
    COMM_SET_STREAMING(false);
    inst->state = SR_APP_MEASURING;
    reply_formatted(text, sizeof(text),
                    snprintf(text, sizeof(text), "#OK MECH_OP setpoint=%ld step=%ld hold_ms=%lu\r\n",
                             (long)setpoint_mdeg, (long)step_mA, (unsigned long)MECH_OP_HOLD_MS));
    return true;
}

/* Startet eine SYSID-Messung aus IDLE; Fehler als "#ERR ...". */
static bool start_sysid(step_response_application_t *inst, const sysid_config_t *cfg)
{
    char text[REPLY_CAPACITY];
    const char *error = SYSID_VALIDATE(&inst->sysid, cfg);
    const sensor_data_t sensors = SENSOR_CONTROLLER_GET_DATA(&inst->sensor);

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
    if (!MOTION_CONTROLLER_INIT(&inst->motion) || !SYSID_START(&inst->sysid, cfg, &sensors))
    {
        reply("#ERR could not start SYSID\r\n");
        return false;
    }

    /* Regler frisch; der Sollwert wird vom Istwinkel aus gerampt. */
    MOTION_CONTROLLER_SET_POSITION_SETPOINT(&inst->motion, cfg->setpoint_mdeg);
    inst->sysid.stiffness_kp_q16 = inst->motion.stiffness_gain.kp;
    inst->sysid.damping_kp_q16 = inst->motion.damping_gain.kp;
    /* Haltestrom-Kennlinie am Arbeitspunkt (motion_controller.c). */
    inst->sysid.feedforward_mA = MOTION_CONTROLLER_HOLD_CURRENT_MA(&inst->motion, cfg->setpoint_mdeg);

    CURRENT_CONTROLLER_SET_OPEN_LOOP(&inst->current, false, 0);
    CURRENT_CONTROLLER_SET_CURRENT_INT_32(&inst->current, 0);

    inst->stream_after_step = COMM_IS_STREAMING();
    COMM_SET_STREAMING(false);
    inst->sysid_mode = true;
    inst->mech_op_mode = false;
    inst->state = SR_APP_MEASURING;
    reply_formatted(text, sizeof(text),
                    snprintf(text, sizeof(text),
                             "#OK SYSID setpoint=%ld amp=%ld periods=%lu hold_ms=%lu\r\n",
                             (long)cfg->setpoint_mdeg, (long)cfg->amplitude_mA,
                             (unsigned long)cfg->periods, (unsigned long)cfg->hold_ms));
    return true;
}

#if STEP_AUTO_MECH_OP
static const int32_t auto_mech_op_steps[] = MECH_OP_STEP_LIST;
#define AUTO_STEP_COUNT ((uint32_t)(sizeof(auto_mech_op_steps) / sizeof(auto_mech_op_steps[0])))
#define AUTO_HAS_LIST 1
#elif STEP_AUTO_SYSID
static const int32_t auto_sysid_setpoints[] = SYSID_AUTO_SETPOINT_LIST;
#define AUTO_STEP_COUNT ((uint32_t)(sizeof(auto_sysid_setpoints) / sizeof(auto_sysid_setpoints[0])))
#define AUTO_HAS_LIST 1
#elif defined(STEP_AUTO_STEP_LIST)
static const int32_t auto_step_list[] = STEP_AUTO_STEP_LIST;
#define AUTO_STEP_COUNT ((uint32_t)(sizeof(auto_step_list) / sizeof(auto_step_list[0])))
#define AUTO_HAS_LIST 1
#else
#define AUTO_STEP_COUNT 1U
#define AUTO_HAS_LIST 0
#endif
/* Pause zwischen den Messungen einer Reihe, auch bei STEP_AUTO_REPEAT_MS = 0. */
#define AUTO_LIST_PAUSE_MS ((STEP_AUTO_REPEAT_MS > 0U) ? STEP_AUTO_REPEAT_MS : 3000U)

/* Nach dem Ende der Datenausgabe: naechste Messung einplanen, falls vorgesehen. */
static void auto_after_measurement(step_response_application_t *inst)
{
#if AUTO_HAS_LIST
    if (STEP_AUTO_LIST_LOOP || (inst->auto_runs < AUTO_STEP_COUNT))
    {
        auto_schedule(inst, AUTO_LIST_PAUSE_MS);
    }
    else
    {
        reply("#AUTO done (list complete, reset for a new series)\r\n");
    }
#else
    if (STEP_AUTO_REPEAT_MS > 0U)
    {
        auto_schedule(inst, STEP_AUTO_REPEAT_MS);
    }
#endif
}

/* Startet die naechste automatische Messung; liefert false, wenn sie nicht
 * startet. *invalid = true, wenn die Konfiguration selbst ungueltig ist. */
static bool auto_start_next(step_response_application_t *inst, bool *invalid)
{
    char text[REPLY_CAPACITY];
#if STEP_AUTO_MECH_OP
    const int32_t step_mA = auto_mech_op_steps[inst->auto_runs % AUTO_STEP_COUNT];

    reply_formatted(text, sizeof(text),
                    snprintf(text, sizeof(text), "#AUTO run=%lu of %lu MECH_OP setpoint=%ld step=%ld\r\n",
                             (unsigned long)(inst->auto_runs + 1U), (unsigned long)AUTO_STEP_COUNT,
                             (long)MECH_OP_SETPOINT_MDEG, (long)step_mA));
    *invalid = (step_mA == 0) || (abs_i32(step_mA) > MECH_OP_MAX_STEP_MA);
    return start_mech_op(inst, MECH_OP_SETPOINT_MDEG, step_mA);
#elif STEP_AUTO_SYSID
    const sysid_config_t cfg = {
        .setpoint_mdeg = auto_sysid_setpoints[inst->auto_runs % AUTO_STEP_COUNT],
        .amplitude_mA = SYSID_AUTO_AMPLITUDE_MA,
        .periods = SYSID_AUTO_PERIODS,
        .hold_ms = SYSID_AUTO_HOLD_MS,
        .max_deviation_mdeg = SYSID_AUTO_MAX_DEVIATION_MDEG,
    };

    reply_formatted(text, sizeof(text),
                    snprintf(text, sizeof(text), "#AUTO run=%lu of %lu SYSID setpoint=%ld\r\n",
                             (unsigned long)(inst->auto_runs + 1U),
                             (unsigned long)AUTO_STEP_COUNT, (long)cfg.setpoint_mdeg));
    *invalid = (SYSID_VALIDATE(&inst->sysid, &cfg) != NULL);
    return start_sysid(inst, &cfg);
#else
    step_response_config_t cfg = {
        .type = STEP_AUTO_TYPE,
        .base = STEP_AUTO_BASE,
        .step = STEP_AUTO_STEP,
        .decimation = STEP_AUTO_DECIMATION,
        .pretrigger = STEP_AUTO_PRETRIGGER,
        .samples = STEP_AUTO_SAMPLES,
        .settle_ms = STEP_AUTO_SETTLE_MS,
    };
#ifdef STEP_AUTO_STEP_LIST
    cfg.step = auto_step_list[inst->auto_runs % AUTO_STEP_COUNT];
#endif
    reply_formatted(text, sizeof(text),
                    snprintf(text, sizeof(text), "#AUTO run=%lu of %lu step=%ld\r\n",
                             (unsigned long)(inst->auto_runs + 1U),
                             (unsigned long)AUTO_STEP_COUNT, (long)cfg.step));
    *invalid = (STEP_RESPONSE_VALIDATE(&cfg) != NULL);
    return start_measurement(inst, &cfg);
#endif
}

/* Versuch aus step_response_config.h starten, wenn er faellig ist. */
static void update_auto(step_response_application_t *inst)
{
    bool invalid = false;

    if (!inst->auto_pending || ((int32_t)(HAL_GetTick() - inst->auto_due_tick) < 0))
    {
        return;
    }

    inst->auto_pending = false;
    if (auto_start_next(inst, &invalid))
    {
        inst->auto_runs++;
        return;
    }

    /* Ungueltige Konfiguration: diesen Eintrag ueberspringen. Sensoren/
     * Supervisor nicht bereit: denselben Eintrag spaeter erneut versuchen. */
    if (invalid)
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

static void update_measuring_sysid(step_response_application_t *inst, const sensor_data_t *sensors)
{
    if (SYSID_IS_ACTIVE(&inst->sysid))
    {
        if (SUPERVISOR_CONTROLLER_IS_TRIPPED(&inst->supervisor))
        {
            SYSID_ABORT(&inst->sysid, SYSID_ABORT_SUPERVISOR);
        }
        else if (!sensors_ready(sensors))
        {
            SYSID_ABORT(&inst->sysid, SYSID_ABORT_SENSOR);
        }
        else
        {
            return;
        }
    }
    if (!SYSID_IS_FINISHED(&inst->sysid))
    {
        return;
    }

    /* Messung beendet: Bruecke aus, Daten ausgeben, danach IDLE. */
    bridge_off(inst);
    if (!SYSID_DUMP(&inst->sysid))
    {
        inst->state = SR_APP_ERROR;
        return;
    }
    inst->state = SR_APP_DUMPING;
}

static void update_measuring(step_response_application_t *inst)
{
    const sensor_data_t sensors = SENSOR_CONTROLLER_GET_DATA(&inst->sensor);

    if (inst->sysid_mode)
    {
        update_measuring_sysid(inst, &sensors);
        return;
    }

    if (inst->mech_op_mode && (inst->mech_op_holding || inst->mech_op_failed))
    {
        if (inst->mech_op_holding)
        {
            if (!SUPERVISOR_CONTROLLER_IS_TRIPPED(&inst->supervisor) && sensors_ready(&sensors))
            {
                return;     /* Arbeitspunkt wird angefahren bzw. gehalten */
            }
            inst->mech_op_holding = false;
        }
        /* Abbruch vor dem Sprung: keine Daten, Bruecke aus, naechste Messung. */
        bridge_off(inst);
        inst->mech_op_failed = false;
        COMM_SET_STREAMING(inst->stream_after_step);
        reply("#ERR MECH_OP aborted before the step (supervisor, sensor or deadline)\r\n");
        inst->state = SR_APP_IDLE;
        auto_after_measurement(inst);
        return;
    }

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
        else if (inst->mech_op_mode &&
                 (abs_i32(sensors.angle_mdeg - inst->mech_op_setpoint_mdeg) > MECH_OP_MAX_DEVIATION_MDEG))
        {
            /* Lageregelung ist aus: Wippe laeuft weg, Strom 0 (Daten bleiben). */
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
          "#  SYSID <setpoint_mdeg> <amp_mA> [periods=5] [hold_ms=3000] [max_dev_mdeg=10000]\r\n"
          "#  MECHOP <step_mA> [setpoint_mdeg=46000]   current step at the operating point, 10 kHz\r\n"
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
    cfg.op_setpoint_mdeg = 0;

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

static void command_sysid(step_response_application_t *inst, char **argv, uint32_t argc)
{
    sysid_config_t cfg = {
        .setpoint_mdeg = 0,
        .amplitude_mA = SYSID_AUTO_AMPLITUDE_MA,
        .periods = SYSID_AUTO_PERIODS,
        .hold_ms = SYSID_AUTO_HOLD_MS,
        .max_deviation_mdeg = SYSID_AUTO_MAX_DEVIATION_MDEG,
    };

    if (inst->state != SR_APP_IDLE)
    {
        reply("#ERR SYSID only in IDLE\r\n");
        return;
    }
    if (argc < 3U)
    {
        reply("#ERR SYSID <setpoint_mdeg> <amp_mA> [periods] [hold_ms] [max_dev_mdeg]\r\n");
        return;
    }
    if (!parse_i32(argv[1], &cfg.setpoint_mdeg) || !parse_i32(argv[2], &cfg.amplitude_mA) ||
        ((argc > 3U) && !parse_u32(argv[3], &cfg.periods)) ||
        ((argc > 4U) && !parse_u32(argv[4], &cfg.hold_ms)) ||
        ((argc > 5U) && !parse_i32(argv[5], &cfg.max_deviation_mdeg)))
    {
        reply("#ERR invalid number\r\n");
        return;
    }
    (void)start_sysid(inst, &cfg);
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
    else if (strcmp(argv[0], "SYSID") == 0)
    {
        command_sysid(inst, argv, argc);
    }
    else if (strcmp(argv[0], "MECHOP") == 0)
    {
        int32_t step_mA = 0;
        int32_t setpoint_mdeg = MECH_OP_SETPOINT_MDEG;

        if (inst->state != SR_APP_IDLE)
        {
            reply("#ERR MECHOP only in IDLE\r\n");
        }
        else if ((argc < 2U) || !parse_i32(argv[1], &step_mA) ||
                 ((argc > 2U) && !parse_i32(argv[2], &setpoint_mdeg)))
        {
            reply("#ERR MECHOP <step_mA> [setpoint_mdeg]\r\n");
        }
        else
        {
            (void)start_mech_op(inst, setpoint_mdeg, step_mA);
        }
    }
    else if (strcmp(argv[0], "ABORT") == 0)
    {
        if (inst->state == SR_APP_MEASURING)
        {
            if (inst->sysid_mode)
            {
                SYSID_ABORT(&inst->sysid, SYSID_ABORT_USER);
            }
            else if (inst->mech_op_mode && inst->mech_op_holding)
            {
                /* Der Motion-Interrupt prueft mech_op_holding zuerst und
                 * regelt danach nicht mehr; update_measuring schaltet ab. */
                inst->mech_op_holding = false;
                inst->mech_op_failed = true;
            }
            else
            {
                STEP_RESPONSE_ABORT(&inst->step, STEP_ABORT_USER);
            }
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
            inst->motion_missed_ack = inst->scheduler.tasks[STEP_TASK_MOTION].missed_deadlines;
            inst->motion_wcet_ack = inst->scheduler.tasks[STEP_TASK_MOTION].wcet_overruns;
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
            COMM_SET_STREAMING(on);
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

    COMM_CONFIG_SERVICE_PROCESS(NULL);

    while (COMM_READ_LINE(line, sizeof(line)))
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
    inst->motion_missed_ack = 0U;
    inst->motion_wcet_ack = 0U;
    inst->sysid_mode = false;
    inst->stream_after_step = true;
    memset(&inst->motion, 0, sizeof(inst->motion));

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
    SYSID_INIT(&inst->sysid);
    if (!MOTION_CONTROLLER_INIT(&inst->motion))
    {
        return false;
    }

    if (!COMM_INIT())
    {
        Error_Handler(ERROR_UART_INIT);
        return false;
    }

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
            .period_ticks = SUPERVISOR_PERIOD_TICKS,
            .response_deadline_ticks = SUPERVISOR_PERIOD_TICKS,
            .wcet_budget_ticks = SUPERVISOR_WCET_BUDGET_TICKS,
            .initial_sequence = 0U,
        };
        const task_scheduler_task_config_t motion_task = {
            .run = step_motion_task,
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
            (TASK_SCHEDULER_REGISTER(&inst->scheduler, &motion_task, DWT->CYCCNT) != TASK_SCHEDULER_OK) ||
            (TASK_SCHEDULER_REGISTER(&inst->scheduler, &telemetry_task, DWT->CYCCNT) != TASK_SCHEDULER_OK))
        {
            Error_Handler(ERROR_CONTROLLER_INIT);
            return false;
        }
    }

    MOTION_IRQ_INIT(step_motion_irq, inst);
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
        (inst->scheduler.tasks[STEP_TASK_SUPERVISOR].wcet_overruns != inst->supervisor_wcet_ack) ||
        (inst->scheduler.tasks[STEP_TASK_MOTION].missed_deadlines != inst->motion_missed_ack) ||
        (inst->scheduler.tasks[STEP_TASK_MOTION].wcet_overruns != inst->motion_wcet_ack))
    {
        enter_error(inst);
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
            enter_error(inst);
            break;
    }
    step_record_loop_time(inst, loop_start);
}
