/*
 * sysid.c
 *
 * Systemidentifikation im geschlossenen Kreis, siehe sysid.h.
 * SYSID_UPDATE laeuft im Motion-Interrupt (MOTION_FS_HZ), Start, Abbruch und
 * Ausgabe im Vordergrund; der Puffer wird mit dem Sprungantwort-Recorder
 * geteilt. SYSID_START setzt den Zustand zuletzt (HOLD), erst dann greift
 * der Interrupt auf die Konfiguration zu.
 */

#include "application/sysid.h"

#include <stddef.h>
#include <stdio.h>

#include "application/step_response.h"
#include "config/step_response_config.h"
#include "application/sysid_multisine_table.h"
#include "config/controller_gains_config.h"
#include "config/timing_config.h"
#include "common/error_handler.h"
#include "comm/comm.h"

#if SYSID_MULTISINE_FS_HZ != MOTION_FS_HZ
#error "sysid_multisine_table.h was generated for another rate: tools/gen_multisine.py --fs"
#endif

#define SYSID_DUMP_LINE_CAPACITY 96U

static int16_t clamp_i16(int32_t v)
{
    if (v > INT16_MAX)
    {
        return INT16_MAX;
    }
    if (v < INT16_MIN)
    {
        return INT16_MIN;
    }
    return (int16_t)v;
}

static int32_t abs_i32(int32_t v)
{
    return (v < 0) ? -v : v;
}

static const char *abort_reason_name(sysid_abort_reason_t reason)
{
    switch (reason)
    {
        case SYSID_ABORT_NONE:       return "OK";
        case SYSID_ABORT_USER:       return "ABORTED_USER";
        case SYSID_ABORT_SUPERVISOR: return "ABORTED_SUPERVISOR";
        case SYSID_ABORT_ANGLE:      return "ABORTED_ANGLE";
        case SYSID_ABORT_SENSOR:     return "ABORTED_SENSOR";
        default:                     return "ABORTED";
    }
}

static int32_t excitation_mA(const sysid_t *inst)
{
    const int32_t v = (int32_t)sysid_multisine_table[inst->phase] * inst->cfg.amplitude_mA;
    /* /32767 mit Rundung */
    return (v >= 0) ? ((v + 16383) / 32767) : ((v - 16383) / 32767);
}

void SYSID_INIT(sysid_t *inst)
{
    uint32_t bytes = 0U;

    if (inst == NULL)
    {
        return;
    }
    inst->buffer = (sysid_sample_t *)STEP_RESPONSE_SHARED_BUFFER(&bytes);
    inst->capacity = bytes / (uint32_t)sizeof(sysid_sample_t);
    inst->state = SYSID_STATE_IDLE;
    inst->abort_reason = SYSID_ABORT_NONE;
    inst->count = 0U;
    inst->dump_active = false;
}

const char *SYSID_VALIDATE(const sysid_t *inst, const sysid_config_t *cfg)
{
    if ((inst == NULL) || (cfg == NULL))
    {
        return "no config";
    }
    if ((cfg->amplitude_mA <= 0) || (cfg->amplitude_mA > SYSID_MAX_AMPLITUDE_MA))
    {
        return "amplitude out of range";
    }
    if ((cfg->periods == 0U) || (cfg->periods > SYSID_MAX_PERIODS) ||
        ((cfg->periods * SYSID_MULTISINE_PERIOD) > inst->capacity))
    {
        return "periods out of range (buffer)";
    }
    if (cfg->hold_ms > SYSID_MAX_HOLD_MS)
    {
        return "hold_ms out of range";
    }
    if ((cfg->max_deviation_mdeg <= 0) || (cfg->max_deviation_mdeg > INT16_MAX))
    {
        return "max_deviation out of range";
    }
    return NULL;
}

bool SYSID_START(sysid_t *inst, const sysid_config_t *cfg, const sensor_data_t *sensors)
{
    if ((sensors == NULL) || (SYSID_VALIDATE(inst, cfg) != NULL) || SYSID_IS_ACTIVE(inst) ||
        inst->dump_active)
    {
        return false;
    }

    inst->cfg = *cfg;
    inst->abort_reason = SYSID_ABORT_NONE;
    inst->count = 0U;
    inst->command_min_mA = INT32_MAX;
    inst->command_max_mA = INT32_MIN;
    inst->command_nonpositive_count = 0U;
    inst->command_clamped_count = 0U;
    inst->phase = 0U;
    inst->hold_left = (cfg->hold_ms * MOTION_FS_HZ) / 1000U;
    inst->settle_left = SYSID_MULTISINE_PERIOD;
    inst->vbus_mV = sensors->vbus_mV;
    inst->mosfet_temperature_mC = sensors->mosfet_temperature_mC;
    __asm__ volatile ("" ::: "memory");
    inst->state = SYSID_STATE_HOLD;
    return true;
}

int32_t SYSID_UPDATE(sysid_t *inst,
                     const sensor_data_t *sensors,
                     int32_t controller_mA,
                     bool at_setpoint)
{
    int32_t r;
    int32_t command;
    int32_t deviation;

    if ((inst == NULL) || (sensors == NULL) || !SYSID_IS_ACTIVE(inst))
    {
        return controller_mA;
    }

    if (inst->state == SYSID_STATE_HOLD)
    {
        if (!at_setpoint)
        {
            inst->hold_left = (inst->cfg.hold_ms * MOTION_FS_HZ) / 1000U;
            return controller_mA;
        }
        if (inst->hold_left > 0U)
        {
            inst->hold_left--;
            return controller_mA;
        }
        inst->state = SYSID_STATE_SETTLE;
        inst->phase = 0U;
    }

    deviation = sensors->angle_raw_mdeg - inst->cfg.setpoint_mdeg;
    if (abs_i32(deviation) > inst->cfg.max_deviation_mdeg)
    {
        SYSID_ABORT(inst, SYSID_ABORT_ANGLE);
        return controller_mA;
    }

    r = excitation_mA(inst);

    /* Einseitiger Strom: Der Stromsollwert (Regler + Anregung) darf SYSID_MIN_COMMAND_MA
     * nicht unterschreiten, damit die Spulenkraft nie das Vorzeichen wechselt
     * (Lose am Nulldurchgang, Aufgabe 1b). Aufgezeichnet wird der begrenzte Wert,
     * die Zahl der Eingriffe steht im Kopf der Ausgabe (command_clamped). */
    command = controller_mA + r;
    if (command < SYSID_MIN_COMMAND_MA)
    {
        command = SYSID_MIN_COMMAND_MA;
        if (inst->state == SYSID_STATE_RECORD)
        {
            inst->command_clamped_count++;
        }
    }

    if (inst->state == SYSID_STATE_SETTLE)
    {
        if (inst->settle_left > 0U)
        {
            inst->settle_left--;
        }
        if (inst->settle_left == 0U)
        {
            inst->state = SYSID_STATE_RECORD;
        }
    }
    else /* RECORD */
    {
        sysid_sample_t *dst = &inst->buffer[inst->count];

        dst->excitation_mA = clamp_i16(r);
        dst->command_mA = clamp_i16(command);
        dst->current_mA = clamp_i16(sensors->current_mA);
        dst->angle_raw_mdeg = clamp_i16(deviation);
        if (command < inst->command_min_mA)
        {
            inst->command_min_mA = command;
        }
        if (command > inst->command_max_mA)
        {
            inst->command_max_mA = command;
        }
        if (command <= 0)
        {
            inst->command_nonpositive_count++;
        }
        inst->count++;
        if (inst->count >= (inst->cfg.periods * SYSID_MULTISINE_PERIOD))
        {
            inst->state = SYSID_STATE_DONE;
        }
    }

    inst->phase = (inst->phase + 1U) % SYSID_MULTISINE_PERIOD;
    return command;
}

void SYSID_ABORT(sysid_t *inst, sysid_abort_reason_t reason)
{
    if (SYSID_IS_ACTIVE(inst))
    {
        inst->abort_reason = reason;
        inst->state = SYSID_STATE_ABORTED;
    }
}

bool SYSID_IS_ACTIVE(const sysid_t *inst)
{
    return (inst != NULL) &&
           ((inst->state == SYSID_STATE_HOLD) || (inst->state == SYSID_STATE_SETTLE) ||
            (inst->state == SYSID_STATE_RECORD));
}

bool SYSID_IS_FINISHED(const sysid_t *inst)
{
    return (inst != NULL) &&
           ((inst->state == SYSID_STATE_DONE) || (inst->state == SYSID_STATE_ABORTED));
}

bool SYSID_DUMP(sysid_t *inst)
{
    if (!SYSID_IS_FINISHED(inst) || inst->dump_active)
    {
        return false;
    }
    inst->dump_phase = 0U;
    inst->dump_index = 0U;
    inst->dump_active = true;
    return true;
}

bool SYSID_DUMP_UPDATE(sysid_t *inst)
{
    char line[SYSID_DUMP_LINE_CAPACITY];
    const sysid_config_t *c;
    int length = 0;
    bool last = false;

    if ((inst == NULL) || !inst->dump_active)
    {
        return false;
    }
    c = &inst->cfg;

    switch (inst->dump_phase)
    {
        case 0U: length = snprintf(line, sizeof(line), "#SYSID_BEGIN\r\n#type=SYSID\r\n"); break;
        case 1U: length = snprintf(line, sizeof(line), "#status=%s\r\n", abort_reason_name(inst->abort_reason)); break;
        case 2U:
            length = snprintf(line, sizeof(line), "#fs_hz=%lu\r\n#obs_fs_hz=%lu\r\n#period=%lu\r\n#periods=%lu\r\n",
                              (unsigned long)MOTION_FS_HZ, (unsigned long)MOTION_OBS_FS_HZ,
                              (unsigned long)SYSID_MULTISINE_PERIOD, (unsigned long)c->periods);
            break;
        case 3U:
            length = snprintf(line, sizeof(line), "#setpoint_mdeg=%ld\r\n#amplitude_mA=%ld\r\n#hold_ms=%lu\r\n",
                              (long)c->setpoint_mdeg, (long)c->amplitude_mA, (unsigned long)c->hold_ms);
            break;
        case 4U:
            length = snprintf(line, sizeof(line), "#kp_i_q16=%ld\r\n#kd_q16=%ld\r\n",
                              (long)inst->stiffness_kp_q16, (long)inst->damping_kp_q16);
            break;
        case 5U:
            length = snprintf(line, sizeof(line), "#feedforward_mA=%ld\r\n#obs_delay_samples=%d\r\n",
                              (long)inst->feedforward_mA, (int)MOTION_OBS_DELAY_SAMPLES);
            break;
        case 6U:
            length = snprintf(line, sizeof(line), "#vbus_mV=%ld\r\n#mosfet_temperature_mC=%ld\r\n",
                              (long)inst->vbus_mV, (long)inst->mosfet_temperature_mC);
            break;
        case 7U:
            /* Nulldurchgang des Stromsollwerts (nur sinnvoll, wenn aufgezeichnet wurde) */
            if (inst->count > 0U)
            {
                length = snprintf(line, sizeof(line),
                                  "#command_min_mA=%ld\r\n#command_max_mA=%ld\r\n#zero_crossing=%d\r\n",
                                  (long)inst->command_min_mA, (long)inst->command_max_mA,
                                  (inst->command_nonpositive_count > 0U) ? 1 : 0);
            }
            else
            {
                length = snprintf(line, sizeof(line), "#zero_crossing=0\r\n");
            }
            break;
        case 8U:
            length = snprintf(line, sizeof(line), "#command_clamped=%lu\r\n#min_command_mA=%ld\r\n",
                              (unsigned long)inst->command_clamped_count, (long)SYSID_MIN_COMMAND_MA);
            break;
        case 9U:
            length = snprintf(line, sizeof(line),
                              "index,r_mA,i_cmd_mA,i_meas_mA,angle_raw_mdeg\r\n");
            break;
        case 10U:
            if (inst->dump_index < inst->count)
            {
                const sysid_sample_t *s = &inst->buffer[inst->dump_index];
                length = snprintf(line, sizeof(line), "%lu,%d,%d,%d,%d\r\n",
                                  (unsigned long)inst->dump_index, (int)s->excitation_mA,
                                  (int)s->command_mA, (int)s->current_mA,
                                  (int)s->angle_raw_mdeg);
            }
            else
            {
                length = snprintf(line, sizeof(line), "#SYSID_END\r\n");
                last = true;
            }
            break;
        default:
            inst->dump_active = false;
            inst->state = SYSID_STATE_IDLE;
            return false;
    }

    if ((length <= 0) || ((size_t)length >= sizeof(line)))
    {
        inst->dump_active = false;
        inst->state = SYSID_STATE_IDLE;
        Error_Handler(ERROR_UART_COMMUNICATION);
        return false;
    }
    if (!COMM_TRY_WRITE(line, (size_t)length))
    {
        return true;
    }

    if (last)
    {
        inst->dump_active = false;
        inst->state = SYSID_STATE_IDLE;
        return false;
    }
    if (inst->dump_phase == 10U)
    {
        inst->dump_index++;
    }
    else
    {
        inst->dump_phase++;
    }
    return true;
}

bool SYSID_IS_DUMPING(const sysid_t *inst)
{
    return (inst != NULL) && inst->dump_active;
}
