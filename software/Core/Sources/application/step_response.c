/*
 * step_response.c
 *
 * Sprungantwort-Messung fuer die Reglerauslegung, siehe step_response.h.
 *
 * Erzeugung und Aufzeichnung laufen im Sample-Hook des Stromreglers
 * (TIM4-ISR, 10 kHz). Der Hook setzt den neuen Sollwert nach der PI-Berechnung;
 * er wirkt damit ab dem naechsten Regeltakt, also genau ab der naechsten
 * Fenstergrenze. Im Sample steht der Sollwert, der waehrend des Fensters
 * tatsaechlich wirksam war.
 */

#include "application/step_response.h"

#include <stddef.h>
#include <stdio.h>

#include "common/error_handler.h"
#include "hardware/adc_acquisition.h"
#include "hardware/pwm.h"
#include "comm/comm.h"

#define STEP_DUMP_LINE_CAPACITY 96U
#define STEP_US_PER_TICK        (1000000U / CURRENT_CONTROLLER_SAMPLE_RATE_HZ)

static step_sample_t step_buffer[STEP_RESPONSE_MAX_SAMPLES];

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

/* Mittelwert mit Rundung zur naechsten ganzen Zahl (auch fuer negative Summen). */
static int32_t rounded_mean(int32_t sum, uint32_t n)
{
    const int32_t half = (int32_t)(n / 2U);
    return (sum >= 0) ? ((sum + half) / (int32_t)n) : ((sum - half) / (int32_t)n);
}

static int32_t abs_i32(int32_t v)
{
    return (v < 0) ? -v : v;
}

/* Sollwert an den Stromregler geben; wirkt ab dem naechsten Regeltakt. */
static void apply_command(step_response_t *inst, int32_t value)
{
    inst->command = value;

    if (inst->cfg.type == STEP_TYPE_VOLTAGE)
    {
        CURRENT_CONTROLLER_SET_OPEN_LOOP(inst->current, true, value);
    }
    else
    {
        CURRENT_CONTROLLER_SET_CURRENT_INT_32(inst->current, value);
    }
}

static void reset_window(step_response_t *inst)
{
    inst->window_count = 0U;
    inst->acc_current = 0;
    inst->acc_duty = 0;
    inst->acc_angle = 0U;
}

static void finish(step_response_t *inst, step_state_t state, step_abort_reason_t reason)
{
    apply_command(inst, 0);
    inst->abort_reason = reason;
    inst->state = state;
}

static void step_sample_hook(void *context, const current_controller_sample_t *s)
{
    step_response_t *inst = (step_response_t *)context;
    const step_state_t state = inst->state;

    if ((state != STEP_STATE_SETTLING) && (state != STEP_STATE_RECORDING))
    {
        return;
    }

    if (!s->enabled)
    {
        /* Regler hat sich selbst abgeschaltet (Supervisor-Pruefung). */
        finish(inst, STEP_STATE_ABORTED, STEP_ABORT_SUPERVISOR);
        return;
    }

    if (state == STEP_STATE_SETTLING)
    {
        if (inst->settle_left > 0U)
        {
            inst->settle_left--;
            return;
        }
        reset_window(inst);
        inst->state = STEP_STATE_RECORDING;
        /* Dieses Sample gehoert schon zum ersten Fenster. */
    }

    inst->acc_current += s->raw_mA;
    inst->acc_duty += s->output;
    inst->acc_angle += adc_regular[ADC_REG_ANALOG_A];
    inst->window_count++;

    if (inst->window_count < inst->cfg.decimation)
    {
        return;
    }

    {
        const uint32_t n = inst->window_count;
        step_sample_t *dst = &step_buffer[inst->count];

        dst->command = clamp_i16(inst->command);
        dst->current_mA = clamp_i16(rounded_mean(inst->acc_current, n));
        dst->duty = clamp_i16(rounded_mean(inst->acc_duty, n));
        dst->angle_raw_x8 = clamp_i16((int32_t)(((inst->acc_angle * 8U) + (n / 2U)) / n));
    }

    reset_window(inst);
    inst->count++;

    if (inst->count >= inst->cfg.samples)
    {
        finish(inst, STEP_STATE_DONE, STEP_ABORT_NONE);
    }
    else if (inst->count == inst->cfg.pretrigger)
    {
        apply_command(inst, inst->cfg.base + inst->cfg.step);
    }
}

const char *STEP_RESPONSE_TYPE_NAME(step_type_t type)
{
    switch (type)
    {
        case STEP_TYPE_VOLTAGE:    return "VOLT";
        case STEP_TYPE_CURRENT:    return "CUR";
        case STEP_TYPE_MECHANICAL: return "MECH";
        default:                   return "?";
    }
}

static const char *abort_reason_name(step_abort_reason_t reason)
{
    switch (reason)
    {
        case STEP_ABORT_NONE:       return "OK";
        case STEP_ABORT_USER:       return "ABORTED_USER";
        case STEP_ABORT_SUPERVISOR: return "ABORTED_SUPERVISOR";
        case STEP_ABORT_ANGLE:      return "ABORTED_ANGLE";
        case STEP_ABORT_SENSOR:     return "ABORTED_SENSOR";
        default:                    return "ABORTED";
    }
}

void STEP_RESPONSE_INIT(step_response_t *inst, current_controller_t *current)
{
    if (inst == NULL)
    {
        return;
    }

    inst->current = current;
    inst->state = STEP_STATE_IDLE;
    inst->abort_reason = STEP_ABORT_NONE;
    inst->count = 0U;
    inst->command = 0;
    inst->dump_active = false;
    inst->dump_phase = 0U;
    inst->dump_index = 0U;
    inst->dump_sensor = NULL;
    reset_window(inst);

    CURRENT_CONTROLLER_SET_SAMPLE_HOOK(current, step_sample_hook, inst);
}

const char *STEP_RESPONSE_VALIDATE(const step_response_config_t *cfg)
{
    int32_t limit;

    if (cfg == NULL)
    {
        return "no config";
    }
    if ((cfg->decimation == 0U) || (cfg->decimation > STEP_RESPONSE_MAX_DECIMATION))
    {
        return "decimation out of range";
    }
    if ((cfg->samples < 2U) || (cfg->samples > STEP_RESPONSE_MAX_SAMPLES))
    {
        return "samples out of range";
    }
    if ((cfg->pretrigger == 0U) || (cfg->pretrigger >= cfg->samples))
    {
        return "pretrigger must be 1..samples-1";
    }
    if (cfg->settle_ms > STEP_RESPONSE_MAX_SETTLE_MS)
    {
        return "settle_ms out of range";
    }

    switch (cfg->type)
    {
        case STEP_TYPE_VOLTAGE:
            limit = STEP_RESPONSE_MAX_DUTY;
            break;
        case STEP_TYPE_CURRENT:
        case STEP_TYPE_MECHANICAL:
            limit = STEP_RESPONSE_MAX_CURRENT_MA;
            break;
        default:
            return "unknown type";
    }

    if ((abs_i32(cfg->base) > limit) || (abs_i32(cfg->step) > (2 * limit)) ||
        (abs_i32(cfg->base + cfg->step) > limit))
    {
        return "base/step exceed limit";
    }

    return NULL;
}

bool STEP_RESPONSE_START(step_response_t *inst,
                         const step_response_config_t *cfg,
                         const sensor_data_t *sensors)
{
    uint32_t primask;

    if ((inst == NULL) || (inst->current == NULL) || (sensors == NULL) ||
        (STEP_RESPONSE_VALIDATE(cfg) != NULL) || STEP_RESPONSE_IS_ACTIVE(inst))
    {
        return false;
    }

    primask = __get_PRIMASK();
    __disable_irq();

    inst->state = STEP_STATE_IDLE;
    inst->cfg = *cfg;
    inst->abort_reason = STEP_ABORT_NONE;
    inst->count = 0U;
    inst->settle_left = (cfg->settle_ms * CURRENT_CONTROLLER_SAMPLE_RATE_HZ) / 1000U;
    reset_window(inst);

    inst->start_tick = HAL_GetTick();
    inst->vbus_start_mV = sensors->vbus_mV;
    inst->vbus_end_mV = sensors->vbus_mV;
    inst->angle_start_mdeg = sensors->angle_mdeg;
    inst->angle_end_mdeg = sensors->angle_mdeg;
    inst->mosfet_temperature_mC = sensors->mosfet_temperature_mC;

    if (cfg->type == STEP_TYPE_VOLTAGE)
    {
        CURRENT_CONTROLLER_SET_CURRENT_INT_32(inst->current, 0);
    }
    else
    {
        CURRENT_CONTROLLER_SET_OPEN_LOOP(inst->current, false, 0);
    }
    apply_command(inst, cfg->base);
    CURRENT_CONTROLLER_ENABLE(inst->current, true);

    if (inst->current->enable)
    {
        inst->state = STEP_STATE_SETTLING;
    }

    __set_PRIMASK(primask);

    if (inst->state != STEP_STATE_SETTLING)
    {
        CURRENT_CONTROLLER_SET_OPEN_LOOP(inst->current, false, 0);
        CURRENT_CONTROLLER_SET_CURRENT_INT_32(inst->current, 0);
        return false;
    }

    return true;
}

void STEP_RESPONSE_ABORT(step_response_t *inst, step_abort_reason_t reason)
{
    uint32_t primask;

    if (inst == NULL)
    {
        return;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    if ((inst->state == STEP_STATE_SETTLING) || (inst->state == STEP_STATE_RECORDING))
    {
        finish(inst, STEP_STATE_ABORTED, reason);
    }
    __set_PRIMASK(primask);
}

bool STEP_RESPONSE_IS_ACTIVE(const step_response_t *inst)
{
    return (inst != NULL) &&
           ((inst->state == STEP_STATE_SETTLING) || (inst->state == STEP_STATE_RECORDING));
}

bool STEP_RESPONSE_IS_FINISHED(const step_response_t *inst)
{
    return (inst != NULL) &&
           ((inst->state == STEP_STATE_DONE) || (inst->state == STEP_STATE_ABORTED));
}

bool STEP_RESPONSE_DUMP(step_response_t *inst,
                        const sensor_controller_t *sensor,
                        const sensor_data_t *sensors_end)
{
    if ((inst == NULL) || (sensor == NULL) ||
        !STEP_RESPONSE_IS_FINISHED(inst) || inst->dump_active)
    {
        return false;
    }

    if (sensors_end != NULL)
    {
        inst->vbus_end_mV = sensors_end->vbus_mV;
        inst->angle_end_mdeg = sensors_end->angle_mdeg;
    }
    inst->dump_sensor = sensor;
    inst->dump_phase = 0U;
    inst->dump_index = 0U;
    inst->dump_active = true;
    return true;
}

bool STEP_RESPONSE_DUMP_UPDATE(step_response_t *inst)
{
    char line[STEP_DUMP_LINE_CAPACITY];
    const step_response_config_t *c;
    const uint32_t ts_us = (inst != NULL)
                               ? (inst->cfg.decimation * STEP_US_PER_TICK)
                               : 0U;
    int length = 0;

    if ((inst == NULL) || !inst->dump_active)
    {
        return false;
    }

    c = &inst->cfg;
    if ((inst->dump_phase == 16U) && (inst->dump_index >= inst->count))
    {
        inst->dump_phase = 17U;
    }

    switch (inst->dump_phase)
    {
        case 0U: length = snprintf(line, sizeof(line), "#STEP_BEGIN\r\n"); break;
        case 1U:
            length = snprintf(line, sizeof(line), "#type=%s\r\n",
                              ((c->type == STEP_TYPE_MECHANICAL) && (c->op_setpoint_mdeg != 0))
                                  ? "MECH_OP" : STEP_RESPONSE_TYPE_NAME(c->type));
            break;
        case 2U: length = snprintf(line, sizeof(line), "#status=%s\r\n", abort_reason_name(inst->abort_reason)); break;
        case 3U:
            length = snprintf(line, sizeof(line), "#command_unit=%s\r\n",
                              (c->type == STEP_TYPE_VOLTAGE) ? "duty" : "mA");
            break;
        case 4U: length = snprintf(line, sizeof(line), "#base=%ld\r\n#step=%ld\r\n", (long)c->base, (long)c->step); break;
        case 5U:
            length = snprintf(line, sizeof(line), "#base_rate_hz=%lu\r\n#decimation=%lu\r\n#ts_us=%lu\r\n",
                              (unsigned long)CURRENT_CONTROLLER_SAMPLE_RATE_HZ,
                              (unsigned long)c->decimation, (unsigned long)ts_us);
            break;
        case 6U:
            length = snprintf(line, sizeof(line), "#pretrigger=%lu\r\n#samples=%lu\r\n#settle_ms=%lu\r\n",
                              (unsigned long)c->pretrigger, (unsigned long)inst->count,
                              (unsigned long)c->settle_ms);
            break;
        case 7U:
            length = snprintf(line, sizeof(line), "#pwm_arr=%lu\r\n#duty_limit=%ld\r\n",
                              (unsigned long)PWM_ARR, (long)OUTPUT_LIMIT);
            break;
        case 8U:
            length = snprintf(line, sizeof(line), "#current_kp_q16=%ld\r\n#current_ki_ts_q16=%ld\r\n",
                              (long)inst->current->pi.kp, (long)inst->current->pi.ki);
            break;
        case 9U:
            length = snprintf(line, sizeof(line), "#current_feedback_filter=fir_0.5_0.5\r\n#op_setpoint_mdeg=%ld\r\n",
                              (long)c->op_setpoint_mdeg);
            break;
        case 10U:
            length = snprintf(line, sizeof(line), "#vbus_start_mV=%ld\r\n#vbus_end_mV=%ld\r\n",
                              (long)inst->vbus_start_mV, (long)inst->vbus_end_mV);
            break;
        case 11U:
            length = snprintf(line, sizeof(line), "#angle_start_mdeg=%ld\r\n#angle_end_mdeg=%ld\r\n",
                              (long)inst->angle_start_mdeg, (long)inst->angle_end_mdeg);
            break;
        case 12U:
            length = snprintf(line, sizeof(line), "#mosfet_temperature_mC=%ld\r\n#start_tick_ms=%lu\r\n",
                              (long)inst->mosfet_temperature_mC, (unsigned long)inst->start_tick);
            break;
        case 13U: length = snprintf(line, sizeof(line), "index,t_us,command,current_mA,duty,angle_mdeg\r\n"); break;
        case 14U:
            if (inst->dump_index < inst->count)
            {
                const step_sample_t *sample = &step_buffer[inst->dump_index];
                const int32_t time_us =
                    ((int32_t)inst->dump_index - (int32_t)c->pretrigger) * (int32_t)ts_us;
                length = snprintf(line, sizeof(line), "%lu,%ld,%d,%d,%d,%ld\r\n",
                                  (unsigned long)inst->dump_index, (long)time_us,
                                  (int)sample->command, (int)sample->current_mA,
                                  (int)sample->duty,
                                  (long)SENSOR_CONTROLLER_ANGLE_RAW_X8_TO_MDEG(
                                      inst->dump_sensor, sample->angle_raw_x8));
            }
            else
            {
                inst->dump_phase = 15U;
                length = snprintf(line, sizeof(line), "#STEP_END\r\n");
            }
            break;
        case 15U: length = snprintf(line, sizeof(line), "#STEP_END\r\n"); break;
        default:
            inst->dump_active = false;
            inst->state = STEP_STATE_IDLE;
            return false;
    }

    if ((length <= 0) || ((size_t)length >= sizeof(line)))
    {
        inst->dump_active = false;
        inst->state = STEP_STATE_IDLE;
        Error_Handler(ERROR_UART_COMMUNICATION);
        return false;
    }
    if (!COMM_TRY_WRITE(line, (size_t)length))
    {
        return true;
    }

    if (inst->dump_phase == 14U)
    {
        inst->dump_index++;
    }
    else if (inst->dump_phase == 15U)
    {
        inst->dump_active = false;
        inst->state = STEP_STATE_IDLE;
        return false;
    }
    else
    {
        inst->dump_phase++;
    }
    return true;
}

void *STEP_RESPONSE_SHARED_BUFFER(uint32_t *size_bytes)
{
    if (size_bytes != NULL)
    {
        *size_bytes = (uint32_t)sizeof(step_buffer);
    }
    return step_buffer;
}

bool STEP_RESPONSE_IS_DUMPING(const step_response_t *inst)
{
    return (inst != NULL) && inst->dump_active;
}
