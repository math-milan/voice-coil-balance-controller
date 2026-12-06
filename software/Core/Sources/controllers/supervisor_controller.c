#include "controllers/supervisor_controller.h"

#include <stddef.h>

#define SUPERVISOR_ANGLE_CENTER_MDEG     ((SUPERVISOR_MIN_ANGLE_MDEG + SUPERVISOR_MAX_ANGLE_MDEG) / 2)

/* Geschwindigkeit in Richtung der naechstgelegenen Grenze (>0 = nach aussen). */
static int32_t outward_velocity_mdps(int32_t angle_mdeg, int32_t velocity_mdps)
{
    return (angle_mdeg < SUPERVISOR_ANGLE_CENTER_MDEG) ? -velocity_mdps
                                                       : velocity_mdps;
}

static void limit_stall_restart(supervisor_controller_t *inst,
                                int32_t angle_mdeg,
                                uint32_t now)
{
    inst->limit_stall_active = true;
    inst->limit_stall_start_tick = now;
    inst->limit_stall_start_angle_mdeg = angle_mdeg;
    inst->limit_stall_current_sum_mA = 0U;
    inst->limit_stall_samples = 0U;
}

/*
 * Haengen am Anschlag: ausserhalb [MIN, MAX], Antrieb aktiv und ueber ein
 * Zeitfenster kein ausreichender Netto-Fortschritt nach innen.
 * Liefert true, wenn ein Fenster ohne Fortschritt abgelaufen ist.
 */
static bool limit_stall_update(supervisor_controller_t *inst,
                               const sensor_data_t *data)
{
    const uint32_t now = HAL_GetTick();
    int32_t angle;
    int32_t current;
    int32_t progress;
    uint32_t mean_current;

    if ((data == NULL) || !inst->drive_active ||
        !data->angle_valid || !data->current_valid ||
        ((data->angle_mdeg >= SUPERVISOR_MIN_ANGLE_MDEG) &&
         (data->angle_mdeg <= SUPERVISOR_MAX_ANGLE_MDEG)))
    {
        inst->limit_stall_active = false;
        return false;
    }

    angle = data->angle_mdeg;
    if (!inst->limit_stall_active)
    {
        limit_stall_restart(inst, angle, now);
        return false;
    }

    current = data->current_mA;
    if (current < 0)
    {
        current = -current;
    }
    inst->limit_stall_current_sum_mA += (uint32_t)current;
    inst->limit_stall_samples++;

    if ((now - inst->limit_stall_start_tick) < SUPERVISOR_LIMIT_STALL_TIME_MS)
    {
        return false;
    }

    /* Fortschritt nach innen (>0 = Richtung erlaubter Bereich). */
    progress = (angle < SUPERVISOR_MIN_ANGLE_MDEG)
                   ? (angle - inst->limit_stall_start_angle_mdeg)
                   : (inst->limit_stall_start_angle_mdeg - angle);
    mean_current = inst->limit_stall_current_sum_mA / inst->limit_stall_samples;

    if ((mean_current >= (uint32_t)SUPERVISOR_LIMIT_CURRENT_MA) &&
        (progress < SUPERVISOR_LIMIT_MIN_PROGRESS_MDEG))
    {
        return true;
    }

    /* Fortschritt vorhanden oder Antrieb passiv: neues Fenster beginnen. */
    limit_stall_restart(inst, angle, now);
    return false;
}

static uint32_t evaluate_regular_events(const sensor_data_t *data)
{
    uint32_t events = SUPERVISOR_EVENT_NONE;

    if (data == NULL)
    {
        return SUPERVISOR_EVENT_SENSOR_DATA_MISSING;
    }

#if SUPERVISOR_REQUIRE_CURRENT_VALID || (SUPERVISOR_MAX_ABS_CURRENT_MA > 0)
    if (!data->current_valid)
    {
        events |= SUPERVISOR_EVENT_CURRENT_INVALID;
    }
#endif

#if SUPERVISOR_REQUIRE_VBUS_VALID || \
    (SUPERVISOR_MIN_VBUS_MV > 0) || (SUPERVISOR_MAX_VBUS_MV > 0)
    if (!data->vbus_valid)
    {
        events |= SUPERVISOR_EVENT_VBUS_INVALID;
    }
#endif
#if SUPERVISOR_MIN_VBUS_MV > 0
    if (data->vbus_valid && (data->vbus_mV < SUPERVISOR_MIN_VBUS_MV))
    {
        events |= SUPERVISOR_EVENT_VBUS_UNDERVOLTAGE;
    }
#endif
#if SUPERVISOR_MAX_VBUS_MV > 0
    if (data->vbus_valid && (data->vbus_mV > SUPERVISOR_MAX_VBUS_MV))
    {
        events |= SUPERVISOR_EVENT_VBUS_OVERVOLTAGE;
    }
#endif

#if SUPERVISOR_REQUIRE_MOSFET_TEMPERATURE_VALID || \
    (SUPERVISOR_MAX_MOSFET_TEMP_MC > 0)
    if (!data->mosfet_temperature_valid)
    {
        events |= SUPERVISOR_EVENT_MOSFET_TEMPERATURE_INVALID;
    }
#endif
#if SUPERVISOR_MAX_MOSFET_TEMP_MC > 0
    if (data->mosfet_temperature_valid &&
        (data->mosfet_temperature_mC > SUPERVISOR_MAX_MOSFET_TEMP_MC))
    {
        events |= SUPERVISOR_EVENT_MOSFET_OVERTEMPERATURE;
    }
#endif

#if SUPERVISOR_REQUIRE_PT1000_VALID || (SUPERVISOR_MAX_PT1000_TEMP_CDEG > 0)
    if (!data->pt1000_valid)
    {
        events |= SUPERVISOR_EVENT_PT1000_INVALID;
    }
#endif
#if SUPERVISOR_MAX_PT1000_TEMP_CDEG > 0
    if (data->pt1000_valid &&
        (data->pt1000_temperature_cdeg > SUPERVISOR_MAX_PT1000_TEMP_CDEG))
    {
        events |= SUPERVISOR_EVENT_PT1000_OVERTEMPERATURE;
    }
#endif

#if SUPERVISOR_REQUIRE_ANGLE_VALID
    if (!data->angle_valid)
    {
        events |= SUPERVISOR_EVENT_ANGLE_INVALID;
    }
#endif

#if SUPERVISOR_ANGLE_SOURCE == 0 || SUPERVISOR_ANGLE_SOURCE == 2
    /* Nur Bewegung von der Grenze weg (nach aussen) ist ein Fehler. */
    if (data->angle_valid &&
        (outward_velocity_mdps(data->angle_mdeg, data->angle_velocity_mdps) >
         SUPERVISOR_MAX_ABS_VELOCITY_MDPS) &&
        ((data->angle_mdeg < SUPERVISOR_MIN_ANGLE_MDEG) ||
         (data->angle_mdeg > SUPERVISOR_MAX_ANGLE_MDEG)))
    {
        events |= SUPERVISOR_EVENT_ANGLE_VELOCITY_TOO_HIGH;
    }
#endif

#if SUPERVISOR_ANGLE_SOURCE == 1 || SUPERVISOR_ANGLE_SOURCE == 2
    if (!data->encoder1_valid)
    {
        events |= SUPERVISOR_EVENT_ANGLE_INVALID;
    }
#endif

    return events;
}

static uint32_t evaluate_current_events(const sensor_data_t *data)
{
    uint32_t events = SUPERVISOR_EVENT_NONE;

    if (data == NULL)
    {
        return SUPERVISOR_EVENT_SENSOR_DATA_MISSING;
    }

#if SUPERVISOR_MAX_ABS_CURRENT_MA > 0
    if (data->current_valid &&
        ((data->current_mA > SUPERVISOR_MAX_ABS_CURRENT_MA) ||
         (data->current_mA < -SUPERVISOR_MAX_ABS_CURRENT_MA)))
    {
        events |= SUPERVISOR_EVENT_OVERCURRENT;
    }
#endif

    if (data->ov_irq_flag)
    {
        events |= SUPERVISOR_EVENT_VBUS_OVERVOLTAGE;
    }

    return events;
}

static void publish_events(supervisor_controller_t *inst,
                           bool current_update,
                           uint32_t events)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    if (current_update)
    {
        inst->current_active_events = events;
    }
    else
    {
        inst->regular_active_events = events;
    }

    inst->active_events =
        inst->regular_active_events | inst->current_active_events;
    if (events != SUPERVISOR_EVENT_NONE)
    {
        inst->latched_events |= events;
        inst->tripped = true;
    }

    __set_PRIMASK(primask);
}

void SUPERVISOR_CONTROLLER_INIT(supervisor_controller_t *inst)
{
    if (inst == NULL)
    {
        return;
    }

    inst->active_events = SUPERVISOR_EVENT_NONE;
    inst->latched_events = SUPERVISOR_EVENT_NONE;
    inst->tripped = false;
    inst->regular_active_events = SUPERVISOR_EVENT_NONE;
    inst->current_active_events = SUPERVISOR_EVENT_NONE;
    inst->overcurrent_confirm_samples = 0U;
    inst->motion_confirm_samples = 0U;
    inst->limit_stall_active = false;
    inst->limit_stall_start_tick = 0U;
    inst->limit_stall_start_angle_mdeg = 0;
    inst->limit_stall_current_sum_mA = 0U;
    inst->limit_stall_samples = 0U;
    inst->drive_active = false;
}

void SUPERVISOR_CONTROLLER_SET_DRIVE_ACTIVE(supervisor_controller_t *inst, bool active)
{
    if (inst != NULL)
    {
        inst->drive_active = active;
    }
}

bool SUPERVISOR_CONTROLLER_UPDATE(supervisor_controller_t *inst,
                                  const sensor_data_t *data)
{
    if (inst == NULL)
    {
        return true;
    }

    uint32_t events = evaluate_regular_events(data);

    /* Bewegung nach aussen nur bei aktivem Antrieb bewerten (wie beim
     * Haengen am Anschlag): Faellt die Wippe nach dem Abschalten zurueck auf
     * den Anschlag unter MIN, gibt es nichts mehr abzuschalten. */
    if (!inst->drive_active)
    {
        events &= ~SUPERVISOR_EVENT_ANGLE_VELOCITY_TOO_HIGH;
    }

    const uint32_t motion_events =
        events & SUPERVISOR_EVENT_ANGLE_VELOCITY_TOO_HIGH;

    if (motion_events != SUPERVISOR_EVENT_NONE)
    {
        if (inst->motion_confirm_samples < SUPERVISOR_MOTION_CONFIRM_SAMPLES)
        {
            inst->motion_confirm_samples++;
        }
    }
    else
    {
        inst->motion_confirm_samples = 0U;
    }

    if (inst->motion_confirm_samples < SUPERVISOR_MOTION_CONFIRM_SAMPLES)
    {
        events &= ~SUPERVISOR_EVENT_ANGLE_VELOCITY_TOO_HIGH;
    }

    if (limit_stall_update(inst, data))
    {
        events |= SUPERVISOR_EVENT_LIMIT_STALL;
    }

    publish_events(inst, false, events);

    return inst->tripped;
}

bool SUPERVISOR_CONTROLLER_UPDATE_CURRENT(supervisor_controller_t *inst,
                                          const sensor_data_t *data)
{
    uint32_t events;

    if (inst == NULL)
    {
        return true;
    }

    events = evaluate_current_events(data);

    if ((events & SUPERVISOR_EVENT_OVERCURRENT) != 0U)
    {
        if (inst->overcurrent_confirm_samples < SUPERVISOR_OVERCURRENT_CONFIRM_SAMPLES)
        {
            inst->overcurrent_confirm_samples++;
        }
    }
    else
    {
        inst->overcurrent_confirm_samples = 0U;
    }

    if (inst->overcurrent_confirm_samples < SUPERVISOR_OVERCURRENT_CONFIRM_SAMPLES)
    {
        events &= ~SUPERVISOR_EVENT_OVERCURRENT;
    }

    publish_events(inst, true, events);

    return inst->tripped;
}

bool SUPERVISOR_CONTROLLER_RESET(supervisor_controller_t *inst,
                                 const sensor_data_t *data)
{
    uint32_t primask;

    if (inst == NULL)
    {
        return false;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    if ((evaluate_regular_events(data) != SUPERVISOR_EVENT_NONE) ||
        (evaluate_current_events(data) != SUPERVISOR_EVENT_NONE))
    {
        __set_PRIMASK(primask);
        return false;
    }

    inst->active_events = SUPERVISOR_EVENT_NONE;
    inst->latched_events = SUPERVISOR_EVENT_NONE;
    inst->tripped = false;
    inst->regular_active_events = SUPERVISOR_EVENT_NONE;
    inst->current_active_events = SUPERVISOR_EVENT_NONE;
    inst->overcurrent_confirm_samples = 0U;
    inst->motion_confirm_samples = 0U;
    inst->limit_stall_active = false;
    inst->limit_stall_start_tick = 0U;
    inst->limit_stall_start_angle_mdeg = 0;
    inst->limit_stall_current_sum_mA = 0U;
    inst->limit_stall_samples = 0U;
    __set_PRIMASK(primask);
    return true;
}

bool SUPERVISOR_CONTROLLER_IS_TRIPPED(const supervisor_controller_t *inst)
{
    return (inst == NULL) || inst->tripped;
}

uint32_t SUPERVISOR_CONTROLLER_GET_ACTIVE_EVENTS(const supervisor_controller_t *inst)
{
    return (inst == NULL) ? SUPERVISOR_EVENT_SENSOR_DATA_MISSING : inst->active_events;
}

uint32_t SUPERVISOR_CONTROLLER_GET_LATCHED_EVENTS(const supervisor_controller_t *inst)
{
    return (inst == NULL) ? SUPERVISOR_EVENT_SENSOR_DATA_MISSING : inst->latched_events;
}
