#include "controllers/supervisor_controller.h"

#include <stddef.h>

#include "common/calibration_config.h"

/*
 * Alle Winkelvergleiche laufen relativ zum Nullpunkt (zero_angle_mdeg):
 * rel = absoluter Winkel - Nullpunkt, Band = [min_angle_mdeg, max_angle_mdeg].
 * Verschiebt sich das Winkelsignal, wandert das Band mit dem neu
 * eingestellten Nullpunkt mit.
 */
static int32_t to_rel(int32_t zero_angle_mdeg, int32_t angle_mdeg)
{
    return angle_mdeg - zero_angle_mdeg;
}

static bool rel_inside_band(const safety_limits_t *l, int32_t rel_mdeg)
{
    return (rel_mdeg >= l->min_angle_mdeg) && (rel_mdeg <= l->max_angle_mdeg);
}

/* Geschwindigkeit in Richtung der naechstgelegenen Grenze (>0 = nach aussen). */
static int32_t outward_velocity_mdps(const safety_limits_t *l,
                                     int32_t rel_mdeg, int32_t velocity_mdps)
{
    const int32_t center = l->min_angle_mdeg + ((l->max_angle_mdeg - l->min_angle_mdeg) / 2);

    return (rel_mdeg < center) ? -velocity_mdps : velocity_mdps;
}

static bool requires(const safety_limits_t *l, uint8_t flag)
{
    return (l->require_valid_flags & flag) != 0U;
}

static void limit_stall_restart(supervisor_controller_t *inst,
                                int32_t rel_mdeg,
                                uint32_t now)
{
    inst->limit_stall_active = true;
    inst->limit_stall_start_tick = now;
    inst->limit_stall_start_angle_mdeg = rel_mdeg;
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
    const safety_limits_t *l = &inst->limits;
    const int32_t zero = inst->zero_angle_mdeg;
    const uint32_t now = HAL_GetTick();
    int32_t angle;
    int32_t current;
    int32_t progress;
    uint32_t mean_current;

    if ((data == NULL) || !inst->drive_active ||
        !data->angle_valid || !data->current_valid ||
        rel_inside_band(l, to_rel(zero, data->angle_mdeg)) ||
        (inst->position_setpoint_known &&
         !rel_inside_band(l, to_rel(zero, inst->position_setpoint_mdeg))))
    {
        /* Sollwert noch ausserhalb [MIN, MAX]: gewollter Anlauf vom
         * Anschlag, kein Haengen. Fenster startet erst danach. */
        inst->limit_stall_active = false;
        return false;
    }

    angle = to_rel(zero, data->angle_mdeg);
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

    if ((now - inst->limit_stall_start_tick) < l->limit_stall_time_ms)
    {
        return false;
    }

    /* Fortschritt nach innen (>0 = Richtung erlaubter Bereich). */
    progress = (angle < l->min_angle_mdeg)
                   ? (angle - inst->limit_stall_start_angle_mdeg)
                   : (inst->limit_stall_start_angle_mdeg - angle);
    mean_current = (inst->limit_stall_samples > 0U)
                       ? (inst->limit_stall_current_sum_mA / inst->limit_stall_samples)
                       : 0U;

    if ((mean_current >= (uint32_t)l->limit_current_mA) &&
        (progress < l->limit_min_progress_mdeg))
    {
        return true;
    }

    /* Fortschritt vorhanden oder Antrieb passiv: neues Fenster beginnen. */
    limit_stall_restart(inst, angle, now);
    return false;
}

static uint32_t evaluate_regular_events(const safety_limits_t *l,
                                        int32_t zero_angle_mdeg,
                                        const sensor_data_t *data)
{
    uint32_t events = SUPERVISOR_EVENT_NONE;

    if (data == NULL)
    {
        return SUPERVISOR_EVENT_SENSOR_DATA_MISSING;
    }

    if ((requires(l, SAFETY_REQUIRE_CURRENT_VALID) || (l->max_abs_current_mA > 0)) &&
        !data->current_valid)
    {
        events |= SUPERVISOR_EVENT_CURRENT_INVALID;
    }

    if ((requires(l, SAFETY_REQUIRE_VBUS_VALID) ||
         (l->min_vbus_mV > 0) || (l->max_vbus_mV > 0)) &&
        !data->vbus_valid)
    {
        events |= SUPERVISOR_EVENT_VBUS_INVALID;
    }
    if ((l->min_vbus_mV > 0) && data->vbus_valid && (data->vbus_mV < l->min_vbus_mV))
    {
        events |= SUPERVISOR_EVENT_VBUS_UNDERVOLTAGE;
    }
    if ((l->max_vbus_mV > 0) && data->vbus_valid && (data->vbus_mV > l->max_vbus_mV))
    {
        events |= SUPERVISOR_EVENT_VBUS_OVERVOLTAGE;
    }

    if ((requires(l, SAFETY_REQUIRE_MOSFET_TEMPERATURE_VALID) ||
         (l->max_mosfet_temp_mC > 0)) &&
        !data->mosfet_temperature_valid)
    {
        events |= SUPERVISOR_EVENT_MOSFET_TEMPERATURE_INVALID;
    }
    if ((l->max_mosfet_temp_mC > 0) && data->mosfet_temperature_valid &&
        (data->mosfet_temperature_mC > l->max_mosfet_temp_mC))
    {
        events |= SUPERVISOR_EVENT_MOSFET_OVERTEMPERATURE;
    }

    if ((requires(l, SAFETY_REQUIRE_PT1000_VALID) || (l->max_pt1000_temp_cdeg > 0)) &&
        !data->pt1000_valid)
    {
        events |= SUPERVISOR_EVENT_PT1000_INVALID;
    }
    if ((l->max_pt1000_temp_cdeg > 0) && data->pt1000_valid &&
        (data->pt1000_temperature_cdeg > l->max_pt1000_temp_cdeg))
    {
        events |= SUPERVISOR_EVENT_PT1000_OVERTEMPERATURE;
    }

    if (requires(l, SAFETY_REQUIRE_ANGLE_VALID) && !data->angle_valid)
    {
        events |= SUPERVISOR_EVENT_ANGLE_INVALID;
    }

    if ((l->angle_source == SAFETY_ANGLE_SOURCE_ANGLE_SENSOR) ||
        (l->angle_source == SAFETY_ANGLE_SOURCE_BOTH))
    {
        /* Nur Bewegung von der Grenze weg (nach aussen) ist ein Fehler. */
        const int32_t rel = to_rel(zero_angle_mdeg, data->angle_mdeg);

        if (data->angle_valid &&
            (outward_velocity_mdps(l, rel, data->angle_velocity_mdps) >
             l->max_abs_velocity_mdps) &&
            !rel_inside_band(l, rel))
        {
            events |= SUPERVISOR_EVENT_ANGLE_VELOCITY_TOO_HIGH;
        }
    }

    if ((l->angle_source == SAFETY_ANGLE_SOURCE_ENCODER) ||
        (l->angle_source == SAFETY_ANGLE_SOURCE_BOTH))
    {
        if (!data->encoder1_valid)
        {
            events |= SUPERVISOR_EVENT_ANGLE_INVALID;
        }
    }

    return events;
}

static uint32_t evaluate_current_events(const safety_limits_t *l,
                                        const sensor_data_t *data)
{
    uint32_t events = SUPERVISOR_EVENT_NONE;

    if (data == NULL)
    {
        return SUPERVISOR_EVENT_SENSOR_DATA_MISSING;
    }

    if ((l->max_abs_current_mA > 0) && data->current_valid &&
        ((data->current_mA > l->max_abs_current_mA) ||
         (data->current_mA < -l->max_abs_current_mA)))
    {
        events |= SUPERVISOR_EVENT_OVERCURRENT;
    }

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
    inst->motion_stalled = false;
    inst->position_setpoint_mdeg = 0;
    inst->position_setpoint_known = false;
    RUNTIME_CONFIG_GET_DEFAULT_LIMITS(&inst->limits);
    inst->zero_angle_mdeg = CAL_ZERO_ANGLE_MDEG;
}

void SUPERVISOR_CONTROLLER_SET_DRIVE_ACTIVE(supervisor_controller_t *inst, bool active)
{
    if (inst != NULL)
    {
        inst->drive_active = active;
        if (!active)
        {
            inst->position_setpoint_known = false;
        }
    }
}

void SUPERVISOR_CONTROLLER_SET_MOTION_STALLED(supervisor_controller_t *inst, bool stalled)
{
    if (inst != NULL)
    {
        inst->motion_stalled = stalled;
    }
}

void SUPERVISOR_CONTROLLER_SET_POSITION_SETPOINT(supervisor_controller_t *inst,
                                                 int32_t setpoint_mdeg)
{
    if (inst != NULL)
    {
        inst->position_setpoint_mdeg = setpoint_mdeg;
        inst->position_setpoint_known = true;
    }
}

bool SUPERVISOR_CONTROLLER_UPDATE(supervisor_controller_t *inst,
                                  const sensor_data_t *data)
{
    if (inst == NULL)
    {
        return true;
    }

    uint32_t events = evaluate_regular_events(&inst->limits, inst->zero_angle_mdeg, data);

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
        if (inst->motion_confirm_samples < inst->limits.motion_confirm_samples)
        {
            inst->motion_confirm_samples++;
        }
    }
    else
    {
        inst->motion_confirm_samples = 0U;
    }

    if (inst->motion_confirm_samples < inst->limits.motion_confirm_samples)
    {
        events &= ~SUPERVISOR_EVENT_ANGLE_VELOCITY_TOO_HIGH;
    }

    if (limit_stall_update(inst, data))
    {
        events |= SUPERVISOR_EVENT_LIMIT_STALL;
    }

    if (inst->motion_stalled)
    {
        events |= SUPERVISOR_EVENT_MOTION_STALLED;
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

    events = evaluate_current_events(&inst->limits, data);

    if ((events & SUPERVISOR_EVENT_OVERCURRENT) != 0U)
    {
        if (inst->overcurrent_confirm_samples < inst->limits.overcurrent_confirm_samples)
        {
            inst->overcurrent_confirm_samples++;
        }
    }
    else
    {
        inst->overcurrent_confirm_samples = 0U;
    }

    if (inst->overcurrent_confirm_samples < inst->limits.overcurrent_confirm_samples)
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
    if ((evaluate_regular_events(&inst->limits, inst->zero_angle_mdeg, data) !=
         SUPERVISOR_EVENT_NONE) ||
        (evaluate_current_events(&inst->limits, data) != SUPERVISOR_EVENT_NONE) ||
        inst->motion_stalled)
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

bool SUPERVISOR_CONTROLLER_SET_LIMITS(supervisor_controller_t *inst,
                                      const safety_limits_t *limits)
{
    uint32_t primask;

    if ((inst == NULL) || !RUNTIME_CONFIG_VALIDATE_LIMITS(limits) || inst->drive_active)
    {
        return false;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    inst->limits = *limits;
    inst->overcurrent_confirm_samples = 0U;
    inst->motion_confirm_samples = 0U;
    inst->limit_stall_active = false;
    __set_PRIMASK(primask);
    return true;
}

bool SUPERVISOR_CONTROLLER_SET_ZERO_ANGLE(supervisor_controller_t *inst,
                                          int32_t zero_angle_mdeg)
{
    uint32_t primask;

    if ((inst == NULL) || inst->drive_active ||
        !RUNTIME_CONFIG_VALIDATE_ZERO_ANGLE(zero_angle_mdeg, &inst->limits))
    {
        return false;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    inst->zero_angle_mdeg = zero_angle_mdeg;
    inst->motion_confirm_samples = 0U;
    inst->limit_stall_active = false;
    __set_PRIMASK(primask);
    return true;
}

int32_t SUPERVISOR_CONTROLLER_GET_ZERO_ANGLE(const supervisor_controller_t *inst)
{
    return (inst == NULL) ? CAL_ZERO_ANGLE_MDEG : inst->zero_angle_mdeg;
}

bool SUPERVISOR_CONTROLLER_IS_INSIDE_BAND(const supervisor_controller_t *inst,
                                          int32_t angle_mdeg)
{
    return (inst != NULL) &&
           rel_inside_band(&inst->limits, to_rel(inst->zero_angle_mdeg, angle_mdeg));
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
