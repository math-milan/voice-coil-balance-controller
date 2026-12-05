#include "controllers/supervisor_controller.h"

#include <stddef.h>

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
}

bool SUPERVISOR_CONTROLLER_UPDATE(supervisor_controller_t *inst,
                                  const sensor_data_t *data)
{
    if (inst == NULL)
    {
        return true;
    }

    publish_events(inst, false, evaluate_regular_events(data));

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
