/*
 * zero_point_setup.c
 *
 * Einstellmodus fuer den Nullpunkt der Wippe, siehe zero_point_setup.h.
 */

#include "application/zero_point_setup.h"

#include <stddef.h>

#include "common/runtime_config.h"

static bool drive_active(const zero_point_setup_t *inst)
{
    return (inst->config->bind.supervisor != NULL) &&
           inst->config->bind.supervisor->drive_active;
}

/* Prueft einen Kandidaten gegen die aktiven (relativen) Winkelgrenzen. */
static bool zero_valid(const zero_point_setup_t *inst, int32_t zero_angle_mdeg)
{
    runtime_config_t cfg;

    return (CONFIG_GET(inst->config, &cfg) == CONFIG_OK) &&
           RUNTIME_CONFIG_VALIDATE_ZERO_ANGLE(zero_angle_mdeg, &cfg.limits);
}

static bool editing(const zero_point_setup_t *inst)
{
    return (inst != NULL) && (inst->config != NULL) &&
           (inst->state == ZERO_POINT_SETUP_EDITING);
}

void ZERO_POINT_SETUP_INIT(zero_point_setup_t *inst, config_manager_t *config)
{
    if (inst == NULL)
    {
        return;
    }

    inst->config = config;
    inst->state = ZERO_POINT_SETUP_IDLE;
    inst->edit_mdeg = CONFIG_GET_ZERO_ANGLE(config);
    inst->previous_mdeg = inst->edit_mdeg;
    inst->last_status = CONFIG_OK;
}

config_status_t ZERO_POINT_SETUP_ENTER(zero_point_setup_t *inst)
{
    if ((inst == NULL) || (inst->config == NULL) || !inst->config->initialized)
    {
        return CONFIG_ERR_PARAM;
    }
    if (drive_active(inst))
    {
        inst->last_status = CONFIG_ERR_DRIVE_ACTIVE;
        return inst->last_status;
    }

    inst->previous_mdeg = CONFIG_GET_ZERO_ANGLE(inst->config);
    inst->edit_mdeg = inst->previous_mdeg;
    inst->state = ZERO_POINT_SETUP_EDITING;
    inst->last_status = CONFIG_OK;
    return CONFIG_OK;
}

bool ZERO_POINT_SETUP_SET_VALUE(zero_point_setup_t *inst, int32_t zero_angle_mdeg)
{
    if (!editing(inst) || !zero_valid(inst, zero_angle_mdeg))
    {
        return false;
    }

    inst->edit_mdeg = zero_angle_mdeg;
    return true;
}

bool ZERO_POINT_SETUP_ADJUST(zero_point_setup_t *inst, int32_t steps)
{
    int64_t candidate;

    if (!editing(inst) || (steps == 0))
    {
        return false;
    }

    /* 64 Bit: grosse Schrittzahlen laufen nicht ueber; der Wertebereich
     * wird anschliessend von RUNTIME_CONFIG_VALIDATE_ZERO_ANGLE geprueft. */
    candidate = (int64_t)inst->edit_mdeg + ((int64_t)steps * ZERO_POINT_SETUP_STEP_MDEG);
    if ((candidate < -RUNTIME_CONFIG_MAX_ANGLE_ABS_MDEG) ||
        (candidate > RUNTIME_CONFIG_MAX_ANGLE_ABS_MDEG))
    {
        return false;
    }

    return ZERO_POINT_SETUP_SET_VALUE(inst, (int32_t)candidate);
}

bool ZERO_POINT_SETUP_CAPTURE(zero_point_setup_t *inst, const sensor_data_t *sensors)
{
    if ((sensors == NULL) || !sensors->angle_valid)
    {
        return false;
    }

    return ZERO_POINT_SETUP_SET_VALUE(inst, sensors->angle_mdeg);
}

int32_t ZERO_POINT_SETUP_GET_VALUE(const zero_point_setup_t *inst)
{
    return (inst == NULL) ? 0 : inst->edit_mdeg;
}

bool ZERO_POINT_SETUP_IS_ACTIVE(const zero_point_setup_t *inst)
{
    return editing(inst);
}

config_status_t ZERO_POINT_SETUP_CONFIRM(zero_point_setup_t *inst)
{
    config_status_t status;

    if (!editing(inst))
    {
        return CONFIG_ERR_PARAM;
    }

    status = CONFIG_SET_ZERO_ANGLE(inst->config, inst->edit_mdeg);
    if (status == CONFIG_OK)
    {
        /* Blockierender EEPROM-Zugriff; Antrieb ist hier aus (oben geprueft). */
        status = CONFIG_SAVE(inst->config);
    }

    inst->last_status = status;
    if (status == CONFIG_OK)
    {
        inst->previous_mdeg = inst->edit_mdeg;
        inst->state = ZERO_POINT_SETUP_IDLE;
    }
    return status;
}

void ZERO_POINT_SETUP_CANCEL(zero_point_setup_t *inst)
{
    if (!editing(inst))
    {
        return;
    }

    /* Nach fehlgeschlagenem Speichern ist der neue Wert schon im RAM aktiv. */
    if (CONFIG_GET_ZERO_ANGLE(inst->config) != inst->previous_mdeg)
    {
        (void)CONFIG_SET_ZERO_ANGLE(inst->config, inst->previous_mdeg);
    }

    inst->edit_mdeg = inst->previous_mdeg;
    inst->state = ZERO_POINT_SETUP_IDLE;
}
