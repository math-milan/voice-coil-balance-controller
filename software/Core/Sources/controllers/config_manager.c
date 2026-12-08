/*
 * config_manager.c
 *
 * Aktiver Konfigurations-Snapshot, Validierung, Anwenden und Speichern.
 */

#include "controllers/config_manager.h"

#include <stddef.h>
#include <string.h>

#include "common/calibration_config.h"
#include "controllers/controller_gains_config.h"

static config_status_t map_store_status(config_store_status_t status, const eeprom_24xx_t *eeprom)
{
    switch (status)
    {
        case CONFIG_STORE_OK:           return CONFIG_OK;
        case CONFIG_STORE_EMPTY:        return CONFIG_ERR_EMPTY;
        case CONFIG_STORE_VERSION:      return CONFIG_ERR_VERSION;
        case CONFIG_STORE_INVALID:      return CONFIG_ERR_INVALID_DATA;
        case CONFIG_STORE_PARAM_ERROR:  return CONFIG_ERR_PARAM;
        case CONFIG_STORE_IO_ERROR:
            return (eeprom->last_status == EEPROM_24XX_BUSY) ? CONFIG_ERR_STORAGE_BUSY
                                                             : CONFIG_ERR_STORAGE;
        case CONFIG_STORE_VERIFY_ERROR:
        default:                        return CONFIG_ERR_STORAGE;
    }
}

static bool drive_active(const config_manager_t *manager)
{
    return (manager->bind.supervisor != NULL) && manager->bind.supervisor->drive_active;
}

/* pi_set_gains auf einer Kopie pruefen, dann atomar uebernehmen. */
static config_status_t apply_gains(pi_ctrl_t *pi, const runtime_pi_gains_t *gains)
{
    pi_ctrl_t candidate;
    uint32_t primask;

    if (pi == NULL)
    {
        return CONFIG_OK;   /* nicht gebunden: nur im Snapshot gefuehrt */
    }

    primask = __get_PRIMASK();
    __disable_irq();
    candidate = *pi;
    __set_PRIMASK(primask);

    if (pi_set_gains(&candidate, gains->kp_q16, gains->ki_q16) != PI_OK)
    {
        return CONFIG_ERR_RANGE;
    }

    /* Integrator stammt aus der Live-Instanz; nur Gains/abgeleitete Grenzen
     * uebernehmen. pi_set_gains auf der Live-Instanz kurz unter IRQ-Sperre. */
    primask = __get_PRIMASK();
    __disable_irq();
    (void)pi_set_gains(pi, gains->kp_q16, gains->ki_q16);
    __set_PRIMASK(primask);
    return CONFIG_OK;
}

static void apply_calibration(config_manager_t *manager, calibration_id_t id)
{
    const runtime_calibration_t *cal = &manager->active.calibration[id];
    uint32_t i;
    uint32_t primask;

    for (i = 0U; i < CONFIG_MANAGER_MAX_CAL_BINDINGS; i++)
    {
        calibration_t *target = manager->bind.calibration[id][i];
        if (target != NULL)
        {
            primask = __get_PRIMASK();
            __disable_irq();
            CALIBRATION_SET(target, cal->slope_q12, cal->offset);
            __set_PRIMASK(primask);
        }
    }
}

/* Nullpunkt als Bezug der Haltestrom-Kennlinie und Positionssollwert der
 * Regelung (nur bei inaktivem Antrieb aufgerufen; der Motion-Interrupt
 * regelt dann nicht). */
static void apply_zero_setpoint(config_manager_t *manager)
{
    uint32_t primask;

    if (manager->bind.motion != NULL)
    {
        primask = __get_PRIMASK();
        __disable_irq();
        MOTION_CONTROLLER_SET_ZERO_ANGLE(manager->bind.motion, manager->active.zero_angle_mdeg);
        MOTION_CONTROLLER_SET_POSITION_SETPOINT(manager->bind.motion,
                                                manager->active.zero_angle_mdeg);
        __set_PRIMASK(primask);
    }
}

static config_status_t apply_all(config_manager_t *manager)
{
    uint32_t i;

    for (i = 0U; i < (uint32_t)CAL_TYPE_COUNT; i++)
    {
        apply_calibration(manager, (calibration_id_t)i);
    }

    if ((apply_gains(manager->bind.current_pi, &manager->active.current_gains) != CONFIG_OK) ||
        (apply_gains(manager->bind.stiffness_gain, &manager->active.stiffness_gains) != CONFIG_OK) ||
        (apply_gains(manager->bind.damping_gain, &manager->active.damping_gains) != CONFIG_OK))
    {
        return CONFIG_ERR_RANGE;
    }

    if ((manager->bind.supervisor != NULL) &&
        (!SUPERVISOR_CONTROLLER_SET_LIMITS(manager->bind.supervisor, &manager->active.limits) ||
         !SUPERVISOR_CONTROLLER_SET_ZERO_ANGLE(manager->bind.supervisor,
                                               manager->active.zero_angle_mdeg)))
    {
        return drive_active(manager) ? CONFIG_ERR_DRIVE_ACTIVE : CONFIG_ERR_RANGE;
    }

    apply_zero_setpoint(manager);
    return CONFIG_OK;
}

config_status_t CONFIG_MANAGER_INIT(config_manager_t *manager, I2C_HandleTypeDef *hi2c)
{
    config_store_io_t io;

    if ((manager == NULL) || (hi2c == NULL))
    {
        return CONFIG_ERR_PARAM;
    }

    memset(manager, 0, sizeof(*manager));
    RUNTIME_CONFIG_GET_DEFAULTS(&manager->active);
    manager->load_status = CONFIG_ERR_EMPTY;
    manager->save_status = CONFIG_OK;

    if (EEPROM_24XX_INIT(&manager->eeprom, hi2c, EEPROM_24XX_DEFAULT_ADDR7,
                         EEPROM_24XX_AT24C02_SIZE, EEPROM_24XX_AT24C02_PAGE_SIZE) != EEPROM_24XX_OK)
    {
        return CONFIG_ERR_PARAM;
    }

    io.context = &manager->eeprom;
    io.read = EEPROM_24XX_IO_READ;
    io.write = EEPROM_24XX_IO_WRITE;
    CONFIG_STORE_INIT(&manager->store, &io);

    manager->initialized = true;
    return CONFIG_OK;
}

config_status_t CONFIG_MANAGER_LOAD(config_manager_t *manager)
{
    runtime_config_t loaded;
    config_store_status_t status;

    if ((manager == NULL) || !manager->initialized)
    {
        return CONFIG_ERR_PARAM;
    }

    status = CONFIG_STORE_LOAD(&manager->store, &loaded);
    if (status == CONFIG_STORE_OK)
    {
        manager->active = loaded;
        manager->loaded_from_storage = true;
        manager->dirty = false;
        manager->load_status = CONFIG_OK;
    }
    else
    {
        RUNTIME_CONFIG_GET_DEFAULTS(&manager->active);
        manager->loaded_from_storage = false;
        manager->dirty = false;
        manager->load_status = map_store_status(status, &manager->eeprom);
    }

    return manager->load_status;
}

config_status_t CONFIG_MANAGER_BIND_CALIBRATION(config_manager_t *manager,
                                                calibration_id_t id,
                                                calibration_t *cal)
{
    uint32_t i;

    if ((manager == NULL) || (cal == NULL) || ((uint32_t)id >= (uint32_t)CAL_TYPE_COUNT))
    {
        return CONFIG_ERR_PARAM;
    }

    for (i = 0U; i < CONFIG_MANAGER_MAX_CAL_BINDINGS; i++)
    {
        if ((manager->bind.calibration[id][i] == NULL) ||
            (manager->bind.calibration[id][i] == cal))
        {
            manager->bind.calibration[id][i] = cal;
            return CONFIG_OK;
        }
    }

    return CONFIG_ERR_PARAM;
}

void CONFIG_MANAGER_BIND_CONTROLLERS(config_manager_t *manager,
                                     pi_ctrl_t *current_pi,
                                     pi_ctrl_t *stiffness_gain,
                                     pi_ctrl_t *damping_gain)
{
    if (manager != NULL)
    {
        manager->bind.current_pi = current_pi;
        manager->bind.stiffness_gain = stiffness_gain;
        manager->bind.damping_gain = damping_gain;
    }
}

void CONFIG_MANAGER_BIND_SUPERVISOR(config_manager_t *manager,
                                    supervisor_controller_t *supervisor)
{
    if (manager != NULL)
    {
        manager->bind.supervisor = supervisor;
    }
}

void CONFIG_MANAGER_BIND_ZERO_SETPOINT(config_manager_t *manager,
                                       motion_controller_t *motion)
{
    if (manager != NULL)
    {
        manager->bind.motion = motion;
    }
}

config_status_t CONFIG_MANAGER_APPLY(config_manager_t *manager)
{
    config_status_t status;

    if ((manager == NULL) || !manager->initialized)
    {
        return CONFIG_ERR_PARAM;
    }

    status = apply_all(manager);
    if ((status != CONFIG_OK) && (status != CONFIG_ERR_DRIVE_ACTIVE))
    {
        /* Gespeicherter Satz passt nicht zu den Reglergrenzen: Defaults. */
        RUNTIME_CONFIG_GET_DEFAULTS(&manager->active);
        (void)apply_all(manager);
        manager->loaded_from_storage = false;
        manager->load_status = CONFIG_ERR_INVALID_DATA;
        status = CONFIG_ERR_INVALID_DATA;
    }

    return status;
}

bool CONFIG_MANAGER_MOTOR_RELEASE_ALLOWED(const config_manager_t *manager)
{
    if ((manager == NULL) || !manager->initialized)
    {
        return false;
    }

    if (manager->defaults_accepted || (manager->load_status == CONFIG_OK))
    {
        return true;
    }

#if CONFIG_MANAGER_ALLOW_DEFAULTS_ON_EMPTY
    return manager->load_status == CONFIG_ERR_EMPTY;
#else
    return false;
#endif
}

void CONFIG_MANAGER_ACCEPT_DEFAULTS(config_manager_t *manager)
{
    if (manager != NULL)
    {
        manager->defaults_accepted = true;
    }
}

config_status_t CONFIG_RESET_TO_DEFAULTS(config_manager_t *manager)
{
    runtime_config_t previous;
    config_status_t status;

    if ((manager == NULL) || !manager->initialized)
    {
        return CONFIG_ERR_PARAM;
    }
    if (drive_active(manager))
    {
        return CONFIG_ERR_DRIVE_ACTIVE;
    }

    previous = manager->active;
    RUNTIME_CONFIG_GET_DEFAULTS(&manager->active);
    status = apply_all(manager);
    if (status != CONFIG_OK)
    {
        manager->active = previous;
        (void)apply_all(manager);
        return status;
    }

    if (memcmp(&previous, &manager->active, sizeof(previous)) != 0)
    {
        manager->dirty = true;
    }
    return CONFIG_OK;
}

/* kp_max_q16 > 0: Motion-Gains (RUNTIME_CONFIG_VALIDATE_MOTION_GAINS). */
static config_status_t set_gains(config_manager_t *manager,
                                 runtime_pi_gains_t *slot,
                                 pi_ctrl_t *pi,
                                 int32_t kp_q16, int32_t ki_q16,
                                 int32_t kp_max_q16)
{
    runtime_pi_gains_t gains;
    config_status_t status;

    if ((manager == NULL) || !manager->initialized)
    {
        return CONFIG_ERR_PARAM;
    }

    gains.kp_q16 = kp_q16;
    gains.ki_q16 = ki_q16;
    if ((kp_max_q16 > 0) ? !RUNTIME_CONFIG_VALIDATE_MOTION_GAINS(&gains, kp_max_q16)
                         : !RUNTIME_CONFIG_VALIDATE_GAINS(&gains))
    {
        return CONFIG_ERR_RANGE;
    }

    status = apply_gains(pi, &gains);
    if (status != CONFIG_OK)
    {
        return status;
    }

    if ((slot->kp_q16 != kp_q16) || (slot->ki_q16 != ki_q16))
    {
        *slot = gains;
        manager->dirty = true;
    }
    return CONFIG_OK;
}

config_status_t CONFIG_SET_CURRENT_GAINS(config_manager_t *manager,
                                         int32_t kp_q16, int32_t ki_q16)
{
    return (manager == NULL) ? CONFIG_ERR_PARAM
                             : set_gains(manager, &manager->active.current_gains,
                                         manager->bind.current_pi, kp_q16, ki_q16, 0);
}

config_status_t CONFIG_SET_STIFFNESS_GAINS(config_manager_t *manager,
                                          int32_t kp_q16, int32_t ki_q16)
{
    return (manager == NULL) ? CONFIG_ERR_PARAM
                             : set_gains(manager, &manager->active.stiffness_gains,
                                         manager->bind.stiffness_gain, kp_q16, ki_q16,
                                         MOTION_KP_I_MAX_Q16);
}

config_status_t CONFIG_SET_DAMPING_GAINS(config_manager_t *manager,
                                       int32_t kp_q16, int32_t ki_q16)
{
    return (manager == NULL) ? CONFIG_ERR_PARAM
                             : set_gains(manager, &manager->active.damping_gains,
                                         manager->bind.damping_gain, kp_q16, ki_q16,
                                         MOTION_KD_MAX_Q16);
}

config_status_t CONFIG_SET_CALIBRATION(config_manager_t *manager,
                                       calibration_id_t id,
                                       int32_t slope_q12, int32_t offset)
{
    runtime_calibration_t cal;

    if ((manager == NULL) || !manager->initialized ||
        ((uint32_t)id >= (uint32_t)CAL_TYPE_COUNT))
    {
        return CONFIG_ERR_PARAM;
    }
    if (drive_active(manager))
    {
        return CONFIG_ERR_DRIVE_ACTIVE;
    }

    cal.slope_q12 = slope_q12;
    cal.offset = offset;
    if (!RUNTIME_CONFIG_VALIDATE_CALIBRATION(id, &cal))
    {
        return CONFIG_ERR_RANGE;
    }

    if ((manager->active.calibration[id].slope_q12 != slope_q12) ||
        (manager->active.calibration[id].offset != offset))
    {
        manager->active.calibration[id] = cal;
        manager->dirty = true;
    }
    apply_calibration(manager, id);
    return CONFIG_OK;
}

config_status_t CONFIG_SET_SAFETY_LIMITS(config_manager_t *manager,
                                         const safety_limits_t *limits)
{
    if ((manager == NULL) || !manager->initialized || (limits == NULL))
    {
        return CONFIG_ERR_PARAM;
    }
    if (drive_active(manager))
    {
        return CONFIG_ERR_DRIVE_ACTIVE;
    }
    if (!RUNTIME_CONFIG_VALIDATE_LIMITS(limits) ||
        !RUNTIME_CONFIG_VALIDATE_ZERO_ANGLE(manager->active.zero_angle_mdeg, limits))
    {
        return CONFIG_ERR_RANGE;
    }

    if ((manager->bind.supervisor != NULL) &&
        !SUPERVISOR_CONTROLLER_SET_LIMITS(manager->bind.supervisor, limits))
    {
        return drive_active(manager) ? CONFIG_ERR_DRIVE_ACTIVE : CONFIG_ERR_RANGE;
    }

    if (memcmp(&manager->active.limits, limits, sizeof(*limits)) != 0)
    {
        manager->active.limits = *limits;
        manager->dirty = true;
    }
    return CONFIG_OK;
}

config_status_t CONFIG_SET_ZERO_ANGLE(config_manager_t *manager, int32_t zero_angle_mdeg)
{
    if ((manager == NULL) || !manager->initialized)
    {
        return CONFIG_ERR_PARAM;
    }
    if (drive_active(manager))
    {
        return CONFIG_ERR_DRIVE_ACTIVE;
    }
    if (!RUNTIME_CONFIG_VALIDATE_ZERO_ANGLE(zero_angle_mdeg, &manager->active.limits))
    {
        return CONFIG_ERR_RANGE;
    }

    if ((manager->bind.supervisor != NULL) &&
        !SUPERVISOR_CONTROLLER_SET_ZERO_ANGLE(manager->bind.supervisor, zero_angle_mdeg))
    {
        return drive_active(manager) ? CONFIG_ERR_DRIVE_ACTIVE : CONFIG_ERR_RANGE;
    }

    if (manager->active.zero_angle_mdeg != zero_angle_mdeg)
    {
        manager->active.zero_angle_mdeg = zero_angle_mdeg;
        manager->dirty = true;
    }
    apply_zero_setpoint(manager);
    return CONFIG_OK;
}

int32_t CONFIG_GET_ZERO_ANGLE(const config_manager_t *manager)
{
    return ((manager == NULL) || !manager->initialized) ? CAL_ZERO_ANGLE_MDEG
                                                        : manager->active.zero_angle_mdeg;
}

config_status_t CONFIG_GET(const config_manager_t *manager, runtime_config_t *out)
{
    if ((manager == NULL) || (out == NULL) || !manager->initialized)
    {
        return CONFIG_ERR_PARAM;
    }

    *out = manager->active;
    return CONFIG_OK;
}

config_status_t CONFIG_SAVE(config_manager_t *manager)
{
    config_store_status_t status;

    if ((manager == NULL) || !manager->initialized)
    {
        return CONFIG_ERR_PARAM;
    }

    /* Keine Schreibzugriffe bei unveraendertem, bereits gespeichertem Satz. */
    if (!manager->dirty && manager->store.has_valid_slot)
    {
        manager->save_status = CONFIG_OK;
        return CONFIG_OK;
    }

    status = CONFIG_STORE_SAVE(&manager->store, &manager->active);
    manager->save_status = map_store_status(status, &manager->eeprom);
    if (manager->save_status == CONFIG_OK)
    {
        manager->dirty = false;
        manager->loaded_from_storage = true;
    }
    /* Bei Fehler bleibt der Wert im RAM aktiv und dirty gesetzt. */
    return manager->save_status;
}

bool CONFIG_IS_DIRTY(const config_manager_t *manager)
{
    return (manager != NULL) && manager->dirty;
}
