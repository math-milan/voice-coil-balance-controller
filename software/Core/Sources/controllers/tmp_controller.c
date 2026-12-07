/*
 * tmp_controller.c
 *
 * Asynchroner Betrieb des TMP102 (siehe controllers/tmp_controller.h).
 */

#include "controllers/tmp_controller.h"

#include <stddef.h>

/*
 * ---------------------------------------------------------------------
 * I2C-Adresse des TMP102  --  HIER ANPASSEN
 * ---------------------------------------------------------------------
 * Abhaengig von der Beschaltung des ADD0-Pins (siehe hardware/tmp102.h).
 */
#define TMP_CONTROLLER_I2C_ADDR7      TMP102_ADDR_ADD0_GND

/*
 * Leseintervall; muss zur Konvertierungsrate (4 Hz, TMP102_CONFIG_DEFAULT)
 * passen.
 */
#define TMP_CONTROLLER_READ_INTERVAL_MS   250U

/* Ein Messwert gilt nach dieser Zeit ohne erfolgreiches Lesen als ungueltig.
 * Einzelne Fehllesungen fuehren damit nicht sofort zum Supervisor-Trip. */
#define TMP_CONTROLLER_STALE_MS           1000U

/* Nach so vielen Fehlern in Folge wird der Sensor neu konfiguriert. */
#define TMP_CONTROLLER_MAX_CONSECUTIVE_ERRORS  3U

/* Wartezeit vor einer erneuten Konfiguration nach einem Fehler. */
#define TMP_CONTROLLER_RETRY_DELAY_MS     500U

/* Die HAL-Callbacks sind global; sie werden an diese Instanz weitergeleitet. */
static tmp_controller_t *tmp_owner;

static void tmp_controller_record_error(tmp_controller_t *inst, Tmp102_Status_t status)
{
    inst->last_error = status;
    inst->error_count++;
    if (inst->consecutive_errors < UINT8_MAX)
    {
        inst->consecutive_errors++;
    }
}

static void tmp_controller_enter_retry(tmp_controller_t *inst, uint32_t now)
{
    inst->state = TMP_CONTROLLER_STATE_RETRY_WAIT;
    inst->last_start_tick = now;
}

/* Wertet eine gerade abgeschlossene Operation aus. */
static void tmp_controller_handle_result(tmp_controller_t *inst, Tmp102_Status_t status,
                                         int16_t lsb16, uint32_t now)
{
    if (inst->state == TMP_CONTROLLER_STATE_CONFIGURING)
    {
        if (status == TMP102_OK)
        {
            inst->state = TMP_CONTROLLER_STATE_RUNNING;
            inst->consecutive_errors = 0U;
            /* Nach dem Init steht bereits ein Messwert im Temperaturregister
             * (Konvertierung laeuft seit Power-up); sofort lesen. */
            inst->last_start_tick = now - TMP_CONTROLLER_READ_INTERVAL_MS;
        }
        else
        {
            tmp_controller_record_error(inst, status);
            tmp_controller_enter_retry(inst, now);
        }
        return;
    }

    if (status == TMP102_OK)
    {
        inst->temperature_mC = Tmp102_LsbToMilliCelsius(lsb16);
        inst->last_valid_tick = now;
        inst->has_value = true;
        inst->consecutive_errors = 0U;
        return;
    }

    tmp_controller_record_error(inst, status);
    if (inst->consecutive_errors >= TMP_CONTROLLER_MAX_CONSECUTIVE_ERRORS)
    {
        tmp_controller_enter_retry(inst, now);
    }
}

bool TMP_CONTROLLER_INIT(tmp_controller_t *inst, I2C_HandleTypeDef *hi2c)
{
    if ((inst == NULL) || (hi2c == NULL))
    {
        return false;
    }

    inst->state = TMP_CONTROLLER_STATE_CONFIGURING;
    inst->temperature_mC = 0;
    inst->last_valid_tick = 0U;
    inst->last_start_tick = HAL_GetTick() - TMP_CONTROLLER_RETRY_DELAY_MS;
    inst->has_value = false;
    inst->consecutive_errors = 0U;
    inst->last_error = TMP102_OK;
    inst->error_count = 0U;

    if (Tmp102_Init(&inst->dev, hi2c, TMP_CONTROLLER_I2C_ADDR7) != TMP102_OK)
    {
        return false;
    }

    tmp_owner = inst;
    return true;
}

void TMP_CONTROLLER_UPDATE(tmp_controller_t *inst)
{
    static const Tmp102_Config_t config = TMP102_CONFIG_DEFAULT;
    Tmp102_Status_t status;
    int16_t lsb16 = 0;
    uint32_t now;

    if ((inst == NULL) || !inst->dev.initialized)
    {
        return;
    }

    status = Tmp102_Process(&inst->dev, &lsb16);
    now = HAL_GetTick();
    if (status == TMP102_BUSY)
    {
        return;
    }
    if (status != TMP102_IDLE)
    {
        tmp_controller_handle_result(inst, status, lsb16, now);
    }

    switch (inst->state)
    {
    case TMP_CONTROLLER_STATE_RETRY_WAIT:
        if ((uint32_t)(now - inst->last_start_tick) >= TMP_CONTROLLER_RETRY_DELAY_MS)
        {
            inst->state = TMP_CONTROLLER_STATE_CONFIGURING;
        }
        break;

    case TMP_CONTROLLER_STATE_CONFIGURING:
        inst->last_start_tick = now;
        status = Tmp102_StartConfigure(&inst->dev, &config);
        if (status != TMP102_OK)
        {
            /* Bus belegt o. ae.: naechster Versuch nach der Wartezeit. */
            tmp_controller_record_error(inst, status);
            tmp_controller_enter_retry(inst, now);
        }
        break;

    case TMP_CONTROLLER_STATE_RUNNING:
        if ((uint32_t)(now - inst->last_start_tick) >= TMP_CONTROLLER_READ_INTERVAL_MS)
        {
            inst->last_start_tick = now;
            status = Tmp102_StartReadTemperature(&inst->dev);
            if (status != TMP102_OK)
            {
                tmp_controller_handle_result(inst, status, 0, now);
            }
        }
        break;

    default:
        inst->state = TMP_CONTROLLER_STATE_CONFIGURING;
        break;
    }
}

bool TMP_CONTROLLER_IS_VALID(const tmp_controller_t *inst)
{
    return (inst != NULL) && inst->has_value &&
           ((uint32_t)(HAL_GetTick() - inst->last_valid_tick) < TMP_CONTROLLER_STALE_MS);
}

int32_t TMP_CONTROLLER_GET_TEMPERATURE_MC(const tmp_controller_t *inst)
{
    return (inst != NULL) ? inst->temperature_mC : 0;
}

/* ------------------------------------------------------------------ */
/* HAL-Callbacks und IRQ-Weiterleitung (ISR-Kontext)                   */
/* ------------------------------------------------------------------ */
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if (tmp_owner != NULL)
    {
        (void)Tmp102_OnTransferComplete(&tmp_owner->dev, hi2c);
    }
}

void HAL_I2C_MemTxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if (tmp_owner != NULL)
    {
        (void)Tmp102_OnTransferComplete(&tmp_owner->dev, hi2c);
    }
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
    if (tmp_owner != NULL)
    {
        (void)Tmp102_OnTransferError(&tmp_owner->dev, hi2c);
    }
}

void TMP_CONTROLLER_I2C_EV_IRQHandler(void)
{
    if ((tmp_owner != NULL) && (tmp_owner->dev.hi2c != NULL))
    {
        HAL_I2C_EV_IRQHandler(tmp_owner->dev.hi2c);
    }
}

void TMP_CONTROLLER_I2C_ER_IRQHandler(void)
{
    if ((tmp_owner != NULL) && (tmp_owner->dev.hi2c != NULL))
    {
        HAL_I2C_ER_IRQHandler(tmp_owner->dev.hi2c);
    }
}
