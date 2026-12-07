/*
 * tmp_controller.h
 *
 * Betreibt den TMP102 (MOSFET-Temperatur) asynchron ueber I2C1 im
 * Interrupt-Betrieb: Konfiguration beim Start, zyklisches Lesen,
 * Timeout-/Fehlerbehandlung mit Neukonfiguration und Bus-Recovery.
 *
 * Der Controller besitzt die HAL-I2C-Callbacks (HAL_I2C_MemRxCpltCallback,
 * HAL_I2C_MemTxCpltCallback, HAL_I2C_ErrorCallback) und die I2C1-IRQ-
 * Weiterleitung. Der Sensor-Controller besitzt eine Instanz und ruft nur
 * INIT/UPDATE/GET auf; die TMP102-Logik bleibt hier.
 */

#ifndef CONTROLLERS_TMP_CONTROLLER_H_
#define CONTROLLERS_TMP_CONTROLLER_H_

#include <stdbool.h>
#include <stdint.h>

#include "stm32f1xx_hal.h"
#include "hardware/tmp102.h"

typedef enum
{
    TMP_CONTROLLER_STATE_CONFIGURING = 0, /* Konfiguration laeuft bzw. steht an */
    TMP_CONTROLLER_STATE_RUNNING,         /* zyklisches Lesen */
    TMP_CONTROLLER_STATE_RETRY_WAIT       /* Fehler, wartet auf Neukonfiguration */
} tmp_controller_state_t;

typedef struct
{
    Tmp102_Handle_t dev;
    tmp_controller_state_t state;

    int32_t  temperature_mC;      /* letzter gueltiger Messwert */
    uint32_t last_valid_tick;     /* HAL_GetTick() des letzten gueltigen Werts */
    uint32_t last_start_tick;     /* letzter Lese-/Konfigurationsstart */
    bool     has_value;           /* mindestens ein gueltiger Wert seit Start */

    uint8_t  consecutive_errors;
    Tmp102_Status_t last_error;   /* zuletzt aufgetretener Fehler (Diagnose) */
    uint32_t error_count;         /* Fehler gesamt (Diagnose) */
} tmp_controller_t;

/* Legt den Handle an (kein Buszugriff) und stoesst die Konfiguration an.
 * Rueckgabe false nur bei ungueltigen Parametern. */
bool TMP_CONTROLLER_INIT(tmp_controller_t *inst, I2C_HandleTypeDef *hi2c);

/* Niedrig priorisiert im Vordergrund aufrufen; blockiert nie. */
void TMP_CONTROLLER_UPDATE(tmp_controller_t *inst);

/* true, wenn ein Messwert vorliegt, der nicht aelter als
 * TMP_CONTROLLER_STALE_MS ist. */
bool TMP_CONTROLLER_IS_VALID(const tmp_controller_t *inst);
int32_t TMP_CONTROLLER_GET_TEMPERATURE_MC(const tmp_controller_t *inst);

/* Aus I2C1_EV_IRQHandler / I2C1_ER_IRQHandler aufrufen. */
void TMP_CONTROLLER_I2C_EV_IRQHandler(void);
void TMP_CONTROLLER_I2C_ER_IRQHandler(void);

#endif /* CONTROLLERS_TMP_CONTROLLER_H_ */
