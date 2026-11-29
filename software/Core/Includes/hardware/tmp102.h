/*
 * tmp102.h
 *
 *  Created on: Nov 10, 2026
 *      Author: gustj
 */

#ifndef INCLUDES_TMP102_H_
#define INCLUDES_TMP102_H_

/**
 * @file    tmp102.h
 * @brief   Treiber für den digitalen Temperatursensor TMP102 (Texas Instruments)
 * @details Ziel: STM32F103 mit STM32 HAL (I2C). Der I2C-Handle wird bei der
 *          Initialisierung übergeben, der Treiber hält keine globalen Variablen.
 *          Nicht thread-sicher: pro Sensor ein Handle, Zugriffe serialisieren.
 */
#ifndef TMP102_H
#define TMP102_H

#include "stm32f1xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif
#include <stm32f1xx_hal_i2c.h>

/** 7-Bit-Adressen in Abhängigkeit der ADD0-Beschaltung. */
#define TMP102_ADDR_ADD0_GND   (0x48U)
#define TMP102_ADDR_ADD0_VCC   (0x49U)
#define TMP102_ADDR_ADD0_SDA   (0x4AU)
#define TMP102_ADDR_ADD0_SCL   (0x4BU)

/** Standard-Timeout je I2C-Transfer (HAL nutzt HAL_GetTick, SysTick muss laufen). */
#define TMP102_DEFAULT_TIMEOUT_MS   (20U)

/**
 * Statuscodes. Die Wertebereiche trennen Fehlerklassen:
 *   0x00..0x0F  OK / Zustand / Parameter
 *   0x10..0x1F  Kommunikationsfehler (I2C)
 *   0x20..0x2F  Sensor antwortet, aber Daten/Konfiguration ungültig
 */
typedef enum
{
    TMP102_OK                  = 0x00,
    TMP102_NOT_READY           = 0x01, /**< kein Fehler: Ergebnis noch nicht verfügbar */
    TMP102_ERR_PARAM           = 0x02,
    TMP102_ERR_NOT_INITIALIZED = 0x03,
    TMP102_ERR_MODE            = 0x04, /**< Funktion im aktuellen Modus nicht zulässig */

    TMP102_ERR_I2C_NACK        = 0x10, /**< Adresse/Daten nicht bestätigt */
    TMP102_ERR_I2C_BUS         = 0x11, /**< Bus-Fehler / Arbitration Lost */
    TMP102_ERR_I2C_TIMEOUT     = 0x12,
    TMP102_ERR_I2C_BUSY        = 0x13, /**< Peripherie belegt / Bus hängt */
    TMP102_ERR_I2C_OTHER       = 0x14,

    TMP102_ERR_DEVICE_MISMATCH = 0x20, /**< Config-Register unplausibel (kein TMP102?) */
    TMP102_ERR_VERIFY          = 0x21, /**< Rücklesen der Konfiguration weicht ab */
    TMP102_ERR_DATA_INVALID    = 0x22  /**< Temperaturwort passt nicht zum Format */
} Tmp102_Status_t;

#define TMP102_IS_COMM_ERROR(s) (((uint32_t)(s) >= 0x10U) && ((uint32_t)(s) < 0x20U))
#define TMP102_IS_DATA_ERROR(s) (((uint32_t)(s) >= 0x20U) && ((uint32_t)(s) < 0x30U))

/** Konvertierungsrate (CR1:CR0). */
typedef enum
{
    TMP102_RATE_0_25HZ = 0,
    TMP102_RATE_1HZ    = 1,
    TMP102_RATE_4HZ    = 2,  /**< Reset-Wert */
    TMP102_RATE_8HZ    = 3
} Tmp102_Rate_t;

/** Fault Queue (F1:F0): Anzahl aufeinanderfolgender Fehler bis ALERT. */
typedef enum
{
    TMP102_FAULTS_1 = 0,
    TMP102_FAULTS_2 = 1,
    TMP102_FAULTS_4 = 2,
    TMP102_FAULTS_6 = 3
} Tmp102_FaultQueue_t;

typedef enum
{
    TMP102_ALERT_ACTIVE_LOW  = 0,  /**< POL = 0 (Reset) */
    TMP102_ALERT_ACTIVE_HIGH = 1
} Tmp102_AlertPolarity_t;

typedef enum
{
    TMP102_THERMOSTAT_COMPARATOR = 0,  /**< TM = 0 (Reset) */
    TMP102_THERMOSTAT_INTERRUPT  = 1
} Tmp102_ThermostatMode_t;

/** Konfiguration (entspricht den schreibbaren Bits des Configuration Registers). */
typedef struct
{
    Tmp102_Rate_t           conv_rate;
    Tmp102_FaultQueue_t     fault_queue;
    Tmp102_AlertPolarity_t  alert_polarity;
    Tmp102_ThermostatMode_t thermostat_mode;
    bool                    extended_mode;  /**< true: 13 Bit (EM = 1) */
    bool                    shutdown;       /**< true: SD = 1 (für One-Shot-Betrieb) */
} Tmp102_Config_t;

/** Initialisierer mit den Reset-Werten (0x60A0): 4 Hz, 12 Bit, kontinuierlich. */
#define TMP102_CONFIG_DEFAULT                                              \
    { TMP102_RATE_4HZ, TMP102_FAULTS_1, TMP102_ALERT_ACTIVE_LOW,           \
      TMP102_THERMOSTAT_COMPARATOR, false, false }

/** Treiber-Handle (eine Instanz pro Sensor, vom Anwender angelegt). */
typedef struct
{
    I2C_HandleTypeDef *hi2c;         /**< übergebener I2C-Handle */
    uint16_t           addr8;        /**< 7-Bit-Adresse << 1 (HAL-Format) */
    uint32_t           timeout_ms;   /**< Timeout je Transfer, änderbar nach Init */
    bool               extended_mode;/**< Spiegel von EM, bestimmt das Datenformat */
    bool               shutdown;     /**< Spiegel von SD */
    bool               initialized;
} Tmp102_Handle_t;

/* ---- Initialisierung und Konfiguration ---- */
Tmp102_Status_t Tmp102_Init(Tmp102_Handle_t *dev, I2C_HandleTypeDef *hi2c,
                            uint8_t addr7, const Tmp102_Config_t *cfg);
Tmp102_Status_t Tmp102_SetConfig(Tmp102_Handle_t *dev, const Tmp102_Config_t *cfg);
Tmp102_Status_t Tmp102_ReadConfigRaw(Tmp102_Handle_t *dev, uint16_t *cfg_raw);
Tmp102_Status_t Tmp102_WriteConfigRaw(Tmp102_Handle_t *dev, uint16_t cfg_raw);

/* ---- Messung (nicht blockierend) ---- */
/** Liest das Temperaturregister (letztes Konvertierungsergebnis). Ergebnis in 1/16 °C. */
Tmp102_Status_t Tmp102_ReadTemperatureRaw(const Tmp102_Handle_t *dev, int16_t *lsb16);

/** One-Shot: setzt voraus, dass SD = 1 ist und keine Konvertierung läuft. */
Tmp102_Status_t Tmp102_StartOneShot(Tmp102_Handle_t *dev);
/** Liefert TMP102_NOT_READY, solange OS = 0 ist; sonst das Ergebnis in 1/16 °C. */
Tmp102_Status_t Tmp102_PollOneShot(Tmp102_Handle_t *dev, int16_t *lsb16);

/* ---- Umrechnung (reine Funktionen, ohne Hardwarezugriff) ---- */
Tmp102_Status_t Tmp102_DecodeTemperature(uint16_t raw_word, bool extended,
                                         int16_t *lsb16);
int32_t Tmp102_LsbToMilliCelsius(int16_t lsb16);
float   Tmp102_LsbToCelsius(int16_t lsb16);

#ifdef __cplusplus
}
#endif

#endif /* TMP102_H */

#endif /* INCLUDES_TMP102_H_ */
