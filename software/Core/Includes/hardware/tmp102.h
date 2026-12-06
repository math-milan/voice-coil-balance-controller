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
 * @brief   Asynchroner Treiber fuer den Temperatursensor TMP102 (Texas Instruments)
 * @details Ziel: STM32F103 mit STM32 HAL (I2C, Interrupt-Betrieb). Alle
 *          I2C-Zugriffe laufen ueber HAL_I2C_Mem_Read_IT/Mem_Write_IT; keine
 *          Funktion blockiert.
 *
 *          Ablauf:
 *            1. Tmp102_Init()            - nur Handle anlegen, kein Buszugriff
 *            2. Tmp102_StartConfigure() / Tmp102_StartReadTemperature() /
 *               Tmp102_StartOneShot() / Tmp102_StartPollOneShot()
 *                                         - startet eine Operation
 *            3. Tmp102_Process()         - zyklisch im Vordergrund aufrufen;
 *                                          schaltet Teilschritte weiter,
 *                                          ueberwacht den Timeout und liefert
 *                                          TMP102_BUSY, bis die Operation
 *                                          abgeschlossen ist
 *            4. Tmp102_OnTransferComplete() / Tmp102_OnTransferError()
 *                                         - aus den HAL-I2C-Callbacks (ISR)
 *
 *          Der Treiber haelt keine globalen Variablen und definiert keine
 *          HAL-Callbacks; das Verdrahten uebernimmt der Aufrufer
 *          (siehe controllers/tmp_controller.h).
 */

#include "stm32f1xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 7-Bit-Adressen in Abhaengigkeit der ADD0-Beschaltung. */
#define TMP102_ADDR_ADD0_GND   (0x48U)
#define TMP102_ADDR_ADD0_VCC   (0x49U)
#define TMP102_ADDR_ADD0_SDA   (0x4AU)
#define TMP102_ADDR_ADD0_SCL   (0x4BU)

/** Standard-Timeout je Operation (HAL_GetTick, SysTick muss laufen). */
#define TMP102_DEFAULT_TIMEOUT_MS   (20U)

/**
 * Statuscodes. Die Wertebereiche trennen Fehlerklassen:
 *   0x00..0x0F  OK / Zustand / Parameter
 *   0x10..0x1F  Kommunikationsfehler (I2C)
 *   0x20..0x2F  Sensor antwortet, aber Daten/Konfiguration ungueltig
 */
typedef enum
{
    TMP102_OK                  = 0x00,
    TMP102_NOT_READY           = 0x01, /**< kein Fehler: One-Shot-Ergebnis noch nicht verfuegbar */
    TMP102_ERR_PARAM           = 0x02,
    TMP102_ERR_NOT_INITIALIZED = 0x03, /**< Init fehlt bzw. Konfiguration noch nicht erfolgreich */
    TMP102_ERR_MODE            = 0x04, /**< Funktion im aktuellen Modus nicht zulaessig */
    TMP102_BUSY                = 0x05, /**< kein Fehler: Operation laeuft noch */
    TMP102_IDLE                = 0x06, /**< keine Operation aktiv, kein neues Ergebnis */

    TMP102_ERR_I2C_NACK        = 0x10, /**< Adresse/Daten nicht bestaetigt */
    TMP102_ERR_I2C_BUS         = 0x11, /**< Bus-Fehler / Arbitration Lost */
    TMP102_ERR_I2C_TIMEOUT     = 0x12,
    TMP102_ERR_I2C_BUSY        = 0x13, /**< Peripherie belegt / Bus haengt */
    TMP102_ERR_I2C_OTHER       = 0x14,

    TMP102_ERR_DEVICE_MISMATCH = 0x20, /**< Config-Register unplausibel (kein TMP102?) */
    TMP102_ERR_VERIFY          = 0x21, /**< Ruecklesen der Konfiguration weicht ab */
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
    bool                    shutdown;       /**< true: SD = 1 (fuer One-Shot-Betrieb) */
} Tmp102_Config_t;

/** Initialisierer mit den Reset-Werten (0x60A0): 4 Hz, 12 Bit, kontinuierlich. */
#define TMP102_CONFIG_DEFAULT                                              \
    { TMP102_RATE_4HZ, TMP102_FAULTS_1, TMP102_ALERT_ACTIVE_LOW,           \
      TMP102_THERMOSTAT_COMPARATOR, false, false }

/** Laufende Operation (intern, zur Diagnose lesbar). */
typedef enum
{
    TMP102_OP_NONE = 0,
    TMP102_OP_CONFIGURE,       /**< Config lesen (Plausibilitaet), schreiben, verifizieren */
    TMP102_OP_READ_TEMP,       /**< Temperaturregister lesen */
    TMP102_OP_ONESHOT_START,   /**< Config mit OS = 1 schreiben */
    TMP102_OP_ONESHOT_POLL     /**< Config lesen, bei OS = 1 Temperatur lesen */
} Tmp102_Op_t;

/** Zustand des aktuell laufenden I2C-Transfers (wird aus der ISR gesetzt). */
typedef enum
{
    TMP102_XFER_IDLE = 0,
    TMP102_XFER_PENDING,
    TMP102_XFER_DONE,
    TMP102_XFER_ERROR
} Tmp102_Xfer_t;

/** Treiber-Handle (eine Instanz pro Sensor, vom Anwender angelegt). */
typedef struct
{
    I2C_HandleTypeDef *hi2c;          /**< uebergebener I2C-Handle */
    uint16_t           addr8;         /**< 7-Bit-Adresse << 1 (HAL-Format) */
    uint32_t           timeout_ms;    /**< Timeout je Operation, aenderbar nach Init */
    bool               extended_mode; /**< Spiegel von EM, bestimmt das Datenformat */
    bool               shutdown;      /**< Spiegel von SD */
    bool               initialized;   /**< Handle gueltig (nach Tmp102_Init) */
    bool               configured;    /**< Konfiguration erfolgreich verifiziert */

    /* Asynchroner Zustand */
    Tmp102_Op_t            op;
    uint8_t                step;           /**< Teilschritt innerhalb von op */
    volatile Tmp102_Xfer_t xfer;
    volatile uint32_t      i2c_error;      /**< HAL_I2C_GetError() beim Fehler */
    uint32_t               op_start_tick;
    uint16_t               cfg_word;       /**< zuletzt bekanntes Config-Register */
    uint16_t               cfg_target;     /**< zu schreibende Konfiguration */
    uint8_t                buf[2];         /**< DMA/IT-Puffer, MSB zuerst */
    int16_t                result_lsb16;   /**< letzte Temperatur [1/16 °C] */
} Tmp102_Handle_t;

/* ---- Initialisierung (kein Buszugriff) ---- */
Tmp102_Status_t Tmp102_Init(Tmp102_Handle_t *dev, I2C_HandleTypeDef *hi2c, uint8_t addr7);

/* ---- Operationen starten (nicht blockierend) ----
 * Rueckgabe TMP102_OK: Operation gestartet, Ergebnis ueber Tmp102_Process().
 * TMP102_ERR_I2C_BUSY: Treiber oder Bus belegt, spaeter erneut versuchen. */
Tmp102_Status_t Tmp102_StartConfigure(Tmp102_Handle_t *dev, const Tmp102_Config_t *cfg);
Tmp102_Status_t Tmp102_StartReadTemperature(Tmp102_Handle_t *dev);
/** One-Shot: setzt voraus, dass SD = 1 konfiguriert ist. */
Tmp102_Status_t Tmp102_StartOneShot(Tmp102_Handle_t *dev);
/** Ergebnis TMP102_NOT_READY, solange OS = 0; sonst Temperatur wie Read. */
Tmp102_Status_t Tmp102_StartPollOneShot(Tmp102_Handle_t *dev);

/**
 * @brief Schaltet die laufende Operation weiter (Vordergrund).
 * @param lsb16 optional; bei TMP102_OK nach einem Temperatur-Read gefuellt [1/16 °C]
 * @return TMP102_IDLE (nichts aktiv), TMP102_BUSY (laeuft), sonst Endstatus
 *         der gerade abgeschlossenen Operation (genau einmal geliefert).
 */
Tmp102_Status_t Tmp102_Process(Tmp102_Handle_t *dev, int16_t *lsb16);

/** true, solange eine Operation laeuft. */
bool Tmp102_IsBusy(const Tmp102_Handle_t *dev);

/** Bricht eine laufende Operation ab (z. B. vor einem Bus-Reset). */
void Tmp102_Abort(Tmp102_Handle_t *dev);

/* ---- Aus den HAL-I2C-Callbacks (ISR) aufrufen ----
 * Ignorieren Aufrufe, die nicht zu diesem Handle bzw. keinem laufenden
 * Transfer gehoeren; Rueckgabe true, wenn der Callback verbraucht wurde. */
bool Tmp102_OnTransferComplete(Tmp102_Handle_t *dev, I2C_HandleTypeDef *hi2c);
bool Tmp102_OnTransferError(Tmp102_Handle_t *dev, I2C_HandleTypeDef *hi2c);

/* ---- Umrechnung (reine Funktionen, ohne Hardwarezugriff) ---- */
Tmp102_Status_t Tmp102_DecodeTemperature(uint16_t raw_word, bool extended,
                                         int16_t *lsb16);
int32_t Tmp102_LsbToMilliCelsius(int16_t lsb16);
float   Tmp102_LsbToCelsius(int16_t lsb16);

#ifdef __cplusplus
}
#endif

#endif /* INCLUDES_TMP102_H_ */
