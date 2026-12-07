/*
 * can.h
 *
 *  Created on: Nov 14, 2026
 *      Author: gustj
 */

#ifndef INCLUDES_CAN_H_
#define INCLUDES_CAN_H_

/**
 * @file    can.h
 * @brief   Hardware-Abstraktionsschicht fuer den bxCAN (CAN1) des STM32F103.
 * @details Standardbetrieb: 500 kbit/s auf PA11 (CAN_RX) / PA12 (CAN_TX),
 *          kein AFIO-Remap. Kapselt HAL_CAN: Bit-Timing, Betriebsmodus,
 *          Hardware-Filter, nicht blockierendes Senden sowie Empfang ueber
 *          Interrupt und Empfangs-FIFO. Dazu kommt eine Fehler-/Statusabfrage
 *          (Bus-Off, Error-Warning/Passive, TEC/REC, Mailbox-/FIFO-Fuellstand).
 *
 *          Empfangsrahmen werden im Interruptkontext ueber einen Callback an
 *          die Anwendung gereicht. Wer keinen Callback nutzt, kann die FIFOs
 *          mit Can_ReadFrame() pollend und nicht blockierend auslesen.
 *
 *          Die Instanz (hcan1) gehoert diesem Modul, damit die festen
 *          CAN1-Interruptvektoren darauf zugreifen koennen.
 */

#include "stm32f1xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** CAN1-Handle, definiert in can.c. Extern sichtbar, damit MSP und die
 *  Interruptvektoren darauf zugreifen koennen. */
extern CAN_HandleTypeDef hcan1;

/* ------------------------------------------------------------------ */
/* Statuscodes. Die Wertebereiche trennen die Fehlerklassen:
 *   0x00..0x0F  OK / Zustand / Parameter
 *   0x10..0x1F  Bus-/Transferfehler
 *   0x20..0x2F  HAL-/Konfigurationsfehler
 */
/* ------------------------------------------------------------------ */
typedef enum
{
    CAN_OK                  = 0x00,
    CAN_NOT_READY           = 0x01, /**< kein Fehler: keine Daten / kein Platz */
    CAN_ERR_PARAM           = 0x02,
    CAN_ERR_NOT_INITIALIZED = 0x03,
    CAN_ERR_MODE            = 0x04, /**< im aktuellen Zustand nicht zulaessig */

    CAN_ERR_TX_MAILBOX_FULL = 0x10, /**< alle drei Sendemailboxen belegt */
    CAN_ERR_TX_FAILED       = 0x11, /**< Sendeanforderung abgelehnt */
    CAN_ERR_RX_EMPTY        = 0x12, /**< FIFO enthaelt keinen Rahmen */
    CAN_ERR_RX_OVERRUN      = 0x13, /**< FIFO-Ueberlauf: Rahmen verloren */

    CAN_ERR_HAL_INIT        = 0x20, /**< HAL_CAN_Init fehlgeschlagen */
    CAN_ERR_HAL_START       = 0x21, /**< HAL_CAN_Start fehlgeschlagen */
    CAN_ERR_HAL_FILTER      = 0x22  /**< HAL_CAN_ConfigFilter fehlgeschlagen */
} Can_Status_t;

#define CAN_IS_BUS_ERROR(s) (((uint32_t)(s) >= 0x10U) && ((uint32_t)(s) < 0x20U))

/* ------------------------------------------------------------------ */
/* Rahmen                                                              */
/* ------------------------------------------------------------------ */
typedef struct
{
    uint32_t id;      /**< 11 Bit (Std) bzw. 29 Bit (Ext) */
    uint32_t ide;     /**< CAN_ID_STD / CAN_ID_EXT */
    uint32_t rtr;     /**< CAN_RTR_DATA / CAN_RTR_REMOTE */
    uint8_t  dlc;     /**< 0..8 */
    uint8_t  data[8]; /**< Nutzdaten; nur die ersten dlc Bytes sind gueltig */
} Can_Frame_t;

/* ------------------------------------------------------------------ */
/* Betriebsart und Bit-Timing                                          */
/* ------------------------------------------------------------------ */
/** Bit-Timing fuer 500 kbit/s bei 36 MHz APB1-Takt (Tq = 250 ns):
 *  Prescaler 9 -> 8 Tq je Bit, Sample Point bei 75 % (BS1 = 5, BS2 = 2). */
#define CAN_PRESCALER_500K (9U)
#define CAN_SJW_500K       (CAN_SJW_1TQ)
#define CAN_BS1_500K       (CAN_BS1_5TQ)
#define CAN_BS2_500K       (CAN_BS2_2TQ)

typedef struct
{
    uint32_t      prescaler;             /**< 1..1024 */
    uint32_t      mode;                  /**< CAN_MODE_NORMAL/_LOOPBACK/_SILENT/_SILENT_LOOPBACK */
    uint32_t      sjw;                   /**< CAN_SJW_xTQ */
    uint32_t      bs1;                   /**< CAN_BS1_xTQ */
    uint32_t      bs2;                   /**< CAN_BS2_xTQ */
    FunctionalState auto_bus_off;        /**< automatische Bus-Off-Erholung */
    FunctionalState auto_wake_up;        /**< automatisches Aufwachen bei Busaktivitaet */
    FunctionalState auto_retransmission; /**< ENABLE: fehlerhafte Rahmen automatisch wiederholen */
    FunctionalState rx_fifo_locked;      /**< ENABLE: FIFO nicht ueberschreiben (statt Overrun) */
    FunctionalState tx_fifo_priority;    /**< ENABLE: Sende-Reihenfolge nach Anforderung */
} Can_Config_t;

/** Standardkonfiguration: 500 kbit/s, Normalbetrieb, Auto-Bus-Off an. */
#define CAN_CONFIG_500K_DEFAULT                                           \
    { CAN_PRESCALER_500K, CAN_MODE_NORMAL, CAN_SJW_500K,                  \
      CAN_BS1_500K, CAN_BS2_500K, ENABLE, ENABLE, ENABLE, DISABLE, DISABLE }

/* ------------------------------------------------------------------ */
/* Hardware-Filter                                                     */
/* ------------------------------------------------------------------ */
typedef struct
{
    uint32_t bank;  /**< Filterbank 0..13 (einzelne CAN-Instanz) */
    uint32_t fifo;  /**< CAN_FILTER_FIFO0 / CAN_FILTER_FIFO1 */
    uint32_t mode;  /**< CAN_FILTERMODE_IDMASK / CAN_FILTERMODE_IDLIST */
    uint32_t scale; /**< CAN_FILTERSCALE_16BIT / CAN_FILTERSCALE_32BIT */
    uint32_t ide;   /**< CAN_ID_STD / CAN_ID_EXT (nur bei 32-Bit-Skala) */
    uint32_t id;    /**< Vergleichs-ID (11 bzw. 29 Bit) */
    uint32_t mask;  /**< Maske; 0 = alle IDs akzeptieren (Maskenmodus) */
} Can_FilterConfig_t;

/* ------------------------------------------------------------------ */
/* Bus-/Fehlerstatus                                                   */
/* ------------------------------------------------------------------ */
typedef enum
{
    CAN_BUS_ERROR_ACTIVE  = 0, /**< Fehlerzaehler < 128 */
    CAN_BUS_ERROR_WARNING = 1, /**< 128 <= Fehlerzaehler < 256 */
    CAN_BUS_ERROR_PASSIVE = 2, /**< Error-Passive */
    CAN_BUS_OFF           = 3  /**< vom Bus abgekoppelt */
} Can_BusErrorState_t;

typedef struct
{
    HAL_CAN_StateTypeDef state;             /**< HAL-Zustand (RESET/READY/LISTENING/...) */
    Can_BusErrorState_t  bus_error;         /**< Zustand aus den Fehlerzaehlern */
    uint32_t             hal_error;         /**< HAL_CAN_ERROR_* Code (hcan.ErrorCode) */
    uint32_t             last_error_code;   /**< LEC: letzter Fehler von der Leitung */
    uint8_t              tx_error_counter;  /**< TEC (0..255) */
    uint8_t              rx_error_counter;  /**< REC (0..255) */
    uint8_t              tx_free_mailboxes; /**< freie Sendemailboxen (0..3) */
    uint8_t              rx_pending_fifo0;  /**< wartende Rahmen in FIFO0 */
    uint8_t              rx_pending_fifo1;  /**< wartende Rahmen in FIFO1 */
    bool                 rx_overrun;        /**< FIFO-Ueberlauf seit dem letzten Aufruf */
    uint32_t             error_count;       /**< Anzahl Fehler-Callbacks seit Reset */
    bool                 started;           /**< CAN gestartet (LISTENING) */
} Can_BusStatus_t;

/** Empfangs-Callback: wird im Interruptkontext je Rahmen aufgerufen. */
typedef void (*Can_RxCallback_t)(const Can_Frame_t *frame, void *context);

/** Sende-Callback: wird im Interruptkontext aufgerufen, sobald eine
 *  Sendemailbox frei geworden ist (erfolgreich oder abgebrochen). */
typedef void (*Can_TxCallback_t)(void *context);

/* ------------------------------------------------------------------ */
/* API                                                                 */
/* ------------------------------------------------------------------ */
/* Initialisierung: legt Bit-Timing und Betriebsart fest (HAL_CAN_Init).
 * Muss vor Can_Start() aufgerufen werden. Filter danach konfigurieren. */
Can_Status_t Can_Init(const Can_Config_t *cfg);

/* Startet den CAN-Zustandsautomaten, aktiviert die Interrupts (RX FIFO0/1,
 * Fehler) und schaltet die NVIC-Vektoren frei. */
Can_Status_t Can_Start(void);

/* Stoppt den CAN und sperrt die Interrupts wieder. */
Can_Status_t Can_Stop(void);

/* Konfiguriert eine Filterbank; Can_FilterAcceptAll() ist der Durchlass-Filter. */
Can_Status_t Can_ConfigFilter(const Can_FilterConfig_t *cfg);
Can_Status_t Can_FilterAcceptAll(void);

/* Nicht blockierend: legt den Rahmen in die naechste freie Mailbox und kehrt
 * sofort zurueck. CAN_ERR_TX_MAILBOX_FULL, wenn keine Mailbox frei ist. */
Can_Status_t Can_Send(const Can_Frame_t *frame);
uint8_t      Can_GetFreeTxMailboxes(void);

/* Registriert/entfernt den Empfangs-Callback (NULL zum Abmelden). */
void Can_SetRxCallback(Can_RxCallback_t callback, void *context);

/* Registriert/entfernt den Sende-Callback (NULL zum Abmelden). */
void Can_SetTxCallback(Can_TxCallback_t callback, void *context);

/* Liest einen Rahmen pollend aus einem Empfangs-FIFO.
 * fifo: CAN_RX_FIFO0 oder CAN_RX_FIFO1. CAN_ERR_RX_EMPTY, wenn leer. */
Can_Status_t Can_ReadFrame(uint32_t fifo, Can_Frame_t *frame);

/* Aktueller Bus-/Fehlerstatus. CAN_ERR_NOT_INITIALIZED, solange keine Init
 * erfolgt ist. */
Can_Status_t Can_GetBusStatus(Can_BusStatus_t *status);

#ifdef __cplusplus
}
#endif

#endif /* INCLUDES_CAN_H_ */
