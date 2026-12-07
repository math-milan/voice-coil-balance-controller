/*
 * can.c
 *
 *  Created on: Nov 14, 2026
 *      Author: gustj
 */

/**
 * @file    can.c
 * @brief   Hardware-Abstraktionsschicht fuer den bxCAN (CAN1) des STM32F103.
 *
 * Aufbau: 1. Instanz und interner Zustand, 2. Interrupt-Masken,
 *          3. Filteraufbau, 4. Initialisierung/Start/Stop, 5. Senden,
 *          6. Empfangen, 7. Bus-/Fehlerstatus, 8. ISR-Handler und Callbacks.
 *
 * Betrieb: Standard 500 kbit/s auf PA11 (CAN_RX) / PA12 (CAN_TX), kein
 * AFIO-Remap. Die Low-Level-Initialisierung (Takt, Pins, NVIC) liegt in
 * stm32f1xx_hal_msp.c (HAL_CAN_MspInit). Der Handle hcan1 gehoert diesem
 * Modul, damit die festen CAN1-Interruptvektoren darauf zugreifen koennen.
 */
#include "hardware/can.h"
#include <stddef.h>
#include <string.h>

/* ========================================================================== */
/* 1. Instanz und interner Zustand                                            */
/* ========================================================================== */
/* Der HAL-Handle des Moduls; extern sichtbar ueber can.h. */
CAN_HandleTypeDef hcan1;

/* Laufzeitzustand (nicht in den Handle gelegt, um HAL-Interna zu schonen). */
static bool              can_initialized = false;
static Can_RxCallback_t  rx_callback     = NULL;
static void             *rx_context      = NULL;
static Can_TxCallback_t  tx_callback     = NULL;
static void             *tx_context      = NULL;
static volatile uint32_t can_error_count = 0U;
static volatile bool     can_rx_overrun  = false;

/* Einzelne CAN-Instanz (STM32F103): 14 Filterbaenke (0..13). */
#define CAN_FILTER_BANK_MAX (13U)

/* ========================================================================== */
/* 2. Interrupt-Masken                                                        */
/* ========================================================================== */
/* Empfangs-FIFOs. Diese Interrupts werden nur solange freigeschaltet, wie ein
 * Empfangs-Callback registriert ist (siehe can_set_fifo_notification()). Ohne
 * Callback bleibt die FIFO-Interruptquelle aus, damit die Anwendung pollend
 * mit Can_ReadFrame() arbeiten kann, ohne einen Interrupt-Sturm auszuloesen. */
#define CAN_RX_FIFO_ITS (CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_RX_FIFO1_MSG_PENDING)

/* Fehler- und Ueberlaufmeldungen. Dauerhaft aktiv. */
/* Sendemailbox frei: dauerhaft aktiv, ruft ggf. den Sende-Callback. */
#define CAN_TX_ITS      (CAN_IT_TX_MAILBOX_EMPTY)

#define CAN_ERROR_ITS   (CAN_IT_ERROR_WARNING | CAN_IT_ERROR_PASSIVE | \
                         CAN_IT_BUSOFF | CAN_IT_LAST_ERROR_CODE | CAN_IT_ERROR)

/* ========================================================================== */
/* 3. Filteraufbau                                                            */
/* ========================================================================== */
/*
 * Das bxCAN-Filterregister ist im 32-Bit-Modus wie folgt belegt:
 *   [31:21] STID[10:0]   [20:3] EXID[17:0]   [2] IDE   [1] RTR   [0] 0
 * Bei Standardrahmen stehen die 11 ID-Bits in STID (-> um 5 nach links
 * schieben, um sie in den oberen 16 Bit von FxR1 abzulegen). Bei erweiterten
 * Rahmen teilen sich STID und EXID die 29 ID-Bits.
 *
 * Der uebergebene Maskenwert deckt nur die ID-Bits ab; IDE und RTR bleiben
 * ohne gesetzte Maskenbits "don't care". Eine Maske von 0 akzeptiert daher
 * jede ID (siehe Can_FilterAcceptAll()).
 */
static void can_build_filter32(uint32_t ide, uint32_t id, uint32_t mask,
                               CAN_FilterTypeDef *filter)
{
    if (ide == CAN_ID_EXT)
    {
        filter->FilterIdHigh     = (uint16_t)((id >> 13) & 0xFFFFU);
        filter->FilterIdLow      = (uint16_t)(((id << 3) & 0xFFFFU) | CAN_ID_EXT);
        filter->FilterMaskIdHigh = (uint16_t)((mask >> 13) & 0xFFFFU);
        filter->FilterMaskIdLow  = (uint16_t)(((mask << 3) & 0xFFFFU) | CAN_ID_EXT);
    }
    else
    {
        /* Standard: 11 ID-Bits in STID, EXID/IDE/RTR unbesetzt. */
        filter->FilterIdHigh     = (uint16_t)((id << 5) & 0xFFFFU);
        filter->FilterIdLow      = 0U;
        filter->FilterMaskIdHigh = (uint16_t)((mask << 5) & 0xFFFFU);
        filter->FilterMaskIdLow  = 0U;
    }
}

/* 16-Bit-Skala: eine Bank traegt zwei 16-Bit-Filter. Da die Schnittstelle nur
 * ein ID/Masken-Paar kennt, wird es auf beide Elemente angewendet; das
 * verhaelt sich fuer den ueblichen Einzelfilter-Fall wie der 32-Bit-Modus. */
static void can_build_filter16(uint32_t id, uint32_t mask,
                               CAN_FilterTypeDef *filter)
{
    uint16_t id_field   = (uint16_t)((id << 5) & 0xFFFFU);
    uint16_t mask_field = (uint16_t)((mask << 5) & 0xFFFFU);

    filter->FilterIdHigh     = id_field;
    filter->FilterIdLow      = id_field;
    filter->FilterMaskIdHigh = mask_field;
    filter->FilterMaskIdLow  = mask_field;
}

/* ========================================================================== */
/* 4. Initialisierung, Start, Stop                                            */
/* ========================================================================== */
Can_Status_t Can_Init(const Can_Config_t *cfg)
{
    Can_Status_t status = CAN_OK;

    if ((cfg == NULL) || (cfg->prescaler == 0U) || (cfg->prescaler > 1024U))
    {
        status = CAN_ERR_PARAM;
    }
    else
    {
        hcan1.Instance = CAN1;

        hcan1.Init.Prescaler             = cfg->prescaler;
        hcan1.Init.Mode                  = cfg->mode;
        hcan1.Init.SyncJumpWidth         = cfg->sjw;
        hcan1.Init.TimeSeg1              = cfg->bs1;
        hcan1.Init.TimeSeg2              = cfg->bs2;
        hcan1.Init.TimeTriggeredMode     = DISABLE;
        hcan1.Init.AutoBusOff            = cfg->auto_bus_off;
        hcan1.Init.AutoWakeUp            = cfg->auto_wake_up;
        hcan1.Init.AutoRetransmission    = cfg->auto_retransmission;
        hcan1.Init.ReceiveFifoLocked     = cfg->rx_fifo_locked;
        hcan1.Init.TransmitFifoPriority  = cfg->tx_fifo_priority;

        if (HAL_CAN_Init(&hcan1) != HAL_OK)
        {
            can_initialized = false;
            status = CAN_ERR_HAL_INIT;
        }
        else
        {
            can_initialized = true;
        }
    }
    return status;
}

/* Freigabe/Sperre der Empfangs-FIFO-Interrupts. Nur im laufenden Betrieb
 * (LISTENING) zulaessig; vor Can_Start() bleibt die Quelle ohnehin aus. */
static void can_set_fifo_notification(bool enable)
{
    if (hcan1.State != HAL_CAN_STATE_LISTENING)
    {
        return;
    }

    if (enable)
    {
        (void)HAL_CAN_ActivateNotification(&hcan1, CAN_RX_FIFO_ITS);
    }
    else
    {
        (void)HAL_CAN_DeactivateNotification(&hcan1, CAN_RX_FIFO_ITS);
    }
}

Can_Status_t Can_Start(void)
{
    Can_Status_t status = CAN_OK;

    if (!can_initialized)
    {
        status = CAN_ERR_NOT_INITIALIZED;
    }
    else if (HAL_CAN_Start(&hcan1) != HAL_OK)
    {
        status = CAN_ERR_HAL_START;
    }
    else if (HAL_CAN_ActivateNotification(&hcan1, CAN_ERROR_ITS | CAN_TX_ITS) != HAL_OK)
    {
        status = CAN_ERR_HAL_START;
    }
    else
    {
        /* Die FIFO-Interrupts nur einschalten, wenn bereits ein Empfangs-
         * Callback registriert ist (sonst pollender Betrieb). */
        can_set_fifo_notification(rx_callback != NULL);
    }
    return status;
}

Can_Status_t Can_Stop(void)
{
    Can_Status_t status = CAN_OK;

    if (!can_initialized)
    {
        status = CAN_ERR_NOT_INITIALIZED;
    }
    else if (hcan1.State != HAL_CAN_STATE_LISTENING)
    {
        /* Bereits gestoppt: nichts zu tun. */
        status = CAN_OK;
    }
    else
    {
        (void)HAL_CAN_DeactivateNotification(&hcan1, CAN_RX_FIFO_ITS | CAN_ERROR_ITS | CAN_TX_ITS);

        HAL_NVIC_DisableIRQ(USB_HP_CAN1_TX_IRQn);
        HAL_NVIC_DisableIRQ(USB_LP_CAN1_RX0_IRQn);
        HAL_NVIC_DisableIRQ(CAN1_RX1_IRQn);
        HAL_NVIC_DisableIRQ(CAN1_SCE_IRQn);

        if (HAL_CAN_Stop(&hcan1) != HAL_OK)
        {
            status = CAN_ERR_MODE;
        }
    }
    return status;
}

/* ========================================================================== */
/* 5. Filter konfigurieren                                                    */
/* ========================================================================== */
Can_Status_t Can_ConfigFilter(const Can_FilterConfig_t *cfg)
{
    Can_Status_t status = CAN_OK;
    CAN_FilterTypeDef filter;

    if ((cfg == NULL) || (cfg->bank > CAN_FILTER_BANK_MAX))
    {
        status = CAN_ERR_PARAM;
    }
    else if (!can_initialized)
    {
        status = CAN_ERR_NOT_INITIALIZED;
    }
    else
    {
        (void)memset(&filter, 0, sizeof(filter));

        filter.FilterBank           = cfg->bank;
        filter.FilterFIFOAssignment = cfg->fifo;
        filter.FilterMode           = cfg->mode;
        filter.FilterScale          = cfg->scale;
        filter.FilterActivation     = ENABLE;
        filter.SlaveStartFilterBank = 14U;   /* einzelne CAN-Instanz: ohne Bedeutung */

        if (cfg->scale == CAN_FILTERSCALE_16BIT)
        {
            can_build_filter16(cfg->id, cfg->mask, &filter);
        }
        else
        {
            can_build_filter32(cfg->ide, cfg->id, cfg->mask, &filter);
        }

        if (HAL_CAN_ConfigFilter(&hcan1, &filter) != HAL_OK)
        {
            status = CAN_ERR_HAL_FILTER;
        }
    }
    return status;
}

Can_Status_t Can_FilterAcceptAll(void)
{
    Can_FilterConfig_t cfg;

    cfg.bank  = 0U;
    cfg.fifo  = CAN_FILTER_FIFO0;
    cfg.mode  = CAN_FILTERMODE_IDMASK;
    cfg.scale = CAN_FILTERSCALE_32BIT;
    cfg.ide   = CAN_ID_STD;
    cfg.id    = 0U;
    cfg.mask  = 0U;   /* alle Maskenbits 0 -> jede ID wird akzeptiert */

    return Can_ConfigFilter(&cfg);
}

/* ========================================================================== */
/* 6. Senden (nicht blockierend)                                              */
/* ========================================================================== */
Can_Status_t Can_Send(const Can_Frame_t *frame)
{
    Can_Status_t status = CAN_OK;
    CAN_TxHeaderTypeDef tx;
    uint32_t mailbox = 0U;

    if (frame == NULL)
    {
        status = CAN_ERR_PARAM;
    }
    else if (!can_initialized)
    {
        status = CAN_ERR_NOT_INITIALIZED;
    }
    else if (frame->dlc > 8U)
    {
        status = CAN_ERR_PARAM;
    }
    else if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0U)
    {
        status = CAN_ERR_TX_MAILBOX_FULL;
    }
    else
    {
        tx.StdId            = (frame->ide == CAN_ID_EXT) ? 0U : frame->id;
        tx.ExtId            = (frame->ide == CAN_ID_EXT) ? frame->id : 0U;
        tx.IDE              = frame->ide;
        tx.RTR              = frame->rtr;
        tx.DLC              = frame->dlc;
        tx.TransmitGlobalTime = DISABLE;

        /* HAL_CAN_AddTxMessage liest Kopf und Daten sofort in die Mailbox;
         * der Cast auf uint8_t* ist daher unkritisch. */
        if (HAL_CAN_AddTxMessage(&hcan1, &tx, (uint8_t *)frame->data, &mailbox) != HAL_OK)
        {
            status = CAN_ERR_TX_FAILED;
        }
    }
    return status;
}

uint8_t Can_GetFreeTxMailboxes(void)
{
    if (!can_initialized)
    {
        return 0U;
    }
    return (uint8_t)HAL_CAN_GetTxMailboxesFreeLevel(&hcan1);
}

/* ========================================================================== */
/* 7. Empfangen                                                               */
/* ========================================================================== */
/* Gemeinsamer Empfangspfad: Rahmen aus der FIFO holen und in Can_Frame_t
 * ueberfuehren. Rueckgabe CAN_ERR_RX_EMPTY, wenn die FIFO leer ist. */
static Can_Status_t can_fetch_frame(uint32_t fifo, Can_Frame_t *frame)
{
    CAN_RxHeaderTypeDef rx;

    if (HAL_CAN_GetRxFifoFillLevel(&hcan1, fifo) == 0U)
    {
        return CAN_ERR_RX_EMPTY;
    }
    if (HAL_CAN_GetRxMessage(&hcan1, fifo, &rx, frame->data) != HAL_OK)
    {
        return CAN_ERR_RX_EMPTY;
    }

    frame->ide = rx.IDE;
    frame->rtr = rx.RTR;
    frame->dlc = (uint8_t)rx.DLC;
    frame->id  = (rx.IDE == CAN_ID_EXT) ? rx.ExtId : rx.StdId;

    return CAN_OK;
}

Can_Status_t Can_ReadFrame(uint32_t fifo, Can_Frame_t *frame)
{
    Can_Status_t status = CAN_OK;

    if ((frame == NULL) || ((fifo != CAN_RX_FIFO0) && (fifo != CAN_RX_FIFO1)))
    {
        status = CAN_ERR_PARAM;
    }
    else if (!can_initialized)
    {
        status = CAN_ERR_NOT_INITIALIZED;
    }
    else
    {
        status = can_fetch_frame(fifo, frame);
    }
    return status;
}

void Can_SetRxCallback(Can_RxCallback_t callback, void *context)
{
    rx_callback = callback;
    rx_context  = context;

    /* FIFO-Interrupts passend zum Callback ein-/ausschalten. */
    can_set_fifo_notification(callback != NULL);
}

void Can_SetTxCallback(Can_TxCallback_t callback, void *context)
{
    tx_callback = NULL;     /* nie ein halb gesetztes Paar sehen */
    tx_context  = context;
    tx_callback = callback;
}

/* ========================================================================== */
/* 8. Bus- und Fehlerstatus                                                   */
/* ========================================================================== */
Can_Status_t Can_GetBusStatus(Can_BusStatus_t *status)
{
    Can_Status_t result = CAN_OK;
    uint32_t esr;
    bool overrun;

    if (status == NULL)
    {
        result = CAN_ERR_PARAM;
    }
    else if (!can_initialized)
    {
        result = CAN_ERR_NOT_INITIALIZED;
    }
    else
    {
        (void)memset(status, 0, sizeof(*status));

        esr = CAN1->ESR;

        status->state            = HAL_CAN_GetState(&hcan1);
        status->hal_error        = HAL_CAN_GetError(&hcan1);
        status->tx_error_counter = (uint8_t)((esr & CAN_ESR_TEC) >> CAN_ESR_TEC_Pos);
        status->rx_error_counter = (uint8_t)((esr & CAN_ESR_REC) >> CAN_ESR_REC_Pos);
        status->last_error_code  = (esr & CAN_ESR_LEC) >> CAN_ESR_LEC_Pos;

        if ((esr & CAN_ESR_BOFF) != 0U)
        {
            status->bus_error = CAN_BUS_OFF;
        }
        else if ((esr & CAN_ESR_EPVF) != 0U)
        {
            status->bus_error = CAN_BUS_ERROR_PASSIVE;
        }
        else if ((esr & CAN_ESR_EWGF) != 0U)
        {
            status->bus_error = CAN_BUS_ERROR_WARNING;
        }
        else
        {
            status->bus_error = CAN_BUS_ERROR_ACTIVE;
        }

        status->tx_free_mailboxes = (uint8_t)HAL_CAN_GetTxMailboxesFreeLevel(&hcan1);
        status->rx_pending_fifo0  = (uint8_t)HAL_CAN_GetRxFifoFillLevel(&hcan1, CAN_RX_FIFO0);
        status->rx_pending_fifo1  = (uint8_t)HAL_CAN_GetRxFifoFillLevel(&hcan1, CAN_RX_FIFO1);

        /* Ueberlauf: das im Interrupt gesetzte Latch und die aktuell gesetzten
         * Hardware-Flags. Die Flags werden quittiert, damit nur neue Ueber-
         * laeufe seit dem letzten Aufruf gemeldet werden. */
        overrun = can_rx_overrun;
        can_rx_overrun = false;

        if ((CAN1->RF0R & CAN_RF0R_FOVR0) != 0U)
        {
            overrun = true;
            CAN1->RF0R |= CAN_RF0R_FOVR0;   /* schreib-1-zum-Loeschen */
        }
        if ((CAN1->RF1R & CAN_RF1R_FOVR1) != 0U)
        {
            overrun = true;
            CAN1->RF1R |= CAN_RF1R_FOVR1;
        }
        status->rx_overrun = overrun;

        status->error_count = can_error_count;
        status->started     = (hcan1.State == HAL_CAN_STATE_LISTENING);
    }
    return result;
}

/* ========================================================================== */
/* 9. Interrupt-Handler und HAL-Callbacks                                     */
/* ========================================================================== */
/*
 * STM32F103 (einzelne CAN-Instanz, kein Remap): Die Vektoren heissen
 *   USB_HP_CAN_TX_IRQHandler   -> CAN TX  (IRQ 19)
 *   USB_LP_CAN_RX0_IRQHandler  -> CAN RX0 (IRQ 20)
 *   CAN_RX1_IRQHandler         -> CAN RX1 (IRQ 21)
 *   CAN_SCE_IRQHandler         -> CAN SCE (IRQ 22, Status/Fehler)
 * Alle leiten an denselben HAL-Handler weiter; die NVIC-Freigabe erfolgt in
 * HAL_CAN_MspInit() (stm32f1xx_hal_msp.c).
 */
void USB_HP_CAN_TX_IRQHandler(void)
{
    HAL_CAN_IRQHandler(&hcan1);
}

void USB_LP_CAN_RX0_IRQHandler(void)
{
    HAL_CAN_IRQHandler(&hcan1);
}

void CAN_RX1_IRQHandler(void)
{
    HAL_CAN_IRQHandler(&hcan1);
}

void CAN_SCE_IRQHandler(void)
{
    HAL_CAN_IRQHandler(&hcan1);
}

/* Ein Rahmen liegt in FIFO0 bereit: sofort auslesen (FIFO entlasten) und an
 * die Anwendung reichen. Wird nur bei registriertem Callback aktiviert. */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    Can_Frame_t frame;

    if ((hcan->Instance == CAN1) && (rx_callback != NULL))
    {
        if (can_fetch_frame(CAN_RX_FIFO0, &frame) == CAN_OK)
        {
            rx_callback(&frame, rx_context);
        }
    }
}

void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    Can_Frame_t frame;

    if ((hcan->Instance == CAN1) && (rx_callback != NULL))
    {
        if (can_fetch_frame(CAN_RX_FIFO1, &frame) == CAN_OK)
        {
            rx_callback(&frame, rx_context);
        }
    }
}

/* Sendemailbox frei (Erfolg oder Abbruch): Sende-Callback benachrichtigen. */
static void can_tx_mailbox_free(CAN_HandleTypeDef *hcan)
{
    if ((hcan->Instance == CAN1) && (tx_callback != NULL))
    {
        tx_callback(tx_context);
    }
}

void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef *hcan) { can_tx_mailbox_free(hcan); }
void HAL_CAN_TxMailbox1CompleteCallback(CAN_HandleTypeDef *hcan) { can_tx_mailbox_free(hcan); }
void HAL_CAN_TxMailbox2CompleteCallback(CAN_HandleTypeDef *hcan) { can_tx_mailbox_free(hcan); }
void HAL_CAN_TxMailbox0AbortCallback(CAN_HandleTypeDef *hcan)    { can_tx_mailbox_free(hcan); }
void HAL_CAN_TxMailbox1AbortCallback(CAN_HandleTypeDef *hcan)    { can_tx_mailbox_free(hcan); }
void HAL_CAN_TxMailbox2AbortCallback(CAN_HandleTypeDef *hcan)    { can_tx_mailbox_free(hcan); }

/* Fehler-/Ueberlauf-Callback. Zaehlt Ereignisse und merkt sich FIFO-Ueber-
 * laeufe, damit Can_GetBusStatus() sie melden kann. */
void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *hcan)
{
    uint32_t error;

    if (hcan->Instance != CAN1)
    {
        return;
    }

    can_error_count++;

    error = HAL_CAN_GetError(hcan);
    if ((error & (HAL_CAN_ERROR_RX_FOV0 | HAL_CAN_ERROR_RX_FOV1)) != 0U)
    {
        can_rx_overrun = true;
    }
}
