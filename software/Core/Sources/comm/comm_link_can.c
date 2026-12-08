/*
 * comm_link_can.c
 *
 * Bytestrom ueber CAN1 (500 kbit/s). Der gerahmte Strom aus comm.c wird
 * unveraendert in Standard-Datenrahmen zu je bis zu 8 Byte zerlegt:
 *   MCU -> PC : ID COMM_CAN_TX_ID
 *   PC -> MCU : ID COMM_CAN_RX_ID (Hardware-Filter laesst nur diese ID durch)
 * Rahmengrenzen, Reihenfolge und Integritaet sichert die Rahmenschicht
 * (Magic + Laenge + CRC); CAN sorgt bei einer ID fuer die Reihenfolge.
 *
 * Senden: Mailboxen werden aus dem TX-Ring befuellt, sobald eine frei wird
 * (TX-Mailbox-Empty-Interrupt). Der Vordergrund stoesst nur an und sperrt
 * dabei kurz den CAN-TX-Interrupt, damit es genau einen Leser gibt.
 */
#include "config/comm_config.h"

#if COMM_INTERFACE == COMM_INTERFACE_CAN

#include "comm/comm_link.h"
#include "comm/comm_ring.h"

#include <string.h>

#include "hardware/can.h"

static uint8_t tx_storage[COMM_TX_RING_SIZE];
static uint8_t rx_storage[COMM_RX_RING_SIZE];
static comm_ring_t tx_ring;
static comm_ring_t rx_ring;
static volatile uint32_t rx_overflows;
static bool link_ready;

/* Befuellt freie Mailboxen aus dem TX-Ring. Nur aus der CAN-TX-ISR oder aus
 * dem Vordergrund mit gesperrtem CAN-TX-Interrupt aufrufen. */
static void can_link_pump(void)
{
    while ((comm_ring_used(&tx_ring) != 0U) && (Can_GetFreeTxMailboxes() > 0U))
    {
        Can_Frame_t frame;
        uint8_t count = 0U;

        frame.id = COMM_CAN_TX_ID;
        frame.ide = CAN_ID_STD;
        frame.rtr = CAN_RTR_DATA;
        while ((count < 8U) && comm_ring_get(&tx_ring, &frame.data[count]))
        {
            count++;
        }
        frame.dlc = count;
        if (Can_Send(&frame) != CAN_OK)
        {
            /* Darf nach der Mailbox-Pruefung nicht passieren; die Bytes sind
             * verloren, die Rahmenschicht verwirft den angebrochenen Rahmen. */
            break;
        }
    }
}

static void can_link_tx_isr(void *context)
{
    (void)context;
    can_link_pump();
}

/* HAL_CAN_IRQHandler wertet auf jedem CAN-Vektor alle Quellen aus; der
 * TX-Callback kann also aus jedem der vier Vektoren kommen. Alle vier
 * sperren, damit der Vordergrund der einzige Leser des TX-Rings ist. */
static void can_link_kick(void)
{
    HAL_NVIC_DisableIRQ(USB_HP_CAN1_TX_IRQn);
    HAL_NVIC_DisableIRQ(USB_LP_CAN1_RX0_IRQn);
    HAL_NVIC_DisableIRQ(CAN1_RX1_IRQn);
    HAL_NVIC_DisableIRQ(CAN1_SCE_IRQn);
    __DSB();
    __ISB();
    can_link_pump();
    HAL_NVIC_EnableIRQ(CAN1_SCE_IRQn);
    HAL_NVIC_EnableIRQ(CAN1_RX1_IRQn);
    HAL_NVIC_EnableIRQ(USB_LP_CAN1_RX0_IRQn);
    HAL_NVIC_EnableIRQ(USB_HP_CAN1_TX_IRQn);
}

static void can_link_rx_isr(const Can_Frame_t *frame, void *context)
{
    uint8_t i;

    (void)context;
    if ((frame == NULL) || (frame->ide != CAN_ID_STD) || (frame->rtr != CAN_RTR_DATA) ||
        (frame->id != COMM_CAN_RX_ID))
    {
        return;
    }
    for (i = 0U; (i < frame->dlc) && (i < 8U); i++)
    {
        if (!comm_ring_put(&rx_ring, frame->data[i]))
        {
            rx_overflows++;
        }
    }
}

bool COMM_LINK_INIT(void)
{
    Can_Config_t cfg = CAN_CONFIG_500K_DEFAULT;
    Can_FilterConfig_t filter;

    comm_ring_init(&tx_ring, tx_storage, COMM_TX_RING_SIZE);
    comm_ring_init(&rx_ring, rx_storage, COMM_RX_RING_SIZE);
    rx_overflows = 0U;
    link_ready = false;

    filter.bank = 0U;
    filter.fifo = CAN_FILTER_FIFO0;
    filter.mode = CAN_FILTERMODE_IDMASK;
    filter.scale = CAN_FILTERSCALE_32BIT;
    filter.ide = CAN_ID_STD;
    filter.id = COMM_CAN_RX_ID;
    filter.mask = 0x7FFU;

    if ((Can_Init(&cfg) != CAN_OK) || (Can_ConfigFilter(&filter) != CAN_OK))
    {
        return false;
    }
    Can_SetRxCallback(can_link_rx_isr, NULL);
    Can_SetTxCallback(can_link_tx_isr, NULL);
    if (Can_Start() != CAN_OK)
    {
        return false;
    }
    link_ready = true;
    return true;
}

bool COMM_LINK_WRITE(const uint8_t *data, size_t length)
{
    if (!link_ready || (data == NULL) || (length == 0U) ||
        !comm_ring_write(&tx_ring, data, length))
    {
        return false;
    }
    can_link_kick();
    return true;
}

size_t COMM_LINK_TX_FREE(void)
{
    return (size_t)comm_ring_free(&tx_ring);
}

bool COMM_LINK_TX_BUSY(void)
{
    return (comm_ring_used(&tx_ring) != 0U) || (Can_GetFreeTxMailboxes() < 3U);
}

size_t COMM_LINK_READ(uint8_t *data, size_t capacity)
{
    size_t count = 0U;

    while ((data != NULL) && (count < capacity) && comm_ring_get(&rx_ring, &data[count]))
    {
        count++;
    }
    return count;
}

void COMM_LINK_SERVICE(void)
{
    /* Bus-Off-Erholung oder verpasster Interrupt: Senden erneut anstossen. */
    if (link_ready && (comm_ring_used(&tx_ring) != 0U))
    {
        can_link_kick();
    }
}

uint32_t COMM_LINK_GET_RX_OVERFLOWS(void)
{
    return rx_overflows;
}

#endif /* COMM_INTERFACE == COMM_INTERFACE_CAN */
