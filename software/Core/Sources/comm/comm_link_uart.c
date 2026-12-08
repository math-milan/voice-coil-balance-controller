/*
 * comm_link_uart.c
 *
 * Bytestrom ueber USART3 (115200 Bd, 8N1). Senden und Empfangen laufen
 * ohne HAL-IT-Maschinerie direkt im USART3-Interrupt:
 *   TXE  : naechstes Byte aus dem TX-Ring, Interrupt aus wenn leer
 *   RXNE : Byte in den RX-Ring
 * Pins/Takt: HAL_UART_MspInit (stm32f1xx_hal_msp.c).
 */
#include "config/comm_config.h"
#include "config/irq_priorities.h"

#if COMM_INTERFACE == COMM_INTERFACE_UART

#include "comm/comm_link.h"
#include "comm/comm_ring.h"

#include "stm32f1xx_hal.h"
#include "common/error_handler.h"

static UART_HandleTypeDef huart3;

static uint8_t tx_storage[COMM_TX_RING_SIZE];
static uint8_t rx_storage[COMM_RX_RING_SIZE];
static comm_ring_t tx_ring;
static comm_ring_t rx_ring;
static volatile uint32_t rx_overflows;

bool COMM_LINK_INIT(void)
{
    comm_ring_init(&tx_ring, tx_storage, COMM_TX_RING_SIZE);
    comm_ring_init(&rx_ring, rx_storage, COMM_RX_RING_SIZE);
    rx_overflows = 0U;

    huart3.Instance = USART3;
    huart3.Init.BaudRate = COMM_UART_BAUD_RATE;
    huart3.Init.WordLength = UART_WORDLENGTH_8B;
    huart3.Init.StopBits = UART_STOPBITS_1;
    huart3.Init.Parity = UART_PARITY_NONE;
    huart3.Init.Mode = UART_MODE_TX_RX;
    huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart3.Init.OverSampling = UART_OVERSAMPLING_16;

    if (HAL_UART_Init(&huart3) != HAL_OK)
    {
        Error_Handler(ERROR_UART_INIT);
        return false;
    }

    __HAL_UART_ENABLE_IT(&huart3, UART_IT_RXNE);
    HAL_NVIC_SetPriority(USART3_IRQn, COMM_UART_IRQ_PRIORITY, 0U);
    HAL_NVIC_EnableIRQ(USART3_IRQn);
    return true;
}

bool COMM_LINK_WRITE(const uint8_t *data, size_t length)
{
    if ((data == NULL) || (length == 0U))
    {
        return false;
    }
    if (!comm_ring_write(&tx_ring, data, length))
    {
        return false;
    }
    /* Nach dem Veroeffentlichen einschalten: die ISR schaltet TXE erst ab,
     * wenn sie einen leeren Ring sieht. */
    __HAL_UART_ENABLE_IT(&huart3, UART_IT_TXE);
    return true;
}

size_t COMM_LINK_TX_FREE(void)
{
    return (size_t)comm_ring_free(&tx_ring);
}

bool COMM_LINK_TX_BUSY(void)
{
    return (comm_ring_used(&tx_ring) != 0U) || ((USART3->SR & USART_SR_TC) == 0U);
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
    if (comm_ring_used(&tx_ring) != 0U)
    {
        __HAL_UART_ENABLE_IT(&huart3, UART_IT_TXE);
    }
}

uint32_t COMM_LINK_GET_RX_OVERFLOWS(void)
{
    return rx_overflows;
}

void USART3_IRQHandler(void)
{
    const uint32_t sr = USART3->SR;

    if (((sr & USART_SR_TXE) != 0U) && ((USART3->CR1 & USART_CR1_TXEIE) != 0U))
    {
        uint8_t byte;

        if (comm_ring_get(&tx_ring, &byte))
        {
            USART3->DR = byte;
        }
        else
        {
            __HAL_UART_DISABLE_IT(&huart3, UART_IT_TXE);
        }
    }

    /* SR- und DR-Lesen loescht RXNE sowie ORE/NE/FE. */
    if ((sr & (USART_SR_RXNE | USART_SR_ORE | USART_SR_NE | USART_SR_FE)) != 0U)
    {
        const uint8_t byte = (uint8_t)(USART3->DR & 0xFFU);

        if ((sr & USART_SR_ORE) != 0U)
        {
            rx_overflows++;
        }
        if (((sr & USART_SR_RXNE) != 0U) && !comm_ring_put(&rx_ring, byte))
        {
            rx_overflows++;
        }
    }
}

#endif /* COMM_INTERFACE == COMM_INTERFACE_UART */
