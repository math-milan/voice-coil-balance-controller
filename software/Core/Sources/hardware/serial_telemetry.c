#include "hardware/serial_telemetry.h"

#include <stdio.h>
#include <stddef.h>
#include <string.h>

#include "common/error_handler.h"

#define SERIAL_TELEMETRY_BAUD_RATE       115200U
#define SERIAL_TELEMETRY_INTERVAL_MS     10U
#define SERIAL_TELEMETRY_TX_TIMEOUT_MS   50U
#define SERIAL_TELEMETRY_LINE_CAPACITY   512U
#define SERIAL_RX_BUFFER_SIZE            128U    /* Zweierpotenz */
#define SERIAL_RX_LINE_CAPACITY          96U
#define SERIAL_RX_IRQ_PRIORITY           3U      /* unter dem Stromregler (Prio 1) */

static UART_HandleTypeDef huart3;
static uint32_t last_transmit_tick;
static bool streaming_enabled = true;

static volatile uint8_t rx_buffer[SERIAL_RX_BUFFER_SIZE];
static volatile uint32_t rx_head;   /* nur ISR schreibt */
static volatile uint32_t rx_tail;   /* nur Vordergrund schreibt */
static char rx_line[SERIAL_RX_LINE_CAPACITY];
static size_t rx_line_length;
static bool rx_line_overflow;

static void transmit(const uint8_t *data, uint16_t length)
{
    if (HAL_UART_Transmit(&huart3, (uint8_t *)data, length,
                          SERIAL_TELEMETRY_TX_TIMEOUT_MS) != HAL_OK)
    {
        Error_Handler(ERROR_UART_COMMUNICATION);
    }
}

void SERIAL_TELEMETRY_INIT(void)
{
    static const char header[] =
        "time_ms,angle_mdeg,angle_velocity_mdps,current_mA,"
        "pt1000_temperature_cdeg,mosfet_temperature_mC,vbus_mV,"
        "encoder1_position_mdeg,encoder1_rpm,menu_steps,menu_direction,"
        "menu_index_count,overvoltage_irq,angle_valid,current_valid,"
        "pt1000_valid,mosfet_temperature_valid,vbus_valid,encoder1_valid,"
        "menu_encoder_valid,position_setpoint_mdeg,"
        "speed_setpoint_mdps,motion_current_setpoint_mA,current_setpoint_mA,"
        "position_error_mdeg,position_output_mdps,speed_error_mdps,"
        "speed_output_mA,current_error_mA,current_output\r\n";

    huart3.Instance = USART3;
    huart3.Init.BaudRate = SERIAL_TELEMETRY_BAUD_RATE;
    huart3.Init.WordLength = UART_WORDLENGTH_8B;
    huart3.Init.StopBits = UART_STOPBITS_1;
    huart3.Init.Parity = UART_PARITY_NONE;
    huart3.Init.Mode = UART_MODE_TX_RX;
    huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart3.Init.OverSampling = UART_OVERSAMPLING_16;

    if (HAL_UART_Init(&huart3) != HAL_OK)
    {
        Error_Handler(ERROR_UART_INIT);
        return;
    }

    rx_head = 0U;
    rx_tail = 0U;
    rx_line_length = 0U;
    rx_line_overflow = false;

    /* Empfang ohne HAL-IT-Maschinerie: RXNE-Interrupt liest DR direkt. */
    __HAL_UART_ENABLE_IT(&huart3, UART_IT_RXNE);
    HAL_NVIC_SetPriority(USART3_IRQn, SERIAL_RX_IRQ_PRIORITY, 0U);
    HAL_NVIC_EnableIRQ(USART3_IRQn);

    last_transmit_tick = HAL_GetTick();
    transmit((const uint8_t *)header, (uint16_t)(sizeof(header) - 1U));
}

void USART3_IRQHandler(void)
{
    const uint32_t sr = USART3->SR;

    /* SR- und DR-Lesen loescht RXNE sowie ORE/NE/FE. */
    if ((sr & (USART_SR_RXNE | USART_SR_ORE | USART_SR_NE | USART_SR_FE)) != 0U)
    {
        const uint8_t byte = (uint8_t)(USART3->DR & 0xFFU);
        const uint32_t next = (rx_head + 1U) & (SERIAL_RX_BUFFER_SIZE - 1U);

        if (((sr & USART_SR_RXNE) != 0U) && (next != rx_tail))
        {
            rx_buffer[rx_head] = byte;
            rx_head = next;
        }
    }
}

void SERIAL_TELEMETRY_SET_STREAMING(bool enable)
{
    streaming_enabled = enable;
}

bool SERIAL_TELEMETRY_IS_STREAMING(void)
{
    return streaming_enabled;
}

void SERIAL_TELEMETRY_WRITE(const char *text, size_t length)
{
    while ((text != NULL) && (length > 0U))
    {
        const uint16_t chunk = (length > 0xFFFFU) ? 0xFFFFU : (uint16_t)length;
        transmit((const uint8_t *)text, chunk);
        text += chunk;
        length -= chunk;
    }
}

void SERIAL_TELEMETRY_WRITE_STRING(const char *text)
{
    if (text != NULL)
    {
        SERIAL_TELEMETRY_WRITE(text, strlen(text));
    }
}

bool SERIAL_TELEMETRY_READ_LINE(char *line, size_t capacity)
{
    if ((line == NULL) || (capacity == 0U))
    {
        return false;
    }

    while (rx_tail != rx_head)
    {
        const char c = (char)rx_buffer[rx_tail];
        rx_tail = (rx_tail + 1U) & (SERIAL_RX_BUFFER_SIZE - 1U);

        if ((c == '\r') || (c == '\n'))
        {
            const bool complete = (rx_line_length > 0U) && !rx_line_overflow;
            const size_t length = rx_line_length;

            rx_line_length = 0U;
            rx_line_overflow = false;

            if (complete && (length < capacity))
            {
                memcpy(line, rx_line, length);
                line[length] = '\0';
                return true;
            }
        }
        else if (rx_line_length < (SERIAL_RX_LINE_CAPACITY - 1U))
        {
            rx_line[rx_line_length++] = c;
        }
        else
        {
            rx_line_overflow = true;
        }
    }

    return false;
}

void SERIAL_TELEMETRY_UPDATE(const sensor_data_t *sensors, const motion_controller_t *motion, const current_controller_t *current)
{
    char line[SERIAL_TELEMETRY_LINE_CAPACITY];
    int length;
    uint32_t now;

    if ((sensors == NULL) || (motion == NULL) || (current == NULL))
    {
        return;
    }

    if (!streaming_enabled)
    {
        return;
    }

    now = HAL_GetTick();
    if ((uint32_t)(now - last_transmit_tick) < SERIAL_TELEMETRY_INTERVAL_MS)
    {
        return;
    }
    last_transmit_tick = now;

    length = snprintf(
        line,
        sizeof(line),
        "%lu,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%d,%lu,%u,%u,%u,%u,%u,%u,%u,%u,"
        "%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld\r\n",
        (unsigned long)now,
        (long)sensors->angle_mdeg,
        (long)sensors->angle_velocity_mdps,
        (long)sensors->current_mA,
        (long)sensors->pt1000_temperature_cdeg,
        (long)sensors->mosfet_temperature_mC,
        (long)sensors->vbus_mV,
        (long)sensors->encoder1_position_mdeg,
        (long)sensors->encoder1_rpm,
        (long)sensors->menu_steps,
        (int)sensors->menu_direction,
        (unsigned long)sensors->menu_index_count,
        (unsigned int)sensors->ov_irq_flag,
        (unsigned int)sensors->angle_valid,
        (unsigned int)sensors->current_valid,
        (unsigned int)sensors->pt1000_valid,
        (unsigned int)sensors->mosfet_temperature_valid,
        (unsigned int)sensors->vbus_valid,
        (unsigned int)sensors->encoder1_valid,
        (unsigned int)sensors->menu_encoder_valid,
        (long)motion->position_setpoint_mdeg,
        (long)motion->speed_setpoint_mdps,
        (long)motion->current_setpoint_mA,
        (long)current->current_setpoint,
        (long)motion->position_error_mdeg,
        (long)motion->position_output_mdps,
        (long)motion->speed_error_mdps,
        (long)motion->speed_output_mA,
        (long)current->last_error,
        (long)current->last_output);

    if ((length < 0) || ((size_t)length >= sizeof(line)))
    {
        Error_Handler(ERROR_UART_COMMUNICATION);
        return;
    }

    transmit((const uint8_t *)line, (uint16_t)length);
}
