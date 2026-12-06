#include "hardware/serial_telemetry.h"

#include <stdio.h>
#include <stddef.h>
#include <string.h>

#include "common/error_handler.h"
#include "transport/transport_protocol.h"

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
static uint8_t tx_buffer[SERIAL_TELEMETRY_LINE_CAPACITY];
static volatile uint16_t tx_length;
static volatile uint16_t tx_index;
static volatile bool tx_busy;
static volatile uint32_t tx_dropped_write_count;
static char rx_line[SERIAL_RX_LINE_CAPACITY];
static size_t rx_line_length;
static bool rx_line_overflow;
static transport_instance_t transport;

static bool transmit_nonblocking(const uint8_t *data, uint16_t length);

static void uart_transport_send(const uint8_t *data, size_t length, void *context)
{
    (void)context;
    (void)transmit_nonblocking(data, (uint16_t)length);
}

static bool transmit_nonblocking(const uint8_t *data, uint16_t length)
{
    uint16_t i;

    if ((data == NULL) || (length == 0U) ||
        (length > sizeof(tx_buffer)) || tx_busy)
    {
        return false;
    }

    for (i = 0U; i < length; i++)
    {
        tx_buffer[i] = data[i];
    }
    tx_index = 0U;
    tx_length = length;
    tx_busy = true;
    __HAL_UART_ENABLE_IT(&huart3, UART_IT_TXE);
    return true;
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
        "speed_output_mA,current_error_mA,current_output,"
        "supervisor_tripped,supervisor_latched_events\r\n";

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
    tx_length = 0U;
    tx_index = 0U;
    tx_busy = false;
    tx_dropped_write_count = 0U;
    TRANSPORT_INIT(&transport, uart_transport_send, NULL, NULL, NULL);

    /* Empfang ohne HAL-IT-Maschinerie: RXNE-Interrupt liest DR direkt. */
    __HAL_UART_ENABLE_IT(&huart3, UART_IT_RXNE);
    HAL_NVIC_SetPriority(USART3_IRQn, SERIAL_RX_IRQ_PRIORITY, 0U);
    HAL_NVIC_EnableIRQ(USART3_IRQn);

    last_transmit_tick = HAL_GetTick();
    {
        size_t remaining = sizeof(header) - 1U;
        const uint8_t *data = (const uint8_t *)header;
        while (remaining > 0u)
        {
            uint16_t chunk = (remaining > TRANSPORT_MAX_PAYLOAD_SIZE)
                                 ? TRANSPORT_MAX_PAYLOAD_SIZE
                                 : (uint16_t)remaining;
            (void)TRANSPORT_ENQUEUE(&transport, TRANSPORT_MSG_TELEMETRY,
                                    data, chunk);
            data += chunk;
            remaining -= chunk;
        }
    }
    if (!tx_busy)
    {
        TRANSPORT_POLL(&transport);
    }
}

void USART3_IRQHandler(void)
{
    const uint32_t sr = USART3->SR;

    if (((sr & USART_SR_TXE) != 0U) && tx_busy)
    {
        USART3->DR = tx_buffer[tx_index++];
        if (tx_index >= tx_length)
        {
            tx_busy = false;
            __HAL_UART_DISABLE_IT(&huart3, UART_IT_TXE);
        }
    }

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
        TRANSPORT_FEED_BYTES(&transport, &byte, 1u);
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
        const uint16_t chunk = (length > TRANSPORT_MAX_PAYLOAD_SIZE)
                                   ? TRANSPORT_MAX_PAYLOAD_SIZE
                                   : (uint16_t)length;
        if (!TRANSPORT_ENQUEUE(&transport, TRANSPORT_MSG_STEP_RESPONSE,
                               (const uint8_t *)text, chunk))
        {
            tx_dropped_write_count++;
        }
        text += chunk;
        length -= chunk;
    }
    if (!tx_busy)
    {
        TRANSPORT_POLL(&transport);
    }
}

bool SERIAL_TELEMETRY_TRY_WRITE(const char *text, size_t length)
{
    bool queued;

    if ((text == NULL) || (length == 0U) ||
        (length > TRANSPORT_MAX_PAYLOAD_SIZE))
    {
        return false;
    }

    queued = TRANSPORT_ENQUEUE(&transport, TRANSPORT_MSG_STEP_RESPONSE,
                               (const uint8_t *)text, (uint16_t)length);
    if (queued && !tx_busy)
    {
        TRANSPORT_POLL(&transport);
    }
    return queued;
}

void SERIAL_TELEMETRY_SERVICE(void)
{
    if (!tx_busy)
    {
        TRANSPORT_POLL(&transport);
    }
}

uint32_t SERIAL_TELEMETRY_GET_DROPPED_WRITE_COUNT(void)
{
    return tx_dropped_write_count;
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

/* Schneller Integer-Formatierer: newlib-nano-snprintf mit 30 Feldern braucht
 * ca. 1 ms und sprengt zusammen mit dem Kodieren das Vordergrund-Budget. */
typedef struct
{
    char *buf;
    size_t capacity;
    size_t length;
    bool overflow;
} telemetry_line_t;

static void line_put_char(telemetry_line_t *line, char c)
{
    if (line->length < line->capacity)
    {
        line->buf[line->length++] = c;
    }
    else
    {
        line->overflow = true;
    }
}

static void line_put_u32(telemetry_line_t *line, uint32_t value)
{
    char digits[10];
    size_t count = 0U;

    do
    {
        digits[count++] = (char)('0' + (value % 10U));
        value /= 10U;
    } while (value != 0U);

    while (count > 0U)
    {
        line_put_char(line, digits[--count]);
    }
}

static void line_put_i32(telemetry_line_t *line, int32_t value)
{
    if (value < 0)
    {
        line_put_char(line, '-');
        line_put_u32(line, (uint32_t)(-(value + 1)) + 1U);   /* auch INT32_MIN */
    }
    else
    {
        line_put_u32(line, (uint32_t)value);
    }
}

static void line_field_i32(telemetry_line_t *line, int32_t value)
{
    line_put_char(line, ',');
    line_put_i32(line, value);
}

static void line_field_u32(telemetry_line_t *line, uint32_t value)
{
    line_put_char(line, ',');
    line_put_u32(line, value);
}

void SERIAL_TELEMETRY_UPDATE(const sensor_data_t *sensors, const motion_controller_t *motion, const current_controller_t *current, const supervisor_controller_t *supervisor)
{
    char buffer[TRANSPORT_MAX_PAYLOAD_SIZE];
    telemetry_line_t line = { buffer, sizeof(buffer), 0U, false };
    uint32_t now;

    if ((sensors == NULL) || (motion == NULL) || (current == NULL) ||
        (supervisor == NULL))
    {
        return;
    }

    /* Senden (Kodieren + CRC) und Formatieren nie im selben Durchlauf, damit
     * ein einzelner Vordergrund-Durchlauf kurz bleibt. */
    if (!tx_busy && (transport.outgoing_count > 0U))
    {
        TRANSPORT_POLL(&transport);
        return;
    }

    if (!streaming_enabled || tx_busy)
    {
        return;
    }

    now = HAL_GetTick();
    if ((uint32_t)(now - last_transmit_tick) < SERIAL_TELEMETRY_INTERVAL_MS)
    {
        return;
    }

    line_put_u32(&line, now);
    line_field_i32(&line, sensors->angle_mdeg);
    line_field_i32(&line, sensors->angle_velocity_mdps);
    line_field_i32(&line, sensors->current_mA);
    line_field_i32(&line, sensors->pt1000_temperature_cdeg);
    line_field_i32(&line, sensors->mosfet_temperature_mC);
    line_field_i32(&line, sensors->vbus_mV);
    line_field_i32(&line, sensors->encoder1_position_mdeg);
    line_field_i32(&line, sensors->encoder1_rpm);
    line_field_i32(&line, sensors->menu_steps);
    line_field_i32(&line, (int32_t)sensors->menu_direction);
    line_field_u32(&line, sensors->menu_index_count);
    line_field_u32(&line, (uint32_t)sensors->ov_irq_flag);
    line_field_u32(&line, (uint32_t)sensors->angle_valid);
    line_field_u32(&line, (uint32_t)sensors->current_valid);
    line_field_u32(&line, (uint32_t)sensors->pt1000_valid);
    line_field_u32(&line, (uint32_t)sensors->mosfet_temperature_valid);
    line_field_u32(&line, (uint32_t)sensors->vbus_valid);
    line_field_u32(&line, (uint32_t)sensors->encoder1_valid);
    line_field_u32(&line, (uint32_t)sensors->menu_encoder_valid);
    line_field_i32(&line, (int32_t)motion->position_setpoint_mdeg);
    line_field_i32(&line, (int32_t)motion->speed_setpoint_mdps);
    line_field_i32(&line, (int32_t)motion->current_setpoint_mA);
    line_field_i32(&line, (int32_t)current->current_setpoint);
    line_field_i32(&line, (int32_t)motion->position_error_mdeg);
    line_field_i32(&line, (int32_t)motion->position_output_mdps);
    line_field_i32(&line, (int32_t)motion->speed_error_mdps);
    line_field_i32(&line, (int32_t)motion->speed_output_mA);
    line_field_i32(&line, (int32_t)current->last_error);
    line_field_i32(&line, (int32_t)current->last_output);
    line_field_u32(&line, (uint32_t)SUPERVISOR_CONTROLLER_IS_TRIPPED(supervisor));
    line_field_u32(&line, SUPERVISOR_CONTROLLER_GET_LATCHED_EVENTS(supervisor));
    line_put_char(&line, '\r');
    line_put_char(&line, '\n');

    /* Zeile passt nicht in eine Transport-Nachricht: verwerfen statt
     * abgeschnitten zu senden. */
    last_transmit_tick = now;
    if (line.overflow ||
        !TRANSPORT_ENQUEUE(&transport, TRANSPORT_MSG_TELEMETRY,
                           (const uint8_t *)buffer, (uint16_t)line.length))
    {
        tx_dropped_write_count++;
    }
}
