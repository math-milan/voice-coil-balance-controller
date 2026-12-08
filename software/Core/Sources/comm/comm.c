/*
 * comm.c
 *
 * Nachrichtenschicht des Kommunikationsstacks (siehe comm/comm.h). Kennt
 * nur comm_link.h; ob darunter UART oder CAN liegt, entscheidet der Build.
 */
#include "comm/comm.h"

#include <string.h>

#include "comm/comm_link.h"
#include "controllers/motion_timing_config.h"
#include "stm32f1xx_hal.h"

/* Spaltennamen der CSV-Telemetrie (Reihenfolge = COMM_TELEMETRY_UPDATE). */
static const char telemetry_header[] =
    "time_ms,angle_mdeg,angle_velocity_mdps,current_mA,"
    "pt1000_temperature_cdeg,mosfet_temperature_mC,vbus_mV,"
    "encoder1_position_mdeg,encoder1_rpm,menu_steps,menu_direction,"
    "menu_index_count,overvoltage_irq,angle_valid,current_valid,"
    "pt1000_valid,mosfet_temperature_valid,vbus_valid,encoder1_valid,"
    "menu_encoder_valid,position_setpoint_mdeg,"
    "velocity_ff_mdps,motion_current_setpoint_mA,current_setpoint_mA,"
    "position_error_mdeg,u_p_mA,u_d_mA,obs_load_mA,obs_velocity_mdps,"
    "hold_ff_mA,motion_wcet_us,current_error_mA,current_output,"
    "supervisor_tripped,supervisor_latched_events,weight_mg,weight_valid\r\n";

typedef struct
{
    char text[COMM_LINE_CAPACITY];
} comm_line_t;

static struct
{
    bool initialized;
    bool streaming;
    uint16_t tx_sequence;
    uint32_t last_telemetry_tick;

    comm_frame_decoder_t decoder;

    /* Ungerahmte ASCII-Zeile (nur UART-Terminalbetrieb). */
    char raw_line[COMM_LINE_CAPACITY];
    size_t raw_length;
    bool raw_overflow;

    comm_line_t lines[COMM_LINE_QUEUE_SIZE];
    uint8_t line_head;
    uint8_t line_count;

    comm_config_request_t config[COMM_CONFIG_QUEUE_SIZE];
    uint8_t config_head;
    uint8_t config_count;

    comm_stats_t stats;
} comm;

/* ========================================================================== */
/* Empfang                                                                    */
/* ========================================================================== */
static void queue_line(const char *text, size_t length)
{
    comm_line_t *slot;

    while ((length > 0U) && ((text[length - 1U] == '\r') || (text[length - 1U] == '\n')))
    {
        length--;
    }
    if (length == 0U)
    {
        return;
    }
    if ((length >= COMM_LINE_CAPACITY) || (comm.line_count >= COMM_LINE_QUEUE_SIZE))
    {
        comm.stats.rx_overflows++;
        return;
    }

    slot = &comm.lines[(comm.line_head + comm.line_count) % COMM_LINE_QUEUE_SIZE];
    (void)memcpy(slot->text, text, length);
    slot->text[length] = '\0';
    comm.line_count++;
}

static void queue_config(const comm_frame_t *frame)
{
    comm_config_request_t *slot;

    if ((frame->length > COMM_CONFIG_REQUEST_MAX_PAYLOAD) ||
        (comm.config_count >= COMM_CONFIG_QUEUE_SIZE))
    {
        comm.stats.rx_overflows++;
        return;
    }

    slot = &comm.config[(comm.config_head + comm.config_count) % COMM_CONFIG_QUEUE_SIZE];
    slot->sequence = frame->sequence;
    slot->length = frame->length;
    if (frame->length > 0U)
    {
        (void)memcpy(slot->payload, frame->payload, frame->length);
    }
    comm.config_count++;
}

static void on_frame(const comm_frame_t *frame, void *context)
{
    (void)context;

    switch (frame->type)
    {
    case COMM_MSG_COMMAND:
        queue_line((const char *)frame->payload, frame->length);
        break;
    case COMM_MSG_CONFIG_REQUEST:
        queue_config(frame);
        break;
    default:
        comm.stats.rx_unknown++;
        break;
    }
}

/* Bytes ausserhalb eines Rahmens: Terminal-Zeilen (nur UART sinnvoll). */
static void on_raw_byte(uint8_t byte)
{
#if COMM_INTERFACE == COMM_INTERFACE_UART
    if ((byte == (uint8_t)'\r') || (byte == (uint8_t)'\n'))
    {
        if (!comm.raw_overflow)
        {
            queue_line(comm.raw_line, comm.raw_length);
        }
        comm.raw_length = 0U;
        comm.raw_overflow = false;
    }
    else if (comm.raw_length < (COMM_LINE_CAPACITY - 1U))
    {
        comm.raw_line[comm.raw_length++] = (char)byte;
    }
    else
    {
        comm.raw_overflow = true;
    }
#else
    (void)byte;
#endif
}

static void comm_receive(void)
{
    uint8_t chunk[32];
    size_t count;

    while ((count = COMM_LINK_READ(chunk, sizeof(chunk))) > 0U)
    {
        size_t i;

        for (i = 0U; i < count; i++)
        {
            if (!COMM_FRAME_DECODER_FEED(&comm.decoder, chunk[i]))
            {
                on_raw_byte(chunk[i]);
            }
        }
    }
}

/* ========================================================================== */
/* Senden                                                                     */
/* ========================================================================== */
bool COMM_SEND(comm_msg_type_t type, const uint8_t *payload, uint16_t length)
{
    uint8_t wire[COMM_FRAME_MAX_SIZE];
    size_t size;

    if (!comm.initialized)
    {
        return false;
    }
    if (COMM_LINK_TX_FREE() < ((size_t)length + COMM_FRAME_OVERHEAD))
    {
        comm.stats.tx_dropped++;
        return false;
    }

    size = COMM_FRAME_ENCODE((uint8_t)type, comm.tx_sequence, payload, length,
                             wire, sizeof(wire));
    if ((size == 0U) || !COMM_LINK_WRITE(wire, size))
    {
        comm.stats.tx_dropped++;
        return false;
    }
    comm.tx_sequence++;
    return true;
}

static void send_text(comm_msg_type_t type, const char *text, size_t length)
{
    while ((text != NULL) && (length > 0U))
    {
        const uint16_t chunk = (length > COMM_FRAME_MAX_PAYLOAD)
                                   ? (uint16_t)COMM_FRAME_MAX_PAYLOAD
                                   : (uint16_t)length;

        (void)COMM_SEND(type, (const uint8_t *)text, chunk);
        text += chunk;
        length -= chunk;
    }
}

void COMM_WRITE(const char *text, size_t length)
{
    send_text(COMM_MSG_STEP_RESPONSE, text, length);
}

void COMM_WRITE_STRING(const char *text)
{
    if (text != NULL)
    {
        COMM_WRITE(text, strlen(text));
    }
}

bool COMM_TRY_WRITE(const char *text, size_t length)
{
    if ((text == NULL) || (length == 0U) || (length > COMM_FRAME_MAX_PAYLOAD) ||
        (COMM_LINK_TX_FREE() < (length + COMM_FRAME_OVERHEAD)))
    {
        return false;   /* kein Verlust: der Aufrufer versucht es erneut */
    }
    return COMM_SEND(COMM_MSG_STEP_RESPONSE, (const uint8_t *)text, (uint16_t)length);
}

/* ========================================================================== */
/* Telemetrie: schneller Integer-Formatierer (newlib-nano-snprintf mit 30   */
/* Feldern braucht ca. 1 ms und sprengt das Vordergrund-Budget).            */
/* ========================================================================== */
typedef struct
{
    char *buf;
    size_t capacity;
    size_t length;
    bool overflow;
} csv_line_t;

static void csv_put_char(csv_line_t *line, char c)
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

static void csv_put_u32(csv_line_t *line, uint32_t value)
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
        csv_put_char(line, digits[--count]);
    }
}

static void csv_i32(csv_line_t *line, int32_t value)
{
    csv_put_char(line, ',');
    if (value < 0)
    {
        csv_put_char(line, '-');
        csv_put_u32(line, (uint32_t)(-(value + 1)) + 1U);   /* auch INT32_MIN */
    }
    else
    {
        csv_put_u32(line, (uint32_t)value);
    }
}

static void csv_u32(csv_line_t *line, uint32_t value)
{
    csv_put_char(line, ',');
    csv_put_u32(line, value);
}

void COMM_TELEMETRY_UPDATE(const sensor_data_t *sensors,
                           const motion_controller_t *motion,
                           const current_controller_t *current,
                           const supervisor_controller_t *supervisor,
                           uint32_t motion_wcet_ticks)
{
    motion_diag_t diag = { 0 };                   /* Nullwerte, falls motion == NULL */
    char buffer[COMM_FRAME_MAX_PAYLOAD];
    csv_line_t line = { buffer, sizeof(buffer), 0U, false };
    uint32_t now;

    COMM_SERVICE();

    if (!comm.initialized || !comm.streaming || (sensors == NULL) ||
        (current == NULL) || (supervisor == NULL))
    {
        return;
    }

    now = HAL_GetTick();
    if ((uint32_t)(now - comm.last_telemetry_tick) < COMM_TELEMETRY_INTERVAL_MS)
    {
        return;
    }
    comm.last_telemetry_tick = now;

    /* Motion-Werte als konsistenter Schnappschuss (Seqlock), nicht aus der
     * im Motion-Interrupt laufenden Struktur. */
    if (motion != NULL)
    {
        MOTION_CONTROLLER_GET_DIAG(motion, &diag);
    }

    /* Kein Platz: Zeile auslassen statt den Ring zu verstopfen. */
    if (COMM_LINK_TX_FREE() < COMM_FRAME_MAX_SIZE)
    {
        comm.stats.tx_dropped++;
        return;
    }

    csv_put_u32(&line, now);
    csv_i32(&line, sensors->angle_mdeg);
    csv_i32(&line, sensors->angle_velocity_mdps);
    csv_i32(&line, sensors->current_mA);
    csv_i32(&line, sensors->pt1000_temperature_cdeg);
    csv_i32(&line, sensors->mosfet_temperature_mC);
    csv_i32(&line, sensors->vbus_mV);
    csv_i32(&line, sensors->encoder1_position_mdeg);
    csv_i32(&line, sensors->encoder1_rpm);
    csv_i32(&line, sensors->menu_steps);
    csv_i32(&line, (int32_t)sensors->menu_direction);
    csv_u32(&line, sensors->menu_index_count);
    csv_u32(&line, (uint32_t)sensors->ov_irq_flag);
    csv_u32(&line, (uint32_t)sensors->angle_valid);
    csv_u32(&line, (uint32_t)sensors->current_valid);
    csv_u32(&line, (uint32_t)sensors->pt1000_valid);
    csv_u32(&line, (uint32_t)sensors->mosfet_temperature_valid);
    csv_u32(&line, (uint32_t)sensors->vbus_valid);
    csv_u32(&line, (uint32_t)sensors->encoder1_valid);
    csv_u32(&line, (uint32_t)sensors->menu_encoder_valid);
    csv_i32(&line, diag.position_setpoint_mdeg);
    csv_i32(&line, diag.velocity_feedforward_mdps);
    csv_i32(&line, diag.current_setpoint_mA);
    csv_i32(&line, (int32_t)current->current_setpoint);
    csv_i32(&line, diag.position_error_mdeg);
    csv_i32(&line, diag.u_p_mA);
    csv_i32(&line, diag.u_d_mA);
    csv_i32(&line, diag.obs_load_mA);
    csv_i32(&line, diag.obs_velocity_mdps);
    csv_i32(&line, diag.hold_feedforward_mA);
    csv_u32(&line, motion_wcet_ticks / (MOTION_CPU_CLOCK_HZ / 1000000U));
    csv_i32(&line, (int32_t)current->last_error);
    csv_i32(&line, (int32_t)current->last_output);
    csv_u32(&line, (uint32_t)SUPERVISOR_CONTROLLER_IS_TRIPPED(supervisor));
    csv_u32(&line, SUPERVISOR_CONTROLLER_GET_LATCHED_EVENTS(supervisor));
    csv_i32(&line, sensors->weight_mg);
    csv_u32(&line, (uint32_t)sensors->weight_valid);
    csv_put_char(&line, '\r');
    csv_put_char(&line, '\n');

    /* Zeile passt nicht in einen Rahmen: verwerfen statt abgeschnitten senden. */
    if (line.overflow)
    {
        comm.stats.tx_dropped++;
        return;
    }
    (void)COMM_SEND(COMM_MSG_TELEMETRY, (const uint8_t *)buffer, (uint16_t)line.length);
}

void COMM_SET_STREAMING(bool enable)
{
    comm.streaming = enable;
}

bool COMM_IS_STREAMING(void)
{
    return comm.streaming;
}

/* ========================================================================== */
/* Oeffentliche API                                                           */
/* ========================================================================== */
bool COMM_INIT(void)
{
    (void)memset(&comm, 0, sizeof(comm));
    COMM_FRAME_DECODER_INIT(&comm.decoder, on_frame, NULL);
    comm.streaming = true;

    if (!COMM_LINK_INIT())
    {
        return false;
    }
    comm.initialized = true;
    comm.last_telemetry_tick = HAL_GetTick();

    send_text(COMM_MSG_TELEMETRY, telemetry_header, sizeof(telemetry_header) - 1U);
    return true;
}

void COMM_SERVICE(void)
{
    if (!comm.initialized)
    {
        return;
    }
    COMM_LINK_SERVICE();
    comm_receive();
}

bool COMM_READ_LINE(char *line, size_t capacity)
{
    const comm_line_t *slot;
    size_t length;

    if ((line == NULL) || (capacity == 0U))
    {
        return false;
    }
    COMM_SERVICE();
    if (comm.line_count == 0U)
    {
        return false;
    }

    slot = &comm.lines[comm.line_head];
    comm.line_head = (uint8_t)((comm.line_head + 1U) % COMM_LINE_QUEUE_SIZE);
    comm.line_count--;

    length = strlen(slot->text);
    if (length >= capacity)
    {
        comm.stats.rx_overflows++;
        return false;
    }
    (void)memcpy(line, slot->text, length + 1U);
    return true;
}

bool COMM_READ_CONFIG_REQUEST(comm_config_request_t *request)
{
    if (request == NULL)
    {
        return false;
    }
    COMM_SERVICE();
    if (comm.config_count == 0U)
    {
        return false;
    }

    *request = comm.config[comm.config_head];
    comm.config_head = (uint8_t)((comm.config_head + 1U) % COMM_CONFIG_QUEUE_SIZE);
    comm.config_count--;
    return true;
}

void COMM_GET_STATS(comm_stats_t *stats)
{
    if (stats == NULL)
    {
        return;
    }
    *stats = comm.stats;
    stats->rx_crc_errors = comm.decoder.crc_errors;
    stats->rx_overflows += COMM_LINK_GET_RX_OVERFLOWS();
}
