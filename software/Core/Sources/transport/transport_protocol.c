#include "transport/transport_protocol.h"

#include <string.h>

#define TRANSPORT_MAGIC_0 0xA5u
#define TRANSPORT_MAGIC_1 0x5Au

static uint16_t transport_next_sequence(transport_instance_t *transport)
{
    return transport->next_sequence++;
}

static uint16_t transport_read_u16_le(const uint8_t *data)
{
    return (uint16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
}

static void transport_write_u16_le(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)(value & 0xFFu);
    data[1] = (uint8_t)((value >> 8) & 0xFFu);
}

void TRANSPORT_INIT(transport_instance_t *transport,
                    transport_send_fn_t send, void *send_context,
                    transport_receive_fn_t receive, void *receive_context)
{
    if (transport == NULL)
    {
        return;
    }

    (void)memset(transport, 0, sizeof(*transport));
    transport->send = send;
    transport->send_context = send_context;
    transport->receive = receive;
    transport->receive_context = receive_context;
}

/* CRC-16/MODBUS (Polynom 0xA001 reflektiert, Startwert 0xFFFF), tabellenbasiert:
 * ein Tabellenzugriff pro Byte statt acht Schiebeschritten. */
static const uint16_t transport_crc16_table[256] = {
    0x0000u, 0xC0C1u, 0xC181u, 0x0140u, 0xC301u, 0x03C0u, 0x0280u, 0xC241u,
    0xC601u, 0x06C0u, 0x0780u, 0xC741u, 0x0500u, 0xC5C1u, 0xC481u, 0x0440u,
    0xCC01u, 0x0CC0u, 0x0D80u, 0xCD41u, 0x0F00u, 0xCFC1u, 0xCE81u, 0x0E40u,
    0x0A00u, 0xCAC1u, 0xCB81u, 0x0B40u, 0xC901u, 0x09C0u, 0x0880u, 0xC841u,
    0xD801u, 0x18C0u, 0x1980u, 0xD941u, 0x1B00u, 0xDBC1u, 0xDA81u, 0x1A40u,
    0x1E00u, 0xDEC1u, 0xDF81u, 0x1F40u, 0xDD01u, 0x1DC0u, 0x1C80u, 0xDC41u,
    0x1400u, 0xD4C1u, 0xD581u, 0x1540u, 0xD701u, 0x17C0u, 0x1680u, 0xD641u,
    0xD201u, 0x12C0u, 0x1380u, 0xD341u, 0x1100u, 0xD1C1u, 0xD081u, 0x1040u,
    0xF001u, 0x30C0u, 0x3180u, 0xF141u, 0x3300u, 0xF3C1u, 0xF281u, 0x3240u,
    0x3600u, 0xF6C1u, 0xF781u, 0x3740u, 0xF501u, 0x35C0u, 0x3480u, 0xF441u,
    0x3C00u, 0xFCC1u, 0xFD81u, 0x3D40u, 0xFF01u, 0x3FC0u, 0x3E80u, 0xFE41u,
    0xFA01u, 0x3AC0u, 0x3B80u, 0xFB41u, 0x3900u, 0xF9C1u, 0xF881u, 0x3840u,
    0x2800u, 0xE8C1u, 0xE981u, 0x2940u, 0xEB01u, 0x2BC0u, 0x2A80u, 0xEA41u,
    0xEE01u, 0x2EC0u, 0x2F80u, 0xEF41u, 0x2D00u, 0xEDC1u, 0xEC81u, 0x2C40u,
    0xE401u, 0x24C0u, 0x2580u, 0xE541u, 0x2700u, 0xE7C1u, 0xE681u, 0x2640u,
    0x2200u, 0xE2C1u, 0xE381u, 0x2340u, 0xE101u, 0x21C0u, 0x2080u, 0xE041u,
    0xA001u, 0x60C0u, 0x6180u, 0xA141u, 0x6300u, 0xA3C1u, 0xA281u, 0x6240u,
    0x6600u, 0xA6C1u, 0xA781u, 0x6740u, 0xA501u, 0x65C0u, 0x6480u, 0xA441u,
    0x6C00u, 0xACC1u, 0xAD81u, 0x6D40u, 0xAF01u, 0x6FC0u, 0x6E80u, 0xAE41u,
    0xAA01u, 0x6AC0u, 0x6B80u, 0xAB41u, 0x6900u, 0xA9C1u, 0xA881u, 0x6840u,
    0x7800u, 0xB8C1u, 0xB981u, 0x7940u, 0xBB01u, 0x7BC0u, 0x7A80u, 0xBA41u,
    0xBE01u, 0x7EC0u, 0x7F80u, 0xBF41u, 0x7D00u, 0xBDC1u, 0xBC81u, 0x7C40u,
    0xB401u, 0x74C0u, 0x7580u, 0xB541u, 0x7700u, 0xB7C1u, 0xB681u, 0x7640u,
    0x7200u, 0xB2C1u, 0xB381u, 0x7340u, 0xB101u, 0x71C0u, 0x7080u, 0xB041u,
    0x5000u, 0x90C1u, 0x9181u, 0x5140u, 0x9301u, 0x53C0u, 0x5280u, 0x9241u,
    0x9601u, 0x56C0u, 0x5780u, 0x9741u, 0x5500u, 0x95C1u, 0x9481u, 0x5440u,
    0x9C01u, 0x5CC0u, 0x5D80u, 0x9D41u, 0x5F00u, 0x9FC1u, 0x9E81u, 0x5E40u,
    0x5A00u, 0x9AC1u, 0x9B81u, 0x5B40u, 0x9901u, 0x59C0u, 0x5880u, 0x9841u,
    0x8801u, 0x48C0u, 0x4980u, 0x8941u, 0x4B00u, 0x8BC1u, 0x8A81u, 0x4A40u,
    0x4E00u, 0x8EC1u, 0x8F81u, 0x4F40u, 0x8D01u, 0x4DC0u, 0x4C80u, 0x8C41u,
    0x4400u, 0x84C1u, 0x8581u, 0x4540u, 0x8701u, 0x47C0u, 0x4680u, 0x8641u,
    0x8201u, 0x42C0u, 0x4380u, 0x8341u, 0x4100u, 0x81C1u, 0x8081u, 0x4040u
};

uint16_t TRANSPORT_CRC16(const uint8_t *data, size_t length)
{
    uint16_t crc = 0xFFFFu;

    while (length-- > 0u)
    {
        crc = (uint16_t)((crc >> 8) ^ transport_crc16_table[(uint8_t)(crc ^ *data++)]);
    }
    return crc;
}

static size_t transport_encode(const transport_message_t *message,
                               uint8_t *wire)
{
    uint16_t crc;
    size_t total = TRANSPORT_WIRE_HEADER_SIZE +
                   message->payload_length +
                   TRANSPORT_WIRE_CRC_SIZE;

    wire[0] = TRANSPORT_MAGIC_0;
    wire[1] = TRANSPORT_MAGIC_1;
    wire[2] = TRANSPORT_PROTOCOL_VERSION;
    wire[3] = message->type;
    transport_write_u16_le(&wire[4], message->sequence);
    transport_write_u16_le(&wire[6], message->payload_length);
    wire[8] = 0u;
    if (message->payload_length > 0u)
    {
        (void)memcpy(&wire[TRANSPORT_WIRE_HEADER_SIZE],
                     message->payload,
                     message->payload_length);
    }

    crc = TRANSPORT_CRC16(wire, total - TRANSPORT_WIRE_CRC_SIZE);
    transport_write_u16_le(&wire[total - TRANSPORT_WIRE_CRC_SIZE], crc);
    return total;
}

bool TRANSPORT_ENQUEUE(transport_instance_t *transport,
                       transport_message_type_t type,
                       const uint8_t *payload, uint16_t payload_length)
{
    transport_message_t *message;

    if ((transport == NULL) || (payload_length > TRANSPORT_MAX_PAYLOAD_SIZE) ||
        ((payload_length > 0u) && (payload == NULL)))
    {
        return false;
    }
    if (transport->outgoing_count >= TRANSPORT_OUTGOING_QUEUE_SIZE)
    {
        return false;
    }

    message = &transport->outgoing[transport->outgoing_tail];
    (void)memset(message, 0, sizeof(*message));
    message->type = (uint8_t)type;
    message->sequence = transport_next_sequence(transport);
    message->payload_length = payload_length;
    if (payload_length > 0u)
    {
        (void)memcpy(message->payload, payload, payload_length);
    }

    transport->outgoing_tail =
        (uint8_t)((transport->outgoing_tail + 1u) % TRANSPORT_OUTGOING_QUEUE_SIZE);
    transport->outgoing_count++;
    return true;
}

void TRANSPORT_POLL(transport_instance_t *transport)
{
    uint8_t wire[TRANSPORT_WIRE_MAX_SIZE];
    transport_message_t *message;
    size_t length;

    if ((transport == NULL) || (transport->outgoing_count == 0u) ||
        (transport->send == NULL))
    {
        return;
    }

    message = &transport->outgoing[transport->outgoing_head];
    length = transport_encode(message, wire);
    transport->outgoing_head =
        (uint8_t)((transport->outgoing_head + 1u) % TRANSPORT_OUTGOING_QUEUE_SIZE);
    transport->outgoing_count--;
    transport->send(wire, length, transport->send_context);
}

static void transport_decode(transport_instance_t *transport)
{
    transport_message_t message;
    uint16_t payload_length;
    uint16_t expected_crc;
    uint16_t actual_crc;
    size_t total;

    if (transport->decode_length < (TRANSPORT_WIRE_HEADER_SIZE + TRANSPORT_WIRE_CRC_SIZE))
    {
        return;
    }
    if (transport->decode_buffer[0] != TRANSPORT_MAGIC_0 ||
        transport->decode_buffer[1] != TRANSPORT_MAGIC_1 ||
        transport->decode_buffer[2] != TRANSPORT_PROTOCOL_VERSION)
    {
        transport->decode_length = 0u;
        return;
    }

    payload_length = transport_read_u16_le(&transport->decode_buffer[6]);
    if (payload_length > TRANSPORT_MAX_PAYLOAD_SIZE)
    {
        transport->decode_length = 0u;
        return;
    }

    total = TRANSPORT_WIRE_HEADER_SIZE + payload_length + TRANSPORT_WIRE_CRC_SIZE;
    if (transport->decode_length < total)
    {
        return;
    }

    expected_crc = transport_read_u16_le(&transport->decode_buffer[total - 2u]);
    actual_crc = TRANSPORT_CRC16(transport->decode_buffer, total - 2u);
    if (expected_crc == actual_crc)
    {
        (void)memset(&message, 0, sizeof(message));
        message.type = transport->decode_buffer[3];
        message.sequence = transport_read_u16_le(&transport->decode_buffer[4]);
        message.payload_length = payload_length;
        if (payload_length > 0u)
        {
            (void)memcpy(message.payload,
                         &transport->decode_buffer[TRANSPORT_WIRE_HEADER_SIZE],
                         payload_length);
        }

        if (transport->receive != NULL)
        {
            transport->receive(&message, transport->receive_context);
        }
        else
        {
            uint16_t used = (uint16_t)((transport->incoming_head -
                                        transport->incoming_tail +
                                        TRANSPORT_INCOMING_RING_SIZE) %
                                       TRANSPORT_INCOMING_RING_SIZE);
            if ((uint16_t)(TRANSPORT_INCOMING_RING_SIZE - used) >=
                (uint16_t)sizeof(message))
            {
                uint16_t i;
                const uint8_t *bytes = (const uint8_t *)&message;
                for (i = 0u; i < (uint16_t)sizeof(message); i++)
                {
                    transport->incoming_ring[transport->incoming_head] = bytes[i];
                    transport->incoming_head =
                        (uint16_t)((transport->incoming_head + 1u) %
                                   TRANSPORT_INCOMING_RING_SIZE);
                }
            }
        }
    }

    if (transport->decode_length > total)
    {
        (void)memmove(transport->decode_buffer,
                      &transport->decode_buffer[total],
                      transport->decode_length - total);
    }
    transport->decode_length =
        (uint16_t)((transport->decode_length > total) ?
                   (transport->decode_length - total) : 0u);
}

void TRANSPORT_FEED_BYTES(transport_instance_t *transport,
                          const uint8_t *data, size_t length)
{
    size_t i;

    if ((transport == NULL) || (data == NULL))
    {
        return;
    }

    for (i = 0u; i < length; i++)
    {
        if (transport->decode_length == 0u &&
            data[i] != TRANSPORT_MAGIC_0)
        {
            continue;
        }
        if (transport->decode_length == 1u &&
            data[i] != TRANSPORT_MAGIC_1)
        {
            transport->decode_length = 0u;
            if (data[i] == TRANSPORT_MAGIC_0)
            {
                transport->decode_buffer[0] = data[i];
                transport->decode_length = 1u;
            }
            continue;
        }
        if (transport->decode_length < TRANSPORT_WIRE_MAX_SIZE)
        {
            transport->decode_buffer[transport->decode_length++] = data[i];
        }
        else
        {
            transport->decode_length = 0u;
        }

        if (transport->decode_length >=
            (TRANSPORT_WIRE_HEADER_SIZE + TRANSPORT_WIRE_CRC_SIZE))
        {
            transport_decode(transport);
        }
    }
}

bool TRANSPORT_RECEIVE(transport_instance_t *transport,
                       transport_message_t *message)
{
    uint16_t used;
    uint16_t i;

    if ((transport == NULL) || (message == NULL))
    {
        return false;
    }

    used = (uint16_t)((transport->incoming_head - transport->incoming_tail +
                       TRANSPORT_INCOMING_RING_SIZE) % TRANSPORT_INCOMING_RING_SIZE);
    if (used < (uint16_t)sizeof(*message))
    {
        return false;
    }

    for (i = 0u; i < (uint16_t)sizeof(*message); i++)
    {
        ((uint8_t *)message)[i] =
            transport->incoming_ring[transport->incoming_tail];
        transport->incoming_tail =
            (uint16_t)((transport->incoming_tail + 1u) % TRANSPORT_INCOMING_RING_SIZE);
    }
    return true;
}
