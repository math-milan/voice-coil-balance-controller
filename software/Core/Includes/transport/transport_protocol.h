#ifndef TRANSPORT_PROTOCOL_H_
#define TRANSPORT_PROTOCOL_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define TRANSPORT_PROTOCOL_VERSION 1u
#define TRANSPORT_MAX_PAYLOAD_SIZE 160u
#define TRANSPORT_WIRE_HEADER_SIZE 9u
#define TRANSPORT_WIRE_CRC_SIZE 2u
#define TRANSPORT_WIRE_MAX_SIZE (TRANSPORT_WIRE_HEADER_SIZE + TRANSPORT_MAX_PAYLOAD_SIZE + TRANSPORT_WIRE_CRC_SIZE)
#define TRANSPORT_OUTGOING_QUEUE_SIZE 8u
#define TRANSPORT_INCOMING_RING_SIZE 512u

typedef enum
{
    TRANSPORT_MSG_TELEMETRY = 0x01,
    TRANSPORT_MSG_STATUS = 0x02,
    TRANSPORT_MSG_COMMAND = 0x03,
    TRANSPORT_MSG_STEP_RESPONSE = 0x04
} transport_message_type_t;

typedef struct
{
    uint8_t type;
    uint16_t sequence;
    uint16_t payload_length;
    uint8_t payload[TRANSPORT_MAX_PAYLOAD_SIZE];
} transport_message_t;

typedef void (*transport_send_fn_t)(const uint8_t *data, size_t length, void *context);
typedef void (*transport_receive_fn_t)(const transport_message_t *message, void *context);

typedef struct
{
    transport_message_t outgoing[TRANSPORT_OUTGOING_QUEUE_SIZE];
    uint8_t outgoing_head;
    uint8_t outgoing_tail;
    uint8_t outgoing_count;

    uint8_t incoming_ring[TRANSPORT_INCOMING_RING_SIZE];
    uint16_t incoming_head;
    uint16_t incoming_tail;

    uint16_t next_sequence;
    transport_send_fn_t send;
    void *send_context;
    transport_receive_fn_t receive;
    void *receive_context;

    uint8_t decode_buffer[TRANSPORT_WIRE_MAX_SIZE];
    uint16_t decode_length;
} transport_instance_t;

void TRANSPORT_INIT(transport_instance_t *transport,
                    transport_send_fn_t send, void *send_context,
                    transport_receive_fn_t receive, void *receive_context);
bool TRANSPORT_ENQUEUE(transport_instance_t *transport,
                       transport_message_type_t type,
                       const uint8_t *payload, uint16_t payload_length);
void TRANSPORT_POLL(transport_instance_t *transport);
void TRANSPORT_FEED_BYTES(transport_instance_t *transport,
                          const uint8_t *data, size_t length);
bool TRANSPORT_RECEIVE(transport_instance_t *transport,
                       transport_message_t *message);
uint16_t TRANSPORT_CRC16(const uint8_t *data, size_t length);

#ifdef __cplusplus
}
#endif

#endif /* TRANSPORT_PROTOCOL_H_ */
