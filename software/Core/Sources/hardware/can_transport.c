#include "hardware/can_transport.h"

#include "hardware/can.h"
#include "common/error_handler.h"
#include <string.h>

#define CAN_TRANSPORT_FRAME_ID 0x1F0u

static transport_instance_t transport;

static void can_transport_send(const uint8_t *wire, size_t length, void *context)
{
    size_t offset = 0u;
    (void)context;

    while (offset < length)
    {
        Can_Frame_t frame;
        uint8_t chunk = (uint8_t)((length - offset) > 7u ? 7u : (length - offset));
        frame.id = CAN_TRANSPORT_FRAME_ID;
        frame.ide = CAN_ID_STD;
        frame.rtr = CAN_RTR_DATA;
        frame.dlc = (uint8_t)(chunk + 1u);
        (void)memset(frame.data, 0, sizeof(frame.data));
        frame.data[0] = (uint8_t)(offset == 0u ? 0u : 1u);
        (void)memcpy(&frame.data[1], &wire[offset], chunk);
        if (Can_Send(&frame) != CAN_OK)
        {
            return;
        }
        offset += chunk;
    }
}

static void can_transport_receive(const Can_Frame_t *frame, void *context)
{
    (void)context;
    if ((frame != NULL) && (frame->id == CAN_TRANSPORT_FRAME_ID) &&
        (frame->dlc > 1u))
    {
        TRANSPORT_FEED_BYTES(&transport, &frame->data[1],
                             (size_t)(frame->dlc - 1u));
    }
}

bool CAN_TRANSPORT_INIT(void)
{
    Can_Config_t cfg = CAN_CONFIG_500K_DEFAULT;
    if ((Can_Init(&cfg) != CAN_OK) || (Can_FilterAcceptAll() != CAN_OK) ||
        (Can_Start() != CAN_OK))
    {
        return false;
    }

    TRANSPORT_INIT(&transport, can_transport_send, NULL, NULL, NULL);
    Can_SetRxCallback(can_transport_receive, NULL);
    return true;
}

bool CAN_TRANSPORT_ENQUEUE(transport_message_type_t type,
                           const uint8_t *payload, uint16_t payload_length)
{
    if (!TRANSPORT_ENQUEUE(&transport, type, payload, payload_length))
    {
        return false;
    }
    TRANSPORT_POLL(&transport);
    return true;
}

bool CAN_TRANSPORT_READ_MESSAGE(transport_message_t *message)
{
    return TRANSPORT_RECEIVE(&transport, message);
}

void CAN_TRANSPORT_GET_STATUS(uint8_t *fault, uint8_t *tx_errors,
                              uint8_t *rx_errors, uint8_t *bus_error)
{
    Can_BusStatus_t bus;
    (void)memset(&bus, 0, sizeof(bus));
    (void)Can_GetBusStatus(&bus);
    if (fault != NULL)
    {
        *fault = (uint8_t)Error_GetLast();
    }
    if (tx_errors != NULL)
    {
        *tx_errors = bus.tx_error_counter;
    }
    if (rx_errors != NULL)
    {
        *rx_errors = bus.rx_error_counter;
    }
    if (bus_error != NULL)
    {
        *bus_error = (uint8_t)bus.bus_error;
    }
}
