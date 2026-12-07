#ifndef HARDWARE_CAN_TRANSPORT_H_
#define HARDWARE_CAN_TRANSPORT_H_

#include <stdbool.h>
#include <stdint.h>

#include "transport/transport_protocol.h"

bool CAN_TRANSPORT_INIT(void);
bool CAN_TRANSPORT_ENQUEUE(transport_message_type_t type,
                           const uint8_t *payload, uint16_t payload_length);
bool CAN_TRANSPORT_READ_MESSAGE(transport_message_t *message);
void CAN_TRANSPORT_GET_STATUS(uint8_t *fault, uint8_t *tx_errors,
                              uint8_t *rx_errors, uint8_t *bus_error);

#endif /* HARDWARE_CAN_TRANSPORT_H_ */
