#ifndef HARDWARE_SERIAL_TELEMETRY_H_
#define HARDWARE_SERIAL_TELEMETRY_H_

#include "controllers/sensor_controller.h"

void SERIAL_TELEMETRY_INIT(void);
void SERIAL_TELEMETRY_UPDATE(const sensor_data_t *sensors);

#endif /* HARDWARE_SERIAL_TELEMETRY_H_ */
