#ifndef HARDWARE_SERIAL_TELEMETRY_H_
#define HARDWARE_SERIAL_TELEMETRY_H_

#include "controllers/current_controller.h"
#include "controllers/motion_controller.h"
#include "controllers/sensor_controller.h"

void SERIAL_TELEMETRY_INIT(void);
void SERIAL_TELEMETRY_UPDATE(const sensor_data_t *sensors,
                             const motion_controller_t *motion,
                             const current_controller_t *current);

#endif /* HARDWARE_SERIAL_TELEMETRY_H_ */
