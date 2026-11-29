
#ifndef TEMPERATURE_SENSOR_H_
#define TEMPERATURE_SENSOR_H_

#include <stdint.h>
#include <stdbool.h>

#include "common/calibration.h"

typedef struct
{
    int32_t temperature_cdeg;
    bool valid;

    calibration_t cal;

} pt1000_sensor_t;


void PT1000_SENSOR_INIT(pt1000_sensor_t *inst);

void PT1000_SENSOR_UPDATE(
    pt1000_sensor_t *inst,
    uint16_t adc_value
);

int32_t PT1000_SENSOR_GET_TEMPERATURE(
    const pt1000_sensor_t *inst
);

#endif