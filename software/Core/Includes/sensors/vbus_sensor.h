#ifndef VBUS_SENSOR_H_
#define VBUS_SENSOR_H_

#include <stdint.h>
#include <stdbool.h>

#include "common/calibration.h"

/// @brief 
typedef struct
{
    int32_t voltage_mV;
    bool valid;

    calibration_t cal;

} vbus_sensor_t;


/// @brief 
/// @param inst 
void VBUS_SENSOR_INIT(vbus_sensor_t *inst);

/// @brief 
/// @param inst 
/// @param adc_value 
void VBUS_SENSOR_UPDATE(
    vbus_sensor_t *inst,
    uint16_t adc_value
);

/// @brief 
/// @param inst 
/// @return 
int32_t VBUS_SENSOR_GET_VOLTAGE(
    const vbus_sensor_t *inst
);

#endif