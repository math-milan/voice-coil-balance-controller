#include "sensors/vbus_sensor.h"

void VBUS_SENSOR_INIT(vbus_sensor_t *inst)
{
    inst->voltage_mV = 0;
    inst->valid = false;

    CALIBRATION_INIT(&inst->cal, CAL_TYPE_VBUS);
}

void VBUS_SENSOR_UPDATE(vbus_sensor_t *inst, uint16_t adc_value)
{
    inst->voltage_mV = CALIBRATION_RAW_TO_PHYSICAL(&inst->cal, adc_value);
}

int32_t VBUS_SENSOR_GET_VOLTAGE(const vbus_sensor_t *inst)
{
    return inst->voltage_mV;
}