#include "sensors/pt1000_sensor.h"

void PT1000_SENSOR_INIT(pt1000_sensor_t *inst)
{
    inst->temperature_cdeg = 0;
    inst->valid = false;

    CALIBRATION_INIT(&inst->cal, CAL_TYPE_PT1000);
}

void PT1000_SENSOR_UPDATE(pt1000_sensor_t *inst, uint16_t adc_value)
{
    inst->temperature_cdeg = CALIBRATION_RAW_TO_PHYSICAL(&inst->cal, adc_value);
}

int32_t PT1000_SENSOR_GET_TEMPERATURE(const pt1000_sensor_t *inst)
{
    return inst->temperature_cdeg;
}
