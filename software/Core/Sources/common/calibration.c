/*
 * calibration.c
 *
 * Lineare Kalibrierung, rein 32-Bit-Integer (kein float, kein int64_t).
 *   physical = ((raw * slope) >> CAL_FRAC) + offset
 *
 * slope liegt in Q12 (CAL_FRAC == 12, 1.0 == 4096), offset in der
 * physikalischen Einheit des jeweiligen Sensors (mdeg, cdeg, mV, mA).
 */

#include "common/calibration.h"
#include "common/calibration_config.h"
#include <stddef.h>

/* Rundung vor dem Rechtsshift (arithmetischer Shift rundet sonst gegen -inf). */
#define CAL_ROUND   ((int32_t)1 << (CAL_FRAC - 1U))


bool CALIBRATION_INIT(calibration_t *cal, calibration_type_t type)
{
    bool ok = false;

    if (cal != NULL)
    {
        switch (type)
        {
            case CAL_TYPE_ANGLE:
                cal->slope  = CAL_ANGLE_SLOPE_Q12;
                cal->offset = CAL_ANGLE_OFFSET;
                ok = true;
                break;

            case CAL_TYPE_SINCOS:
                cal->slope  = CAL_SINCOS_SLOPE_Q12;
                cal->offset = CAL_SINCOS_OFFSET;
                ok = true;
                break;

            case CAL_TYPE_PT1000:
                cal->slope  = CAL_PT1000_SLOPE_Q12;
                cal->offset = CAL_PT1000_OFFSET;
                ok = true;
                break;

            case CAL_TYPE_VBUS:
                cal->slope  = CAL_VBUS_SLOPE_Q12;
                cal->offset = CAL_VBUS_OFFSET;
                ok = true;
                break;

            case CAL_TYPE_CURRENT:
                cal->slope  = CAL_CURRENT_SLOPE_Q12;
                cal->offset = CAL_CURRENT_OFFSET;
                ok = true;
                break;

            default:
                ok = false;
                break;
        }

        cal->valid = ok;
    }

    return ok;
}

int32_t CALIBRATION_RAW_TO_PHYSICAL(calibration_t *cal, int32_t raw)
{
    int32_t physical = 0;

    if ((cal != NULL) && cal->valid)
    {
        physical = ((raw * cal->slope) + CAL_ROUND) >> CAL_FRAC;
        physical += cal->offset;
    }

    return physical;
}

void CALIBRATION_SET_ZERO(calibration_t *cal, int32_t raw_zero)
{
    if ((cal != NULL) && cal->valid)
    {
        /* offset so waehlen, dass raw_zero auf die physikalische Groesse 0
         * abgebildet wird:  0 = (raw_zero * slope) >> CAL_FRAC + offset. */
        cal->offset = -(((raw_zero * cal->slope) + CAL_ROUND) >> CAL_FRAC);
    }
}

void CALIBRATION_SET(calibration_t *cal, int32_t slope_q12, int32_t offset)
{
    if (cal != NULL)
    {
        cal->slope  = slope_q12;
        cal->offset = offset;
        cal->valid  = true;
    }
}
