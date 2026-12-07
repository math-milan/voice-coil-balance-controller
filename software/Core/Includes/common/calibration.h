

#ifndef CALLIBRATION_H
#define CALLIBRATION_H

#include <stdint.h>
#include <stdbool.h>

/* Kalibrierung rein 32-Bit-Integer (kein float, kein int64_t).
 * Lineare Kennlinie:
 *   physical = ((raw * slope) >> CAL_FRAC) + offset
 * slope ist der Anstieg im Q-Format CAL_FRAC (1.0 == (1 << CAL_FRAC)),
 * offset die physikalische Groesse bei raw == 0.
 * CAL_FRAC = 12 ist so gewaehlt, dass raw (12-Bit-ADC, 0..4095) mal slope
 * nicht in int32 ueberlaeuft (Anstieg bis ca. +-524000, d.h. physikalische
 * Vollausschläge bis ca. +-360000, z.B. mdeg).
 */

#define CAL_FRAC    (12U)

typedef enum
{
    CAL_TYPE_ANGLE = 0,
    CAL_TYPE_SINCOS,
    CAL_TYPE_PT1000,
    CAL_TYPE_VBUS,
    CAL_TYPE_CURRENT,

    CAL_TYPE_COUNT

} calibration_type_t;

typedef struct
{
    int32_t slope;          /* Anstieg in Q12 */
    int32_t offset;         /* physical bei raw == 0 */

    bool valid;

} calibration_t;

bool CALIBRATION_INIT(calibration_t *cal, calibration_type_t type);
int32_t CALIBRATION_RAW_TO_PHYSICAL(calibration_t *cal, int32_t raw);

/* RUNTIME-CONFIGURATION: Setzt den Nullpunkt neu: der Rohwert raw_zero liefert danach die
 * physikalische Groesse 0. Der Anstieg (slope) bleibt unveraendert. */
void CALIBRATION_SET_ZERO(calibration_t *cal, int32_t raw_zero);

/* RUNTIME-CONFIGURATION: Anstieg (Q12) und Offset setzen, z.B. aus dem
 * config_manager. Der Aufrufer stellt die Atomaritaet gegenueber ISRs sicher. */
void CALIBRATION_SET(calibration_t *cal, int32_t slope_q12, int32_t offset);

#endif