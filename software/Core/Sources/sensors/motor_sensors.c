#include "sensors/motor_sensors.h"
#include <math.h>

/* Vollwinkel in Milligrad (fuer Winkel-Wrap und Encoder-Umrechnung). */
#define ANGLE_MDEG_PER_REV  360000

#define FILTER_ORDER        1

/*
 * ---------------------------------------------------------------------
 * PLATZHALTER-FILTERKOEFFIZIENTEN  --  HIER ANPASSEN
 * ---------------------------------------------------------------------
 * Erfundener Wert: 1. Ordnung Tiefpass mit Glaettungsfaktor K = 0.25.
 * Glättet das rohe Sinus-/Cosinus-Signal, damit atan2() nicht auf
 * ADC-Rauschen reagiert (kostet eine kleine Phasenverzoegerung).
 * Direktform II transponiert (siehe common/filter.h), Q14 (1.0 == 16384):
 *   y[n] = b0*x[n] + s[0]
 *   s[0] = b1*x[n] - a1*y[n]
 * Fuer einen Tiefpass gilt:  b0 = K,  b1 = 0,  a1 = K - 1
 * (a[0] wird ignoriert, ist 1.0.)  DC-Verstaerkung = 1.
 * Reale Koeffizienten mit iir_coeffs.py berechnen und unten eintragen.
 */
#define IIR_ONE       (1 << IIR_COEF_FRAC)   /* 1.0 in Q14 */
#define FILTER_K_Q14  4096                   /* K = 0.25  -- HIER ANPASSEN */
static const int32_t input_filter_b[FILTER_ORDER + 1] = {FILTER_K_Q14, 0};
static const int32_t input_filter_a[FILTER_ORDER + 1] = {IIR_ONE, FILTER_K_Q14 - IIR_ONE};

/* Normalisiert eine Winkeldifferenz auf [-180000, 180000) mdeg, damit der
 * Uebergang bei +/-180 Grad (bzw. 0/360) keine Scheingeschwindigkeit erzeugt. */
static int32_t wrap_mdeg(int32_t delta)
{
    while (delta >= (ANGLE_MDEG_PER_REV / 2))
    {
        delta -= ANGLE_MDEG_PER_REV;
    }
    while (delta < -(ANGLE_MDEG_PER_REV / 2))
    {
        delta += ANGLE_MDEG_PER_REV;
    }
    return delta;
}

/* Rohwerte -> Winkel (mdeg, Nullpunkt bereits abgezogen). */
static void angle_from_adc(angle_sensor_t *a, uint16_t adc_a, uint16_t adc_b)
{
    if (a->type == ANGLE_SENSOR_ANALOG)
    {
        int32_t filtered = iir_update(&a->input_filter[0], adc_a);
        int32_t angle    = CALIBRATION_RAW_TO_PHYSICAL(&a->cal[0], filtered);

        a->angle_mdeg = angle - a->zero_offset_mdeg;
    }
    else /* ANGLE_SENSOR_SINCOS */
    {
        int32_t sin_raw = iir_update(&a->input_filter[0], adc_a);
        int32_t cos_raw = iir_update(&a->input_filter[1], adc_b);

        int32_t sin_value = CALIBRATION_RAW_TO_PHYSICAL(&a->cal[0], sin_raw);
        int32_t cos_value = CALIBRATION_RAW_TO_PHYSICAL(&a->cal[1], cos_raw);

        int32_t angle = (int32_t)(atan2((double)sin_value, (double)cos_value) *
                                  (180000.0 / M_PI));

        a->angle_mdeg = angle - a->zero_offset_mdeg;
    }
}


void MOTOR_SENSORS_INIT(motor_sensors_t *inst,
                        angle_sensor_type_t angle_type,
                        int32_t counts_per_rev)
{
    angle_sensor_t  *a = &inst->angle;
    motor_encoder_t *e = &inst->encoder;

    a->type             = angle_type;
    a->angle_mdeg       = 0;
    a->velocity_mdps    = 0;
    a->zero_offset_mdeg = 0;
    a->valid            = false;
    a->last_angle_mdeg  = 0;
    a->started          = false;

    if (angle_type == ANGLE_SENSOR_SINCOS)
    {
        CALIBRATION_INIT(&a->cal[0], CAL_TYPE_SINCOS);
        CALIBRATION_INIT(&a->cal[1], CAL_TYPE_SINCOS);
    }
    else
    {
        CALIBRATION_INIT(&a->cal[0], CAL_TYPE_ANGLE);
        CALIBRATION_INIT(&a->cal[1], CAL_TYPE_ANGLE);
    }

    for (int i = 0; i < 2; i++)
    {
        iir_init(&a->input_filter[i], FILTER_ORDER, input_filter_b, input_filter_a);
    }

    e->counts_per_rev  = counts_per_rev;
    e->position_mdeg   = 0;
    e->rpm             = 0;
    e->zero_offset_mdeg = 0;
    e->last_count      = 0;
    e->started         = false;
    e->valid           = false;
}

void MOTOR_SENSORS_UPDATE_ANGLE(motor_sensors_t *inst,
                                uint16_t adc_a,
                                uint16_t adc_b,
                                uint32_t dt_ms)
{
    angle_sensor_t *a = &inst->angle;
    int32_t delta;

    angle_from_adc(a, adc_a, adc_b);
    a->valid = true;

    if ((!a->started) || (dt_ms == 0))
    {
        a->started         = true;
        a->last_angle_mdeg = a->angle_mdeg;
        a->velocity_mdps   = 0;
        return;
    }

    delta              = wrap_mdeg(a->angle_mdeg - a->last_angle_mdeg);
    a->last_angle_mdeg = a->angle_mdeg;
    a->velocity_mdps   = (int32_t)(((int64_t)delta * 1000) / (int32_t)dt_ms);
}

void MOTOR_SENSORS_UPDATE_ENCODER(motor_sensors_t *inst,
                                  int32_t raw_count,
                                  uint32_t dt_ms)
{
    motor_encoder_t *e = &inst->encoder;
    int16_t delta_counts;
    int32_t delta_mdeg;

    if ((e->counts_per_rev <= 0) || (dt_ms == 0))
    {
        e->valid = false;
        return;
    }

    /* 16-Bit-Differenz: der signed-Cast korrigiert den Zaehlerueberlauf an
     * 0xFFFF/0x0000 automatisch. */
    delta_counts = (int16_t)((uint16_t)raw_count - (uint16_t)e->last_count);
    e->last_count = raw_count;

    if (!e->started)
    {
        /* Erster Aufruf: Zaehlerstand ist nur die Referenz. */
        e->started = true;
        e->valid   = true;
        return;
    }

    /* Ticks -> Milligrad (int64-Zwischenprodukt wegen Zwischenergebnisgroesse). */
    delta_mdeg = (int32_t)(((int64_t)delta_counts * ANGLE_MDEG_PER_REV) / e->counts_per_rev);

    e->position_mdeg += delta_mdeg;
    e->rpm = (int32_t)(((int64_t)delta_counts * 60000) /
                       ((int64_t)e->counts_per_rev * (int32_t)dt_ms));
    e->valid = true;
}

int32_t MOTOR_SENSORS_GET_ANGLE(const motor_sensors_t *inst)
{
    return inst->angle.angle_mdeg;
}

int32_t MOTOR_SENSORS_GET_ANGLE_VELOCITY(const motor_sensors_t *inst)
{
    return inst->angle.velocity_mdps;
}

int32_t MOTOR_SENSORS_GET_POSITION(const motor_sensors_t *inst)
{
    return inst->encoder.position_mdeg - inst->encoder.zero_offset_mdeg;
}

int32_t MOTOR_SENSORS_GET_RPM(const motor_sensors_t *inst)
{
    return inst->encoder.rpm;
}

void MOTOR_SENSORS_SET_ANGLE_ZERO(motor_sensors_t *inst)
{
    /* Aktuelle Position als Nullpunkt merken; ab jetzt liefert der Sensor
     * an dieser Position 0 mdeg. */
    inst->angle.zero_offset_mdeg = inst->angle.angle_mdeg;
    inst->angle.angle_mdeg       = 0;
    inst->angle.last_angle_mdeg  = 0;
}

void MOTOR_SENSORS_SET_ENCODER_ZERO(motor_sensors_t *inst)
{
    inst->encoder.zero_offset_mdeg = inst->encoder.position_mdeg;
}
