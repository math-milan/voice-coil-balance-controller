#include "sensors/motor_sensors.h"
#include <math.h>

/* Vollwinkel in Milligrad (fuer Winkel-Wrap und Encoder-Umrechnung). */
#define ANGLE_MDEG_PER_REV  360000

/* Winkel-Tiefpass, Koeffizienten zentral in sensors/sensor_filter_config.h. */
static const int32_t input_filter_b[SENSOR_FILTER_ANGLE_ORDER + 1U] = {
    SENSOR_FILTER_ANGLE_B0,
    SENSOR_FILTER_ANGLE_B1,
    SENSOR_FILTER_ANGLE_B2
};

static const int32_t input_filter_a[SENSOR_FILTER_ANGLE_ORDER + 1U] = {
    (1 << IIR_COEF_FRAC),
    SENSOR_FILTER_ANGLE_A1,
    SENSOR_FILTER_ANGLE_A2
};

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

/* Kalibrierung fuer Rohwerte mit 3 Nachkommabits (Blockmittel * 8). */
static int32_t cal_x8_to_physical(const calibration_t *cal, int32_t raw_x8)
{
    int64_t physical;

    if (!cal->valid)
    {
        return 0;
    }

    physical = (((int64_t)raw_x8 * cal->slope) + ((int64_t)1 << (CAL_FRAC + 2U))) >>
               (CAL_FRAC + 3U);
    return (int32_t)physical + cal->offset;
}

/* Rohwerte (x8) -> Winkel in mdeg ohne Nullpunktkorrektur. */
static int32_t angle_from_raw_x8(const angle_sensor_t *a, int32_t raw_a_x8, int32_t raw_b_x8)
{
    if (a->type == ANGLE_SENSOR_ANALOG)
    {
        return cal_x8_to_physical(&a->cal[0], raw_a_x8);
    }
    else /* ANGLE_SENSOR_SINCOS */
    {
        int32_t sin_value = cal_x8_to_physical(&a->cal[0], raw_a_x8);
        int32_t cos_value = cal_x8_to_physical(&a->cal[1], raw_b_x8);

        return (int32_t)(atan2((double)sin_value, (double)cos_value) * (180000.0 / M_PI));
    }
}

/*
 * Geschwindigkeit: Steigung der Ausgleichsgeraden (Least Squares) durch die
 * letzten SPAN+1 Winkelwerte, danach PT1.
 *
 * Gegenueber der reinen Endpunktdifferenz (neuester - aeltester Wert) gehen
 * alle Stuetzstellen ein: bei gleicher Verzoegerung (SPAN/2 Samples) sinkt die
 * Rauschvarianz um den Faktor 6*SPAN / ((SPAN+1)(SPAN+2)), z. B. -20 % bei
 * SPAN = 4, -45 % bei SPAN = 8 (Savitzky-Golay-Ableitung 1. Ordnung). Die
 * Zeitstempel werden aus den echten dt aufsummiert, ungleichmaessige
 * Abtastung wird also korrekt gewichtet. Rampen werden exakt (ohne
 * Steigungsfehler) differenziert. Zeitbasis in us (C1): bei 1-kHz-Takten
 * waere eine ms-Aufloesung zu grob.
 */
static void velocity_update(angle_sensor_t *a, int32_t raw_angle_mdeg, uint32_t dt_us)
{
    const uint8_t n = (uint8_t)(SENSOR_FILTER_VEL_SPAN_MAX + 1U);
    uint8_t idx = (uint8_t)((a->vel_hist_idx + 1U) % n);
    uint8_t span;
    uint8_t i;
    int64_t t = 0;          /* Zeit relativ zum neuesten Sample [us], <= 0 */
    int64_t sum_t = 0;
    int64_t sum_y = 0;
    int64_t sum_tt = 0;
    int64_t sum_ty = 0;
    int64_t num;
    int64_t den;
    int64_t pts;
    int32_t v_raw;
    int64_t step;

    a->vel_hist_mdeg[idx]  = raw_angle_mdeg;
    a->vel_hist_dt_us[idx] = dt_us;
    a->vel_hist_idx        = idx;
    if (a->vel_hist_fill < SENSOR_FILTER_VEL_SPAN)
    {
        a->vel_hist_fill++;
    }
    span = a->vel_hist_fill;
    pts  = (int64_t)span + 1;

    for (i = 0U; i <= span; i++)
    {
        const uint8_t k = (uint8_t)((idx + n - i) % n);
        /* Winkel relativ zum neuesten Wert, gewrappt: kein Sprung bei +-180 Grad. */
        const int64_t y = wrap_mdeg(a->vel_hist_mdeg[k] - raw_angle_mdeg);

        sum_t  += t;
        sum_y  += y;
        sum_tt += t * t;
        sum_ty += t * y;
        t -= (int64_t)a->vel_hist_dt_us[k];
    }

    den = (pts * sum_tt) - (sum_t * sum_t);
    if (den <= 0)
    {
        return;
    }
    num = (pts * sum_ty) - (sum_t * sum_y);   /* Steigung = num/den [mdeg/us] */
    num *= 1000000;                            /* -> mdeg/s; |num| < 2^63 bei SPAN <= 8, dt <= 10 ms */
    num += (num >= 0) ? (den / 2) : -(den / 2);
    v_raw = (int32_t)(num / den);

    step = ((int64_t)v_raw - a->velocity_mdps) * SENSOR_FILTER_VEL_PT1_ALPHA_Q14;
    step += (step >= 0) ? ((int64_t)1 << (IIR_COEF_FRAC - 1U)) : -((int64_t)1 << (IIR_COEF_FRAC - 1U));
    a->velocity_mdps += (int32_t)(step / ((int64_t)1 << IIR_COEF_FRAC));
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
    a->vel_hist_idx     = 0U;
    a->vel_hist_fill    = 0U;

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
        iir_init(&a->input_filter[i], SENSOR_FILTER_ANGLE_ORDER, input_filter_b, input_filter_a);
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
                                uint32_t dt_us)
{
    MOTOR_SENSORS_UPDATE_ANGLE_X8(inst, (int32_t)adc_a * 8, (int32_t)adc_b * 8, dt_us);
}

int32_t MOTOR_SENSORS_RAW_ANGLE_X8(const motor_sensors_t *inst,
                                   int32_t adc_a_x8,
                                   int32_t adc_b_x8)
{
    const angle_sensor_t *a = &inst->angle;

    return angle_from_raw_x8(a, adc_a_x8, adc_b_x8) - a->zero_offset_mdeg;
}

void MOTOR_SENSORS_UPDATE_ANGLE_X8(motor_sensors_t *inst,
                                   int32_t adc_a_x8,
                                   int32_t adc_b_x8,
                                   uint32_t dt_us)
{
    angle_sensor_t *a = &inst->angle;
    const int32_t raw_angle = angle_from_raw_x8(a, adc_a_x8, adc_b_x8);
    int32_t filt_a;
    int32_t filt_b;
    uint8_t i;

    if (!a->started)
    {
        /* Vorladen mit dem ersten Messwert: kein Einschwingen von 0 her. */
        iir_reset(&a->input_filter[0], adc_a_x8);
        iir_reset(&a->input_filter[1], adc_b_x8);
        for (i = 0U; i <= SENSOR_FILTER_VEL_SPAN_MAX; i++)
        {
            a->vel_hist_mdeg[i]  = raw_angle;
            a->vel_hist_dt_us[i] = 0U;
        }
        a->vel_hist_idx  = 0U;
        a->vel_hist_fill = 0U;
        a->velocity_mdps = 0;
    }

    filt_a = iir_update(&a->input_filter[0], adc_a_x8);
    filt_b = (a->type == ANGLE_SENSOR_SINCOS) ? iir_update(&a->input_filter[1], adc_b_x8) : 0;
    a->angle_mdeg = angle_from_raw_x8(a, filt_a, filt_b) - a->zero_offset_mdeg;
    a->valid = true;

    if ((!a->started) || (dt_us == 0U))
    {
        a->started         = true;
        a->last_angle_mdeg = raw_angle;
        return;
    }

    velocity_update(a, raw_angle, dt_us);
    a->last_angle_mdeg = raw_angle;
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
    inst->angle.zero_offset_mdeg += inst->angle.angle_mdeg;
    inst->angle.angle_mdeg        = 0;
    /* Der Geschwindigkeitsverlauf ist absolut und bleibt gueltig. */
}

void MOTOR_SENSORS_SET_ENCODER_ZERO(motor_sensors_t *inst)
{
    inst->encoder.zero_offset_mdeg = inst->encoder.position_mdeg;
}
