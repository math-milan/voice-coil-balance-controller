/*
 * runtime_config.c
 *
 * Defaults, Validierung und Serialisierung der Laufzeitparameter.
 * Hardwareunabhaengig; auch im Host-Test verwendet.
 */

#include "common/runtime_config.h"

#include <stddef.h>

#include "common/calibration_config.h"
#include "controllers/controller_gains_config.h"
#include "controllers/supervisor_config.h"

/* ------------------------------------------------------------------ */
/* Defaults                                                            */
/* ------------------------------------------------------------------ */

void RUNTIME_CONFIG_GET_DEFAULT_LIMITS(safety_limits_t *limits)
{
    if (limits == NULL)
    {
        return;
    }

    limits->max_abs_current_mA          = SUPERVISOR_MAX_ABS_CURRENT_MA;
    limits->max_mosfet_temp_mC          = SUPERVISOR_MAX_MOSFET_TEMP_MC;
    limits->max_pt1000_temp_cdeg        = SUPERVISOR_MAX_PT1000_TEMP_CDEG;
    limits->min_vbus_mV                 = SUPERVISOR_MIN_VBUS_MV;
    limits->max_vbus_mV                 = SUPERVISOR_MAX_VBUS_MV;
    limits->min_angle_mdeg              = SUPERVISOR_MIN_ANGLE_REL_MDEG;
    limits->max_angle_mdeg              = SUPERVISOR_MAX_ANGLE_REL_MDEG;
    limits->max_abs_velocity_mdps       = SUPERVISOR_MAX_ABS_VELOCITY_MDPS;
    limits->limit_current_mA            = SUPERVISOR_LIMIT_CURRENT_MA;
    limits->limit_min_progress_mdeg     = SUPERVISOR_LIMIT_MIN_PROGRESS_MDEG;
    limits->limit_stall_time_ms         = SUPERVISOR_LIMIT_STALL_TIME_MS;
    limits->overcurrent_confirm_samples = SUPERVISOR_OVERCURRENT_CONFIRM_SAMPLES;
    limits->motion_confirm_samples      = SUPERVISOR_MOTION_CONFIRM_SAMPLES;
    limits->angle_source                = SUPERVISOR_ANGLE_SOURCE;
    limits->require_valid_flags =
        (SUPERVISOR_REQUIRE_CURRENT_VALID ? SAFETY_REQUIRE_CURRENT_VALID : 0u) |
        (SUPERVISOR_REQUIRE_VBUS_VALID ? SAFETY_REQUIRE_VBUS_VALID : 0u) |
        (SUPERVISOR_REQUIRE_MOSFET_TEMPERATURE_VALID ? SAFETY_REQUIRE_MOSFET_TEMPERATURE_VALID : 0u) |
        (SUPERVISOR_REQUIRE_PT1000_VALID ? SAFETY_REQUIRE_PT1000_VALID : 0u) |
        (SUPERVISOR_REQUIRE_ANGLE_VALID ? SAFETY_REQUIRE_ANGLE_VALID : 0u);
}

void RUNTIME_CONFIG_GET_DEFAULTS(runtime_config_t *cfg)
{
    if (cfg == NULL)
    {
        return;
    }

    cfg->calibration[CAL_TYPE_ANGLE].slope_q12    = CAL_ANGLE_SLOPE_Q12;
    cfg->calibration[CAL_TYPE_ANGLE].offset       = CAL_ANGLE_OFFSET;
    cfg->calibration[CAL_TYPE_SINCOS].slope_q12   = CAL_SINCOS_SLOPE_Q12;
    cfg->calibration[CAL_TYPE_SINCOS].offset      = CAL_SINCOS_OFFSET;
    cfg->calibration[CAL_TYPE_PT1000].slope_q12   = CAL_PT1000_SLOPE_Q12;
    cfg->calibration[CAL_TYPE_PT1000].offset      = CAL_PT1000_OFFSET;
    cfg->calibration[CAL_TYPE_VBUS].slope_q12     = CAL_VBUS_SLOPE_Q12;
    cfg->calibration[CAL_TYPE_VBUS].offset        = CAL_VBUS_OFFSET;
    cfg->calibration[CAL_TYPE_CURRENT].slope_q12  = CAL_CURRENT_SLOPE_Q12;
    cfg->calibration[CAL_TYPE_CURRENT].offset     = CAL_CURRENT_OFFSET;

    cfg->current_gains.kp_q16  = CURRENT_PI_KP_Q16;
    cfg->current_gains.ki_q16  = CURRENT_PI_KI_Q16;
    cfg->stiffness_gains.kp_q16 = MOTION_KP_I_Q16;
    cfg->stiffness_gains.ki_q16 = MOTION_KI_UNUSED_Q16;
    cfg->damping_gains.kp_q16   = MOTION_KD_Q16;
    cfg->damping_gains.ki_q16   = MOTION_KI_UNUSED_Q16;

    RUNTIME_CONFIG_GET_DEFAULT_LIMITS(&cfg->limits);
    cfg->zero_angle_mdeg = CAL_ZERO_ANGLE_MDEG;
}

/* ------------------------------------------------------------------ */
/* Validierung                                                         */
/* ------------------------------------------------------------------ */

static bool in_range(int32_t value, int32_t min, int32_t max)
{
    return (value >= min) && (value <= max);
}

bool RUNTIME_CONFIG_VALIDATE_CALIBRATION(calibration_type_t id,
                                         const runtime_calibration_t *cal)
{
    if ((cal == NULL) || ((uint32_t)id >= (uint32_t)CAL_TYPE_COUNT))
    {
        return false;
    }

    return (cal->slope_q12 != 0) &&
           in_range(cal->slope_q12, -RUNTIME_CONFIG_CAL_SLOPE_ABS_MAX,
                    RUNTIME_CONFIG_CAL_SLOPE_ABS_MAX) &&
           in_range(cal->offset, -RUNTIME_CONFIG_CAL_OFFSET_ABS_MAX,
                    RUNTIME_CONFIG_CAL_OFFSET_ABS_MAX);
}

bool RUNTIME_CONFIG_VALIDATE_GAINS(const runtime_pi_gains_t *gains)
{
    /* Der Ueberlaufschutz gegen die konkreten Ausgangsgrenzen erfolgt
     * zusaetzlich ueber pi_set_gains() im config_manager. */
    return (gains != NULL) &&
           in_range(gains->kp_q16, 0, RUNTIME_CONFIG_GAIN_MAX_Q16) &&
           in_range(gains->ki_q16, 0, RUNTIME_CONFIG_GAIN_MAX_Q16) &&
           ((gains->kp_q16 > 0) || (gains->ki_q16 > 0));
}

bool RUNTIME_CONFIG_VALIDATE_MOTION_GAINS(const runtime_pi_gains_t *gains, int32_t kp_max_q16)
{
    return (gains != NULL) &&
           in_range(gains->kp_q16, 1, kp_max_q16) &&
           (gains->ki_q16 == 0);
}

bool RUNTIME_CONFIG_VALIDATE_LIMITS(const safety_limits_t *l)
{
    if (l == NULL)
    {
        return false;
    }

    /* Einzelwerte */
    if (!in_range(l->max_abs_current_mA, 0, RUNTIME_CONFIG_MAX_CURRENT_MA) ||
        !in_range(l->max_mosfet_temp_mC, 0, RUNTIME_CONFIG_MAX_TEMP_MC) ||
        !in_range(l->max_pt1000_temp_cdeg, 0, RUNTIME_CONFIG_MAX_TEMP_CDEG) ||
        !in_range(l->min_vbus_mV, 0, RUNTIME_CONFIG_MAX_VBUS_MV) ||
        !in_range(l->max_vbus_mV, 0, RUNTIME_CONFIG_MAX_VBUS_MV) ||
        !in_range(l->min_angle_mdeg, -RUNTIME_CONFIG_MAX_ANGLE_ABS_MDEG,
                  RUNTIME_CONFIG_MAX_ANGLE_ABS_MDEG) ||
        !in_range(l->max_angle_mdeg, -RUNTIME_CONFIG_MAX_ANGLE_ABS_MDEG,
                  RUNTIME_CONFIG_MAX_ANGLE_ABS_MDEG) ||
        !in_range(l->max_abs_velocity_mdps, 0, RUNTIME_CONFIG_MAX_VELOCITY_MDPS) ||
        !in_range(l->limit_current_mA, 0, RUNTIME_CONFIG_MAX_CURRENT_MA) ||
        !in_range(l->limit_min_progress_mdeg, 0, RUNTIME_CONFIG_MAX_ANGLE_ABS_MDEG))
    {
        return false;
    }

    if ((l->limit_stall_time_ms == 0U) ||
        (l->limit_stall_time_ms > RUNTIME_CONFIG_MAX_STALL_TIME_MS) ||
        (l->overcurrent_confirm_samples > RUNTIME_CONFIG_MAX_CONFIRM_SAMPLES) ||
        (l->motion_confirm_samples > RUNTIME_CONFIG_MAX_CONFIRM_SAMPLES) ||
        (l->angle_source > SAFETY_ANGLE_SOURCE_BOTH) ||
        ((l->require_valid_flags & (uint8_t)~SAFETY_REQUIRE_ALL_MASK) != 0U))
    {
        return false;
    }

    /* Gruppenregeln */
    if ((l->min_vbus_mV > 0) && (l->max_vbus_mV > 0) &&
        (l->min_vbus_mV >= l->max_vbus_mV))
    {
        return false;
    }

    /* Winkelgrenzen relativ zum Nullpunkt: der Nullpunkt (Sollwinkel) muss
     * im erlaubten Band liegen, sonst startet die Stall-Erkennung nie. */
    if ((l->min_angle_mdeg >= 0) || (l->max_angle_mdeg <= 0))
    {
        return false;
    }

    /* Der Haengen-am-Anschlag-Strom muss unter der Ueberstromgrenze liegen. */
    if ((l->max_abs_current_mA > 0) &&
        (l->limit_current_mA >= l->max_abs_current_mA))
    {
        return false;
    }

    return true;
}

bool RUNTIME_CONFIG_VALIDATE_ZERO_ANGLE(int32_t zero_angle_mdeg,
                                        const safety_limits_t *limits)
{
    /* |zero|, |min|, |max| <= 360000: die Summen laufen nicht ueber. */
    return (limits != NULL) &&
           in_range(zero_angle_mdeg, -RUNTIME_CONFIG_MAX_ANGLE_ABS_MDEG,
                    RUNTIME_CONFIG_MAX_ANGLE_ABS_MDEG) &&
           in_range(limits->min_angle_mdeg, -RUNTIME_CONFIG_MAX_ANGLE_ABS_MDEG,
                    RUNTIME_CONFIG_MAX_ANGLE_ABS_MDEG) &&
           in_range(limits->max_angle_mdeg, -RUNTIME_CONFIG_MAX_ANGLE_ABS_MDEG,
                    RUNTIME_CONFIG_MAX_ANGLE_ABS_MDEG) &&
           in_range(zero_angle_mdeg + limits->min_angle_mdeg,
                    -RUNTIME_CONFIG_MAX_ANGLE_ABS_MDEG, RUNTIME_CONFIG_MAX_ANGLE_ABS_MDEG) &&
           in_range(zero_angle_mdeg + limits->max_angle_mdeg,
                    -RUNTIME_CONFIG_MAX_ANGLE_ABS_MDEG, RUNTIME_CONFIG_MAX_ANGLE_ABS_MDEG);
}

bool RUNTIME_CONFIG_VALIDATE(const runtime_config_t *cfg)
{
    uint32_t i;

    if (cfg == NULL)
    {
        return false;
    }

    for (i = 0U; i < (uint32_t)CAL_TYPE_COUNT; i++)
    {
        if (!RUNTIME_CONFIG_VALIDATE_CALIBRATION((calibration_type_t)i,
                                                 &cfg->calibration[i]))
        {
            return false;
        }
    }

    return RUNTIME_CONFIG_VALIDATE_GAINS(&cfg->current_gains) &&
           RUNTIME_CONFIG_VALIDATE_MOTION_GAINS(&cfg->stiffness_gains, MOTION_KP_I_MAX_Q16) &&
           RUNTIME_CONFIG_VALIDATE_MOTION_GAINS(&cfg->damping_gains, MOTION_KD_MAX_Q16) &&
           RUNTIME_CONFIG_VALIDATE_LIMITS(&cfg->limits) &&
           RUNTIME_CONFIG_VALIDATE_ZERO_ANGLE(cfg->zero_angle_mdeg, &cfg->limits);
}

/* ------------------------------------------------------------------ */
/* Serialisierung (Little Endian)                                      */
/* ------------------------------------------------------------------ */

static uint8_t *put_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v);
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
    return p + 4;
}

static uint8_t *put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v);
    p[1] = (uint8_t)(v >> 8);
    return p + 2;
}

static const uint8_t *get_u32(const uint8_t *p, uint32_t *v)
{
    *v = (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
         ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
    return p + 4;
}

static const uint8_t *get_i32(const uint8_t *p, int32_t *v)
{
    uint32_t u;
    p = get_u32(p, &u);
    *v = (int32_t)u;
    return p;
}

static const uint8_t *get_u16(const uint8_t *p, uint16_t *v)
{
    *v = (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
    return p + 2;
}

void RUNTIME_CONFIG_SERIALIZE(const runtime_config_t *cfg, uint8_t *out)
{
    uint8_t *p = out;
    uint32_t i;
    const safety_limits_t *l;

    if ((cfg == NULL) || (out == NULL))
    {
        return;
    }

    for (i = 0U; i < (uint32_t)CAL_TYPE_COUNT; i++)
    {
        p = put_u32(p, (uint32_t)cfg->calibration[i].slope_q12);
        p = put_u32(p, (uint32_t)cfg->calibration[i].offset);
    }

    p = put_u32(p, (uint32_t)cfg->current_gains.kp_q16);
    p = put_u32(p, (uint32_t)cfg->current_gains.ki_q16);
    p = put_u32(p, (uint32_t)cfg->stiffness_gains.kp_q16);
    p = put_u32(p, (uint32_t)cfg->stiffness_gains.ki_q16);
    p = put_u32(p, (uint32_t)cfg->damping_gains.kp_q16);
    p = put_u32(p, (uint32_t)cfg->damping_gains.ki_q16);

    l = &cfg->limits;
    p = put_u32(p, (uint32_t)l->max_abs_current_mA);
    p = put_u32(p, (uint32_t)l->max_mosfet_temp_mC);
    p = put_u32(p, (uint32_t)l->max_pt1000_temp_cdeg);
    p = put_u32(p, (uint32_t)l->min_vbus_mV);
    p = put_u32(p, (uint32_t)l->max_vbus_mV);
    p = put_u32(p, (uint32_t)l->min_angle_mdeg);
    p = put_u32(p, (uint32_t)l->max_angle_mdeg);
    p = put_u32(p, (uint32_t)l->max_abs_velocity_mdps);
    p = put_u32(p, (uint32_t)l->limit_current_mA);
    p = put_u32(p, (uint32_t)l->limit_min_progress_mdeg);
    /* u16 ab Format 3; Werte ueber 0xFFFF sind ungueltig (VALIDATE_LIMITS)
     * und werden gesaettigt, damit sie beim Laden abgelehnt werden. */
    p = put_u16(p, (l->limit_stall_time_ms > 0xFFFFUL) ? (uint16_t)0xFFFFU
                                                       : (uint16_t)l->limit_stall_time_ms);
    p = put_u16(p, l->overcurrent_confirm_samples);
    p = put_u16(p, l->motion_confirm_samples);
    *p++ = l->angle_source;
    *p++ = l->require_valid_flags;

    (void)put_u32(p, (uint32_t)cfg->zero_angle_mdeg);
}

void RUNTIME_CONFIG_DESERIALIZE(const uint8_t *in, runtime_config_t *cfg)
{
    const uint8_t *p = in;
    uint32_t i;
    safety_limits_t *l;

    if ((cfg == NULL) || (in == NULL))
    {
        return;
    }

    for (i = 0U; i < (uint32_t)CAL_TYPE_COUNT; i++)
    {
        p = get_i32(p, &cfg->calibration[i].slope_q12);
        p = get_i32(p, &cfg->calibration[i].offset);
    }

    p = get_i32(p, &cfg->current_gains.kp_q16);
    p = get_i32(p, &cfg->current_gains.ki_q16);
    p = get_i32(p, &cfg->stiffness_gains.kp_q16);
    p = get_i32(p, &cfg->stiffness_gains.ki_q16);
    p = get_i32(p, &cfg->damping_gains.kp_q16);
    p = get_i32(p, &cfg->damping_gains.ki_q16);

    l = &cfg->limits;
    p = get_i32(p, &l->max_abs_current_mA);
    p = get_i32(p, &l->max_mosfet_temp_mC);
    p = get_i32(p, &l->max_pt1000_temp_cdeg);
    p = get_i32(p, &l->min_vbus_mV);
    p = get_i32(p, &l->max_vbus_mV);
    p = get_i32(p, &l->min_angle_mdeg);
    p = get_i32(p, &l->max_angle_mdeg);
    p = get_i32(p, &l->max_abs_velocity_mdps);
    p = get_i32(p, &l->limit_current_mA);
    p = get_i32(p, &l->limit_min_progress_mdeg);
    {
        uint16_t stall_time_ms;
        p = get_u16(p, &stall_time_ms);
        l->limit_stall_time_ms = stall_time_ms;
    }
    p = get_u16(p, &l->overcurrent_confirm_samples);
    p = get_u16(p, &l->motion_confirm_samples);
    l->angle_source = *p++;
    l->require_valid_flags = *p++;

    (void)get_i32(p, &cfg->zero_angle_mdeg);
}
